#include "rt_app.h"
#include "board.h"
#include "lidar.h"
#include "maze_run.h"
#include "MPU6500.h"
#include "printfDebug.h"
#include "debug_report.h"
#include "oled.h"
#include "motor_bench.h"
#include "speed_bench.h"
#include "nav_runtime.h"
#include "control_trace.h"
#include "roboConifg.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
volatile RuntimeEvidence g_rt;
osMessageQueueId_t Q_Lidar,Q_Cmd,Q_Path;
osMutexId_t I2C_Mutex;
static osMutexId_t app_mutex;
static osSemaphoreId_t imu_due;
static osThreadId_t threads[8];
static volatile uint32_t imu_command,stop_latched;
static uint32_t command_epoch;
static NavPoint points[NAV_MAX_POINTS];
static uint32_t Begin(unsigned i) {
 uint32_t now=Board_Micros(),dt=now-g_rt.task[i].last_us;
 if(g_rt.task[i].calls){if(dt<g_rt.task[i].min_period_us)g_rt.task[i].min_period_us=dt;if(dt>g_rt.task[i].max_period_us)g_rt.task[i].max_period_us=dt;}
 else g_rt.task[i].min_period_us=0xffffffffU;
 g_rt.task[i].last_us=now;g_rt.task[i].calls++;return now;
}
static void End(unsigned i,uint32_t started) {
 uint32_t dt=Board_Micros()-started;if(dt>g_rt.task[i].max_duration_us)g_rt.task[i].max_duration_us=dt;
 g_rt.task[i].stack_free=osThreadGetStackSpace(threads[i]);
}
static void Lock(void){if(osMutexAcquire(app_mutex,osWaitForever)!=osOK)Board_Fatal(0xE1);}
static void Unlock(void){if(osMutexRelease(app_mutex)!=osOK)Board_Fatal(0xE2);}
void RT_DisplaySnapshot(OLED_Model *model){
 Lock();model->heading_mdeg=IMU_DriverSnapshot()->heading_mdeg;
 model->imu_hz=g_diag.imu_fresh_per_s;model->imu_errors=IMU_DriverStats()->errors;
 model->bt_ok=g_diag.bt_link_ok;model->left_count=(int32_t)g_rt.encoder_left_total;
 model->right_count=(int32_t)g_rt.encoder_right_total;model->motor_active=g_motor.active;Unlock();
}
static void Period(unsigned i,uint32_t *next,uint32_t ms) {
 *next+=ms;if((int32_t)(osKernelGetTickCount()-*next)>=0){g_rt.task[i].late++;*next=osKernelGetTickCount()+ms;}
 osDelayUntil(*next);
}
void RT_TimerISR(void){g_rt.timer_events++;if(imu_due && osSemaphoreRelease(imu_due)!=osOK)g_rt.sem_overflow++;}
void RT_LidarISR(uint32_t sequence,uint32_t stamp,uint32_t half) {
 LidarBlock b={sequence,stamp,half,LIDAR_HALF_SIZE};
 if(!Q_Lidar || osMessageQueuePut(Q_Lidar,&b,0,0)!=osOK)g_rt.lidar_drop++;else g_rt.lidar_put++;
 if(threads[2])osThreadFlagsSet(threads[2],1);
}
int RT_LidarGet(LidarBlock *out) {if(osMessageQueueGet(Q_Lidar,out,0,0)!=osOK)return 0;g_rt.lidar_get++;return 1;}
void RT_BluetoothISR(void){if(threads[3] && osKernelGetState()==osKernelRunning)osThreadFlagsSet(threads[3],1);}
void RT_TxISR(void){if(threads[5] && osKernelGetState()==osKernelRunning)osThreadFlagsSet(threads[5],1);}
void RT_ImuCompleteISR(void){if(threads[1])osThreadFlagsSet(threads[1],1);}
void RT_ImuCommand(uint32_t c){imu_command=c;}
static uint32_t NavMotorActive(void){return g_motor.active;}
static int RejectBenchConflict(void) {
 uint32_t speed_pending=g_speed_request.commit,motor_pending=g_motor_request.commit;
 if(!NavRuntime_RejectConflict(g_speed.active || speed_pending || motor_pending ||
      (g_nav.armed && g_motor.active)))return 0;
 if(speed_pending)g_speed.rejected++;
 if(motor_pending)g_motor.rejected++;
 SpeedBench_Stop();MotorBench_Stop();
 osMessageQueueReset(Q_Cmd);osMessageQueueReset(Q_Path);g_rt.nav_inhibited=1;
 return 1;
}
int RT_ArmNavigation(uint32_t epoch,const NavPose *origin,uint32_t run_ms) {
 if(RejectBenchConflict())return 0;
 if(epoch!=command_epoch || stop_latched || g_board_fault || g_motor.active || g_speed.active || g_speed_request.commit ||
    g_motor_request.commit || !g_diag.bt_link_ok ||
    (uint32_t)(HAL_GetTick()-g_diag.bt_last_ack_ms)>=APP_BT_ACK_TIMEOUT_MS)return 0;
 return NavRuntime_Arm(epoch,origin,run_ms,HAL_GetTick());
}
void RT_Submit(const NavCommand *in) {
 /* Inspect before STOP clears mailboxes: TARGET must not consume an ARM
    that already conflicted with a pending debugger request. */
 RejectBenchConflict();
 NavCommand c=*in;c.epoch=++command_epoch;g_rt.epoch=c.epoch;
 /* New commands cancel old work immediately, before planner scheduling. */
 NavRuntime_OnCommand(&c);
 SpeedBench_Stop();MotorBench_Stop();
 osMessageQueueReset(Q_Cmd);osMessageQueueReset(Q_Path);
 if(c.type==NAV_STOP){stop_latched=1;g_rt.stops++;}
 if(osMessageQueuePut(Q_Cmd,&c,0,0)!=osOK){g_rt.cmd_drop++;stop_latched=1;}
 else g_rt.cmd_put++;
}
static void Control(void *arg) {
 uint32_t next=osKernelGetTickCount(),t,sampled_us,sampled_ms;NavPoint point;DriveInput input;(void)arg;
 uint16_t left,right,previous_left,previous_right;
 Board_EncodersRead(&previous_left,&previous_right);
 for(;;){t=Begin(0);
  Board_EncodersRead(&left,&right);
  sampled_us=Board_Micros();sampled_ms=HAL_GetTick();
  g_rt.encoder_left_raw=left;g_rt.encoder_right_raw=right;
  g_rt.encoder_left_delta=Nav_Delta16(left,previous_left);
  g_rt.encoder_right_delta=Nav_Delta16(right,previous_right);
  g_rt.encoder_left_total+=(uint32_t)g_rt.encoder_left_delta;
  g_rt.encoder_right_total+=(uint32_t)g_rt.encoder_right_delta;
  g_rt.encoder_samples++;previous_left=left;previous_right=right;
  Lock();
  if(stop_latched){SpeedBench_Stop();MotorBench_Stop();osMessageQueueReset(Q_Path);stop_latched=0;}
  RejectBenchConflict();
  if(NavRuntime_WantsPoint() && osMessageQueueGet(Q_Path,&point,0,0)==osOK) {
   g_rt.path_get++;
   if(!NavRuntime_SetPoint(&point))g_rt.path_drop++;
  }
  {
   const IMU_Math *m=IMU_DriverSnapshot();
   input.now_ms=sampled_ms;input.now_us=sampled_us;input.imu_sequence=m->sample_seq;
   input.imu_age_ms=(Board_Micros()-m->timestamp_us)/1000U;
   input.imu_ready=m->calibrated && m->have_sample && m->integrate_ready && IMU_DriverStats()->state==7U;
   input.delta_count[0]=g_rt.encoder_left_delta;input.delta_count[1]=g_rt.encoder_right_delta;
   MotorBench_ReadSignedDuty(&input.applied_permille[0],&input.applied_permille[1]);
   input.gyro_z_rps=(m->gyro_dps[2]-m->bias_dps[2])*0.017453292519943295f;
   uint32_t linked=g_diag.bt_link_ok &&
       (uint32_t)(HAL_GetTick()-g_diag.bt_last_ack_ms)<APP_BT_ACK_TIMEOUT_MS;
   NavRuntime_Service(&input,command_epoch,linked,g_board_fault);
   Maze_Service(&command_epoch,&input);g_rt.epoch=command_epoch;
   if(!Maze_Busy() && !g_nav.armed && !NavRuntime_Active())SpeedBench_Service(command_epoch,&input,linked);
  }
  RejectBenchConflict();
  g_rt.nav_inhibited=!(g_nav.armed || g_nav.active);
  /* With ARM idle, do not consume a debugger publication arriving after
     the check above. The next control/command pass rejects that request. */
  if(!g_nav.armed)MotorBench_Service(command_epoch);
  ControlTrace_Record(&input);
  Unlock();End(0,t);Period(0,&next,10);
 }
}
static void Imu(void *arg) {
 uint32_t t,start,wait,hold;(void)arg;
 if(HAL_TIM_Base_Start_IT(&htim6)!=HAL_OK)Board_Fatal(100);
 /* Initialization is a state machine; 1 ms servicing until READY. */
 for(;;){
  if(IMU_DriverStats()->state==7U){osSemaphoreAcquire(imu_due,osWaitForever);g_rt.imu_wakes++;Lock();IMU_DriverTickISR();Unlock();}
  else osDelay(1);
  t=Begin(1);start=Board_Micros();
  if(osMutexAcquire(I2C_Mutex,10)!=osOK){g_rt.i2c_errors++;End(1,t);continue;}
  wait=Board_Micros()-start;if(wait>g_rt.i2c_wait_max_us)g_rt.i2c_wait_max_us=wait;start=Board_Micros();
  do {
   Lock();
   if(imu_command){uint32_t c=imu_command;imu_command=0;if(c==1)IMU_DriverZero();else if(c==2)IMU_DriverCalibrate();else IMU_DriverRetry();}
   IMU_DriverService();Unlock();
   if(IMU_DriverPending())osThreadFlagsWait(1,osFlagsWaitAny,1);
   if(Board_Micros()-start>15000U)Board_Fatal(0xE3); /* Never unlock an active transfer. */
  }while(IMU_DriverPending());
  if(hi2c1.State!=HAL_I2C_STATE_READY)Board_Fatal(0xE4);
  /* HAL completion precedes the final physical STOP on some paths. */
  while(__HAL_I2C_GET_FLAG(&hi2c1,I2C_FLAG_BUSY)){if(Board_Micros()-start>15000U)Board_Fatal(0xEC);osDelay(1);}
  hold=Board_Micros()-start;if(hold>g_rt.i2c_hold_max_us)g_rt.i2c_hold_max_us=hold;g_rt.i2c_completed=IMU_DriverStats()->completed;
  osMutexRelease(I2C_Mutex);End(1,t);
 }
}
static void Lidar(void *arg) {
 uint32_t t,i;(void)arg;
 for(;;){osThreadFlagsWait(1,osFlagsWaitAny,LidarLink_State()==6U?20U:1U);t=Begin(2);Lock();for(i=0;i<16;i++)LidarLink_Service();Unlock();End(2,t);}
}
static void Rx(void *arg) {
 uint32_t t;(void)arg;for(;;){osThreadFlagsWait(1,osFlagsWaitAny,250);t=Begin(3);Lock();Bluetooth_RxService();Unlock();End(3,t);}
}
static void Plan(void *arg) {
 NavCommand c;uint32_t t,i;int n;NavPose start;(void)arg;
 for(;;){if(osMessageQueueGet(Q_Cmd,&c,0,osWaitForever)!=osOK)continue;t=Begin(4);g_rt.cmd_get++;
  Lock();
  if(!RejectBenchConflict() && c.epoch==command_epoch && (c.type==NAV_TARGET || c.type==NAV_TURN)){
   start=NavRuntime_Pose();
   osMessageQueueReset(Q_Path);n=Nav_Path(start,&c,points,NAV_MAX_POINTS);
   if(n<0){g_rt.path_drop++;NavRuntime_Fail(NAV_RUN_PLAN_FAILED);stop_latched=1;}
   else {
    g_rt.generated_points=(uint32_t)n;
    for(i=0;i<(uint32_t)n;i++)if(osMessageQueuePut(Q_Path,&points[i],0,0)==osOK)g_rt.path_put++;
     else {g_rt.path_drop++;NavRuntime_Fail(NAV_RUN_PLAN_FAILED);stop_latched=1;break;}
    if(i!=(uint32_t)n || !NavRuntime_Start(&c,HAL_GetTick()))osMessageQueueReset(Q_Path);
   }
  }
  Unlock();End(4,t);
 }
}
static void Tx(void *arg) {
 uint32_t t,timeout=1U;(void)arg;
 for(;;){
  osThreadFlagsWait(1,osFlagsWaitAny,timeout);t=Begin(5);
  Lock();Bluetooth_Service();Diagnostics_Service(IMU_DriverStats()->completed,IMU_DriverStats()->fresh);
  timeout=Bluetooth_ServiceDelay();Unlock();End(5,t);
 }
}
static void Monitor(void *arg) {
 uint32_t next=osKernelGetTickCount(),t;(void)arg;
 for(;;){t=Begin(6);HAL_GPIO_TogglePin(GPIOA,GPIO_PIN_5);End(6,t);Period(6,&next,500);}
}
void RT_Start(void) {
 DriveConfig nav_config;
 const NavOutputHooks hooks={MotorBench_NavBegin,MotorBench_NavSet,MotorBench_Stop,
     NavMotorActive,MotorBench_OutputsIdle};
 const osMutexAttr_t ma={"I2C",osMutexPrioInherit,0,0},sa={"Snapshots",osMutexPrioInherit,0,0};
 const osMessageQueueAttr_t ql={.name="Q_Lidar"},qc={.name="Q_Cmd"},qp={.name="Q_Path"};
 const osThreadFunc_t fn[8]={Control,Imu,Lidar,Rx,Plan,Tx,Monitor,OLED_Task};
 const char *names[8]={"PIDPathTracking","IMU","Lidar","BluetoothRX","PathGeneration","BluetoothTX","Monitor","OLED"};
 const osPriority_t priorities[8]={osPriorityHigh1,osPriorityHigh,osPriorityAboveNormal,osPriorityAboveNormal1,osPriorityNormal,osPriorityBelowNormal1,osPriorityLow,osPriorityBelowNormal};
 const uint32_t stacks[8]={2560,1536,2048,2048,2048,2048,512,1536};unsigned i;osThreadAttr_t a={0};
 if(osKernelInitialize()!=osOK)Board_Fatal(0xE5);
 Q_Lidar=osMessageQueueNew(4,sizeof(LidarBlock),&ql);Q_Cmd=osMessageQueueNew(8,sizeof(NavCommand),&qc);Q_Path=osMessageQueueNew(64,sizeof(NavPoint),&qp);
 imu_due=osSemaphoreNew(1,0,0);I2C_Mutex=osMutexNew(&ma);app_mutex=osMutexNew(&sa);
 if(!Q_Lidar||!Q_Cmd||!Q_Path||!imu_due||!I2C_Mutex||!app_mutex)Board_Fatal(0xE6);
 Drive_DefaultConfig(&nav_config);
 nav_config.speed_limit_mps=NAV_CRUISE_MPS;
 if(!NavRuntime_Init(&nav_config,&hooks))Board_Fatal(0xED);
 g_rt.nav_inhibited=1;
 for(i=0;i<8;i++){a.name=names[i];a.priority=priorities[i];a.stack_size=stacks[i];threads[i]=osThreadNew(fn[i],0,&a);if(!threads[i])Board_Fatal(0xE7);}
 if(osKernelStart()!=osOK)Board_Fatal(0xE8);
 Board_Fatal(0xE9);
}
void vApplicationMallocFailedHook(void){Board_Fatal(0xEA);}
void vApplicationStackOverflowHook(TaskHandle_t task,char *name){(void)task;(void)name;Board_Fatal(0xEB);}

#include "oled.h"
#include "board.h"
#include "rt_app.h"
#include "roboConifg.h"

volatile OLED_Evidence g_oled;
volatile OLED_RetryEvidence g_oled_retry;
volatile I2C_LockEvidence g_i2c_lock_evidence;
static osThreadId_t oled_thread;
static volatile uint32_t owner,event,irq_error;
static uint8_t frame[OLED_FRAME_BYTES];
static uint32_t held_at,tx_at,needs_on;

int OLED_OwnsBus(void){return owner!=0U;}
void OLED_TxISR(void){
 if(!owner){g_oled.callbacks_without_owner++;return;}
 event=1;osThreadFlagsSet(oled_thread,2U);
}
void OLED_ErrorISR(void){
 if(!owner){g_oled.callbacks_without_owner++;return;}
 irq_error=hi2c1.ErrorCode;event=2;osThreadFlagsSet(oled_thread,2U);
}
static void Maximum(volatile uint32_t *value,uint32_t candidate){if(candidate>*value)*value=candidate;}
static void Recover(void){
 g_oled.recoveries++;
 /* Exclusively owned bus; no other task has an in-flight transaction. Reset
    disables I2C IRQs before clearing the peripheral and cancels this transfer. */
 if(Board_I2C_Reinit()!=HAL_OK)Board_Fatal(0xED);
}
static int Claim(void){
 uint32_t start=Board_Micros();
 if(osMutexAcquire(I2C_Mutex,10)!=osOK){g_oled.errors++;g_oled.last_error=0x10000U;return 0;}
 held_at=Board_Micros();Maximum(&g_oled.lock_wait_max_us,held_at-start);
 g_i2c_lock_evidence.transaction_sequence++;g_i2c_lock_evidence.held=1;
 g_i2c_lock_evidence.last_wait_us=held_at-start;
 Maximum(&g_i2c_lock_evidence.max_wait_us,held_at-start);
 owner=1;__DMB();
 if(hi2c1.State!=HAL_I2C_STATE_READY||__HAL_I2C_GET_FLAG(&hi2c1,I2C_FLAG_BUSY)){
  g_oled.bus_stuck++;g_oled.last_error=0x20000U;Board_Fatal(0xEE);
 }
 return 1;
}
static void Release(void){
 uint32_t start=Board_Micros(),held_us,inherited=0;osPriority_t priority;
 while(__HAL_I2C_GET_FLAG(&hi2c1,I2C_FLAG_BUSY)){
  if(Board_Micros()-start>2000U){g_oled.bus_stuck++;Board_Fatal(0xEF);}
 }
 if(hi2c1.State!=HAL_I2C_STATE_READY)Board_Fatal(0xF0);
 /* Observe the effective priority while ownership still exists. CMSIS maps
    this to uxTaskPriorityGet, including an inherited priority. No ISR calls,
    forced contention, sleeps or logging are added to the critical section. */
 priority=osThreadGetPriority(oled_thread);
 if(priority==osPriorityError)g_i2c_lock_evidence.priority_errors++;
 else {
  g_i2c_lock_evidence.owner_priority_before_release=(uint32_t)priority;
  Maximum(&g_i2c_lock_evidence.owner_priority_max,(uint32_t)priority);
  if(g_i2c_lock_evidence.base_priority && (uint32_t)priority>g_i2c_lock_evidence.base_priority){
   inherited=1;g_i2c_lock_evidence.inherit_observed++;
   g_i2c_lock_evidence.last_inherit_sequence=g_i2c_lock_evidence.transaction_sequence;
  }
 }
 held_us=Board_Micros()-held_at;Maximum(&g_oled.lock_hold_max_us,held_us);
 g_i2c_lock_evidence.last_hold_us=held_us;Maximum(&g_i2c_lock_evidence.max_hold_us,held_us);
 owner=0;__DMB();
 if(osMutexRelease(I2C_Mutex)!=osOK)Board_Fatal(0xF1);
 g_i2c_lock_evidence.held=0;
 g_i2c_lock_evidence.released_sequence=g_i2c_lock_evidence.transaction_sequence;
 priority=osThreadGetPriority(oled_thread);
 if(priority==osPriorityError)g_i2c_lock_evidence.priority_errors++;
 else {
  g_i2c_lock_evidence.priority_after_release=(uint32_t)priority;
  if(inherited && (uint32_t)priority==g_i2c_lock_evidence.base_priority)
   g_i2c_lock_evidence.restored_after_inherit++;
 }
}
static int Probe(uint8_t address){
 HAL_StatusTypeDef status;uint32_t error;
 if(!Claim())return -1;
 g_oled.probe_attempts++;
 status=HAL_I2C_IsDeviceReady(&hi2c1,(uint16_t)(address<<1),1,2);
 error=hi2c1.ErrorCode;
 /* A missing address is expected, counted separately from transfer faults. */
 if(status!=HAL_OK){
  if(status==HAL_ERROR && (error==HAL_I2C_ERROR_AF||error==HAL_I2C_ERROR_NONE))g_oled.probe_nacks++;
  else {g_oled.errors++;g_oled.last_error=error;Recover();Release();return -1;}
 }
 Release();return status==HAL_OK;
}
static int Write(const uint8_t *data,uint16_t length){
 HAL_StatusTypeDef status;uint32_t started,error=0;int ok;
 if(!Claim())return 0;
 osThreadFlagsClear(2U);event=0;irq_error=0;started=Board_Micros();tx_at=started;
 g_oled.transfers_started++;
 status=HAL_I2C_Master_Transmit_IT(&hi2c1,(uint16_t)(g_oled.address<<1),(uint8_t *)data,length);
 if(status==HAL_OK){
  /* Callback can precede the wait: the flag remains latched. */
  while(!event && Board_Micros()-started<4000U)(void)osThreadFlagsWait(2U,osFlagsWaitAny,1);
  if(!event){g_oled.timeouts++;error=HAL_I2C_ERROR_TIMEOUT;}
  else if(event==2U)error=irq_error?irq_error:HAL_I2C_ERROR_BERR;
 }else error=hi2c1.ErrorCode?hi2c1.ErrorCode:0x40000U;
 ok=(status==HAL_OK&&event==1U&&!error);
 if(ok){g_oled.completed++;g_oled.bytes+=length;Maximum(&g_oled.tx_max_us,Board_Micros()-tx_at);}
 else {g_oled.errors++;g_oled.last_error=error;if(error&HAL_I2C_ERROR_AF)g_oled.nacks++;Recover();}
 /* Keep caller's buffer alive and mutex held through completion or reset,
    then READY and physical STOP/BUSY checks. ISR never releases this mutex. */
 Release();return ok;
}
static int Init(void){
 static const uint8_t init[]={0x00,0xae,0xd5,0x80,0xa8,0x3f,0xd3,0x00,0x40,
  0x8d,0x14,0x20,0x02,0xa1,0xc8,0xda,0x12,0x81,0x3f,0xd9,0xf1,0xdb,0x20,0xa4,0xa6,0x2e};
 /* SSD1306/SSD1315 compatible 128x64 page mode, candidate profile only.
    0x3c/0x3d ACK is NOT a controller identity read. Screen stays off until
    the first complete frame has been written. Contrast is deliberately low. */
 g_oled.profile=1;g_oled.init_runs++;needs_on=1;
 return Write(init,sizeof(init));
}
static int Refresh(void){
 OLED_Model model;uint32_t i,start=Board_Micros();uint8_t p[4],d[OLED_CHUNK_BYTES+1U];
 RT_DisplaySnapshot(&model);model.frame=g_oled.frames;
 OLED_Render(frame,&model,g_oled.frames<100U);
 for(i=0;i<OLED_FRAME_BYTES/OLED_CHUNK_BYTES;i++){
  if(!OLED_Block(frame,i,p,sizeof(p),d,sizeof(d)))Board_Fatal(0xF2);
  if(!Write(p,sizeof(p))||!Write(d,sizeof(d)))return 0;
 }
 Maximum(&g_oled.frame_max_us,Board_Micros()-start);g_oled.frames++;return 1;
}
static int DisplayFrame(void){
 static const uint8_t on[]={0,0xaf};
 if(!Refresh())return 0;
 /* Init turns the panel off on EVERY restart, not only at frames==0. */
 if(needs_on){if(!Write(on,sizeof(on)))return 0;needs_on=0;}
 return 1;
}
static void Failed(void){
 uint32_t now=osKernelGetTickCount();
 g_oled.state=OLED_FAULT;g_oled_retry.healthy_frames=0;
 g_oled_retry.last_failure_ms=now;g_oled_retry.failures++;
 /* At most three restarts, waiting 250/500/1000 ms without the I2C mutex.
    Do not clear the original errors or claim recovery before a full redraw. */
 if(g_oled_retry.failures<=3U)
  g_oled_retry.next_retry_ms=now+(250U<<(g_oled_retry.failures-1U));
 else {g_oled_retry.next_retry_ms=0;g_oled_retry.exhausted++;}
}
static int RetryDue(void){
 return g_oled.state==OLED_FAULT &&
  (g_oled.address==0x3cU||g_oled.address==0x3dU) &&
  g_oled_retry.failures>0U && g_oled_retry.failures<=3U &&
  (int32_t)(osKernelGetTickCount()-g_oled_retry.next_retry_ms)>=0;
}
static void Healthy(void){
 if(g_oled_retry.healthy_frames<20U)g_oled_retry.healthy_frames++;
 /* A single successful retry does not replenish the budget in a noisy loop. */
 if(g_oled_retry.healthy_frames>=20U)g_oled_retry.failures=0;
}
void OLED_Task(void *arg){
 uint32_t next,start,period;int a,b;osPriority_t priority;(void)arg;
 oled_thread=osThreadGetId();g_i2c_lock_evidence.version=1;
 priority=osThreadGetPriority(oled_thread);
 if(priority==osPriorityError)g_i2c_lock_evidence.priority_errors++;
 else g_i2c_lock_evidence.base_priority=(uint32_t)priority;
 g_oled.state=OLED_WAIT;osDelay(500);
 g_oled.state=OLED_PROBING;a=Probe(0x3c);b=a<0?-1:Probe(0x3d);
 if(a>0)g_oled.probe_mask|=1U;
 if(b>0)g_oled.probe_mask|=2U;
 if(a<0||b<0)Failed();
 else if(!a&&!b)g_oled.state=OLED_ABSENT;
 else if(a&&b)g_oled.state=OLED_AMBIGUOUS;
 else {g_oled.address=a?0x3c:0x3d;g_oled.state=OLED_INITIALIZING;
  if(Init())g_oled.state=OLED_READY;else Failed();}
 next=osKernelGetTickCount();
 for(;;){
  start=Board_Micros();period=start-g_oled.last_us;
  if(g_oled.calls){if(period<g_oled.min_period_us)g_oled.min_period_us=period;Maximum(&g_oled.max_period_us,period);}
  else g_oled.min_period_us=0xffffffffU;
  g_oled.last_us=start;g_oled.calls++;
  if(g_oled.state==OLED_READY){
   if(DisplayFrame())Healthy();else Failed();
  }else if(RetryDue()){
   g_oled_retry.attempts++;g_oled.state=OLED_INITIALIZING;
   if(Init()&&DisplayFrame()){
    g_oled.state=OLED_READY;g_oled_retry.successes++;
    g_oled_retry.last_success_ms=osKernelGetTickCount();Healthy();
   }else Failed();
  }
  Maximum(&g_oled.max_duration_us,Board_Micros()-start);
  g_oled.stack_free=osThreadGetStackSpace(oled_thread);
  next+=50U;if((int32_t)(osKernelGetTickCount()-next)>=0){g_oled.late++;next=osKernelGetTickCount()+50U;}
  osDelayUntil(next);
 }
}

#ifndef RT_APP_H
#define RT_APP_H
#include "cmsis_os2.h"
#include "nav_core.h"
#include "oled_frame.h"
typedef struct { uint32_t sequence,stamp_us,half,length; } LidarBlock;
typedef struct { uint32_t calls,last_us,min_period_us,max_period_us,max_duration_us,late,stack_free; } TaskTiming;
typedef struct {
 TaskTiming task[7];
 uint32_t timer_events,imu_wakes,sem_overflow,lidar_put,lidar_get,lidar_drop;
 uint32_t cmd_put,cmd_get,cmd_drop,path_put,path_get,path_drop,stops,epoch;
 uint32_t i2c_wait_max_us,i2c_hold_max_us,i2c_completed,i2c_errors;
 uint32_t generated_points,nav_inhibited;
 /* Signed totals stored modulo 2^32 to avoid signed-overflow UB. No scale/sign
    calibration is applied: these are raw TI12 counts for hand-turn tests. */
 uint32_t encoder_samples,encoder_left_raw,encoder_right_raw;
 int32_t encoder_left_delta,encoder_right_delta;
 uint32_t encoder_left_total,encoder_right_total;
} RuntimeEvidence;
extern volatile RuntimeEvidence g_rt;
extern osMessageQueueId_t Q_Lidar,Q_Cmd,Q_Path;
extern osMutexId_t I2C_Mutex;
void RT_Start(void);
void RT_TimerISR(void);
void RT_LidarISR(uint32_t sequence,uint32_t stamp,uint32_t half);
int RT_LidarGet(LidarBlock *out);
void RT_BluetoothISR(void);
void RT_TxISR(void);
void RT_ImuCompleteISR(void);
void RT_Submit(const NavCommand *cmd);
/* Bluetooth ARM frame dispatcher holds Snapshots, as for RT_Submit. Returns
   acceptance only; ARM resets start pose and never starts the motors. */
int RT_ArmNavigation(uint32_t epoch,const NavPose *origin,uint32_t run_ms);
void RT_ImuCommand(uint32_t command);
void RT_DisplaySnapshot(OLED_Model *model);
#endif

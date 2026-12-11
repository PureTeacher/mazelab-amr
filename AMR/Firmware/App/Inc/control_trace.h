#ifndef CONTROL_TRACE_H
#define CONTROL_TRACE_H
#include "drive_control.h"
#define CONTROL_TRACE_CAPACITY 256U
/* Wire schema 1: 10 unsigned, 13 signed, then 5 unsigned 32-bit words. */
typedef struct {
 uint32_t schema,session,fw_version,boot_seq,sample_seq,epoch,state,fault,dt_us,imu_age_us;
 int32_t left_delta,right_delta,left_mmps,right_mmps,target_left_mmps,target_right_mmps;
 int32_t pwm_left_permille,pwm_right_permille,x_mm,y_mm,theta_mrad,goal_x_mm,goal_y_mm;
 uint32_t motor_active,outputs_idle,nav_inhibited,path_remaining,points_reached;
} ControlTelemetry;
typedef struct {
 ControlTelemetry value;
 int32_t raw_left_mmps,raw_right_mmps,request_left_permille,request_right_permille;
 int32_t integral_left_milli,integral_right_milli;
 uint32_t flags;
} ControlTraceSample;
typedef struct {
 uint32_t schema,capacity,capture_id,count,head,overwritten,frozen,last_mode;
 ControlTraceSample samples[CONTROL_TRACE_CAPACITY];
} ControlTrace;
extern volatile ControlTelemetry g_control_snapshot;
extern volatile ControlTrace g_control_trace;
/* Called once per Control cycle, under app snapshot mutex, after guard service. */
void ControlTrace_Record(const DriveInput *input);
#endif

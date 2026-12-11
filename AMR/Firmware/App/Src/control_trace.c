#include "control_trace.h"
#include "boot_record.h"
#include "motor_bench.h"
#include "speed_bench.h"
#include "nav_runtime.h"
#include "rt_app.h"
#include "roboConifg.h"
#include <math.h>
#include <string.h>
volatile ControlTelemetry g_control_snapshot;
volatile ControlTrace g_control_trace;
typedef char ControlWireSize[(sizeof(ControlTelemetry)==112U)?1:-1];
typedef char ControlSampleSize[(sizeof(ControlTraceSample)==140U)?1:-1];
void ControlTrace_Record(const DriveInput *in)
{
 static uint32_t last_us,sequence,was_active,mode;
 ControlTraceSample s;ControlTelemetry *v=&s.value;DriveConfig cfg;
 uint32_t active=g_motor.active,dt=sequence?in->now_us-last_us:0U;
 memset(&s,0,sizeof(s));Drive_DefaultConfig(&cfg);
 v->schema=1;v->fw_version=APP_FW_VERSION;v->boot_seq=g_boot.boot_seq;
 v->sample_seq=++sequence;v->epoch=g_rt.epoch;v->dt_us=dt;
 v->imu_age_us=in->imu_age_ms>4294967U?0xFFFFFFFFU:in->imu_age_ms*1000U;
 v->left_delta=in->delta_count[0];v->right_delta=in->delta_count[1];
 if(dt && dt<=30000U){
  s.raw_left_mmps=(int32_t)lroundf(in->delta_count[0]*cfg.metres_per_count[0]*cfg.encoder_forward_sign[0]*1.0e9f/dt);
  s.raw_right_mmps=(int32_t)lroundf(in->delta_count[1]*cfg.metres_per_count[1]*cfg.encoder_forward_sign[1]*1.0e9f/dt);
 }
 if(g_speed.active)mode=1U;
 else if(g_nav.active || (!active && g_nav.armed))mode=2U;
 else if(active && !was_active)mode=0U;
 if(mode==1U){
  const DriveController *d=SpeedBench_Controller();
  v->state=g_speed.state;v->fault=g_speed.last_fault;
  v->left_mmps=g_speed.measured_left_mmps;v->right_mmps=g_speed.measured_right_mmps;
  v->target_left_mmps=g_speed.active?g_speed.target_left_mmps:0;
  v->target_right_mmps=g_speed.active?g_speed.target_right_mmps:0;
  v->x_mm=(int32_t)lroundf(d->pose.x*1000.0f);v->y_mm=(int32_t)lroundf(d->pose.y*1000.0f);
  v->theta_mrad=(int32_t)lroundf(d->pose.theta*1000.0f);
  s.request_left_permille=g_speed.request_left_permille;s.request_right_permille=g_speed.request_right_permille;
  s.integral_left_milli=(int32_t)lroundf(d->wheel[0].integral*d->wheel[0].ki*1000.0f);
  s.integral_right_milli=(int32_t)lroundf(d->wheel[1].integral*d->wheel[1].ki*1000.0f);
 }else{
  v->state=g_nav.state;v->fault=g_nav.fault;
  v->left_mmps=g_nav.measured_left_mmps;v->right_mmps=g_nav.measured_right_mmps;
  v->target_left_mmps=g_nav.requested_left_mmps;v->target_right_mmps=g_nav.requested_right_mmps;
  v->x_mm=g_nav.x_mm;v->y_mm=g_nav.y_mm;
  v->theta_mrad=(int32_t)lroundf(g_nav.heading_mdeg*0.01745329252f);
  v->goal_x_mm=g_nav.target_x_mm;v->goal_y_mm=g_nav.target_y_mm;v->points_reached=g_nav.points_reached;
  s.request_left_permille=g_nav.output_left_permille;s.request_right_permille=g_nav.output_right_permille;
 }
 MotorBench_ReadSignedDuty(&v->pwm_left_permille,&v->pwm_right_permille);
 v->motor_active=active;v->outputs_idle=MotorBench_OutputsIdle();v->nav_inhibited=g_rt.nav_inhibited;
 v->path_remaining=Q_Path?osMessageQueueGetCount(Q_Path):0U;
 s.flags=mode|((s.request_left_permille>=800 || s.request_left_permille<=-800)?4U:0U)|
              ((s.request_right_permille>=800 || s.request_right_permille<=-800)?8U:0U);
 g_control_snapshot=*v;
 if(active && !was_active){
  g_control_trace.schema=1;g_control_trace.capacity=CONTROL_TRACE_CAPACITY;g_control_trace.capture_id++;
  g_control_trace.count=g_control_trace.head=g_control_trace.overwritten=g_control_trace.frozen=0;
 }
 if(active || was_active){
  uint32_t head=g_control_trace.head;
  g_control_trace.samples[head]=s;g_control_trace.head=(head+1U)%CONTROL_TRACE_CAPACITY;
  if(g_control_trace.count<CONTROL_TRACE_CAPACITY)g_control_trace.count++;else g_control_trace.overwritten++;
  g_control_trace.last_mode=mode;
  if(!active)g_control_trace.frozen=1;
 }
 Boot_RecordMotor(active,g_rt.epoch,in->now_ms);
 last_us=in->now_us;was_active=active;
}

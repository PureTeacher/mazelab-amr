#include "speed_bench.h"
#include "motor_bench.h"
#include "board.h"
#include <math.h>

volatile SpeedRequest g_speed_request;
volatile SpeedEvidence g_speed;
static DriveController drive;
const DriveController *SpeedBench_Controller(void){return &drive;}
/* Initial feedforward informed by 2000B raised-wheel observations, NOT a
   calibrated motor model. 80% is the user's ceiling, never a fixed command. */
enum { SPEED_LINK_LOST=100,SPEED_MOTOR_STOPPED,SPEED_CONFLICT,SPEED_REQUEST_BAD };

static void Publish(const DriveInput *in)
{
    g_speed.state=drive.state;g_speed.updates=drive.updates;
    g_speed.measured_left_mmps=(int32_t)lroundf(drive.measured_mps[0]*1000.0f);
    g_speed.measured_right_mmps=(int32_t)lroundf(drive.measured_mps[1]*1000.0f);
    g_speed.request_left_permille=drive.electrical_permille[0];
    g_speed.request_right_permille=drive.electrical_permille[1];
    if(in){g_speed.imu_age_ms=in->imu_age_ms;g_speed.imu_sequence=in->imu_sequence;}
}
static void Finish(uint32_t fault,uint32_t complete)
{
    MotorBench_Stop();Drive_Stop(&drive,drive.epoch+1U);g_speed.active=0;
    if(fault){g_speed.faults++;g_speed.last_fault=fault;drive.state=DRIVE_FAULT;}
    else if(complete){g_speed.completed++;drive.state=DRIVE_DONE;}
    Publish(0);
}
void SpeedBench_Stop(void)
{
    /* Consume a pending start too. STOP must never leave a future activation. */
    if(g_speed_request.commit)g_speed.last_sequence=g_speed_request.commit;
    g_speed_request.commit=0;__DMB();
    if(g_speed.active){g_speed.cancelled++;Finish(0,0);}
}
static int RequestValid(const SpeedRequest *r,uint32_t sequence,uint32_t epoch)
{
    int32_t v=r->left_mmps?r->left_mmps:r->right_mmps;
    return r->token==SPEED_REQUEST_TOKEN && r->seal==(sequence^SPEED_REQUEST_TOKEN) &&
        r->epoch==epoch && ((r->left_mmps==0)!=(r->right_mmps==0) ||
                           (r->left_mmps!=0 && r->left_mmps==r->right_mmps)) &&
        v>=-240 && v<=240 && (v<=-20 || v>=20) &&
        r->duration_ms>=500U && r->duration_ms<=3000U &&
        ((v>=-120 && v<=120) || r->duration_ms<=2000U);
}
void SpeedBench_Service(uint32_t epoch,const DriveInput *in,uint32_t link_ok)
{
    SpeedRequest r;DriveConfig config;uint32_t sequence=g_speed_request.commit;
    if(sequence && sequence!=g_speed.last_sequence){
        r=g_speed_request;__DMB();
        if(sequence!=g_speed_request.commit)return; /* incomplete host publication */
        g_speed.last_sequence=sequence;g_speed_request.commit=0;
        if(!in || !RequestValid(&r,sequence,epoch) || g_speed.active ||
           g_board_fault || !link_ok || g_motor_request.commit || !MotorBench_OutputsIdle()){
            g_speed.rejected++;MotorBench_Stop();
            if(g_speed.active)Finish(SPEED_CONFLICT,0);
            else g_speed.last_fault=SPEED_REQUEST_BAD;
            return;
        }
        /* Explicit request is the only reset of the controller/fault latch.
           No startup motion and no automatic restart after a failed test. */
        Drive_DefaultConfig(&config);
        config.speed_limit_mps=0.24f;
        if(!Drive_Init(&drive,&config,(NavPose){0,0,1.5707963268f}) ||
           !Drive_Update(&drive,in) ||
           !Drive_SpeedStart(&drive,1U,r.left_mmps/1000.0f,r.right_mmps/1000.0f,r.duration_ms) ||
           !(r.left_mmps && r.right_mmps?MotorBench_NavBegin(r.duration_ms):
               MotorBench_ClosedBegin(r.left_mmps?0U:1U,r.duration_ms))){
            g_speed.rejected++;Finish(drive.fault?drive.fault:SPEED_MOTOR_STOPPED,0);return;
        }
        g_speed.active=1;g_speed.accepted++;g_speed.last_fault=0;
        g_speed.epoch=epoch;g_speed.started_ms=in->now_ms;g_speed.duration_ms=r.duration_ms;
        g_speed.target_left_mmps=r.left_mmps;g_speed.target_right_mmps=r.right_mmps;
        Publish(in);return; /* first input primes time; update next 10 ms tick */
    }
    if(!g_speed.active)return;
    if(epoch!=g_speed.epoch){g_speed.cancelled++;Finish(0,0);return;}
    if(!link_ok){Finish(SPEED_LINK_LOST,0);return;}
    if(!in){Finish(DRIVE_BAD_TIME,0);return;}
    if(g_board_fault){Finish(SPEED_MOTOR_STOPPED,0);return;}
    if(g_motor_request.commit){Finish(SPEED_CONFLICT,0);return;}
    if(!g_motor.active){
        /* TIM7 may hit the same absolute deadline before Control runs. */
        if((uint32_t)(in->now_ms-g_speed.started_ms)>=g_speed.duration_ms)Finish(0,1);
        else Finish(SPEED_MOTOR_STOPPED,0);
        return;
    }
    if(!Drive_Update(&drive,in)){Finish(drive.fault,0);Publish(in);return;}
    if(drive.state==DRIVE_DONE){Finish(0,1);Publish(in);return;}
    if(!MotorBench_ClosedSet(drive.electrical_permille[0],drive.electrical_permille[1])){
        Finish(SPEED_MOTOR_STOPPED,0);return;
    }
    Publish(in);
}

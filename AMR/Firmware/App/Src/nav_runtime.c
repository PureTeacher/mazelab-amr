#include "nav_runtime.h"
#include <math.h>
#include <string.h>

volatile NavEvidence g_nav;
static DriveController drive;
static DriveConfig settings;
static NavOutputHooks output;
static DriveInput last_input;
static uint32_t ready,have_input,current_epoch;
static int MotionCommand(const NavCommand *c) {
    return c && (c->type==NAV_TARGET || c->type==NAV_TURN);
}

static void Publish(void) {
    g_nav.state=drive.state;g_nav.updates=drive.updates;
    g_nav.points_reached=drive.points_reached;
    g_nav.x_mm=(int32_t)lroundf(drive.pose.x*1000.0f);
    g_nav.y_mm=(int32_t)lroundf(drive.pose.y*1000.0f);
    g_nav.heading_mdeg=(int32_t)lroundf(drive.pose.theta*57295.779513f);
    g_nav.measured_left_mmps=(int32_t)lroundf(drive.measured_mps[0]*1000);
    g_nav.measured_right_mmps=(int32_t)lroundf(drive.measured_mps[1]*1000);
    g_nav.requested_left_mmps=(int32_t)lroundf(drive.requested_mps[0]*1000);
    g_nav.requested_right_mmps=(int32_t)lroundf(drive.requested_mps[1]*1000);
    g_nav.output_left_permille=drive.electrical_permille[0];
    g_nav.output_right_permille=drive.electrical_permille[1];
    if(have_input){g_nav.imu_age_ms=last_input.imu_age_ms;g_nav.imu_sequence=last_input.imu_sequence;}
}
static void Finish(uint32_t reason,uint32_t complete) {
    if(g_nav.active && output.stop)output.stop();
    g_nav.active=g_nav.armed=0;
    Drive_Stop(&drive,current_epoch);
    if(reason){g_nav.fault=reason;g_nav.faults++;drive.state=DRIVE_FAULT;}
    else if(complete){g_nav.completed++;drive.state=DRIVE_DONE;}
    Publish();
}
int NavRuntime_Init(const DriveConfig *config,const NavOutputHooks *hooks) {
    if(ready && g_nav.active && output.stop)output.stop();
    ready=have_input=current_epoch=0;memset((void*)&g_nav,0,sizeof(g_nav));
    memset(&drive,0,sizeof(drive));memset(&output,0,sizeof(output));
    if(!hooks || !hooks->begin || !hooks->set || !hooks->stop || !hooks->active || !hooks->idle ||
       !Drive_Init(&drive,config,(NavPose){0,0,1.5707963268f}))return 0;
    settings=*config;output=*hooks;ready=1;Publish();return 1;
}
int NavRuntime_Arm(uint32_t epoch,const NavPose *origin,uint32_t run_ms,uint32_t now) {
    DriveConfig c=settings;DriveInput prime=last_input;
    if(!ready || !origin || g_nav.active || !output.idle() || epoch!=current_epoch ||
       run_ms<1000 || run_ms>60000 || !have_input || !g_nav.pose_valid ||
       (uint32_t)(now-last_input.now_ms)>30 || last_input.imu_age_ms>30 ||
       last_input.delta_count[0] || last_input.delta_count[1] ||
       fabsf(drive.measured_mps[0])>.01f || fabsf(drive.measured_mps[1])>.01f ||
       !isfinite(origin->x) || !isfinite(origin->y) || !isfinite(origin->theta) ||
       fabsf(origin->x)>3 || fabsf(origin->y)>3 || fabsf(origin->theta)>6.283186f) {
        g_nav.armed=0;g_nav.rejected++;g_nav.fault=NAV_RUN_BAD_ARM;return 0;
    }
    c.run_limit_ms=run_ms;
    if(!Drive_Init(&drive,&c,*origin) || !Drive_Update(&drive,&prime)) {
        g_nav.armed=0;g_nav.pose_valid=0;g_nav.rejected++;g_nav.fault=NAV_RUN_BAD_ARM;return 0;
    }
    g_nav.armed=1;g_nav.arm_epoch=epoch;g_nav.arm_started_ms=now;
    g_nav.run_limit_ms=run_ms;g_nav.fault=0;g_nav.points_taken=0;
    Publish();return 1;
}
void NavRuntime_RevokeArm(void){g_nav.armed=0;}
void NavRuntime_OnCommand(const NavCommand *c) {
    uint32_t was_active;
    if(!ready || !c)return;
    was_active=g_nav.active;current_epoch=c->epoch;
    if(was_active){g_nav.cancelled++;Finish(0,0);}
    /* Only the first motion command after ARM consumes the one-shot preparation. */
    if(!MotionCommand(c) || was_active || !g_nav.armed ||
       c->epoch!=g_nav.arm_epoch+1U || !output.idle())g_nav.armed=0;
    g_nav.epoch=current_epoch;
}
NavPose NavRuntime_Pose(void){return drive.pose;}
int NavRuntime_Start(const NavCommand *c,uint32_t now) {
    if(!ready || !MotionCommand(c) || !isfinite(c->x) || !isfinite(c->y) ||
       (c->type==NAV_TARGET && (fabsf(c->x)>3 || fabsf(c->y)>3)) ||
       (c->type==NAV_TURN && (fabsf(c->x)!=90.0f || c->y!=0)) || !g_nav.armed || g_nav.active ||
       c->epoch!=current_epoch || c->epoch!=g_nav.arm_epoch+1U ||
       (uint32_t)(now-g_nav.arm_started_ms)>=30000 || !output.idle() ||
       !have_input || !g_nav.pose_valid || (uint32_t)(now-last_input.now_ms)>30) {
        g_nav.armed=0;g_nav.rejected++;g_nav.fault=NAV_RUN_BAD_TARGET;return 0;
    }
    g_nav.armed=0;
    /* The controller rejects epoch zero; rollover therefore remains stopped. */
    drive.epoch=c->epoch-1U;
    if(!Drive_Start(&drive,c->epoch) || !output.begin(g_nav.run_limit_ms)) {
        output.stop();Finish(NAV_RUN_MOTOR_STOPPED,0);return 0;
    }
    g_nav.active=1;g_nav.accepted++;g_nav.started_ms=now;g_nav.fault=0;
    g_nav.target_x_mm=(int32_t)lroundf((c->type==NAV_TURN?drive.pose.x:c->x)*1000);
    g_nav.target_y_mm=(int32_t)lroundf((c->type==NAV_TURN?drive.pose.y:c->y)*1000);
    Publish();return 1;
}
void NavRuntime_MazeLimit(float forward_limit){
    drive.maze_hold=0;
    drive.maze_forward_limit=fmaxf(0,fminf(MAZE_CRUISE_MPS,forward_limit));
}
void NavRuntime_HoldForScan(void){
    if(!g_nav.active)return;
    drive.maze_hold=1;
    if(!output.set(0,0))Finish(NAV_RUN_MOTOR_STOPPED,0);
}
/* Keep the active lease, estimator, PI state and slew across an observed cell. */
void NavRuntime_CorrectMazePose(NavPose correction){
    if(!g_nav.active || drive.state!=DRIVE_TRACKING || drive.point.corner!=NAV_POINT_CELL)return;
    drive.pose.x+=correction.x;drive.pose.y+=correction.y;
    drive.pose.theta=Nav_Wrap(drive.pose.theta+correction.theta);
}
int NavRuntime_ContinueCell(const NavPoint *p,NavPose correction){
    if(!g_nav.active || drive.state!=DRIVE_TRACKING || drive.point.corner!=NAV_POINT_CELL ||
       p->epoch!=current_epoch || p->corner!=NAV_POINT_CELL || !p->last)return 0;
    NavRuntime_CorrectMazePose(correction);
    float angle=fabsf(Nav_Wrap(p->heading-drive.point.heading));
    drive.rolling_corner_ms=angle>1.5f && angle<1.65f?800U:0;
    drive.point=*p;drive.points_reached++;g_nav.points_taken++;
    g_nav.target_x_mm=(int32_t)lroundf(1000*p->x);
    g_nav.target_y_mm=(int32_t)lroundf(1000*p->y);
    Publish();return 1;
}
int NavRuntime_WantsPoint(void){return g_nav.active && drive.state==DRIVE_WAIT_POINT;}
int NavRuntime_SetPoint(const NavPoint *p) {
    if(!p || p->epoch!=current_epoch){g_nav.stale_points++;return 0;}
    if(!NavRuntime_WantsPoint() || !Drive_SetPoint(&drive,p))return 0;
    g_nav.points_taken++;Publish();return 1;
}
uint32_t NavRuntime_Active(void){return g_nav.active;}
void NavRuntime_Fail(uint32_t reason){if(ready)Finish(reason,0);}
int NavRuntime_RejectConflict(uint32_t competing) {
    if(!ready || !competing || (!g_nav.armed && !g_nav.active))return 0;
    Finish(NAV_RUN_CONFLICT,0);return 1;
}
void NavRuntime_Service(const DriveInput *in,uint32_t epoch,uint32_t link_ok,uint32_t board_fault) {
    if(!ready)return;
    if(g_nav.armed && (!link_ok || board_fault || !output.idle() || !in ||
       (uint32_t)(in->now_ms-g_nav.arm_started_ms)>=30000))g_nav.armed=0;
    if(g_nav.active) {
        if(epoch!=current_epoch){current_epoch=epoch;g_nav.cancelled++;Finish(0,0);return;}
        /* The planner published the entire path before Start. An accepted
           autonomous job uses local sensors, queue and a fixed motor lease;
           telemetry/ACK availability must not become a navigation input.
           A new command epoch (including explicit STOP) still cancels it. */
        if(board_fault || !output.active()){Finish(NAV_RUN_MOTOR_STOPPED,0);return;}
    } else current_epoch=epoch;
    if(!in){if(g_nav.active)Finish(DRIVE_BAD_TIME,0);g_nav.pose_valid=0;return;}
    last_input=*in;have_input=1;
    /* IMU startup/recovery may re-prime an idle estimator, never an active run.
       ARM subsequently sets a measured start pose before accepting TARGET. */
    if(!g_nav.active && drive.state==DRIVE_FAULT && in->imu_ready && in->imu_age_ms<=30) {
        NavPose saved=drive.pose;Drive_Init(&drive,&settings,saved);
    }
    if(!Drive_Update(&drive,in)) {
        g_nav.pose_valid=0;g_nav.armed=0;
        if(g_nav.active)Finish(drive.fault,0);else Publish();return;
    }
    g_nav.pose_valid=1;
    if(g_nav.active) {
        if(drive.state==DRIVE_DONE){Finish(0,1);return;}
        if(!output.set(drive.electrical_permille[0],drive.electrical_permille[1])) {
            Finish(NAV_RUN_MOTOR_STOPPED,0);return;
        }
    }
    Publish();
}

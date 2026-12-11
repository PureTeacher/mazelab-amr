#include "nav_runtime.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do {checks++;if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static uint32_t now,enabled,lease_start,lease_ms,begins,stops;
static int32_t applied[2];
static int Begin(uint32_t ms){if(enabled)return 0;enabled=1;lease_start=now;lease_ms=ms;begins++;return 1;}
static int Set(int32_t l,int32_t r){CHECK(abs(l)<=800 && abs(r)<=800);if(!enabled)return 0;applied[0]=l;applied[1]=r;return 1;}
static void Stop(void){enabled=0;applied[0]=applied[1]=0;stops++;}
static uint32_t Active(void){return enabled;}
static uint32_t Idle(void){return !enabled && !applied[0] && !applied[1];}
static const NavOutputHooks hooks={Begin,Set,Stop,Active,Idle};
static DriveConfig Config(void) {
    DriveConfig c={{.6f/4623,.6f/4618},{1,-1},{-1,1},.165f,.7f,NAV_CRUISE_MPS,
        1800,1200,800,60000,{0,0},{0,0}};return c;
}
static DriveInput Input(int l,int r) {
    DriveInput in={0};in.now_ms=now;in.imu_sequence=now/10+1;in.imu_ready=1;
    in.delta_count[0]=l;in.delta_count[1]=r;return in;
}
static void Reset(void) {
    DriveConfig c=Config();DriveInput in;
    Stop();now=1000;begins=stops=0;CHECK(NavRuntime_Init(&c,&hooks));
    in=Input(0,0);NavRuntime_Service(&in,0,1,0);CHECK(!g_nav.active && !g_nav.armed);
}
static void Tick(int l,int r,uint32_t epoch,uint32_t link,uint32_t fault) {
    DriveInput in;now+=10;in=Input(l,r);NavRuntime_Service(&in,epoch,link,fault);
}
static void Arm(void) {
    NavPose origin={0,0,1.5707963268f};CHECK(NavRuntime_Arm(0,&origin,60000,now));
    CHECK(g_nav.armed && !g_nav.active && !begins && Idle());
}
static void Target(void) {
    NavCommand c={1,NAV_TARGET,0,1.4f};NavRuntime_OnCommand(&c);
    CHECK(NavRuntime_Start(&c,now));CHECK(g_nav.active && !g_nav.armed && begins==1);
}
static void Gates(void) {
    NavCommand c={1,NAV_TARGET,0,1.4f},stop={2,NAV_STOP,0,0};
    NavPose origin={0,0,1.5707963f};NavPoint p={1,0,.1f,1.5707963f,0,0,0};unsigned i;
    Reset();NavRuntime_OnCommand(&c);CHECK(!NavRuntime_Start(&c,now));CHECK(Idle() && !begins);
    Reset();CHECK(!NavRuntime_Arm(1,&origin,60000,now));
    CHECK(!NavRuntime_Arm(0,&origin,60001,now));CHECK(!NavRuntime_Arm(0,&origin,999,now));
    origin.x=NAN;CHECK(!NavRuntime_Arm(0,&origin,60000,now));origin.x=0;
    Reset();now+=31;CHECK(!NavRuntime_Arm(0,&origin,60000,now));
    Reset();Tick(1,0,0,1,0);CHECK(!NavRuntime_Arm(0,&origin,60000,now));
    Reset();Arm();NavRuntime_OnCommand(&stop);CHECK(!g_nav.armed && Idle());
    Reset();Arm();Tick(0,0,0,0,0);CHECK(!g_nav.armed && Idle());
    Reset();Arm();for(i=0;i<3000;i++)Tick(0,0,0,1,0);CHECK(!g_nav.armed);
    Reset();Arm();c.epoch=2;NavRuntime_OnCommand(&c);CHECK(!NavRuntime_Start(&c,now));CHECK(Idle());c.epoch=1;
    Reset();Arm();Target();CHECK(NavRuntime_WantsPoint());
    p.epoch=0;CHECK(!NavRuntime_SetPoint(&p));CHECK(g_nav.stale_points==1);p.epoch=1;
    CHECK(NavRuntime_SetPoint(&p));Tick(0,0,1,1,0);CHECK(!Idle());
    NavRuntime_OnCommand(&stop);CHECK(Idle() && !g_nav.active && !g_nav.armed && g_nav.cancelled==1);
    c.epoch=3;NavRuntime_OnCommand(&c);CHECK(!NavRuntime_Start(&c,now));CHECK(Idle());
    Reset();Arm();Target();NavRuntime_OnCommand(&stop);Tick(0,0,2,1,0);
    CHECK(!g_nav.active && Idle());CHECK(NavRuntime_Arm(2,&origin,60000,now));
}
static void Faults(void) {
    unsigned k,i;NavPoint p={1,0,.1f,1.5707963f,0,0,0};DriveInput in;
    for(k=0;k<6;k++) {
        Reset();Arm();Target();CHECK(NavRuntime_SetPoint(&p));now+=10;in=Input(0,0);
        if(k==0)in.imu_age_ms=31;
        if(k==1){
            /* A running estimator tolerates a transient integration-gap flag
               while gyro data is fresh. A backwards sequence is invalid. */
            in.imu_ready=0;
            NavRuntime_Service(&in,1,0,0);
            CHECK(g_nav.active && !g_nav.fault);
            now+=10;in=Input(0,0);in.imu_sequence-=2;
        }
        if(k==2)in.delta_count[0]=40000;
        if(k==3)in.now_ms+=40;
        if(k==4)enabled=0;
        /* Every local protection must remain effective while disconnected. */
        NavRuntime_Service(&in,1,0,k==5);
        CHECK(!g_nav.active && !g_nav.armed && Idle() && g_nav.faults==1);
        for(i=0;i<10;i++)Tick(0,0,1,1,0);
        CHECK(!g_nav.active && !g_nav.armed && begins==1); /* no auto restart */
    }
    Reset();Arm();Target();for(i=0;i<11;i++)Tick(0,0,1,0,0);
    CHECK(g_nav.fault==DRIVE_PATH_TIMEOUT && Idle());
    Reset();Arm();Target();CHECK(NavRuntime_SetPoint(&p));
    for(i=0;i<100 && g_nav.active;i++)Tick(0,0,1,0,0);
    CHECK(g_nav.fault==DRIVE_STALL && Idle());
    Reset();Arm();Target();CHECK(NavRuntime_SetPoint(&p));Tick(0,0,2,0,0);
    CHECK(g_nav.cancelled==1 && Idle());
    Reset();Arm();Target();NavRuntime_Fail(NAV_RUN_PLAN_FAILED);CHECK(!g_nav.armed && Idle());
    /* Reset/init of the application cannot retain an armed/active run. */
    Reset();Arm();Target();{DriveConfig c=Config();CHECK(NavRuntime_Init(&c,&hooks));}
    CHECK(!g_nav.active && !g_nav.armed && Idle());
}
static void OfflineLimits(void) {
    NavPose origin={0,0,1.5707963268f};NavPoint p={1,0,1.4f,1.5707963268f,1,0,0};
    NavCommand stop={2,NAV_STOP,0,0},target={3,NAV_TARGET,0,1.4f};unsigned i;
    Reset();Arm();Target();CHECK(NavRuntime_SetPoint(&p));
    Tick(0,0,1,0,0);CHECK(g_nav.active && !g_nav.fault); /* lost link is not STOP */
    NavRuntime_OnCommand(&stop);CHECK(Idle() && !g_nav.active && !g_nav.armed);
    Tick(0,0,2,1,0);NavRuntime_OnCommand(&target);
    CHECK(!NavRuntime_Start(&target,now));CHECK(Idle() && begins==1); /* reconnect cannot revive */
    Reset();CHECK(NavRuntime_Arm(0,&origin,1000,now));Target();CHECK(NavRuntime_SetPoint(&p));
    for(i=0;i<100 && g_nav.active;i++)Tick(1,-1,1,0,0);
    CHECK(g_nav.fault==DRIVE_RUN_TIMEOUT && !g_nav.active && !g_nav.armed && Idle());
    CHECK(lease_start==1000 && lease_ms==1000 && begins==1); /* no ACK-based lease extension */
    Reset();Arm();Target();CHECK(NavRuntime_SetPoint(&p));
    for(i=0;i<100 && g_nav.active;i++)Tick(-8,8,1,0,0);
    CHECK(g_nav.fault==DRIVE_WRONG_DIRECTION && Idle());
    Reset();Arm();Tick(0,0,0,0,0);CHECK(!g_nav.armed);
    Tick(0,0,0,1,0);target.epoch=1;NavRuntime_OnCommand(&target);
    CHECK(!NavRuntime_Start(&target,now) && !begins && Idle()); /* ARM lost before acceptance stays lost */
}
static void ArmRevocation(void) {
    NavCommand target={1,NAV_TARGET,0,1.4f};NavPoint p={1,0,.1f,1.5707963f,0,0,0};
    NavPose before,after;uint32_t start,epoch,taken,stopped;
    Reset();Arm();NavRuntime_RevokeArm();CHECK(!g_nav.armed && !g_nav.active && Idle());
    NavRuntime_OnCommand(&target);CHECK(!NavRuntime_Start(&target,now));CHECK(!begins && Idle());
    /* TARGET queued, but complete plan not yet accepted: permission can be revoked. */
    Reset();Arm();NavRuntime_OnCommand(&target);NavRuntime_RevokeArm();
    CHECK(!NavRuntime_Start(&target,now) && !g_nav.active && !begins && Idle());
    Reset();Arm();Target();CHECK(NavRuntime_SetPoint(&p));Tick(0,0,1,0,0);
    before=NavRuntime_Pose();start=g_nav.started_ms;epoch=g_nav.epoch;taken=g_nav.points_taken;stopped=stops;
    NavRuntime_RevokeArm();after=NavRuntime_Pose();
    CHECK(g_nav.active && !g_nav.armed && g_nav.started_ms==start && g_nav.epoch==epoch);
    CHECK(g_nav.points_taken==taken && g_nav.accepted==1 && stops==stopped && enabled);
    CHECK(before.x==after.x && before.y==after.y && before.theta==after.theta);
    CHECK(lease_start==1000 && lease_ms==60000);
    Tick(1,-1,1,1,0);CHECK(g_nav.active && g_nav.accepted==1 && !g_nav.fault); /* reconnect is only transport */
}
static void Exclusive(void) {
    NavCommand target={1,NAV_TARGET,0,1.4f};NavPose origin={0,0,1.5707963f};unsigned k;
    Reset();CHECK(!NavRuntime_RejectConflict(1));CHECK(!g_nav.faults);
    Reset();Arm();CHECK(!NavRuntime_RejectConflict(0));CHECK(g_nav.armed && Idle());
    for(k=0;k<3;k++) {
        /* RT combines speed pending, motor pending, or another activity. */
        Reset();Arm();CHECK(NavRuntime_RejectConflict(1U<<k));
        CHECK(!g_nav.armed && !g_nav.active && Idle() && !begins);
        CHECK(g_nav.fault==NAV_RUN_CONFLICT && g_nav.faults==1);
        /* The competing request is consumed by RT, then a new TARGET arrives. */
        NavRuntime_OnCommand(&target);CHECK(!NavRuntime_Start(&target,now));
        CHECK(!begins && Idle());Tick(0,0,1,1,0);
        CHECK(!g_nav.armed && !g_nav.active); /* no deferred activation */
    }
    Reset();Arm();Target();CHECK(NavRuntime_RejectConflict(1));
    CHECK(!g_nav.armed && !g_nav.active && Idle());
    Reset();enabled=1;CHECK(!NavRuntime_Arm(0,&origin,45000,now));
    CHECK(!g_nav.armed && !begins);Stop();
    Reset();CHECK(NavRuntime_Arm(0,&origin,45000,now));NavRuntime_OnCommand(&target);
    CHECK(NavRuntime_Start(&target,now));CHECK(lease_ms==45000);NavRuntime_Fail(NAV_RUN_CONFLICT);
}
static void Pipeline(float x,float y,unsigned offline) {
    NavPoint fifo[NAV_MAX_POINTS];unsigned head=0,tail=0,ticks,k;int n;
    NavCommand c={1,NAV_TARGET,x,y};DriveConfig config=Config();
    NavPose truth={0,0,1.5707963268f},pose;float speed[2]={0},residue[2]={0};
    DriveInput in;int32_t prior_output[2];
    Reset();Arm();NavRuntime_OnCommand(&c);
    n=Nav_Path(NavRuntime_Pose(),&c,fifo,NAV_MAX_POINTS);CHECK(n>0);tail=(unsigned)n;
    CHECK(NavRuntime_Start(&c,now));
    for(ticks=0;ticks<6000 && g_nav.active;ticks++) {
        if(NavRuntime_WantsPoint()){CHECK(head<tail);CHECK(NavRuntime_SetPoint(&fifo[head++]));}
        prior_output[0]=applied[0];prior_output[1]=applied[1];
        now+=10;in=Input(0,0);
        for(k=0;k<2;k++) {
            float u=applied[k]*config.motor_forward_sign[k];
            speed[k]+=.1f*(u*(k?.0008f:.0007f)-speed[k]);
            residue[k]+=speed[k]*.01f/config.metres_per_count[k];
            in.delta_count[k]=(int32_t)residue[k];residue[k]-=in.delta_count[k];
            in.delta_count[k]*=config.encoder_forward_sign[k];
        }
        in.gyro_z_rps=(speed[1]-speed[0])/config.track_m;
        CHECK(Nav_Odometry(&truth,speed[0]*.01f,speed[1]*.01f,config.track_m,0,0));
        /* Full FIFO was published once above. No PC supplies additional
           points. Mode 2 also reconnects briefly after five offline seconds. */
        NavRuntime_Service(&in,1,!offline || ticks<20 || (offline==2 && ticks>=520 && ticks<530),0);CHECK(!g_nav.fault);
        if(NavRuntime_WantsPoint() && fifo[head-1].corner!=NAV_POINT_STOP && fifo[head-1].corner!=NAV_POINT_TURN) {
            CHECK(applied[0]==prior_output[0] && applied[1]==prior_output[1]);
        }
        CHECK(lease_start==1000 && lease_ms==60000); /* no extension */
    }
    pose=NavRuntime_Pose();CHECK(g_nav.completed==1 && !g_nav.active && !g_nav.armed && Idle());
    CHECK(head==tail && g_nav.points_taken==tail && g_nav.points_reached==tail);
    CHECK(hypotf(pose.x-x,pose.y-y)<.016f);CHECK(hypotf(pose.x-truth.x,pose.y-truth.y)<.004f);
    CHECK(fabsf(Nav_Wrap(pose.theta-fifo[tail-1].heading))<.053f);
    for(k=0;k<10;k++){Tick(0,0,1,k&1U,0);CHECK(Idle() && !g_nav.armed && !g_nav.active && begins==1);}
    c.epoch=2;NavRuntime_OnCommand(&c);CHECK(!NavRuntime_Start(&c,now));CHECK(Idle());
    printf("SYNTHETIC target %.2f %.2f offline=%u: %u/%u FIFO points, %u ticks, pose %.4f %.4f\n",x,y,offline,head,tail,ticks,pose.x,pose.y);
}
static void Turn(float degrees) {
    NavPoint fifo[1];NavCommand c={1,NAV_TURN,degrees,0};NavPose origin={.3f,.2f,.2f},pose;
    NavPid heading={2.5f,.1f,0,0,0,1,0};NavDemand demand;DriveConfig config=Config();DriveInput in;
    float speed[2]={0},residue[2]={0};unsigned ticks,k;
    Reset();NavRuntime_OnCommand(&c);CHECK(!NavRuntime_Start(&c,now) && Idle());
    Reset();CHECK(NavRuntime_Arm(0,&origin,60000,now));NavRuntime_OnCommand(&c);
    CHECK(Nav_Path(NavRuntime_Pose(),&c,fifo,1)==1);
    CHECK(fifo[0].x==origin.x && fifo[0].y==origin.y && fifo[0].last && fifo[0].corner==NAV_POINT_TURN);
    CHECK(fabsf(Nav_Wrap(fifo[0].heading-origin.theta-degrees*.01745329252f))<.00001f);
    /* Position drift must never turn TURN into a translation command. */
    pose=origin;pose.x+=.2f;demand=Nav_Track(pose,fifo[0],config.track_m,&heading,.01f);
    CHECK(fabsf(demand.left_mps+demand.right_mps)<.000001f && !demand.reached);
    CHECK(NavRuntime_Start(&c,now));CHECK(NavRuntime_SetPoint(fifo));
    for(ticks=0;ticks<6000 && g_nav.active;ticks++) {
        now+=10;in=Input(0,0);
        for(k=0;k<2;k++) {
            float u=applied[k]*config.motor_forward_sign[k];
            speed[k]+=.1f*(u*(k?.0008f:.0007f)-speed[k]);
            residue[k]+=speed[k]*.01f/config.metres_per_count[k];
            in.delta_count[k]=(int32_t)residue[k];residue[k]-=in.delta_count[k];
            in.delta_count[k]*=config.encoder_forward_sign[k];
        }
        in.gyro_z_rps=(speed[1]-speed[0])/config.track_m;
        NavRuntime_Service(&in,1,ticks<20,0);CHECK(!g_nav.fault);
        CHECK(g_nav.requested_left_mmps+g_nav.requested_right_mmps==0);
    }
    pose=NavRuntime_Pose();CHECK(g_nav.completed==1 && !g_nav.armed && Idle());
    CHECK(g_nav.points_taken==1 && g_nav.points_reached==1);
    CHECK(fabsf(Nav_Wrap(pose.theta-fifo[0].heading))<.053f);
    printf("SYNTHETIC TURN %+.0f: 1 FIFO point, %u ticks, heading error %.4f rad\n",degrees,ticks,Nav_Wrap(pose.theta-fifo[0].heading));
}
static void CurveInterruption(unsigned mode) {
    NavPoint fifo[NAV_MAX_POINTS];NavCommand c={1,NAV_TARGET,-.7f,.7f},stop={2,NAV_STOP,0,0};
    DriveConfig config=Config();DriveInput in;NavPose pose;float speed[2]={0},residue[2]={0};
    unsigned tick,k,head=0,triggered=0;int n;
    Reset();Arm();NavRuntime_OnCommand(&c);n=Nav_Path(NavRuntime_Pose(),&c,fifo,NAV_MAX_POINTS);
    CHECK(n==23 && NavRuntime_Start(&c,now));
    for(tick=0;tick<1500 && g_nav.active;tick++) {
        if(NavRuntime_WantsPoint()){CHECK(head<(unsigned)n);CHECK(NavRuntime_SetPoint(&fifo[head++]));}
        now+=10;in=Input(0,0);
        for(k=0;k<2;k++) {
            float u=applied[k]*config.motor_forward_sign[k];
            speed[k]+=.1f*(u*(k?.0008f:.0007f)-speed[k]);
            residue[k]+=speed[k]*.01f/config.metres_per_count[k];
            in.delta_count[k]=(int32_t)residue[k];residue[k]-=in.delta_count[k];
            in.delta_count[k]*=config.encoder_forward_sign[k];
        }
        in.gyro_z_rps=(speed[1]-speed[0])/config.track_m;
        NavRuntime_Service(&in,1,0,0);CHECK(!g_nav.fault);pose=NavRuntime_Pose();
        if((mode==0 && fifo[head-1].corner==NAV_POINT_ARC) ||
           (mode!=0 && fifo[head-1].last && hypotf(pose.x+.7f,pose.y-.7f)<.04f &&
            g_nav.requested_left_mmps*g_nav.requested_right_mmps<0)) {
            triggered=1;
            if(mode==2)Tick(0,0,1,0,1); /* board fault during terminal alignment */
            else NavRuntime_OnCommand(&stop); /* STOP is effective with no telemetry link */
            CHECK(Idle() && !g_nav.active && !g_nav.armed);
            CHECK(mode==2?g_nav.faults==1:g_nav.cancelled==1);
            for(k=0;k<10;k++)Tick(0,0,mode==2?1:2,k&1U,0);
            CHECK(Idle() && !g_nav.active && !g_nav.armed && begins==1);
            CHECK(!NavRuntime_SetPoint(&fifo[head-1]));c.epoch=3;NavRuntime_OnCommand(&c);
            CHECK(!NavRuntime_Start(&c,now) && Idle());break;
        }
    }
    CHECK(triggered);
}
static void TurnParse(void) {
    NavCommand c;NavPoint p;NavPose s={0,0,0};unsigned i;
    const char *bad[]={"TURN","TURN 0","TURN 45","TURN 180","TURN nan","TURN inf","TURN -91","TURN 90 0","TURN 90x"};
    CHECK(Nav_Parse("TURN +90",&c) && c.type==NAV_TURN && c.x==90 && c.y==0);
    CHECK(Nav_Parse(" TURN -90 \r\n",&c) && c.type==NAV_TURN && c.x==-90 && c.y==0);
    for(i=0;i<sizeof(bad)/sizeof(bad[0]);i++)CHECK(!Nav_Parse(bad[i],&c));
    c=(NavCommand){1,NAV_TURN,45,0};CHECK(Nav_Path(s,&c,&p,1)<0);
    c.x=90;c.y=1;CHECK(Nav_Path(s,&c,&p,1)<0);c.y=0;CHECK(Nav_Path(s,&c,&p,0)<0);
    s.theta=NAN;CHECK(Nav_Path(s,&c,&p,1)<0);
}
int main(void){Gates();Faults();OfflineLimits();ArmRevocation();Exclusive();TurnParse();Pipeline(0,.5f,0);Pipeline(0,1.4f,1);Pipeline(-.7f,.7f,2);Pipeline(.7f,-.7f,1);Pipeline(.7f,.7f,2);Turn(90);Turn(-90);CurveInterruption(0);CurveInterruption(1);CurveInterruption(2);printf("PASS %u checks; simulated motor hooks/FIFO, no RTOS or device access\n",checks);return 0;}

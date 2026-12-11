#include "drive_control.h"
#include <math.h>
#include <string.h>

static int Finite(float x) { return isfinite(x); }
static float Clamp(float x,float limit) { return x>limit?limit:(x < -limit?-limit:x); }
static int Sign(int32_t s) { return s==1 || s==-1; }
void Drive_DefaultConfig(DriveConfig *c) {
    if(c)*c=(DriveConfig){{0.60f/4545.0f,0.60f/4524.0f},{1,-1},{-1,1},
        0.165f,0.7f,0.12f,1800.0f,1200.0f,800.0f,60000U,
        {180.0f,50.0f},{600.0f,700.0f}};
}
static float WheelPI(DriveController *d,unsigned i,float dt,float trim) {
    NavPid *p=&d->wheel[i];
    float request=d->requested_mps[i],error=request-d->measured_mps[i];
    float direction=request>0?1.0f:-1.0f,ff,integral,raw,magnitude;
    unsigned polarity=request*d->config.motor_forward_sign[i]>0?0U:1U;
    if(fabsf(request)<0.001f) {p->integral=0;p->initialized=0;return 0;}
    ff=direction*(d->config.wheel_ff_offset[polarity]*fminf(fabsf(request)/0.02f,1.0f)+
                  d->config.wheel_ff_slope[polarity]*fabsf(request));
    integral=p->integral+error*dt;
    ff+=trim;
    raw=ff+p->kp*error+p->ki*integral;
    magnitude=raw*direction;
    /* Anti-windup includes feedforward and BOTH limits (coast..duty limit).
       Overspeed may coast, but cannot request the opposite bridge direction. */
    if((magnitude>=0 && magnitude<=p->limit) ||
       (magnitude>p->limit && error*direction<0) ||
       (magnitude<0 && error*direction>0))p->integral=integral;
    else raw=ff+p->kp*error+p->ki*p->integral;
    p->previous=error;p->initialized=1;
    return direction*fminf(fmaxf(raw*direction,0),p->limit);
}
/* Pure pursuit of a point on the outgoing corridor. The supervisor opens
   this window only after two scans confirm a rolling right-angle handoff. */
static int RollingCorner(const DriveController *d,float gyro,float target[2]) {
    if(!d->rolling_corner_ms || d->maze_forward_limit<=.12f ||
       .5f*(d->measured_mps[0]+d->measured_mps[1])<=.04f ||
       fabsf(Nav_Wrap(d->point.heading-d->pose.theta))>=1.8f)return 0;
    float cs=cosf(d->point.heading),sn=sinf(d->point.heading);
    float dx=d->point.x-d->pose.x,dy=d->point.y-d->pose.y;
    if(cs*dx+sn*dy<=.40f)return 0;
    const float lookahead=.10f;
    float cross=cs*dy-sn*dx;
    float bearing=d->point.heading+atan2f(cross,lookahead);
    float error=Nav_Wrap(bearing-d->pose.theta-.04f*gyro);
    float curvature=2*sinf(error)/hypotf(lookahead,cross);
    float differential=Clamp(.5f*d->config.track_m*curvature,1);
    float speed=fminf(d->maze_forward_limit,fminf(.50f,MAZE_CRUISE_MPS/(1+fabsf(differential))));
    target[0]=speed*(1-differential);
    target[1]=speed*(1+differential);
    return 1;
}
static int Moving(const DriveController *d) {
    return d->state==DRIVE_TRACKING || d->state==DRIVE_WAIT_POINT || d->state==DRIVE_SPEED;
}
static void Zero(DriveController *d) {
    unsigned i;
    d->rolling_corner_ms=0;
    d->brake_speed=0;d->brake_heading=d->pose.theta;
    for(i=0;i<2;i++) {
        d->electrical_permille[i]=0; d->requested_mps[i]=0;
        d->response_mps[i]=d->delayed_response_mps[i]=0;
        d->wheel[i].integral=0; d->wheel[i].initialized=0;
        d->stall_ms[i]=d->wrong_direction_ms[i]=0;
        d->confirmed_wheel_sign[i]=0;d->reversal_coast_ms[i]=0;
        if(d->assist_active[i])d->assist_exit[i]=4;
        d->assist_ms[i]=d->assist_still_ms[i]=d->assist_counts[i]=d->assist_active[i]=0;
        d->assist_direction[i]=0;
    }
    d->heading.integral=0; d->heading.initialized=0;
}
static int Fault(DriveController *d,DriveFault reason) {
    Zero(d); d->state=DRIVE_FAULT; d->fault=reason; return 0;
}
static float TerminalWheel(DriveController *d,unsigned i,float dt,uint32_t dt_ms,int32_t raw_delta,float trim) {
    float request=d->requested_mps[i],pwm,old_integral,forward_speed;
    int32_t direction=request>=0?1:-1,electrical=direction*d->config.motor_forward_sign[i];
    int32_t travel=raw_delta*d->config.encoder_forward_sign[i]*direction;
    /* A last waypoint may carry NAV_POINT_TURN: position is complete but the
       final heading is reached by an in-place pivot. Give that stationary
       correction the same bounded startup help as a terminal straight leg. */
    if(d->terminal_phase!=2 &&
       !(d->state==DRIVE_TRACKING && d->point.last))return WheelPI(d,i,dt,trim);
    if(d->assist_direction[i] && d->assist_direction[i]!=electrical){
        d->wheel[i].integral=0;d->wheel[i].initialized=0;
        d->assist_active[i]=d->assist_counts[i]=d->assist_still_ms[i]=d->assist_ms[i]=0;
        d->assist_exit[i]=3; /* A reversal cannot inherit startup integral. */
    }
    d->assist_direction[i]=electrical;
    if(electrical<0 || fabsf(request)<.010f){
        if(d->assist_active[i])d->assist_exit[i]=4;
        d->assist_active[i]=d->assist_counts[i]=d->assist_still_ms[i]=d->assist_ms[i]=0;
        return WheelPI(d,i,dt,trim);
    }
    forward_speed=d->measured_mps[i]*direction;
    if(travel>0)d->assist_counts[i]+=(uint32_t)travel;
    else if(travel<0)d->assist_counts[i]=0;
    if(forward_speed<.005f)d->assist_still_ms[i]+=dt_ms;else d->assist_still_ms[i]=0;
    if(d->assist_active[i] && d->assist_counts[i]>=3 && forward_speed>.008f){
        d->assist_active[i]=d->assist_counts[i]=d->assist_ms[i]=0;d->assist_exit[i]=1;
    }
    /* 80 ms qualification rejects a single quantized/noisy no-motion sample.
       The 500 ms cumulative budget includes MotorCore reverse wait and PWM
       ramp time. It never extends the route or the 600 ms stall deadline. */
    if(!d->assist_active[i] && d->assist_still_ms[i]>=80U && d->assist_ms[i]<500U){
        d->assist_active[i]=1;d->assist_counts[i]=0;
    }
    old_integral=d->wheel[i].integral;pwm=WheelPI(d,i,dt,trim);
    if(d->assist_active[i]){
        if(d->assist_ms[i]+dt_ms>500U){d->assist_active[i]=0;d->assist_exit[i]=2;}
        else {
            d->assist_ms[i]+=dt_ms;
            /* Real B: positive-electrical 300..350 permille did not start;
               ~380 did on the previous chassis. This car still did not start
               at a 420 floor, so ramp the bounded floor to 520 over 200 ms.
               The assist and the existing 600 ms stall guard remain capped. */
            float breakout_floor=fminf(520.0f,420.0f+.5f*(float)d->assist_ms[i]);
            pwm=direction*fminf(d->config.duty_limit_permille,
                                fmaxf(fabsf(pwm),breakout_floor));
            d->wheel[i].integral=old_integral; /* no windup from the added floor */
        }
    }
    return pwm;
}
int Drive_Init(DriveController *d,const DriveConfig *c,NavPose start) {
    unsigned i;
    if(!d)return 0;
    memset(d,0,sizeof(*d));
    if(!c || !Finite(start.x)||!Finite(start.y)||!Finite(start.theta) ||
       fabsf(start.x)>3 || fabsf(start.y)>3 || !Finite(c->track_m) ||
       c->track_m<0.05f || c->track_m>1 || !Finite(c->gyro_weight) ||
       c->gyro_weight<0 || c->gyro_weight>1 || !Finite(c->speed_limit_mps) ||
       c->speed_limit_mps<=0 || c->speed_limit_mps>0.24f ||
       !Finite(c->duty_limit_permille) || c->duty_limit_permille<=0 ||
       c->duty_limit_permille>800 || !Finite(c->wheel_kp) ||
       c->wheel_kp<=0 || c->wheel_kp>10000 || !Finite(c->wheel_ki) ||
       c->wheel_ki<0 || c->wheel_ki>20000 ||
       c->run_limit_ms<1000 || c->run_limit_ms>120000)return 0;
    for(i=0;i<2;i++)
        if(!Finite(c->metres_per_count[i]) || c->metres_per_count[i]<0.000001f ||
           c->metres_per_count[i]>0.001f || !Sign(c->encoder_forward_sign[i]) ||
           !Sign(c->motor_forward_sign[i]) ||
           !Finite(c->wheel_ff_offset[i]) || c->wheel_ff_offset[i]<0 ||
           c->wheel_ff_offset[i]>c->duty_limit_permille ||
           !Finite(c->wheel_ff_slope[i]) || c->wheel_ff_slope[i]<0 ||
           c->wheel_ff_slope[i]>5000)return 0;
    d->config=*c; d->pose=start; d->pose.theta=Nav_Wrap(start.theta);
    for(i=0;i<2;i++)d->wheel[i]=(NavPid){c->wheel_kp,c->wheel_ki,0,0,0,c->duty_limit_permille,0};
    d->heading=(NavPid){2.5f,0.1f,0,0,0,1.0f,0};
    d->state=DRIVE_IDLE; return 1;
}
void Drive_Stop(DriveController *d,uint32_t epoch) {
    if(!d)return;
    Zero(d);
    d->terminal_phase=d->terminal_attempts=0;
    if((uint32_t)(epoch-d->epoch)<0x80000000U)d->epoch=epoch;
    if(d->state!=DRIVE_FAULT && d->state!=DRIVE_UNCONFIGURED)d->state=DRIVE_IDLE;
}
int Drive_Start(DriveController *d,uint32_t epoch) {
    if(!d || !d->initialized || (d->state!=DRIVE_IDLE && d->state!=DRIVE_DONE) ||
       !epoch || !((uint32_t)(epoch-d->epoch)>0U &&
       (uint32_t)(epoch-d->epoch)<0x80000000U))return 0;
    Zero(d);d->terminal_phase=d->terminal_attempts=0; d->epoch=epoch; d->run_started_ms=d->wait_started_ms=d->last_ms;
    d->state=DRIVE_WAIT_POINT; return 1;
}
int Drive_SetPoint(DriveController *d,const NavPoint *p) {
    if(!d || !p || d->state!=DRIVE_WAIT_POINT || p->epoch!=d->epoch ||
       !Finite(p->x)||!Finite(p->y)||!Finite(p->heading) ||
       fabsf(p->x)>3 || fabsf(p->y)>3 || p->last>1 || p->corner>NAV_POINT_CELL ||
       (p->corner==NAV_POINT_TURN && !p->last) ||
       ((p->corner==NAV_POINT_ARC || p->corner==NAV_POINT_ARC_ENTRY)?
        (p->last || !p->curvature_centi || p->curvature_centi>834 || p->curvature_centi< -834):p->curvature_centi!=0))return 0;
    d->point=*p;
    d->terminal_attempts=0;
    d->terminal_phase=p->last && p->corner!=NAV_POINT_TURN &&
        (fmaxf(fabsf(d->measured_mps[0]),fabsf(d->measured_mps[1]))>.03f ||
         fmaxf(fabsf(d->requested_mps[0]),fabsf(d->requested_mps[1]))>.03f);
    d->brake_heading=d->pose.theta;
    d->brake_speed=fmaxf(0,.5f*(d->requested_mps[0]+d->requested_mps[1]));
    d->state=DRIVE_TRACKING; return 1;
}
int Drive_SpeedStart(DriveController *d,uint32_t epoch,float left,float right,uint32_t ms) {
    if(!d || !Finite(left) || !Finite(right) || (!left && !right) ||
       fabsf(left)>d->config.speed_limit_mps || fabsf(right)>d->config.speed_limit_mps ||
       ms<500U || ms>3000U || !Drive_Start(d,epoch))return 0;
    d->speed_target_mps[0]=left;d->speed_target_mps[1]=right;
    d->speed_duration_ms=ms;d->state=DRIVE_SPEED;return 1;
}
int Drive_Update(DriveController *d,const DriveInput *in) {
    uint32_t dt_ms,dt_us,advance; float dt,travel[2],target[2],alpha,pwm,peak;
    unsigned i; NavDemand demand;
    if(!d)return 0;
    if(!in)return Fault(d,DRIVE_BAD_TIME);
    if(d->state==DRIVE_UNCONFIGURED || d->state==DRIVE_FAULT){Zero(d);return 0;}
    if(in->imu_age_ms>30 || !Finite(in->gyro_z_rps) ||
       fabsf(in->gyro_z_rps)>20)return Fault(d,DRIVE_BAD_IMU);
    if(!d->initialized) {
        /* Require a fully integrated IMU sample before accepting the first
           control cycle. During a running route, a transient math-GAP flag
           is not a hardware failure: use the still-fresh gyro sample and let
           the age/sequence/saturation checks below remain authoritative. */
        if(!in->imu_ready)return 1;
        d->last_ms=d->fresh_ms=in->now_ms; d->imu_sequence=in->imu_sequence;
        d->last_us=in->now_us;
        d->initialized=1; return 1;
    }
    dt_ms=in->now_ms-d->last_ms;
    if(dt_ms<5 || dt_ms>30)return Fault(d,DRIVE_BAD_TIME);
    dt_us=(in->now_us && d->last_us)?in->now_us-d->last_us:dt_ms*1000U;
    if(dt_us<5000U || dt_us>30000U)return Fault(d,DRIVE_BAD_TIME);
    advance=in->imu_sequence-d->imu_sequence;
    if(advance>=0x80000000U)return Fault(d,DRIVE_BAD_IMU);
    if(advance){d->imu_sequence=in->imu_sequence;d->fresh_ms=in->now_ms;}
    if((uint32_t)(in->now_ms-d->fresh_ms)>30)return Fault(d,DRIVE_BAD_IMU);
    dt=dt_us*0.000001f; alpha=dt/(0.04f+dt);
    for(i=0;i<2;i++) {
        travel[i]=(float)in->delta_count[i]*d->config.metres_per_count[i]*d->config.encoder_forward_sign[i];
        if(fabsf(travel[i])>0.03f)return Fault(d,DRIVE_BAD_ENCODER);
    }
    if(!Nav_Odometry(&d->pose,travel[0],travel[1],d->config.track_m,
                     in->gyro_z_rps*dt,d->config.gyro_weight))return Fault(d,DRIVE_BAD_ENCODER);
    d->last_ms=in->now_ms;d->last_us=in->now_us; d->updates++;
    for(i=0;i<2;i++)d->measured_mps[i]+=alpha*(travel[i]/dt-d->measured_mps[i]);
    if(!Moving(d))return 1;
    if(d->state==DRIVE_SPEED && (uint32_t)(in->now_ms-d->run_started_ms)>=d->speed_duration_ms) {
        Zero(d);d->state=DRIVE_DONE;return 1;
    }
    if((uint32_t)(in->now_ms-d->run_started_ms)>=d->config.run_limit_ms)
        return Fault(d,DRIVE_RUN_TIMEOUT);
    if(d->maze_hold){Zero(d);return 1;}
    if(d->state==DRIVE_WAIT_POINT) {
        /* A normal handoff keeps the previous output only until the next
           control cycle. If no new queue point arrived, stop immediately;
           retain the existing bounded missing-path fault deadline. */
        Zero(d);
        if((uint32_t)(in->now_ms-d->wait_started_ms)>=100)return Fault(d,DRIVE_PATH_TIMEOUT);
        return 1;
    }
    if(d->state==DRIVE_SPEED) {
        target[0]=d->speed_target_mps[0];target[1]=d->speed_target_mps[1];
    } else {
        /* Entering the final station from fast cruise, first remove residual
           wheel speed and accumulated cruise PI under the existing slew.
           Resuming at <=80 mm/s avoids circling a nearby endpoint. */
        if(d->terminal_phase==1 || d->terminal_phase==3){
            if(fmaxf(fabsf(d->measured_mps[0]),fabsf(d->measured_mps[1]))<.015f &&
               fmaxf(fabsf(d->requested_mps[0]),fabsf(d->requested_mps[1]))<.001f){
                Zero(d);d->terminal_phase=d->terminal_phase==3?2:0;
            }else{
                target[0]=target[1]=0;
                if(d->terminal_phase==1 && d->brake_speed>0){
                    /* Shared forward deceleration, with yaw damping while
                       the wheels still roll. Do not reverse a wheel to brake.
                       The common ramp reaches zero independently of feedback. */
                    float yaw=(d->measured_mps[1]-d->measured_mps[0])/d->config.track_m;
                    float trim;
                    d->brake_speed=fmaxf(0,d->brake_speed-.4f*dt);
                    trim=.5f*d->config.track_m*(3.0f*Nav_Wrap(d->brake_heading-d->pose.theta)-yaw);
                    trim=Clamp(trim,fminf(.06f,d->brake_speed*.8f));
                    target[0]=d->brake_speed-trim;target[1]=d->brake_speed+trim;
                }
                goto wheel_control;
            }
        }
        if(d->point.last && d->point.corner!=NAV_POINT_TURN && d->point.corner!=NAV_POINT_CELL){
            if(d->terminal_phase==0 && hypotf(d->point.x-d->pose.x,d->point.y-d->pose.y)<.010f){
                Zero(d);d->terminal_phase=3;target[0]=target[1]=0;goto wheel_control;
            }
            if(d->terminal_phase==2){
                NavPoint alignment=d->point;alignment.corner=NAV_POINT_TURN;alignment.curvature_centi=0;
                demand=Nav_Track(d->pose,alignment,d->config.track_m,&d->heading,dt);
                if(demand.reached && hypotf(d->point.x-d->pose.x,d->point.y-d->pose.y)>.015f){
                    if(++d->terminal_attempts>2)return Fault(d,DRIVE_TERMINAL_LIMIT);
                    Zero(d);d->terminal_phase=1;target[0]=target[1]=0;goto wheel_control;
                }
            }else {
                float dx=d->point.x-d->pose.x,dy=d->point.y-d->pose.y;
                float along=dx*cosf(d->point.heading)+dy*sinf(d->point.heading);
                float cross=-dx*sinf(d->point.heading)+dy*cosf(d->point.heading);
                float error=Nav_Wrap(d->point.heading-d->pose.theta);
                demand=Nav_Track(d->pose,d->point,d->config.track_m,&d->heading,dt);
                /* In the final straight corridor, bearing-to-a-near-point is
                   ill-conditioned: a few mm lateral error caused an opposite
                   wheel command and ~20 deg yaw on the real car. Track the
                   terminal line instead, with bounded forward-only curvature.
                   Outside this corridor retain the general acquisition law. */
                if(!demand.reached && along>0 && along<.12f &&
                   fabsf(cross)<.008f && fabsf(error)<.35f){
                    float v=fminf(.08f,1.2f*hypotf(dx,dy));
                    float omega=Clamp(3.0f*error+2.0f*atan2f(cross,.12f),
                                      1.6f*v/d->config.track_m);
                    demand.left_mps=v-.5f*d->config.track_m*omega;
                    demand.right_mps=v+.5f*d->config.track_m*omega;
                }
            }
        }else {
            NavPose predicted=d->pose;
            if(d->point.corner==NAV_POINT_CELL)
                predicted.theta=Nav_Wrap(predicted.theta+.16f*in->gyro_z_rps);
            demand=Nav_Track(predicted,d->point,d->config.track_m,&d->heading,dt);
        }
        if(demand.reached) {
            d->points_reached++;
            /* Straight and arc samples are continuous; only an explicit
               short-leg stop corner, TURN or terminal clears integrators. */
            if(d->point.last || d->point.corner==NAV_POINT_STOP || d->point.corner==NAV_POINT_TURN)Zero(d);
            d->wait_started_ms=in->now_ms;
            d->state=d->point.last?DRIVE_DONE:DRIVE_WAIT_POINT; return 1;
        }
        target[0]=demand.left_mps; target[1]=demand.right_mps;
    }
wheel_control:
    /* A common factor preserves steering curvature. Independent clipping
       previously flattened two unequal positive demands to the same limit. */
    peak=fmaxf(fabsf(target[0]),fabsf(target[1]));
    float limit=d->config.speed_limit_mps;
    float maze_slew=MAZE_ACCEL_MPS2;
    int maze_cell=d->state==DRIVE_TRACKING && d->point.corner==NAV_POINT_CELL;
    if(maze_cell){
        limit=MAZE_CRUISE_MPS;
        if(RollingCorner(d,in->gyro_z_rps,target))maze_slew=1.8f;
        float v=.5f*(target[0]+target[1]);
        d->rolling_corner_ms=d->rolling_corner_ms>dt_ms?d->rolling_corner_ms-dt_ms:0;
        if(v>d->maze_forward_limit){
            /* A clearance limit on a forward arc must also reduce its yaw
               rate. Subtracting common speed could turn a straight into
               a stationary pivot and put the bridge into reverse dead time. */
            float half_difference=.5f*(target[1]-target[0]);
            if(fminf(target[0],target[1])>=0)
                half_difference=Clamp(half_difference,d->maze_forward_limit*.80f);
            target[0]=d->maze_forward_limit-half_difference;
            target[1]=d->maze_forward_limit+half_difference;
        }
        /* A clockwise or counterclockwise pivot can command zero net speed
           while a coasting inner wheel still rolls forward. Budget the
           outer wheel against that measured motion and the LiDAR speed cap. */
        for(unsigned inner=0;inner<2;inner++){
            unsigned outer=1U-inner;
            /* On pivot exit the inside wheel can still be reversing while
               the outside wheel starts accelerating forward. Budget their
               speed difference against the inside wheel's actual speed. */
            if(d->measured_mps[inner]<-.02f && target[inner]>d->measured_mps[inner] && target[outer]>0){
                float difference=target[outer]-target[inner];
                target[outer]=fminf(target[outer],fmaxf(0,d->measured_mps[inner]+difference));
            }
            if(target[inner]<0 && d->measured_mps[inner]>.02f && target[outer]>0){
                float room=2*d->maze_forward_limit-d->measured_mps[inner];
                target[outer]=fminf(target[outer],fmaxf(0,room));
                /* Before reversing a rolling wheel, release propulsion on
                   the other side too. A driven outer wheel can drag the
                   coasting wheel forward through the direction-change guard. */
                if(d->reversal_coast_ms[inner]>=120U)
                    target[outer]=0;
            }
        }
        /* At the exit of a turn MotorCore can still be waiting to switch
           polarity on one side. Limit the leading wheel while the lagging
           wheel catches up, without removing the intended steering offset. */
        if(fminf(target[0],target[1])>.08f){
            int fast=d->measured_mps[0]>d->measured_mps[1]?0:1;
            int slow=1-fast;
            float desired_difference=target[fast]-target[slow];
            float allowance=fmaxf(0,d->measured_mps[slow])+desired_difference+.08f;
            float excess=fmaxf(0,d->measured_mps[fast]-allowance);
            target[fast]=fmaxf(0,target[fast]-excess);
            /* Starting a straight, do not send cruise power to the wheel
               that starts first while the other bridge is still waking. */
            if(fabsf(Nav_Wrap(d->point.heading-d->pose.theta))<.35f &&
               d->measured_mps[slow]<.025f && d->measured_mps[fast]>.095f){
                target[fast]=fminf(target[fast],.065f+fmaxf(0,d->measured_mps[slow]));
            }
        }
        peak=fmaxf(fabsf(target[0]),fabsf(target[1]));
    }
    if(peak>limit)
        for(i=0;i<2;i++)target[i]*=limit/peak;
    for(i=0;i<2;i++) {
        /* 0.4 m/s^2 setpoint slew; STOP and faults bypass it immediately. */
        d->requested_mps[i]+=Clamp(target[i]-d->requested_mps[i],
            (maze_cell?maze_slew:(d->terminal_phase==1?.8f:.4f))*dt);
        if(maze_cell){
            float request=d->requested_mps[i],measured=d->measured_mps[i];
            int prior=d->confirmed_wheel_sign[i];
            /* A new polarity can be requested while the bridge is coasting.
               Keep the command at zero until the old motion dies away. Only
               grant this transition after actual motion in the commanded
               direction. An opposite encoder sign on startup is still a fault. */
            float coast_threshold=d->reversal_coast_ms[i] ? .018f : .04f;
            if(prior*target[i]<0 && prior*request<.04f && prior*measured>coast_threshold){
                d->requested_mps[i]=0;
                float speed=prior*measured;
                if(!d->reversal_coast_ms[i] || speed<=d->coast_reference_mps[i]-.015f){
                    d->coast_reference_mps[i]=speed;
                    d->coast_progress_ms[i]=0;
                }
                d->reversal_coast_ms[i]+=dt_ms;
                d->coast_progress_ms[i]+=dt_ms;
                /* Extend a zero-output coast only while encoders show real
                   deceleration. Bound the entire wait even with progress. */
                if(d->coast_progress_ms[i]>=350U || d->reversal_coast_ms[i]>=900U)
                    return Fault(d,DRIVE_REVERSAL_COAST_TIMEOUT);
            }else{
                d->reversal_coast_ms[i]=0;
                if(prior*request<0)d->confirmed_wheel_sign[i]=0;
                if(fabsf(request)>.03f && fabsf(measured)>.02f && request*measured>0)
                    d->confirmed_wheel_sign[i]=request>0?1:-1;
            }
        }
    }
    /* Both PI updates need this tick's setpoints for differential feedback. */
    /* Estimate the part of a recent *applied* duty change that the filtered
       encoders may not yet show. Both filters converge to the same value at
       constant duty, leaving all steady-state feedback to the encoders. */
    float pending[2]={0},trim=0;
    if(maze_cell) for(i=0;i<2;i++){
        float effort=.0012f*in->applied_permille[i]*d->config.motor_forward_sign[i];
        d->response_mps[i]+=dt/(.030f+dt)*(effort-d->response_mps[i]);
        d->delayed_response_mps[i]+=dt/(.080f+dt)*(d->response_mps[i]-d->delayed_response_mps[i]);
        float encoder_lead=Clamp(travel[i]/dt-d->measured_mps[i],.12f);
        pending[i]=Clamp(d->response_mps[i]-d->delayed_response_mps[i]+.5f*encoder_lead,.24f);
    }
    float forward=fminf(d->requested_mps[0],d->requested_mps[1]);
    float damping=fminf(1,fmaxf(0,forward/.08f));
    if(maze_cell && forward>.08f){
        /* The filtered wheel speeds lag a speed change by about 40 ms.
           Include the current encoder interval in the differential feedback;
           limit its innovation so an isolated noisy count cannot dominate.
           Scale by curvature, preserving the target difference on curves. */
        float desired=d->requested_mps[0]-d->requested_mps[1];
        float measured=d->measured_mps[0]-d->measured_mps[1];
        float current=(travel[0]-travel[1])/dt;
        measured+=.65f*Clamp(current-measured,.16f);
        measured+=damping*(pending[0]-pending[1]);
        float weight=fmaxf(0,1-fabsf(desired)/fmaxf(d->requested_mps[0],d->requested_mps[1]));
        trim=weight*Clamp(d->config.wheel_kp*(desired-measured),140);
    }
    for(i=0;i<2;i++){
        float correction=(i==0?trim:-trim)-damping*d->config.wheel_kp*pending[i];
        pwm=TerminalWheel(d,i,dt,dt_ms,in->delta_count[i],correction);
        d->electrical_permille[i]=(int32_t)lroundf(pwm)*d->config.motor_forward_sign[i];
        if(fabsf(d->requested_mps[i])>0.03f && fabsf(pwm)>80 && fabsf(d->measured_mps[i])<0.005f)
            d->stall_ms[i]+=dt_ms;
        else d->stall_ms[i]=0;
        if(d->requested_mps[i]*d->measured_mps[i]<0 && fabsf(d->requested_mps[i])>0.03f &&
           fabsf(d->measured_mps[i])>0.02f)d->wrong_direction_ms[i]+=dt_ms;
        else d->wrong_direction_ms[i]=0;
        if(d->stall_ms[i]>=600)return Fault(d,DRIVE_STALL);
        /* The old >30 mm/s guard remains intact. Tiny terminal turn requests
           must also not sit energized forever below that threshold. */
        if(d->terminal_phase==2 && d->assist_still_ms[i]>=600U)return Fault(d,DRIVE_STALL);
        if(d->wrong_direction_ms[i]>=150)return Fault(d,DRIVE_WRONG_DIRECTION);
    }
    return 1;
}

/* Junction exit regression. During the driver's direction-change dead time
   the encoder can still report the preceding direction with zero applied PWM. */
#include "drive_control.h"
#include "motor_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static void check(int ok,const char *message){
    if(!ok){fprintf(stderr,"%s\n",message);exit(1);}
}
enum Scenario { SHORT_COAST, DEAD_END_TURN, NO_DECELERATION, WRONG_AT_START, SLOW_DECELERATION };
static void run(enum Scenario scenario){
    DriveConfig cfg;
    Drive_DefaultConfig(&cfg);
    DriveController drive;
    DriveInput in={0};
    in.now_ms=10;in.imu_ready=1;in.imu_sequence=1;
    int left_turn=scenario==DEAD_END_TURN || scenario==SLOW_DECELERATION;
    int wheel=left_turn?0:1;
    check(Drive_Init(&drive,&cfg,(NavPose){0,0,1.57f}),"init");
    check(Drive_Update(&drive,&in) && Drive_Start(&drive,1),"start");
    NavPoint east={1,.70f,0,0,1,NAV_POINT_CELL,0};
    check(Drive_SetPoint(&drive,&east),"point");
    drive.maze_forward_limit=.65f;
    int coast_start=-1,fault_tick=-1,idle_ticks=0;
    for(int tick=0;tick<200;tick++){
        in.now_ms+=10;in.imu_sequence++;
        drive.pose.theta=tick>=35 || scenario==WRONG_AT_START?0:(left_turn?-1.57f:1.57f);
        if(tick>=35 && coast_start<0 && drive.requested_mps[wheel]>=-.012f)coast_start=tick;
        float speed[2]={drive.requested_mps[0],drive.requested_mps[1]};
        if(left_turn){
            /* Left-wheel coast during the (0,4) U-turn. Model the observed
               decreasing speed, and also an unrealistically slow decay. */
            float decrement=scenario==SLOW_DECELERATION?.0012f:.0045f;
            float remaining=coast_start<0?.28f:.28f-(tick-coast_start)*decrement;
            speed[wheel]=remaining>0?-remaining:fmaxf(0,speed[wheel]);
        }else{
            speed[wheel]=tick<35 && scenario!=WRONG_AT_START?-.152f:-.055f;
            if(scenario==SHORT_COAST && coast_start>=0 && tick>=coast_start+MOTOR_REVERSE_MS/10+3)
                speed[wheel]=fmaxf(0,drive.requested_mps[wheel]);
        }
        for(int i=0;i<2;i++)
            in.delta_count[i]=cfg.encoder_forward_sign[i]*lroundf(speed[i]*.01f/cfg.metres_per_count[i]);
        if(!Drive_Update(&drive,&in)){fault_tick=tick;break;}
        if(drive.reversal_coast_ms[wheel]){
            check(!drive.electrical_permille[wheel],"energized during commanded coast");
            idle_ticks++;
        }
    }
    printf("scenario=%d fault=%d tick=%d coast_ticks=%d\n",scenario,drive.fault,fault_tick,idle_ticks);
    if(scenario==SHORT_COAST || scenario==DEAD_END_TURN){
        check(fault_tick<0 && idle_ticks>0 && drive.requested_mps[wheel]>.03f,"exit failed to resume");
    }else{
        check(!drive.electrical_permille[0] && !drive.electrical_permille[1],"fault outputs active");
        if(scenario==WRONG_AT_START)check(drive.fault==DRIVE_WRONG_DIRECTION && fault_tick<=20,"startup guard");
        else{
            check(drive.fault==DRIVE_REVERSAL_COAST_TIMEOUT,"coast timeout not reported");
            check(coast_start>=0 && idle_ticks==(scenario==NO_DECELERATION?34:89),"coast duration");
        }
    }
}
/* Enter the same straight from left and right. Integrate the simulated
   chassis independently, with encoder quantization and unequal wheel lag. */
static void turn_exit(int sign){
    DriveConfig cfg;Drive_DefaultConfig(&cfg);
    NavPose chassis={0,0,sign*1.5707963f};
    DriveController d;DriveInput in={0};
    in.imu_ready=1;in.now_ms=10;in.imu_sequence=1;
    NavPoint goal={1,.7f,0,0,1,NAV_POINT_CELL,0};
    check(Drive_Init(&d,&cfg,chassis) && Drive_Update(&d,&in),"turn init");
    check(Drive_Start(&d,1) && Drive_SetPoint(&d,&goal),"turn start");
    d.maze_forward_limit=.65f;
    float speed[2]={0},residual[2]={0},overshoot=0;
    for(int tick=0;tick<500 && chassis.x<.30f;tick++){
        for(unsigned k=0;k<2;k++){
            float gain=k?1.0f:.94f;
            float lag=k?.16f:.12f;
            speed[k]+=.01f*(gain*d.requested_mps[k]-speed[k])/lag;
            residual[k]+=speed[k]*.01f/cfg.metres_per_count[k];
            int counts=lroundf(residual[k]);residual[k]-=counts;
            in.delta_count[k]=counts*cfg.encoder_forward_sign[k];
        }
        in.gyro_z_rps=(speed[1]-speed[0])/cfg.track_m;
        Nav_Odometry(&chassis,speed[0]*.01f,speed[1]*.01f,cfg.track_m,.01f*in.gyro_z_rps,1);
        overshoot=fmaxf(overshoot,-sign*chassis.theta);
        in.now_ms+=10;in.imu_sequence++;
        check(Drive_Update(&d,&in),"turn exit fault");
    }
    printf("90 degree turn from sign %d: overshoot %.2f deg\n",sign,overshoot*57.29578f);
    check(overshoot<.21f,"turn overshoot exceeded 12 degrees");
    check(chassis.x>=.30f,"turn did not exit");
}
/* Replay a turn from forward cruise with an inner wheel that keeps rolling
   while the outside wheel pushes the chassis. Exercise both directions. */
static void coupled_coast(int inner){
    DriveConfig c;Drive_DefaultConfig(&c);
    DriveController d;DriveInput in={0};
    in.now_ms=10;in.imu_ready=1;in.imu_sequence=1;
    NavPoint goal={1,2.1f,0,0,1,NAV_POINT_CELL,0};
    check(Drive_Init(&d,&c,(NavPose){0,0,0}) && Drive_Update(&d,&in),"coast init");
    check(Drive_Start(&d,1) && Drive_SetPoint(&d,&goal),"coast start");
    d.maze_forward_limit=.5f;
    float speed[2]={0},min_outer=1;int reversed=0;
    for(int k=0;k<250 && !reversed;k++){
        d.pose.theta=k<65?0:(inner?1.57f:-1.57f);
        for(int i=0;i<2;i++){
            float v=d.requested_mps[i];
            if(k>=65 && i==inner && speed[i]>0 && v>=0 && v<speed[i]){
                float drag_floor=.24f*fmaxf(0,d.requested_mps[1-i]);
                v=fmaxf(v,fminf(speed[i],fmaxf(speed[i]-.007f,drag_floor)));
            }
            speed[i]=v;
            in.delta_count[i]=c.encoder_forward_sign[i]*lroundf(v*.01f/c.metres_per_count[i]);
        }
        in.now_ms+=10;in.imu_sequence++;
        if(!Drive_Update(&d,&in)){
            fprintf(stderr,"wheel %d tick %d fault %d speeds %.3f %.3f\n",inner,k,d.fault,speed[0],speed[1]);
            check(0,"coupled coast fault");
        }
        if(d.reversal_coast_ms[inner])min_outer=fminf(min_outer,d.requested_mps[1-inner]);
        if(k>65 && speed[inner]<-.04f)reversed=1;
    }
    printf("Wheel %d coupled coast: outside minimum %.3f m/s, reversed %d\n",inner,min_outer,reversed);
    check(min_outer<.1f && reversed,"outside wheel failed to slow for reversal");
}
/* Use applied duty, including real bridge wake/ramp timing, to drive an
   asymmetric plant. Log differential tracking and cross-track distance. */
static void asymmetric_straight(int weak,int speed_changes,int delayed){
    DriveConfig c;Drive_DefaultConfig(&c);
    DriveController d;DriveInput in={0};MotorCore motor;
    in.now_ms=10;in.imu_ready=1;in.imu_sequence=1;
    NavPoint goal={1,2.1f,0,0,1,NAV_POINT_CELL,0};
    check(Drive_Init(&d,&c,(NavPose){0,0,0}) && Drive_Update(&d,&in),"straight init");
    check(Drive_Start(&d,1) && Drive_SetPoint(&d,&goal),"straight start");
    MotorCore_Init(&motor,10);check(MotorCore_NavBegin(&motor,10000,10),"motor begin");
    d.maze_forward_limit=.5f;
    float speed[2]={0},counts[2]={0},sum=0,lateral=0;int samples=0;
    float drive_history[2][6]={{0}},yaw_squared=0,heading_travel=0;
    int cruise_samples=0;
    NavPose chassis={0};
    for(int k=0;k<700 && d.state==DRIVE_TRACKING;k++){
        if(speed_changes){
            /* Exercise the 0.52 m/s straight request and a later braking
               transition with the power ceiling and asymmetric friction. */
            d.maze_forward_limit=chassis.x<.35f?.24f:chassis.x<1.10f?.52f:.34f;
        }
        for(int i=0;i<2;i++){
            MotorWheel *w=&motor.wheel[i];
            float duty=w->phase==MOTOR_RUN?w->duty:0;
            in.applied_permille[i]=(int32_t)duty*w->direction;
            float rolling=fmaxf(0,duty-(i?180:50))*(i==weak?.0010f:.0015f);
            float effort=rolling*w->direction*c.motor_forward_sign[i];
            float applied=delayed?drive_history[i][k%6]:effort;
            drive_history[i][k%6]=effort;
            speed[i]+=.01f/.09f*(applied-speed[i]);
            counts[i]+=speed[i]*.01f/c.metres_per_count[i];
            int pulses=lroundf(counts[i]);counts[i]-=pulses;
            in.delta_count[i]=pulses*c.encoder_forward_sign[i];
        }
        in.gyro_z_rps=(speed[1]-speed[0])/c.track_m;
        Nav_Odometry(&chassis,speed[0]*.01f,speed[1]*.01f,c.track_m,in.gyro_z_rps*.01f,1);
        lateral=fmaxf(lateral,fabsf(chassis.y));
        if(chassis.x>.35f && chassis.x<1.8f){
            yaw_squared+=in.gyro_z_rps*in.gyro_z_rps;
            heading_travel+=fabsf(in.gyro_z_rps)*.01f;cruise_samples++;
        }
        if(chassis.x<1.9f){
            float e=(d.requested_mps[0]-d.requested_mps[1])-(speed[0]-speed[1]);
            sum+=e*e;samples++;
        }
        in.now_ms+=10;in.imu_sequence++;
        check(Drive_Update(&d,&in),"straight drive fault");
        check(MotorCore_ClosedSet(&motor,d.electrical_permille[0],d.electrical_permille[1],in.now_ms),"motor set");
        MotorCore_Tick(&motor,in.now_ms);
    }
    float rms=sqrtf(sum/samples);
    printf("Weak wheel %d, speed changes %d: RMS differential error %.1f mm/s, peak lateral %.1f mm\n",
           weak,speed_changes,1000*rms,1000*lateral);
    if(delayed){
        check(cruise_samples>0,"delayed straight never reached cruise interval");
        float yaw_rms=sqrtf(yaw_squared/cruise_samples);
        printf("Delayed straight %d: RMS yaw %.3f rad/s, accumulated heading change %.1f deg\n",
               weak,yaw_rms,heading_travel*57.29578f);
        check(yaw_rms<.15f && heading_travel<.40f,"repeated steering oscillation on straight");
        check(d.state==DRIVE_DONE && chassis.x>2.05f,"delayed straight tracking");
        return;
    }
    check(d.state==DRIVE_DONE && chassis.x>2.05f,"straight tracking");
    float lateral_limit=weak?.025f:.009f;
    float rms_limit=speed_changes?(weak?.032f:.017f):(weak?.042f:.020f);
    check(lateral<lateral_limit && rms<rms_limit,"wheel imbalance regression");
}
static void replay_clearance_restart(void){
    DriveConfig c;Drive_DefaultConfig(&c);
    DriveController d;DriveInput in={0};in.imu_ready=1;in.imu_sequence=1;in.now_ms=10;
    NavPose stopped={1.110f,2.814f,-.069f};
    NavPoint goal={1,1.4f,2.8f,0,1,NAV_POINT_CELL,0};
    check(Drive_Init(&d,&c,stopped) && Drive_Update(&d,&in),"field init");
    check(Drive_Start(&d,1) && Drive_SetPoint(&d,&goal),"field point");
    d.maze_forward_limit=0;
    for(int k=0;k<50;k++){
        in.now_ms+=10;in.imu_sequence++;
        check(Drive_Update(&d,&in),"field zero speed");
        check(!d.electrical_permille[0] && !d.electrical_permille[1],"unexpected pivot at zero clearance speed");
    }
    /* One bridge starts immediately, the other has 200 ms of dead time. */
    d.maze_forward_limit=.50f;
    float lead=0;
    for(int k=0;k<20;k++){
        in.now_ms+=10;in.imu_sequence++;
        in.delta_count[0]=lroundf(d.requested_mps[0]*.01f/c.metres_per_count[0]);
        in.gyro_z_rps=-d.requested_mps[0]/c.track_m;
        check(Drive_Update(&d,&in),"staggered restart");
        lead=fmaxf(lead,d.requested_mps[0]);
    }
    printf("Field replay: leading request during bridge delay %.3f m/s\n",lead);
    check(lead<.19f && d.requested_mps[1]>0,"one-wheel restart");
}
int main(void){
    replay_clearance_restart();
    for(int weak=0;weak<2;weak++){
        asymmetric_straight(weak,0,0);
        asymmetric_straight(weak,1,0);
        asymmetric_straight(weak,0,1);
    }
    coupled_coast(0);coupled_coast(1);
    turn_exit(1);turn_exit(-1);
    for(int s=SHORT_COAST;s<=SLOW_DECELERATION;s++)run((enum Scenario)s);
    return 0;
}

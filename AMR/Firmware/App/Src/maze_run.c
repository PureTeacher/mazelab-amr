#include "maze_run.h"
#include "nav_runtime.h"
#include "lidar.h"
#include "board.h"
#include "motor_bench.h"
#include "speed_bench.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

MazeRun maze;
static NavPose estimate,scan_origin;
static uint32_t began,at_cell,still_since,last_scan,scans,completed,leg_start;
static int departed,arrived,looking,looked;
static unsigned previous_open;
static uint32_t approach_generation;
static unsigned approach_open;
static int approach_preview;
static uint32_t blind_since,recovery_generation,last_recovery;
static unsigned recovery_scans;
static int waiting_for_front,recovered_front;
static int destination(void){return maze.returning?maze.home:maze.goal;}
int Maze_Busy(void){return maze.state==MAZE_SCAN || maze.state==MAZE_MOVE;}
static void settle(uint32_t now){
    scan_origin=NavRuntime_Pose();
    maze.state=MAZE_SCAN;still_since=at_cell=now;scans=0;previous_open=0;
    last_scan=g_lidar.latest.generation;
}
int Maze_Start(const uint8_t *p,uint32_t id){
    if(!id || id==maze.run_id || Maze_Busy() || g_nav.active || g_nav.armed ||
       g_motor.active || g_speed.active || g_board_fault || !MotorBench_OutputsIdle())return 0;
    for(int i=0;i<4;i++)if(p[i]>4)return 0;
    memset(&maze,0,sizeof(maze));maze.run_id=id;
    maze.home=maze.cell=p[1]*5+p[0];maze.goal=p[3]*5+p[2];maze.next=maze.cell;
    estimate=(NavPose){p[0]*CELL_M,p[1]*CELL_M,HALF_PI};
    waiting_for_front=recovered_front=0;
    looking=looked=0;arrived=departed=0;leg_start=0;began=HAL_GetTick();settle(began);
    return 1;
}
static void stop_with_reason(uint8_t fault,uint32_t reason){
    if(!Maze_Busy())return;
    if(!g_nav.fault || fault==12)NavRuntime_Fail(reason);
    else if(g_nav.active || g_nav.armed)NavRuntime_Fail(g_nav.fault);
    MotorBench_Stop();maze.fault=fault;maze.state=MAZE_FAULT;
}
void Maze_Stop(uint8_t fault){stop_with_reason(fault,fault);}
static int inside(NavPose pose,int c){
    return fabsf(pose.x-CELL_M*(c%5))<.35f && fabsf(pose.y-CELL_M*(c/5))<.35f;
}
static void timing(uint32_t now,NavPose p){
    int start=maze.returning?maze.goal:maze.home,end=maze.returning?maze.home:maze.goal;
    if(!departed && !inside(p,start)){departed=1;leg_start=now;}
    uint32_t *result=maze.returning?&maze.return_ms:&maze.outbound_ms;
    if(departed && !arrived && inside(p,end)){*result=now-leg_start;arrived=1;}
}
/* The active goal remains a braking point until two different scans show an
   exit. A missed rolling observation simply leads to the stationary scan. */
static void rolling_cell(const ScanSnapshot *s,NavPose p,const DriveInput *in){
    int c=maze.next;
    if(looking || approach_generation==s->generation ||
       in->now_ms-g_nav.started_ms+6000U>=g_nav.run_limit_ms)return;
    unsigned previous=approach_generation+1U==s->generation?approach_open:0;
    int previous_preview=approach_preview;
    approach_preview=0;
    approach_generation=s->generation;approach_open=0;
    float dx=CELL_M*(c%5)-p.x,dy=CELL_M*(c/5)-p.y;
    float age=(Board_Micros()-s->timestamp_us)*.000001f+.0005f*s->duration_ms;
    if(age>.16f || fabsf(in->gyro_z_rps)>.60f)return;
    float speed=.0005f*(g_nav.measured_left_mmps+g_nav.measured_right_mmps);
    NavPose sample={p.x-speed*age*cosf(p.theta),p.y-speed*age*sinf(p.theta),
                    Nav_Wrap(p.theta-age*in->gyro_z_rps)};
    if(hypotf(dx,dy)>.22f){
        /* Collect the first doorway observation on entry. Only its bitmask
           survives this scan. The normal handoff still requires the next
           revolution and the original centre-distance and planning checks. */
        if(c!=destination() && hypotf(sample.x-CELL_M*(c%5),sample.y-CELL_M*(c/5))<.30f){
            MazeMap preview=maze.map;
            NavPose observed_pose=sample;
            approach_open=Maze_Observe(&preview,c,&observed_pose,s);
            approach_preview=1;
        }
        int step=c-maze.cell;
        int direction=step==1?0:step==5?1:step==-1?2:3;
        if(speed>.06f && fabsf(Nav_Wrap(sample.theta-direction*HALF_PI))<.25f){
            int observed=inside(sample,c)?c:maze.cell;
            NavRuntime_CorrectMazePose(Maze_CorridorCorrection(&maze.map,observed,direction,sample,s));
        }
        return;
    }
    if(c==destination())return;
    MazeMap candidate=maze.map;
    NavPose matched=sample;
    unsigned seen=Maze_Observe(&candidate,c,&matched,s);
    approach_open=seen;
    /* Plan with all currently visible exits; require that the selected exit
       was also visible in the preceding scan. */
    int d=Maze_Next(&candidate,&maze.visits,c,destination(),seen,maze.returning,1);
    if(d<0 || !(previous&(1U<<d)))return;
    if(!maze.returning && Maze_NeedsView(&candidate,&maze.visits,c,d,previous&seen))return;
    int n=Maze_Neighbor(c,d);
    if(n==maze.cell)return;
    int straight=(n-c)==(c-maze.cell);
    /* A first observation made near the entrance has a more oblique view.
       Use it only when the vehicle is close to the centre at handoff. */
    if(previous_preview && hypotf(dx,dy)>.12f)return;
    if(!straight && hypotf(dx,dy)>.17f)return;
    NavPose correction={matched.x-sample.x,matched.y-sample.y,Nav_Wrap(matched.theta-sample.theta)};
    NavPoint point={g_nav.epoch,CELL_M*(n%5),CELL_M*(n/5),d*HALF_PI,1,NAV_POINT_CELL,0};
    if(!NavRuntime_ContinueCell(&point,correction))return;
    maze.map=candidate;Maze_Crossed(&maze.map,&maze.visits,maze.cell,c);
    maze.cell=c;maze.next=n;approach_open=0;looked=0;
}
static float clearance_limit(float range,const ScanSnapshot *s){
    /* Reserve travel during scan acquisition, scan age and one control cycle,
       then measured passive braking at 0.4 m/s² with 85 mm above the interlock. */
    float delay=.03f+s->duration_ms*.001f+(Board_Micros()-s->timestamp_us)*.000001f;
    float allowance=.4f*delay;
    return sqrtf(allowance*allowance+.8f*fmaxf(0,range-.290f))-allowance;
}
void Maze_Service(uint32_t *epoch,const DriveInput *in){
    if(!Maze_Busy())return;
    uint32_t now=in->now_ms;
    if((int32_t)(now-began)<0)return; /* Control sampled before RX acquired the mutex. */
    const ScanSnapshot *s=&g_lidar.latest;
    unsigned scan_fault=0;
    if(LidarLink_State()!=6 || !s->generation)scan_fault=MAZE_LIDAR_UNREADY;
    else if(Board_Micros()-s->timestamp_us>=400000U)scan_fault=MAZE_LIDAR_STALE;
    else if(s->valid_bins<32)scan_fault=MAZE_LIDAR_SPARSE;
    if(now-began>=600000U || g_board_fault || g_speed_request.commit || g_motor_request.commit){
        Maze_Stop(11);return;
    }
    if(maze.state==MAZE_MOVE){
        NavPose p=NavRuntime_Pose();timing(now,p);
        float range=Maze_ForwardRange(s);
        int forward=g_nav.requested_left_mmps+g_nav.requested_right_mmps>20;
        if(!scan_fault && range<=0 && forward && g_nav.active && !waiting_for_front){
            if(recovered_front && now-last_recovery<2000U)scan_fault=MAZE_FRONT_SPARSE;
            waiting_for_front=1;blind_since=now;recovery_generation=s->generation;recovery_scans=0;
            approach_open=0;
        }
        if(!scan_fault && range>0 && range<.205f && (forward || waiting_for_front))
            scan_fault=MAZE_FRONT_OBSTACLE;
        if(!scan_fault && waiting_for_front && g_nav.active){
            if(now-blind_since>=1000U)scan_fault=MAZE_FRONT_SPARSE;
            else{
                if(s->generation!=recovery_generation){
                    recovery_generation=s->generation;
                    if(range>.290f)recovery_scans++;else recovery_scans=0;
                }
                if(recovery_scans<2 || abs(g_nav.measured_left_mmps)>18 ||
                   abs(g_nav.measured_right_mmps)>18){
                    NavRuntime_HoldForScan();return;
                }
                waiting_for_front=0;recovered_front=1;last_recovery=now;
            }
        }
        if(scan_fault){
            stop_with_reason(12,scan_fault);return;
        }
        if(g_nav.active){
            NavRuntime_MazeLimit(clearance_limit(range,s));
            rolling_cell(s,p,in);
            return;
        }
        if(g_nav.completed==completed || g_nav.fault){Maze_Stop(13);return;}
        estimate=p;
        if(looking){looking=0;settle(now);return;}
        Maze_Crossed(&maze.map,&maze.visits,maze.cell,maze.next);
        maze.cell=maze.next;looked=0;
        if(maze.cell==(maze.returning?maze.home:maze.goal)){
            if(maze.returning){maze.state=MAZE_DONE;return;}
            maze.returning=1;arrived=departed=0;
        }
        settle(now);return;
    }
    /* An isolated count at the tail of a stop need not discard an entire
       revolution. Bound motion throughout the scan using encoder increments,
       filtered speeds and the gyro. Arming still requires zero counts. */
    if(abs(in->delta_count[0])>1 || abs(in->delta_count[1])>1 ||
       abs(g_nav.measured_left_mmps)>10 || abs(g_nav.measured_right_mmps)>10 ||
       fabsf(in->gyro_z_rps)>.05f)still_since=now;
    if(now-at_cell>8000U){Maze_Stop(14);return;}
    if(scan_fault || !in->imu_ready || !g_nav.pose_valid || in->imu_age_ms>30 ||
       s->generation==last_scan || in->delta_count[0] || in->delta_count[1] ||
       now-still_since < 30U+s->duration_ms+(Board_Micros()-s->timestamp_us)/1000U)return;
    if(s->generation!=last_scan+1U){previous_open=0;scans=0;}
    last_scan=s->generation;
    if(maze.goal==maze.home){maze.state=MAZE_DONE;return;}
    /* Wheels can coast after PWM is removed. Transport the encoder/gyro
       displacement into the map frame before matching each stationary scan. */
    NavPose raw=NavRuntime_Pose();
    float frame_angle=Nav_Wrap(estimate.theta-scan_origin.theta);
    float dx=raw.x-scan_origin.x,dy=raw.y-scan_origin.y;
    estimate.x+=cosf(frame_angle)*dx-sinf(frame_angle)*dy;
    estimate.y+=sinf(frame_angle)*dx+cosf(frame_angle)*dy;
    estimate.theta=Nav_Wrap(estimate.theta+Nav_Wrap(raw.theta-scan_origin.theta));
    scan_origin=raw;
    unsigned seen=Maze_Observe(&maze.map,maze.cell,&estimate,s);
    unsigned confirmed=previous_open & seen;previous_open=seen;
    if(++scans<2)return;
    int d=Maze_Next(&maze.map,&maze.visits,maze.cell,destination(),confirmed,maze.returning,scans<=3 || (maze.returning && !looked));
    /* An ambiguous or occluded doorway needs another view. Pivot once
       in the cell, then require fresh stationary clearance before driving. */
    if(!looked && !maze.returning && Maze_NeedsView(&maze.map,&maze.visits,maze.cell,d,confirmed))d=-1;
    int pivot=d<0;
    if(pivot && (looked || now-at_cell<1500U))return;
    int n=pivot?maze.cell:Maze_Neighbor(maze.cell,d);
    NavCommand cmd={*epoch+1,NAV_TARGET,CELL_M*(n%5),CELL_M*(n/5)};
    NavPoint point={cmd.epoch,cmd.x,cmd.y,d*HALF_PI,1,NAV_POINT_CELL,0};
    if(pivot){
        cmd.type=NAV_TURN;cmd.x=90;cmd.y=0;
        point.x=estimate.x;point.y=estimate.y;
        point.heading=Nav_Wrap(estimate.theta+HALF_PI);point.corner=NAV_POINT_TURN;
    }
    if(!NavRuntime_Arm(*epoch,&estimate,60000U,now))return;
    *epoch=cmd.epoch;NavRuntime_OnCommand(&cmd);
    if(!NavRuntime_Start(&cmd,now) || !NavRuntime_SetPoint(&point)){Maze_Stop(15);return;}
    NavRuntime_MazeLimit(clearance_limit(Maze_ForwardRange(s),s));
    approach_generation=s->generation;approach_open=0;approach_preview=0;
    if(pivot)looking=looked=1;
    maze.next=n;completed=g_nav.completed;maze.state=MAZE_MOVE;
}

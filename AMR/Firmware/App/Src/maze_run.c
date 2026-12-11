#include "maze_run.h"
#include "nav_runtime.h"
#include "lidar.h"
#include "board.h"
#include "motor_bench.h"
#include "speed_bench.h"
#include <math.h>
#include <string.h>

MazeRun maze;
static NavPose estimate;
static uint32_t began,at_cell,last_scan,scans,completed,leg_start;
static int departed,arrived,looking,looked;
static unsigned previous_open;
int Maze_Busy(void){return maze.state==MAZE_SCAN || maze.state==MAZE_MOVE;}
static void settle(uint32_t now){
    maze.state=MAZE_SCAN;at_cell=now;scans=0;previous_open=0;
    last_scan=g_lidar.latest.generation;
}
int Maze_Start(const uint8_t *p,uint32_t id){
    if(!id || id==maze.run_id || Maze_Busy() || g_nav.active || g_nav.armed ||
       g_motor.active || g_speed.active || g_board_fault || !MotorBench_OutputsIdle())return 0;
    for(int i=0;i<4;i++)if(p[i]>4)return 0;
    memset(&maze,0,sizeof(maze));maze.run_id=id;
    maze.home=maze.cell=p[1]*5+p[0];maze.goal=p[3]*5+p[2];maze.next=maze.cell;
    estimate=(NavPose){p[0]*CELL_M,p[1]*CELL_M,HALF_PI};
    looking=looked=0;arrived=departed=0;leg_start=0;began=HAL_GetTick();settle(began);
    return 1;
}
void Maze_Stop(uint8_t fault){
    if(!Maze_Busy())return;
    if(!g_nav.fault)NavRuntime_Fail(fault);
    else if(g_nav.active || g_nav.armed)NavRuntime_Fail(g_nav.fault);
    MotorBench_Stop();maze.fault=fault;maze.state=MAZE_FAULT;
}
static int inside(NavPose pose,int c){
    return fabsf(pose.x-CELL_M*(c%5))<.35f && fabsf(pose.y-CELL_M*(c/5))<.35f;
}
static void timing(uint32_t now,NavPose p){
    int start=maze.returning?maze.goal:maze.home,end=maze.returning?maze.home:maze.goal;
    if(!departed && !inside(p,start)){departed=1;leg_start=now;}
    uint32_t *result=maze.returning?&maze.return_ms:&maze.outbound_ms;
    if(departed && !arrived && inside(p,end)){*result=now-leg_start;arrived=1;}
}
void Maze_Service(uint32_t *epoch,const DriveInput *in){
    if(!Maze_Busy())return;
    uint32_t now=in->now_ms;
    if((int32_t)(now-began)<0)return; /* Control sampled before RX acquired the mutex. */
    const ScanSnapshot *s=&g_lidar.latest;
    int fresh=LidarLink_State()==6 && s->generation && s->valid_bins>=32 &&
              Board_Micros()-s->timestamp_us<400000U;
    if(now-began>=600000U || g_board_fault || g_speed_request.commit || g_motor_request.commit){
        Maze_Stop(11);return;
    }
    if(maze.state==MAZE_MOVE){
        NavPose p=NavRuntime_Pose();timing(now,p);
        if(!fresh || (!Maze_ForwardClear(s) && g_nav.requested_left_mmps+g_nav.requested_right_mmps>20)){
            Maze_Stop(12);return;
        }
        if(g_nav.active)return;
        if(g_nav.completed==completed || g_nav.fault){Maze_Stop(13);return;}
        estimate=p;
        if(looking){looking=0;settle(now);return;}
        Maze_Crossed(&maze.map,maze.cell,maze.next);
        maze.cell=maze.next;looked=0;
        if(maze.cell==(maze.returning?maze.home:maze.goal)){
            if(maze.returning){maze.state=MAZE_DONE;return;}
            maze.returning=1;arrived=departed=0;
        }
        settle(now);return;
    }
    if(now-at_cell>8000U){Maze_Stop(14);return;}
    if(!fresh || !in->imu_ready || !g_nav.pose_valid || in->imu_age_ms>30 ||
       s->generation==last_scan || in->delta_count[0] || in->delta_count[1] ||
       now-at_cell < 200U+s->duration_ms)return;
    last_scan=s->generation;
    if(maze.goal==maze.home){maze.state=MAZE_DONE;return;}
    unsigned seen=Maze_Observe(&maze.map,maze.cell,&estimate,s);
    unsigned confirmed=previous_open & seen;previous_open=seen;
    if(++scans<3)return;
    int d=Maze_Next(&maze.map,maze.cell,maze.returning?maze.home:maze.goal,confirmed);
    /* An ambiguous or occluded doorway needs another view. Pivot once
       in the cell, then require fresh stationary clearance before driving. */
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
    if(!NavRuntime_Arm(*epoch,&estimate,25000U,now))return;
    *epoch=cmd.epoch;NavRuntime_OnCommand(&cmd);
    if(!NavRuntime_Start(&cmd,now) || !NavRuntime_SetPoint(&point)){Maze_Stop(15);return;}
    if(pivot)looking=looked=1;
    maze.next=n;completed=g_nav.completed;maze.state=MAZE_MOVE;
}

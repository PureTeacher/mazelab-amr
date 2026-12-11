/* Host integration fixture. The environment owns the walls and generates
   raw clockwise LiDAR ranges; only the simulated sensors reach the firmware. */
#include "maze_run.h"
#include "nav_runtime.h"
#include "lidar.h"
#include "speed_bench.h"
#include "motor_bench.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
volatile MotorEvidence g_motor;
volatile MotorRequest g_motor_request;
volatile SpeedEvidence g_speed;
volatile SpeedRequest g_speed_request;
volatile uint32_t g_board_fault;
LidarParser g_lidar;
static uint32_t ticks;
uint32_t HAL_GetTick(void){return ticks;}
uint32_t Board_Micros(void){return ticks*1000;}
uint32_t LidarLink_State(void){return 6;}
uint32_t MotorBench_OutputsIdle(void){return !g_motor.active;}
void MotorBench_Stop(void){g_motor.active=0;}
static int begin(uint32_t duration){(void)duration;g_motor.active=1;return 1;}
static uint32_t active(void){return g_motor.active;}
static int output(int32_t l,int32_t r){(void)l;(void)r;return active();}
static int wall[11][11];
static void bounds(void){
    memset(wall,0,sizeof wall);
    for(int i=1;i<10;i+=2)wall[0][i]=wall[10][i]=wall[i][0]=wall[i][10]=1;
}
static unsigned seed=42;
static unsigned random32(void){seed=1664525*seed+1013904223;return seed;}
static void layout(int trial){
    bounds();
    if(!trial || trial==42){
        int edges[][2]={{2,9},{5,8},{7,8},{4,7},{4,5},{6,7},{8,5},{5,4},{7,4},{2,5},{2,3},{3,2},{7,2},{8,1}};
        for(unsigned i=0;i<sizeof edges/sizeof *edges;i++)wall[edges[i][1]][edges[i][0]]=1;
    }else{
        for(int y=1;y<10;y++)for(int x=1;x<10;x++)if((x+y)%2)wall[y][x]=1;
        int seen[25]={1},stack[25]={0},top=1;
        while(top){
            int c=stack[top-1],choices[4],count=0;
            for(int d=0;d<4;d++){int n=Maze_Neighbor(c,d);if(n>=0 && !seen[n])choices[count++]=n;}
            if(!count){top--;continue;}
            int n=choices[(random32()>>16)%count];seen[n]=1;stack[top++]=n;
            wall[c/5+n/5+1][c%5+n%5+1]=0;
        }
    }
}
/* The C1 zero ray in this fixture points toward the rear of the chassis. */
enum { REAR_ZERO_BIN = SENSOR_SCAN_BINS/2 };
static void scan(NavPose p){
    ScanSnapshot *s=&g_lidar.latest;
    for(int i=0;i<SENSOR_SCAN_BINS;i++){
        float a=p.theta+2*HALF_PI-(i+.5f)*4*HALF_PI/SENSOR_SCAN_BINS;
        float vx=cosf(a),vy=sinf(a),best=9;
        for(int k=0;k<=5;k++){
            float line=(k-.5f)*CELL_M;
            if(fabsf(vx)>.0001f){
                float t=(line-p.x)/vx;int row=(int)floorf((p.y+t*vy)/CELL_M+.5f);
                if(t>0 && t<best && row>=0 && row<5 && wall[2*row+1][2*k])best=t;
            }
            if(fabsf(vy)>.0001f){
                float t=(line-p.y)/vy;int col=(int)floorf((p.x+t*vx)/CELL_M+.5f);
                if(t>0 && t<best && col>=0 && col<5 && wall[2*k][2*col+1])best=t;
            }
        }
        s->distance_mm[i]=(uint16_t)lroundf(best*1000);
    }
    s->generation++;s->valid_bins=SENSOR_SCAN_BINS;s->timestamp_us=Board_Micros();s->duration_ms=100;
}
static void trial(int number,int lose_sensor){
    DriveConfig cfg;Drive_DefaultConfig(&cfg);cfg.speed_limit_mps=.24f;
    NavOutputHooks hooks={begin,output,MotorBench_Stop,active,MotorBench_OutputsIdle};
    assert(NavRuntime_Init(&cfg,&hooks));
    layout(number);
    int home=number?(random32()>>16)%25:5;
    int goal=number?(home+1+(random32()>>16)%24)%25:17;
    if(number==42){home=15;goal=20;}
    uint8_t coords[]={home%5,home/5,goal%5,goal/5};
    NavPose p={CELL_M*(home%5),CELL_M*(home/5),HALF_PI};
    uint32_t epoch=0;float residual[2]={0};int dropped=0,saw_pivot=0;
    assert(Maze_Start(coords,number+1));
    for(int i=0;i<60010 && Maze_Busy();i++){
        ticks+=10;
        float l=g_nav.requested_left_mmps*.001f,r=g_nav.requested_right_mmps*.001f;
        float gyro=(r-l)/cfg.track_m;
        Nav_Odometry(&p,l*.01f,r*.01f,cfg.track_m,gyro*.01f,1);
        DriveInput in={0};in.now_ms=ticks;in.now_us=Board_Micros();in.imu_ready=1;in.imu_sequence=i+1;in.gyro_z_rps=gyro;
        for(int j=0;j<2;j++){
            residual[j]+=(j?r:l)*.01f/cfg.metres_per_count[j]*cfg.encoder_forward_sign[j];
            in.delta_count[j]=lroundf(residual[j]);residual[j]-=in.delta_count[j];
        }
        if(lose_sensor && maze.state==MAZE_MOVE)dropped=1;
        if(i%10==0 && !dropped){
            scan(p);
            if(number==42 && maze.state==MAZE_SCAN && maze.cell==20 && sinf(p.theta)>.8f){
                for(int j=-4;j<=4;j++)g_lidar.latest.distance_mm[(j+(int)SENSOR_SCAN_BINS)%SENSOR_SCAN_BINS]=350;
            }
        }
        NavRuntime_Service(&in,epoch,0,0);Maze_Service(&epoch,&in);
        if(maze.state==MAZE_MOVE){
            int a=maze.cell,b=maze.next;
            if(a==b)saw_pivot=1;
            else assert(!wall[a/5+b/5+1][a%5+b%5+1]);
        }
    }
    if(lose_sensor){assert(maze.state==MAZE_FAULT && maze.fault==12 && !active());return;}
    if(maze.state!=MAZE_DONE)printf("trial %d fault %u cell %u next %u controller %lu\n",number,maze.fault,maze.cell,maze.next,(unsigned long)g_nav.fault);
    fflush(stdout);
    if(number==42)assert(saw_pivot);
    assert(maze.state==MAZE_DONE && maze.cell==home && maze.returning && !active());
    assert(hypotf(p.x-CELL_M*(home%5),p.y-CELL_M*(home/5))<.14f);
}
/* Recreate the contradictory map in the field report. The south edge
   was open on entry to (0,4). A narrow cluster of returns then overlaps
   the expected wall distance; the rest of the doorway remains visible. */
static void test_arrival_scan(void){
    layout(0);
    NavPose p={0,4*CELL_M,HALF_PI};
    scan(p);
    MazeMap m={0};
    Maze_Crossed(&m,15,20);
    for(int j=-4;j<=4;j++)g_lidar.latest.distance_mm[(j+(int)SENSOR_SCAN_BINS)%SENSOR_SCAN_BINS]=350;
    unsigned clear=0;
    for(int i=0;i<4;i++)clear=Maze_Observe(&m,20,&p,&g_lidar.latest);
    printf("Arrival south evidence %d, observed exits %u\n",m.grid[8][1],clear);
    fflush(stdout);
    assert(m.grid[8][1]<0);
    /* A solid wall covering the whole doorway must still block motion. */
    for(int j=-20;j<=20;j++)g_lidar.latest.distance_mm[(j+(int)SENSOR_SCAN_BINS)%SENSOR_SCAN_BINS]=350;
    clear=Maze_Observe(&m,20,&p,&g_lidar.latest);
    assert(!(clear&(1U<<3)));
}
/* A world-facing oracle checks the asymmetrical junction and end wall.
   A second test checks which physical end the obstacle interlock protects. */
static void test_mount_orientation(void){
    layout(0);
    for(int heading=0;heading<4;heading++){
        MazeMap m={0};
        NavPose p={0,3*CELL_M,heading*HALF_PI};
        scan(p);
        unsigned open=Maze_Observe(&m,15,&p,&g_lidar.latest);
        assert((open&1U) && m.grid[7][2]<=-2 && m.grid[7][0]>=2);
        p=(NavPose){0,4*CELL_M,heading*HALF_PI};
        scan(p);open=Maze_Observe(&m,20,&p,&g_lidar.latest);
        assert((open&8U) && m.grid[10][1]>=2 && m.grid[8][1]<=-2);
    }
    ScanSnapshot s={0};
    for(int i=0;i<SENSOR_SCAN_BINS;i++)s.distance_mm[i]=1000;
    for(int j=-6;j<=6;j++)s.distance_mm[REAR_ZERO_BIN+j]=150;
    assert(!Maze_ForwardClear(&s));
    for(int i=0;i<SENSOR_SCAN_BINS;i++)s.distance_mm[i]=1000;
    for(int j=-6;j<=6;j++)s.distance_mm[(j+(int)SENSOR_SCAN_BINS)%SENSOR_SCAN_BINS]=150;
    assert(Maze_ForwardClear(&s));
}
int main(void){
    test_mount_orientation();
    test_arrival_scan();
    for(int i=0;i<41;i++)trial(i,0);
    trial(41,1);trial(42,0);puts("PASS published maze, 40 generated mazes, stale scan stop");
}

/* Host integration fixture. The environment owns the walls and generates
   raw clockwise LiDAR ranges; only the simulated sensors reach the firmware. */
#include "maze_run.h"
#include "nav_runtime.h"
#include "lidar.h"
#include "speed_bench.h"
#include "motor_bench.h"
#include <assert.h>
#include <stdlib.h>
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
static void scan_history(const NavPose *history,int samples){
    ScanSnapshot *s=&g_lidar.latest;
    for(int i=0;i<SENSOR_SCAN_BINS;i++){
        NavPose p=history[i*samples/SENSOR_SCAN_BINS];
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
static void scan(NavPose p){scan_history(&p,1);}
static void trial(int number,int fault_case,int lagged){
    DriveConfig cfg;Drive_DefaultConfig(&cfg);cfg.speed_limit_mps=.24f;
    NavOutputHooks hooks={begin,output,MotorBench_Stop,active,MotorBench_OutputsIdle};
    assert(NavRuntime_Init(&cfg,&hooks));
    layout(number);
    int home=number?(random32()>>16)%25:5;
    int goal=number?(home+1+(random32()>>16)%24)%25:17;
    if(number==42){home=15;goal=20;}
    if(fault_case==13){home=3;goal=17;} /* Coordinates from the 62.744 s field run. */
    if(fault_case==3){bounds();home=7;goal=12;}
    int junction_views=0,masked_scans=0,front_drops=0,held_ticks=0;
    if(fault_case==10){
        home=6;goal=17;
        for(int y=0;y<11;y++)for(int x=0;x<11;x++)wall[y][x]=(x+y)%2;
        for(int y=4;y<=8;y+=2)wall[y][3]=0;
        wall[7][4]=0;
    }
    int straight_trial=fault_case==8 || fault_case==9;
    if(straight_trial){bounds();home=0;goal=15;}
    int coast_ticks=0,checked_coast=0;
    uint8_t coords[]={home%5,home/5,goal%5,goal/5};
    NavPose p={CELL_M*(home%5),CELL_M*(home/5),HALF_PI};
    float max_straight_offset=0;
    if(straight_trial){
        float side=fault_case==8?1.0f:-1.0f;
        p.x+=side*.02f;
        p.theta+=side*.04f;
    }
    NavPose history[30];
    int scan_ticks=fault_case==14?30:10;
    float wheel[2]={0};
    uint32_t started=ticks;
    uint32_t corner_start=0,corner_total_ms=0;
    int corners=0,completed_corners=0;
    float outgoing_heading=0;
    int passes=0,stops=0;float min_east_range=9;
    uint32_t epoch=0;float residual[2]={0};int dropped=0,saw_pivot=0;
    static uint32_t run_id;
    assert(Maze_Start(coords,++run_id));
    for(int i=0;i<60010 && Maze_Busy();i++){
        ticks+=10;
        float l=g_nav.requested_left_mmps*.001f,r=g_nav.requested_right_mmps*.001f;
        if(lagged){
            float old_wheel[2]={wheel[0],wheel[1]};
            /* A second plant has 80 ms wheel response, asymmetric drive gain,
               a 0.55 m/s wheel ceiling, and scans acquired throughout each turn. */
            float left_gain=straight_trial ? (fault_case==8?.94f:1.0f) : .97f;
            float right_gain=fault_case==9?.94f:1.0f;
            wheel[0]+=(fmaxf(-.55f,fminf(.55f,left_gain*l))-wheel[0])*.01f/.09f;
            wheel[1]+=(fmaxf(-.55f,fminf(.55f,right_gain*r))-wheel[1])*.01f/.09f;
            /* Field trace at the east wall: during clockwise turn entry,
               zero PWM releases the inner wheel; it decays at ~0.4 m/s^2.
               Exercise the approach and the handoff with the same plant. */
            if(fault_case==4 && !maze.returning && (maze.next==16 || maze.cell==16)){
                for(int k=0;k<2;k++){
                    if(old_wheel[k]>0 && wheel[k]<old_wheel[k])
                        wheel[k]=fmaxf(wheel[k],old_wheel[k]-.004f);
                }
            }
            l=wheel[0];r=wheel[1];
        }
        if(fault_case==3 && maze.returning && maze.state==MAZE_SCAN && coast_ticks<50){
            l=r=.4f*(1-coast_ticks/50.0f);coast_ticks++;
        }
        float gyro=(r-l)/cfg.track_m;
        Nav_Odometry(&p,l*.01f,r*.01f,cfg.track_m,gyro*.01f,1);
        DriveInput in={0};in.now_ms=ticks;in.now_us=Board_Micros();in.imu_ready=1;in.imu_sequence=i+1;in.gyro_z_rps=gyro;
        for(int j=0;j<2;j++){
            residual[j]+=(j?r:l)*.01f/cfg.metres_per_count[j]*cfg.encoder_forward_sign[j];
            in.delta_count[j]=lroundf(residual[j]);residual[j]-=in.delta_count[j];
        }
        if(fault_case==4 && !maze.returning && (maze.cell==16 || maze.next==16) && fabsf(p.y-2.10f)<.35f)
            min_east_range=fminf(min_east_range,1.05f-p.x);
        if(straight_trial && !maze.returning)
            max_straight_offset=fmaxf(max_straight_offset,fabsf(p.x));
        history[(i+scan_ticks-1)%scan_ticks]=p;
        if(fault_case==1 && maze.state==MAZE_MOVE)dropped=1;
        if(i%scan_ticks==0 && !dropped){
            if(lagged && i>=scan_ticks)scan_history(history,scan_ticks);else scan(p);
            g_lidar.latest.duration_ms=scan_ticks*10;
            if(fault_case==2 && passes && l+r>.4f){
                for(int j=-8;j<=8;j++)g_lidar.latest.distance_mm[REAR_ZERO_BIN+j]=160;
            }
            if(fault_case==11 && !front_drops && passes && l+r>.4f){
                for(int j=-8;j<=8;j++)g_lidar.latest.distance_mm[REAR_ZERO_BIN+j]=0;
                front_drops++;
            }
            if(fault_case==12 && junction_views<2 && !maze.returning && p.y>1.2f && p.y<1.54f && p.x<.3f){
                /* The entry is visible on arrival but the forward doorway is
                   initially ambiguous. Keep the central safety beams valid. */
                if(maze.state==MAZE_SCAN && maze.cell==10)junction_views++;
                for(int j=0;j<SENSOR_SCAN_BINS;j++){
                    float a=Nav_Wrap(p.theta+2*HALF_PI-(j+.5f)*4*HALF_PI/SENSOR_SCAN_BINS-HALF_PI);
                    if(fabsf(a)<.46f && fabsf(a)>.08f)g_lidar.latest.distance_mm[j]=0;
                }
                masked_scans++;
            }
            if(fault_case>=5 && fault_case<=7 && passes && l+r>.4f){
                if(fault_case==5)g_lidar.latest.generation=0;
                if(fault_case==6)g_lidar.latest.valid_bins=12;
                if(fault_case==7)
                    for(int j=-8;j<=8;j++)g_lidar.latest.distance_mm[REAR_ZERO_BIN+j]=0;
            }
            if(fault_case==10 && junction_views<2 && !maze.returning && fabsf(p.x-.7f)<.28f && fabsf(p.y-2.1f)<.29f){
                /* Side doorway gives no useful returns from the moving car.
                   A fresh stationary scan after retracing the corridor reveals it. */
                if(maze.state==MAZE_SCAN && (maze.visits.crossings[6][3]>=2 || maze.visits.crossings[8][3]>=2))
                    junction_views++;
                else{
                    for(int j=0;j<SENSOR_SCAN_BINS;j++){
                        float bearing=p.theta+2*HALF_PI-(j+.5f)*4*HALF_PI/SENSOR_SCAN_BINS;
                        if(fabsf(Nav_Wrap(bearing))<.65f)g_lidar.latest.distance_mm[j]=0;
                    }
                    masked_scans++;
                }
            }
            if(number==42 && maze.state==MAZE_SCAN && maze.cell==20 && sinf(p.theta)>.8f){
                for(int j=-4;j<=4;j++)g_lidar.latest.distance_mm[(j+(int)SENSOR_SCAN_BINS)%SENSOR_SCAN_BINS]=350;
            }
        }
        int old_cell=maze.cell,old_state=maze.state;
        NavRuntime_Service(&in,epoch,0,0);Maze_Service(&epoch,&in);
        if(maze.cell!=old_cell && old_state==MAZE_MOVE && maze.state==MAZE_MOVE &&
           abs(maze.cell-old_cell)!=abs(maze.next-maze.cell)){
            corner_start=ticks;
            corners++;
            outgoing_heading=atan2f(maze.next/5-maze.cell/5,maze.next%5-maze.cell%5);
        }
        if(corner_start && fabsf(Nav_Wrap(outgoing_heading-p.theta))<.174533f && .5f*(l+r)>=.30f){
            corner_total_ms+=ticks-corner_start;
            completed_corners++;
            corner_start=0;
        }
        if(fault_case==11 && front_drops && maze.state==MAZE_MOVE && !g_nav.requested_left_mmps &&
           !g_nav.requested_right_mmps && !g_nav.output_left_permille && !g_nav.output_right_permille)held_ticks++;
        if(fault_case==3 && maze.returning && old_state==MAZE_SCAN && maze.state==MAZE_MOVE){
            float e=fabsf(NavRuntime_Pose().y-p.y);
            printf("Post-coast rearm error %.3f m\n",e);fflush(stdout);
            assert(coast_ticks==50 && e<.02f);checked_coast=1;
        }
        if(number==0 && fault_case==0 && !maze.returning && maze.cell==16 && maze.next==11)
            assert(!"missed visible side wall and selected the south detour");
        if(fault_case==12 && !maze.returning && maze.cell==10 && maze.state==MAZE_MOVE)
            assert(maze.next!=home);
        if(maze.cell!=old_cell && maze.state==MAZE_MOVE && g_nav.active)passes++;
        if(maze.state==MAZE_SCAN && old_state==MAZE_MOVE)stops++;
        /* Verify physical wall separation independently of reported cells. */
        for(int row=0;row<11;row++)for(int col=0;col<11;col++){
            if(!wall[row][col])continue;
            float x=(col-1)*.35f,y=(row-1)*.35f;
            float dx=fabsf(p.x-x),dy=fabsf(p.y-y);
            if(col%2)dx=fmaxf(0,dx-.35f);else dy=fmaxf(0,dy-.35f);
            assert(hypotf(dx,dy)>.14f);
        }
        if(maze.state==MAZE_MOVE){
            int a=maze.cell,b=maze.next;
            if(a==b)saw_pivot=1;
            else assert(!wall[a/5+b/5+1][a%5+b%5+1]);
        }
    }
    if(lagged && maze.state==MAZE_DONE){
        /* Continue the physical model after the controller removes drive. */
        for(int i=0;i<100 && fmaxf(fabsf(wheel[0]),fabsf(wheel[1]))>.005f;i++){
            ticks+=10;
            wheel[0]*=8.0f/9;wheel[1]*=8.0f/9;
            float turn=(wheel[1]-wheel[0])*.01f/cfg.track_m;
            Nav_Odometry(&p,wheel[0]*.01f,wheel[1]*.01f,cfg.track_m,turn,1);
        }
    }
    if(number==0 && (!fault_case || fault_case==13)){
        printf("Rolling corners: %d/%d aligned and back to 0.30 m/s in %u ms total\n",
               completed_corners,corners,(unsigned)corner_total_ms);
        fflush(stdout);
        assert(completed_corners==corners && corners>0 && corner_total_ms<800U*(unsigned)corners);
        printf("Published maze (%d,%d) to (%d,%d): outbound %.2f s, return %.2f s, sum %.2f s\n",home%5,home/5,goal%5,goal/5,maze.outbound_ms*.001,maze.return_ms*.001,(maze.outbound_ms+maze.return_ms)*.001);
        printf("Plant %s: start to parked %.2f s, rolling handoffs %d, scan stops %d\n",
               lagged?"lagged":"ideal",(ticks-started)*.001,passes,stops);
        fflush(stdout);assert(passes>0 && maze.outbound_ms>0 && maze.return_ms>0);
        assert(maze.outbound_ms+maze.return_ms<50000 && ticks-started<50000);
    }
    if(fault_case==14){
        printf("300 ms scans: outbound %.2f s, return %.2f s, scan stops %d\n",
               maze.outbound_ms*.001,maze.return_ms*.001,stops);
        fflush(stdout);assert(maze.outbound_ms>0 && maze.outbound_ms<30000 && maze.return_ms>0);
    }
    if(fault_case==4){printf("East wall minimum axle clearance %.3f m\n",min_east_range);fflush(stdout);assert(min_east_range>=.245f);}
    if(straight_trial){
        printf("2.10 m straight, gain case %d: max lateral error %.1f mm\n",fault_case,1000*max_straight_offset);
        fflush(stdout);assert(max_straight_offset<.027f);
    }
    if(fault_case==10){
        printf("Intermittent side exit: %d masked scans, %d stationary views, final cell %d\n",
               masked_scans,junction_views,maze.cell);fflush(stdout);
        assert(masked_scans && junction_views>=2);
    }
    if(fault_case==3)assert(checked_coast);
    if(fault_case==11)assert(front_drops==1 && held_ticks>=10);
    if(fault_case==12)assert(junction_views==2 && masked_scans>2);
    if(fault_case==1 || fault_case==2 || (fault_case>=5 && fault_case<=7)){
        static const unsigned expected[]={0,MAZE_LIDAR_STALE,MAZE_FRONT_OBSTACLE,0,0,
                                         MAZE_LIDAR_UNREADY,MAZE_LIDAR_SPARSE,MAZE_FRONT_SPARSE};
        assert(maze.state==MAZE_FAULT && maze.fault==12 && !active());
        assert(g_nav.fault==expected[fault_case]);
        return;
    }
    if(maze.state!=MAZE_DONE)printf("trial %d fault %u cell %u next %u controller %lu\n",number,maze.fault,maze.cell,maze.next,(unsigned long)g_nav.fault);
    fflush(stdout);
    if(number==42)assert(saw_pivot);
    assert(maze.state==MAZE_DONE && maze.cell==home && maze.returning && !active());
    for(int y=0;y<11;y++)for(int x=0;x<11;x++){
        int edge=maze.map.grid[y][x];
        if((x+y)%2 && abs(edge)>=2)assert((edge>0)==wall[y][x]);
    }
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
    MazeVisits visits={0};
    Maze_Crossed(&m,&visits,15,20);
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
/* A 20 mm lateral offset shortly before a straight cell handoff must
   produce a small correction, in both directions on either axis. */
static void test_straight_guidance(void){
    for(int direction=0;direction<4;direction++){
        float h=direction*HALF_PI;
        for(int side=-1;side<=1;side+=2){
            NavPoint goal={1,.7f,.7f,h,1,NAV_POINT_CELL,0};
            NavPose pose={goal.x-.05f*cosf(h)-side*.02f*sinf(h),
                          goal.y-.05f*sinf(h)+side*.02f*cosf(h),Nav_Wrap(h)};
            NavPid pid={2.5f,.1f,0,0,0,1.0f,0};
            NavDemand d=Nav_Track(pose,goal,.165f,&pid,.01f);
            float rate=(d.right_mps-d.left_mps)/.165f;
            assert(!d.reached && side*rate<0 && fabsf(rate)<.60f);
            assert(d.left_mps>0 && d.right_mps>0);
        }
    }
}
/* The goal lies beyond an east wall. With equal speculative routes,
   the old planner repeatedly favored the already retraced south branch. */
static void test_repeated_corridor(void){
    MazeMap m={0};
    m.grid[7][4]=4;
    m.grid[8][3]=-2;
    MazeVisits visits={0};
    Maze_Crossed(&m,&visits,16,11);
    Maze_Crossed(&m,&visits,11,16);
    assert(Maze_Next(&m,&visits,16,17,10,0,1)==1);
    assert(Maze_NeedsView(&m,&visits,16,3,8));
    assert(Maze_Next(&m,&visits,16,17,8,0,1)<0);
    /* Return can use a confirmed route even if its edges were retraced. */
    m.grid[5][4]=-2;m.grid[6][5]=-2;
    assert(Maze_Next(&m,&visits,16,17,10,1,1)==3);
}
static void test_field_arrivals(void){
    NavPoint south={1,0,1.4f,-HALF_PI,1,NAV_POINT_CELL,0};
    NavPoint east={1,1.4f,.7f,0,1,NAV_POINT_CELL,0};
    NavPid pid={0};
    NavPose first={.043f,1.384f,-1.317f},second={1.422f,.742f,.235f};
    assert(Nav_Track(first,south,.165f,&pid,.01f).reached);
    assert(Nav_Track(second,east,.165f,&pid,.01f).reached);
    second.y+=.12f;
    assert(!Nav_Track(second,east,.165f,&pid,.01f).reached);
    second=(NavPose){1.20f,.7f,0};
    assert(!Nav_Track(second,east,.165f,&pid,.01f).reached);
}
static void test_first_retreat(void){
    MazeMap map={0};MazeVisits visits={0};
    Maze_Crossed(&map,&visits,5,10);
    assert(Maze_NeedsView(&map,&visits,10,3,8));
    map.grid[6][1]=4;map.grid[5][2]=4;
    assert(!Maze_NeedsView(&map,&visits,10,3,8)); /* confirmed cul-de-sac */
}
int main(void){
    test_first_retreat();
    test_field_arrivals();
    test_repeated_corridor();
    test_straight_guidance();
    MazeMap junction={0};MazeVisits visits={0};
    junction.grid[7][2]=-2; /* Goalward east exit seen only once. */
    junction.grid[8][1]=-2;
    assert(Maze_Next(&junction,&visits,15,17,2,0,1)<0);
    assert(Maze_Next(&junction,&visits,15,17,3,0,1)==0);
    assert(Maze_Next(&junction,&visits,15,17,2,0,0)==1);
    test_mount_orientation();
    test_arrival_scan();
    trial(0,8,1);trial(0,9,1);
    trial(0,4,1);
    trial(0,3,0);
    for(int i=0;i<41;i++)trial(i,0,0);
    trial(41,1,0);trial(42,0,0);trial(0,0,1);trial(0,2,1);for(int i=1;i<=40;i++)trial(i,0,1);for(int i=5;i<=7;i++)trial(0,i,1);
    trial(0,10,1);
    trial(0,11,1);
    trial(0,12,1);
    trial(0,13,1);
    trial(0,14,1);
    puts("PASS published maze, 80 generated maze trials, five LiDAR stop reasons");
}

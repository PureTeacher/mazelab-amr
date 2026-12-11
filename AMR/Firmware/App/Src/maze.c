#include "maze.h"
#include <math.h>
#include <stdlib.h>
static const int dx[]={1,0,-1,0},dy[]={0,1,0,-1};
int Maze_Neighbor(int c,int d) {
    int x=c%5+dx[d],y=c/5+dy[d];
    return x<0 || x>4 || y<0 || y>4 ? -1 : y*5+x;
}
/* Distinguish an odometry-confirmed crossing from ordinary free-ray
   evidence. Every move still needs fresh local clearance. */
enum { CROSSED = -6 };
void Maze_Crossed(MazeMap *map,int from,int to){
    if(from<0 || from>=25 || to<0 || to>=25 ||
       abs(from%5-to%5)+abs(from/5-to/5)!=1)return;
    map->grid[from/5+to/5+1][from%5+to%5+1]=CROSSED;
}
static int distance(int a,int b){return abs(a%5-b%5)+abs(a/5-b/5);}
int Maze_Next(const MazeMap *m,int start,int goal,unsigned clear){
    int cost[25],first[25],closed[25]={0};
    for(int i=0;i<25;i++){cost[i]=1000;first[i]=-1;}
    cost[start]=0;
    for(;;){
        int c=-1,best=1000;
        for(int i=0;i<25;i++){
            int f=cost[i]+distance(i,goal);
            if(!closed[i] && f<best){c=i;best=f;}
        }
        if(c<0 || c==goal)return c<0?-1:first[c];
        closed[c]=1;
        for(int d=0;d<4;d++){
            int n=Maze_Neighbor(c,d);
            int e=m->grid[2*(c/5)+1+dy[d]][2*(c%5)+1+dx[d]];
            if(n<0 || e>=2 || (c==start && !(clear&(1U<<d))))continue;
            int g=cost[c]+(e<=-2?1:3);
            if(g<cost[n]){cost[n]=g;first[n]=c==start?d:first[c];}
        }
    }
}
static int bin(float body){
    int i=(int)floorf((LASER_YAW_RAD-body)*SENSOR_SCAN_BINS/(4*HALF_PI));
    return (i%((int)SENSOR_SCAN_BINS)+(int)SENSOR_SCAN_BINS)%((int)SENSOR_SCAN_BINS);
}
static float clamp(float x,float lim){return fminf(lim,fmaxf(-lim,x));}
unsigned Maze_Observe(MazeMap *m,int c,NavPose *p,const ScanSnapshot *s){
    unsigned open=0;
    float adjust[2]={0},yaw=0;
    int count[2]={0},yaw_count=0;
    float lx=p->x+LASER_FORWARD_M*cosf(p->theta)-LASER_LEFT_M*sinf(p->theta);
    float ly=p->y+LASER_FORWARD_M*sinf(p->theta)+LASER_LEFT_M*cosf(p->theta);
    m->grid[2*(c/5)+1][2*(c%5)+1]=-4;
    for(int d=0;d<4;d++){
        float bearing=d*HALF_PI, wall=.35f+dx[d]*(CELL_M*(c%5)-lx)+dy[d]*(CELL_M*(c/5)-ly);
        int mid=bin(bearing-p->theta),walls=0,free_rays=0;
        float sum=0,first_n=0,first_t=0,last_n=0,last_t=0;
        int valid=0,left_hits=0,right_hits=0,near_rays=0;
        for(int j=-12;j<=12;j++){
            int i=(mid+j+(int)SENSOR_SCAN_BINS)%SENSOR_SCAN_BINS;
            float r=.001f*s->distance_mm[i];
            if(r<.06f)continue;
            float a=p->theta+LASER_YAW_RAD-(i+.5f)*4*HALF_PI/SENSOR_SCAN_BINS-bearing;
            float n=r*cosf(a),t=r*sinf(a);
            /* Clip to the interior of this edge; corner posts belong to two edges. */
            if(fabsf(t*wall/fmaxf(n,.01f))>.24f)continue;
            valid++;
            if(fabsf(n-wall)<.13f){
                if(j<=-4)left_hits++;
                if(j>=4)right_hits++;
                if(!walls){first_n=n;first_t=t;}
                last_n=n;last_t=t;sum+=n;walls++;
            }else if(n>wall+.17f)free_rays++;
            else if(n<wall-.13f)near_rays++;
        }
        int8_t *edge=&m->grid[2*(c/5)+1+dy[d]][2*(c%5)+1+dx[d]];
        if(walls>=6 && 3*walls>=2*valid && left_hits>=2 && right_hits>=2){
            if(*edge==CROSSED)continue;
            /* Match confirmed wall segments to the grid before inserting this scan. */
            if(*edge>=2){
                int axis=d%2,sign=dx[d]+dy[d];
                adjust[axis]+=sign*(wall-sum/walls);count[axis]++;
                if(fabsf(last_t-first_t)>.045f){
                    yaw+=atanf((last_n-first_n)/(last_t-first_t));yaw_count++;
                }
            }
            *edge=(int8_t)clamp(*edge+2,4);
        }else if(free_rays>=6 && 4*free_rays>=3*valid && walls<=1 && !near_rays){
            if(*edge!=CROSSED)*edge=(int8_t)clamp(*edge-2,4);
            if(*edge<=-2)open|=1U<<d;
        }
    }
    if(count[0])p->x+=clamp(adjust[0]/count[0],.035f)*.65f;
    if(count[1])p->y+=clamp(adjust[1]/count[1],.035f)*.65f;
    if(yaw_count)p->theta=Nav_Wrap(p->theta+clamp(yaw/yaw_count,.09f)*.5f);
    return open;
}
int Maze_ForwardClear(const ScanSnapshot *s){
    int valid=0,near=0;
    for(int j=-8;j<=8;j++){
        int i=(bin(0)+j+(int)SENSOR_SCAN_BINS)%SENSOR_SCAN_BINS;
        unsigned r=s->distance_mm[i];
        if(!r)continue;
        valid++;if(r<205)near++;
    }
    return valid>=4 && near<2;
}

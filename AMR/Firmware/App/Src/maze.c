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
void Maze_Crossed(MazeMap *map,MazeVisits *visits,int from,int to){
    if(from<0 || from>=25 || to<0 || to>=25 ||
       abs(from%5-to%5)+abs(from/5-to/5)!=1)return;
    int y=from/5+to/5+1,x=from%5+to%5+1;
    map->grid[y][x]=CROSSED;
    if(visits->crossings[y][x]<25)visits->crossings[y][x]++;
}
static int distance(int a,int b){return abs(a%5-b%5)+abs(a/5-b/5);}
static int plan(const MazeMap *m,const MazeVisits *visits,int start,int goal,unsigned clear,int known_only){
    int cost[25],first[25],closed[25]={0};
    for(int i=0;i<25;i++){cost[i]=10000;first[i]=-1;}
    cost[start]=0;
    for(;;){
        int c=-1,best=10000;
        for(int i=0;i<25;i++){
            int f=cost[i]+distance(i,goal);
            if(!closed[i] && f<best){c=i;best=f;}
        }
        if(c<0 || c==goal)return c<0?-1:first[c];
        closed[c]=1;
        for(int d=0;d<4;d++){
            int n=Maze_Neighbor(c,d);
            int e=m->grid[2*(c/5)+1+dy[d]][2*(c%5)+1+dx[d]];
            if(n<0 || (known_only && e>-2) || e>=2 || (c==start && !(clear&(1U<<d))))continue;
            int passes=visits->crossings[2*(c/5)+1+dy[d]][2*(c%5)+1+dx[d]];
            int revisit=known_only?0:2*passes;
            /* A distant wall fit is a hint until inspected from its own cell. */
            int g=cost[c]+(e<=-2?1:e==-1?2:e==1?6:3)+revisit;
            if(g<cost[n]){cost[n]=g;first[n]=c==start?d:first[c];}
        }
    }
}
static int choose(const MazeMap *m,const MazeVisits *visits,int start,int goal,unsigned clear,int returning){
    if(returning){
        int d=plan(m,visits,start,goal,clear,1);
        if(d>=0)return d;
    }
    return plan(m,visits,start,goal,clear,0);
}
/* A previously observed exit can be missing from just one scan. Allow a
   short recheck of the preferred route before committing to a detour.
   The first edge of any returned direction still requires current clearance. */
int Maze_Next(const MazeMap *m,const MazeVisits *visits,int start,int goal,unsigned clear,int returning,int recheck){
    if(!clear)return -1;
    unsigned candidates=clear;
    if(recheck){
        for(int d=0;d<4;d++){
            if(m->grid[2*(start/5)+1+dy[d]][2*(start%5)+1+dx[d]]<=-2)
                candidates|=1U<<d;
        }
    }
    int direction=choose(m,visits,start,goal,candidates,returning);
    return direction>=0 && (clear&(1U<<direction))?direction:-1;
}
/* A moving scan can miss a side opening. Before traversing a well-used
   edge again, obtain a stationary view of any still unresolved exit. */
int Maze_NeedsView(const MazeMap *m,const MazeVisits *v,int c,int direction,unsigned open){
    if(direction<0)return 0;
    int y=2*(c/5)+1,x=2*(c%5)+1;
    if(!v->crossings[y+dy[direction]][x+dx[direction]])return 0;
    for(int d=0;d<4;d++){
        if(d!=direction && Maze_Neighbor(c,d)>=0 && !(open&(1U<<d)) &&
           m->grid[y+dy[d]][x+dx[d]]<2)return 1;
    }
    return 0;
}
static int bin(float body){
    int i=(int)floorf((LASER_YAW_RAD-body)*SENSOR_SCAN_BINS/(4*HALF_PI));
    return (i%((int)SENSOR_SCAN_BINS)+(int)SENSOR_SCAN_BINS)%((int)SENSOR_SCAN_BINS);
}
static float clamp(float x,float lim){return fminf(lim,fmaxf(-lim,x));}
/* Look through a currently visible doorway at the side edges of its neighbour.
   Require returns at separated points inside a wall segment. A hint can only
   influence the route cost, never authorize travel or close a doorway. */
static void observe_neighbour_sides(MazeMap *m,int c,unsigned open,float lx,float ly,
                                    float heading,const ScanSnapshot *s){
    for(int d=0;d<4;d++){
        int n=Maze_Neighbor(c,d);
        if(n<0 || !(open&(1U<<d)))continue;
        for(int side=-1;side<=1;side+=2){
            int ex=-side*dy[d],ey=side*dx[d];
            int8_t *edge=&m->grid[2*(n/5)+1+ey][2*(n%5)+1+ex];
            if(abs(*edge)>=2)continue;
            float x=CELL_M*(n%5)+.5f*CELL_M*ex-lx;
            float y=CELL_M*(n/5)+.5f*CELL_M*ey-ly;
            int hits=0,beyond=0,previous_bin=-1;
            for(int sample=-2;sample<=2;sample++){
                float rx=x+.08f*sample*dx[d],ry=y+.08f*sample*dy[d];
                int i=bin(atan2f(ry,rx)-heading);
                if(i==previous_bin)continue;
                previous_bin=i;
                float range=.001f*s->distance_mm[i];
                float residual=range-hypotf(rx,ry);
                if(fabsf(residual)<.070f)hits++;
                if(residual>.22f)beyond++;
            }
            if(hits>=4)*edge=1;
            else if(beyond>=3 && !hits)*edge=-1;
        }
    }
}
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
            float lateral=dx[d]*(ly-CELL_M*(c/5))-dy[d]*(lx-CELL_M*(c%5));
            if(fabsf(lateral+t*wall/fmaxf(n,.01f))>.24f)continue;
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
            if(*edge==-1)*edge=0;
            *edge=(int8_t)clamp(*edge+2,4);
        }else if(free_rays>=6 && 4*free_rays>=3*valid && walls<=1 && !near_rays){
            if(*edge==1)*edge=0; /* Direct clearance supersedes a distant hint. */
            if(*edge!=CROSSED)*edge=(int8_t)clamp(*edge-2,4);
            if(*edge<=-2)open|=1U<<d;
        }
    }
    observe_neighbour_sides(m,c,open,lx,ly,p->theta,s);
    if(count[0])p->x+=clamp(adjust[0]/count[0],.035f)*.65f;
    if(count[1])p->y+=clamp(adjust[1]/count[1],.035f)*.65f;
    if(yaw_count)p->theta=Nav_Wrap(p->theta+clamp(yaw/yaw_count,.09f)*.5f);
    return open;
}
/* Fit the measured side wall n = offset + slope*t in grid coordinates.
   Use only mapped side segments. Reject short clusters, corners and rough
   fits. A single side wall gives lateral position and yaw, never progress. */
NavPose Maze_CorridorCorrection(const MazeMap *m,int c,int direction,NavPose p,const ScanSnapshot *s){
    NavPose correction={0};
    float lx=p.x+LASER_FORWARD_M*cosf(p.theta)-LASER_LEFT_M*sinf(p.theta);
    float ly=p.y+LASER_FORWARD_M*sinf(p.theta)+LASER_LEFT_M*cosf(p.theta);
    int used=0;
    for(int side=1;side<=3;side+=2){
        int d=(direction+side)%4;
        if(m->grid[2*(c/5)+1+dy[d]][2*(c%5)+1+dx[d]]<2)continue;
        float x=lx-CELL_M*(c%5),y=ly-CELL_M*(c/5);
        float wall=.5f*CELL_M-dx[d]*x-dy[d]*y,along=dx[d]*y-dy[d]*x;
        float t=0,n=0,tt=0,nn=0,tn=0;int count=0,lo=0,hi=0;
        int mid=bin(d*HALF_PI-p.theta);
        for(int j=-9;j<=9;j++){
            int i=(mid+j+(int)SENSOR_SCAN_BINS)%SENSOR_SCAN_BINS;
            float r=s->distance_mm[i]*.001f;
            float a=p.theta+LASER_YAW_RAD-(i+.5f)*4*HALF_PI/SENSOR_SCAN_BINS-d*HALF_PI;
            float u=r*sinf(a),v=r*cosf(a)-wall;
            if(r<.10f || fabsf(v)>.10f || fabsf(along+u)>.29f)continue;
            t+=u;n+=v;tt+=u*u;nn+=v*v;tn+=u*v;count++;
            if(j<=-3)lo++;
            if(j>=3)hi++;
        }
        if(count<9 || lo<2 || hi<2)continue;
        float spread=tt-t*t/count;
        if(spread<.012f)continue;
        float covariance=tn-t*n/count,slope=covariance/spread;
        if(fabsf(slope)>.22f || nn-n*n/count-slope*covariance>count*.000144f)continue;
        float offset=(slope*t-n)/count;
        correction.x+=dx[d]*offset;correction.y+=dy[d]*offset;
        correction.theta+=atanf(slope);used++;
    }
    if(used){
        correction.x=clamp(.30f*correction.x/used,.013f);
        correction.y=clamp(.30f*correction.y/used,.013f);
        correction.theta=clamp(.30f*correction.theta/used,.022f);
    }
    return correction;
}
float Maze_ForwardRange(const ScanSnapshot *s){
    unsigned nearest=65535,second=65535,valid=0;
    for(int j=-8;j<=8;j++){
        int i=(bin(0)+j+(int)SENSOR_SCAN_BINS)%SENSOR_SCAN_BINS;
        unsigned r=s->distance_mm[i];
        if(!r)continue;
        valid++;
        if(r<=nearest){second=nearest;nearest=r;}
        else if(r<second)second=r;
    }
    return valid>=4 ? .001f*second : 0;
}
int Maze_ForwardClear(const ScanSnapshot *s){return Maze_ForwardRange(s)>=.205f;}

#include "nav_core.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#define PI 3.14159265358979323846f
static int Finite(float x) { return x==x && x>=-3.4028234e38f && x<=3.4028234e38f; }
static float Clamp(float x,float limit) { return x>limit?limit:(x < -limit?-limit:x); }
float Nav_Wrap(float a) {
 if(!Finite(a))return 0;
 a=fmodf(a+PI,2.0f*PI);if(a<0)a+=2.0f*PI;return a-PI;
}
int32_t Nav_Delta16(uint16_t now,uint16_t prev) {
 uint32_t d=(uint16_t)(now-prev);return d<32768U?(int32_t)d:(int32_t)d-65536;
}
static const char *Space(const char *p) { while(*p==' ' || *p=='\t' || *p=='\r' || *p=='\n')p++;return p; }
int Nav_Parse(const char *line,NavCommand *out) {
 NavCommand c={0};char *end;const char *p;
 if(!line || !out)return 0;p=Space(line);
 if(!strncmp(p,"STOP",4) && !*Space(p+4)){c.type=NAV_STOP;*out=c;return 1;}
 if(!strncmp(p,"TURN ",5)) {
  p=Space(p+5);c.x=(float)strtod(p,&end);
  if(p==end || *Space(end) || !Finite(c.x) || fabsf(c.x)!=90.0f)return 0;
  c.type=NAV_TURN;*out=c;return 1;
 }
 if(strncmp(p,"TARGET ",7))return 0;
 p=Space(p+7);c.x=(float)strtod(p,&end);if(p==end || (*end!=' ' && *end!='\t'))return 0;
 p=Space(end);c.y=(float)strtod(p,&end);if(p==end || *Space(end))return 0;
 if(!Finite(c.x)||!Finite(c.y)||fabsf(c.x)>3 || fabsf(c.y)>3)return 0;
 c.type=NAV_TARGET;*out=c;return 1;
}
static uint32_t Segments(float distance) { return (uint32_t)ceilf(fabsf(distance)/NAV_STEP_M-0.00001f); }
int Nav_Path(NavPose s,const NavCommand *c,NavPoint *out,uint32_t capacity) {
 uint32_t ny,nx,na=0,n,i,k=0;float h,dy,dx,sy,sx,r=0,cy,cx,a,sigma;int16_t curvature=0;
 if(!c||!out||!Finite(s.x)||!Finite(s.y)||!Finite(s.theta)||!Finite(c->x)||!Finite(c->y))return -1;
 if(c->type==NAV_TURN) {
  if(!capacity || fabsf(c->x)!=90.0f || c->y!=0 || fabsf(s.x)>3 || fabsf(s.y)>3)return -1;
  out[0]=(NavPoint){c->epoch,s.x,s.y,Nav_Wrap(s.theta+c->x*PI/180.0f),1,NAV_POINT_TURN,0};return 1;
 }
 if(c->type!=NAV_TARGET)return -1;
 if(fabsf(s.x)>3||fabsf(s.y)>3||fabsf(c->x)>3||fabsf(c->y)>3)return -1;
 dy=c->y-s.y;dx=c->x-s.x;sy=dy>=0?1.0f:-1.0f;sx=dx>=0?1.0f:-1.0f;
 /* Tangent fillet, bounded by both legs. Very short legs retain an explicit
    stop corner: a tiny radius would require reversing the inner wheel. */
 r=fminf(.20f,.5f*fminf(fabsf(dx),fabsf(dy)));
 if(r>=.12f){sigma=-sx*sy;curvature=(int16_t)(sigma*ceilf(100.0f/r));r=100.0f/fabsf(curvature);
  na=(uint32_t)ceilf((PI*.5f*r)/.025f);}
 else r=0;
 ny=Segments(fabsf(dy)-r);nx=Segments(fabsf(dx)-r);n=nx+ny+na;
 if(n==0 || n>capacity || n>NAV_MAX_POINTS)return -1;
 h=sy*PI/2;
 for(i=1;i<=ny;i++){out[k]=(NavPoint){c->epoch,s.x,s.y+sy*(fabsf(dy)-r)*(float)i/ny,h,0,0,0};k++;}
 if(na){
  out[k-1].corner=NAV_POINT_ARC_ENTRY;out[k-1].curvature_centi=curvature;
  cx=s.x+sx*r;cy=c->y-sy*r;a=sx>0?PI:0;sigma=-sx*sy;
  for(i=1;i<=na;i++){float angle=a+sigma*PI*.5f*(float)i/na;
   out[k++]=(NavPoint){c->epoch,cx+r*cosf(angle),cy+r*sinf(angle),Nav_Wrap(angle+sigma*PI/2),0,NAV_POINT_ARC,curvature};}
 }else if(ny && nx)out[k-1].corner=NAV_POINT_STOP;
 h=sx>0?0:PI;
 for(i=1;i<=nx;i++){out[k]=(NavPoint){c->epoch,s.x+sx*(r+(fabsf(dx)-r)*(float)i/nx),c->y,h,0,0,0};k++;}
 out[n-1].last=1;return (int)n;
}
int Nav_Odometry(NavPose *p,float dl,float dr,float track,float gyro,float weight) {
 float turn,d,mid;
 if(!p||!Finite(dl)||!Finite(dr)||!Finite(gyro)||!Finite(track)||track<0.05f||track>1||!Finite(weight)||weight<0||weight>1)return 0;
 turn=(1-weight)*(dr-dl)/track+weight*gyro;d=(dl+dr)*0.5f;mid=p->theta+turn*0.5f;
 p->x+=d*cosf(mid);p->y+=d*sinf(mid);p->theta=Nav_Wrap(p->theta+turn);return 1;
}
float Nav_PID(NavPid *p,float error,float dt) {
 float derivative,integral,raw;
 if(!p||!Finite(error)||!Finite(dt)||dt<=0||dt>0.1f||p->limit<=0)return 0;
 derivative=p->initialized?(error-p->previous)/dt:0;integral=p->integral+error*dt;
 raw=p->kp*error+p->ki*integral+p->kd*derivative;
 /* Conditional integration prevents saturation windup. */
 if(fabsf(raw)<p->limit || raw*error<0)p->integral=integral;
 p->previous=error;p->initialized=1;return Clamp(raw,p->limit);
}
/* CodingDay4 corridor guidance: retain the segment heading and bound the
   correction as the next waypoint approaches. */
static float CorridorBearing(float heading,float along,float cross){
 return heading+atan2f(cross,fmaxf(along,.20f));
}
NavDemand Nav_Track(NavPose p,NavPoint w,float track,NavPid *heading,float dt) {
 NavDemand d={0};float dx=w.x-p.x,dy=w.y-p.y,distance=sqrtf(dx*dx+dy*dy),error,v,omega,along,cross,bearing;
 float curvature=w.curvature_centi*.01f,feedforward=0,peak,cx,cy,r,radial,sigma;
 uint8_t stop=w.last || w.corner==NAV_POINT_STOP;
 if(!Finite(distance)||!Finite(track)||track<0.05f||track>1||!Finite(p.theta))return d;
 if(w.corner==NAV_POINT_ARC && fabsf(curvature)>.001f) {
  float phase;
  sigma=curvature>0?1.0f:-1.0f;r=1.0f/fabsf(curvature);
  cx=w.x-sinf(w.heading)/curvature;cy=w.y+cosf(w.heading)/curvature;
  radial=hypotf(p.x-cx,p.y-cy);
  phase=Nav_Wrap(atan2f(p.y-cy,p.x-cx)+sigma*PI/2-w.heading);
  /* A lagging wheel may leave a few mm of radial error. Consume a crossed
     arc station by phase instead of circling again to hit a tiny disk. */
  if(fabsf(phase)<.35f && sigma*phase>=-.035f && fabsf(radial-r)<.06f){d.reached=1;return d;}
 }
 if(!w.last && w.corner==0) {
  along=cosf(w.heading)*dx+sinf(w.heading)*dy;
  cross=-sinf(w.heading)*dx+cosf(w.heading)*dy;
  /* Intermediate stations are progress markers, not destinations. Let the
     same corridor guidance correct lateral error without orbiting a missed
     25 mm disk. Terminal/stop points retain their strict position radius. */
  if(along<=.025f && along>=-.05f && fabsf(cross)<.06f){d.reached=1;return d;}
 }
 if(w.corner==NAV_POINT_CELL) {
  if(distance<.035f){d.reached=1;return d;}
  along=cosf(w.heading)*dx+sinf(w.heading)*dy;
  cross=-sinf(w.heading)*dx+cosf(w.heading)*dy;
  /* A chassis can pass the target plane a few centimetres off centre.
     End this approach inside a bounded corridor instead of turning back. */
  if(along<=.020f && along>=-.10f && fabsf(cross)<=.070f){
   d.reached=1;return d;
  }
  /* Observe the centreline at most 30 cm ahead, including just
     after a rolling handoff to a more distant centre. */
  bearing=along>0 ? CorridorBearing(w.heading,fminf(along,.30f),cross) : atan2f(dy,dx);
  error=Nav_Wrap(bearing-p.theta);
  /* Brake for the current centre unless the supervisor extends the segment.
      Set the stopping envelope below the commanded deceleration. */
    v=fminf(MAZE_CRUISE_MPS,sqrtf(2*.85f*fmaxf(0,distance-.03f)));
    v*=fmaxf(0,1-fabsf(error)/1.05f);
    /* Reduce angular speed before the differential drive has to reverse. */
    float turn_limit=fminf(4.8f,sqrtf(2.0f*6.0f*fabsf(error)));
    omega=Clamp(5.0f*error,turn_limit);
    d.left_mps=v-omega*track*.5f;d.right_mps=v+omega*track*.5f;
    return d;
 } else if(w.corner==NAV_POINT_TURN) {
  error=Nav_Wrap(w.heading-p.theta);v=0;
  if(fabsf(error)<0.05236f){d.reached=1;heading->integral=0;heading->initialized=0;return d;}
 } else if(distance < (w.last?.010f:(stop?.015f:(w.corner==NAV_POINT_ARC || w.corner==NAV_POINT_ARC_ENTRY?.012f:.025f)))) {
  error=Nav_Wrap(w.heading-p.theta);
  if(!w.last || fabsf(error)<0.05236f){
   d.reached=1;
   if(stop){heading->integral=0;heading->initialized=0;}
   return d;
  }
  v=0;
 } else if(w.corner==NAV_POINT_ARC && fabsf(curvature)>0.001f) {
  /* Every arc sample describes the same circle. Track its local tangent,
     not the bearing to the next sample; sampling cannot cause stop-turns. */
  r=1.0f/fabsf(curvature);sigma=curvature>0?1.0f:-1.0f;
  cx=w.x-sinf(w.heading)/curvature;cy=w.y+cosf(w.heading)/curvature;
  radial=hypotf(p.x-cx,p.y-cy);
  bearing=atan2f(p.y-cy,p.x-cx)+sigma*PI/2+atan2f(sigma*(radial-r),.15f);
  error=Nav_Wrap(bearing-p.theta);
  v=fabsf(error)>.75f?0:NAV_CRUISE_MPS/(1.0f+fabsf(curvature)*track*.5f);
  /* Anticipate the horizontal exit so wheel acceleration limits do not
     carry full turn rate into the following straight corridor. */
  feedforward=v*curvature*fminf(1.0f,fabsf(Nav_Wrap(atan2f(p.y-cy,p.x-cx)+sigma*PI/2-
      (cosf(w.heading)>0?0:PI)))/.25f);
 } else {
  /* Points on a corridor share a fixed heading. Looking at the next 10 cm
     point made a few mm of lateral error produce a large steering angle as
     that point approached, then jump back at every handoff. A 20 cm minimum
     lookahead keeps the same lateral guidance across ordinary points and
     approaches the required final heading before reaching the stop radius. */
  along=cosf(w.heading)*dx+sinf(w.heading)*dy;
  cross=-sinf(w.heading)*dx+cosf(w.heading)*dy;
  bearing=CorridorBearing(w.heading,along,cross);
  /* Do not drive away from an already passed point or accept a destination
     outside its position tolerance. Re-acquire it if outside the corridor. */
  if(along<0 || stop)
   bearing=atan2f(dy,dx);
  error=Nav_Wrap(bearing-p.theta);
  /* Ordinary points are pass-through markers on the same straight corridor.
     Only an actual corner or destination needs distance-based braking. */
  /* At a true stop, reserve the last station for controlled approach. The
     straight cruise may be 240 mm/s, but the endpoint is not a fly-through. */
  v=fabsf(error)>0.35f?0:(stop?fminf(.08f,1.2f*distance):NAV_CRUISE_MPS);
  if(w.corner==NAV_POINT_ARC_ENTRY){
   v=fminf(v,NAV_CRUISE_MPS/(1.0f+fabsf(curvature)*track*.5f));
   feedforward=v*curvature*fmaxf(0,1.0f-distance/.05f);
  }
 }
 omega=Nav_PID(heading,error,dt)+feedforward;
 if(w.corner==NAV_POINT_ARC && v>0)omega=Clamp(omega,1.8f*v/track); /* keep both wheels rolling forward */
 d.left_mps=v-omega*track*.5f;d.right_mps=v+omega*track*.5f;
 peak=fmaxf(fabsf(d.left_mps),fabsf(d.right_mps));
 if(peak>NAV_CRUISE_MPS){d.left_mps*=NAV_CRUISE_MPS/peak;d.right_mps*=NAV_CRUISE_MPS/peak;}
 return d;
}

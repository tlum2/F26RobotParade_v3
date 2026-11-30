#define MIN_RPM10 50
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "parade.h"
#include "config.h"
#define R 500.0
#define LS 1500.0
typedef struct { double x,y,th,vl,vr; double gain; int32_t base,lastE,err; double lostT; } rb_t;
static double distLine(double x,double y){
  // stadium centerline: straights along y=+-R from x=0..LS, semicircles at ends
  double d;
  if(x<0){ d=fabs(hypot(x,y)-R);} else if(x>LS){ d=fabs(hypot(x-LS,y)-R);} else d=fabs(fabs(y)-R);
  return d;
}
static const int32_t wh[5]={282,258,253,273,306}, ln[5]={3803,3695,3669,3737,3847};
static const double pos[5]={24,16,0,-16,-24};
static void ir(rb_t*r,uint16_t*v){
  for(int i=0;i<5;i++){
    // sensor 10 mm ahead of axle, lateral offset: IR1 right (negative lateral in robot frame y-left)
    double sx=r->x+10*cos(r->th)+pos[i]*sin(r->th);
    double sy=r->y+10*sin(r->th)-pos[i]*cos(r->th);
    double d=distLine(sx,sy);
    double f= d<12.5?1.0:(d<14.5?(14.5-d)/2.0:0);
    v[i]=(uint16_t)(wh[i]+f*(ln[i]-wh[i]));
  }
}
int main(int argc,char**argv){
  int nr=4; double gains[4]={1.0,1.06,0.95,1.03};
  rb_t r[4]; 
  for(int i=0;i<nr;i++){ r[i]=(rb_t){0};  r[i].x=250-i*215.0*1; r[i].y=-R; r[i].th=0; r[i].gain=gains[i]; }
  // place robots behind each other along the bottom straight, then curve if x<0 (simple: all at y=-R, x<=250)
  for(int i=0;i<nr;i++){ r[i].x=1200-i*230.0; }
  double dt=0.001; int go[4]={0}; double minGap=1e9,maxGap=0; double maxErr=0;
  int ctl=0; double t=0; int lost[4]={0};
  double ex[4]={0};
  for(long k=0;k<200000;k++){ // 200 s
    t=k*dt;
    if(k%20==0){
      for(int i=0;i<nr;i++){
        uint16_t v[5]; line_t L; ir(&r[i],v); Line_Read(v,&L);
        if(L.seen) r[i].err=L.pos; else r[i].lostT+=0.02; if(L.seen) r[i].lostT=0;
        if(r[i].lostT>0.5) lost[i]=1;
        int32_t dE=r[i].err-r[i].lastE; r[i].lastE=r[i].err;
        int32_t corr=Steer(r[i].err,dE);
        int32_t want;
        if(i==0){ want=Pct10_To_Rpm10(BASE_PCT10); go[0]= t>1.0; }
        else {
          // ultrasonic: nearest point ahead of previous robot in cone
          rb_t*p=&r[i-1]; double dx=(p->x-0)-(r[i].x), dy=p->y-r[i].y;
          double bx=p->x-90*cos(p->th), by=p->y-90*sin(p->th); // back of the car ~ 90 mm behind axle
          double fx=r[i].x+60*cos(r[i].th), fy=r[i].y+60*sin(r[i].th);
          dx=bx-fx; dy=by-fy; double dd=hypot(dx,dy);
          double ang=atan2(dy,dx)-r[i].th; while(ang>M_PI)ang-=2*M_PI; while(ang<-M_PI)ang+=2*M_PI;
          int ok=fabs(ang)<0.26 && dd<2000;
          static int32_t dist[4]; if(ok) dist[i]=(int32_t)dd;
          if(!go[i]){ if(ok && dd>=GO_MM) go[i]=1; }
          want = (ok||dist[i]>0)? Pct10_To_Rpm10(Gap_Speed(dist[i])):Pct10_To_Rpm10(BASE_PCT10);
          if(!ok) ex[i]++;
        }
        if(!go[i]) want=0;
        r[i].base=Slew(r[i].base,want);
        int32_t tl= r[i].base<MIN_RPM10?0:r[i].base+corr, tr=r[i].base<MIN_RPM10?0:r[i].base-corr;
        if(tl<0)tl=0; if(tr<0)tr=0;
        // wheel speed targets, mm/s: rpm*pi*70/60, with gain mismatch
        r[i].vl += 0; 
        // store commanded
        r[i].lostT=r[i].lostT;
        ((double*)&r[i].gain)[0]=r[i].gain;
        r[i].vr=r[i].vr;
        // use temp arrays
        static double cl[4],cr[4]; cl[i]=tl/10.0; cr[i]=tr/10.0; r[i].vl=cl[i]; r[i].vr=cr[i];
      }
    }
    for(int i=0;i<nr;i++){
      static double al[4],ar[4];
      double tl=r[i].vl*M_PI*70/60*r[i].gain, tr=r[i].vr*M_PI*70/60*r[i].gain;
      al[i]+= (tl-al[i])*dt/0.15; ar[i]+=(tr-ar[i])*dt/0.15;
      double v=(al[i]+ar[i])/2, w=(al[i]-ar[i])/173.0; // left faster = turn right => negative theta change
      r[i].th-=w*dt; r[i].x+=v*cos(r[i].th)*dt; r[i].y+=v*sin(r[i].th)*dt;
    }
    if(t>20 && k%100==0){
      for(int i=0;i<nr;i++){ double d=distLine(r[i].x,r[i].y); if(d>maxErr) maxErr=d; }
      for(int i=1;i<nr;i++){ double bx=r[i-1].x-90*cos(r[i-1].th), by=r[i-1].y-90*sin(r[i-1].th);
        double fx=r[i].x+60*cos(r[i].th), fy=r[i].y+60*sin(r[i].th); double g=hypot(bx-fx,by-fy);
        if(g<minGap)minGap=g; if(g>maxGap)maxGap=g; }
    }
    if(0){ printf("t=%3.0f ",t); printf("[%6.0f,%6.0f e%5.1f err%5d base%4d] ",r[0].x,r[0].y,distLine(r[0].x,r[0].y),r[0].err,r[0].base); printf("\n"); }
  }
  printf("max off-line %.1f mm, gap range %.0f..%.0f mm (stop 152, target 203, far 254), lost=%d%d%d%d\n",maxErr,minGap,maxGap,lost[0],lost[1],lost[2],lost[3]);
}

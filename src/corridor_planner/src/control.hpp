#pragma once
#include <math.h>

namespace corridor {
struct Pose { double x, y, yaw; };
struct Vel { double x, y, w; };
struct Lane { double x, start, end; };
inline double clip(double v, double limit) {
  return v > limit ? limit : (v < -limit ? -limit : v);
}
inline double wrap(double a) { return atan2(sin(a), cos(a)); }
inline bool finitePose(Pose p) {
  return isfinite(p.x) && isfinite(p.y) && isfinite(p.yaw);
}
inline bool feasible(Lane l, Pose p) {
  return finitePose(p) && isfinite(l.x) && isfinite(l.start) && isfinite(l.end)
      && l.start-l.end >= 0.2 && l.start-l.end <= 1.5
      && fabs(p.x-l.x) <= 0.05 && fabs(wrap(p.yaw)) <= 0.10
      && p.y <= l.start+0.05 && p.y >= l.end-0.03;
}
inline bool stopped(Vel v) {
  return hypot(v.x,v.y) < 0.02 && fabs(v.w) < 0.05;
}
inline bool arrived(Lane l, Pose p) {
  return feasible(l,p) && hypot(l.x-p.x,l.end-p.y) <= 0.035
      && fabs(wrap(p.yaw)) <= 0.06;
}
// Negative map Y only. Do not reverse if the exit was overshot.
inline Vel command(Lane l, Pose p) {
  if (!feasible(l,p) || arrived(l,p)) return {0,0,0};
  double ex = l.x-p.x, ey = l.end-p.y, ea = wrap(-p.yaw);
  double ux = fabs(ex) < 0.008 ? 0.0 : clip(1.4*ex,0.05);
  double uy = ey < -0.016 ? clip(1.2*ey,0.16) : 0.0;
  if (fabs(ex)>0.035 || fabs(ea)>0.075) uy = 0.0;
  double c = cos(p.yaw), s = sin(p.yaw);
  return {c*ux+s*uy, -s*ux+c*uy,
          fabs(ea)<0.015 ? 0.0 : clip(1.8*ea,0.18)};
}
inline Vel ramp(Vel old, Vel goal, double dt) {
  return {old.x+clip(goal.x-old.x,0.40*dt),
          old.y+clip(goal.y-old.y,0.40*dt),
          old.w+clip(goal.w-old.w,0.80*dt)};
}
inline Pose advance(Pose p, Vel v, double dt) {
  double a = p.yaw + v.w*dt*0.5;
  return {p.x+dt*(cos(a)*v.x-sin(a)*v.y),
          p.y+dt*(sin(a)*v.x+cos(a)*v.y),wrap(p.yaw+dt*v.w)};
}
// Check current pose, forecast and braking samples. Free tests all footprint cells.
template<class Free> bool sweep(Pose p, Vel v, Free freeCell) {
  const double dt=0.04;
  if (!freeCell(p)) return false;
  for (int i=0; i<45; ++i) {
    p=advance(p,v,dt);
    if (!freeCell(p)) return false;
    if (i>=9) v=ramp(v,{0,0,0},dt);
    if (v.x==0 && v.y==0 && v.w==0) return true;
  }
  return false;
}
// For the symmetric rectangular base use the bounding rectangle of the padded footprint.
// The map must be axis-aligned. Reject out-of-map queries.
template<class Blocked> bool clearBox(Pose p, double hx, double hy,
    double ox, double oy, double res, int nx, int ny, Blocked blocked) {
  if (!finitePose(p) || !(res>0) || !isfinite(res) || nx<=0 || ny<=0
      || !isfinite(ox) || !isfinite(oy) || !(hx>0) || !(hy>0)) return false;
  const double pad=0.015+0.708*res;
  hx+=pad; hy+=pad;
  double c=cos(p.yaw), s=sin(p.yaw);
  double dx=fabs(c)*hx+fabs(s)*hy, dy=fabs(s)*hx+fabs(c)*hy;
  if (p.x-dx<ox || p.y-dy<oy || p.x+dx>=ox+nx*res || p.y+dy>=oy+ny*res)
    return false;
  int x0=int((p.x-dx-ox)/res), x1=int((p.x+dx-ox)/res);
  int y0=int((p.y-dy-oy)/res), y1=int((p.y+dy-oy)/res);
  if (x0<0 || y0<0 || x1>=nx || y1>=ny) return false;
  for (int j=y0; j<=y1; ++j) for (int i=x0; i<=x1; ++i) {
    double x=ox+(i+0.5)*res-p.x, y=oy+(j+0.5)*res-p.y;
    if (fabs(c*x+s*y)<=hx && fabs(-s*x+c*y)<=hy && blocked(i,j)) return false;
  }
  return true;
}
} // namespace corridor

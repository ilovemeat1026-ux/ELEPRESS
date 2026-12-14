#pragma once
#include <cmath>
#include <array>
#include <string>
#include <stdexcept>
#include <algorithm>
namespace goal_policy {
inline void validate(double x,double y,double yaw){if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(yaw)||std::hypot(x,y)>.90||std::abs(yaw)>.17453292519943295||(std::hypot(x,y)<1e-6&&std::abs(yaw)<1e-6))throw std::runtime_error("invalid fixed-goal envelope: translation_m="+std::to_string(std::hypot(x,y))+", yaw_rad="+std::to_string(yaw)+", limits=0.90m/10deg");}
inline bool arrived(double distance,double yaw,double radius=.06){return std::isfinite(distance)&&std::isfinite(yaw)&&distance<=radius&&std::abs(yaw)<=.02617994;}
inline std::string envelope(double dx,double dy,double yaw,double displacement,double yaw_change){
 if(!std::isfinite(displacement)||!std::isfinite(yaw_change))return "nonfinite goal feedback";
 // Separate a turn's bounded gait drift from requested translation; no raw path-sum cutoff.
 if(displacement>std::hypot(dx,dy)+.10)return "goal position envelope exceeded";
 if(yaw_change>std::min(.21,std::abs(yaw)+.06))return "goal heading envelope exceeded";
 return "";
}
inline bool turn_brake(double error,double yaw_rate){
 return std::isfinite(error)&&std::isfinite(yaw_rate)&&error*yaw_rate>0&&std::abs(error)<=std::min(.06,.012+.12*std::abs(yaw_rate)+yaw_rate*yaw_rate/2.);
}
struct TurnResponse {
 double since=-1,start_yaw=0;
 bool failed(double now,double command,double yaw){
  if(std::abs(command)<.28){since=-1;return false;}
  if(since<0){since=now;start_yaw=yaw;}
  double moved=std::abs(std::atan2(std::sin(yaw-start_yaw),std::cos(yaw-start_yaw)));
  if(moved>=.005){since=now;start_yaw=yaw;return false;}
  return now-since>=3.;
 }
};
inline std::array<double,3> command(double ex,double ey,double ew,double heading){
 if(!std::isfinite(ex)||!std::isfinite(ey)||!std::isfinite(ew)||!std::isfinite(heading))throw std::runtime_error("nonfinite goal error");
 double d=std::hypot(ex,ey),speed=d>.06?.25:0.;
 double vx=d>1e-6?speed*(std::cos(heading)*ex+std::sin(heading)*ey)/d:0.;
 double vy=d>1e-6?speed*(-std::sin(heading)*ex+std::cos(heading)*ey)/d:0.;
 // Correct heading first inside one task, then translate; no repeated coordinator starts.
 if(std::abs(ew)>.02617994)return {0.,0.,std::copysign(.30,ew)};
 return {vx,vy,0.};
}
// Separately bound commanded motion and stationary terminal verification.
inline bool deadline_expired(double elapsed,bool settling){return !std::isfinite(elapsed)||elapsed>(settling?45.:30.);}
struct PhaseGate {
 int active=0;bool waiting=false;double quiet_since=-1;
 static int kind(const std::array<double,3>& c){
  int nonzero=0,k=0;for(int i=0;i<3;++i){if(!std::isfinite(c[i]))throw std::runtime_error("invalid phase command");if(std::abs(c[i])>1e-8){++nonzero;k=1+2*i+(c[i]<0?1:0);}}
  if(nonzero>1)throw std::runtime_error("mixed phase target rejected");return k;
 }
 std::array<double,3> update(double now,const std::array<double,3>& desired,bool quiet){
  if(!std::isfinite(now))throw std::runtime_error("invalid phase time");
  int next=kind(desired);
  if(waiting){
   if(quiet){if(quiet_since<0)quiet_since=now;}else quiet_since=-1;
   if(quiet_since>=0&&now-quiet_since>=.6){waiting=false;active=0;quiet_since=-1;}
   return {0.,0.,0.};
  }
  if(active!=0&&next!=active){waiting=true;quiet_since=-1;return {0.,0.,0.};}
  active=next;return desired;
 }
};
// Latch one axis until completion; do not alternate low effective velocities each tick.
struct AxisMove {
 double arrival_radius=.06,component_tolerance=.04,braking_extra=0;bool heading_active=false;
 int axis=-1;double direction=0,quiet_since=-1,axis_begin=0;bool stopping=false;
 std::array<double,3> update(double now,double ex,double ey,double ew,double heading,bool quiet){
  if(!std::isfinite(now)||!std::isfinite(ex)||!std::isfinite(ey)||!std::isfinite(ew)||!std::isfinite(heading))throw std::runtime_error("invalid axis feedback");
  if(!heading_active&&(std::abs(ew)>.05235988||(std::hypot(ex,ey)<=arrival_radius&&std::abs(ew)>.02617994)))heading_active=true;
  if(heading_active){
   axis=-1;stopping=false;quiet_since=-1;
   if(std::abs(ew)>.02617994)return {0.,0.,std::copysign(.30,ew)};
   heading_active=false;return {0.,0.,0.};
  }
  double bx=std::cos(heading)*ex+std::sin(heading)*ey,by=-std::sin(heading)*ex+std::cos(heading)*ey;
  if(stopping){
   if(quiet){if(quiet_since<0)quiet_since=now;}else quiet_since=-1;
   if(quiet_since>=0&&now-quiet_since>=.6){stopping=false;axis=-1;quiet_since=-1;}
   return {0.,0.,0.};
  }
  if(std::hypot(ex,ey)<=arrival_radius)return {0.,0.,0.};
  if(axis<0){axis=std::abs(bx)>=std::abs(by)?0:1;direction=std::copysign(1.,axis==0?bx:by);axis_begin=now;}
  double remaining=(axis==0?bx:by)*direction;
  if(remaining<=component_tolerance+braking_extra){stopping=true;quiet_since=-1;return {0.,0.,0.};}
  if(now-axis_begin>8.)throw std::runtime_error("single-axis motion exceeded8s; inspect response");
  return axis==0?std::array<double,3>{direction*.25,0.,0.}:std::array<double,3>{0.,direction*.25,0.};
 }
};

}

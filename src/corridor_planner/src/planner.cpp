#include "control.hpp"
#include <algorithm>
#include <mutex>
#include <ros/ros.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <nav_core/base_local_planner.h>
#include <dwa_local_planner/dwa_planner_ros.h>
#include <costmap_2d/cost_values.h>
#include <pluginlib/class_list_macros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Bool.h>
#include <corridor_planner/BeginCross.h>

namespace corridor {
class Planner : public nav_core::BaseLocalPlanner {
  enum Mode { NORMAL, WAIT_PLAN, CROSS, DONE, FAULT };
  Mode mode_=NORMAL;
  Lane lane_{};
  std::mutex mu_;
  dwa_local_planner::DWAPlannerROS dwa_;
  tf2_ros::Buffer* tf_=nullptr;
  costmap_2d::Costmap2DROS* cm_=nullptr;
  ros::Subscriber odomSub_,validSub_,scanSub_,mapSub_;
  ros::ServiceServer service_;
  nav_msgs::OccupancyGridConstPtr grid_;
  ros::Time odomT_,scanT_,validT_,deadline_,hold_,last_,progress_;
  bool valid_=false;
  Vel measured_{},prev_{};
  double best_=0;
  static bool fresh(ros::Time t,double maxage) {
    double age=(ros::Time::now()-t).toSec();
    return !t.isZero() && age>=0 && age<=maxage;
  }
  bool fail(const char* why) {
    if(mode_!=FAULT) ROS_ERROR("[sideways] STOP: %s; reset only after inspection",why);
    mode_=FAULT;
    return false;
  }
  void odom(const nav_msgs::OdometryConstPtr& m) {
    std::lock_guard<std::mutex> guard(mu_);
    if(m->header.stamp<=odomT_) return;
    odomT_=m->header.stamp;
    const auto& v=m->twist.twist;
    measured_={v.linear.x,v.linear.y,v.angular.z};
    if(m->child_frame_id!="base_link") odomT_=ros::Time();
  }
  void valid(const std_msgs::BoolConstPtr& m) {
    std::lock_guard<std::mutex> guard(mu_);
    validT_=ros::Time::now(); valid_=m->data;
    if(!valid_ && mode_!=NORMAL) fail("odometry invalid");
  }
  void scan(const sensor_msgs::LaserScanConstPtr& m) {
    bool usable=false;
    for(float r:m->ranges) if(isfinite(r) && r>=m->range_min && r<=m->range_max) {
      usable=true; break;
    }
    std::lock_guard<std::mutex> guard(mu_);
    if(usable && m->header.stamp>scanT_) scanT_=m->header.stamp;
  }
  void map(const nav_msgs::OccupancyGridConstPtr& m) {
    std::lock_guard<std::mutex> guard(mu_);
    grid_=m;
  }
  bool ready() const {
    return grid_ && grid_->header.frame_id=="map" && grid_->info.resolution>0
        && fabs(tf2::getYaw(grid_->info.origin.orientation))<1e-5
        && grid_->data.size()==size_t(grid_->info.width)*grid_->info.height
        && valid_ && fresh(validT_,0.40) && fresh(odomT_,0.20) && fresh(scanT_,0.30)
        && hypot(measured_.x,measured_.y)<0.30 && fabs(measured_.w)<0.40;
  }
  bool pose(Pose& p) {
    try {
      auto t=tf_->lookupTransform("map",cm_->getBaseFrameID(),ros::Time(0));
      if(!fresh(t.header.stamp,0.30)) return false;
      p={t.transform.translation.x,t.transform.translation.y,tf2::getYaw(t.transform.rotation)};
      return finitePose(p);
    } catch(const tf2::TransformException& e) {
      ROS_WARN_THROTTLE(1,"[sideways] TF: %s",e.what()); return false;
    }
  }
  bool begin(corridor_planner::BeginCross::Request& r,corridor_planner::BeginCross::Response& res) {
    std::lock_guard<std::mutex> guard(mu_);
    res.ok=false;
    if(mode_!=NORMAL) {res.message="busy or fault latched"; return true;}
    Lane l{r.x,r.start_y,r.end_y}; Pose p{};
    if(!ready() || !stopped(measured_)) {
      res.message="check /map, /odom_nav, /odom_valid, /scan_filtered and standstill"; return true;
    }
    if(!pose(p) || !feasible(l,p) || hypot(p.x-l.x,p.y-l.start)>0.05
        || !(r.seconds>1 && r.seconds<=60)) {
      res.message="check map TF, entry, yaw, lane direction and time budget"; return true;
    }
    lane_=l; prev_={0,0,0};
    progress_=ros::Time::now(); deadline_=progress_+ros::Duration(r.seconds);
    best_=hypot(p.x-l.x,p.y-l.end); hold_=last_=ros::Time();
    mode_=WAIT_PLAN; res.ok=true; res.message="waiting for exit plan"; return true;
  }
  // Local rolling costmap is in odom. The independent static map is in map.
  bool safe(Pose p,Vel v,Vel next) {
    geometry_msgs::PoseStamped local;
    if(!cm_->isCurrent() || !cm_->getRobotPose(local)) return false;
    Pose q{local.pose.position.x,local.pose.position.y,tf2::getYaw(local.pose.orientation)};
    auto* cm=cm_->getCostmap();
    double hx=0.18,hy=0.16;
    auto fp=cm_->getRobotFootprint();
    if(fp.size()<3) return false;
    for(const auto& pt:fp) {
      hx=std::max(hx,fabs(pt.x)); hy=std::max(hy,fabs(pt.y));
    }
    auto localFree=[&](Pose a){
      unsigned int i,j;
      if(!cm->worldToMap(a.x,a.y,i,j) ||
         cm->getCost(i,j)>=costmap_2d::INSCRIBED_INFLATED_OBSTACLE) return false;
      return clearBox(a,hx,hy,cm->getOriginX(),cm->getOriginY(),cm->getResolution(),
          cm->getSizeInCellsX(),cm->getSizeInCellsY(),
          [&](int x,int y){return cm->getCost(x,y)>=costmap_2d::LETHAL_OBSTACLE;});
    };
    const auto& g=grid_->info;
    auto mapFree=[&](Pose a){
      return clearBox(a,hx,hy,g.origin.position.x,g.origin.position.y,g.resolution,
          g.width,g.height,[&](int x,int y){
            int cost=grid_->data[size_t(y)*g.width+x]; return cost<0 || cost>=50;
          });
    };
    return sweep(q,v,localFree) && sweep(q,next,localFree)
        && sweep(p,v,mapFree) && sweep(p,next,mapFree);
  }
public:
  void initialize(std::string,tf2_ros::Buffer* tf,costmap_2d::Costmap2DROS* cm) override {
    if(cm_) return;
    tf_=tf; cm_=cm;
    dwa_.initialize("DWAPlannerROS",tf,cm);
    ros::NodeHandle nh;
    odomSub_=nh.subscribe("/odom_nav",3,&Planner::odom,this);
    validSub_=nh.subscribe("/odom_valid",3,&Planner::valid,this);
    scanSub_=nh.subscribe("/scan_filtered",2,&Planner::scan,this);
    mapSub_=nh.subscribe("/map",1,&Planner::map,this);
    service_=nh.advertiseService("/move_base/begin_cross",&Planner::begin,this);
  }
  bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan) override {
    std::lock_guard<std::mutex> guard(mu_);
    if(mode_==NORMAL) return dwa_.setPlan(plan);
    if(mode_==FAULT || plan.empty()) return fail("empty plan or fault");
    const auto& goal=plan.back();
    if(goal.header.frame_id!="map" ||
       !(hypot(goal.pose.position.x-lane_.x,goal.pose.position.y-lane_.end)<0.02))
      return fail("unexpected exit plan");
    if(mode_==WAIT_PLAN) mode_=CROSS;
    return true; // repeated plans must not reset the timer
  }
  bool isGoalReached() override {
    std::lock_guard<std::mutex> guard(mu_);
    if(mode_==NORMAL) return dwa_.isGoalReached();
    if(mode_!=DONE) return false;
    Pose p{};
    if(!ready() || !pose(p) || !arrived(lane_,p) || !stopped(measured_)
       || ros::Time::now()>=deadline_) return fail("exit recheck");
    mode_=NORMAL; return true;
  }
  bool computeVelocityCommands(geometry_msgs::Twist& out) override {
    std::lock_guard<std::mutex> guard(mu_);
    out=geometry_msgs::Twist();
    if(mode_==NORMAL) return dwa_.computeVelocityCommands(out);
    if(mode_!=CROSS) return fail("no confirmed crossing plan");
    ros::Time now=ros::Time::now();
    double dt=last_.isZero()?0.10:(now-last_).toSec(); last_=now;
    if(dt<=0 || dt>0.30 || now>=deadline_) return fail("cycle or crossing timeout");
    if(!ready()) return fail("sensor or odometry stale");
    Pose p{};
    if(!pose(p) || !feasible(lane_,p)) return fail("TF, lane or yaw limit");
    double dist=hypot(p.x-lane_.x,p.y-lane_.end);
    bool at=arrived(lane_,p);
    if(dist<best_-0.015) {best_=dist; progress_=now;}
    if(!at && (now-progress_).toSec()>2.5) return fail("no progress");
    Vel v=at ? Vel{0,0,0} : ramp(prev_,command(lane_,p),std::min(0.10,dt));
    if(!safe(p,measured_,v)) return fail("obstacle, unknown map or costmap stale");
    if(at && stopped(measured_)) {
      if(hold_.isZero()) hold_=odomT_;
      if((odomT_-hold_).toSec()>=0.20) mode_=DONE;
    } else hold_=ros::Time();
    prev_=v; out.linear.x=v.x; out.linear.y=v.y; out.angular.z=v.w;
    ROS_INFO_THROTTLE(0.5,"[sideways] ex=%.3f ey=%.3f yaw=%.3f vx=%.3f vy=%.3f wz=%.3f actual_vy=%.3f",
      lane_.x-p.x,lane_.end-p.y,p.yaw,v.x,v.y,v.w,measured_.y);
    return true;
  }
};
} // namespace corridor
PLUGINLIB_EXPORT_CLASS(corridor::Planner,nav_core::BaseLocalPlanner)

# 麦轮底盘横移过通道，保持车头朝向

## 给接手开发者的范围

目标分支为 `feature/scene-review`。参考的是该分支上 `src/robot_slam/scripts/navi.py` 的 Git blob `b7749e5613c202fa1b73373cedd4494cf517d4b3`，不保证与旧提交 1a98c7a 的上下文相同。所有修改限于底盘导航。保留启动、入口、普通目标、终点和其他业务代码。不要改动原有射击代码。

这是待联调的 ROS 1 Melodic 方案。请先做独立底盘仿真，确认急停和底盘通信超时停车可用。在动态障碍、定位漂移、轮胎打滑或制动距离未验证时，不要据此判断实车一定能通过。

## 先定位失败发生在哪段

- 若日志仍是「10 秒内未收到 /odom 位置反馈」，程序在启动前进时已退出。本补丁不能恢复缺失的反馈。先检查底盘与融合定位节点的启动和 remap，确认 /wheel_odom 和融合输入持续更新，odom_ekf 的两个输出话题都有新数据。
- 若只有「第一通道入口」日志且无到位确认，当前仍在入口 DWA 阶段。对照 [NAV] 的实际位置、角度、指令速度和里程计速度判断，保留该段记录。不要绕过入口复核。
- 若入口成功后才开始转车头、反复摆动，以下补丁针对的正是这段。把终点 yaw 填成 0° 只给出最终期望姿态，无法约束整段轨迹。单凭 RViz 彩色带宽度也无法断定膨胀层过大。保留现有 footprint、膨胀参数和 DWA 参数。

## 横移路线与控制定义

|段|入口 (m)|出口 (m)|参考航向|
|---|---|---|---|
|1→2|(0.19, -0.43529)|(0.19, -1.6544)|map 0°|
|2→3|(0.24, -1.6544)|(0.24, -2.9508)|map 0°|

入口由原 `_goto_channel` 负责。两个出口调用改成 `_cross_sideways`，传入对应通道 x、入口 y、出口 y、出口 yaw 和日志名。沿用原 `goals` 和 `corridor_12_x / corridor_23_x`，不另建坐标表。要求车头指向 map +X，沿 map −Y 横移。在 ROS 常规坐标系下对应车体系向右，yaw 为零且正好在中线时，理想匀速为 vx=0、vy=−0.16 m/s、wz=0。横移时允许小幅修正航向。初始角度若为 90°，先由入口导航完成对齐。

通过 `nav_core::BaseLocalPlanner` 包装现有 DWA，继续由 move_base 输出导航速度。普通路段直接转给原 DWA。仅在入口停稳、调用 BeginCross 服务成功并收到正确的出口规划后切换控制器。横移段依据指定直线行驶，检查全局路径尾点，不沿全局规划的绕行折线走。持续重规划不会重置时间预算。遇障停车，不主动绕行。启用选项时整个 move_base 实例关闭自动恢复，普通路段也受影响。服务属于单车、单导航客户端设计，同一时刻请勿再用 RViz 发送其他目标。不要额外写一个 Python 循环直接发布非零 /cmd_vel。

### 控制核心（完整实现见 src/corridor_planner/src/control.hpp）

```cpp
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
```

上面是目标速度，必须保留插件中的限加速度、实时反馈和碰撞检查。默认控制周期为 0.1 s。x 误差大于 3.5 cm 或航向误差大于 0.075 rad 时，目标横移速度先降到零并修正姿态。偏离中线超过 5 cm 或偏航超过 0.10 rad 即触发保护。入口还要求位置误差不超过 5 cm。小角误差有死区，禁止在出口越过后反向追点。若距出口仍远且 2.5 秒内距离没有改善 1.5 cm，会停下检查。出口先达到 3.5 cm、0.06 rad，再以不同时间戳的低速反馈确认停稳 0.20 秒。Python 再次独立检查停稳和 TF，要求 4 cm、0.08 rad 以内。预算沿用 corridor_timeout_sec，默认 15 秒，出口不自动重发。服务发现有 1 秒超时，rospy 的同步服务调用本身无硬超时，不能依赖 Python 作为底盘失联急停。

### 碰撞与输入约束

- 读取 /map 原始占据栅格及 move_base 的本地滚动代价地图，分别使用 map 和局部代价地图坐标。仅支持与坐标轴对齐的静态地图。按配置足迹的外接矩形检查整个覆盖区域，半长宽至少为 0.18 / 0.16 m，加 1.5 cm 余量及半个栅格对角线。静态图未知和占用值 ≥50 的格子拒绝通行。局部图拒绝足迹内致命或未知格及中心内切膨胀格。普通膨胀带在横移阶段不参与 DWA 软代价排序。
- 对实际速度、下一帧指令各自预测 0.4 秒，并按各平移轴 0.40 m/s² 和角速度 0.80 rad/s² 的假设减速至停，每 0.04 秒查一次。此模型需要实测制动能力和传感器延迟验证。机器人如果制动更慢，应保守调整预测并重新验证。
- 要求 /odom_nav 的 child_frame_id 为 base_link，/odom_nav、/odom_valid、/scan_filtered 和 map 到 base_link 的 TF 分别在 0.20、0.40、0.30 和 0.30 秒以内，/odom_valid 必须为真。此版本按当前单车话题名实现。换命名空间或底盘先同步改订阅。仅改 dwa_odom_topic 不能替代 /odom_nav。雷达有新帧也需在 RViz 检查障碍观测确实进入局部代价地图。
- 插件拒绝错误的出口，故障会锁存。控制返回失败由 move_base 停车，上层取消并中止后续导航。中途取消、服务成功但未发出目标、超时或故障后，先确认停车、检查原因并重启导航节点。不要直接重发同一目标。保持底盘独立通信超时停车保护。

## 安装与核对

把 ZIP 解压到工作区外，例如 ~/corridor_review。以下操作在目标 Linux 分支的独立工作副本中进行，检查差异后再应用。源码目录若已存在，先人工合并，禁止覆盖已有内容。

```bash
cd ~/781030
git branch --show-current
git status --short
git hash-object src/robot_slam/scripts/navi.py
git apply --check ~/corridor_review/navigation.patch
# 上一步失败就停止，按补丁上下文手工适配当前分支，不要强制应用
test ! -e src/corridor_planner && cp -R ~/corridor_review/src/corridor_planner src/
git apply ~/corridor_review/navigation.patch
git diff --check
python3 ~/corridor_review/test_integration.py .
source /opt/ros/melodic/setup.bash
catkin_make -DCATKIN_ENABLE_TESTING=ON
source devel/setup.bash
rospack plugins --attrib=plugin nav_core | grep corridor_planner
rossrv show corridor_planner/BeginCross
rosrun corridor_planner corridor_control_test src/robot_slam/maps/my_lab.pgm
```

离线地图测试限定为当前 736×736、0.02 m/格、原点 (−1, −13.8)、P5 格式的 my_lab.pgm，换图先修改测试读取与坐标。测试可不传地图参数，只跑几何与运动学。测试默认使用对称矩形并假设每侧已有 1 cm 足迹填充，运行时插件读取真实配置。

先用现有底盘与定位启动链路做静态检查。没有 /odom 时用 rosnode info 核对实际输入话题，优先检查融合定位的两个候选输出 `/robot_pose_ekf/odom_combined` 和 `/odom_combined`，至少有一个应有新数据。不要把指令速度当成实测速度。

```bash
rosnode info /odom_ekf
rostopic info /odom
rostopic info /odom_nav
rostopic echo -n 1 /odom_valid
rostopic echo -n 1 /odom_nav
rostopic hz /scan_filtered
# 分别在其他终端核对持续频率
rostopic hz /odom
rostopic hz /odom_nav
rosrun tf tf_echo map base_link
```

启动测试导航实例用 `roslaunch robot_slam navigation.launch sideways:=true`。原 `multi_goal.launch` 已增加同名参数，联调时两处都应传 `sideways:=true`，两处默认都是 false。先仅做底盘导航仿真。普通 RViz 单发出口不会请求服务，仍会走 DWA。用下列命令确认插件可见。

```bash
rosparam get /move_base/base_local_planner
rosparam get /move_base/recovery_behavior_enabled
rosservice info /move_base/begin_cross
rostopic info /cmd_vel
```

预期插件为 corridor_planner/Planner，自动恢复为 false。现场应确认没有第二个节点竞争发布非零速度。底盘与导航联调时记录 /tf、/tf_static、/odom、/odom_nav、/odom_valid、/cmd_vel、/scan_filtered、/move_base/status 和局部代价地图。进入横移观察 [sideways] 中的 ex、ey、yaw、vy、actual_vy。若 vy 持续为负而 actual_vy 为零或方向相反，停止联调，检查横移反馈和坐标系。若入口已反复修正但没有 [sideways]，请单独定位入口的 DWA、TF 和里程计问题。

回退时停止测试实例，重启干净的导航参数环境，两个 launch 都使用默认 false，确认 /move_base/base_local_planner 回到 dwa_local_planner/DWAPlannerROS，自动恢复参数也恢复到原设置。

## 已完成与待验证

已编译独立控制核心，12 项边界检查通过。两段各 125 组理想起始扰动测试含本地 my_lab.pgm 足迹扫描，250 组均通过，最慢 9.1 s，尚未计入停稳和通信延时。补丁使用远端四个文件的实际变更上下文做 git apply 检查，XML 解析及 Python 3 模拟的 14 项接入测试通过。未在 ROS Melodic 编译或运行整个插件，未做 Python 2 节点联调、Gazebo 和实车测试。需在目标环境确认依赖、命名空间、动态障碍、制动距离、实际速度死区和墙边余量。首轮建议仅对独立底盘做故障注入仿真。

ROS 实现依据见 [nav_core 局部规划器接口](https://github.com/ros-planning/navigation/blob/melodic-devel/nav_core/include/nav_core/base_local_planner.h)、[DWAPlannerROS](https://github.com/ros-planning/navigation/blob/melodic-devel/dwa_local_planner/src/dwa_planner_ros.cpp) 和 [move_base 控制循环](https://github.com/ros-planning/navigation/blob/melodic-devel/move_base/src/move_base.cpp)。

## 交给另一个 AI 的逐文件代码

以下代码与压缩包一致。优先使用压缩包中的原始文件，避免聊天复制破坏 patch 的空白上下文。

### navigation.patch

```diff
diff --git a/src/robot_slam/scripts/navi.py b/src/robot_slam/scripts/navi.py
--- a/src/robot_slam/scripts/navi.py
+++ b/src/robot_slam/scripts/navi.py
@@ -1544,3 +1544,3 @@
                 return
-            if not self._goto_channel(self.corridor_12_x, goals[1][1], goals[1][2],
+            if not self._cross_sideways(self.corridor_12_x, goals[0][1], goals[1][1], goals[1][2],
                                       '第一通道出口（1→2）'):
@@ -1585,3 +1585,3 @@
                 return
-            if not self._goto_channel(self.corridor_23_x, goals[2][1], goals[2][2],
+            if not self._cross_sideways(self.corridor_23_x, goals[1][1], goals[2][1], goals[2][2],
                                       '第二通道出口（2→3）'):
@@ -2244,2 +2244,47 @@
 
+    def _cross_sideways(self, x, start_y, end_y, yaw, tag):
+        goal = [x, end_y, yaw]
+        if self._nav_abort:
+            return False
+        try:
+            enabled = rospy.get_param('~sideways', False)
+            planner = rospy.get_param('/move_base/base_local_planner', '')
+            if not enabled and planner == 'dwa_local_planner/DWAPlannerROS':
+                return self._goto_channel(x, end_y, yaw, tag)
+            if not enabled or planner != 'corridor_planner/Planner':
+                return self._nav_fail_stop(tag, goal, 'sideways launch mismatch')
+            if rospy.get_param('/move_base/recovery_behavior_enabled', True):
+                return self._nav_fail_stop(tag, goal, 'disable automatic recovery first')
+            if abs(yaw) > 1e-6:
+                return self._nav_fail_stop(tag, goal, 'expected yaw=0 degrees')
+            from corridor_planner.srv import BeginCross
+            deadline = rospy.get_time() + self.corridor_timeout
+            health, why = self._odom_health()
+            if not health:
+                return self._nav_fail_stop(tag, goal, why)
+            if not self._wait_settled(deadline):
+                return self._nav_fail_stop(tag, goal, 'entry not settled')
+            name = '/move_base/begin_cross'
+            rospy.wait_for_service(name, timeout=1.0)
+            remain = deadline - rospy.get_time()
+            if remain <= 1.0 or self._nav_abort:
+                return self._nav_fail_stop(tag, goal, 'entry timeout or abort')
+            result = rospy.ServiceProxy(name, BeginCross)(x, start_y, end_y, remain)
+            if not result.ok:
+                return self._nav_fail_stop(tag, goal, result.message)
+            remain = deadline - rospy.get_time()
+            if self._nav_abort or remain <= 0.5 or not self.goto(goal, timeout=remain):
+                return self._nav_fail_stop(tag, goal, 'exit navigation failed')
+            if not self._wait_settled(deadline):
+                return self._nav_fail_stop(tag, goal, 'exit not settled')
+            err = self._arrive_error(goal)
+            if (err is None or not (err[0] <= 0.04 and err[1] <= 0.08)
+                    or rospy.get_time() >= deadline or self._nav_abort):
+                return self._nav_fail_stop(tag, goal, 'exit TF or budget check failed')
+            rospy.loginfo('[sideways] verified xy=%.3f yaw=%.3f', err[0], err[1])
+            return True
+        except Exception as exc:
+            rospy.logerr('[sideways] %r', exc)
+            return self._nav_fail_stop(tag, goal, 'sideways exception')
+
     def _goto_channel(self, x, y, yaw, tag):
diff --git a/src/robot_slam/launch/multi_goal.launch b/src/robot_slam/launch/multi_goal.launch
--- a/src/robot_slam/launch/multi_goal.launch
+++ b/src/robot_slam/launch/multi_goal.launch
@@ -1,2 +1,3 @@
 <launch>
+  <arg name="sideways" default="false"/>
   <!-- 启动流程：前进 -> 旋转 +90° -> 后退 -> 识别 -> 播报靶位 -> 三个点位打靶
@@ -14,2 +15,3 @@
   <node name="multi_goal" pkg="robot_slam" type="navi.py" output="screen">
+      <param name="sideways" type="bool" value="$(arg sideways)"/>
       <!-- 点位顺序：1/2/3 号射击点、收尾点、1→2 过渡点、2→3 过渡点、备用过渡点
diff --git a/src/robot_slam/launch/navigation.launch b/src/robot_slam/launch/navigation.launch
--- a/src/robot_slam/launch/navigation.launch
+++ b/src/robot_slam/launch/navigation.launch
@@ -1,2 +1,3 @@
 <launch>
+  <arg name="sideways" default="false"/>
   <param name="use_sim_time" value="false" />
@@ -11,2 +12,3 @@
   <include file="$(find robot_slam)/launch/include/move_base.launch.xml">
+    <arg name="sideways" value="$(arg sideways)"/>
     <arg name="dwa_odom_topic" value="$(arg dwa_odom_topic)"/>
diff --git a/src/robot_slam/launch/include/move_base.launch.xml b/src/robot_slam/launch/include/move_base.launch.xml
--- a/src/robot_slam/launch/include/move_base.launch.xml
+++ b/src/robot_slam/launch/include/move_base.launch.xml
@@ -1,2 +1,3 @@
 <launch>
+  <arg name="sideways" default="false"/>
   <arg name="model" default=""/>
@@ -17,2 +18,4 @@
     <param name="DWAPlannerROS/odom_topic" value="$(arg dwa_odom_topic)"/>
+    <param if="$(arg sideways)" name="base_local_planner" value="corridor_planner/Planner"/>
+    <param if="$(arg sideways)" name="recovery_behavior_enabled" type="bool" value="false"/>
     <remap from="/cmd_vel" to="/cmd_vel" />
```

### src/corridor_planner/src/control.hpp

```cpp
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
```

### src/corridor_planner/src/planner.cpp

```cpp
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
```

### src/corridor_planner/srv/BeginCross.srv

```text
float64 x
float64 start_y
float64 end_y
float64 seconds
---
bool ok
string message
```

### src/corridor_planner/CMakeLists.txt

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(corridor_planner)
add_compile_options(-std=c++11 -Wall -Wextra)
find_package(catkin REQUIRED COMPONENTS message_generation roscpp nav_core dwa_local_planner costmap_2d pluginlib tf2 tf2_ros tf2_geometry_msgs geometry_msgs nav_msgs sensor_msgs std_msgs)
add_service_files(FILES BeginCross.srv)
generate_messages()
catkin_package(LIBRARIES corridor_local CATKIN_DEPENDS message_runtime roscpp nav_core dwa_local_planner costmap_2d pluginlib tf2 tf2_ros tf2_geometry_msgs geometry_msgs nav_msgs sensor_msgs std_msgs)
include_directories(${catkin_INCLUDE_DIRS})
add_library(corridor_local SHARED src/planner.cpp)
add_dependencies(corridor_local ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(corridor_local ${catkin_LIBRARIES})
if(CATKIN_ENABLE_TESTING)
  add_executable(corridor_control_test src/test_control.cpp)
  add_test(NAME corridor_control_offline COMMAND corridor_control_test)
endif()
install(TARGETS corridor_local LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(FILES plugin.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
```

### src/corridor_planner/package.xml

```xml
<?xml version="1.0"?>
<package format="2">
  <name>corridor_planner</name>
  <version>0.1.0</version>
  <description>Experimental lateral local planner for a holonomic mobile base.</description>
  <maintainer email="maintainer@example.org">Workspace maintainer</maintainer>
  <license>BSD-3-Clause</license>
  <buildtool_depend>catkin</buildtool_depend>
  <build_depend>message_generation</build_depend>
  <exec_depend>message_runtime</exec_depend>
  <depend>roscpp</depend>
  <depend>nav_core</depend>
  <depend>dwa_local_planner</depend>
  <depend>costmap_2d</depend>
  <depend>pluginlib</depend>
  <depend>tf2</depend>
  <depend>tf2_ros</depend>
  <depend>tf2_geometry_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>nav_msgs</depend>
  <depend>sensor_msgs</depend>
  <depend>std_msgs</depend>
  <export>
    <nav_core plugin="${prefix}/plugin.xml"/>
  </export>
</package>
```

### src/corridor_planner/plugin.xml

```xml
<library path="lib/libcorridor_local">
  <class name="corridor_planner/Planner" type="corridor::Planner" base_class_type="nav_core::BaseLocalPlanner">
    <description>DWA for ordinary goals and heading-hold control for explicitly requested crossings.</description>
  </class>
</library>
```

### src/corridor_planner/src/test_control.cpp

```cpp
#include "control.hpp"
#include <stdio.h>
using namespace corridor;
#define VERIFY(test) do { if (!(test)) {printf("FAIL line %d\n", __LINE__); return 1;} } while(0)
static unsigned char cells[736*736];
static bool mapFree(Pose p) {
  return clearBox(p,0.19,0.17,-1.0,-13.8,0.02,736,736,
                  [](int x,int y){return cells[(735-y)*736+x]<206;});
}
int main(int argc, char** argv){
  if(argc==2) {
    FILE* f=fopen(argv[1],"rb");
    VERIFY(f);
    char header[256]; int w,h,maxval;
    VERIFY(fgets(header,sizeof(header),f) && header[0]=='P' && header[1]=='5');
    do { VERIFY(fgets(header,sizeof(header),f)); } while(header[0]=='#');
    VERIFY(sscanf(header,"%d %d",&w,&h)==2 && w==736 && h==736);
    VERIFY(fgets(header,sizeof(header),f) && sscanf(header,"%d",&maxval)==1 && maxval==255);
    VERIFY(fread(cells,1,sizeof(cells),f)==sizeof(cells));
    fclose(f);
    puts("Checking my_lab.pgm with 0.01 m footprint padding and control margin");
  }
  Lane a{0.19,-0.43529,-1.6544}, b{0.24,-1.6544,-2.9508};
  Pose p{a.x,a.start,0};
  Vel v=command(a,p);
  VERIFY(v.x==0 && v.y<0 && v.w==0);
  VERIFY(!feasible(a,{a.x+0.055,a.start,0}));
  VERIFY(!feasible(a,{a.x,a.start,0.11}));
  VERIFY(!feasible(a,{a.x,a.end-0.04,0}));
  VERIFY(!feasible(a,{a.x,NAN,0}));
  VERIFY(command(a,{a.x,a.start,0.08}).w<0);
  VERIFY(command(a,{a.x,a.start,-0.08}).w>0);
  VERIFY(!sweep(p,v,[&](Pose q){return q.y>a.start-0.08;}));
  VERIFY(sweep(p,v,[&](Pose q){return q.y>a.start-0.25;}));
  auto occupied=[](int x,int y){return x==50 && y==50;};
  VERIFY(!clearBox({1,1,0},0.18,0.16,0,0,0.02,100,100,occupied));
  VERIFY(!clearBox({0.1,1,0},0.18,0.16,0,0,0.02,100,100,occupied));
  VERIFY(clearBox({1.5,1,0},0.18,0.16,0,0,0.02,100,100,occupied));
  Lane lanes[]={a,b};
  int count=0, worst=0;
  for(Lane l:lanes) for(int ix=-2;ix<=2;ix++) for(int iy=-2;iy<=2;iy++)
  for(int ia=-2;ia<=2;ia++){
    Pose q{l.x+ix*0.02,l.start+iy*0.02,ia*0.045};
    Vel prev{0,0,0};
    int k=0;
    for(;k<140;k++){
      VERIFY(feasible(l,q));
      if(arrived(l,q)&&stopped(prev)) break;
      prev=arrived(l,q) ? Vel{0,0,0} : ramp(prev,command(l,q),0.1);
      VERIFY(fabs(prev.x)<0.08 && fabs(prev.y)<0.18 && fabs(prev.w)<0.20);
      if(argc==2) VERIFY(sweep(q,prev,mapFree));
      q=advance(q,prev,0.1);
    }
    VERIFY(k<140);
    worst=k>worst?k:worst;
    count++;
  }
  printf("PASS: 12 boundary checks, %d ideal simulations; slowest %.1f s\n",count,worst*0.1);
  return 0;
}
```

### test_integration.py

```python
from pathlib import Path
import types,sys,xml.etree.ElementTree as ET
root=Path(sys.argv[1] if len(sys.argv)>1 else '.')
for rel in ('multi_goal.launch','navigation.launch','include/move_base.launch.xml'):
    ET.parse(str(root/'src/robot_slam/launch'/rel))
lines=(root/'src/robot_slam/scripts/navi.py').read_text(encoding='utf8')
method=lines[lines.index('    def _cross_sideways'):lines.index('    def _goto_channel')]
assert lines.count('if not self._cross_sideways')==2
class Service:
    def __init__(self, ok):
        self.ok=ok
        self.message='rejected'
class Mock:
    def __init__(self):
        self.params={'~sideways':True,'/move_base/base_local_planner':'corridor_planner/Planner','/move_base/recovery_behavior_enabled':False}
        self.clock=0
        self.accept=True
    def get_param(self,k,d):
        return self.params.get(k,d)
    def get_time(self):
        return self.clock
    def wait_for_service(self,*a,**kw): pass
    def ServiceProxy(self,*a): return lambda *args: Service(self.accept)
    def logerr(self,*a): pass
    def loginfo(self,*a): pass
ros=types.ModuleType('corridor_planner.srv')
ros.BeginCross=object
sys.modules['corridor_planner']=types.ModuleType('corridor_planner')
sys.modules['corridor_planner.srv']=ros
class Base:
    _nav_abort=False
    corridor_timeout=15.0
    health=True
    settled=True
    goal_ok=True
    err=(.02,.05,.01)
    called=0
    legacy=False
    def _nav_fail_stop(self,*args):
        self._nav_abort=True
        return False
    def _odom_health(self): return self.health,'odom test'
    def _wait_settled(self,d): return self.settled
    def _arrive_error(self,g): return self.err
    def goto(self,goal,timeout):
        self.called+=1
        rospy.clock+=self.elapsed
        return self.goal_ok
    elapsed=9.1
    def _goto_channel(self,*a):
        self.legacy=True
        return True
exec('class Car(Base):\n'+method)
for case in ['pass','fallback','wrong_planner','abort','recovery','yaw','odom','not_settled','reject','nav_fail','no_tf','xy','heading','deadline']:
    c=Car()
    rospy=Mock()
    yaw=0.0
    if case=='fallback':
        rospy.params['~sideways']=False
        rospy.params['/move_base/base_local_planner']='dwa_local_planner/DWAPlannerROS'
    if case=='wrong_planner': rospy.params['/move_base/base_local_planner']='bad'
    if case=='abort': c._nav_abort=True
    if case=='recovery': rospy.params['/move_base/recovery_behavior_enabled']=True
    if case=='yaw': yaw=90
    if case=='odom': c.health=False
    if case=='not_settled': c.settled=False
    if case=='reject': rospy.accept=False
    if case=='nav_fail': c.goal_ok=False
    if case=='no_tf': c.err=None
    if case=='xy': c.err=(0.045,0,0)
    if case=='heading': c.err=(0,0.09,0)
    if case=='deadline': c.elapsed=15
    actual=c._cross_sideways(0.19,-.43529,-1.6544,yaw,'test')
    assert actual==(case in ('pass','fallback')),case
    assert c.legacy==(case=='fallback'),case
    assert c._nav_abort== (not actual),case
    assert c.called==int(case in ['pass','nav_fail','no_tf','xy','heading','deadline']),case
print('PASS: XML, patch calls, 14 Python mock cases')
```

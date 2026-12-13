#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""odom_ekf.py - 把 robot_pose_ekf 的 /odom_combined 重发布为 nav_msgs/Odometry。

原版（Pi Robot / Patrick Goebel, 2012）只做了 pose 的类型转换：
    odom.pose = msg.pose
twist 一个字段都没填，/odom 的 twist.linear.x / linear.y / angular.z 恒为 0。
move_base 的 DWA 通过 base_local_planner::OdometryHelperRos 读的正是这三个字段，
拿到零速会误判机器人「没在动」，接近目标后反复重算轨迹、原地矫正。

本版：
  1. 由连续融合位姿差分算车体坐标系速度（前进/倒车/横移/旋转都覆盖），一阶低通滤波；
  2. 时间戳重复/倒序（同一帧被重发）整帧丢弃：不更新差分基准、不刷新有效时间；
  3. dt 过大（断流后恢复）与位姿跳变：重建基准、本帧速度置 0，不把跳变量当速度；
  4. 输入断流超过 stale_sec：置 /odom_valid=False 并停止发布 /odom，
     不再用「旧位姿 + 当前时间戳 + 零速度」重新包装成正常数据（那会让下游误认为
     传感器仍在更新、车已经停了）；恢复后第一帧重新建立基准；
  5. 同一份数据发布到 output(/odom) 与 output_nav(/odom_nav)，另发 output_valid(/odom_valid)。

严禁用 /cmd_vel 当速度反馈：指令速度在打滑、卡死、被看门狗清零时都与实际无关。
"""

import math
import threading

import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf.transformations import euler_from_quaternion


def normalize_angle(angle):
    """把角度归一化到 [-pi, pi]，用于跨 ±180 度的航向差"""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def compute_body_twist(prev, cur, max_speed=2.0, max_turn_rate=4.0, min_dt=1e-3, max_dt=1.0):
    """两帧位姿差分求车体坐标系速度。

    prev/cur = (x, y, yaw, stamp_sec)。返回 (status, vx, vy, wz)：
      'init'   没有基准（首帧或断流后恢复）：本帧只建立基准，速度按 0
      'ok'     正常差分
      'repeat' 时间戳重复/倒序（同一帧被重发）：本帧必须整帧丢弃，基准不能动
      'gap'    dt 过大（断流后恢复）：重建基准，本帧不出速度
      'jump'   差分速度超过物理上限（定位跳变）：基准更新到本帧，但本帧不出速度，
               否则跳变量会被当成真实速度喂给 DWA
    """
    if prev is None:
        return ('init', 0.0, 0.0, 0.0)
    px, py, pyaw, pt = prev
    x, y, yaw, t = cur
    dt = t - pt
    if dt <= min_dt:
        return ('repeat', 0.0, 0.0, 0.0)
    if dt > max_dt:
        return ('gap', 0.0, 0.0, 0.0)
    vx_w = (x - px) / dt
    vy_w = (y - py) / dt
    d_yaw = normalize_angle(yaw - pyaw)
    # 用区间中点的航向把世界系速度转到车体系，转弯时比用端点更准
    yaw_mid = pyaw + 0.5 * d_yaw
    cos_m = math.cos(yaw_mid)
    sin_m = math.sin(yaw_mid)
    vx = cos_m * vx_w + sin_m * vy_w
    vy = -sin_m * vx_w + cos_m * vy_w
    wz = d_yaw / dt
    if math.hypot(vx, vy) > max_speed or abs(wz) > max_turn_rate:
        return ('jump', 0.0, 0.0, 0.0)
    return ('ok', vx, vy, wz)


class OdomEKF():
    def __init__(self):
        rospy.init_node('odom_ekf', anonymous=False)

        self.ekf_pub = rospy.Publisher('output', Odometry, queue_size=10)
        self.nav_pub = rospy.Publisher('output_nav', Odometry, queue_size=10)
        # 独立的里程计有效状态：断流时为 False，下游据此停车，而不是等一帧零速数据
        self.valid_pub = rospy.Publisher('output_valid', Bool, queue_size=5, latch=True)

        self.vel_alpha = float(rospy.get_param('~vel_alpha', 0.4))
        self.min_dt = float(rospy.get_param('~min_dt', 1e-3))
        self.max_dt = float(rospy.get_param('~max_dt', 1.0))
        self.stale_sec = float(rospy.get_param('~stale_sec', 0.5))
        # 物理上限：麦轮底盘实测不会超过 2 m/s / 4 rad/s，超了就是定位跳变
        self.max_speed = float(rospy.get_param('~max_speed', 2.0))
        self.max_turn_rate = float(rospy.get_param('~max_turn_rate', 4.0))

        self._lock = threading.Lock()
        self._prev = None            # 上一帧有效位姿 (x, y, yaw, stamp_sec)
        self._last_rx_t = None       # 上一次收到「有效」位姿的墙钟时间
        self._twist = (0.0, 0.0, 0.0)
        self._valid = False
        self._repeat_count = 0
        self._jump_count = 0
        self._stale_count = 0

        rospy.wait_for_message('input', PoseWithCovarianceStamped)
        rospy.Subscriber('input', PoseWithCovarianceStamped, self.pub_ekf_odom, queue_size=20)
        self._timer = rospy.Timer(rospy.Duration(0.1), self._tick)
        self.valid_pub.publish(Bool(data=False))
        rospy.loginfo('[odom_ekf] 已启动：output=/odom、output_nav=/odom_nav、output_valid=/odom_valid'
                      '（twist 由位姿差分得到，vel_alpha=%.2f，max_dt=%.2f s，断流阈值 %.2f s，'
                      '物理上限 %.2f m/s / %.2f rad/s）' % (
                          self.vel_alpha, self.max_dt, self.stale_sec,
                          self.max_speed, self.max_turn_rate))

    @staticmethod
    def _build(msg, stamp, twist):
        odom = Odometry()
        odom.header.stamp = stamp
        # frame_id 不带前导斜杠：tf2 对 '/odom' 这类写法会报 frame 名非法
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose = msg.pose
        odom.twist.twist.linear.x = twist[0]
        odom.twist.twist.linear.y = twist[1]
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.z = twist[2]
        # 差分速度协方差：平面三自由度量级 1e-3，(z/roll/pitch) 给大值表示不可信
        odom.twist.covariance = [
            1e-3, 0, 0, 0, 0, 0,
            0, 1e-3, 0, 0, 0, 0,
            0, 0, 1e6, 0, 0, 0,
            0, 0, 0, 1e6, 0, 0,
            0, 0, 0, 0, 1e6, 0,
            0, 0, 0, 0, 0, 1e-3,
        ]
        return odom

    def pub_ekf_odom(self, msg):
        stamp = msg.header.stamp
        if stamp == rospy.Time(0):
            stamp = rospy.Time.now()
        t = stamp.to_sec()

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        try:
            yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        except Exception:
            yaw = 0.0

        drop = ''
        with self._lock:
            cur = (p.x, p.y, yaw, t)
            status, vx, vy, wz = compute_body_twist(
                self._prev, cur, self.max_speed, self.max_turn_rate, self.min_dt, self.max_dt)
            if status == 'repeat':
                # 整帧丢弃：基准与速度都不动，也不刷新 _last_rx_t，
                # 否则 1 s 内重发 30 帧就能把断流检测一直骗成「有效」
                self._repeat_count += 1
                drop = 'repeat'
            else:
                if status in ('init', 'gap'):
                    self._prev = cur
                    self._twist = (0.0, 0.0, 0.0)
                elif status == 'jump':
                    self._prev = cur
                    self._twist = (0.0, 0.0, 0.0)
                    self._jump_count += 1
                    drop = 'jump'
                else:
                    self._prev = cur
                    a = self.vel_alpha
                    self._twist = (
                        a * vx + (1.0 - a) * self._twist[0],
                        a * vy + (1.0 - a) * self._twist[1],
                        a * wz + (1.0 - a) * self._twist[2],
                    )
                self._last_rx_t = rospy.get_time()
                self._valid = True
            twist = self._twist
            repeat_count = self._repeat_count
            jump_count = self._jump_count

        if drop == 'repeat':
            rospy.logwarn_throttle(5.0, '[odom_ekf] 丢弃时间戳重复/倒序的位姿帧（累计 %d 次）：'
                                        '不更新差分基准，也不刷新有效时间' % repeat_count)
            return
        if drop == 'jump':
            rospy.logwarn_throttle(5.0, '[odom_ekf] 位姿跳变超过物理上限（%.2f m/s / %.2f rad/s），'
                                        '按新基准处理且本帧速度置零（累计 %d 次）' % (
                                            self.max_speed, self.max_turn_rate, jump_count))
        odom = self._build(msg, stamp, twist)
        self.ekf_pub.publish(odom)
        self.nav_pub.publish(odom)
        return

    def _tick(self, event=None):
        """10 Hz 发布里程计有效状态；断流时清空差分基准，恢复后第一帧重新起算"""
        now = rospy.get_time()
        with self._lock:
            if self._last_rx_t is None:
                valid = False
            else:
                valid = (now - self._last_rx_t) <= self.stale_sec
            stale_count = None
            if not valid and self._valid:
                # 刚判定断流：不能用断流前的位姿做差分（dt 可能几百秒）
                self._prev = None
                self._twist = (0.0, 0.0, 0.0)
                self._stale_count += 1
                stale_count = self._stale_count
            self._valid = valid
        self.valid_pub.publish(Bool(data=valid))
        if stale_count is not None:
            rospy.logwarn('[odom_ekf] 位姿输入断流超过 %.2f s：置 /odom_valid=False 并停止发布 /odom，'
                          '恢复后重建差分基准（累计 %d 次）' % (self.stale_sec, stale_count))
        return


if __name__ == '__main__':
    try:
        OdomEKF()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

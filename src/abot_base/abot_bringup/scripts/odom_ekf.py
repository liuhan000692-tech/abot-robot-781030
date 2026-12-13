#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""odom_ekf.py - 把 robot_pose_ekf 的 /odom_combined 重发布为 nav_msgs/Odometry。

原版（Pi Robot / Patrick Goebel, 2012）只做了 pose 的类型转换：
    odom.pose = msg.pose
twist 一个字段都没填，于是 /odom 的
    twist.linear.x / twist.linear.y / twist.angular.z
恒为 0。move_base 的 DWA 通过 base_local_planner::OdometryHelperRos 读的正是这三个
字段（OdometryHelperRos::getRobotVel），拿到零速会误判机器人「没在动」，接近目标后
反复重算轨迹、原地矫正，窄通道入口因此容易超时。

本版在保持 /odom 位姿语义不变的前提下：
  1. 由连续融合位姿差分算出车体坐标系速度（前进/倒车/横移/旋转都覆盖）；
  2. 一阶低通滤波，抑制 EKF 位姿跳变带来的速度毛刺；
  3. 时间戳异常（dt<=min_dt 或 dt>max_dt）不更新速度，避免一帧坏数据把速度打飞；
  4. 输入断流超过 stale_sec 时主动发布零速，防止下游拿着旧速度继续规划；
  5. 同一份数据同时发布到 output(/odom) 和 output_nav(/odom_nav)，
     DWA 的 odom_topic 可指向 /odom_nav，其它模块继续用 /odom，互不影响。

严禁用 /cmd_vel 当速度反馈：指令速度在打滑、卡死、被看门狗清零时都与实际无关。
"""

import math
import threading

import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion


def _normalize_angle(angle):
    """把角度归一化到 [-pi, pi]，用于跨 ±180 度的航向差"""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class OdomEKF():
    def __init__(self):
        rospy.init_node('odom_ekf', anonymous=False)

        # output 保持原话题名（/odom），output_nav 供 DWA 单独使用（remap 到 /odom_nav）
        self.ekf_pub = rospy.Publisher('output', Odometry, queue_size=10)
        self.nav_pub = rospy.Publisher('output_nav', Odometry, queue_size=10)

        # vel_alpha：新速度权重，越小越平滑但延迟越大；0.4 在 200 Hz EKF 输出下约 10 ms 量级
        self.vel_alpha = float(rospy.get_param('~vel_alpha', 0.4))
        self.min_dt = float(rospy.get_param('~min_dt', 1e-3))
        self.max_dt = float(rospy.get_param('~max_dt', 1.0))
        self.stale_sec = float(rospy.get_param('~stale_sec', 0.5))

        self._lock = threading.Lock()
        self._prev = None            # 上一帧 (x, y, yaw, stamp_sec)
        self._last_rx_t = None       # 上一次收到输入的墙钟时间
        self._last_pose_msg = None   # 断流时用最后位姿补发零速
        self._twist = (0.0, 0.0, 0.0)
        self._skip_count = 0
        self._stale_count = 0

        rospy.wait_for_message('input', PoseWithCovarianceStamped)
        rospy.Subscriber('input', PoseWithCovarianceStamped, self.pub_ekf_odom, queue_size=20)
        self._stale_timer = rospy.Timer(rospy.Duration(0.1), self._stale_cb)

        rospy.loginfo('[odom_ekf] 已启动：output=/odom、output_nav=/odom_nav（twist 由位姿差分得到，'
                      'vel_alpha=%.2f，max_dt=%.2f s，断流阈值 %.2f s）' % (
                          self.vel_alpha, self.max_dt, self.stale_sec))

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

        bad_dt = 0.0
        with self._lock:
            self._last_rx_t = rospy.get_time()
            self._last_pose_msg = msg
            if self._prev is not None:
                px, py, pyaw, pt = self._prev
                dt = t - pt
                if dt < self.min_dt or dt > self.max_dt:
                    # 同一帧被重发、或断流后突然恢复：本次不更新速度，沿用上一速度
                    bad_dt = dt
                    self._skip_count += 1
                else:
                    vx_w = (p.x - px) / dt
                    vy_w = (p.y - py) / dt
                    # 用区间中点的航向把世界系速度转到车体系，转弯时比用端点更准
                    yaw_mid = pyaw + 0.5 * _normalize_angle(yaw - pyaw)
                    cos_m = math.cos(yaw_mid)
                    sin_m = math.sin(yaw_mid)
                    vx = cos_m * vx_w + sin_m * vy_w
                    vy = -sin_m * vx_w + cos_m * vy_w
                    wz = _normalize_angle(yaw - pyaw) / dt
                    a = self.vel_alpha
                    self._twist = (
                        a * vx + (1.0 - a) * self._twist[0],
                        a * vy + (1.0 - a) * self._twist[1],
                        a * wz + (1.0 - a) * self._twist[2],
                    )
            self._prev = (p.x, p.y, yaw, t)
            twist = self._twist
            skip_count = self._skip_count

        if bad_dt:
            rospy.logwarn_throttle(5.0, '[odom_ekf] 位姿时间戳异常 dt=%.4f s（允许 %.4f~%.2f），'
                                        '本次不更新速度；累计 %d 次' % (
                                            bad_dt, self.min_dt, self.max_dt, skip_count))

        odom = self._build(msg, stamp, twist)
        self.ekf_pub.publish(odom)
        self.nav_pub.publish(odom)
        return

    def _stale_cb(self, event=None):
        """输入断流保护：超过 stale_sec 没有新位姿就发零速，避免下游用旧速度继续规划"""
        with self._lock:
            if self._last_rx_t is None or self._last_pose_msg is None:
                return
            if rospy.get_time() - self._last_rx_t <= self.stale_sec:
                return
            self._twist = (0.0, 0.0, 0.0)
            self._stale_count += 1
            stale_count = self._stale_count
            msg = self._last_pose_msg

        odom = self._build(msg, rospy.Time.now(), (0.0, 0.0, 0.0))
        self.ekf_pub.publish(odom)
        self.nav_pub.publish(odom)
        rospy.logwarn_throttle(10.0, '[odom_ekf] 输入断流超过 %.2f s，已补发零速 odom'
                                     '（累计 %d 次）：检查 robot_pose_ekf 与 wheel_odom/imu' % (
                                         self.stale_sec, stale_count))
        return


if __name__ == '__main__':
    try:
        OdomEKF()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

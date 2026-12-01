#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""底盘单独测试（断开发射机构后使用）。

在同一时间窗内同步记录三路证据，用于缩小「车身没转 / 反馈没跟上 / 存在其它速度指令」的范围。
注意：本脚本只能缩小范围，不能单独给出归因结论。

用法：
    # 先停掉 navi.py 与 move_base，避免多个节点同时发布 /cmd_vel
    rosrun robot_slam chassis_probe.py _wz:=0.4 _duration:=2.0      # 角速度测试
    rosrun robot_slam chassis_probe.py _wz:=0.0 _vx:=0.2 _duration:=2.0  # 直行测试

计时口径：
    cmd_dur  只统计「实际发布非零指令」的时长，用于计算指令积分；
    obs_dur  包含停稳等待，仅用于说明反馈观察窗口，不参与积分。
"""
import math

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf_conversions import transformations


class Probe(object):

    def __init__(self):
        self.odom_frames = 0
        self.odom_yaw = None
        self.odom_x = None
        self.odom_y = None
        self.odom_stamp = None
        self.odom_stamp_adv = 0
        self.wheel_frames = 0
        self.wheel_yaw = None
        self.wheel_x = None
        self.wheel_y = None
        self.cmd_rx = []
        self.cmd_rx_frames = 0
        self.tx_frames = 0
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self._odom_cb)
        self.wheel_sub = rospy.Subscriber('/wheel_odom', Odometry, self._wheel_cb)
        self.cmd_sub = rospy.Subscriber('/cmd_vel', Twist, self._cmd_cb, queue_size=50)
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=50)

    def _odom_cb(self, msg):
        q = msg.pose.pose.orientation
        _, _, yaw = transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.odom_yaw = yaw
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.odom_frames += 1
        stamp = msg.header.stamp.to_sec()
        if self.odom_stamp is None or stamp > self.odom_stamp + 1e-06:
            self.odom_stamp_adv += 1
        self.odom_stamp = stamp
        return

    def _wheel_cb(self, msg):
        q = msg.pose.pose.orientation
        _, _, yaw = transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.wheel_yaw = yaw
        self.wheel_x = msg.pose.pose.position.x
        self.wheel_y = msg.pose.pose.position.y
        self.wheel_frames += 1
        return

    def _cmd_cb(self, msg):
        self.cmd_rx.append(msg.angular.z)
        if len(self.cmd_rx) > 200:
            del self.cmd_rx[0]
        self.cmd_rx_frames += 1
        return

    def _snapshot(self):
        """同一时刻抓取两路里程计与 /cmd_vel 计数，作为窗口基准或窗口终点"""
        return {
            't': rospy.get_time(),
            'odom_yaw': self.odom_yaw,
            'odom_x': self.odom_x,
            'odom_y': self.odom_y,
            'odom_frames': self.odom_frames,
            'stamp_adv': self.odom_stamp_adv,
            'stamp': self.odom_stamp,
            'wheel_yaw': self.wheel_yaw,
            'wheel_x': self.wheel_x,
            'wheel_y': self.wheel_y,
            'wheel_frames': self.wheel_frames,
            'cmd_rx': self.cmd_rx_frames,
        }

    @staticmethod
    def _norm(a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    @staticmethod
    def _fmt(value, pattern='%+.2f'):
        return 'n/a' if value is None else pattern % value

    def run(self):
        wz = float(rospy.get_param('~wz', 0.4))
        vx = float(rospy.get_param('~vx', 0.0))
        dur = float(rospy.get_param('~duration', 2.0))
        rospy.logwarn('[底盘测试] 即将发布 /cmd_vel：vx=%.2f wz=%.2f 计划 %.1f s｜请确认 navi.py 与 move_base 已停止、发射机构已断开' % (
         vx, wz, dur))

        rospy.sleep(0.6)
        oy0, ox0, oyo0 = self.odom_yaw, self.odom_x, self.odom_y
        wy0, wx0, wyo0 = self.wheel_yaw, self.wheel_x, self.wheel_y
        of0, wf0, cf0, sa0, st0 = self.odom_frames, self.wheel_frames, self.cmd_rx_frames, self.odom_stamp_adv, self.odom_stamp

        twist = Twist()
        twist.linear.x = vx
        twist.angular.z = wz
        rate = rospy.Rate(20)
        t_cmd_start = rospy.get_time()
        try:
            while not rospy.is_shutdown() and rospy.get_time() - t_cmd_start < dur:
                self.pub.publish(twist)
                self.tx_frames += 1
                rate.sleep()
        finally:
            # 控制窗口终点必须在发零速之前抓；停车后的漂移只进观察窗口，不进控制统计
            ctrl = self._snapshot()
            self.pub.publish(Twist())
        t_cmd_end = ctrl['t']
        rospy.sleep(0.3)
        post = self._snapshot()

        cmd_dur = max(t_cmd_end - t_cmd_start, 0.0)
        obs_dur = post['t'] - t_cmd_end
        cmd_deg = math.degrees(wz * cmd_dur)
        cmd_m = vx * cmd_dur

        odom_deg = None if (ctrl['odom_yaw'] is None or oy0 is None) else math.degrees(self._norm(ctrl['odom_yaw'] - oy0))
        wheel_deg = None if (ctrl['wheel_yaw'] is None or wy0 is None) else math.degrees(self._norm(ctrl['wheel_yaw'] - wy0))
        odom_dx = None if (ctrl['odom_x'] is None or ox0 is None) else ctrl['odom_x'] - ox0
        odom_dy = None if (ctrl['odom_y'] is None or oyo0 is None) else ctrl['odom_y'] - oyo0
        wheel_dx = None if (ctrl['wheel_x'] is None or wx0 is None) else ctrl['wheel_x'] - wx0
        wheel_dy = None if (ctrl['wheel_y'] is None or wyo0 is None) else ctrl['wheel_y'] - wyo0
        odom_dist = None if (odom_dx is None or odom_dy is None) else math.hypot(odom_dx, odom_dy)
        wheel_dist = None if (wheel_dx is None or wheel_dy is None) else math.hypot(wheel_dx, wheel_dy)

        post_odom_deg = None if (post['odom_yaw'] is None or ctrl['odom_yaw'] is None) else math.degrees(self._norm(post['odom_yaw'] - ctrl['odom_yaw']))
        post_wheel_deg = None if (post['wheel_yaw'] is None or ctrl['wheel_yaw'] is None) else math.degrees(self._norm(post['wheel_yaw'] - ctrl['wheel_yaw']))

        ratio = None if abs(cmd_deg) < 0.5 or odom_deg is None else odom_deg / cmd_deg
        stamp_delta_ms = None if (ctrl['stamp'] is None or st0 is None) else (ctrl['stamp'] - st0) * 1000.0

        rospy.loginfo('[底盘测试] 控制窗口 %.2f s（积分分母）｜停车后观察 %.2f s（不并入统计）｜发布 %d 帧' % (
         cmd_dur, obs_dur, self.tx_frames))
        rospy.loginfo('[底盘测试] 指令：wz=%+.2f rad/s → %+.2f 度｜vx=%+.2f m/s → %.3f m' % (
         wz, cmd_deg, vx, cmd_m))
        rospy.loginfo('[底盘测试] ctrl /odom      帧 %d｜净转角 %s 度｜位移 %s m（dx=%s dy=%s）｜比值 %s｜stamp_adv %d｜stamp_delta %s' % (
         ctrl['odom_frames'] - of0, self._fmt(odom_deg), self._fmt(odom_dist, '%.3f'),
         self._fmt(odom_dx, '%+.3f'), self._fmt(odom_dy, '%+.3f'),
         'n/a' if ratio is None else '%+.0f%%' % (ratio * 100.0),
         ctrl['stamp_adv'] - sa0,
         'n/a' if stamp_delta_ms is None else '%.0f ms' % stamp_delta_ms))
        rospy.loginfo('[底盘测试] ctrl /wheel_odom 帧 %d｜净转角 %s 度｜位移 %s m（dx=%s dy=%s）' % (
         ctrl['wheel_frames'] - wf0, self._fmt(wheel_deg), self._fmt(wheel_dist, '%.3f'),
         self._fmt(wheel_dx, '%+.3f'), self._fmt(wheel_dy, '%+.3f')))
        rospy.loginfo('[底盘测试] ctrl /cmd_vel   收包 %d 帧（本节点发布 %d 帧；明显偏多说明同时段有其它速度源）' % (
         ctrl['cmd_rx'] - cf0, self.tx_frames))
        rospy.loginfo('[底盘测试] post_stop  odom 变化 %s 度｜wheel 变化 %s 度｜帧 odom %d / wheel %d｜cmd_rx %d（零速回环）' % (
         self._fmt(post_odom_deg), self._fmt(post_wheel_deg),
         post['odom_frames'] - ctrl['odom_frames'], post['wheel_frames'] - ctrl['wheel_frames'],
         post['cmd_rx'] - ctrl['cmd_rx']))
        rospy.loginfo('[底盘测试] 判读：wheel 与 odom 同向同幅且接近指令 -> 底盘与反馈正常；两者都远小于指令 -> 底盘少转；仅 odom 偏离 -> 融合链路问题。以上仍需结合车身实际观测')
        return


if __name__ == '__main__':
    rospy.init_node('chassis_probe')
    Probe().run()

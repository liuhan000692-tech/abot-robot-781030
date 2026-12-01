#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""底盘单独测试（断开发射机构后使用）。

在同一个时间窗内同步记录三路证据，用于区分：
    车身没转 / 反馈没跟上 / 存在其它速度指令

用法：
    # 先停掉 navi.py 与 move_base，避免多个节点同时发布 /cmd_vel
    # 角速度测试
    rosrun robot_slam chassis_probe.py _wz:=0.4 _duration:=2.0
    # 直行测试
    rosrun robot_slam chassis_probe.py _wz:=0.0 _vx:=0.2 _duration:=2.0

判读：
    /wheel_odom 与 /odom 同向同幅且都接近指令 -> 底盘与反馈正常
    两者都远小于指令                            -> 底盘未执行（驱动/使能/供电/急停）
    仅 /odom 偏离而 /wheel_odom 正常            -> 融合链路问题
    /cmd_vel 收包数明显多于本节点发布数          -> 同时段存在其它速度指令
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
        self.odom_stamp = None
        self.odom_stamp_adv = 0
        self.wheel_frames = 0
        self.wheel_yaw = None
        self.cmd_rx = []
        self.cmd_rx_frames = 0
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self._odom_cb)
        self.wheel_sub = rospy.Subscriber('/wheel_odom', Odometry, self._wheel_cb)
        self.cmd_sub = rospy.Subscriber('/cmd_vel', Twist, self._cmd_cb, queue_size=50)
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=50)

    def _odom_cb(self, msg):
        q = msg.pose.pose.orientation
        _, _, yaw = transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.odom_yaw = yaw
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
        self.wheel_frames += 1
        return

    def _cmd_cb(self, msg):
        self.cmd_rx.append(msg.angular.z)
        if len(self.cmd_rx) > 200:
            del self.cmd_rx[0]
        self.cmd_rx_frames += 1
        return

    @staticmethod
    def _norm(a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def run(self):
        wz = float(rospy.get_param('~wz', 0.4))
        vx = float(rospy.get_param('~vx', 0.0))
        dur = float(rospy.get_param('~duration', 2.0))
        rospy.logwarn('[底盘测试] 即将发布 /cmd_vel：vx=%.2f wz=%.2f 持续 %.1f s｜请确认 navi.py 与 move_base 已停止、发射机构已断开' % (
         vx, wz, dur))

        rospy.sleep(0.6)
        o0 = self.odom_yaw
        w0 = self.wheel_yaw
        of0 = self.odom_frames
        wf0 = self.wheel_frames
        cf0 = self.cmd_rx_frames
        sa0 = self.odom_stamp_adv
        st0 = self.odom_stamp
        t0 = rospy.get_time()

        twist = Twist()
        twist.linear.x = vx
        twist.angular.z = wz
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and rospy.get_time() - t0 < dur:
            self.pub.publish(twist)
            rate.sleep()
        self.pub.publish(Twist())
        rospy.sleep(0.3)
        t1 = rospy.get_time()

        odom_deg = 0.0 if (self.odom_yaw is None or o0 is None) else math.degrees(self._norm(self.odom_yaw - o0))
        wheel_deg = None if (self.wheel_yaw is None or w0 is None) else math.degrees(self._norm(self.wheel_yaw - w0))
        cmd_deg = math.degrees(wz * (t1 - t0))
        ratio = None if abs(cmd_deg) < 0.5 else odom_deg / cmd_deg
        stamp_delta_ms = None if (self.odom_stamp is None or st0 is None) else (self.odom_stamp - st0) * 1000.0

        rospy.loginfo('[底盘测试] 窗口 %.2f s｜指令净角 %.2f 度' % (t1 - t0, cmd_deg))
        rospy.loginfo('[底盘测试] /odom       帧 %d｜净转角 %+.2f 度｜比值 %s｜stamp_adv %d｜stamp_delta %s' % (
         self.odom_frames - of0, odom_deg,
         'n/a' if ratio is None else '%+.0f%%' % (ratio * 100.0),
         self.odom_stamp_adv - sa0,
         'n/a' if stamp_delta_ms is None else '%.0f ms' % stamp_delta_ms))
        rospy.loginfo('[底盘测试] /wheel_odom  帧 %d｜净转角 %s' % (
         self.wheel_frames - wf0,
         'n/a（话题无数据）' if wheel_deg is None else '%+.2f 度' % wheel_deg))
        rospy.loginfo('[底盘测试] /cmd_vel     帧 %d｜最后值 %s（本节点发布 %d 帧；明显偏多说明有其它速度源）' % (
         self.cmd_rx_frames - cf0,
         'none' if not self.cmd_rx else '%+.2f' % self.cmd_rx[-1],
         int(round(dur * 20)) + 1))
        rospy.loginfo('[底盘测试] 判读：wheel 与 odom 同向同幅且接近指令 -> 底盘与反馈正常；两者都远小于指令 -> 底盘未执行；仅 odom 偏离 -> 融合链路问题')
        return


if __name__ == '__main__':
    rospy.init_node('chassis_probe')
    Probe().run()

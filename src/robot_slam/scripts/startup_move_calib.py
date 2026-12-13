#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""启动前进距离现场标定工具（交互式，不用反复重启 launch）。

用途
----
比赛流程启动时会先前进 startup_move_dist（navi.py: STARTUP_MOVE_DIST_M，默认 0.30 m）
再旋转、再识别题卡。现场需要反复试「走多远题卡大小最合适」，改 launch 重启太慢，
本工具在终端里逐步前进、实时读出 /odom 真实位移、并随手抓一帧图对比题卡大小，
最后把累计值写回命令行的 startup_move_dist 即可。

用法
----
  1) 只启动底盘驱动与 /odom（不要同时跑 multi_goal / move_base，否则抢 /cmd_vel）
  2) rosrun robot_slam startup_move_calib.py
  3) 终端命令（回车执行）：
       回车 / f       前进一步（~step，默认 0.05 m）
       f 0.12         前进 0.12 m
       b / b 0.10     后退一步 / 后退 0.10 m
       0.2            直接前进 0.2 m（负数=后退）
       s              抓一帧 /usb_cam/image_raw 存图（按累计厘米命名）
       p              打印当前累计里程与 odom 坐标
       r              累计里程清零（车不动，仅清计数，便于重新摆放后重来）
       h              帮助
       q              退出（会提示要写回的 startup_move_dist）

参数（都有默认值，可不配）
  ~step 0.05  ~speed 0.10  ~timeout 8.0
  ~odom_topic /odom  ~cmd_topic /cmd_vel  ~image_topic /usb_cam/image_raw
  ~out_dir ~/.ros/startup_calib
"""

from __future__ import print_function

import math
import os
import sys

import rospy
from tf_conversions import transformations
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image

try:
    import cv2
except ImportError:
    cv2 = None

try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None

try:
    input_func = raw_input
except NameError:
    input_func = input

HELP_TEXT = """命令：
  回车 / f         前进一步（~step，默认 0.05 m）
  f 0.12           前进 0.12 m
  b / b 0.10       后退一步 / 后退 0.10 m
  0.2              直接前进 0.2 m（负数=后退）
  s                抓一帧相机图存盘（用于对比题卡大小）
  p                打印累计里程与 odom 坐标
  r                累计里程清零（车不动）
  h                帮助
  q                退出
"""


class StartupMoveCalib(object):
    """小步前进 + /odom 位移闭环 + 抓图，用于现场标定启动前进距离。"""

    def __init__(self):
        self.odom_topic = rospy.get_param('~odom_topic', '/odom')
        self.cmd_topic = rospy.get_param('~cmd_topic', '/cmd_vel')
        self.image_topic = rospy.get_param('~image_topic', '/usb_cam/image_raw')
        self.speed = float(rospy.get_param('~speed', 0.10))
        self.step = float(rospy.get_param('~step', 0.05))
        self.timeout = float(rospy.get_param('~timeout', 8.0))
        self.out_dir = os.path.expanduser(
            str(rospy.get_param('~out_dir', '~/.ros/startup_calib')))

        self.x = None
        self.y = None
        self.yaw = None
        self.cum = 0.0

        self.bridge = CvBridge() if CvBridge is not None else None
        self.pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=50)
        self.odom_sub = rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb)

    # ---------------------------------------------------------------- 里程计
    def _odom_cb(self, msg):
        q = msg.pose.pose.orientation
        try:
            _, _, yaw = tf.transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        except Exception:
            yaw = 0.0
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw

    def wait_odom(self, timeout=5.0):
        deadline = rospy.get_time() + timeout
        while not rospy.is_shutdown() and self.x is None and rospy.get_time() < deadline:
            rospy.sleep(0.05)
        return self.x is not None

    # ---------------------------------------------------------------- 安全
    def publish_zero(self, times=2):
        msg = Twist()
        for _ in range(times):
            self.pub.publish(msg)
            rospy.sleep(0.05)

    def other_cmd_vel_publishers(self):
        """列出 /cmd_vel 上除了自己以外的发布者（有的话会抢速度指令）。"""
        try:
            # xmlrpc 返回 [code, statusMessage, [publishers, subscribers, services]]
            code, _msg, system_state = rospy.get_master().getSystemState()
            if code != 1:
                return []
        except Exception:
            return []
        nodes = []
        for topic, pubs in system_state[0]:
            if topic == self.cmd_topic:
                nodes = list(pubs)
        me = rospy.get_name()
        return [n for n in nodes if n != me]

    # ---------------------------------------------------------------- 行走
    def move(self, dist_m):
        """按 /odom 实际位移闭环走定长，返回实际位移（米）。"""
        if self.x is None:
            print('[标定] 没有 %s 反馈，无法闭环行走' % self.odom_topic)
            return 0.0
        if abs(dist_m) < 1e-4:
            return 0.0

        sign = 1.0 if dist_m > 0 else -1.0
        target = abs(float(dist_m))
        yaw0 = self.yaw if self.yaw is not None else 0.0
        # 车体 +x 方向投影到里程计系：yaw0 非 0 时不能直接点乘 x 差值
        wx = math.cos(yaw0) * sign
        wy = math.sin(yaw0) * sign
        x0, y0 = self.x, self.y

        # 步长越小容差越小：5 cm 的步子如果留 1 cm 容差，误差就到 20%
        tol = min(0.01, max(0.002, 0.05 * target))

        t0 = rospy.get_time()
        deadline = t0 + max(self.timeout, target / max(self.speed, 0.02) + 3.0)
        rate = rospy.Rate(20)
        travel = 0.0
        best = 0.0
        best_t = t0

        while not rospy.is_shutdown() and rospy.get_time() < deadline:
            if self.x is None:
                break
            travel = (self.x - x0) * wx + (self.y - y0) * wy
            remaining = target - travel
            if remaining <= tol:
                break
            now = rospy.get_time()
            if travel > best + 0.003:
                best, best_t = travel, now
            elif now - t0 > 0.6 and now - best_t > 0.8:
                print('[标定] 警告：位移停摆（目标 %.3f m，实际 %.3f m）；'
                      '检查底盘使能、/cmd_vel 是否被占用' % (target, travel))
                break
            v = max(0.05, min(self.speed, 1.5 * remaining))
            msg = Twist()
            msg.linear.x = sign * v
            self.pub.publish(msg)
            rate.sleep()

        self.publish_zero()
        # 停车后底盘还会滑行几毫米，等稳定再读最终位移，标定值才是真实的
        rospy.sleep(0.2)
        if self.x is not None:
            travel = (self.x - x0) * wx + (self.y - y0) * wy
        dt = max(rospy.get_time() - t0, 1e-3)
        # 累计值按方向带符号：后退要减掉，才能反映「离发车点多远」
        self.cum += travel * sign
        print('[标定] 目标 %.3f m | 实际 %.3f m | 累计 %.3f m | 用时 %.2f s | 平均 %.3f m/s'
              % (target, travel, self.cum, dt, abs(travel) / dt))
        return travel

    # ---------------------------------------------------------------- 抓图
    def save_photo(self):
        if cv2 is None or self.bridge is None:
            print('[标定] 缺少 cv2 或 cv_bridge，无法抓图')
            return
        try:
            msg = rospy.wait_for_message(self.image_topic, Image, timeout=5.0)
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as exc:
            print('[标定] 抓图失败：%s' % exc)
            return
        try:
            if not os.path.isdir(self.out_dir):
                os.makedirs(self.out_dir)
            path = os.path.join(
                self.out_dir, 'cum_%03dcm.jpg' % int(round(abs(self.cum) * 100)))
            cv2.imwrite(path, img)
        except Exception as exc:
            print('[标定] 保存失败：%s' % exc)
            return
        h, w = img.shape[:2]
        print('[标定] 已保存 %s（%dx%d，累计 %.3f m）' % (path, w, h, self.cum))

    # ---------------------------------------------------------------- 交互
    def print_status(self):
        if self.x is None:
            print('[标定] 尚无 %s' % self.odom_topic)
            return
        print('[标定] 累计前进 %.3f m（%d cm）| odom x=%.3f y=%.3f yaw=%.1f°'
              % (self.cum, int(round(self.cum * 100)), self.x, self.y,
                 math.degrees(self.yaw or 0.0)))

    def _parse_len(self, text, default=None):
        if not text:
            if default is None:
                raise ValueError('missing')
            return default
        try:
            return float(text.split()[0])
        except (ValueError, IndexError):
            raise ValueError('bad number: %s' % text)

    def repl(self):
        while not rospy.is_shutdown():
            try:
                raw = input_func('>>> ')
            except (EOFError, KeyboardInterrupt):
                print('')
                break
            parts = raw.strip().split()
            if not parts:
                self.move(self.step)
                continue
            cmd = parts[0].lower()
            if cmd in ('q', 'quit', 'exit'):
                break
            elif cmd in ('h', 'help', '?'):
                print(HELP_TEXT)
            elif cmd == 'p':
                self.print_status()
            elif cmd == 'r':
                self.cum = 0.0
                print('[标定] 累计里程已清零（车未移动）')
            elif cmd == 's':
                self.save_photo()
            elif cmd == 'f':
                try:
                    self.move(abs(self._parse_len(' '.join(parts[1:]), self.step)))
                except ValueError:
                    print('[标定] 距离格式不对，例：f 0.12')
            elif cmd == 'b':
                try:
                    self.move(-abs(self._parse_len(' '.join(parts[1:]), self.step)))
                except ValueError:
                    print('[标定] 距离格式不对，例：b 0.12')
            else:
                try:
                    self.move(float(cmd))
                except ValueError:
                    print('[标定] 无法识别：%s（输入 h 看帮助）' % raw.strip())

    # ---------------------------------------------------------------- 入口
    def run(self):
        print('=' * 68)
        print('[标定] 启动前进距离标定工具')
        print('[标定] 步长 %.3f m | 速度 %.3f m/s | odom %s | 相机 %s'
              % (self.step, self.speed, self.odom_topic, self.image_topic))
        print('[标定] 存图目录 %s' % self.out_dir)
        others = self.other_cmd_vel_publishers()
        if others:
            print('[标定] 警告：%s 上还有其它发布者 %s，可能抢速度指令，'
                  '建议先停掉 move_base / navi' % (self.cmd_topic, ', '.join(others)))
        if not self.wait_odom(5.0):
            print('[标定] 5 秒内没有 %s，请先启动底盘驱动' % self.odom_topic)
            return 1
        self.print_status()
        print(HELP_TEXT)
        self.repl()
        print('[标定] 结束')
        self.print_status()
        if self.cum > 0.02:
            print('[标定] 现场可不改文件，直接用命令行覆盖：')
            print('       roslaunch robot_slam multi_goal.launch startup_move_dist:=%.2f'
                  % self.cum)
        return 0

    def shutdown(self):
        try:
            self.publish_zero(3)
        except Exception:
            pass


if __name__ == '__main__':
    rospy.init_node('startup_move_calib', anonymous=True)
    calib = StartupMoveCalib()
    try:
        code = calib.run()
    finally:
        calib.shutdown()
    sys.exit(code)

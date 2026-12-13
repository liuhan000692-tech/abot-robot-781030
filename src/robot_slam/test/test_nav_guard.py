#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""离线异常测试：覆盖 TF 过期、里程计断流、未停稳、重复时间戳、位姿跳变、超预算。

不连 ROS Master、不启动任何节点，直接测纯逻辑：
  nav_guard.SettleChecker / tf_pose_age_ok / within_budget
  odom_ekf.compute_body_twist（import 时用 stub 顶掉 rospy 等依赖）

运行：
  cd src/robot_slam/test && python2 test_nav_guard.py
"""

import os
import sys
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'abot_base', 'abot_bringup', 'scripts'))


def _install_stubs():
    """odom_ekf 顶层 import 了 ROS 消息类型；测试只需要其中的纯函数，用最小桩顶掉"""
    def module(name, **attrs):
        m = types.ModuleType(name)
        for key, value in attrs.items():
            setattr(m, key, value)
        sys.modules[name] = m
        return m

    module('rospy',
           Publisher=lambda *a, **k: None, Subscriber=lambda *a, **k: None,
           Timer=lambda *a, **k: None, init_node=lambda *a, **k: None,
           wait_for_message=lambda *a, **k: None, get_param=lambda *a, **k: 0.0,
           loginfo=lambda *a, **k: None, logwarn=lambda *a, **k: None,
           spin=lambda *a, **k: None, get_time=lambda: 0.0,
           Time=lambda *a, **k: 0.0, Duration=lambda *a, **k: 0.0,
           ROSInterruptException=Exception)
    module('geometry_msgs')
    module('geometry_msgs.msg', PoseWithCovarianceStamped=object)
    module('nav_msgs')
    module('nav_msgs.msg', Odometry=object)
    module('std_msgs')
    module('std_msgs.msg', Bool=object)
    module('tf')
    module('tf.transformations', euler_from_quaternion=lambda q: (0.0, 0.0, 0.0))


_install_stubs()

import nav_guard  # noqa: E402
import odom_ekf  # noqa: E402


class TestTfAgeGate(unittest.TestCase):
    def test_fresh_tf_ok(self):
        self.assertTrue(nav_guard.tf_pose_age_ok(0.05, 0.30))

    def test_stale_tf_rejected(self):
        # 审查报告里的场景：TF 数据过期 9 秒仍被判到达
        self.assertFalse(nav_guard.tf_pose_age_ok(9.0, 0.30))

    def test_missing_tf_rejected(self):
        self.assertFalse(nav_guard.tf_pose_age_ok(None, 0.30))


class TestBudget(unittest.TestCase):
    def test_inside_budget(self):
        self.assertTrue(nav_guard.within_budget(deadline=10.0, now=9.90))
        self.assertTrue(nav_guard.within_budget(deadline=10.0, now=9.90, min_remain=0.05))

    def test_budget_exhausted(self):
        self.assertFalse(nav_guard.within_budget(deadline=10.0, now=10.0))
        self.assertFalse(nav_guard.within_budget(deadline=10.0, now=10.3))

    def test_min_remain_reserves_time(self):
        # 复核本身要花时间：剩余不足 0.5 s 时不允许再开始一轮
        self.assertFalse(nav_guard.within_budget(deadline=10.0, now=9.6, min_remain=0.5))


class TestSettleChecker(unittest.TestCase):
    def setUp(self):
        self.checker = nav_guard.SettleChecker(hold_sec=0.20, v_tol=0.02, w_tol=0.05,
                                               odom_max_age=0.20)

    def _feed(self, t0, samples):
        result = False
        for offset, twist in samples:
            result = self.checker.update(t0 + offset, twist, t0 + offset - 0.02, True, offset)
        return result

    def test_settled_after_hold(self):
        # 连续 0.25 s 零速：超过 0.20 s 阈值才算停稳
        self.assertFalse(self._feed(100.0, [(0.00, (0, 0, 0)), (0.10, (0, 0, 0))]))
        self.assertTrue(self._feed(100.0, [(0.25, (0, 0, 0))]))

    def test_still_moving_rejected(self):
        # 审查报告场景：车仍以 0.2 m/s 运动
        self.assertFalse(self._feed(100.0, [(0.00, (0.2, 0, 0)), (0.10, (0.2, 0, 0)),
                                            (0.40, (0.2, 0, 0))]))
        self.assertIn('仍在运动', self.checker.last_reason)

    def test_stale_odom_rejected(self):
        # 审查报告场景：使用 5 秒前的零速数据
        self.checker.reset()
        self.assertFalse(self.checker.update(105.0, (0, 0, 0), 100.0, True, 1))
        self.assertIn('过期', self.checker.last_reason)

    def test_frozen_stamp_rejected(self):
        # 缓存重发：/odom 还在收包但 header.stamp 不推进
        self.assertTrue(self._feed(100.0, [(0.00, (0, 0, 0)), (0.10, (0, 0, 0)),
                                           (0.25, (0, 0, 0))]))
        self.checker.reset()
        self.assertFalse(self.checker.update(100.0, (0, 0, 0), 99.98, True, 7))
        self.assertFalse(self.checker.update(100.1, (0, 0, 0), 100.08, True, 7))
        self.assertIn('未推进', self.checker.last_reason)

    def test_invalid_flag_rejected(self):
        # odom_ekf 判定断流
        self.assertFalse(self.checker.update(100.0, (0, 0, 0), 99.98, False, 1))
        self.assertIn('断流', self.checker.last_reason)

    def test_hold_restarts_after_motion(self):
        self.assertFalse(self._feed(100.0, [(0.00, (0, 0, 0)), (0.10, (0, 0, 0))]))
        # 中途动了一下：连续计时清零
        self.assertFalse(self._feed(100.0, [(0.15, (0.1, 0, 0))]))
        self.assertFalse(self._feed(100.0, [(0.20, (0, 0, 0))]))
        self.assertTrue(self._feed(100.0, [(0.45, (0, 0, 0))]))


class TestComputeBodyTwist(unittest.TestCase):
    def test_forward(self):
        status, vx, vy, wz = odom_ekf.compute_body_twist((0, 0, 0, 0.0), (0.02, 0, 0, 0.1))
        self.assertEqual(status, 'ok')
        self.assertAlmostEqual(vx, 0.2, places=6)
        self.assertAlmostEqual(vy, 0.0, places=6)
        self.assertAlmostEqual(wz, 0.0, places=6)

    def test_backward(self):
        status, vx, vy, wz = odom_ekf.compute_body_twist((0, 0, 0, 0.0), (-0.02, 0, 0, 0.1))
        self.assertEqual(status, 'ok')
        self.assertAlmostEqual(vx, -0.2, places=6)

    def test_strafe(self):
        status, vx, vy, wz = odom_ekf.compute_body_twist((0, 0, 0, 0.0), (0, 0.018, 0, 0.1))
        self.assertEqual(status, 'ok')
        self.assertAlmostEqual(vx, 0.0, places=6)
        self.assertAlmostEqual(vy, 0.18, places=6)

    def test_rotate(self):
        status, vx, vy, wz = odom_ekf.compute_body_twist((0, 0, 0, 0.0), (0, 0, 0.04, 0.1))
        self.assertEqual(status, 'ok')
        self.assertAlmostEqual(wz, 0.4, places=6)

    def test_repeat_timestamp_drops_frame(self):
        # 重复时间戳 + 位姿跳变：不能算出 -1.92 m/s 之类的异常速度
        status, vx, vy, wz = odom_ekf.compute_body_twist((0, 0, 0, 100.0), (1.0, 0, 0, 100.0))
        self.assertEqual(status, 'repeat')
        self.assertEqual((vx, vy, wz), (0.0, 0.0, 0.0))

    def test_pose_jump_dropped(self):
        # 0.1 s 跳 1 m = 10 m/s，超过物理上限：本帧不出速度
        status, vx, vy, wz = odom_ekf.compute_body_twist((0, 0, 0, 0.0), (1.0, 0, 0, 0.1))
        self.assertEqual(status, 'jump')
        self.assertEqual((vx, vy, wz), (0.0, 0.0, 0.0))

    def test_gap_rebuilds_baseline(self):
        # 断流 5 s 后恢复：重建基准，不能拿跨断流的位移算速度
        status, vx, vy, wz = odom_ekf.compute_body_twist((0, 0, 0, 0.0), (2.0, 0, 0, 5.0))
        self.assertEqual(status, 'gap')
        self.assertEqual((vx, vy, wz), (0.0, 0.0, 0.0))

    def test_first_frame_is_init(self):
        status, vx, vy, wz = odom_ekf.compute_body_twist(None, (0, 0, 0, 0.0))
        self.assertEqual(status, 'init')
        self.assertEqual((vx, vy, wz), (0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main(verbosity=2)

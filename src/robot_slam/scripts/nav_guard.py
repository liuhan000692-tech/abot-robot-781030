# -*- coding: utf-8 -*-
"""导航异常保护判定（纯标准库，可离线单测）。

把这些判定从 navi.py 里抽出来，是为了能在没有 ROS、没有实车的情况下跑单元测试：
上一版把「停稳」「定位时效」「预算」都写在 ROS 回调里，日志显示停稳=False 却照样
返回成功、TF 过期 9 s 也判到达——逻辑本身没有可测的边界。

三个判定：
  tf_pose_age_ok(age, max_age)   定位戳是否在允许年龄内
  within_budget(deadline, now)   是否还在航点时间预算内
  SettleChecker                  连续 hold_sec 秒「数据新鲜 + 速度低于阈值」才算停稳
"""

import math


def normalize_angle(angle):
    """把角度归一化到 [-pi, pi]"""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def tf_pose_age_ok(age, max_age):
    """定位戳是否可用：None（没有 TF）或超过 max_age 一律不可用"""
    if age is None:
        return False
    return 0.0 <= age <= float(max_age)


def within_budget(deadline, now, min_remain=0.0):
    """是否还在航点预算内；min_remain 用于「至少还要留够最后一次查询的时间」"""
    return (float(deadline) - float(now)) > float(min_remain)


class SettleChecker(object):
    """停稳确认状态机。

    判定条件（三者必须同时、且连续保持 hold_sec 秒）：
      1. 里程计有效性标志不为 False（odom_ekf 断流时置 False）；
      2. /odom 速度数据年龄 <= odom_max_age；header.stamp 持续推进（拒绝缓存重发）；
      3. 车体系 vx/vy/wz 都在阈值内。

    任何一次采样不满足都会把连续计时清零——中途抖一下就要重新攒满 hold_sec，
    避免「一帧零速 + 之前几帧在动」被当成停稳。
    """

    def __init__(self, hold_sec, v_tol=0.02, w_tol=0.05, odom_max_age=0.20):
        self.hold_sec = float(hold_sec)
        self.v_tol = float(v_tol)
        self.w_tol = float(w_tol)
        self.odom_max_age = float(odom_max_age)
        self.reset()

    def reset(self):
        self._t0 = None
        self._last_adv = None
        self._settled = False
        self._reason = '未开始'

    @property
    def settled(self):
        return self._settled

    @property
    def last_reason(self):
        return self._reason

    def fail(self, reason):
        """外部判定失败（如里程计健康检查不通过）：清零连续计时并记录原因"""
        self._t0 = None
        self._settled = False
        self._reason = reason
        return False

    def update(self, now, twist, twist_t, valid=None, stamp_advances=None):
        """喂一次采样，返回是否已连续停稳 hold_sec 秒"""
        if valid is False:
            return self.fail('里程计有效标志为 False（odom_ekf 判定断流）')
        if twist_t is None:
            return self.fail('没有 /odom 速度数据')
        age = float(now) - float(twist_t)
        if age > self.odom_max_age:
            return self.fail('里程计数据过期 %.2f s（上限 %.2f s）' % (age, self.odom_max_age))
        if stamp_advances is not None:
            if self._last_adv is not None and stamp_advances <= self._last_adv:
                return self.fail('里程计 header.stamp 未推进（疑似缓存重发）')
            self._last_adv = stamp_advances
        tx, ty, tw = twist
        if abs(tx) > self.v_tol or abs(ty) > self.v_tol or abs(tw) > self.w_tol:
            return self.fail('仍在运动 vx=%.3f vy=%.3f wz=%.3f（阈值 %.2f/%.2f）' % (
                tx, ty, tw, self.v_tol, self.w_tol))
        if self._t0 is None:
            self._t0 = float(now)
        held = float(now) - self._t0
        if held >= self.hold_sec:
            self._settled = True
            self._reason = '连续 %.2f s 低速，已停稳' % held
        else:
            self._reason = '低速只保持 %.2f s（需 %.2f s）' % (held, self.hold_sec)
        return self._settled

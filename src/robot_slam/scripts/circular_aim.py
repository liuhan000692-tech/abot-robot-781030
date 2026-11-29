#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""圆周对准估计器：把「AR 码绕圈」和「车体朝向误差」分离。

问题背景
========
旋转靶上的 AR 码不是装在旋转轴上，而是偏心固定，靶一转，码就在相机坐标系
里绕轴画圆（实测半径约 0.10 m、周期约 14 s）。逐帧读到的 dx 等于

    dx(此刻) = 车体朝向误差 e  +  r * sin(圆周相位)

直接拿 dx 做闭环，等于去追一个正在转的点：偏差在 +-r 之间来回跳，开火判据
永远凑不满（实测第二靶花了 18 s 才凑巧打出去）。本模块把一窗样本拟合成圆，
取圆心（= 旋转轴 = 真正的靶心）作为对准基准。

数据格式与维度
==============
每个观测是一帧 AR 码检测结果，全部为标量（SI 单位）：

    dx    float  米    码在相机坐标系中的横向偏差，正值 = 码在车体右侧
    dy    float  米    码的纵向/竖直偏差；只用于恢复圆周相位，不参与 yaw 解算
    dist  float  米    码到相机的距离，必须 > 0；用于把横向偏差换算成角度
    yaw   float  弧度  /odom 航向（可选）。给出时会把该样本旋转回采样起点的
                       车体坐标系，抵消采样期间车体自转带来的横向位移
    stamp float  秒    采样时刻（可选，缺省按上一帧 +0.05 递增）

圆周定义
========
    平面      : (dx, dy) 横向-纵向平面
    圆心      : (center_dx, center_dy)，即对准基准
    相位 θ    : atan2(dy - center_dy, dx - center_dx)，取值范围 [-π, π)
    周期长度  : 2π 弧度（一圈）
    覆盖度 cov: 1 - 最大相位空隙 / 2π，取值 [0, 1]，=1 表示已绕满一圈
    圆周均值  : 圆心（笛卡尔平均，整圈时无偏）；相位用圆周统计求
                θ̄ = atan2(Σw·sinθ, Σw·cosθ)，w 取各点到圆心的半径
                （sin/cos 累加 + atan2 天然跨 ±π 连续，不存在线性平均的跳变）
    精度说明  : 笛卡尔均值只在「刚好覆盖整数圈」时严格无偏；不足一圈时圆心
                会偏向已采到的弧段，偏差量级约 0.1×半径（半径 0.10 m -> 约 1 cm），
                所以 trusted 要求覆盖率 cov >= min_coverage（默认 0.6）。

对准判定
========
    1. r >= min_radius 且 r <= max_radius 且 cov >= 0.30 且 progress >= 0.6
       -> rotating=True：认定码真的在绕圈，圆心可用于对准；
          且 (cov >= min_coverage 或 已等待 >= max_wait)
          -> trusted=True：圆心足够可信，允许开火。
    2. r < min_radius（静止的码，例如平移的移动靶）或拟合发散
       -> rotating=False：返回 valid=True 但没有圆心，调用方退回逐帧瞬时值，
          行为与改造前完全一致。
    3. 样本不足 3 个 -> valid=False。

    注：圆心按覆盖度择优——已绕成闭环（cov >= min_coverage）用笛卡尔均值，
        它整圈无偏且对椭圆轨道同样成立；只有弧段时才用圆拟合，因为弧段上
        均值会偏向弧内。rms 只作诊断量，不作硬门限（实测轨道是椭圆，
        长短轴约 0.075 / 0.10 m，残差偏大但圆心依然可用，卡残差会误杀）。
        progress 是相位推进的单调性（相邻样本同向占比），用来把「真的在转」
        和「噪声乱跳」分开，比残差可靠。

输出形式
========
estimate(now) 返回 dict：
    valid       bool    是否给出可用圆心
    rotating    bool    是否判定为圆周运动
    trusted     bool    圆心是否可信到可以开火（仅 rotating=True 时有意义）
    n           int     参与拟合的样本数
    center_dx   float   圆心横向（已换算回「当前帧」车体坐标系，米）
    center_dy   float   圆心纵向（米）
    radius      float   圆半径（米）
    rms         float   圆拟合残差（米）
    phase_mean  float   圆周平均相位（弧度，[-π, π)）
    resultant   float   相位集中度 R ∈ [0,1]，越小说明相位越分散
    coverage    float   相位覆盖度 ∈ [0,1]
    progress    float   相位推进单调性 ∈ [0,1]（1=一直朝同一方向转）
    dist_mean   float   窗口内平均距离（米）
    aim_deg     float   对准基准的方位角（度，正值=码心在右）
    age         float   距最新样本的时间（秒）
    wait        float   本次采样已持续的时间（秒）

aligned(now) 返回逐样本列表（每个元素一个 dict）：
    dx / dy            float  旋转到采样起点坐标系后的样本坐标
    phase              float  该样本的圆周相位
    phase_unwrapped    float  展开后的连续相位（消除 ±2π 跳变）
    dev_rad            float  与圆周均值的相位偏差，已 wrap 到 [-π, π)
    dev_lat_m          float  相对圆心的横向偏差（米，正值=偏右）
    aligned_dx         float  对准后的横向位置（= 圆心横向，所有样本相同）
"""

from __future__ import division

import math

TAU = 2.0 * math.pi


# ---------------------------------------------------------------- 圆周基础运算
def wrap_pi(angle):
    """把角度归一化到 [-π, π)，保证跨零点连续"""
    a = math.fmod(float(angle) + math.pi, TAU)
    if a < 0.0:
        a += TAU
    return a - math.pi


def unwrap(seq):
    """把一串相位展开成连续序列：相邻差始终取 [-π, π) 内的最短弧"""
    out = []
    last = None
    for a in seq:
        if last is None:
            out.append(a)
            last = a
            continue
        last = last + wrap_pi(a - last)
        out.append(last)
    return out


def circular_mean(phases, weights=None):
    """圆周平均 -> (平均相位, 集中度 R)

    用 sin/cos 分量累加再 atan2，避免对角度做线性平均时在 ±π 处跳变。
    R = |Σw·e^{iθ}| / Σw，0 表示相位完全分散（均值无意义），1 表示完全一致。
    """
    n = len(phases)
    if n == 0:
        return (None, 0.0)
    if weights is None:
        weights = [1.0] * n
    s = c = w = 0.0
    for a, wt in zip(phases, weights):
        s += wt * math.sin(a)
        c += wt * math.cos(a)
        w += wt
    if w <= 0.0:
        return (None, 0.0)
    return (math.atan2(s, c), math.hypot(s, c) / w)


def phase_coverage(phases):
    """相位覆盖度：1 - 最大空隙/2π。绕满一圈为 1，全挤在一起接近 0"""
    n = len(phases)
    if n < 2:
        return 0.0
    ordered = sorted(wrap_pi(a) for a in phases)
    gap = ordered[0] + TAU - ordered[-1]      # 首尾之间的跨越 0 点那段空隙
    for i in range(1, n):
        d = ordered[i] - ordered[i - 1]
        if d > gap:
            gap = d
    cov = 1.0 - gap / TAU
    if cov < 0.0:
        cov = 0.0
    if cov > 1.0:
        cov = 1.0
    return cov


def phase_progress(phases, deadband=0.05):
    """相位推进单调性：按采样顺序相邻相位同向推进的比例，取值 [0, 1]

    真在旋转的靶相位会一直朝同一个方向走（|值| 接近 1）；
    噪声乱跳的码相位正负各半（|值| 接近 0）。步长小于 deadband 的视为静止不计票。
    """
    n = len(phases)
    if n < 3:
        return 0.0
    s = 0
    cnt = 0
    for i in range(1, n):
        d = wrap_pi(phases[i] - phases[i - 1])
        if abs(d) < deadband:
            continue
        s += 1 if d > 0 else -1
        cnt += 1
    if cnt < 2:
        return 0.0
    return abs(s) / float(cnt)


def fit_circle(points):
    """Kåsa 代数圆拟合 -> (cx, cy, r, rms, ok)

    points: [(x, y), ...]，至少 3 个点。解 x²+y² = D·x + E·y + F 的法方程。
    不满一圈的弧段也能定位圆心（笛卡尔均值在弧段上会偏移），
    但弧段太短（近似共线）时矩阵退化，这里用行列式下限判为失败。
    """
    n = len(points)
    if n < 3:
        return (0.0, 0.0, 0.0, 0.0, False)

    sx = sy = sxx = syy = sxy = 0.0
    sxz = syz = sz = 0.0
    for (x, y) in points:
        z = x * x + y * y
        sx += x
        sy += y
        sz += z
        sxx += x * x
        syy += y * y
        sxy += x * y
        sxz += x * z
        syz += y * z

    a11, a12, a13 = sxx, sxy, sx
    a21, a22, a23 = sxy, syy, sy
    a31, a32, a33 = sx, sy, float(n)

    det = (a11 * (a22 * a33 - a23 * a32)
           - a12 * (a21 * a33 - a23 * a31)
           + a13 * (a21 * a32 - a22 * a31))
    scale = max(abs(a11 * a22 * a33), 1e-12)
    if abs(det) < 1e-9 * scale:
        return (0.0, 0.0, 0.0, 0.0, False)

    b1, b2, b3 = sxz, syz, sz
    det_d = (b1 * (a22 * a33 - a23 * a32)
             - a12 * (b2 * a33 - a23 * b3)
             + a13 * (b2 * a32 - a22 * b3))
    det_e = (a11 * (b2 * a33 - a23 * b3)
             - b1 * (a21 * a33 - a23 * a31)
             + a13 * (a21 * b3 - b2 * a31))
    det_f = (a11 * (a22 * b3 - b2 * a32)
             - a12 * (a21 * b3 - b2 * a31)
             + b1 * (a21 * a32 - a22 * a31))

    d = det_d / det
    e = det_e / det
    f = det_f / det
    cx = d / 2.0
    cy = e / 2.0
    r2 = f + cx * cx + cy * cy
    if r2 <= 0.0 or not (r2 == r2):
        return (0.0, 0.0, 0.0, 0.0, False)
    r = math.sqrt(r2)

    acc = 0.0
    for (x, y) in points:
        dr = math.hypot(x - cx, y - cy) - r
        acc += dr * dr
    return (cx, cy, r, math.sqrt(acc / n), True)


def _solve3(m, b):
    """3x3 线性方程组（Cramer），退化时返回 None"""
    a11, a12, a13 = m[0]
    a21, a22, a23 = m[1]
    a31, a32, a33 = m[2]
    det = (a11 * (a22 * a33 - a23 * a32)
           - a12 * (a21 * a33 - a23 * a31)
           + a13 * (a21 * a32 - a22 * a31))
    scale = max(abs(a11 * a22 * a33), 1e-12)
    if abs(det) < 1e-9 * scale:
        return None
    b1, b2, b3 = b
    d1 = (b1 * (a22 * a33 - a23 * a32)
          - a12 * (b2 * a33 - a23 * b3)
          + a13 * (b2 * a32 - a22 * b3))
    d2 = (a11 * (b2 * a33 - a23 * b3)
          - b1 * (a21 * a33 - a23 * a31)
          + a13 * (a21 * b3 - b2 * a31))
    d3 = (a11 * (a22 * b3 - b2 * a32)
          - a12 * (a21 * b3 - b2 * a31)
          + b1 * (a21 * a32 - a22 * a31))
    return (d1 / det, d2 / det, d3 / det)


def fit_ellipse_center(points, iterations=10):
    """迭代傅里叶（椭圆）拟合求圆心 -> (cx, cy, r, rms, ok)

    模型（任意椭圆都能这样写，不要求长短轴水平）：
        dx = cx + B·cosθ + C·sinθ
        dy = cy + D·cosθ + E·sinθ
    其中 θ 取各点相对当前圆心的方位角，(cx, cy) 即模型常数项。

    为什么不用笛卡尔均值：均值只有在采样刚好覆盖整数圈时才无偏。实测旋转靶
    周期约 14 s，而窗口只有 8 s，弧段长约 0.6 圈，此时均值会沿弧段角平分线
    偏出 0.5·r（半径 0.1 m -> 5 cm），而且随窗口滑动方向左右摆——这正是
    第二靶「明明对准了却擦边」的来源。傅里叶拟合对弧段无偏。
    """
    n = len(points)
    if n < 4:
        return (0.0, 0.0, 0.0, 0.0, False)

    cx = sum(p[0] for p in points) / n
    cy = sum(p[1] for p in points) / n
    solx = soly = None
    for _ in range(int(iterations)):
        s11 = s12 = s13 = s22 = s23 = s33 = 0.0
        bx1 = bx2 = bx3 = 0.0
        by1 = by2 = by3 = 0.0
        for (x, y) in points:
            th = math.atan2(y - cy, x - cx)
            c = math.cos(th)
            s = math.sin(th)
            s11 += 1.0
            s12 += c
            s13 += s
            s22 += c * c
            s23 += c * s
            s33 += s * s
            bx1 += x
            bx2 += x * c
            bx3 += x * s
            by1 += y
            by2 += y * c
            by3 += y * s
        m = ((s11, s12, s13), (s12, s22, s23), (s13, s23, s33))
        solx = _solve3(m, (bx1, bx2, bx3))
        soly = _solve3(m, (by1, by2, by3))
        if solx is None or soly is None:
            return (0.0, 0.0, 0.0, 0.0, False)
        ncx, ncy = solx[0], soly[0]
        step = math.hypot(ncx - cx, ncy - cy)
        cx, cy = ncx, ncy
        if step < 1e-5:
            break

    rsum = 0.0
    for (x, y) in points:
        rsum += math.hypot(x - cx, y - cy)
    r = rsum / n
    # rms 用「模型在该相位的位置」与实测位置的残差，比残圆残差更能反映拟合质量
    acc = 0.0
    for (x, y) in points:
        th = math.atan2(y - cy, x - cx)
        mx = cx + solx[1] * math.cos(th) + solx[2] * math.sin(th)
        my = cy + soly[1] * math.cos(th) + soly[2] * math.sin(th)
        acc += (x - mx) * (x - mx) + (y - my) * (y - my)
    rms = math.sqrt(acc / n)
    return (cx, cy, r, rms, True)


# ---------------------------------------------------------------- 估计器
class CircularAimEstimator(object):
    """滑动窗口内的圆周对准估计器（无 ROS 依赖，可在 Python 2 / 3 下运行）"""

    def __init__(self, window=8.0, max_samples=600, min_samples=6,
                 min_radius=0.03, max_radius=0.60, max_rms=0.06,
                 min_coverage=0.6, min_rotating_coverage=0.30, min_progress=0.6,
                 max_wait=14.0, max_age=1.2, max_yaw_span=1.9):
        self.window = float(window)
        self.max_samples = int(max_samples)
        self.min_samples = int(min_samples)
        self.min_radius = float(min_radius)
        self.max_radius = float(max_radius)
        self.max_rms = float(max_rms)          # 仅诊断用
        self.min_coverage = float(min_coverage)
        self.min_rotating_coverage = float(min_rotating_coverage)
        self.min_progress = float(min_progress)
        self.max_wait = float(max_wait)
        self.max_age = float(max_age)
        self.max_yaw_span = float(max_yaw_span)
        self.clear()

    def clear(self):
        self._raw = []
        self._t0 = None
        self._t_last = None
        self._session_start = None

    def __len__(self):
        return len(self._raw)

    # ------------------------------------------------------------ 采样
    def add(self, dx, dy, dist, yaw=None, stamp=None):
        """追加一帧观测；数据明显不合理时丢弃并返回 False"""
        try:
            dx = float(dx)
            dy = float(dy)
            dist = float(dist)
        except (TypeError, ValueError):
            return False
        if not (0.05 < dist < 20.0):
            return False
        if abs(dx) > 2.0 or abs(dy) > 2.0:
            return False
        if yaw is not None:
            try:
                yaw = float(yaw)
            except (TypeError, ValueError):
                yaw = None

        if stamp is None:
            stamp = (self._t_last + 0.05) if self._t_last is not None else 0.0
        stamp = float(stamp)
        if self._t_last is not None and stamp < self._t_last:
            stamp = self._t_last          # 时间回退时钳住，避免窗口错乱
        # 采样出现 >1 s 断档说明目标丢过，wait 从断档后重新计（避免「久等」被滥用）
        if self._t_last is None or (stamp - self._t_last) > 1.0 or self._session_start is None:
            self._session_start = stamp
        if self._t0 is None:
            self._t0 = stamp
        self._t_last = stamp

        self._raw.append((dx, dy, dist, yaw, stamp))
        self._trim(stamp, yaw)
        return True

    def _trim(self, now, yaw_last):
        keep = []
        for s in self._raw:
            if now - s[4] > self.window:
                continue
            # 采样期间车体转太多时，yaw 补偿会因为 ±π 折叠而失效，直接丢弃旧样本
            if yaw_last is not None and s[3] is not None:
                if abs(wrap_pi(s[3] - yaw_last)) > self.max_yaw_span:
                    continue
            keep.append(s)
        if len(keep) > self.max_samples:
            keep = keep[-self.max_samples:]
        self._raw = keep

    # ------------------------------------------------------------ 坐标归一
    def _points(self):
        """把所有样本换算到「采样起点」车体坐标系

        车体逆时针转过 Δ 后，码在体坐标里的方位角会增大 Δ（向右移），
        所以还原到起点坐标系要减掉 Δ：
            b_ref = atan2(dx, fwd) - Δ,  Δ = wrap(yaw - yaw_ref)
        其中 fwd = sqrt(dist² - dx² - dy²) 是水平前向分量（不能用 3D 距离
        直接当邻边，横向偏大会把方位角算小）。绕 z 旋转不改变横向半径
        rho = sqrt(dx² + fwd²)，也不影响竖直 dy，所以
            dx_ref = rho · sin(b_ref),  dy_ref = dy
        """
        if not self._raw:
            return ([], None, None, 0.0, 0.0, 0.0)
        yaw_ref = self._raw[0][3]
        pts = []
        dsum = rsum = fsum = 0.0
        cnt = 0
        for (dx, dy, dist, yaw, _stamp) in self._raw:
            fwd2 = dist * dist - dx * dx - dy * dy
            if fwd2 <= 1e-6:
                continue                      # 码几乎贴在相机侧面，几何退化
            fwd = math.sqrt(fwd2)
            rho = math.sqrt(dx * dx + fwd * fwd)
            b = math.atan2(dx, fwd)
            if yaw is not None and yaw_ref is not None:
                b = b - wrap_pi(yaw - yaw_ref)
            pts.append((rho * math.sin(b), dy))
            dsum += dist
            rsum += rho
            fsum += fwd
            cnt += 1
        if cnt == 0:
            return ([], yaw_ref, self._raw[-1][3], 0.0, 0.0, 0.0)
        return (pts, yaw_ref, self._raw[-1][3],
                dsum / cnt, rsum / cnt, fsum / cnt)

    # ------------------------------------------------------------ 估计
    def estimate(self, now=None):
        out = {'valid': False, 'rotating': False, 'trusted': False,
               'n': len(self._raw), 'center_dx': None, 'center_dy': None,
               'radius': 0.0, 'rms': 0.0, 'phase_mean': None, 'resultant': 0.0,
               'coverage': 0.0, 'progress': 0.0, 'dist_mean': 0.0, 'aim_deg': 0.0,
               'age': 0.0, 'wait': 0.0}
        if self._t_last is not None:
            base = self._session_start if self._session_start is not None else self._t_last
            out['wait'] = self._t_last - base
            if now is not None:
                out['age'] = float(now) - self._t_last
                if out['age'] > self.max_age:
                    return out      # 码已经看不见了，旧圆心不能再用

        pts, yaw_ref, yaw_last, dist_mean, rho_mean, fwd_mean = self._points()
        n = len(pts)
        if n < 3:
            return out

        out['dist_mean'] = dist_mean

        # 圆心首选：迭代傅里叶（椭圆）拟合。对不满一圈的弧段无偏，
        # 而笛卡尔均值在 0.6 圈弧段上会偏出 0.5·r（实测约 5 cm，靶擦边就是这么来的）。
        cx, cy, r, rms, ok = fit_ellipse_center(pts)
        if ok and self.min_radius <= r <= self.max_radius:
            center_src = 'ellipse'
        else:
            # 拟合退化（静止码 / 直线平移 / 相位挤在一起）时才用笛卡尔均值；
            # 这两种情况本来也判不出 rotating，均值只作诊断输出。
            center_src = 'centroid'
            cx = sum(p[0] for p in pts) / n
            cy = sum(p[1] for p in pts) / n
            r = sum(math.hypot(p[0] - cx, p[1] - cy) for p in pts) / n
            rms = 0.0

        phases = [math.atan2(p[1] - cy, p[0] - cx) for p in pts]
        radii = [math.hypot(p[0] - cx, p[1] - cy) for p in pts]
        phm, res = circular_mean(phases, radii)
        cov = phase_coverage(phases)
        prog = phase_progress(phases)

        out['valid'] = True
        out['radius'] = r
        out['rms'] = rms
        out['phase_mean'] = phm
        out['resultant'] = res
        out['coverage'] = cov
        out['progress'] = prog
        out['center_dy'] = cy
        out['center_src'] = center_src
        out['_center_ref'] = (cx, cy)

        # 圆心从「采样起点坐标系」换算回「当前帧坐标系」
        delta = 0.0
        if yaw_ref is not None and yaw_last is not None:
            delta = wrap_pi(yaw_last - yaw_ref)
        b_ref = math.atan2(cx, fwd_mean) if fwd_mean > 0.0 else 0.0
        out['center_dx'] = rho_mean * math.sin(b_ref + delta)
        out['aim_deg'] = math.degrees(math.atan2(out['center_dx'], max(fwd_mean, 0.15)))

        out['rotating'] = bool(self.min_radius <= r <= self.max_radius
                               and cov >= self.min_rotating_coverage
                               and prog >= self.min_progress)
        out['trusted'] = bool(out['rotating']
                              and n >= self.min_samples
                              and (cov >= self.min_coverage or out['wait'] >= self.max_wait))
        return out

    # ------------------------------------------------------------ 逐样本偏差
    def aligned(self, now=None):
        """输出窗口内每个样本的相位、与圆周均值的偏差（rad 与 m）和对准位置"""
        est = self.estimate(now)
        if not est['valid']:
            return []
        pts, _yaw_ref, _yaw_last, dist_mean, _rho, _fwd = self._points()
        cx, cy = est['_center_ref']
        phm = est['phase_mean']
        phases = [math.atan2(p[1] - cy, p[0] - cx) for p in pts]
        cont = unwrap(phases)
        if phm is None:
            phm = 0.0
        out = []
        for i, p in enumerate(pts):
            out.append({'dx': p[0],
                        'dy': p[1],
                        'dist': dist_mean,
                        'phase': phases[i],
                        'phase_unwrapped': cont[i],
                        'dev_rad': wrap_pi(phases[i] - phm),
                        'dev_lat_m': p[0] - cx,
                        'aligned_dx': est['center_dx']})
        return out


if __name__ == '__main__':
    # 自检：合成一圈带噪声的圆周，验证圆心、相位均值与跨 ±π 的连续性
    est = CircularAimEstimator(window=99.0, min_coverage=0.5)
    truth_cx, truth_cy, truth_r = 0.02, -0.30, 0.10
    fwd = 2.60
    n = 40
    for i in range(n):
        th = -math.pi + TAU * i / n
        px = truth_cx + truth_r * math.cos(th) + 0.003 * math.cos(7 * th)
        py = truth_cy + truth_r * math.sin(th) + 0.003 * math.sin(5 * th)
        # dist 必须是三分量模长，否则 atan2 的邻边不等于真实前向距离
        est.add(px, py, math.sqrt(px * px + py * py + fwd * fwd), stamp=i * 0.2)
    r = est.estimate()
    print('n=%d valid=%s rotating=%s trusted=%s' % (r['n'], r['valid'], r['rotating'], r['trusted']))
    print('center_dx=%+.4f (真值 %+.4f)  radius=%.4f (真值 %.4f)  rms=%.4f' % (
        r['center_dx'], truth_cx, r['radius'], truth_r, r['rms']))
    print('coverage=%.3f resultant=%.3f aim_deg=%+.3f' % (
        r['coverage'], r['resultant'], r['aim_deg']))
    rows = est.aligned()
    cont_ok = all(abs(rows[i]['phase_unwrapped'] - rows[i - 1]['phase_unwrapped']) < 0.5
                  for i in range(1, len(rows)))
    wrap_ok = all(abs(rows[i]['dev_rad']) <= math.pi for i in range(len(rows)))
    print('phase_unwrapped 连续: %s   dev_rad 落在 [-π,π): %s' % (
        'OK' if cont_ok else 'FAIL', 'OK' if wrap_ok else 'FAIL'))

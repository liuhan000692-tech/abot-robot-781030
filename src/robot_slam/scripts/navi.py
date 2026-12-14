#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# 本文件由 navi.pyc 反编译恢复（2026-10-30），逻辑与字节码逐函数比对一致；
# 行注释在反编译中丢失，docstring 完整保留。
# Decompiled from: Python 3.9.20 uncompyle6 3.9.3, Embedded file name: navi.py
# Compiled at: 2026-10-30 16:07:35
import rospy, math, actionlib, serial, time, sys
from std_msgs.msg import String
serialPort = '/dev/shoot'   # 默认炮串口，可用 ~shoot_port 覆盖
baudRate = 9600
# 炮机构指令帧（8 字节定长，末字节为校验和）：0x12=开炮，0x11=上膛/复位
FIRE_CMD_SHOOT = '\x55\x01\x12\x00\x00\x00\x01\x69'
FIRE_CMD_RELOAD = '\x55\x01\x11\x00\x00\x00\x01\x68'
# 炮串口在 rospy.init_node 之后由 open_gun_serial() 打开。
# None = 「无炮调试模式」：开炮/上膛只记录日志、不发送，台架调导航时不会因炮口没插而整局退出。
ser = None


def open_gun_serial(port=None, baud=None):
    """打开炮串口；失败返回 None（不结束进程），原因写 stderr 与 /rosout。

    原先在 import 阶段直接 sys.exit(2)，导致炮口没插时连导航都跑不起来；
    现在是否致命由调用方按 ~shoot_require 决定。
    """
    global ser
    port = port or serialPort
    baud = int(baud or baudRate)
    try:
        ser = serial.Serial(port=port, baudrate=baud, parity='N', bytesize=8, stopbits=1)
        return ser
    except (serial.SerialException, OSError) as exc:
        ser = None
        msg = ('[炮串口] 打开 %s 失败（%d 8N1）：%s；请确认设备存在、当前用户在 dialout 组、'
               '且没有其它节点占用（ls -l %s）' % (port, baud, exc, port))
        sys.stderr.write(msg + '\n')
        try:
            rospy.logerr(msg)
        except Exception:
            pass
        return None
from actionlib_msgs.msg import *
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf_conversions import transformations
try:
    import tf2_ros
except ImportError:
    # 老环境没有 tf2_ros 时不至于整个节点起不来：到点复核会退化成保守失败
    tf2_ros = None
from math import pi
from std_msgs.msg import String
from std_msgs.msg import String, Int32, Bool
from ar_track_alvar_msgs.msg import AlvarMarkers
from ar_track_alvar_msgs.msg import AlvarMarker
from geometry_msgs.msg import Twist
from geometry_msgs.msg import Point
import sys
reload(sys)
sys.setdefaultencoding('utf-8')
import os, json, threading, subprocess
try:
    from circular_aim import CircularAimEstimator
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from circular_aim import CircularAimEstimator
try:
    from nav_guard import SettleChecker, tf_pose_age_ok, within_budget
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from nav_guard import SettleChecker, tf_pose_age_ok, within_budget

id = 255
flog0 = 255
flog1 = 255
flog2 = 255
flog3 = 255
flog4 = 255
count = 0
time = 0
sound_control = 0
move_flog = 0
Yaw_th = 0.2
Min_y = -0.4
Max_y = -0.02
Yaw_th1 = 0.03
ar_flog = 255
case = 255
case1 = 255
case2 = 255
case3 = 255
target_id1 = 255
target_id2 = 255
TIMEOUT = 20.0
# 单靶超时兜底（秒）：任何一靶卡住都要在裁判「20 s 无状态变化」红线之前主动放弃，
# 否则一旦被判停，后续到达分、打靶分、终点分全部归零；主动放弃只丢当前这一靶。
TARGET_TIMEOUT_SEC = 16.0
# 卡死判定（goto 内）：move_base 迟迟不判到达、位置误差也长时间不再收小时主动放弃本段。
# 实测卡死形态：车停在距目标 9 cm 处（> xy_goal_tolerance 0.04），DWA 只输出
# wz=±0.2 原地来回摆，底盘实际几乎不动，move_base 一直 ACTIVE，白等满 60 s 预算。
# 10 s 内误差收小不到 2 cm 就认定卡死；误差已经小于 6 cm 时不算卡死，
# 那是正常的「最后几厘米 + 摆正航向」阶段，交给航点预算兜底。
NAV_STALL_SEC = 10.0
NAV_STALL_PROGRESS_M = 0.02
NAV_STALL_MIN_DIST = 0.06
# 近距离软到达：DWA 容差是 0.10/0.15，但大静摩擦底盘在末端可能收不进去，
# move_base 会一直 ACTIVE 不返回，最后被 NAV_STALL_SEC 判失败。
# 误差已进软容差且车实际停稳 SOFT_ARRIVE_SETTLE 秒，就主动认到达、直接进后续流程。
# 普通打靶点/终点用 0.18/0.20；通道点（strict=True）改用 corridor_arrive_xy/yaw
# 收紧，绝不用 0.18 m 放行通道——通道净空只有 0.15 m。
SOFT_ARRIVE_XY = 0.18
SOFT_ARRIVE_YAW = 0.20
SOFT_ARRIVE_SETTLE = 2.5
# 「已停住」判据：/odom 三轴速度同时低于阈值，且数据新鲜
SOFT_STOP_VX = 0.02
SOFT_STOP_WZ = 0.05
start_case0 = None
start_case1 = None
start_case2 = None
VISION_ONLY = True
VLM_TOPIC = '/usb_cam/image_raw'
VLM_TIMEOUT = 20.0
VLM_PYTHON = os.environ.get('VLM_PYTHON', 'python3')
VLM_MODEL = os.environ.get('ARK_MODEL', '')
VLM_SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'abot_vlm', 'scripts', 'identify_service.py')
VLM_RESULT_FILE = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'abot_vlm', 'temp', 'identify_result.json'))
# 常驻识别节点（identify_service.py）提供的同步服务，只此一个名字，不注册别名
VLM_SERVICE = 'scene_detection'
VLM_SERVICE_WAIT = 1.5
# 与 identify_service.py 的 SRV_TAG_* 一一对应：
#   NOCALL|    常驻节点没有真正调用模型（无图 / 帧过期 / 写图失败），回退 --once 不会重烧模型；
#   MODELCALL| 已经调过模型但失败，禁止再跑一次。
VLM_TAG_NOCALL = 'NOCALL|'
VLM_TAG_MODEL = 'MODELCALL|'
NAV_ONLY = False
AUTO_FLOW = True
# 识别失败兜底编号：没识别到目标时用这两个固定编号继续整局。
# 为什么不再 sys.exit(1)：原来只要识别失败一次，整局立刻结束，
# 到达分/打靶分/终点分全部归零；兜底后至少还能继续走点位、打靶，
# 编号对不上时只丢该靶的分，不牵连后面的分。
# 注意：数值必须与现场靶面 ID 一致，改这里等于改「盲打」的目标，
# 发现识别总是失败要先查识别链路，不要把兜底当常规路径。
# 现场可用 ~vision_default_rotate_id / ~vision_default_move_id 覆盖。
VISION_DEFAULT_ROTATE_ID = 2
VISION_DEFAULT_MOVE_ID = 8
STARTUP_ROTATE_BEFORE_VISION = True
STARTUP_ROTATE_ANGLE = 90.0
# 原地旋转最大角速度（rad/s）：原 0.5，实测 90° 要 9~10 s（底盘实际只跑到指令的
# 40%~50%），按需求提高 30% 到 0.65。启动旋转与离靶旋转共用此默认值，
# 现场可用 ~startup_rotate_speed / ~transition_rotate_speed 单独覆盖。
STARTUP_ROTATE_MAX_SPEED = 0.65
STARTUP_ROTATE_MIN_SPEED = 0.05
STARTUP_ROTATE_TOL_DEG = 1.5
STARTUP_ROTATE_TIMEOUT = 12.0
STARTUP_ROTATE_RETRIES = 2
STARTUP_SETTLE_TIME = 1.0
STARTUP_STABLE_WINDOW = 0.4
STARTUP_STABLE_DELTA_DEG = 0.5
# 启动行为（识别前）：先向前直线行走 30 cm，再原地旋转 90°，再后退 20 cm，最后开始图片识别。
# 前进/后退都用 /odom 位移闭环（复用 move_by_odom），不改变后续打靶流程。
STARTUP_MOVE_DIST_M = 0.30   # 启动向前直线行走距离（米），可用 ~startup_move_dist 覆盖
STARTUP_MOVE_SPEED = 0.15    # 启动前进速度（m/s，车体系 +x 为向前），可用 ~startup_move_speed 覆盖
# 旋转之后的后退距离：后退沿「旋转后的车头反方向」，目的是把题卡整体拉进画面
STARTUP_BACK_DIST_M = 0.20   # 启动后退距离（米），可用 ~startup_back_dist 覆盖（填 0 即不后退）
STARTUP_BACK_SPEED = 0.15    # 启动后退速度（m/s），可用 ~startup_back_speed 覆盖
# 斜线合并：上面「前进 d1 → 原地转 90° → 后退 d2」三段要停车、转向、再起步（实测多花 2~3 s）。
# 前进与后退在车体系里互相垂直，麦轮可横移，两段能合成一段斜向平移：
#   车体系方向 = 前进 d1 + 后退 d2·(cos(rot+180), sin(rot+180))，
# 终点位姿与三段式完全一致，顺序变成「斜线平移 → 原地旋转」。
# 现场想退回三段式：~startup_diag_merge:=false（后退距离仍由 ~startup_back_dist 决定）。
STARTUP_DIAG_MERGE = True
# 走不满目标距离时的处置门限：只有「几乎没动」才终止整个流程；
# 差几厘米继续旋转+识图（相机视野能覆盖），打滑 1~2 cm 不该让整局报废
STARTUP_MOVE_MIN_M = 0.05
# 语音话术（按赛前公布的统一内容改 launch 参数即可，不必改源码）。
# 播报期间车体必须静止，所以等待上限要略大于 tts_subscribe 的硬超时（默认 10 s），
# 否则一旦网络卡顿，就可能出现「车已开动、喇叭才响」而丢语音分。
SPEECH_START = '比赛开始'
SPEECH_TARGET_FMT = '旋转靶为 %d 号，移动靶为 %d 号'
SPEECH_TARGET_MARKER = '旋转靶为'
SPEECH_END = '任务完成'
SPEECH_WAIT_SEC = 11.0
STARTUP_PHASE_BOOT = 'BOOT'
STARTUP_PHASE_ROTATING = 'ROTATING'
STARTUP_PHASE_ROTATED = 'ROTATED'
STARTUP_PHASE_BACKING = 'BACKING'
STARTUP_PHASE_RECOGNIZING = 'RECOGNIZING'
STARTUP_PHASE_DONE = 'DONE'
FIND_AIM_CENTER_PX = 315.0
FIND_DEADBAND_PX = 8.0
FIND_FIRE_TOL_PX = 8.0
AR_DX_SIGN = 1.0
AR1_FIRE_TOL_M = 0.025
AR2_FIRE_TOL_M = 0.04
AR1_AIM_OFFSET_M = -0.035
# 降级开火上限：细调停滞（stall>=AIM_FINE_TUNE_MAX_STALL）后，只允许残余误差 ≤ 此值时开火。
# 原逻辑 stall 满 6 帧就以 0.025~0.20 m 的任意残差强行开炮，等于 10~19 cm 盲打（必空）。
AR1_DEGRADED_FIRE_MAX_M = 0.05
# 触发帧内已调用 _stop_base() 停稳，这里的延迟是「停稳 → 写串口」的真实间隔，
# 不再叠加收尾序列里的第二次 _stop_base()（原链路实际比标称值多 0.25 s）。
AR1_FIRE_DELAY_SEC = 0.2
AR1_RELOAD_DELAY_SEC = 0.5
AR1_TRANSITION_DELAY_SEC = 2.0
AR1_POST_NAV_DELAY_SEC = 1.0
AIM_ORBIT_WINDOW = 18.0
AIM_ORBIT_MIN_SAMPLES = 6
AIM_ORBIT_MIN_RADIUS = 0.03
AIM_ORBIT_MAX_RADIUS = 0.6
# 覆盖率门限：椭圆拟合对半圈弧段已足够准，0.8 圈意味着等 11~14 s，
# 在 2 分钟赛程里会把后两靶的时间挤掉（原值 0.8 / 20 s）。
AIM_ORBIT_MIN_COVERAGE = 0.5
AIM_ORBIT_MAX_WAIT = 12.0
AIM_ORBIT_EARLY_CORRECT_M = 0.05
AIM_ORBIT_STATIC_MAX_RADIUS = 0.015
AIM_FINE_TUNE_MIN_WZ = 0.2
AIM_PULSE_MAX_DEG = 1.0
AIM_PULSE_MAX_TIME = 0.3
AIM_PX_PER_RAD = 610.0
FIND_TARGET_DIST_M = 2.6
# 固定靶左修量（厘米）：当前 0，弹道补偿统一由 FIND_AIM_CENTER_PX 承担。
# 标定规则：弹着点偏左则减小 FIND_AIM_CENTER_PX，偏右则增大；
# 2.6 m 处每 1 cm ≈ 2.35 px（AIM_PX_PER_RAD / FIND_TARGET_DIST_M）。
FIND_RIGHT_BIAS_CM = -1.0
FIND_AIM_OFFSET_PX = FIND_RIGHT_BIAS_CM / 100.0 / FIND_TARGET_DIST_M * AIM_PX_PER_RAD
# 固定靶单次瞄准转向的角度上限：原 1.0 度太小 —— 37 px（≈3.5 度）的偏差被限成 1 度，
# 而 _turn_by_odom 的到位容差 AIM_TURN_TOL_DEG=0.7，等于每脉冲只走 0.3 度就「到位」，
# 于是 37px 的偏差要连打 5~6 个脉冲（实测 1797186462~470 共 6.5 s，还来回过冲）。
# 改成 3.0 度后同一偏差一个脉冲即可收敛（底盘每脉冲实际约转命令的 1.4 倍，
# 且起转有 0.3~0.5 s 死时间，脉冲越长越划算）。可用 ~find_step_max_deg 覆盖。
FIND_STEP_MAX_DEG = 3.0
FIND_TURN_RATE_HZ = 40.0
AIM_CONFIRM_FRAMES = 2
AIM_ROTATE_SPEED = 0.4
AIM_ROTATE_MAX_DEG = 10.0
AIM_ROTATE_MAX_TIME = 0.4
AIM_TURN_MIN_WZ = 0.4
AIM_TURN_TOL_DEG = 0.7
AIM_TURN_TIMEOUT = 2.0
AIM_TURN_START_GRACE = 0.8
AIM_TURN_STALL_TIME = 0.5
# 航向闭环 PD：微分项抑制接近容差时的过冲；加速度限幅抑制启停冲击
# 注意 min_speed 仍保持 AIM_TURN_MIN_WZ=0.4，低于底盘死区会导致车不动，不能下调
AIM_TURN_P_GAIN = 2.5
AIM_TURN_D_GAIN = 0.10
AIM_TURN_MAX_ACCEL = 3.0
# 停车后观察窗口：只用于记录停车后的零速回环与传感器变化，绝不并入控制窗口统计
POST_STOP_OBS_SEC = 0.3
AR_AIM_TURN_RATE_HZ = 40.0
AR_AIM_TURN_TOL_DEG = 0.4
AIM_FINE_TUNE_MAX_STALL = 6
AIM_FINE_TUNE_PROGRESS_M = 0.002
# 单帧串号/误检直接开炮会误伤邻靶：至少两帧连续确认才允许开火
AR2_CONFIRM_FRAMES = 2
AR2_LEAD_ENABLE = True
AR2_STOP_DELAY_SEC = 0.25
# 与 AR1 同理：触发帧已停稳，收尾序列不再重复 _stop_base()，
# 此值即「停稳 → 写串口」的真实间隔，提前量公式按同一链路计算才不会再少算 0.25 s
AR2_FIRE_DELAY_SEC = 0.15
AR2_RELOAD_DELAY_SEC = 0.8
AR2_FLIGHT_TIME = 0.1
AR2_LEAD_TOTAL_SEC = AR2_STOP_DELAY_SEC + AR2_FIRE_DELAY_SEC + AR2_FLIGHT_TIME
AR2_LEAD_MAX_M = 0.10
# 移动靶单帧可信度门限：距离只挡明显异常（宽门限，避免把真实靶距钉死在某一值上误杀）；
# 横向跳变按速度折算（2.0 m/s ≈ 靶最大速度 0.8 m/s 的 2.5 倍），帧率变化不会误杀。
AR2_MIN_DIST_M = 0.5
AR2_MAX_DIST_M = 4.0
AR2_JUMP_MAX_SPEED = 2.0
AR2_JUMP_MAX_M = 0.25
# 邻靶弹道安全检查：非目标靶方位角与瞄准方位角之差小于此值时禁止开火（2.6 m 处约 0.13 m）
AR2_SAFE_ANGLE_RAD = 0.05
# 跳变基准的失效条件（必须有）：车体转向会让同一目标在体坐标系里整体平移
# （转 10°、2 m 外约 0.35 m > AR2_JUMP_MAX_M），丢帧后目标也可能走出跳变门限。
# 若一直拿旧基准比较且拒帧不更新基准，后续真实帧会被永久判成 'jump' → 3 号靶卡死。
AR2_PREV_TTL_SEC = 0.5
AR2_REJECT_RUN_RESET = 3
# 炮弹初速（m/s）：用于按实测距离动态换算飞行时间，替换原来固定的 AR2_FLIGHT_TIME。
# 标定方法：实测「出膛到下靶」时间 t0，把本值改为 目标距离 / t0；改大则提前量变小。
PROJECTILE_SPEED_MPS = 15.0
# 移动靶速度估计：短窗 + 指数衰减权重，避免 2.5 s 窗口跨越往复拐点把正反速度抵消。
AR2_VX_WINDOW_SEC = 1.0
AR2_VX_DECAY_TAU = 0.35
# 过期速度保持时间：1.5 s 会让拐点掉头后仍按旧方向算提前量，把炮口拉偏到邻靶上
AR2_VX_HOLD_SEC = 0.3
AR2_VX_MAX = 0.8
AR2_VX_MIN_SAMPLES = 2
AR2_AIM_OFFSET_M = -0.035
END_MOVE_VX = -0.22
END_MOVE_VY = -0.15
END_MOVE_DIST_M = 0.479
END_MOVE_TOL_M = 0.02
END_MOVE_MIN_SPEED = 0.1
END_MOVE_SLOW_GAIN = 1.5
END_MOVE_TIMEOUT = 8.0
END_MOVE_START_GRACE = 0.8
END_MOVE_STALL_TIME = 0.8
END_ODOM_DIST_SCALE = 1.0
STAGE_TARGET1_ALIGN = 'target1_align'
STAGE_TARGET2_ALIGN = 'target2_align'
STAGE_TARGET3_ALIGN = 'target3_align'
AIM_LOG_PERIOD = 0.5
_aim_log_time = {}
_aim_last_decision = {}
# 动作编号：begin 与 end 共用同一个 id，便于把一次转向的起止日志配对
_motion_seq = 0


def _next_motion_id():
    global _motion_seq
    _motion_seq += 1
    return _motion_seq


def _git_revision():
    """读取源码仓库的 Git 短提交号，用于把真机日志与代码版本对上。"""
    here = os.path.dirname(os.path.abspath(__file__))
    repo = os.path.abspath(os.path.join(here, '..', '..', '..'))
    try:
        out = subprocess.check_output(['git', '-C', repo, 'rev-parse', '--short', 'HEAD'],
                                      stderr=subprocess.STDOUT)
        return out.strip()
    except Exception:
        try:
            with open(os.path.join(repo, '.git', 'refs', 'heads', 'main')) as fp:
                return fp.read().strip()[:7]
        except Exception:
            return 'unknown'

def startup_map_pose(init_pose, moved_m, yaw_delta_deg, back_m=0.0, back_yaw_deg=None):
    """把「启动前进 + 启动旋转 + 启动后退」补偿到初始位姿（地图系）。

    init_pose 是任务开始时（前进、旋转之前）的机器人位姿 (x, y, yaw_deg)，
    即 launch 里 initial_pose_* 的含义。前进沿当时的车头方向，按 init_pose[2]
    投影到地图 x/y；旋转只改航向。

    后退发生在旋转之后，方向是「初始朝向 + 后退时的车头偏角 + 180°」，所以它既不
    抵消前进位移，也不改变航向——漏掉这一项，AMCL 初值会线性偏出后退距离。

    back_yaw_deg 是「后退发生时车头相对初始朝向的偏角」，默认取 yaw_delta_deg
    （只有一次旋转时的原有行为）。当退完又用闭环转回发车朝向时，最终航向是两次
    旋转的净和（约 0°），而后退方向的偏角仍只有第一次旋转角，这两个角必须分开传，
    否则 back_m 会被投影到 -x 而不是真实的 -y 方向。
    """
    x = float(init_pose[0])
    y = float(init_pose[1])
    yaw = float(init_pose[2])
    rad = math.radians(yaw)
    if back_yaw_deg is None:
        back_yaw_deg = yaw_delta_deg
    back_rad = math.radians(yaw + float(back_yaw_deg) + 180.0)
    return [x + float(moved_m) * math.cos(rad) + float(back_m) * math.cos(back_rad),
            y + float(moved_m) * math.sin(rad) + float(back_m) * math.sin(back_rad),
            yaw + float(yaw_delta_deg)]


def _aim_field(name, value):
    """统一字段格式：浮点 %+.3f，整数 %+d，其余按字符串，保证可解析"""
    if isinstance(value, bool):
        return '%s=%s' % (name, value)
    if isinstance(value, float):
        return '%s=%+.3f' % (name, value)
    if isinstance(value, int):
        return '%s=%+d' % (name, value)
    return '%s=%s' % (name, value)


def _aim_emit(tag, stage, decision, fields):
    parts = [
     'stage=%s' % stage, 'decision=%s' % decision]
    parts.extend(_aim_field(name, value) for name, value in fields)
    rospy.loginfo('[AIM%s] %s' % (tag, (' ').join(parts)))
    return


def aim_report(stage, log_key, decision, fields):
    """限频遥测：同一 log_key 每 AIM_LOG_PERIOD 秒最多一条。
    决策发生变化（ROTATE -> SHOOT/WAIT_DIST 等）时无视限频立即输出，
    保证关键决策不因限频被吞掉；字段仅在真正输出时才格式化，避免高频回调的字符串开销。
    """
    changed = _aim_last_decision.get(stage) != decision
    if changed:
        _aim_last_decision[stage] = decision
        _aim_log_time[log_key] = rospy.get_time()
        _aim_emit('-EVENT', stage, decision, fields)
        return True
    else:
        now = rospy.get_time()
        last = _aim_log_time.get(log_key)
        if last is not None and now - last < AIM_LOG_PERIOD:
            return False
        _aim_log_time[log_key] = now
        _aim_emit('', stage, decision, fields)
        return True


def aim_event(stage, decision, fields):
    """关键事件（开炮 / 进入下一靶）：不计限频，必定输出"""
    _aim_last_decision[stage] = decision
    _aim_emit('-EVENT', stage, decision, fields)
    return


def aim_next(stage, note, marker_ids=None):
    """阶段结束/切换靶位：固定字段 note，可选 detected_ids"""
    fields = [
     (
      'note', note)]
    if marker_ids is not None:
        fields.append(('detected_ids', str(marker_ids)))
    aim_event(stage, 'NEXT', tuple(fields))
    return


def _vision_via_service():
    """常驻识别节点在线时，同步向 /scene_detection 要一次识别结果。

    返回 (结果 dict 或 None, 是否允许回退 --once)。
    只有「服务没上线、ROS 通信异常、节点明确表示没调模型（NOCALL|）」才允许回退；
    节点已经调过模型但失败（MODELCALL|）时不允许回退，避免一次识别烧两遍大模型。
    这里不碰任何识别参数：模型名、超时、重试、解析全部由识别节点自己决定。
    """
    try:
        from std_srvs.srv import Trigger
    except ImportError:
        print '[视觉识别] 缺少 std_srvs，跳过服务方式，回退 --once'
        return None, True
    try:
        rospy.wait_for_service(VLM_SERVICE, timeout=VLM_SERVICE_WAIT)
    except rospy.ROSException:
        print '[视觉识别] 服务 %s 未上线（等待 %.1f s），回退 --once' % (
            VLM_SERVICE, VLM_SERVICE_WAIT)
        return None, True
    try:
        resp = rospy.ServiceProxy(VLM_SERVICE, Trigger)()
    except (rospy.ServiceException, rospy.ROSException) as exc:
        print '[视觉识别] 服务 %s 调用异常：%s，回退 --once' % (VLM_SERVICE, exc)
        return None, True

    if not resp.success:
        msg = resp.message or ''
        if msg.startswith(VLM_TAG_MODEL):
            print '[视觉识别] 常驻节点已调用模型但失败：%s' % msg[len(VLM_TAG_MODEL):]
            print '[视觉识别] 不再重跑 --once，按默认靶号兜底继续流程'
            return None, False
        label = msg[len(VLM_TAG_NOCALL):] if msg.startswith(VLM_TAG_NOCALL) else msg
        print '[视觉识别] 常驻节点未给出结果：%s；回退 --once' % label
        return None, True

    try:
        data = json.loads(resp.message)
    except ValueError:
        # 有回包说明模型已经跑过，只是格式意外：不能因此再跑一遍
        print '[视觉识别] 服务 %s 返回内容不是 JSON，不再重跑 --once' % VLM_SERVICE
        return None, False
    print '[视觉识别] 常驻节点识别完成（服务 %s），耗时 %s s' % (
        VLM_SERVICE, data.get('elapsed_time'))
    return data, False


def run_vision_only():
    """启动即识别一次。

    优先走常驻识别节点的 /scene_detection 服务；只有「服务没上线、通信异常、
    节点明确表示未调用模型」才回退原来的 --once 子进程。
    节点已经调过模型但失败时直接返回非 0，由调用方按原有默认靶号兜底继续整局，
    绝不让一次识别白白烧两遍大模型。
    """
    data, fallback = _vision_via_service()
    if data is not None:
        return 0
    if not fallback:
        return 3
    return run_vision_once_subprocess()


def run_vision_once_subprocess():
    """原来的 run_vision_only 实现，逐行保留：删除旧结果 -> --once 子进程 -> 转印输出。
    主程序是 Python2，大模型 SDK 跑在 Python3，所以隔一层子进程，避免版本冲突。
    子进程结束即代表识别流程完成、大模型调用停止。
    """
    script = os.path.abspath(VLM_SCRIPT)
    print '=' * 62
    print '[视觉识别] 先识别题卡，随后回到原有比赛流程'
    print '  识别脚本: %s' % script
    print '  图像话题: %s' % VLM_TOPIC
    print '  解释器  : %s' % VLM_PYTHON
    print '=' * 62
    if not os.path.isfile(script):
        print '[错误] 找不到识别脚本: %s' % script
        print '       把 PC 上的 6YSZGA/src/abot_vlm/scripts/identify_service.py'
        print '       拷贝到机器人同一路径，并确认同目录下有 API_KEY.py'
        return 2
    try:
        if os.path.isfile(VLM_RESULT_FILE):
            os.remove(VLM_RESULT_FILE)
    except OSError as exc:
        print '[警告] 删除旧识别结果失败：%s' % exc

    cmd = [VLM_PYTHON, script, '--once', '--topic', VLM_TOPIC, '--timeout', str(VLM_TIMEOUT)]
    if VLM_MODEL:
        cmd.extend(['--model', VLM_MODEL])
    if AUTO_FLOW:
        cmd.append('_voice_enable:=false')
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    except OSError as exc:
        print '[错误] 无法启动 %s: %s' % (VLM_PYTHON, exc)
        return 3

    while True:
        line = proc.stdout.readline()
        if not line:
            break
        sys.stdout.write(line)
        sys.stdout.flush()

    return proc.wait()


def show_vision_numbers():
    """把识别出的两个新编号打印出来（界面显示），并返回结果 dict 供流程使用"""
    try:
        with open(VLM_RESULT_FILE, 'r') as fp:
            data = json.load(fp)
    except (IOError, OSError, ValueError) as exc:
        print '[警告] 未读到识别结果（%s），靶位编号将无法确定' % exc
        return

    print '[识别结果] 旋转靶编号（算术结果）：%s' % data.get('answer')
    print '[识别结果] 移动靶编号（水果编号）：%s（%s）' % (data.get('code'), data.get('fruit') or '')
    return data


class navigation_demo():

    def __init__(self):
        self.find_cb_executed = False
        self._aim_hits = 0
        # 炮串口指令累计成功/失败计数，供日志定位“指令是否真的写出”
        self._ser_ok = 0
        self._ser_err = 0
        self._shoot_timer = None
        self._shoot_fields = ()
        self._finish_timer = None
        # 转场/开炮序列执行中为 True：单靶超时兜底据此判断「正在换靶，不该计时」
        self._transitioning = False
        # 窄通道转场：两条通道各自独立中心线 x，通道段单航点超时与到点精度复核阈值
        self.corridor_12_x = float(rospy.get_param('~corridor_12_x', 0.19))
        self.corridor_23_x = float(rospy.get_param('~corridor_23_x', 0.24))
        self.corridor_timeout = float(rospy.get_param('~corridor_timeout_sec', 15.0))
        self.corridor_arrive_xy = float(rospy.get_param('~corridor_arrive_xy', 0.06))
        self.corridor_arrive_yaw = float(rospy.get_param('~corridor_arrive_yaw', 0.12))
        self.nav_timeout = float(rospy.get_param('~nav_timeout_sec', 60.0))
        # 射击完成后、开始导航前的离靶动作：直退距离、原地旋转角（负数为顺时针）、
        # 后退速度、原地旋转最大角速度（与启动旋转共用默认值 0.65 rad/s）。
        # 后退 0.80 m（原 0.50）：退到 x≈0.29，距贴墙通道的 x=0.15 只剩 0.14 m 横移，
        # 通道口那段横向收敛距离更短，DWA 更不容易在最后一截反复横调卡住。
        self.transition_back_dist = float(rospy.get_param('~transition_back_dist', 0.80))
        # 第二靶后的离靶后退距离：比第一靶再远 8 cm（0.80 -> 0.88），退得更贴近贴墙
        # 通道出发点，2->3 那段横向收敛距离更短。第一靶仍用 ~transition_back_dist。
        self.transition_back_dist_2 = float(rospy.get_param('~transition_back_dist_2', 0.88))
        self.transition_turn_deg = float(rospy.get_param('~transition_turn_deg', -90.0))
        self.transition_back_speed = float(rospy.get_param('~transition_back_speed', 0.15))
        self.transition_rotate_speed = float(
            rospy.get_param('~transition_rotate_speed', STARTUP_ROTATE_MAX_SPEED))
        # 到点复核的时效门槛：TF 戳过期 / 里程计速度数据过期，都不许判到达
        self.nav_tf_max_age = float(rospy.get_param('~nav_tf_max_age', 0.30))
        self.nav_odom_max_age = float(rospy.get_param('~nav_odom_max_age', 0.20))
        self.nav_settle_hold = float(rospy.get_param('~nav_settle_hold', 0.20))
        # 一次转场失败即置位：之后任何航点都不再发送（停车保护，避免错误位置继续跑流程）
        self._nav_abort = False
        self.amcl_xy = None
        self.amcl_yaw = None
        self.amcl_rx_t = None          # 上一次收到 /amcl_pose 的墙钟时间
        self.odom_twist = (0.0, 0.0, 0.0)  # /odom 实际速度，供导航诊断日志
        self.odom_twist_t = None
        self.odom_stamp_change_t = None     # header.stamp 最近一次推进的时刻
        # /odom_valid：odom_ekf 独立发布的里程计有效状态；None = 没有该话题（兼容旧部署）
        self.odom_valid = None
        self.odom_valid_rx_t = None
        # 停稳确认：必须连续 nav_settle_hold 秒「数据新鲜 + 速度低于阈值」才算停稳
        self._settle = SettleChecker(self.nav_settle_hold, 0.02, 0.05, self.nav_odom_max_age)
        # 到点复核走 map->base_link 的实时 TF，而不是缓存的 /amcl_pose：
        # AMCL 有 update_min_d(0.25 m)/update_min_a(0.2 rad) 节流，接近目标的小幅
        # 微调期间 /amcl_pose 可能停在几秒前，拿它复核会读到过期位姿。
        self.tf_buffer = None
        self.tf_listener = None
        if tf2_ros is not None:
            try:
                self.tf_buffer = tf2_ros.Buffer()
                self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
            except Exception as exc:
                rospy.logwarn('[导航复核] tf2_ros 初始化失败（%s）：到点复核将直接判失败' % exc)
        else:
            rospy.logwarn('[导航复核] 未安装 tf2_ros：到点复核将直接判失败，请检查 ROS 环境')
        self._target_watchdog = None
        self._fine_tune_stall = 0
        self._fine_tune_last_err = None
        self.aim_enabled = True
        self.orbit_t2 = CircularAimEstimator(window=AIM_ORBIT_WINDOW, min_samples=AIM_ORBIT_MIN_SAMPLES, min_radius=AIM_ORBIT_MIN_RADIUS, max_radius=AIM_ORBIT_MAX_RADIUS, min_coverage=AIM_ORBIT_MIN_COVERAGE, max_wait=AIM_ORBIT_MAX_WAIT)
        self._t2_vx = 0.0
        self._t2_vx_n = 0
        self._t2_vx_t = None
        self._t2_samples = []
        # 移动靶上一帧可信观测 (dx, t) 与连续拒帧计数，用于串号/误检的单帧跳变判断
        self._ar2_prev = None
        self._ar2_reject_run = 0
        self.startup_phase = STARTUP_PHASE_BOOT
        self.rotate_angle_done = None
        self.odom_yaw = None
        self.odom_yaw_start = None
        self.odom_x = None
        self.odom_y = None
        # 里程计健康度：帧计数与最近一次更新时间，用于区分「底盘没转」和「里程计断流」
        # 回调写入与快照读取共用一把锁，避免逐字段读取时被回调插入导致计数错位
        self._snap_lock = threading.Lock()
        self.odom_frames = 0
        self.odom_last_t = None
        # 独立证据：区分「收包」与「真实数据更新」，并留存同一时段的 /cmd_vel、/wheel_odom
        self.odom_msg_stamp = None       # /odom header.stamp（秒），判断是否为推进中的新数据
        self.odom_stamp_advances = 0     # header.stamp 推进次数（缓存重发时不会增加）
        self.cmd_vel_rx = []             # 最近收到的 /cmd_vel（含本节点自己发布的回环）
        self.cmd_vel_rx_total = 0        # 累计收到的 /cmd_vel 帧数（用于窗口内计数）
        self.cmd_vel_tx = None           # 本节点最后发布的 (时间, 角速度)
        self.wheel_odom_frames = 0       # /wheel_odom 收包计数（话题不存在时恒为 0）
        self.wheel_yaw = None            # /wheel_odom 航向，用于统计窗口内的实际变化
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self._odom_cb)
        self.odom_valid_sub = rospy.Subscriber('/odom_valid', Bool, self._odom_valid_cb)
        self.cmd_vel_sub = rospy.Subscriber('/cmd_vel', Twist, self._cmd_vel_cb, queue_size=20)
        self.wheel_odom_sub = rospy.Subscriber('/wheel_odom', Odometry, self._wheel_odom_cb)
        rospy.set_param('/startup_phase', self.startup_phase)
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.arrive_pub = rospy.Publisher('/voiceWords', String, queue_size=10)
        self.target_id1_pub = rospy.Publisher('target_id1_topic', Int32, queue_size=10, latch=True)
        self.target_id2_pub = rospy.Publisher('target_id2_topic', Int32, queue_size=10, latch=True)
        if not NAV_ONLY:
            self.find_sub = rospy.Subscriber('/object_position', Point, self.find_cb, queue_size=1)
            self.ar_sub = rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self.ar_cb, queue_size=1)
            self.target_id1_sub = rospy.Subscriber('target_id1_topic', Int32, self.target_id1_callback)
            self.target_id2_sub = rospy.Subscriber('target_id2_topic', Int32, self.target_id2_callback)
        else:
            rospy.loginfo('[仅导航模式] 已屏蔽打靶相关订阅：/object_position、/ar_pose_marker、target_id1_topic、target_id2_topic')
        self.move_base = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(60))
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1000)
        self.amcl_ready = False
        self.amcl_sub = rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self._amcl_cb)
        self.tts_done_event = threading.Event()
        self.tts_last_text = ''
        if not NAV_ONLY:
            self.tts_sub = rospy.Subscriber('/tts_done', String, self._tts_done_cb)
        return

    @staticmethod
    def _normalize_angle(angle):
        """把角度归一化到 [-pi, pi]，用于跨 ±180 度的航向差计算"""
        while angle > pi:
            angle -= 2.0 * pi

        while angle < -pi:
            angle += 2.0 * pi

        return angle

    def _odom_cb(self, msg):
        """记录 /odom 的当前航向，供启动旋转闭环使用"""
        q = msg.pose.pose.orientation
        _, _, yaw = transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        stamp = msg.header.stamp.to_sec()
        # 航向、位置、帧计数、收包时刻、stamp 推进必须成组写入：快照逐字段读取时
        # 若被回调插进来，会出现「帧数与时间戳不是同一时刻」的错位（曾见 stamp_adv > frames）
        with self._snap_lock:
            self.odom_yaw = yaw
            self.odom_x = x
            self.odom_y = y
            self.odom_frames += 1
            self.odom_last_t = rospy.get_time()
            # header.stamp 是否在推进：缓存重发时收包仍在，但时间戳不会前进
            if self.odom_msg_stamp is None or stamp > self.odom_msg_stamp + 1e-06:
                self.odom_stamp_advances += 1
                self.odom_stamp_change_t = rospy.get_time()
            self.odom_msg_stamp = stamp
            # 实际速度：诊断日志与「停稳再复核」都靠它；旧版 /odom 该字段恒为 0
            self.odom_twist = (msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                               msg.twist.twist.angular.z)
            self.odom_twist_t = rospy.get_time()
        return

    def _odom_valid_cb(self, msg):
        """odom_ekf 的里程计有效状态：断流时为 False，停稳判定与到点复核都不许当成功"""
        with self._snap_lock:
            self.odom_valid = bool(msg.data)
            self.odom_valid_rx_t = rospy.get_time()
        if not msg.data:
            rospy.logwarn_throttle(2.0, '[里程计] /odom_valid=False：位姿输入断流，导航结果不可信')
        return

    def _odom_health(self, now=None):
        """里程计健康检查（不依赖 odom_ekf 是否还活着）：返回 (ok, reason)。

        odom_ekf 崩溃时它自己发不出 False，所以除了 /odom_valid 还要独立检查
        「收帧是否超时」「header.stamp 是否还在推进」——这两项能覆盖节点直接退出的情况。
        """
        now = rospy.get_time() if now is None else float(now)
        with self._snap_lock:
            frames = self.odom_frames
            last_t = self.odom_last_t
            stamp_change_t = self.odom_stamp_change_t
            stamp = self.odom_msg_stamp
            valid = self.odom_valid
            valid_t = self.odom_valid_rx_t
        conns = self.odom_sub.get_num_connections()
        if frames == 0 or last_t is None:
            return False, '/odom 未收到任何数据（订阅连接数 %d）' % conns
        age = now - last_t
        if age > 0.5:
            return False, '/odom 断流 %.2f s（订阅连接数 %d）' % (age, conns)
        if stamp_change_t is None or now - stamp_change_t > 0.5:
            return False, '/odom header.stamp 已 %.2f s 未推进（疑似缓存重发）' % (
                -1.0 if stamp_change_t is None else now - stamp_change_t)
        if valid is not None and valid_t is not None:
            if now - valid_t > 1.0:
                return False, '/odom_valid 停止更新 %.2f s（odom_ekf 可能已退出）' % (now - valid_t)
            if valid is False:
                return False, '/odom_valid=False（odom_ekf 判定位姿输入断流）'
        return True, '帧数 %d，最新 %.2f s 前，stamp=%.3f' % (
            frames, age, stamp if stamp is not None else -1.0)

    def log_odom_topics(self):
        """打印 odom 链路上每个话题的发布者/订阅者，直接区分「节点没运行」和「节点在跑但没数据」"""
        try:
            _, _, state = rospy.get_master().getSystemState()
        except Exception as exc:
            rospy.logerr('[里程计排查] 查询 Master 失败：%s' % exc)
            return
        pubs = dict((t, nodes) for t, nodes in state[0])
        subs = dict((t, nodes) for t, nodes in state[1])
        for topic in ('/odom', '/odom_nav', '/odom_valid', '/output_valid',
                      '/robot_pose_ekf/odom_combined', '/odom_combined',
                      '/wheel_odom', '/imu/data'):
            rospy.logerr('[里程计排查] %s 发布=[%s] 订阅=[%s]' % (
                topic,
                ','.join(pubs.get(topic) or []) or '无',
                ','.join(subs.get(topic) or []) or '无'))
        if not pubs.get('/odom'):
            rospy.logerr('[里程计排查] 结论：没有任何节点在发布 /odom，说明 odom_ekf.py 根本没在运行'
                         '（不是「没数据」）。去 robot_with_imu.launch 终端看 odom_ekf 是否报错退出；'
                         '现场可 `roscd abot_bringup && python scripts/odom_ekf.py` 前台复现堆栈')
        elif not pubs.get('/odom_valid'):
            rospy.logerr('[里程计排查] 结论：/odom 有发布者但 /odom_valid 不存在，运行的是旧版 odom_ekf.py'
                         '（未重启 bringup），断流保护不可用')
        return

    def wait_odom_ready(self, timeout=10.0):
        """启动闸门：/odom 有发布者、有数据、时间戳在推进，且未被判为无效"""
        deadline = rospy.get_time() + float(timeout)
        last_reason = '未开始检查'
        while not rospy.is_shutdown() and rospy.get_time() < deadline:
            ok, reason = self._odom_health()
            if ok:
                return True, reason
            last_reason = reason
            rospy.sleep(0.1)
        return False, last_reason

    def _cmd_vel_cb(self, msg):
        """记录 /cmd_vel 实际消息（含本节点自己发布的回环），用于判断同窗口有无其它速度源"""
        item = (rospy.get_time(), msg.linear.x, msg.linear.y, msg.angular.z)
        with self._snap_lock:
            self.cmd_vel_rx_total += 1
            self.cmd_vel_rx.append(item)
            if len(self.cmd_vel_rx) > 20:
                del self.cmd_vel_rx[0]
        return

    def _wheel_odom_cb(self, msg):
        """轮速里程计：与 /odom 交叉校验；话题不存在时计数恒为 0"""
        q = msg.pose.pose.orientation
        _, _, yaw = transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        with self._snap_lock:
            self.wheel_yaw = yaw
            self.wheel_odom_frames += 1
        return

    def _odom_snapshot(self):
        """同一时刻抓取两路里程计与 /cmd_vel 计数，作为窗口基准或窗口终点。

        分散取值会让计数边界错位（曾出现 stamp_adv > odom_frames）：两个计数若在
        不同时刻读取，中间插入的回调会只被其中一方计入。因此基准与终点都用本方法，
        并且与各回调共用同一把锁——读取期间不会有回调插进来改计数。

        时间戳放在计数之后取：窗口终点 t 不早于其中任何一个计数，
        保证 age = t - last_rx_t >= 0，也不会把「晚于窗口终点」的帧算进窗口。
        cmd_rx_buf 是 /cmd_vel 环形缓冲的拷贝，供窗口内末帧查找，避免回头再读活数据。
        """
        with self._snap_lock:
            snap = {
                'frames': self.odom_frames,
                'stamp_adv': self.odom_stamp_advances,
                'stamp': self.odom_msg_stamp,
                'yaw': self.odom_yaw,
                'x': self.odom_x,
                'y': self.odom_y,
                'last_rx_t': self.odom_last_t,
                'wheel_frames': self.wheel_odom_frames,
                'wheel_yaw': self.wheel_yaw,
                'cmd_rx_total': self.cmd_vel_rx_total,
                'cmd_rx_buf': tuple(self.cmd_vel_rx),
            }
            snap['t'] = rospy.get_time()
        return snap

    @staticmethod
    def _rx_age(snap):
        """快照里 /odom 最后一帧的年龄（秒）；从未收到返回 -1.0。

        快照在锁内「先读计数、后读时间」，正常情况 age >= 0；
        仿真时钟回跳等异常下可能出现负值，按 0 处理，避免被误判成「从未收到」。
        """
        if snap['last_rx_t'] is None:
            return -1.0
        return max(0.0, snap['t'] - snap['last_rx_t'])

    @staticmethod
    def _cmd_vel_publishers(timeout=0.2):
        """查询 /cmd_vel 的发布者节点列表；带超时，避免 Master 卡住时阻塞主流程。

        局限：查询的是「查询时刻已注册的发布者」，不等于本时间窗内每条消息的实际来源，
        也不能定位是哪一帧由哪个节点发出。
        """
        result = ['unknown']

        def _query():
            try:
                code, status, state = rospy.get_master().getSystemState()
                for topic, nodes in state[0]:
                    if topic == '/cmd_vel':
                        result[0] = (',').join(nodes) if nodes else 'none'
                        return
            except Exception:
                result[0] = 'error'

        th = threading.Thread(target=_query)
        th.daemon = True
        th.start()
        th.join(float(timeout))
        if th.is_alive():
            return 'timeout'
        return result[0]

    def set_startup_phase(self, new_phase, expected=None):
        """启动阶段切换；expected 不为空时校验前置状态，防止旋转未完成就进入识别"""
        if expected is not None and self.startup_phase != expected:
            rospy.logerr('[启动状态] 期望 %s，当前 %s，拒绝切换到 %s' % (
             expected, self.startup_phase, new_phase))
            return False
        else:
            old_phase = self.startup_phase
            self.startup_phase = new_phase
            rospy.set_param('/startup_phase', new_phase)
            rospy.loginfo('[启动状态] %s -> %s' % (old_phase, new_phase))
            return True
            return

    def odom_yaw_delta_deg(self):
        """返回相对启动旋转起点的航向变化（度），用于初始位姿补偿"""
        if self.odom_yaw is None or self.odom_yaw_start is None:
            return 0.0
        return math.degrees(self._normalize_angle(self.odom_yaw - self.odom_yaw_start))

    def _stop_base(self):
        """连续发布零速度，确保底盘确实停住"""
        stop = Twist()
        for _ in range(5):
            self.pub.publish(stop)
            rospy.sleep(0.05)

        return

    def _pulse_turn(self, ang_rad, speed=AIM_FINE_TUNE_MIN_WZ, max_deg=AIM_PULSE_MAX_DEG, max_time=AIM_PULSE_MAX_TIME):
        """按角度发一个短脉冲后立即停车：用时间宽度代替持续小速度，绕过底盘低速死区。
        ang_rad 为期望转角（正=逆时针），speed 必须高于底盘实测死区。
        返回本次实际使用的角速度；未执行时返回 0.0。
        """
        limit = math.radians(abs(float(max_deg)))
        ang = max(-limit, min(limit, float(ang_rad)))
        speed = abs(float(speed))
        if abs(ang) < 0.0001 or speed <= 0.0:
            return 0.0
        duration = min(abs(ang) / speed, float(max_time))
        wz = speed if ang > 0 else -speed
        msg = Twist()
        msg.angular.z = wz
        end_t = rospy.get_time() + duration
        rate = rospy.Rate(20)
        while rospy.get_time() < end_t and not rospy.is_shutdown():
            self.pub.publish(msg)
            rate.sleep()

        self._stop_base()
        return wz

    def _pulse_turn_px(self, err_px, speed=AIM_FINE_TUNE_MIN_WZ, max_deg=AIM_PULSE_MAX_DEG, max_time=AIM_PULSE_MAX_TIME):
        """像素误差 -> 转角脉冲（模板靶用）。符号与原速度控制一致：err>0 时顺时针修正。"""
        return self._pulse_turn(-float(err_px) / float(AIM_PX_PER_RAD), speed=speed, max_deg=max_deg, max_time=max_time)

    def _pulse_turn_rad(self, err_rad, speed=AIM_FINE_TUNE_MIN_WZ, max_deg=AIM_PULSE_MAX_DEG, max_time=AIM_PULSE_MAX_TIME):
        """角度误差（弧度）-> 转角脉冲（AR 靶 dx 约等于弧度）。符号同比例控制：取负修正。"""
        return self._pulse_turn(-float(err_rad), speed=speed, max_deg=max_deg, max_time=max_time)

    def _turn_by_odom(self, ang_rad, max_speed=AIM_ROTATE_SPEED, min_speed=AIM_TURN_MIN_WZ, tol_deg=AIM_TURN_TOL_DEG, max_deg=AIM_ROTATE_MAX_DEG, timeout=AIM_TURN_TIMEOUT, rate_hz=20.0):
        """按 /odom 航向闭环转指定角度。
        与定时长脉冲的区别：结束条件是「实际转过了目标角度」，不是「发了多久」，
        因此底盘加减速斜坡、cmd_vel 看门狗导致的空转都能被自动补偿。
        ang_rad > 0 为逆时针；返回最后一次角速度指令（0 表示未执行）。
        """
        if self.odom_yaw is None:
            # /odom 无航向数据时退回定时脉冲转向，保证车仍能转动，
            # 而不是直接放弃（否则 wz=0，车不动，永远对准不了、开不了炮）。
            # 这条路径同样要产出成对的 begin/end 摘要，否则日志会「安静得可疑」。
            mid = _next_motion_id()
            t_motion = rospy.get_time()
            rospy.logwarn_throttle(5.0, '[MOTION] id=%d action=begin kind=pulse case=%d target=%+.2f deg（无 /odom，开环脉冲，累计 %d 帧）' % (
             mid, case, math.degrees(float(ang_rad)), self.odom_frames))
            wz = self._pulse_turn(ang_rad, speed=AIM_FINE_TUNE_MIN_WZ,
                                  max_deg=AIM_PULSE_MAX_DEG, max_time=AIM_PULSE_MAX_TIME)
            rospy.logwarn_throttle(5.0, '[MOTION] id=%d action=end kind=pulse case=%d dur=%.2fs end_reason=odom_missing judge=undetermined reason=no_odom cmd_deg=%+.2f odom_frames=%d wheel_frames=%d' % (
             mid, case, rospy.get_time() - t_motion, math.degrees(float(ang_rad)), self.odom_frames, self.wheel_odom_frames))
            return wz
        else:
            limit = math.radians(abs(float(max_deg)))
            ang = max(-limit, min(limit, float(ang_rad)))
            if abs(ang) < math.radians(0.05):
                return 0.0
            target = self._normalize_angle(self.odom_yaw + ang)
            tol = math.radians(abs(float(tol_deg)))
            # 动作开始：与 end 摘要共用同一 id；所有转向（含微小修正）都留一条，保证有起有止
            mid = _next_motion_id()
            case_snapshot = case
            # 基准一次性抓取：同一时刻的 odom/wheel/cmd_vel 计数，避免计数边界错位
            try:
                snap0 = self._odom_snapshot()
            except Exception as exc:
                # 起点快照失败就无法划分控制窗口：不转，并确保底盘是停住的
                rospy.logerr('[底盘] 转向起点快照失败：%s；放弃本次转向并立即停车' % exc)
                try:
                    self._stop_base()
                except Exception as exc2:
                    rospy.logwarn('[底盘] 放弃转向时停车被中断：%s' % exc2)
                return 0.0
            t_motion = snap0['t']
            rospy.loginfo('[MOTION] id=%d action=begin kind=turn case=%d target=%+.2f deg max_speed=%.2f tol=%.2f timeout=%.1f odom=(%.2f, %.2f)' % (
             mid, case_snapshot, math.degrees(ang), max_speed, float(tol_deg), float(timeout),
             snap0['x'] if snap0['x'] is not None else 0.0,
             snap0['y'] if snap0['y'] is not None else 0.0))
            max_speed = abs(float(max_speed))
            min_speed = abs(float(min_speed))
            if max_speed < min_speed:
                max_speed = min_speed
            t_start = rospy.get_time()
            deadline = t_start + float(timeout)
            rate = rospy.Rate(float(rate_hz))
            wz = 0.0
            err = 0.0
            best = None
            best_t = t_start
            prev_err = None
            prev_t = t_start
            prev_wz = 0.0
            cmd_integral = 0.0
            end_reason = 'timeout'
            try:
                # _transitioning 由单靶超时兜底在看门狗线程置位：一旦触发，本循环必须
                # 立刻让出 /cmd_vel，否则瞄准转向会与兜底的转场导航并发抢底盘
                # （兜底已开始发送导航速度，两路指令互相覆盖，车会原地抖动/走偏）
                while not rospy.is_shutdown() and rospy.get_time() < deadline and self.odom_yaw is not None and not self._transitioning:
                    now = rospy.get_time()
                    err = self._normalize_angle(target - self.odom_yaw)
                    if abs(err) <= tol:
                        # 只表示「按 /odom 判断已进入容差」，不代表车身到位或执行达标
                        end_reason = 'within_odom_tolerance'
                        break
                    if best is None or abs(err) < best - math.radians(0.05):
                        best = abs(err)
                        best_t = now
                    elif now - t_start > AIM_TURN_START_GRACE and now - best_t > AIM_TURN_STALL_TIME:
                        self._log_turn_stall(ang, err, wz, now - t_start, snap0, cmd_integral)
                        end_reason = 'stall'
                        break
                    # P + D：微分项抑制接近容差时的过冲（原纯 P 在 ±0.4 rad/s 硬切处反复震荡）
                    dt = max(now - prev_t, 1e-3)
                    d_err = 0.0 if prev_err is None else (err - prev_err) / dt
                    prev_err = err
                    prev_t = now
                    raw_wz = AIM_TURN_P_GAIN * err + AIM_TURN_D_GAIN * d_err
                    raw_wz = max(-max_speed, min(max_speed, raw_wz))
                    if abs(raw_wz) < min_speed:
                        raw_wz = min_speed if err > 0 else -min_speed
                    # 角加速度限幅：避免启停冲击与速度指令阶跃
                    max_delta = AIM_TURN_MAX_ACCEL * dt
                    wz = max(prev_wz - max_delta, min(prev_wz + max_delta, raw_wz))
                    prev_wz = wz
                    # 带符号积分：正反修正会相互抵消，得到「期望净转角」，便于与实际转角对比
                    cmd_integral += wz * dt
                    msg = Twist()
                    msg.angular.z = wz
                    self.pub.publish(msg)
                    rate.sleep()
            finally:
                # 控制窗口终点：必须在停车前抓快照，否则停车期间的零速与漂移会混入控制统计
                ctrl = None
                try:
                    ctrl = self._odom_snapshot()
                except Exception as exc:
                    # 快照只是统计口径，失败不能连带把停车也跳过去
                    rospy.logerr('[底盘] 转向终点快照失败：%s；本次窗口统计作废，但仍先停车' % exc)
                finally:
                    # 统一退出清理：异常、Ctrl-C、超时、快照失败都先发零速，
                    # 再执行任何可能阻塞的诊断查询（顺序不可颠倒）
                    try:
                        self._stop_base()
                    except Exception as exc:
                        # 关停期间 rospy.sleep 会抛 ROSInterruptException；此时零速已至少发过一帧
                        rospy.logwarn('[底盘] 转向退出停车被中断：%s' % exc)

            if rospy.is_shutdown():
                end_reason = 'shutdown'
            elif self._transitioning and end_reason == 'timeout':
                # 被单靶超时兜底中止：不改写 tol/stall 等已有结论，只区分「兜底中止 vs 真超时」
                end_reason = 'aborted_by_watchdog'
            elif self.odom_yaw is None:
                end_reason = 'odom_lost'
            if ctrl is None:
                # 终点快照不可用：保留 begin/end 配对，但明确声明统计作废，不做任何归因
                rospy.logwarn('[MOTION] id=%d action=end kind=turn case=%d dur=%.2fs '
                              'end_reason=%s judge=undetermined reason=snapshot_failed '
                              '（已先行停车；本次不输出窗口统计）' % (
                               mid, case_snapshot, rospy.get_time() - t_motion, end_reason))
                return wz

            # ---- 控制窗口统计：起点 snap0、终点 ctrl，两端同口径原子快照 ----
            ctrl_actual_rad = ang - err
            ctrl_frames = ctrl['frames'] - snap0['frames']
            ctrl_age = self._rx_age(ctrl)
            verdict, cmd_deg, actual_deg, ratio, judge, judge_reason = self._turn_exec_report(
                ctrl_actual_rad, ctrl_frames, ctrl_age, cmd_integral)
            # 窗口末帧必须两端都受约束：[t_motion, ctrl.t]。只取下界会把停车后才到达的
            # 零速帧（以及别的节点的指令）算进控制窗口，看起来像「停车期间还在发速度」
            ctrl_rx_last = None
            for item in ctrl['cmd_rx_buf']:
                if t_motion <= item[0] <= ctrl['t']:
                    ctrl_rx_last = item
            ev = {'ctrl': {
                't': ctrl['t'],
                'frames': ctrl_frames,
                'age': ctrl_age,
                'odom_deg': math.degrees(ctrl_actual_rad),
                'wheel_frames': ctrl['wheel_frames'] - snap0['wheel_frames'],
                'wheel_deg': None if (ctrl['wheel_yaw'] is None or snap0['wheel_yaw'] is None) else math.degrees(self._normalize_angle(ctrl['wheel_yaw'] - snap0['wheel_yaw'])),
                'stamp_adv': ctrl['stamp_adv'] - snap0['stamp_adv'],
                'stamp_delta_ms': None if (ctrl['stamp'] is None or snap0['stamp'] is None) else (ctrl['stamp'] - snap0['stamp']) * 1000.0,
                'cmd_rx': ctrl['cmd_rx_total'] - snap0['cmd_rx_total'],
                'cmd_rx_last': ctrl_rx_last,
            }}

            # ---- 停车后观察窗口：单独记录零速回环与传感器残余变化，不并入上面的统计 ----
            rospy.sleep(float(POST_STOP_OBS_SEC))
            post = self._odom_snapshot()
            # 观察窗口同样按 [ctrl.t, post.t] 取末帧，避免把窗口之后的消息记进来
            post_rx_last = None
            for item in post['cmd_rx_buf']:
                if ctrl['t'] <= item[0] <= post['t']:
                    post_rx_last = item
            ev['post'] = {
                'obs_sec': post['t'] - ctrl['t'],
                'frames': post['frames'] - ctrl['frames'],
                'odom_deg': None if (post['yaw'] is None or ctrl['yaw'] is None) else math.degrees(self._normalize_angle(post['yaw'] - ctrl['yaw'])),
                'wheel_frames': post['wheel_frames'] - ctrl['wheel_frames'],
                'wheel_deg': None if (post['wheel_yaw'] is None or ctrl['wheel_yaw'] is None) else math.degrees(self._normalize_angle(post['wheel_yaw'] - ctrl['wheel_yaw'])),
                'cmd_rx': post['cmd_rx_total'] - ctrl['cmd_rx_total'],
                'cmd_rx_last': post_rx_last,
            }
            # Master 注册列表仅作背景信息，带超时且位于停车之后
            ev['cmd_vel_pubs'] = self._cmd_vel_publishers()

            self._log_motion_end(mid, case_snapshot, t_motion, end_reason, verdict,
                                 cmd_deg, actual_deg, ratio, judge, judge_reason, wz, ev)
            # 详细告警仍限频
            if ratio is not None and abs(cmd_deg) >= 3.0 and ratio < 0.5:
                rospy.logwarn_throttle(3.0, '[底盘] 转向执行偏差：指令净角 %+.2f 度，/odom 自报净角 %+.2f 度（%+.0f%%，%d 帧），%s' % (
                 cmd_deg, actual_deg, ratio * 100.0, ctrl_frames, verdict))

            return wz

    def _turn_exec_report(self, actual_rad, frames, age, cmd_integral):
        """汇总一次转向的「可观测证据」，不做超出证据的归因。

        能确认的只有三件事：
          1) 本次发出的角速度指令（带符号净角）；
          2) 区间内 /odom 回调到达的帧数与最后一帧距今时间 —— 这只能证明节点在收包，
             上游驱动在读取失败时也可能给缓存数据打上新时间戳，不能证明车身真的转动；
          3) /odom 自身报告的航向变化（带符号净角）。

        因此只给「比值」和「不可判定」两类结论：比值低只能说明 /odom 报告的转动
        明显小于发布端估算，究竟是底盘未执行、里程计失真还是 /cmd_vel 被覆盖，
        仍需 /wheel_odom 与车身实际运动对照。方向相反或指令过小时一律判为不可判定，
        避免用绝对值比值把「反向同幅」误判成执行正常。

        返回 (verdict, cmd_deg, actual_deg, ratio, judge, judge_reason)；ratio 为 None 表示不可判定。
        actual_rad / frames / age 必须由调用方按「控制窗口」算好后传入，不能在这里现取全局值。
        """
        cmd_rad = cmd_integral
        age_txt = '从未收到' if age < 0.0 else '%.0f ms 前' % (age * 1000.0)
        cmd_deg = math.degrees(cmd_rad)
        actual_deg = math.degrees(actual_rad)
        ratio = None
        judge = 'undetermined'
        judge_reason = None
        if abs(cmd_deg) < 0.5:
            judge_reason = 'cmd_too_small'
            verdict = '不可判定：本次指令净角仅 %+.2f 度，样本太小（多为原地微调或正反修正相互抵消）' % cmd_deg
        elif frames < 3 or age < 0.0 or age > 0.3:
            judge_reason = 'few_frames'
            verdict = '不可判定：本次仅收到 %d 帧 /odom（最后帧 %s），样本不足或收包中断；有帧也只证明节点在收包，不能证明车身转动' % (
             frames, age_txt)
        elif actual_rad * cmd_rad <= 0.0:
            judge_reason = 'direction_mismatch'
            verdict = '不可判定：/odom 报告的转动方向（%+.2f 度）与指令方向（%+.2f 度）不一致，疑似里程计失真或底盘反向，需现场核实' % (
             actual_deg, cmd_deg)
        else:
            ratio = actual_rad / cmd_rad
            # 标签只描述「两种估算的差距」三档：低于 / 带内 / 高于，不断言底盘是否执行
            if ratio < 0.8:
                judge = 'odom_delta_below_cmd_estimate'
                verdict = '收到 /odom 且其报告的转动（%+.2f 度）小于发布端估算（%+.2f 度，%+.0f%%），原因待核实：可能是底盘未执行、里程计失真、指令被其它节点覆盖，或积分口径偏大' % (
                 actual_deg, cmd_deg, ratio * 100.0)
            elif ratio > 1.25:
                judge = 'odom_delta_above_cmd_estimate'
                verdict = '收到 /odom 且其报告的转动（%+.2f 度）大于发布端估算（%+.2f 度，%+.0f%%），可能是指令被其它节点覆盖、积分口径偏小或里程计偏大，需现场核实' % (
                 actual_deg, cmd_deg, ratio * 100.0)
            else:
                judge = 'odom_delta_within_band'
                verdict = '收到 /odom，报告转动与指令估算在 0.8~1.25 倍带内（%+.0f%%，%+.2f / %+.2f 度）；若仍未达容差，更可能是容差过小或超时过短' % (
                 ratio * 100.0, actual_deg, cmd_deg)
        return (verdict, cmd_deg, actual_deg, ratio, judge, judge_reason)

    def _log_turn_stall(self, ang, err, last_wz, elapsed, snap0, cmd_integral):
        """停摆快照：目标角、指令净角、/odom 自报净角、收包情况、比值与排查顺序。

        收包情况必须用「此刻」的原子快照：原先拿窗口起点的 last_rx_t 配当前时刻，
        age 会把整个窗口时长算进去，于是每次都显得像断流，判定被推向「不可判定」。
        """
        cur = self._odom_snapshot()
        frames = cur['frames'] - snap0['frames']
        age = self._rx_age(cur)
        verdict, cmd_deg, actual_deg, ratio, judge, judge_reason = self._turn_exec_report(
            ang - err, frames, age, cmd_integral)
        age_txt = '从未收到' if age < 0.0 else '%.0f ms 前' % (age * 1000.0)
        ratio_txt = '不可判定' if ratio is None else '%+.0f%%' % (ratio * 100.0)
        rospy.logwarn('[底盘] 转向停摆：目标 %+.2f 度｜持续 %.2f s｜最后指令 %.2f rad/s｜指令净角 %+.2f 度｜/odom 自报净角 %+.2f 度｜比值 %s｜收包 %d 帧（最后帧 %s）' % (
         math.degrees(ang), elapsed, last_wz, cmd_deg, actual_deg, ratio_txt, frames, age_txt))
        rospy.logwarn('[底盘] 发生位置：odom=(%.2f, %.2f)｜阶段 case=%d（0=靶1, 1=靶2, 2=靶3, 3=收尾）' % (
         cur['x'] if cur['x'] is not None else 0.0,
         cur['y'] if cur['y'] is not None else 0.0, case))
        rospy.logwarn('[底盘] 判定：%s' % verdict)
        rospy.logwarn('[底盘] 说明：本条日志只能缩小范围，不能单独区分「底盘没转 / 里程计失真 / 速度指令被覆盖」，需结合 /wheel_odom 与车身实际运动')
        rospy.logwarn('[底盘] 排查顺序：① rostopic hz /odom 看收包是否连续；② rostopic info /cmd_vel 确认除 move_base 外没有其它发布者；③ 若存在 /wheel_odom，对比 /wheel_odom 与 /odom；④ 断开发射机构后单独下发转向，同步记录车身实际转角')
        return

    def _log_motion_end(self, mid, case_id, t_motion, end_reason, verdict, cmd_deg, actual_deg,
                        ratio, judge, judge_reason, last_wz, ev):
        """两段式结束摘要：控制窗口与停车后观察窗口分开记录，绝不混用。

        控制窗口（snap0 → ctrl，停车之前）：
          指令积分、两路里程计净变化、收包帧数、header.stamp 推进、窗口内 /cmd_vel 实收与末帧。
        停车后窗口（ctrl → post）：
          零速回环与传感器残余变化，只描述停车后的状态，不参与执行判定。
        cmd_vel_pubs 是「查询时刻已注册的发布者」，仅作背景信息，不等于逐条消息来源。
        """
        c = ev['ctrl']
        p = ev['post']
        dur = c['t'] - t_motion
        ratio_txt = 'n/a' if ratio is None else '%+.0f%%' % (ratio * 100.0)
        rx = c['cmd_rx_last']
        rx_txt = 'none' if rx is None else 'wz%+.2f@%.0fms' % (rx[3], (c['t'] - rx[0]) * 1000.0)
        rospy.loginfo('[MOTION] id=%d action=end kind=turn case=%d dur=%.2fs end_reason=%s '
                      'ctrl[cmd_deg=%+.2f odom_deg=%+.2f wheel_deg=%s ratio=%s judge=%s reason=%s] '
                      'ctrl[odom_frames=%d odom_age_ms=%s wheel_frames=%d stamp_adv=%d stamp_delta_ms=%s] '
                      'ctrl[cmd_rx=%d cmd_rx_last=%s last_tx=%+.2f pubs=%s]' % (
         mid, case_id, dur, end_reason, cmd_deg, actual_deg,
         'n/a' if c['wheel_deg'] is None else '%+.2f' % c['wheel_deg'],
         ratio_txt, judge, judge_reason if judge_reason is not None else 'none',
         c['frames'], 'n/a' if c['age'] < 0.0 else '%.0f' % (c['age'] * 1000.0),
         c['wheel_frames'], c['stamp_adv'],
         'n/a' if c['stamp_delta_ms'] is None else '%.0f' % c['stamp_delta_ms'],
         c['cmd_rx'], rx_txt, last_wz, ev.get('cmd_vel_pubs', 'unknown')))
        rospy.loginfo('[MOTION] id=%d post_stop obs=%.2fs odom_deg=%s wheel_deg=%s odom_frames=%d wheel_frames=%d cmd_rx=%d cmd_rx_last=%s（零速回环，仅说明停车后状态）' % (
         mid, p['obs_sec'],
         'n/a' if p['odom_deg'] is None else '%+.2f' % p['odom_deg'],
         'n/a' if p['wheel_deg'] is None else '%+.2f' % p['wheel_deg'],
         p['frames'], p['wheel_frames'], p['cmd_rx'],
         'none' if p['cmd_rx_last'] is None else 'wz%+.2f' % p['cmd_rx_last'][3]))
        if judge == 'undetermined':
            rospy.loginfo('[MOTION] id=%d 判定说明：本次不可判定（%s），不代表执行正常；%s' % (
             mid, judge_reason, verdict))
        return

    def _turn_odom_px(self, err_px, **kwargs):
        """像素误差 -> 航向闭环转向（模板靶）。err>0 时顺时针修正，与比例控制同向。"""
        if self.odom_yaw is None:
            return self._pulse_turn_px(err_px)
        else:
            return self._turn_by_odom((-float(err_px) / float(AIM_PX_PER_RAD)), **kwargs)

    def _turn_odom_rad(self, err_rad, **kwargs):
        """角度误差（弧度，正值=目标在右）-> 航向闭环转向（AR 靶）。"""
        if self.odom_yaw is None:
            return self._pulse_turn_rad(err_rad)
        else:
            return self._turn_by_odom((-float(err_rad)), **kwargs)

    def reset_t2_track(self):
        """切到第三靶时清空横向速度估计，避免把上一个靶的运动数据带进来"""
        self._t2_vx = 0.0
        self._t2_vx_n = 0
        self._t2_vx_t = None
        self._t2_samples = []
        # 跳变基准也必须清空：不清会把上一靶的最后位置当成同一靶的上一帧
        self._ar2_prev = None
        self._ar2_reject_run = 0
        return

    def estimate_t2_vx(self, dx, now, dist):
        """移动靶横向速度估计：短窗最小二乘线性回归（/odom 航向补偿版）。

        为什么替换逐帧差分 + 低通：靶是正弦式往复平移，差分受单帧检测噪声影响大，
        低通又会衰减速度幅值并引入相位滞后，导致提前量偏小、弹着点总落在靶后。
        回归在窗口内拟合斜率，噪声被整窗平均，估计的是窗口中心时刻的速度，
        更接近「当下真实横向速度」，提前量更准。

        样本存「方位角 + 采样时航向」，回归前统一换算回当前车体系：
        实测一次 2.6 度的微调会被未补偿的回归误读成 vx≈-0.15 m/s 的靶运动，
        提前量据此反向猛修、越修越偏。

        窗口内样本凑不齐（丢帧/老化）时，短时间内沿用上一次有效速度，
        避免开火瞬间提前量突然归零。

        2026-12 改进：窗口由 2.5 s 缩短到 AR2_VX_WINDOW_SEC(1.0 s)，并对样本施加
        指数时间衰减 w=exp(-(now-t)/AR2_VX_DECAY_TAU)。原因：靶做正弦往复平移时，
        2.5 s 窗口会跨越运动拐点，正反速度相互抵消使 vx 趋近 0 甚至反向。

        返回 (vx, n, held)：vx 为横向速度（m/s，正值=靶向右移），
        n 为窗口内有效样本数，held 为 True 表示本次是沿用的旧速度。
        """
        yaw = self.odom_yaw
        bearing = None
        if dist is not None and dist > 0.15 and yaw is not None:
            fwd = math.sqrt(max(dist * dist - dx * dx, 1e-06))
            bearing = math.atan2(dx, fwd)
        samples = self._t2_samples
        samples.append((now, dx, dist, bearing, yaw))
        cutoff = now - AR2_VX_WINDOW_SEC
        samples = [s for s in samples if s[0] >= cutoff]
        self._t2_samples = samples
        n = len(samples)
        self._t2_vx_n = n
        if n < AR2_VX_MIN_SAMPLES:
            if self._t2_vx_t is not None and now - self._t2_vx_t <= AR2_VX_HOLD_SEC:
                return (self._t2_vx, n, True)
            return (0.0, n, False)
        else:
            pts = []
            w_sum = 0.0
            for t, x, d, b, y in samples:
                # 指数时间衰减：新样本权重更高，拐点后能快速反映新的运动方向
                w = math.exp(-(now - t) / AR2_VX_DECAY_TAU)
                if b is not None and y is not None and yaw is not None and d is not None and d > 0.15:
                    pts.append((t, d * math.sin(b + self._normalize_angle(yaw - y)), w))
                else:
                    pts.append((t, x, w))
                w_sum += w

            if w_sum <= 1e-09:
                return (0.0, n, False)
            t_mean = sum(p[0] * p[2] for p in pts) / w_sum
            x_mean = sum(p[1] * p[2] for p in pts) / w_sum
            num = 0.0
            den = 0.0
            for t, x, w in pts:
                dt = t - t_mean
                num += w * dt * (x - x_mean)
                den += w * dt * dt

            if den <= 1e-09:
                return (0.0, n, False)
            vx = num / den
            if abs(vx) > AR2_VX_MAX:
                self._t2_samples = samples[1:]
                return (
                 0.0, self._t2_vx_n, False)
            self._t2_vx = vx
            self._t2_vx_t = now
            return (vx, n, False)

    @staticmethod
    def _marker_range(marker):
        """AR 码到相机的真实距离(m)：取三分量模长，与 frame 命名 / 轴朝向无关"""
        p = marker.pose.pose.position
        return math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z)

    @staticmethod
    def _aim_bearing(dx, dist):
        """横向偏差(m) -> 需要转的角度(rad，正值=目标在右侧)。

        必须走 atan(dx/距离)：旧写法直接把「米」当「弧度」用，
        靶距 2 m 时实际只该转 atan(0.135/2)=3.9°，却转了 7.7°，
        闭环增益≈2 -> 纠正后偏差反向且不减小，来回摆甚至越摆越大。
        """
        return math.atan2(float(dx), max(float(dist), 0.15))

    def _orbit_aim(self, est, dx, dy, dist):
        """喂一帧给圆周估计器，返回这一帧真正用于对准的量。

        返回 (aim_dx, aim_dist, can_fire, orb)：
            aim_dx   对准基准横向偏差（米）。码在绕圈时是圆心，否则是本帧瞬时值
            aim_dist 换算角度用的距离（米）
            can_fire 是否允许开火：绕圈时必须攒够覆盖率，否则圆心不可信；
                     静止码攒够 AIM_ORBIT_MIN_SAMPLES 帧即可，
                     目的是不让「单帧撞运气」决定这一炮
            orb      原始估计结果，供日志输出（radius/coverage/phase_mean 等）
        """
        yaw = self.odom_yaw
        est.add(dx, dy, dist, yaw, rospy.get_time())
        orb = est.estimate(rospy.get_time())
        if orb['valid'] and orb['rotating']:
            return (orb['center_dx'], max(orb['dist_mean'], 0.15), orb['trusted'], orb)
        if orb['valid'] and orb['radius'] >= AIM_ORBIT_STATIC_MAX_RADIUS and orb['wait'] < AIM_ORBIT_MAX_WAIT:
            return (dx, dist, False, orb)
        return (
         dx, dist, orb['n'] >= AIM_ORBIT_MIN_SAMPLES, orb)

    def _ar2_frame_ok(self, dx, dist, now):
        """移动靶单帧可信度：滤掉远景误检与 ID 串号造成的横向跳变。

        只剔除「明显不合理」的帧，不替代识别质量本身：
          - 距离越界（宽门限 0.5~4.0 m，避免把真实靶距钉死在某一数值上误杀）；
          - 横向跳变按速度折算（2.0 m/s ≈ 靶最大速度 0.8 m/s 的 2.5 倍），
            帧率变慢不会误杀；另有绝对上限兜住帧间隔异常的情况。
        基准只在「接受」的帧上更新，坏帧不会把好帧也判成跳变。

        死锁防护（必须有）：车体转向会让同一目标在体坐标系里整体平移
        （转 10°、2 m 外约 0.35 m > AR2_JUMP_MAX_M），丢帧超过 AR2_PREV_TTL_SEC
        后目标也可能走出跳变门限。此时若仍拿旧基准比较、而拒帧又不更新基准，
        后续所有真实帧都会被拒 → 3 号靶永久卡在 REJECT_FRAME。
        因此：基准过期、或连续拒满 AR2_REJECT_RUN_RESET 帧时，强制重置基准并接受本帧
        （单帧被接受也不会直接开炮，还有 AR2_CONFIRM_FRAMES 兜着）。
        返回 (ok, reason)。
        """
        if not AR2_MIN_DIST_M <= dist <= AR2_MAX_DIST_M:
            self._ar2_reject_run = 0
            return (False, 'dist')
        prev = self._ar2_prev
        if prev is None:
            self._ar2_prev = (dx, now)
            self._ar2_reject_run = 0
            return (True, 'first')
        prev_dx, prev_t = prev
        gap = now - prev_t
        if gap > AR2_PREV_TTL_SEC:
            # 断档太久：基准已无意义（目标在动、车体也可能转过向），重开后接受
            self._ar2_prev = (dx, now)
            self._ar2_reject_run = 0
            return (True, 'stale_reset')
        jump = abs(dx - prev_dx)
        dt = max(gap, 1e-3)
        if jump > AR2_JUMP_MAX_M or jump / dt > AR2_JUMP_MAX_SPEED:
            self._ar2_reject_run += 1
            if self._ar2_reject_run >= AR2_REJECT_RUN_RESET:
                # 连续多帧都对不上：更可能是转向/遮挡让基准失效，而不是连着误检
                self._ar2_prev = (dx, now)
                self._ar2_reject_run = 0
                return (True, 'jump_reset')
            return (False, 'jump')
        self._ar2_prev = (dx, now)
        self._ar2_reject_run = 0
        return (True, 'ok')

    def _ar2_blast_clear(self, markers, self_marker, aim_ang):
        """开火前的邻靶弹道检查：命中方位附近若还有非目标靶，则不许开火。

        只比较方位角，不比较横向米数——同样 0.12 m 的横向偏差在 1 m 和 3 m 处
        对应的角度差差三倍，拿米数比会把远处邻靶误判成安全。
        返回 (clear, blocker)；blocker 为 (id, 方位差 rad, 方位角 rad)，取最近的那个。
        """
        blocker = None
        for m in markers:
            if m is self_marker or m.id == target_id2:
                continue
            d = self._marker_range(m)
            if not AR2_MIN_DIST_M <= d <= AR2_MAX_DIST_M:
                continue
            # 与目标靶统一到炮口坐标系：目标用的是 ar_x_0 - AR2_AIM_OFFSET_M，
            # 邻靶不减偏置的话，防误伤窗口左右各差 0.023 rad（1.5 m 处），一侧偏窄
            ang = self._aim_bearing(AR_DX_SIGN * m.pose.pose.position.x - AR2_AIM_OFFSET_M, d)
            diff = abs(self._normalize_angle(ang - aim_ang))
            if diff <= AR2_SAFE_ANGLE_RAD and (blocker is None or diff < blocker[1]):
                blocker = (m.id, diff, ang)
        return (blocker is None, blocker)

    def wait_pose_stable(self, window=STARTUP_STABLE_WINDOW, max_delta_deg=STARTUP_STABLE_DELTA_DEG, timeout=3.0):
        """在 window 时间内航向变化小于阈值，才认为姿态稳定"""
        if self.odom_yaw is None:
            return False
        else:
            max_delta = math.radians(abs(float(max_delta_deg)))
            end_t = rospy.get_time() + float(timeout)
            last_yaw = self.odom_yaw
            while rospy.get_time() < end_t and not rospy.is_shutdown():
                rospy.sleep(float(window))
                if self.odom_yaw is None:
                    return False
                delta = abs(self._normalize_angle(self.odom_yaw - last_yaw))
                if delta <= max_delta:
                    return True
                last_yaw = self.odom_yaw

            return False
            return

    def rotate_exact(self, angle_deg, max_speed=STARTUP_ROTATE_MAX_SPEED, min_speed=STARTUP_ROTATE_MIN_SPEED, tol_deg=STARTUP_ROTATE_TOL_DEG, timeout=STARTUP_ROTATE_TIMEOUT, settle_time=STARTUP_SETTLE_TIME, retries=STARTUP_ROTATE_RETRIES):
        """基于 /odom 航向闭环的原地旋转。
        angle_deg > 0 为逆时针，< 0 为顺时针。
        只有角度进入容差且停车后姿态稳定时才返回 True。
        """
        try:
            angle_deg = float(angle_deg)
        except (TypeError, ValueError):
            rospy.logerr('[启动旋转] 非法角度：%r' % (angle_deg,))
            return False

        if abs(angle_deg) < 1e-06:
            return True
        else:
            deadline = rospy.get_time() + 10.0
            while self.odom_yaw is None and rospy.get_time() < deadline and not rospy.is_shutdown():
                rospy.sleep(0.05)

            if self.odom_yaw is None:
                rospy.logerr('[启动旋转] 10 秒内未收到 /odom，放弃旋转，识别流程不会启动')
                return False
            self.odom_yaw_start = self.odom_yaw
            target_yaw = self._normalize_angle(self.odom_yaw + math.radians(angle_deg))
            tol = math.radians(abs(float(tol_deg)))
            rate = rospy.Rate(20)
            direction_text = '逆时针' if angle_deg > 0 else '顺时针'
            rospy.loginfo('[启动旋转] 目标：%s %.1f 度，容差 %.1f 度' % (
             direction_text, abs(angle_deg), abs(float(tol_deg))))
            try:
                try:
                    for attempt in range(1, int(retries) + 2):
                        attempt_deadline = rospy.get_time() + float(timeout)
                        while not rospy.is_shutdown() and rospy.get_time() < attempt_deadline:
                            err = self._normalize_angle(target_yaw - self.odom_yaw)
                            if abs(err) <= tol:
                                break
                            speed = 2.0 * err
                            speed = max(-float(max_speed), min(float(max_speed), speed))
                            if abs(speed) < float(min_speed):
                                speed = float(min_speed) if err > 0 else -float(min_speed)
                            msg = Twist()
                            msg.angular.z = speed
                            self.pub.publish(msg)
                            rate.sleep()

                        self._stop_base()
                        rospy.sleep(float(settle_time))
                        if not self.wait_pose_stable():
                            rospy.logwarn('[启动旋转] 第 %d 次：停车后姿态仍未稳定' % attempt)
                            continue
                        err = self._normalize_angle(target_yaw - self.odom_yaw)
                        if abs(err) <= tol:
                            self.rotate_angle_done = math.degrees(self._normalize_angle(self.odom_yaw - self.odom_yaw_start))
                            rospy.loginfo('[启动旋转] 完成：目标 %.1f 度，实际 %.2f 度，误差 %.2f 度' % (
                             angle_deg, self.rotate_angle_done, math.degrees(err)))
                            return True
                        rospy.logwarn('[启动旋转] 第 %d 次未达目标：剩余误差 %.2f 度，准备重试' % (
                         attempt, math.degrees(err)))

                    rospy.logerr('[启动旋转] 重试后仍未达到 %.1f 度（容差 %.1f 度），取消识别流程' % (
                     angle_deg, abs(float(tol_deg))))
                    return False
                except Exception as exc:
                    rospy.logerr('[启动旋转] 执行异常：%s' % exc)
                    return False

            finally:
                self._stop_base()

            return
            return

    def move_by_odom(self, vx, vy, dist_m, tol_m=END_MOVE_TOL_M, timeout=END_MOVE_TIMEOUT, log_tag='终点'):
        """按 /odom 实际位移闭环走定长（全向平移，不旋转）。

        与开环定时的区别：结束条件是「沿指令方向实际走过的投影位移」，
        加速斜坡、实际速度低于指令、看门狗丢指令都会被自动补偿。
        返回实际走过的位移（米），未执行返回 0.0。
        """
        if self.odom_x is None or self.odom_y is None:
            rospy.logwarn('[%s] 尚无 /odom 位置反馈，无法闭环行走，本段跳过' % log_tag)
            return 0.0
        else:
            speed_cmd = math.hypot(float(vx), float(vy))
            if speed_cmd < 1e-06 or dist_m <= 0.0:
                return 0.0
            ux = float(vx) / speed_cmd
            uy = float(vy) / speed_cmd
            target = float(dist_m) / max(float(END_ODOM_DIST_SCALE), 0.001)
            x0 = self.odom_x
            y0 = self.odom_y
            # 位移投影必须在地图/里程计系里做：ux/uy 是车体系方向，而 odom_x/odom_y
            # 是里程计系坐标。起步航向非 0 时直接点乘会按 cos(yaw0) 低估位移
            # （yaw0=90° 时几乎恒为 0，闭环会一直加速到超时或判停摆）。
            yaw0 = self.odom_yaw
            if yaw0 is None:
                rospy.logwarn('[%s] 无 /odom 航向，位移投影按 yaw0=0 处理' % log_tag)
                yaw0 = 0.0
            wx = ux * math.cos(yaw0) - uy * math.sin(yaw0)
            wy = ux * math.sin(yaw0) + uy * math.cos(yaw0)
            t_start = rospy.get_time()
            deadline = t_start + float(timeout)
            rate = rospy.Rate(20)
            best = 0.0
            best_t = t_start
            travelled = 0.0
            while not rospy.is_shutdown() and rospy.get_time() < deadline:
                if self.odom_x is None or self.odom_y is None:
                    break
                now = rospy.get_time()
                travelled = (self.odom_x - x0) * wx + (self.odom_y - y0) * wy
                remaining = target - travelled
                if remaining <= tol_m:
                    break
                if travelled > best + 0.005:
                    best = travelled
                    best_t = now
                elif now - t_start > END_MOVE_START_GRACE and now - best_t > END_MOVE_STALL_TIME:
                    rospy.logwarn('[%s] 平移停摆：目标 %.3f m，实际仅 %.3f m，检查 /cmd_vel 是否被占用、底盘平移死区或 /odom 是否仍更新' % (
                     log_tag, target, travelled))
                    break
                v = min(speed_cmd, END_MOVE_SLOW_GAIN * remaining)
                v = max(END_MOVE_MIN_SPEED, v)
                msg = Twist()
                msg.linear.x = ux * v
                msg.linear.y = uy * v
                self.pub.publish(msg)
                rate.sleep()

            self._stop_base()
            rospy.loginfo('[%s] 位移闭环结束：目标 %.3f m，/odom 实际 %.3f m（标定系数 %.3f）' % (
             log_tag, target, travelled, END_ODOM_DIST_SCALE))
            return travelled

    def end(self):
        """终点停车：走满设定位移后主动刹停（原来是开环定时 1.8 s，持续偏短）。"""
        self.move_by_odom(END_MOVE_VX, END_MOVE_VY, END_MOVE_DIST_M)
        return

    def find_cb(self, data):
        global case
        global flog0
        global flog1
        global id
        global point_msg
        if self.find_cb_executed:
            return
        if case != 0:
            return
        id = 255
        point_msg = data
        # 目标丢失：find_object_2d 未检测到对象时发布 x=0, y=0, z=255
        # （见 abot_find/src/ros/print_objects_detected_node.cpp）。
        # 此时 x=0 不是有效像素坐标，直接计算会得到 -300px 的假误差并朝错误方向转向，
        # 把靶甩出视野、导致越对准越偏、永远开不了炮。
        if point_msg.z == 255 or point_msg.x == 0:
            self._stop_base()
            aim_report(STAGE_TARGET1_ALIGN, 'find', 'LOST', (('px_x', point_msg.x), ('z', point_msg.z)))
            return
        aim_center_px = FIND_AIM_CENTER_PX + FIND_AIM_OFFSET_PX
        flog0 = point_msg.x - aim_center_px
        flog1 = abs(flog0)
        cur_t = rospy.get_time()
        fields = (('px_x', point_msg.x), ('target_px', aim_center_px),
         (
          'aim_off_px', FIND_AIM_OFFSET_PX),
         (
          'err_px', flog0), ('deadband_px', FIND_DEADBAND_PX),
         (
          'fire_tol_px', FIND_FIRE_TOL_PX))
        if abs(flog1) > FIND_DEADBAND_PX:
            self._aim_hits = 0
            wz = self._turn_odom_px(flog0, max_speed=AIM_ROTATE_SPEED, max_deg=FIND_STEP_MAX_DEG, rate_hz=FIND_TURN_RATE_HZ)
            if wz == 0.0:
                rospy.logwarn_throttle(5.0, '[固定靶] 转向命令为 0（odom_yaw=%s），车不会转动，无法对准。请检查 /odom 话题是否正常发布' % self.odom_yaw)
            aim_report(STAGE_TARGET1_ALIGN, 'find', 'ROTATE', fields + (('wz', wz),))
        elif abs(flog1) <= FIND_FIRE_TOL_PX:
            self._stop_base()
            self._aim_hits += 1
            if self._aim_hits < AIM_CONFIRM_FRAMES:
                aim_report(STAGE_TARGET1_ALIGN, 'find', 'FIRE_READY', fields + (('hits', self._aim_hits),))
                return
            self._aim_hits = 0
            self.find_cb_executed = True
            self._shoot_fields = fields
            self._shoot_timer = rospy.Timer(rospy.Duration(2.0), self._shoot_sequence, oneshot=True)
        else:
            self._aim_hits = 0
            wz = self._turn_odom_px(flog0, max_speed=AIM_ROTATE_SPEED, tol_deg=AIM_TURN_TOL_DEG)
            aim_report(STAGE_TARGET1_ALIGN, 'find', 'FINE_TUNE', fields + (('wz', wz),))
        return

    def _fire(self, name, cmd):
        """炮机构指令下发：记录命令名、原始字节、写入长度、耗时与累计成功/失败计数。

        炮串口是只写通道（无回读、无 ACK），这里是唯一能确认“指令是否真的写到串口”的位置；
        写失败必须留痕，否则表现为“程序认为打了、机构没响”，现场无法分辨。
        """
        hex_str = ' '.join('%02X' % ord(ch) for ch in cmd)
        t0 = rospy.get_time()
        if ser is None:
            # 无炮调试模式：指令只记录不发送，保证导航/识别流程能完整跑通
            self._ser_err += 1
            rospy.logwarn('[炮串口] 无炮调试模式，跳过「%s」：%s（未连接炮串口）' % (name, hex_str))
            return False
        try:
            ret = ser.write(cmd)
            cost = (rospy.get_time() - t0) * 1000.0
            self._ser_ok += 1
            rospy.loginfo('[炮串口] %s 下发成功：%s（write 返回 %s，耗时 %.2f ms，累计成功 %d / 失败 %d）' % (
             name, hex_str, ret, cost, self._ser_ok, self._ser_err))
            return True
        except Exception as exc:
            cost = (rospy.get_time() - t0) * 1000.0
            self._ser_err += 1
            rospy.logerr_throttle(1.0, '[炮串口] %s 下发失败：%s（耗时 %.2f ms，累计失败 %d）：%s' % (
             name, hex_str, cost, self._ser_err, exc))
            return False

    def _shoot_sequence(self, event=None, skip_fire=False):
        """开炮收尾序列：延迟 2 秒等底盘彻底停稳后开炮，再转场到后续目标点。

        由 oneshot Timer 触发，运行在 rospy 定时器线程而非 /object_position 回调线程，
        因此这里的 sleep / 阻塞式 goto 不会阻塞检测帧的消费。
        skip_fire=True 供单靶超时兜底使用：不写炮串口，只做停车与转场。
        """
        global case
        global start_case1
        self._shoot_timer = None
        self._transitioning = True
        try:
            self._stop_base()
            if skip_fire:
                aim_event(STAGE_TARGET1_ALIGN, 'SKIP_TIMEOUT', self._shoot_fields)
            else:
                self._fire('开炮', FIRE_CMD_SHOOT)
                aim_event(STAGE_TARGET1_ALIGN, 'SHOOT', self._shoot_fields + (('hits', AIM_CONFIRM_FRAMES),))
                rospy.sleep(0.15)
                self._fire('上膛', FIRE_CMD_RELOAD)
            # 第一次射击任务完成：先后退 80 cm（参数 ~transition_back_dist）、再右转 90 度
            # （车头转为朝 -Y），然后才开始导航
            if not self._transition_back_off('第一靶后'):
                return
            # 过渡点转场（还原 goalList 的贴墙折线）：先直退到贴墙通道，
            # 再沿墙平移到下一靶同高度，最后直进下一靶，车体全程平行于挡板。
            # 过渡点的 x 与到达朝向都取 goals[4]：x=goals[4][0]、yaw=goals[4][2]，
            # 让这两段保持过渡点自己的朝向，不再被下一靶的 yaw 覆盖。
            # 逐段检查返回值：任一段失败即停车终止，绝不继续发下一个航点。
            if len(goals) < 6:
                rospy.logerr('[转场] goalList 至少需要 6 项（索引 4/5 为贴墙过渡点），'
                             '当前只有 %d 项，终止转场' % len(goals))
                self._nav_fail_stop('第一靶转场', None, 'goalList 缺少过渡点')
                return
            wall_x12 = goals[4][0]
            wall_yaw12 = goals[4][2]
            # 通道两段走 _goto_channel：单段只给 corridor_timeout_sec（15 s）预算，
            # 到点再用 TF 复核精度。原来走 60 s 预算，实测卡死时会白等满 60 s 才放弃。
            if not self._goto_channel(wall_x12, goals[0][1], wall_yaw12,
                                      '贴墙通道（1→2 第一段）'):
                return
            if not self._goto_channel(wall_x12, goals[1][1], wall_yaw12,
                                      '沿墙平移（1→2 第二段）'):
                return
            if not self._goto_checked(goals[1], '第二靶点 goals[1]'):
                return
            rospy.sleep(1)
            case = 1
            start_case1 = rospy.get_time()
            aim_next(STAGE_TARGET1_ALIGN, 'done')
        finally:
            self._transitioning = False
        return

    def _target2_finish_sequence(self, event=None, skip_fire=False):
        """第二靶（旋转靶）开炮与转场：在定时器线程执行，避免阻塞 /ar_pose_marker 回调。

        case 在触发帧内已置为 2，但两次导航共十余秒；若留在回调线程内执行，
        会阻塞订阅队列，后续 AR 帧堆积并被当作实时数据使用。
        skip_fire=True 供单靶超时兜底使用：不写炮串口，只做转场。
        """
        global start_case2
        self._finish_timer = None
        self._transitioning = True
        try:
            if skip_fire:
                # 正常开火路径在触发帧内已 _stop_base()；超时跳过路径没经过触发帧，
                # 这里补停一次，避免带着瞄准转向的残余角速度进转场导航
                self._stop_base()
                aim_event(STAGE_TARGET2_ALIGN, 'SKIP_TIMEOUT', ())
            else:
                # 触发帧内已 _stop_base() 停稳（且 aim_enabled=False 后无新速度指令），
                # 这里再停一次等于多等 0.25 s，旋转靶会多转过约 6°，开火时机对不上
                rospy.sleep(AR1_FIRE_DELAY_SEC)
                self._fire('开炮', FIRE_CMD_SHOOT)
                rospy.sleep(AR1_RELOAD_DELAY_SEC)
                self._fire('上膛', FIRE_CMD_RELOAD)
            rospy.sleep(AR1_TRANSITION_DELAY_SEC)
            # 第二次射击任务完成：先后退 88 cm（参数 ~transition_back_dist_2，
            # 比第一靶的 0.80 m 多 8 cm）、再右转 90 度，然后才开始导航
            if not self._transition_back_off('第二靶后', self.transition_back_dist_2):
                return
            # 同第一靶：直退 → 沿墙平移 → 直进第三靶；失败即停车终止
            # 过渡点 x 与朝向同样取 goals[5]（x=goals[5][0]、yaw=goals[5][2]）
            if len(goals) < 6:
                rospy.logerr('[转场] goalList 至少需要 6 项（索引 4/5 为贴墙过渡点），'
                             '当前只有 %d 项，终止转场' % len(goals))
                self._nav_fail_stop('第二靶转场', None, 'goalList 缺少过渡点')
                return
            wall_x23 = goals[5][0]
            wall_yaw23 = goals[5][2]
            # 同第一靶：通道段用 corridor_timeout_sec 预算 + 到点精度复核
            if not self._goto_channel(wall_x23, goals[1][1], wall_yaw23,
                                      '贴墙通道（2→3 第一段）'):
                return
            if not self._goto_channel(wall_x23, goals[2][1], wall_yaw23,
                                      '沿墙平移（2→3 第二段）'):
                return
            if not self._goto_checked(goals[2], '第三靶点 goals[2]'):
                return
            rospy.sleep(AR1_POST_NAV_DELAY_SEC)
        except Exception as exc:
            rospy.logerr('[第二靶] 开炮/转场异常：%s' % exc)
        finally:
            self._aim_hits = 0
            self.orbit_t2.clear()
            self._fine_tune_stall = 0
            self._fine_tune_last_err = None
            self.reset_t2_track()
            if self._nav_abort:
                # 转场失败已停车：不得重新打开瞄准、也不重置靶3计时，
                # 否则车停在通道半路，下一帧 AR 数据就会继续瞄准/开炮
                self.aim_enabled = False
            else:
                self.aim_enabled = True
                # 第三靶的计时从「转场到位、开始瞄准」算起，不能把这段导航算进去
                start_case2 = rospy.get_time()
            self._transitioning = False
        return

    def _target3_finish_sequence(self, event=None, skip_fire=False):
        """第三靶（移动靶）开炮与收尾：同样放定时器线程，开炮后不再占用 AR 回调。

        skip_fire=True 供单靶超时兜底使用：不写炮串口，只停车 + 终点导航。
        """
        self._finish_timer = None
        self._transitioning = True
        try:
            if skip_fire:
                # 同第二靶：超时跳过路径必须自己停车
                self._stop_base()
                aim_event(STAGE_TARGET3_ALIGN, 'SKIP_TIMEOUT', ())
            else:
                # 同上：触发帧已停稳，重复停车会让实际出膛时刻比 lead_sec 里的
                # AR2_STOP_DELAY_SEC 再多 0.25 s，提前量直接偏出弹道
                rospy.sleep(AR2_FIRE_DELAY_SEC)
                self._fire('开炮', FIRE_CMD_SHOOT)
                rospy.sleep(AR2_RELOAD_DELAY_SEC)
                self._fire('上膛', FIRE_CMD_RELOAD)
            if not self.goto(goals[3]):
                # 终点导航失败就停车结束，不再执行终点位移，避免在错误位置继续跑
                self._nav_fail_stop('终点 goals[3]', goals[3])
                return
            self.end()
            if AUTO_FLOW:
                # 结束播报同样走参数与统一的等待上限（不超过 20 s 判停红线）
                self.speak_and_wait(SPEECH_END, marker=SPEECH_END, timeout=SPEECH_WAIT_SEC)
            rospy.sleep(1)
        except Exception as exc:
            rospy.logerr('[第三靶] 开炮/收尾异常：%s' % exc)
        finally:
            self._transitioning = False
        return

    def start_target_watchdog(self):
        """启动单靶超时兜底：2 Hz 检查当前靶耗时，超限就放弃该靶、转下一环节。

        为什么必须有：任何一靶卡住（丢帧、底盘卡死区、识别串号）都会一路耗到裁判的
        「20 s 无状态变化」红线，一旦被判停，后续到达分、打靶分、终点分全部归零。
        主动放弃只丢当前这一靶的 15 分，其余分数保住。
        """
        if self._target_watchdog is not None:
            return
        self._target_watchdog = rospy.Timer(rospy.Duration(0.5), self._target_watchdog_cb)
        rospy.loginfo('[超时兜底] 单靶上限 %.1f s（参数 ~target_timeout_sec）' % TARGET_TIMEOUT_SEC)
        return

    def _target_watchdog_cb(self, event=None):
        global case
        # 转场/开炮序列执行中、或瞄准被显式关闭时，计时没有意义
        # 导航失败已停车终止时同样直接返回：兜底不能再触发一次转场
        if self._nav_abort or self._transitioning or not self.aim_enabled:
            return
        if self._shoot_timer is not None or self._finish_timer is not None:
            return
        began = {0: start_case0, 1: start_case1, 2: start_case2}.get(case)
        if began is None:
            return
        elapsed = rospy.get_time() - began
        if elapsed < TARGET_TIMEOUT_SEC:
            return
        rospy.logwarn('[超时兜底] case=%d 已耗时 %.1f s（上限 %.1f s），放弃本靶并转下一环节；'
                      '本靶不打，后续到达分/终点分保留' % (case, elapsed, TARGET_TIMEOUT_SEC))
        self._transitioning = True
        try:
            if case == 0:
                # 关掉固定靶回调，否则转场导航期间它还会继续发转向指令
                self.find_cb_executed = True
                self._shoot_sequence(skip_fire=True)
            elif case == 1:
                # 与正常开炮路径一致：先关瞄准，避免转场途中继续用旧位姿转向；
                # _target2_finish_sequence 的 finally 会重新打开并重置靶3 计时
                self.aim_enabled = False
                case = 2
                self._target2_finish_sequence(skip_fire=True)
            else:
                self.aim_enabled = False
                case = 3
                self._target3_finish_sequence(skip_fire=True)
        finally:
            self._transitioning = False
        return

    def ar_cb(self, data):
        global Max_y
        global Min_y
        global ar_x_0
        global ar_x_0_abs
        global ar_y_0
        global case
        global target_id1
        global target_id2
        ar_markers = data
        cur_t = rospy.get_time()
        if not self.aim_enabled:
            return
        else:
            if case in (1, 2):
                aim_report('ar_scan', 'scan', 'DETECT', (
                 (
                  'ids', (',').join([str(m.id) for m in data.markers])),
                 (
                  'n_markers', len(data.markers)),
                 (
                  'track_id', target_id1 if case == 1 else target_id2)))
            for marker in data.markers:
                if marker.id == target_id1 and case == 1:
                    ar_x_0 = AR_DX_SIGN * marker.pose.pose.position.x
                    ar_y_0 = marker.pose.pose.position.y
                    aim_dx = ar_x_0 - AR1_AIM_OFFSET_M
                    aim_dist = self._marker_range(marker)
                    aim_dx, aim_dist, can_fire, orb = self._orbit_aim(self.orbit_t2, aim_dx, ar_y_0, aim_dist)
                    aim_dx_abs = abs(aim_dx)
                    aim_ang = self._aim_bearing(aim_dx, aim_dist)
                    in_fine_zone = AR1_FIRE_TOL_M < aim_dx_abs < Yaw_th
                    if in_fine_zone:
                        if self._fine_tune_last_err is not None and aim_dx_abs > self._fine_tune_last_err - AIM_FINE_TUNE_PROGRESS_M:
                            self._fine_tune_stall += 1
                        else:
                            self._fine_tune_stall = 0
                        self._fine_tune_last_err = aim_dx_abs
                    else:
                        self._fine_tune_stall = 0
                        self._fine_tune_last_err = None
                    # 降级开火只允许在残余误差 ≤ AR1_DEGRADED_FIRE_MAX_M 时使用：
                    # 停滞满帧但残差仍大，说明底盘卡在死区或圆心估计在抖，此时开炮必空
                    aim_stalled = in_fine_zone and can_fire and self._fine_tune_stall >= AIM_FINE_TUNE_MAX_STALL
                    aim_saturated = aim_stalled and aim_dx_abs <= AR1_DEGRADED_FIRE_MAX_M
                    aim_refused = aim_stalled and aim_dx_abs > AR1_DEGRADED_FIRE_MAX_M
                    gate_y = ar_y_0
                    if orb['valid'] and orb['center_dy'] is not None:
                        gate_y = orb['center_dy']
                    fields = (
                     (
                      'dx', ar_x_0), ('dx_eff', aim_dx), ('aim_off', AR1_AIM_OFFSET_M),
                     (
                      'dy', ar_y_0), ('dist', aim_dist), ('aim_deg', math.degrees(aim_ang)),
                     (
                      'orb_n', orb['n']), ('orb_r', orb['radius']),
                     (
                      'orb_cov', orb['coverage']),
                     (
                      'orb_ph', math.degrees(orb['phase_mean'] if orb['phase_mean'] is not None else 0.0)),
                     (
                      'x_tol', Yaw_th), ('y_min', Min_y), ('y_max', Max_y),
                     (
                      'rot_speed', AIM_ROTATE_SPEED),
                     (
                      'fire_tol', AR1_FIRE_TOL_M), ('can_fire', can_fire), ('sign', AR_DX_SIGN),
                     (
                      'ft_stall', self._fine_tune_stall), ('sat', aim_saturated))
                    if aim_dx_abs >= Yaw_th:
                        self._aim_hits = 0
                        wz = self._turn_odom_rad(aim_ang, max_speed=AIM_ROTATE_SPEED, max_deg=AIM_ROTATE_MAX_DEG, tol_deg=AR_AIM_TURN_TOL_DEG, rate_hz=AR_AIM_TURN_RATE_HZ)
                        aim_report(STAGE_TARGET2_ALIGN, 'ar1', 'ROTATE', fields + (('wz', wz),))
                    elif not Min_y <= gate_y <= Max_y:
                        self._aim_hits = 0
                        self._stop_base()
                        aim_report(STAGE_TARGET2_ALIGN, 'ar1', 'WAIT_DIST', fields)
                    elif not can_fire and aim_dx_abs <= AIM_ORBIT_EARLY_CORRECT_M:
                        self._aim_hits = 0
                        self._stop_base()
                        aim_report(STAGE_TARGET2_ALIGN, 'ar1', 'COLLECT', fields)
                    elif aim_refused:
                        # 停滞但残差过大：拒绝开火，继续闭环细调，并重置停滞计数重新累计，
                        # 避免每帧都走同一条告警却始终不开炮
                        self._aim_hits = 0
                        self._fine_tune_stall = 0
                        wz = self._turn_odom_rad(aim_ang, max_speed=AIM_ROTATE_SPEED, tol_deg=AR_AIM_TURN_TOL_DEG, rate_hz=AR_AIM_TURN_RATE_HZ)
                        aim_report(STAGE_TARGET2_ALIGN, 'ar1', 'NO_FIRE_RESIDUAL',
                                   fields + (('degraded_cap', AR1_DEGRADED_FIRE_MAX_M), ('wz', wz)))
                    elif aim_dx_abs <= AR1_FIRE_TOL_M or aim_saturated:
                        self._stop_base()
                        self._aim_hits += 1
                        if self._aim_hits < AIM_CONFIRM_FRAMES:
                            aim_report(STAGE_TARGET2_ALIGN, 'ar1', 'FIRE_READY', fields + (('hits', self._aim_hits),))
                            continue
                        self._aim_hits = 0
                        if aim_saturated and aim_dx_abs > AR1_FIRE_TOL_M:
                            aim_event(STAGE_TARGET2_ALIGN, 'SHOOT_DEGRADED', fields + (('residual_dx', aim_dx),))
                        aim_event(STAGE_TARGET2_ALIGN, 'SHOOT', fields + (('hits', AIM_CONFIRM_FRAMES),))
                        case = 2
                        aim_next(STAGE_TARGET2_ALIGN, 'done', [m.id for m in data.markers])
                        self.orbit_t2.clear()
                        self._fine_tune_stall = 0
                        self._fine_tune_last_err = None
                        self.reset_t2_track()
                        # 开炮 + 两次导航共十余秒，移交定时器线程，避免阻塞 /ar_pose_marker 回调
                        self.aim_enabled = False
                        self._finish_timer = rospy.Timer(rospy.Duration(0.01), self._target2_finish_sequence, oneshot=True)
                        # case 已在本帧循环内改为 2，而本帧 AR 数据是十余秒前（上面两次 goto）
                        # 的旧观测；若继续遍历本帧剩余 marker，会立即进入 target3 分支并用旧位姿
                        # 判定并累计确认帧，导致车未到位就误开炮。
                        # 结束本次回调，第三靶必须等新一帧 AR 数据。
                        return
                    else:
                        self._aim_hits = 0
                        wz = self._turn_odom_rad(aim_ang, max_speed=AIM_ROTATE_SPEED, tol_deg=AR_AIM_TURN_TOL_DEG, rate_hz=AR_AIM_TURN_RATE_HZ)
                        aim_report(STAGE_TARGET2_ALIGN, 'ar1', 'FINE_TUNE', fields + (('wz', wz),))
                if marker.id == target_id2 and case == 2:
                    ar_x_0 = AR_DX_SIGN * marker.pose.pose.position.x
                    aim_dist = self._marker_range(marker)
                    ok_frame, why = self._ar2_frame_ok(ar_x_0, aim_dist, cur_t)
                    if not ok_frame:
                        # 不可信帧既不参与速度估计也不累计开火确认，否则单帧串号会直接开炮。
                        # 这里只发一帧零速（不发 _stop_base 的 5 帧），避免拒帧时阻塞回调 0.25 s
                        self._aim_hits = 0
                        self.pub.publish(Twist())
                        aim_report(STAGE_TARGET3_ALIGN, 'ar2', 'REJECT_FRAME', (
                            ('dx', ar_x_0), ('dist', aim_dist), ('why', why),
                            ('dist_min', AR2_MIN_DIST_M), ('dist_max', AR2_MAX_DIST_M)))
                        continue
                    vx, vx_n, vx_held = self.estimate_t2_vx(ar_x_0, cur_t, aim_dist)
                    lead = 0.0
                    # 飞行时间按实测距离动态换算（不低于原固定值，避免提前量反而变小）
                    flight_sec = max(AR2_FLIGHT_TIME, aim_dist / max(PROJECTILE_SPEED_MPS, 1.0))
                    lead_sec = AR2_STOP_DELAY_SEC + AR2_FIRE_DELAY_SEC + flight_sec
                    if AR2_LEAD_ENABLE and (vx_n >= AR2_VX_MIN_SAMPLES or vx_held):
                        lead = max(-AR2_LEAD_MAX_M, min(AR2_LEAD_MAX_M, vx * lead_sec))
                    aim_dx = ar_x_0 - AR2_AIM_OFFSET_M + lead
                    ar_x_0_abs = abs(aim_dx)
                    aim_ang = self._aim_bearing(aim_dx, aim_dist)
                    fields = (('dx', ar_x_0), ('dx_eff', aim_dx), ('aim_off', AR2_AIM_OFFSET_M),
                     (
                      'lead', lead), ('lead_sec', lead_sec), ('vx', vx), ('vx_n', vx_n), ('vx_hold', vx_held),
                     (
                      'dist', aim_dist), ('aim_deg', math.degrees(aim_ang)),
                     (
                      'x_tol', Yaw_th1), ('rot_speed', AIM_ROTATE_SPEED),
                     (
                      'fire_tol', AR2_FIRE_TOL_M), ('sign', AR_DX_SIGN))
                    if ar_x_0_abs <= AR2_FIRE_TOL_M:
                        clear, blocker = self._ar2_blast_clear(data.markers, marker, aim_ang)
                        if not clear:
                            # 导弹道方向还有非目标靶：挂起开火，等错开后重新确认
                            self._aim_hits = 0
                            self.pub.publish(Twist())
                            aim_report(STAGE_TARGET3_ALIGN, 'ar2', 'WAIT_CLEAR', fields + (
                                ('blocker_id', blocker[0]),
                                ('blocker_deg', math.degrees(blocker[2])),
                                ('blocker_diff_deg', math.degrees(blocker[1])),
                                ('clear_deg', math.degrees(AR2_SAFE_ANGLE_RAD))))
                            continue
                        self._stop_base()
                        self._aim_hits += 1
                        if self._aim_hits < AR2_CONFIRM_FRAMES:
                            aim_report(STAGE_TARGET3_ALIGN, 'ar2', 'FIRE_READY', fields + (('hits', self._aim_hits),))
                            continue
                        self._aim_hits = 0
                        aim_event(STAGE_TARGET3_ALIGN, 'SHOOT', fields + (('hits', AR2_CONFIRM_FRAMES),))
                        case = 3
                        aim_next(STAGE_TARGET3_ALIGN, 'done', [m.id for m in data.markers])
                        # 开炮 + 终点导航 + 播报移交定时器线程；同时修正原先调用全局 navi 的耦合
                        self.aim_enabled = False
                        self._finish_timer = rospy.Timer(rospy.Duration(0.01), self._target3_finish_sequence, oneshot=True)
                        return
                    else:
                        self._aim_hits = 0
                        wz = self._turn_odom_rad(aim_ang, max_speed=AIM_ROTATE_SPEED, tol_deg=AR_AIM_TURN_TOL_DEG, rate_hz=AR_AIM_TURN_RATE_HZ)
                        # 转向会整体平移横向偏差（2 m 处 1° ≈ 0.035 m），旧跳变基准立即失效
                        self._ar2_prev = None
                        aim_report(STAGE_TARGET3_ALIGN, 'ar2', 'FINE_TUNE', fields + (('wz', wz),))

            return

    def target_id1_callback(self, msg):
        global target_id1
        target_id1 = msg.data
        rospy.loginfo('收到旋转靶编号（算术结果）: %d', target_id1)
        return

    def target_id2_callback(self, msg):
        global target_id2
        target_id2 = msg.data
        rospy.loginfo('收到移动靶编号（水果编号）: %d', target_id2)
        return

    @staticmethod
    def _vision_id_or_default(value, default, name):
        """识别编号取值：合法返回 (int, True)，缺失或非法返回 (默认值, False)。

        VLM 偶尔返回 null、空串或带单位的字符串，直接 int() 会抛异常把整局带崩，
        所以把「转 int」这一步统一收口在这里，两种结果都不抛异常。
        """
        if value is None:
            return int(default), False
        try:
            return int(value), True
        except (TypeError, ValueError):
            rospy.logwarn('[识别兜底] %s 非法（%r），改用默认 %d' % (name, value, int(default)))
            return int(default), False

    def apply_vision_targets(self, data):
        """把识别结果写入两个全局靶位编号并发布到话题：
        旋转靶编号 = 算术运算结果(answer)，移动靶编号 = 水果编号(code)。

        识别失败不再中断整局：结果缺失、缺字段或数值非法时，对应编号退回
        ~vision_default_rotate_id / ~vision_default_move_id（默认旋转靶 2、移动靶 8），
        并打 WARN 区分「真实识别」与「默认兜底」。本方法恒返回 True。
        """
        global target_id1
        global target_id2
        answer = data.get('answer') if data else None
        code = data.get('code') if data else None
        target_id1, got1 = self._vision_id_or_default(
         answer, VISION_DEFAULT_ROTATE_ID, '旋转靶（算术结果）')
        target_id2, got2 = self._vision_id_or_default(
         code, VISION_DEFAULT_MOVE_ID, '移动靶（水果编号）')
        self.target_id1_pub.publish(Int32(data=target_id1))
        self.target_id2_pub.publish(Int32(data=target_id2))
        rospy.loginfo('旋转靶编号（%s）：%d' % ('算术结果' if got1 else '默认兜底', target_id1))
        rospy.loginfo('移动靶编号（%s）：%d（%s）' % (
         '水果编号' if got2 else '默认兜底', target_id2,
         (data.get('fruit') if data else None) or ''))
        if not (got1 and got2):
            rospy.logwarn('[识别兜底] 本次未拿到完整识别结果（算术结果=%s，水果编号=%s），'
                          '已用默认编号继续：旋转靶 %d 号、移动靶 %d 号' % (
                              answer, code, target_id1, target_id2))
        return True

    def _amcl_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not self.amcl_ready:
            rospy.loginfo('AMCL 定位：x=%.2f y=%.2f' % (p.x, p.y))
        self.amcl_ready = True
        # 缓存 map 位姿与收包时刻：到点复核优先用 TF，这里的缓存只用于日志与健康检查
        self.amcl_xy = (p.x, p.y)
        self.amcl_rx_t = rospy.get_time()
        try:
            self.amcl_yaw = transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        except Exception:
            self.amcl_yaw = None
        return

    def _tts_done_cb(self, msg):
        """播报结束回调：记录本次播报文本并置位完成事件"""
        self.tts_last_text = msg.data or ''
        self.tts_done_event.set()
        rospy.loginfo('收到播报完成事件：%s' % self.tts_last_text)
        return

    def arm_tts_wait(self):
        """在触发语音录制前清空事件，避免拿到上一轮残留的完成事件（竞态）"""
        self.tts_done_event.clear()
        self.tts_last_text = ''
        return

    def speak_and_wait(self, text, marker=None, timeout=30.0, wait_conn=5.0):
        """播报一条语音，并等待 tts_subscribe 真正播放结束。
        marker 用于在 /tts_done 事件里匹配本次播报（默认取整句文本）。
        返回 True 表示确认播放完成；超时/无 TTS 时返回 False，由调用方兜底。
        """
        if not hasattr(self, 'tts_sub'):
            rospy.logwarn('TTS 订阅未启用，跳过播报：%s' % text)
            return False
        self.arm_tts_wait()
        deadline = rospy.get_time() + wait_conn
        while self.arrive_pub.get_num_connections() == 0 and rospy.get_time() < deadline and not rospy.is_shutdown():
            rospy.sleep(0.1)

        rospy.loginfo('语音播报：%s' % text)
        self.arrive_pub.publish(String(data=text))
        return self.wait_broadcast_done(marker or text, timeout=timeout)

    def wait_broadcast_done(self, marker='比赛开始', timeout=30.0):
        """等「本局开始」的播报真正播放完。
        必须等带 marker 的事件，避免把识别阶段的播报误当成本局开始播报；
        超时则返回 False，由调用方决定兜底策略。
        """
        start_t = rospy.get_time()
        while not rospy.is_shutdown() and rospy.get_time() - start_t < timeout:
            if not self.tts_done_event.is_set():
                rospy.sleep(0.1)
                continue
            self.tts_done_event.clear()
            text = self.tts_last_text
            if text.startswith('ERROR:'):
                rospy.logwarn('TTS 播报失败：%s' % text)
                if marker in text:
                    return False
                continue
            if marker in text:
                rospy.loginfo('本局播报完成：%s' % text)
                return True
            rospy.loginfo('忽略其它播报完成事件：%s' % text)

        rospy.logwarn('等待本局播报完成超时（%.0f 秒）' % timeout)
        return False

    def set_pose(self, p):
        if self.move_base is None:
            return False
        else:
            x, y, th = p
            pose = PoseWithCovarianceStamped()
            pose.header.stamp = rospy.Time.now()
            pose.header.frame_id = 'map'
            pose.pose.pose.position.x = x
            pose.pose.pose.position.y = y
            q = transformations.quaternion_from_euler(0.0, 0.0, th / 180.0 * pi)
            pose.pose.pose.orientation.x = q[0]
            pose.pose.pose.orientation.y = q[1]
            pose.pose.pose.orientation.z = q[2]
            pose.pose.pose.orientation.w = q[3]
            pose.pose.covariance[0] = 0.25
            pose.pose.covariance[7] = 0.25
            pose.pose.covariance[35] = 0.0685
            self.set_pose_pub.publish(pose)
            return True
            return

    def _done_cb(self, status, result):
        rospy.loginfo('navigation done! status:%d result:%s' % (status, result))
        return

    def _active_cb(self):
        rospy.loginfo('[Navi] navigation has be actived')
        return

    def _feedback_cb(self, feedback):
        msg = feedback
        return

    def rotate(self, angle_deg=-90.0, speed=0.6):
        """原地旋转指定角度（默认 -90 度，即顺时针 90 度）：按角速度积分控制，转完立即停车"""
        speed = abs(float(speed))
        angle_deg = float(angle_deg)
        if speed <= 0.0 or angle_deg == 0.0:
            return False
        duration = abs(angle_deg) * pi / 180.0 / speed
        direction = 1.0 if angle_deg >= 0 else -1.0
        msg = Twist()
        msg.angular.z = direction * speed
        rate = rospy.Rate(20)
        end_t = rospy.get_time() + duration
        rospy.loginfo('[底盘] 原地旋转 %.0f 度（角速度 %.2f rad/s，约 %.1f 秒）' % (
         angle_deg, speed, duration))
        while rospy.get_time() < end_t and not rospy.is_shutdown():
            self.pub.publish(msg)
            rate.sleep()

        self.pub.publish(Twist())
        rospy.sleep(0.3)
        rospy.loginfo('[底盘] 旋转完成，已停车')
        return True

    @staticmethod
    def _status_name(state):
        """move_base 目标状态码转名字，失败日志里直接看出卡在哪一步"""
        names = {
            GoalStatus.PENDING: 'PENDING',
            GoalStatus.ACTIVE: 'ACTIVE',
            GoalStatus.PREEMPTED: 'PREEMPTED',
            GoalStatus.SUCCEEDED: 'SUCCEEDED',
            GoalStatus.ABORTED: 'ABORTED',
            GoalStatus.REJECTED: 'REJECTED',
            GoalStatus.PREEMPTING: 'PREEMPTING',
            GoalStatus.RECALLING: 'RECALLING',
            GoalStatus.RECALLED: 'RECALLED',
            GoalStatus.LOST: 'LOST',
        }
        return names.get(state, 'UNKNOWN')

    def _map_pose(self, timeout=0.2):
        """实时查 map -> base_link 位姿：返回 (x, y, yaw, stamp_age) 或 None。

        不用 /amcl_pose 缓存（AMCL 有 update_min_d/update_min_a 节流，微调期间不更新）；
        同时要求 TF 戳年龄 <= nav_tf_max_age：拿到几秒前的旧 TF，即使坐标恰好接近目标，
        也不能算到达。
        """
        if self.tf_buffer is None:
            return None
        for base in ('base_link', 'base_footprint'):
            try:
                tr = self.tf_buffer.lookup_transform('map', base, rospy.Time(0),
                                                     rospy.Duration(timeout))
            except Exception:
                continue
            age = (rospy.Time.now() - tr.header.stamp).to_sec()
            if not tf_pose_age_ok(age, self.nav_tf_max_age):
                rospy.logwarn_throttle(2.0, '[定位复核] map->%s 的 TF 已过期 %.2f s（上限 %.2f s）：'
                                            '本次不参与判断' % (base, age, self.nav_tf_max_age))
                return None
            t = tr.transform.translation
            q = tr.transform.rotation
            try:
                yaw = transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
            except Exception:
                yaw = 0.0
            return (t.x, t.y, yaw, age)
        return None

    def _arrive_error(self, p):
        """复核到位误差：返回 (距离 m, 航向误差 rad, 位姿年龄 s)；定位不可用返回 None"""
        pose = self._map_pose()
        if pose is None:
            return None
        x, y, yaw, age = pose
        dist = math.hypot(x - p[0], y - p[1])
        dyaw = abs(self._normalize_angle(p[2] / 180.0 * pi - yaw))
        return dist, dyaw, age

    def _arrive_desc(self, p):
        """到位误差描述串，直接拼进成功日志"""
        err = self._arrive_error(p)
        if err is None:
            return '，map->base_link 位姿不可用，未复核到位误差'
        return '，实测误差 距离 %.3f m / 航向 %.3f rad（位姿 %.2f s 前）' % (err[0], err[1], err[2])

    def _stopped(self, now):
        """车是否真的停住：/odom 三轴速度同时低于阈值，且数据新鲜。

        只读已有的 odom_twist，不引入新状态；/odom 过期时一律按「没停」处理，
        不允许拿几秒前的零速当现在停稳。
        """
        with self._snap_lock:
            twist = self.odom_twist
            twist_t = self.odom_twist_t
        if twist_t is None or now - twist_t > self.nav_odom_max_age:
            return False
        return (abs(twist[0]) < SOFT_STOP_VX and abs(twist[1]) < SOFT_STOP_VX
                and abs(twist[2]) < SOFT_STOP_WZ)

    def _wait_settled(self, deadline):
        """等车真正停稳：连续 nav_settle_hold 秒「里程计新鲜 + 速度低于阈值」，且不超航点截止时间。

        数据断流、header.stamp 不推进、/odom_valid=False、任何一次速度超限，都会把
        连续计时清零重新攒——不允许「一帧零速」冒充停稳，更不允许停稳没确认就返回成功。
        """
        self._settle.reset()
        while not rospy.is_shutdown():
            now = rospy.get_time()
            if not within_budget(deadline, now):
                rospy.logwarn('[停稳] 航点预算已用尽，仍未确认停稳：%s' % self._settle.last_reason)
                return False
            odom_ok, odom_reason = self._odom_health(now)
            if not odom_ok:
                # 里程计不可信时既不能判停稳，也不能继续下一段
                self._settle.fail('里程计异常：%s' % odom_reason)
                rospy.logwarn('[停稳] 里程计异常：%s' % odom_reason)
                return False
            with self._snap_lock:
                twist = self.odom_twist
                twist_t = self.odom_twist_t
                advances = self.odom_stamp_advances
                valid = self.odom_valid
                valid_t = self.odom_valid_rx_t
            if valid is not None and valid_t is not None and now - valid_t > 1.0:
                # 状态话题本身停更：不能拿几秒前的 True 当「现在有效」
                valid = False
            if self._settle.update(now, twist, twist_t, valid, advances):
                rospy.loginfo('[停稳] %s（vx=%.3f vy=%.3f wz=%.3f，里程计 %.2f s 前）' % (
                    self._settle.last_reason, twist[0], twist[1], twist[2],
                    (now - twist_t) if twist_t is not None else -1.0))
                return True
            rospy.sleep(0.05)
        return False

    def _nav_diag(self, p, deadline):
        """导航实时诊断（约 2 Hz）：目标/当前位置/误差/指令速度/实际速度/定位年龄/剩余时间

        返回当前到目标的位置误差（米），定位不可用时返回 None：调用方用它做卡死判定。
        """
        pose = self._map_pose(timeout=0.05)
        # AMCL 消息年龄单独给出：它和 TF 年龄差得多，说明 AMCL 因 update_min_d/
        # update_min_a 节流没更新，此时只能信 TF，不能拿 /amcl_pose 复核
        amcl_age = -1.0 if self.amcl_rx_t is None else max(0.0, rospy.get_time() - self.amcl_rx_t)
        amcl_txt = 'AMCL=-' if amcl_age < 0 else 'AMCL=%.2f s' % amcl_age
        dist = None
        if pose is None:
            cur_txt = '当前 定位不可用'
            err_txt = '误差 -'
            age_txt = '定位年龄 无 TF'
        else:
            x, y, yaw, age = pose
            dist = math.hypot(x - p[0], y - p[1])
            dyaw = abs(self._normalize_angle(p[2] / 180.0 * pi - yaw))
            cur_txt = '当前 x=%.3f y=%.3f yaw=%.2f' % (x, y, yaw)
            err_txt = '位置误差=%.3f m 航向误差=%.3f rad' % (dist, dyaw)
            age_txt = '定位年龄 TF=%.2f s' % age
        with self._snap_lock:
            last_cmd = self.cmd_vel_rx[-1] if self.cmd_vel_rx else None
            cmd_samples = list(self.cmd_vel_rx)
            twist = self.odom_twist
            twist_t = self.odom_twist_t
        now = rospy.get_time()
        if last_cmd is None:
            cmd_txt = '指令速度 无 /cmd_vel'
        else:
            cmd_txt = '指令速度 vx=%.2f vy=%.2f wz=%.2f（%.2f s 前）' % (
                last_cmd[1], last_cmd[2], last_cmd[3], max(0.0, now - last_cmd[0]))
        if twist_t is None:
            act_txt = '实际速度 无 /odom'
        else:
            act_txt = '实际速度 vx=%.2f vy=%.2f wz=%.2f（%.2f s 前）' % (
                twist[0], twist[1], twist[2], max(0.0, now - twist_t))
        rospy.loginfo('[NAV] 目标 x=%.3f y=%.3f | %s | %s | %s | %s | %s %s | 剩余 %.1f s' % (
            p[0], p[1], cur_txt, err_txt, cmd_txt, act_txt, age_txt, amcl_txt,
            max(0.0, deadline - now)))
        # 速度指令更新频率：底盘 cmd_last_time=250 ms，超过就自动停车，
        # 表现为「走一下停一下」、原地旋转极慢，最后把 move_base 的振荡计时走满。
        # 只取最近 3 s 的样本，避免把启动阶段 navi.py 自己发的停车指令算进来。
        recent = [c for c in cmd_samples if now - c[0] <= 3.0]
        if len(recent) >= 2:
            intervals = [recent[i][0] - recent[i - 1][0]
                         for i in range(1, len(recent))
                         if recent[i][0] > recent[i - 1][0]]
            if intervals:
                avg_dt = sum(intervals) / float(len(intervals))
                max_dt = max(intervals)
                freq = 1.0 / avg_dt if avg_dt > 1e-6 else 0.0
                rospy.loginfo('[CMD诊断] 指令频率=%.2f Hz 平均间隔=%.3f s 最大间隔=%.3f s 样本=%d' % (
                    freq, avg_dt, max_dt, len(recent)))
                if max_dt > 0.25:
                    rospy.logwarn_throttle(2.0,
                        '[CMD诊断] 速度指令最大间隔 %.3f s 超过底盘 cmd_last_time=250 ms，'
                        '底盘会中途自动停车，需降低 DWA 计算负载或排查控制循环丢拍' % max_dt)
        return dist

    def _nav_fail_stop(self, tag, p=None, reason=None):
        """导航失败保护：取消目标 → 停车 → 置中止标志。

        置标志后 _goto_checked 一律不再发目标，定时器与 finally 也不能推进流程，
        避免「入口失败还去出口」「转场失败停在半路又继续瞄准开炮」。
        """
        global case
        self._nav_abort = True
        self.cancel()
        self._stop_base()
        rospy.sleep(0.2)
        rospy.logerr('[转场] %s 失败（%s%s）：已取消导航目标并停车，终止后续转场，不再发送下一航点' % (
            tag, p if p is not None else '-', ('，' + reason) if reason else ''))
        self.aim_enabled = False
        case = 3
        return False

    def _goto_checked(self, p, tag, timeout=None, strict=False):
        """转场导航：任一段失败立即取消目标、停车并终止后续航点，绝不继续发下一个目标。

        strict=True 用于通道航点：move_base 报成功后等车停稳，再用 map->base_link 的实时
        TF 复核实际误差，超差就在同一时间预算内重发一次；重发用尽仍超差、或定位数据不可
        用，一律按失败处理（停车 + 终止后续），不允许「没定位也当到了」。
        整段航点共用 timeout 预算，重试不会把 15 s 拖成 30 s。
        """
        if self._nav_abort:
            rospy.logwarn('[转场] 导航流程已中止，跳过 %s（%s）' % (tag, p))
            return False
        budget = self.nav_timeout if timeout is None else float(timeout)
        deadline = rospy.get_time() + budget
        # 只有「move_base 报成功但精度复核不过」才会重发，且只重发一次；
        # goto 超时/失败立即停车终止，不在原地反复重试（避免静止超时被判停）
        max_attempts = 2 if strict else 1
        for attempt in range(1, max_attempts + 1):
            remain = deadline - rospy.get_time()
            if not within_budget(deadline, rospy.get_time(), 0.5):
                return self._nav_fail_stop(tag, p, '航点时间预算 %.1f s 已耗尽' % budget)
            if attempt > 1:
                rospy.logwarn('[转场] %s 第 %d 次重发目标 %s（剩余预算 %.1f s）' % (
                    tag, attempt - 1, p, remain))
            if not self.goto(p, timeout=remain, strict=strict):
                return self._nav_fail_stop(tag, p)
            if not strict:
                return True
            # 停稳未确认直接终止：车还在动就切下一段，等于斜切挡板
            if not self._wait_settled(deadline):
                return self._nav_fail_stop(tag, p, '未确认停稳（%s）' % self._settle.last_reason)
            if not within_budget(deadline, rospy.get_time()):
                return self._nav_fail_stop(tag, p, '停稳确认后航点预算已耗尽')
            err = self._arrive_error(p)
            if err is None:
                return self._nav_fail_stop(
                    tag, p, 'map->base_link 定位过期或不可用（上限 %.2f s），无法复核到点' % self.nav_tf_max_age)
            if err[0] <= self.corridor_arrive_xy and err[1] <= self.corridor_arrive_yaw:
                # 复核本身也要时间：查完已经越界就不能再判成功
                if not within_budget(deadline, rospy.get_time()):
                    return self._nav_fail_stop(tag, p, '复核通过时已超出航点预算')
                rospy.loginfo('[转场] %s 到位确认：距离 %.3f m / 航向 %.3f rad（阈值 %.3f / %.3f，'
                              '位姿 %.2f s 前，剩余预算 %.1f s）' % (
                                  tag, err[0], err[1], self.corridor_arrive_xy,
                                  self.corridor_arrive_yaw, err[2],
                                  max(0.0, deadline - rospy.get_time())))
                return True
            rospy.logwarn('[转场] %s 到位复核未通过：距离 %.3f m / 航向 %.3f rad（阈值 %.3f / %.3f，'
                          '位姿 %.2f s 前）' % (
                              tag, err[0], err[1], self.corridor_arrive_xy,
                              self.corridor_arrive_yaw, err[2]))
        return self._nav_fail_stop(tag, p, '到点精度复核未通过')

    def _cross_sideways(self, x, start_y, end_y, yaw, tag):
        goal = [x, end_y, yaw]
        if self._nav_abort:
            return False
        try:
            enabled = rospy.get_param('~sideways', False)
            planner = rospy.get_param('/move_base/base_local_planner', '')
            if not enabled and planner == 'dwa_local_planner/DWAPlannerROS':
                return self._goto_channel(x, end_y, yaw, tag)
            if not enabled or planner != 'corridor_planner/Planner':
                return self._nav_fail_stop(tag, goal, 'sideways launch mismatch')
            if rospy.get_param('/move_base/recovery_behavior_enabled', True):
                return self._nav_fail_stop(tag, goal, 'disable automatic recovery first')
            if abs(yaw) > 1e-6:
                return self._nav_fail_stop(tag, goal, 'expected yaw=0 degrees')
            from corridor_planner.srv import BeginCross
            deadline = rospy.get_time() + self.corridor_timeout
            health, why = self._odom_health()
            if not health:
                return self._nav_fail_stop(tag, goal, why)
            if not self._wait_settled(deadline):
                return self._nav_fail_stop(tag, goal, 'entry not settled')
            name = '/move_base/begin_cross'
            rospy.wait_for_service(name, timeout=1.0)
            remain = deadline - rospy.get_time()
            if remain <= 1.0 or self._nav_abort:
                return self._nav_fail_stop(tag, goal, 'entry timeout or abort')
            result = rospy.ServiceProxy(name, BeginCross)(x, start_y, end_y, remain)
            if not result.ok:
                return self._nav_fail_stop(tag, goal, result.message)
            remain = deadline - rospy.get_time()
            if self._nav_abort or remain <= 0.5 or not self.goto(goal, timeout=remain):
                return self._nav_fail_stop(tag, goal, 'exit navigation failed')
            if not self._wait_settled(deadline):
                return self._nav_fail_stop(tag, goal, 'exit not settled')
            err = self._arrive_error(goal)
            if (err is None or not (err[0] <= 0.04 and err[1] <= 0.08)
                    or rospy.get_time() >= deadline or self._nav_abort):
                return self._nav_fail_stop(tag, goal, 'exit TF or budget check failed')
            rospy.loginfo('[sideways] verified xy=%.3f yaw=%.3f', err[0], err[1])
            return True
        except Exception as exc:
            rospy.logerr('[sideways] %r', exc)
            return self._nav_fail_stop(tag, goal, 'sideways exception')

    def _transition_back_off(self, tag, back_m=None):
        """射击完成后、开始导航前的离靶动作：先直线后退，再原地旋转到指定角度。

        后退用 /odom 实际位移闭环，旋转用 /odom 航向闭环，两步都必须确认到位；
        任一步失败立即停车并置 _nav_abort，不再继续后续转场。

        back_m 为空时用 ~transition_back_dist（第一靶）；第二靶显式传入更远的
        ~transition_back_dist_2，两靶退的距离可以分别调。
        """
        back_m = abs(float(self.transition_back_dist if back_m is None else back_m))
        turn_deg = float(self.transition_turn_deg)
        if back_m > 1e-3:
            rospy.loginfo('[转场] %s：先直线后退 %.2f m（速度 %.2f m/s）' % (
                tag, back_m, self.transition_back_speed))
            moved = self.move_by_odom(-abs(self.transition_back_speed), 0.0, back_m,
                                      tol_m=0.01, log_tag='%s后退' % tag)
            if moved < back_m - END_MOVE_TOL_M:
                return self._nav_fail_stop(
                    tag, None, '后退未到位（实际 %.3f m / 目标 %.3f m）' % (moved, back_m))
        if abs(turn_deg) > 1e-6:
            rospy.loginfo('[转场] %s：再%s旋转 %.0f 度（最大 %.2f rad/s）' % (
                tag, '右' if turn_deg < 0 else '左', abs(turn_deg), self.transition_rotate_speed))
            if not self.rotate_exact(turn_deg, max_speed=self.transition_rotate_speed):
                return self._nav_fail_stop(tag, None, '旋转未到位')
        return True

    def _goto_channel(self, x, y, yaw, tag):
        """通道航点：独立超时 + 到点精度复核，仅通道段使用"""
        return self._goto_checked([x, y, yaw], tag, timeout=self.corridor_timeout, strict=True)

    def goto(self, p, timeout=None, strict=False):
        """发送单个导航目标并等待结果，返回是否 SUCCEEDED。

        等待期间每 0.5 s 打一条 [NAV] 诊断（当前位置/误差/指令速度/实际速度/定位年龄/
        剩余时间），超时或失败都会取消目标并打印 state 与 goal_status_text。

        strict=True 用于通道航点：近距离软到达的容差收紧到 corridor_arrive_xy/yaw，
        绝不用 0.18 m 放行通道点（通道净空只有 0.15 m）。
        """
        timeout = self.nav_timeout if timeout is None else float(timeout)
        soft_xy = self.corridor_arrive_xy if strict else SOFT_ARRIVE_XY
        soft_yaw = self.corridor_arrive_yaw if strict else SOFT_ARRIVE_YAW
        t0 = rospy.get_time()
        deadline = t0 + timeout
        rospy.loginfo('[导航系统] 正在前往 %s 点（超时上限 %.1f s）' % (p, timeout))
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = p[0]
        goal.target_pose.pose.position.y = p[1]
        q = transformations.quaternion_from_euler(0.0, 0.0, p[2] / 180.0 * pi)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal, self._done_cb, self._active_cb, self._feedback_cb)
        # 分片等待而不是一次等满 timeout：每 0.5 s 出一次诊断，卡住时日志里能看到
        # 「车在哪、误差多大、指令速度和实际速度各是多少、定位数据多旧」
        result = False
        last_diag = 0.0
        # 卡死判定：记录「历史最小位置误差」及其时刻，长时间不再收小就主动放弃本段
        best_dist = None
        best_t = rospy.get_time()
        stalled = False
        # 近距离软到达计时：连续满足「误差进软容差 + 车已停稳」满 SOFT_ARRIVE_SETTLE 秒才算
        soft_since = None
        soft_arrived = False
        while not rospy.is_shutdown():
            remain = deadline - rospy.get_time()
            if remain <= 0.0:
                result = False
                break
            if self.move_base.wait_for_result(rospy.Duration(min(0.5, remain))):
                result = True
                break
            now = rospy.get_time()
            if now - last_diag >= 0.5:
                dist = self._nav_diag(p, deadline)
                last_diag = now
                if dist is not None:
                    # 近距离软到达优先于卡死判定：误差已进软容差且车真的停稳
                    # SOFT_ARRIVE_SETTLE 秒，就主动认到达，不再往下判卡死。
                    soft_now = False
                    if dist <= soft_xy:
                        err = self._arrive_error(p)
                        soft_now = (err is not None and err[1] <= soft_yaw
                                    and self._stopped(now))
                    if soft_now:
                        if soft_since is None:
                            soft_since = now
                        elif now - soft_since >= SOFT_ARRIVE_SETTLE:
                            soft_arrived = True
                            break
                    else:
                        soft_since = None

                    if best_dist is None or dist < best_dist - NAV_STALL_PROGRESS_M:
                        best_dist = dist
                        best_t = now
                    elif dist > NAV_STALL_MIN_DIST and now - best_t >= NAV_STALL_SEC:
                        stalled = True
                        break
                # 里程计断流时主动停车：不能等 move_base 自己报错，更不能让 DWA 拿着
                # 旧 odom 继续推算轨迹
                odom_ok, odom_reason = self._odom_health(now)
                if not odom_ok:
                    rospy.logerr('[导航系统] 里程计异常（%s），主动取消目标 %s 并停车' % (odom_reason, p))
                    self.move_base.cancel_goal()
                    self.move_base.wait_for_result(rospy.Duration(1.0))
                    self._stop_base()
                    return False
        cost = rospy.get_time() - t0
        state = self.move_base.get_state()
        reason = self.move_base.get_goal_status_text()
        if soft_arrived:
            # 主动 cancel：不 cancel 的话残留目标会继续驱动底盘，
            # 下一段航点发出去时两个目标会打架。
            err = self._arrive_error(p)
            self.move_base.cancel_goal()
            self.move_base.wait_for_result(rospy.Duration(1.0))
            if err is None:
                err_txt = '定位不可用，未复核'
            else:
                err_txt = '距离 %.3f m / 航向 %.3f rad' % (err[0], err[1])
            rospy.logwarn('[导航系统] 近距离软到达：目标 %s 已停稳 %.1f s，实测 %s'
                          '（软容差 %.2f m / %.2f rad%s），主动取消目标并按成功处理' % (
                              p, SOFT_ARRIVE_SETTLE, err_txt, soft_xy, soft_yaw,
                              '，通道严格阈值' if strict else ''))
            return True
        if not result:
            if stalled:
                rospy.logerr('[导航系统] 判定卡死：目标 %s 位置误差已 %.1f s 没有收小（停在 %.3f m，'
                             '阈值 %.3f m），不再等满 %.1f s 预算，主动取消并结束本段' % (
                                 p, NAV_STALL_SEC, best_dist, NAV_STALL_PROGRESS_M, timeout))
            # 取消前后各取一次 state/reason：cancel_goal 不阻塞，必须确认真的落到了
            # PREEMPTED/ABORTED，否则残留目标会继续驱动底盘
            state_before = self.move_base.get_state()
            reason_before = self.move_base.get_goal_status_text()
            self.move_base.cancel_goal()
            acked = self.move_base.wait_for_result(rospy.Duration(2.0))
            state = self.move_base.get_state()
            reason = self.move_base.get_goal_status_text()
            if state in (GoalStatus.PENDING, GoalStatus.ACTIVE, GoalStatus.PREEMPTING):
                rospy.logerr('[导航系统] 取消未被确认（state=%s），重发 cancel_all_goals 并补停' % (
                    self._status_name(state)))
                self.cancel()
                rospy.sleep(0.2)
                state = self.move_base.get_state()
                reason = self.move_base.get_goal_status_text()
            self._stop_base()
            why = ('卡死（%.1f s 无进展）' % NAV_STALL_SEC) if stalled else ('等待 %.1f s 未结束' % timeout)
            rospy.logwarn('[导航系统] 放弃目标 %s：%s；取消前 state=%s（%s）；'
                          '取消后 wait=%s state=%s（%s）' % (
                              p, why, self._status_name(state_before), reason_before,
                              acked, self._status_name(state), reason))
            return False
        if state == GoalStatus.SUCCEEDED:
            rospy.loginfo('成功到达目标点 %s（耗时 %.2f s%s）' % (p, cost, self._arrive_desc(p)))
            return True
        rospy.logwarn('[导航系统] 未能到达目标点 %s：state=%s（%d），reason=%s，耗时 %.2f s；'
                      '检查初始位姿 / 代价地图 / 障碍物' % (
                          p, self._status_name(state), state, reason, cost))
        return False

    def cancel(self):
        self.move_base.cancel_all_goals()
        return True


if __name__ == '__main__':
    rospy.init_node('navigation_demo', anonymous=True)
    # 会话开头打印源码版本，便于把真机日志与仓库提交对上
    rospy.loginfo('[会话] navi.py 版本 %s（Git 提交）' % _git_revision())
    # 炮串口：设备名与「缺失是否致命」都走参数，便于台架无炮调试与正式比赛切换
    _gun_port = rospy.get_param('~shoot_port', serialPort)
    _gun_require = str(rospy.get_param('~shoot_require', False)).lower() in ('true', '1', 'yes', 'on')
    if open_gun_serial(_gun_port) is None:
        if _gun_require:
            rospy.logerr('[炮串口] %s 未连接，且 ~shoot_require=true，按配置终止' % _gun_port)
            sys.exit(2)
        rospy.logwarn('[炮串口] %s 未连接：进入「无炮调试模式」，开炮/上膛只记录不发送；'
                      '正式比赛请接好设备或设 ~shoot_require:=true' % _gun_port)
    # 语音话术与等待上限走参数：赛前公布统一话术后改 launch 即可，不必改源码
    SPEECH_START = rospy.get_param('~speech_start', SPEECH_START)
    SPEECH_TARGET_FMT = rospy.get_param('~speech_target_fmt', SPEECH_TARGET_FMT)
    SPEECH_TARGET_MARKER = rospy.get_param('~speech_target_marker', SPEECH_TARGET_MARKER)
    SPEECH_END = rospy.get_param('~speech_end', SPEECH_END)
    SPEECH_WAIT_SEC = float(rospy.get_param('~speech_wait_sec', SPEECH_WAIT_SEC))
    TARGET_TIMEOUT_SEC = float(rospy.get_param('~target_timeout_sec', TARGET_TIMEOUT_SEC))
    # 固定靶单次瞄准转向的角度上限（度）：现场按「一脉冲能否吃掉当前偏差」微调，
    # 过冲就调小、来回试探次数多就调大（find_cb 在调用时读这个模块级变量）
    FIND_STEP_MAX_DEG = float(rospy.get_param('~find_step_max_deg', FIND_STEP_MAX_DEG))
    # 识别失败兜底编号：现场靶面 ID 与默认值不一致时用命令行覆盖，不必改源码
    VISION_DEFAULT_ROTATE_ID = int(rospy.get_param('~vision_default_rotate_id', VISION_DEFAULT_ROTATE_ID))
    VISION_DEFAULT_MOVE_ID = int(rospy.get_param('~vision_default_move_id', VISION_DEFAULT_MOVE_ID))
    goalListX = rospy.get_param('~goalListX', '2.0, 2.0,2.0')
    goalListY = rospy.get_param('~goalListY', '2.0, 4.0,2.0')
    goalListYaw = rospy.get_param('~goalListYaw', '0, 90.0,2.0')
    goals = [[float(x), float(y), float(yaw)] for x, y, yaw in zip(goalListX.split(','), goalListY.split(','), goalListYaw.split(','))]
    navi = navigation_demo()
    # 单靶超时兜底：先起来，case 进入 0/1/2 后才真正开始计时
    navi.start_target_watchdog()
    do_vision = VISION_ONLY and not NAV_ONLY
    do_startup_rotate = STARTUP_ROTATE_BEFORE_VISION and do_vision
    # 启动前进/后退实际走过的位移（未执行时为 0），用于补偿 /initialpose
    moved = 0.0
    back_moved = 0.0
    # 斜线合并时的 (车体系单位方向 x, 车体系单位方向 y, 总距离)；None 表示走原三段式
    diag = None
    # 斜线合并时「后退方向」在车体系里的单位矢量，用来把实际位移拆回后退分量
    back_u = (1.0, 0.0)
    if do_vision:
        # ---- 任务启动闸门 ----
        # 先确认 /odom 真的有数据，再提示输入 1。原来只检查「订阅已建立」就打印
        # 「底层驱动加载完成」，里程计没数据时照样放行，等启动前进才发现问题并直接退出。
        odom_ok, odom_reason = navi.wait_odom_ready(timeout=10.0)
        if not odom_ok:
            rospy.logerr('[启动检查] /odom 未就绪：%s' % odom_reason)
            navi.log_odom_topics()
            rospy.logerr('[启动检查] 小车保持停止并退出：检查 robot_with_imu.launch 终端里 '
                         'odom_ekf / robot_pose_ekf 的报错，以及 /wheel_odom、/imu/data 是否有数据')
            sys.exit(1)
        rospy.loginfo('[启动检查] /odom 已就绪：%s；move_base 服务已连接', odom_reason)
        rospy.loginfo('[启动检查] 底层驱动加载完成，等待启动指令')
        try:
            user_input = raw_input('请输入1启动任务: ')
            while user_input.strip() != '1':
                user_input = raw_input('请输入1启动任务: ')
        except EOFError:
            rospy.logerr('[启动检查] 输入通道已关闭（未收到 1），小车保持停止，退出')
            sys.exit(1)
        # 规则要求「比赛开始时须有明确语音播报」，且播报期间车体必须静止：
        # 此处还没有发布过任何速度指令，正好满足。AUTO_FLOW 分支原先漏掉了这次播报。
        if AUTO_FLOW:
            # 先给 TTS 节点 2 s 连上来（launch 里是独立节点）；确实没有订阅者时直接跳过，
            # 不然会白等到播报超时，白白吃掉 2 分钟赛程
            conn_deadline = rospy.get_time() + 2.0
            while (navi.arrive_pub.get_num_connections() == 0
                   and rospy.get_time() < conn_deadline and not rospy.is_shutdown()):
                rospy.sleep(0.1)
            if navi.arrive_pub.get_num_connections() > 0:
                spoken = navi.speak_and_wait(SPEECH_START, marker=SPEECH_START,
                                             timeout=SPEECH_WAIT_SEC, wait_conn=0.0)
            else:
                spoken = False
                rospy.logwarn('[启动播报] /voiceWords 无订阅者（TTS 节点未启动），跳过「%s」' % SPEECH_START)
            if not spoken:
                rospy.logwarn('[启动播报] 未确认「%s」播报完成（超时或失败），继续后续流程' % SPEECH_START)
        # 新启动行为：先向前直线行走（距离/速度走参数，现场改 launch 即可），
        # 到位后再旋转、再识别。前进期间 /startup_phase 保持 BOOT，
        # 后续 ROTATING 期望 BOOT 的校验不受影响。
        startup_move_dist = float(rospy.get_param('~startup_move_dist', STARTUP_MOVE_DIST_M))
        startup_move_speed = float(rospy.get_param('~startup_move_speed', STARTUP_MOVE_SPEED))
        startup_back_dist = float(rospy.get_param('~startup_back_dist', STARTUP_BACK_DIST_M))
        rospy.loginfo('[启动前进] 目标 %.2f m，速度 %.2f m/s（参数 ~startup_move_dist / ~startup_move_speed）' % (
         startup_move_dist, startup_move_speed))
        odom_ok, odom_reason = navi.wait_odom_ready(timeout=10.0)
        if not odom_ok:
            rospy.logerr('[启动前进] /odom 不可用（%s），取消后续流程' % odom_reason)
            navi.log_odom_topics()
            sys.exit(1)
        # 斜线合并：把「前进 d1」与「旋转后后退 d2」在车体系里合成一段斜向平移。
        # 后退方向相对当前车头是 (STARTUP_ROTATE_ANGLE + 180) 度；两段垂直，
        # 所以矢量相加后终点不变，只是把「停车→转向→起步」压成一次连续平移。
        merge_diag = str(rospy.get_param('~startup_diag_merge', STARTUP_DIAG_MERGE)).lower() in (
            'true', '1', 'yes', 'on')
        if merge_diag and startup_back_dist > 1e-3 and abs(STARTUP_ROTATE_ANGLE) > 1e-6:
            back_rad = math.radians(STARTUP_ROTATE_ANGLE + 180.0)
            back_u = (math.cos(back_rad), math.sin(back_rad))
            dx = startup_move_dist + startup_back_dist * back_u[0]
            dy = startup_back_dist * back_u[1]
            d_len = math.hypot(dx, dy)
            if d_len > 1e-3:
                diag = (dx / d_len, dy / d_len, d_len)
                rospy.loginfo('[启动斜线] 合并「前进 %.2f m + 后退 %.2f m」为 %.3f m 斜向平移'
                              '（车体系 x=%+.2f y=%+.2f），之后再做 %.0f 度原地旋转' % (
                                  startup_move_dist, startup_back_dist, d_len,
                                  diag[0], diag[1], STARTUP_ROTATE_ANGLE))
        if diag is not None:
            walk = navi.move_by_odom(startup_move_speed * diag[0], startup_move_speed * diag[1],
                                     diag[2], log_tag='启动斜线')
            # 拆回「前进分量 / 后退分量」：实际位移分别投影到前进方向与后退方向，
            # 初始位姿补偿沿用 startup_map_pose 的原公式（旋转角正负都成立）
            moved = walk * diag[0]
            back_moved = walk * (diag[0] * back_u[0] + diag[1] * back_u[1])
            if walk < STARTUP_MOVE_MIN_M:
                rospy.logerr('[启动斜线] 底盘几乎没有移动（实际 %.3f m < %.3f m），取消后续流程' % (
                 walk, STARTUP_MOVE_MIN_M))
                sys.exit(1)
            if walk < diag[2] - END_MOVE_TOL_M:
                rospy.logwarn('[启动斜线] 未走满目标距离（实际 %.3f / 目标 %.3f m），继续旋转与识图' % (
                 walk, diag[2]))
        else:
            moved = navi.move_by_odom(startup_move_speed, 0.0, startup_move_dist, log_tag='启动前进')
            if moved < STARTUP_MOVE_MIN_M:
                # 只有「几乎没动」才终止：打滑 1~2 cm 就退出会让整局报废
                rospy.logerr('[启动前进] 底盘几乎没有移动（实际 %.3f m < %.3f m），取消后续流程' % (
                 moved, STARTUP_MOVE_MIN_M))
                sys.exit(1)
            if moved < startup_move_dist - END_MOVE_TOL_M:
                rospy.logwarn('[启动前进] 未走满目标距离（实际 %.3f / 目标 %.3f m），继续旋转与识图' % (
                 moved, startup_move_dist))
    # 第一次启动旋转的实测转角（未旋转时为 0）；识别等待期间 /odom 可能复位，故提前锁存
    first_rot_deg = 0.0
    if do_startup_rotate:
        if not navi.set_startup_phase(STARTUP_PHASE_ROTATING, expected=STARTUP_PHASE_BOOT):
            sys.exit(1)
        rotate_ok = navi.rotate_exact(STARTUP_ROTATE_ANGLE, max_speed=float(rospy.get_param('~startup_rotate_speed', STARTUP_ROTATE_MAX_SPEED)), min_speed=STARTUP_ROTATE_MIN_SPEED, tol_deg=float(rospy.get_param('~startup_rotate_tolerance', STARTUP_ROTATE_TOL_DEG)), timeout=float(rospy.get_param('~startup_rotate_timeout', STARTUP_ROTATE_TIMEOUT)), settle_time=float(rospy.get_param('~startup_settle_time', STARTUP_SETTLE_TIME)), retries=STARTUP_ROTATE_RETRIES)
        if not rotate_ok:
            rospy.logerr('启动旋转异常或未达到目标角度，取消图像识别流程')
            sys.exit(1)
        # 锁存本次实测转角：识别等待几十秒期间 /odom 一旦复位，odom_yaw_delta_deg()
        # 就只剩复位后的残差（日志里曾把实转 +89.94° 算成 -0.6°），必须当场记住。
        first_rot_deg = (navi.rotate_angle_done if navi.rotate_angle_done is not None
                         else STARTUP_ROTATE_ANGLE)
        if not navi.set_startup_phase(STARTUP_PHASE_ROTATED, expected=STARTUP_PHASE_ROTATING):
            sys.exit(1)
        rospy.loginfo('启动旋转完成且姿态稳定（实测 %.2f 度）' % first_rot_deg)
    # 旋转后、识别前：再后退一段（默认 20 cm），把题卡整体拉进画面。
    # 斜线合并模式下这段已并进前面的斜向平移，back_moved 也已按后退分量记好，直接跳过。
    did_back = False
    if do_vision and diag is None:
        startup_back_dist = float(rospy.get_param('~startup_back_dist', STARTUP_BACK_DIST_M))
        if startup_back_dist > 1e-3:
            startup_back_speed = float(rospy.get_param(
                '~startup_back_speed',
                rospy.get_param('~startup_move_speed', STARTUP_BACK_SPEED)))
            rospy.loginfo('[启动后退] 目标 %.2f m，速度 %.2f m/s（参数 ~startup_back_dist / ~startup_back_speed）' % (
             startup_back_dist, startup_back_speed))
            if not navi.set_startup_phase(
                    STARTUP_PHASE_BACKING,
                    expected=STARTUP_PHASE_ROTATED if do_startup_rotate else STARTUP_PHASE_BOOT):
                sys.exit(1)
            did_back = True
            # 后退距离小（10~20 cm 量级），容差收严到 1 cm，否则 2 cm 容差就是 10%~20% 误差
            back_moved = navi.move_by_odom(-startup_back_speed, 0.0, startup_back_dist,
                                           tol_m=0.01, log_tag='启动后退')
            if back_moved < startup_back_dist - END_MOVE_TOL_M:
                # 退不满不影响识别（只是视野稍近），但要留痕便于现场排查
                rospy.logwarn('[启动后退] 未退满目标距离（实际 %.3f / 目标 %.3f m），继续识图' % (
                 back_moved, startup_back_dist))
    if do_vision:
        phase_before_vision = (STARTUP_PHASE_BACKING if did_back else
                               (STARTUP_PHASE_ROTATED if do_startup_rotate else STARTUP_PHASE_BOOT))
        if not navi.set_startup_phase(STARTUP_PHASE_RECOGNIZING, expected=phase_before_vision):
            sys.exit(1)
        rospy.loginfo('启动动作完成（前进 %.3f m / 后退 %.3f m%s），开始图像识别' % (
            moved, back_moved, '，斜线合并' if diag is not None else ''))
    vision_data = None
    if NAV_ONLY:
        print '[仅导航模式] 跳过视觉识别，仅执行到达固定点位'
    elif VISION_ONLY:
        _rc = run_vision_only()
        print '[视觉识别] 识别流程结束（退出码 %d），已停止调用识别模型' % _rc
        vision_data = show_vision_numbers()
    if do_vision:
        if not navi.set_startup_phase(STARTUP_PHASE_DONE, expected=STARTUP_PHASE_RECOGNIZING):
            sys.exit(1)
    if AUTO_FLOW and not NAV_ONLY:
        # 识别失败不再终止整局：apply_vision_targets 内部按默认编号兜底
        # （旋转靶 2 / 移动靶 8），这里只留最后一道保险，正常路径恒为 True。
        if not navi.apply_vision_targets(vision_data):
            rospy.logerr('靶位编号兜底失败，终止流程')
            sys.exit(1)
        target_speech = SPEECH_TARGET_FMT % (target_id1, target_id2)
        announced = navi.speak_and_wait(target_speech, marker=SPEECH_TARGET_MARKER, timeout=SPEECH_WAIT_SEC)
        if not announced:
            rospy.logwarn('未确认靶位播报完成，继续执行打靶流程')
        else:
            rospy.loginfo('靶位播报完成，准备前往打靶点位')
    # 播报完成、发布 /initialpose 之前：闭环把车头转回发车初始朝向（0°，正对 1 号靶）。
    # 原先靠播报后的开环定时 rotate(-90)，误差靠时间凑，且 /odom 复位后补偿角失真；
    # 这里改用与启动旋转同一套闭环（rotate_exact），回转失败只告警不终止整局。
    return_rot_deg = 0.0
    do_return_rotate = (do_startup_rotate and not NAV_ONLY
                        and str(rospy.get_param('~startup_return_rotate', True)).lower() in (
                            'true', '1', 'yes', 'on'))
    if do_return_rotate:
        rospy.loginfo('[回转朝向] 目标：转回发车朝向 %.1f 度（正对 1 号靶）' % (-STARTUP_ROTATE_ANGLE))
        return_ok = navi.rotate_exact(-STARTUP_ROTATE_ANGLE, max_speed=float(rospy.get_param('~startup_rotate_speed', STARTUP_ROTATE_MAX_SPEED)), min_speed=STARTUP_ROTATE_MIN_SPEED, tol_deg=float(rospy.get_param('~startup_rotate_tolerance', STARTUP_ROTATE_TOL_DEG)), timeout=float(rospy.get_param('~startup_rotate_timeout', STARTUP_ROTATE_TIMEOUT)), settle_time=float(rospy.get_param('~startup_settle_time', STARTUP_SETTLE_TIME)), retries=STARTUP_ROTATE_RETRIES)
        if return_ok and navi.rotate_angle_done is not None:
            return_rot_deg = navi.rotate_angle_done
            rospy.loginfo('[回转朝向] 完成：目标 %.1f 度，实际 %.2f 度，车头已回到发车朝向' % (
             -STARTUP_ROTATE_ANGLE, return_rot_deg))
        else:
            # 回转失败不报废整局：按实际已转角度补偿初始位姿，带着偏差继续打靶
            return_rot_deg = navi.odom_yaw_delta_deg()
            rospy.logwarn('[回转朝向] 未达目标，按实际已转 %.2f 度补偿初始位姿后继续（不终止流程）' % (
             return_rot_deg))
    if str(rospy.get_param('~use_initial_pose', True)).lower() in ('true', '1', 'yes', 'on'):
        init_pose = [float(rospy.get_param('~initial_pose_x', 0.0)),
         float(rospy.get_param('~initial_pose_y', 0.0)),
         float(rospy.get_param('~initial_pose_yaw', 0.0))]
        # 航向 = 两次旋转的净转角（约 0°）；后退方向仍以第一次旋转角为准
        yaw_delta = first_rot_deg + return_rot_deg
        # 前进位移、旋转增量、后退位移都要补偿：漏任何一项 AMCL 初值都会偏出对应距离
        start_pose = startup_map_pose(init_pose, moved, yaw_delta, back_m=back_moved,
                                      back_yaw_deg=first_rot_deg)
        navi.set_pose(start_pose)
        rospy.loginfo('已发布初始位姿：x=%.2f y=%.2f yaw=%.1f（启动前进补偿 %.3f m，'
                      '启动后退补偿 %.3f m 沿 %.1f 度方向，启动旋转 %.1f 度 + 回转 %.1f 度）' % (
         start_pose[0], start_pose[1], start_pose[2], moved, back_moved, first_rot_deg,
         first_rot_deg, return_rot_deg))
    deadline = rospy.get_time() + 15.0
    while not navi.amcl_ready and rospy.get_time() < deadline and not rospy.is_shutdown():
        rospy.sleep(0.2)

    if navi.amcl_ready:
        rospy.loginfo('AMCL 定位已就绪')
    else:
        rospy.logwarn('未收到 /amcl_pose：检查雷达 scan_filtered 话题与 AMCL 节点')
    audio_pub = None
    if AUTO_FLOW and not NAV_ONLY:
        rospy.loginfo('全自动流程：靶位编号已由本次识别结果确定，无需等待 demo.py / nav_end.py')
    elif not NAV_ONLY:
        audio_pub = rospy.Publisher('audio_topic', String, queue_size=10)
        rospy.loginfo('等待语音录制模块加载...')
        deadline = rospy.get_time() + 60.0
        while audio_pub.get_num_connections() == 0 and rospy.get_time() < deadline and not rospy.is_shutdown():
            rospy.sleep(0.5)

        if VISION_ONLY:
            rospy.loginfo('等待靶位编号（旋转靶=算术结果，移动靶=水果编号）...')
            deadline = rospy.get_time() + 60.0
            while (target_id1 == 255 or target_id2 == 255) and rospy.get_time() < deadline and not rospy.is_shutdown():
                rospy.sleep(0.5)

            if target_id1 == 255 or target_id2 == 255:
                rospy.logwarn('未收到完整靶位编号，仍继续启动（检查识别结果与 nav_end）')
            else:
                rospy.loginfo('靶位编号已就绪：旋转靶=%d，移动靶=%d', target_id1, target_id2)
    else:
        rospy.loginfo('[仅导航模式] 跳过语音录制模块等待与靶位编号等待（demo.py / nav_end.py 未调用）')
    if NAV_ONLY:
        rospy.loginfo('资源加载完成（move_base / 导航话题），准备前往固定点位')
    elif AUTO_FLOW:
        rospy.loginfo('资源加载完成（move_base / 导航话题 / 靶位编号 / 语音播报）')
    else:
        rospy.loginfo('资源加载完成（move_base / 导航话题 / 语音录制 / 靶位编号已就绪）')
    print goals
    r = rospy.Rate(1)
    if NAV_ONLY:
        rospy.loginfo('[仅导航模式] 跳过语音播报/录制与旋转，直接前往固定点位')
    elif AUTO_FLOW:
        rospy.loginfo('靶位播报完成，自动开始打靶流程')
    else:
        # ---- 交互入口：全部底层模块初始化完成后才提示输入 ----
        # 关键项（任一不就绪则禁止启动）：炮机构串口、/odom 底盘反馈、move_base 导航服务；
        # 提示项（不就绪仅告警，不阻塞）：音频模块连接、靶位编号、AMCL 定位。
        deadline = rospy.get_time() + 30.0
        while not rospy.is_shutdown():
            if ser is None:
                # 无炮调试模式：炮串口缺失不作为启动阻塞项（开炮指令会被 _fire 跳过）
                ser_ok = True
            else:
                try:
                    ser_ok = bool(ser.is_open)
                except AttributeError:
                    ser_ok = ser.isOpen()
            odom_ok = navi.odom_x is not None and navi.odom_yaw is not None
            mb_ok = bool(navi.move_base.wait_for_server(rospy.Duration(0.5)))
            if ser_ok and odom_ok and mb_ok:
                break
            rospy.logwarn('[启动检查] 等待底层模块就绪：串口=%s /odom=%s move_base=%s' % (
                ser_ok, odom_ok, mb_ok))
            if rospy.get_time() > deadline:
                rospy.logerr('[启动检查] 底层模块 30 秒内未就绪，禁止启动；小车保持停止')
                sys.exit(1)
            rospy.sleep(1.0)

        rospy.loginfo('[启动检查] 底层模块已就绪（串口 /odom / move_base 正常）；音频连接=%d，靶位编号=%s，AMCL=%s' % (
            audio_pub.get_num_connections(),
            '就绪' if (target_id1 != 255 and target_id2 != 255) else '缺失',
            '就绪' if navi.amcl_ready else '未就绪'))
        # 仅输入 1 才启动任务；输入其它内容或一直未输入（raw_input 阻塞等待）时，
        # 小车保持停止——到达此处之前程序没有发布过任何打靶/导航速度指令。
        try:
            user_input = raw_input('输入1开始任务: ')
            while user_input.strip() != '1':
                user_input = raw_input('输入1开始任务: ')
        except EOFError:
            rospy.logerr('[启动检查] 输入通道已关闭（未收到 1），小车保持停止，退出')
            sys.exit(1)

        rospy.loginfo('开始比赛')
        navi.arm_tts_wait()
        for _ in range(2):
            audio_pub.publish('audio trigger')
            rospy.sleep(1)

        tts_timeout = float(rospy.get_param('~tts_wait_timeout', 30.0))
        announced = navi.wait_broadcast_done('比赛开始', timeout=tts_timeout)
        if not announced:
            rospy.logwarn('未收到本局播报完成事件，按超时兜底继续打靶流程')
        rospy.sleep(0.3)
    if not NAV_ONLY:
        rotate_enable = str(rospy.get_param('~rotate_after_voice', True)).lower() in ('true', '1', 'yes', 'on')
        if rotate_enable:
            rospy.loginfo('播报完成，小车顺时针旋转90度')
            navi.rotate(float(rospy.get_param('~rotate_angle', -90.0)), float(rospy.get_param('~rotate_speed', 0.6)))
        rospy.loginfo('旋转完成，开始打靶流程')
    if navi.goto(goals[0]):
        rospy.sleep(1)
        case = 0
        start_case0 = rospy.get_time()
    elif NAV_ONLY:
        rospy.logerr('固定点位导航失败（先确认初始位姿与障碍物）')
    else:
        rospy.logerr('首个目标点导航失败，打靶流程不启动（先确认初始位姿与障碍物）')
    while not rospy.is_shutdown():
        r.sleep()

# okay decompiling navi.pyc

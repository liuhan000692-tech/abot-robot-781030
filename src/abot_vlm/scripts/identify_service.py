#!/usr/bin/env python3
# -*- coding: utf-8 -*-
'''
Copyright (c) [Zachary]
本代码受版权法保护，未经授权禁止任何形式的复制、分发、修改等使用行为。
Author:Zachary

------------------------------------------------------------------
identify_service.py —— 总决赛场景识别节点（豆包视觉大模型）

一次抓图、一次请求，识别两件事：
  1. 题目信息：图片中的完整题目原文 + 计算出的答案
  2. 场景类型：火焰 / 小溪 / 草地（+ 一句话描述），类型直接映射靶位编号

场景 -> 编号（沿用原水果槽位）：
  火焰 = 6，小溪 = 7，草地 = 8

触发方式（任选）：
  * 启动后自动识别一次（~auto_once，默认 true）
  * rosparam set /detect 1
  * rosservice call /scene_detection

输出：
  * 终端分三块打印：题目信息 / 场景与编号 / 模型原始返回
  * 话题 ~result_topic（默认 /vision_result）发布场景编号字符串（6/7/8，认不出为空）
  * 话题 ~answer_topic（默认 /vision_answer）发布算术结果（旋转靶编号）
  * 结果落盘到 temp/identify_result.json（schema 2.0，可直接用
    scene_review/result_viewer.py 查看），同时保留 question/answer/code 等旧字段
  * 话题 ~voice_topic（默认 /voiceWords）发布播报文本：答案 + 场景 + 编号
    仅在场景属于三类之一时播报
------------------------------------------------------------------
'''
import base64
import json
import os
import re
import sys
import threading
import time

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image as ROSImage
from std_msgs.msg import String, Int32
from std_srvs.srv import Trigger, TriggerResponse

# ---------------------------------------------------------------- 配置

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SAVE_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..', 'temp'))
SAVE_PATH = os.path.join(SAVE_DIR, 'vl_now.jpg')
# 识别结果落盘文件：navi / nav_end 等其它进程从这里读取识别结果
RESULT_JSON = os.path.join(SAVE_DIR, 'identify_result.json')

# 结果文件版本：与 scene_review 的 schema 2.0 对齐，
# 落盘后可以直接用 scene_review/result_viewer.py 打开查看
SCHEMA_VERSION = '2.0'

# 场景 -> 靶位编号：沿用原水果的三个槽位（火焰 6 / 小溪 7 / 草地 8）
SCENE_CODE = {
    '火焰': 6,
    '小溪': 7,
    '草地': 8,
}

# 场景关键词：模型不一定严格照抄标签（可能说“篝火”“溪流”“草坪”）。
# 按固定顺序匹配、火焰优先，避免“草地上的火堆”这类描述被误判成草地。
SCENE_KEYWORDS = (
    ('火焰', ('火焰', '篝火', '火堆', '明火')),
    ('小溪', ('小溪', '溪流', '溪水', '河水')),
    ('草地', ('草地', '草坪', '草原')),
)

PROMPT = (
    '请仔细看这张图片，完成两件事：\n'
    '1. 读出图中所有的文字（通常是一道小学数学应用题），并算出答案；\n'
    '2. 判断图中的场景属于哪一类。候选只有三种：火焰、小溪、草地；'
    '如果都不是，写“其他”。\n'
    '严格按下面四行格式回答，不要输出任何多余内容：\n'
    '题目：<图中完整的题目文字>\n'
    '答案：<阿拉伯数字>\n'
    '场景：<火焰/小溪/草地/其他>\n'
    '描述：<一句话描述画面，只写真实看到的内容>'
)

DEFAULT_MODEL = 'doubao-seed-2-1-pro-260915'

# 模型单次请求超时：本机实测一次完整请求（52 KB 图片 + 本提示词）8.0 / 10.1 / 11.3 s，
# 15 s 留出抖动余量。超时不重试，保证单次失败也不会顶穿「20 s 无状态变化」红线；
# 原来的 8 s 恰好卡在实测下限附近，会稳定超时。
MODEL_TIMEOUT_SEC = 15.0
MODEL_RETRY = 2
# 服务模式取帧的新鲜度上限：超过这个时间说明相机没在发布或回调卡住，
# 再调模型只会把旧画面当成"当前场景"，宁可直接失败让下游自行处理。
SRV_FRAME_MAX_AGE = 1.0
# TriggerResponse.message 的机器可读前缀，供 navi.py 判断能不能回退 --once：
#   NOCALL|    本次没有真正调用大模型（还没收到图 / 帧过期 / 写图失败），
#              下游回退不会重复烧模型；
#   MODELCALL| 已经调过模型但失败，下游禁止再跑一次。
SRV_TAG_NOCALL = 'NOCALL|'
SRV_TAG_MODEL = 'MODELCALL|'


def load_api_key_module():
    try:
        if SCRIPT_DIR not in sys.path:
            sys.path.insert(0, SCRIPT_DIR)
        import API_KEY
        return API_KEY
    except Exception as exc:
        rospy.logwarn('读取 API_KEY.py 失败：%s' % exc)
        return None


def resolve_key():
    key = rospy.get_param('~api_key', '').strip()
    if key:
        return key
    key = os.environ.get('ARK_API_KEY', '').strip()
    if key:
        return key
    mod = load_api_key_module()
    if mod is not None:
        return (getattr(mod, 'YI_KEY', '') or '').strip()
    return ''


def resolve_model():
    model = rospy.get_param('~model', '').strip()
    if model:
        return model
    model = os.environ.get('ARK_MODEL', '').strip()
    if model:
        return model
    mod = load_api_key_module()
    if mod is not None:
        model = (getattr(mod, 'MODEL', '') or '').strip()
        if model:
            return model
    return DEFAULT_MODEL


def explain_error(err):
    low = (err or '').lower()
    if 'invalidendpointormodel' in low or 'notfound' in low or '404' in low:
        return ('模型或接入点不存在 / 无权限。到火山方舟控制台创建推理接入点，'
                '把 ep-xxxxxxxx 填到 API_KEY.py 的 MODEL')
    if '401' in low or 'authentication' in low or 'invalid api key' in low:
        return 'API Key 无效或过期，请更新 API_KEY.py 的 YI_KEY'
    if 'timeout' in low or 'timed out' in low:
        return '请求超时，检查网络或调大 ~timeout'
    if 'quota' in low or 'exceed' in low or 'balance' in low or 'insufficient' in low:
        return '额度不足或欠费，请到控制台充值'
    return '请检查网络、账号余额与模型权限'


# ---------------------------------------------------------------- 图像转换

def imgmsg_to_cv2(msg):
    if msg.encoding not in ('bgr8', 'rgb8', 'mono8'):
        rospy.logerr_throttle(5.0, '不支持的图像编码: %s' % msg.encoding)
        return None
    channels = 1 if msg.encoding == 'mono8' else 3
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    try:
        rows = buf.reshape(msg.height, msg.step)[:, :msg.width * channels]
        img = rows.reshape(msg.height, msg.width, channels)
    except ValueError:
        rospy.logerr_throttle(5.0, '图像数据长度与 %dx%d 不匹配' % (msg.width, msg.height))
        return None
    if channels == 1:
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    elif msg.encoding == 'rgb8':
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return np.ascontiguousarray(img)


class FrameGrabber(object):
    """一次性模式用：等到第一帧有效图像就返回，然后退订"""

    def __init__(self, topic):
        self._lock = threading.Lock()
        self._frame = None
        self._event = threading.Event()
        self.sub = rospy.Subscriber(topic, ROSImage, self._cb, queue_size=1)

    def _cb(self, msg):
        if self._event.is_set():
            return
        img = imgmsg_to_cv2(msg)
        if img is None:
            return
        with self._lock:
            self._frame = img
        self._event.set()

    def wait(self, timeout):
        end = time.time() + timeout
        while time.time() < end and not rospy.is_shutdown():
            if self._event.wait(0.1):
                break
        self.sub.unregister()
        with self._lock:
            return self._frame


BASE_URL = 'https://ark.cn-beijing.volces.com/api/v3'


def build_client():
    """返回 (client, 错误说明)"""
    key = resolve_key()
    if not key:
        return None, '没有可用的 API Key：填 API_KEY.py 的 YI_KEY，或设置环境变量 ARK_API_KEY'
    try:
        from openai import OpenAI
    except ImportError:
        return None, '缺少 openai 库，请执行：pip3 install -U openai'
    try:
        return OpenAI(api_key=key, base_url=BASE_URL), ''
    except Exception as exc:
        return None, '初始化大模型客户端失败：%s' % exc


def _is_timeout_error(err):
    low = (err or '').lower()
    return 'timeout' in low or 'timed out' in low


def request_model(client, model, img_path, timeout, retry, retry_on_timeout=False):
    """调用视觉模型，返回 (原始文本, 错误说明)

    重试策略：只对「快速失败」（连接重置、5xx 等）重试；
    超时不再重试——单次已经吃满 timeout，再叠一次会直接顶穿整环节的时间上限。
    每次失败都打印本次实际耗时，便于现场区分「网断了（几十毫秒失败）」和
    「模型太慢（吃满 timeout）」。
    """
    try:
        with open(img_path, 'rb') as fp:
            image_url = 'data:image/jpeg;base64,' + base64.b64encode(fp.read()).decode('utf-8')
    except Exception as exc:
        return '', '读取图片失败：%s' % exc

    last_err = ''
    for attempt in range(1, retry + 1):
        t_attempt = time.time()
        try:
            resp = client.chat.completions.create(
                model=model,
                messages=[{
                    'role': 'user',
                    'content': [
                        {'type': 'text', 'text': PROMPT},
                        {'type': 'image_url', 'image_url': {'url': image_url}},
                    ],
                }],
                timeout=timeout,
            )
            return (resp.choices[0].message.content or '').strip(), ''
        except Exception as exc:
            last_err = str(exc)
            cost = time.time() - t_attempt
            rospy.logwarn('第 %d 次调用失败（耗时 %.1f s / 上限 %.1f s）：%s'
                          % (attempt, cost, timeout, exc))
            if attempt < retry:
                if _is_timeout_error(last_err) and not retry_on_timeout:
                    rospy.logwarn('超时不再重试：单次已用满 %.1f s，继续重试会顶穿整环节时间上限' % timeout)
                    break
                rospy.sleep(1.0)
    return '', last_err


# ---------------------------------------------------------------- 解析

def field_of(raw, name):
    """取“字段：值”里的值，兼容中英文冒号与 markdown 加粗"""
    for line in (raw or '').splitlines():
        text = line.strip().lstrip('-•#` ').replace('*', '').strip()
        for sep in ('：', ':'):
            prefix = name + sep
            if text.startswith(prefix):
                return text[len(prefix):].strip()
    return ''


def normalize_scene(name):
    """场景文本 -> 火焰 / 小溪 / 草地；认不出返回空串。

    按 SCENE_KEYWORDS 的固定顺序匹配（火焰优先），
    这样“草地上的火堆”不会被误判成草地。
    """
    text = (name or '').strip().strip('。.,，')
    if not text:
        return ''
    for label, words in SCENE_KEYWORDS:
        for word in words:
            if word in text:
                return label
    return ''


def parse_result(raw):
    """返回 dict：question / answer / scene（标签）/ description / code

    场景标签认不出时 scene 为空、code 为 None，由 build_record 判为 failed；
    描述缺省时用场景标签兜底，保证 scene_description 不为空。
    """
    question = field_of(raw, '题目')
    answer = field_of(raw, '答案')
    scene = normalize_scene(field_of(raw, '场景'))
    description = field_of(raw, '描述')

    if not answer:
        nums = re.findall(r'答案[^0-9]{0,6}(\d+)', raw or '')
        answer = nums[-1] if nums else ''

    return {
        'question': question,
        'answer': answer,
        'scene': scene,
        'description': description or scene,
        'code': SCENE_CODE.get(scene),
    }


def answer_number(result):
    """把答案转成整数；没有有效数字返回 None"""
    match = re.search(r'-?\d+', str(result.get('answer') or ''))
    return int(match.group()) if match else None


def _error_text(error, default):
    """把 error 统一成字符串：可能是 None/空串/异常对象，避免 json 序列化或日志出错"""
    if error is None or error == '':
        return default
    return error if isinstance(error, str) else str(error)


def build_record(result, cost, error=''):
    """组装 schema 2.0 结果记录，并保留旧字段供 navi / nav_end 读取

    判定规则：
      * 题目原文缺失 -> failed；
      * 场景不属于 火焰/小溪/草地 -> failed（没有编号，不能打靶）；
      * 两者都有 -> success，code 为 6/7/8。

    兼容字段：answer 仍是算术结果；fruit 保留空串（水果映射已下线）；
    question / answer_text / code 的键与语义保持原样，下游无需改动。
    """
    question = (result.get('question') or '').strip()
    label = result.get('scene') or ''
    description = (result.get('description') or label).strip()
    answer = answer_number(result)
    code = SCENE_CODE.get(label)

    if not question:
        status = 'failed'
        error_text = _error_text(error, '内容无法理解：模型未返回题目原文')
    elif code is None:
        status = 'failed'
        error_text = _error_text(error, '内容无法理解：场景不属于 火焰/小溪/草地')
    else:
        status = 'success'
        error_text = None

    return {
        'schema_version': SCHEMA_VERSION,
        'status': status,
        'question_text': question,
        'scene_description': description,
        'elapsed_time': round(float(cost), 3),
        'error': error_text,
        # ---- 以下为旧字段，保持键存在，避免 navi / nav_end 读取时 KeyError ----
        'question': question,
        'answer': answer,
        'answer_text': result.get('answer', ''),
        'fruit': '',
        'scene': label,
        'code': code,
        'stamp': time.time(),
    }


def save_result(result, cost=0.0, error=''):
    """把识别结果落盘，供 navi / nav_end 跨进程读取（数据存储）"""
    data = build_record(result, cost, error)
    try:
        if not os.path.isdir(SAVE_DIR):
            os.makedirs(SAVE_DIR)
        tmp = RESULT_JSON + '.tmp'
        with open(tmp, 'w') as fp:
            json.dump(data, fp, ensure_ascii=False)
        os.rename(tmp, RESULT_JSON)
        rospy.loginfo('识别结果已保存：%s' % RESULT_JSON)
        return data
    except Exception as exc:
        rospy.logwarn('识别结果写入 %s 失败：%s' % (RESULT_JSON, exc))
        return data


def format_report(result, raw, cost):
    """把识别结果排成若干行文本，节点模式用 loginfo 逐行输出，一次性模式直接 print"""
    lines = [
        '',
        '=' * 58,
        '[1] 图片中的题目信息',
        '=' * 58,
        '  题目：%s' % (result.get('question') or '（未能读出，见下方原始返回）'),
        '  答案：%s' % (result.get('answer') or '（未解析到）'),
        '',
        '=' * 58,
        '[2] 图片中的场景',
        '=' * 58,
        '  场景：%s' % (result.get('scene') or '未识别为 火焰/小溪/草地 之一'),
        '  编号：%s' % (result.get('code') if result.get('code') else '无'),
        '  描述：%s' % (result.get('description') or '（未能描述，见下方原始返回）'),
        '',
        '=' * 58,
        '[3] 模型原始返回',
        '=' * 58,
    ]
    for line in (raw or '').splitlines():
        lines.append('  %s' % line)
    lines.append('耗时 %.2f s' % cost)
    lines.append('=' * 58)
    return lines


# ---------------------------------------------------------------- 语音播报

DEFAULT_VOICE_TOPIC = '/voiceWords'


def is_valid_result(result):
    """识别是否成功：拿到题目原文且有场景编号（6/7/8）才算可用结果。
    失败时仍然落盘并打印，只是不播报。
    """
    return (bool(result)
            and bool((result.get('question') or '').strip())
            and result.get('code') is not None)


def build_speech(result):
    """播报内容：答案 + 场景 + 编号（与之前「答案 + 水果 + 编号」等长，不会拖时）。"""
    parts = []
    answer = (result.get('answer') or '').strip()
    if answer:
        parts.append('答案是%s' % answer)

    label = result.get('scene') or ''
    if label and result.get('code') is not None:
        parts.append('场景是%s，编号%d' % (label, result['code']))

    return '，'.join(parts) if parts else '场景识别完成'


def wait_for_subscriber(pub, timeout):
    """等订阅者连上，避免消息发空（tts 节点未启动时不会一直死等）"""
    deadline = time.time() + timeout
    while time.time() < deadline and not rospy.is_shutdown():
        if pub.get_num_connections() > 0:
            return True
        time.sleep(0.1)
    return False


def speak(text, topic=None, wait_conn=2.0, hold=1.0):
    """把文字发到 /voiceWords，由 robot_voice/tts_subscribe 合成语音。
    wait_conn 是等订阅者连上（一次性模式进程活得很短，不等就会丢消息）；
    hold 是发布后停留一会儿，确保消息发出去再退出。
    """
    if not text:
        return False
    topic = topic or rospy.get_param('~voice_topic', DEFAULT_VOICE_TOPIC)
    rospy.loginfo('播报：%s' % text)
    pub = rospy.Publisher(topic, String, queue_size=10)

    if not wait_for_subscriber(pub, wait_conn):
        rospy.logwarn('语音话题 %s 暂无订阅者（TTS 节点没启动？），消息可能丢失' % topic)

    pub.publish(String(data=text))
    time.sleep(hold)
    return True


# ---------------------------------------------------------------- 节点

class CardRecognizer(object):

    def __init__(self):
        self.image_topic = rospy.get_param('~image_topic', '/usb_cam/image_raw')
        self.result_topic = rospy.get_param('~result_topic', '/vision_result')
        self.auto_once = str(rospy.get_param('~auto_once', True)).lower() in ('true', '1', 'yes', 'on')
        self.warmup_frames = int(rospy.get_param('~warmup_frames', 10))
        self.max_retry = int(rospy.get_param('~max_retry', MODEL_RETRY))
        self.timeout = float(rospy.get_param('~model_timeout', MODEL_TIMEOUT_SEC))
        self.voice_enable = str(rospy.get_param('~voice_enable', True)).lower() in ('true', '1', 'yes', 'on')
        self.voice_topic = rospy.get_param('~voice_topic', DEFAULT_VOICE_TOPIC)
        self.answer_topic = rospy.get_param('~answer_topic', '/vision_answer')

        self.api_key = resolve_key()
        self.model = resolve_model()
        self.client = None
        if not self.api_key:
            rospy.logerr('没有可用的 API Key：填 API_KEY.py 的 YI_KEY，或设置 ARK_API_KEY')
        else:
            self._init_client()

        if not os.path.isdir(SAVE_DIR):
            os.makedirs(SAVE_DIR)

        self._lock = threading.Lock()
        self._srv_lock = threading.Lock()   # 服务串行化：并发调用排队各自执行一次，不复用结果
        self._frame = None
        self._frame_t = None                # 最近一帧的到达时刻，供服务校验新鲜度
        self._frame_count = 0
        self._auto_done = False
        self._busy = False
        self._trigger = threading.Event()
        self._last = {'question': '', 'answer': '', 'scene': '', 'description': '', 'code': None}

        # 结果话题加 latch：后启动的 navi / nav_end 也能拿到最后一帧结果
        self.pub = rospy.Publisher(self.result_topic, String, queue_size=10, latch=True)
        self.answer_pub = rospy.Publisher(self.answer_topic, Int32, queue_size=10, latch=True)
        # 语音发布者常驻：避免每次播报都新建，首条消息容易丢
        self.voice_pub = rospy.Publisher(self.voice_topic, String, queue_size=10)
        self.sub = rospy.Subscriber(self.image_topic, ROSImage, self._on_image, queue_size=1)
        self.srv = rospy.Service('scene_detection', Trigger, self._on_service)

        worker = threading.Thread(target=self._work_loop)
        worker.daemon = True
        worker.start()

        rospy.loginfo('=' * 58)
        rospy.loginfo('题卡识别节点已启动')
        rospy.loginfo('  图像话题: %s' % self.image_topic)
        rospy.loginfo('  结果话题: %s（场景编号）' % self.result_topic)
        rospy.loginfo('  答案话题: %s（算术结果）' % self.answer_topic)
        rospy.loginfo('  结果文件: %s（schema %s）' % (RESULT_JSON, SCHEMA_VERSION))
        rospy.loginfo('  语音话题: %s（%s）' % (self.voice_topic, '开启' if self.voice_enable else '关闭'))
        rospy.loginfo('  模型    : %s（单次超时 %.1f s，超时不重试）' % (self.model, self.timeout))
        rospy.loginfo('  场景映射: %s' % ', '.join('%s=%d' % (k, v) for k, v in SCENE_CODE.items()))
        rospy.loginfo('  触发方式: %s / rosparam set /detect 1 / rosservice call /scene_detection'
                      % ('启动自动识别一次' if self.auto_once else '仅手动触发'))
        rospy.loginfo('=' * 58)

    def _init_client(self):
        try:
            from openai import OpenAI
        except ImportError:
            rospy.logerr('缺少 openai 库，请执行：pip3 install -U openai')
            return
        try:
            self.client = OpenAI(api_key=self.api_key,
                                 base_url='https://ark.cn-beijing.volces.com/api/v3')
        except Exception as exc:
            rospy.logerr('初始化大模型客户端失败：%s' % exc)

    # ---------- 回调 ----------

    def _on_image(self, msg):
        img = imgmsg_to_cv2(msg)
        if img is None:
            return
        with self._lock:
            self._frame = img
            self._frame_t = time.time()
            self._frame_count += 1
            count = self._frame_count
        # 兼容原来的 rosparam 触发（每 10 帧查一次，避免 30Hz 频繁访问参数服务器）
        if count % 10 == 1 and rospy.get_param('/detect', 255) == 1:
            rospy.set_param('/detect', 255)
            self._trigger.set()
        # 启动自动识别一次：等曝光稳定
        if self.auto_once and not self._auto_done and count >= self.warmup_frames:
            self._auto_done = True
            rospy.loginfo('相机就绪（第 %d 帧），开始识别题卡' % count)
            self._trigger.set()

    def _on_service(self, _req):
        """同步阻塞执行一次识别，结果 JSON 放在 message 返回。

        与原实现的三点区别：
          1) 不再返回 self._last 缓存，也不再「触发后台线程 + 立刻回识别中」，
             调用方拿到的一定是本次新识别的结果；
          2) 用 _srv_lock 串行化，并发调用排队后各自重新识别，不复用别人的结果；
          3) 进入时先删掉旧的 identify_result.json，避免本次失败时下游
             读到上一局残留的结果。
        message 前缀见 SRV_TAG_*，决定下游能否回退 --once。
        """
        with self._srv_lock:
            with self._lock:
                frame = None if self._frame is None else self._frame.copy()
                frame_t = self._frame_t
            if frame is None:
                return TriggerResponse(success=False,
                                       message=SRV_TAG_NOCALL + '还没有收到图像')
            age = -1.0 if frame_t is None else time.time() - frame_t
            if age < 0 or age > SRV_FRAME_MAX_AGE:
                return TriggerResponse(
                    success=False,
                    message=SRV_TAG_NOCALL + '图像帧已过期（%.2f s），检查相机是否在发布' % age)
            try:
                if os.path.isfile(RESULT_JSON):
                    os.remove(RESULT_JSON)
                    rospy.loginfo('服务识别：已清理旧结果 %s' % RESULT_JSON)
            except OSError as exc:
                rospy.logwarn('服务识别：清理旧结果失败：%s' % exc)

            try:
                data, called = self._recognize_frame(frame)
            except Exception as exc:
                # 意外异常一律按「已调过模型」上报：宁可这次不给结果，
                # 也不能让下游再跑一遍 --once、把模型调用翻倍。
                rospy.logerr('服务识别异常：%s' % exc)
                return TriggerResponse(success=False,
                                       message=SRV_TAG_MODEL + '识别异常：%s' % exc)
            if not data:
                tag = SRV_TAG_MODEL if called else SRV_TAG_NOCALL
                return TriggerResponse(success=False, message=tag + '识别失败，详见节点日志')
            return TriggerResponse(success=True,
                                   message=json.dumps(data, ensure_ascii=False))

    # ---------- 识别 ----------

    def _work_loop(self):
        while not rospy.is_shutdown():
            if not self._trigger.wait(0.2):
                continue
            self._trigger.clear()
            self._recognize()

    def _grab(self):
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def _recognize(self):
        """自动触发 / rosparam 触发路径的入口，行为与原来完全一致：取最新帧后识别。

        真正的识别流程已搬到 _recognize_frame，供 /scene_detection 同步复用
        同一套写图 / 调模型 / 解析 / 落盘 / 发布流程，两条路径不重复实现。
        """
        if self._busy:
            return
        frame = self._grab()
        if frame is None:
            rospy.logwarn_throttle(5.0, '还没有收到图像，检查相机是否启动')
            return
        self._recognize_frame(frame)

    def _recognize_frame(self, frame):
        """对给定帧执行一次完整识别：写图 -> 调模型 -> 解析 -> 落盘 -> 话题发布 -> 播报。

        返回 (记录 dict 或 None, 是否真正调用过模型)。
        第二个元素供 /scene_detection 决定能否让下游回退 --once：
        写图失败 / 正在被占用时没有调模型，模型失败时已经调过。

        函数体由原 _recognize 原样搬来，只把提前返回的 return 换成带返回值的元组，
        并在落盘处保留下 save_result 的返回值。
        """
        if self._busy:
            # 已有识别在跑：明确告知"模型正在被占用"，下游不要因此再跑一遍 --once
            return None, True
        self._busy = True
        t0 = time.time()
        try:
            if not cv2.imwrite(SAVE_PATH, frame):
                rospy.logerr('图片写入失败，检查目录权限：%s' % SAVE_PATH)
                save_result({}, 0.0, error='图片读取失败：临时图片写入失败 %s' % SAVE_PATH)
                return None, False
            rospy.loginfo('已抓图：%s' % SAVE_PATH)

            raw, err = self._call_model(SAVE_PATH)
            cost = time.time() - t0
            if not raw:
                rospy.logerr('调用大模型失败：%s' % err)
                rospy.logerr('  %s' % explain_error(err))
                # 失败也落盘：下游读到的是一条带原因的 failed 记录，而不是空文件或旧结果
                save_result({}, cost, error='网络异常：%s' % err)
                return None, True

            result = parse_result(raw)
            with self._lock:
                self._last = result
            self._print_result(result, raw, cost)

            # 数据存储：schema 2.0 场景记录（含兼容旧读取方的字段）
            data = save_result(result, cost)

            # 场景编号发布到 /vision_result（6/7/8，认不出为空）
            code = result.get('code')
            self.pub.publish(String(data='' if code is None else str(code)))
            answer = answer_number(result)
            if answer is not None:
                self.answer_pub.publish(Int32(data=answer))

            # 播报：拿到场景编号才播，内容 = 答案 + 场景 + 编号
            if not self.voice_enable:
                return data, True
            if not is_valid_result(result):
                rospy.loginfo('未识别到有效场景编号，跳过语音播报')
                return data, True
            self._speak_async(build_speech(result))
            return data, True
        finally:
            self._busy = False

    def _speak_async(self, text):
        """异步播报：不阻塞识别线程，结果话题已先行发布，展示与后续处理不受影响"""
        rospy.loginfo('播报：%s' % text)

        def _worker():
            try:
                wait_for_subscriber(self.voice_pub, 2.0)
                self.voice_pub.publish(String(data=text))
            except Exception as exc:
                rospy.logwarn('语音播报失败：%s' % exc)

        speaker = threading.Thread(target=_worker)
        speaker.daemon = True
        speaker.start()

    def _call_model(self, img_path):
        if self.client is None:
            return '', '大模型客户端未初始化'
        return request_model(self.client, self.model, img_path, self.timeout, self.max_retry)

    def _print_result(self, result, raw, cost):
        for line in format_report(result, raw, cost):
            rospy.loginfo(line)


def parse_cli(argv=None):
    """手工解析命令行：roslaunch 会塞 __name:= 之类的参数，不能用 argparse"""
    argv = list(sys.argv[1:] if argv is None else argv)
    opts = {'once': False, 'topic': '', 'timeout': 0.0, 'model': '', 'model_timeout': 0.0}
    i = 0
    while i < len(argv):
        arg = argv[i]
        if arg == '--once':
            opts['once'] = True
        elif arg.startswith('--topic='):
            opts['topic'] = arg.split('=', 1)[1]
        elif arg.startswith('--timeout='):
            try:
                opts['timeout'] = float(arg.split('=', 1)[1])
            except ValueError:
                pass
        elif arg.startswith('--model='):
            opts['model'] = arg.split('=', 1)[1]
        elif arg.startswith('--model-timeout='):
            try:
                opts['model_timeout'] = float(arg.split('=', 1)[1])
            except ValueError:
                pass
        elif arg in ('--topic', '--timeout', '--model', '--model-timeout') and i + 1 < len(argv):
            value = argv[i + 1]
            if arg == '--timeout':
                try:
                    opts['timeout'] = float(value)
                except ValueError:
                    pass
            elif arg == '--model-timeout':
                try:
                    opts['model_timeout'] = float(value)
                except ValueError:
                    pass
            elif arg == '--topic':
                opts['topic'] = value
            else:
                opts['model'] = value
            i += 1
        i += 1
    return opts


def run_once(opts):
    """一次性模式：抓一帧 -> 识别 -> 打印 -> 播报 -> 退出，供 navi.py 以子进程调用"""
    rospy.init_node('identify_node', anonymous=True, disable_signals=True)

    topic = opts['topic'] or rospy.get_param('~image_topic', '/usb_cam/image_raw')
    timeout = opts['timeout'] or float(rospy.get_param('~timeout', 20.0))
    model = opts['model'] or resolve_model()
    model_timeout = (opts['model_timeout']
                     or float(rospy.get_param('~model_timeout', MODEL_TIMEOUT_SEC)))

    print('=' * 58, flush=True)
    print('[场景识别] 一次性模式（豆包视觉大模型）', flush=True)
    print('  图像话题: %s（最长 %.0f 秒）' % (topic, timeout), flush=True)
    print('  模型    : %s' % model, flush=True)
    print('  请求超时: %.1f 秒/次（超时不重试）' % model_timeout, flush=True)
    print('  场景映射: %s' % ', '.join('%s=%d' % (k, v) for k, v in SCENE_CODE.items()), flush=True)
    print('=' * 58, flush=True)

    grabber = FrameGrabber(topic)
    frame = grabber.wait(timeout)
    if frame is None:
        print('[失败] %.0f 秒内没有收到图像，请确认相机已启动且话题正确' % timeout, flush=True)
        return 2

    if not os.path.isdir(SAVE_DIR):
        os.makedirs(SAVE_DIR)
    if not cv2.imwrite(SAVE_PATH, frame):
        print('[失败] 图片写入失败，检查目录权限：%s' % SAVE_PATH, flush=True)
        save_result({}, 0.0, error='图片读取失败：临时图片写入失败 %s' % SAVE_PATH)
        return 2
    h, w = frame.shape[:2]
    print('已抓图：%s（%dx%d）' % (SAVE_PATH, w, h), flush=True)

    client, err = build_client()
    if client is None:
        print('[失败] %s' % err, flush=True)
        return 3

    # 单次 15 s（实测 8.0~11.3 s）+ 超时不重试：最坏仍是 15 s，留在裁判
    # 「20 s 无状态变化」红线内；只有连接重置之类的快速失败才会重试。
    t0 = time.time()
    raw, err = request_model(client, model, SAVE_PATH, model_timeout, MODEL_RETRY)
    cost = time.time() - t0
    if not raw:
        print('[失败] 调用大模型失败（单次超时 %.1f s，累计 %.1f s）' % (model_timeout, cost), flush=True)
        if _is_timeout_error(err):
            print('  超时原因: %.1f s 内模型没有返回；实测正常需 8~11 s，'
                  '若持续超时请先查网络，再考虑 --model-timeout 调大' % model_timeout, flush=True)
        print('  原始报错: %s' % err, flush=True)
        print('  %s' % explain_error(err), flush=True)
        save_result({}, cost, error='网络异常：%s' % err)
        return 3

    result = parse_result(raw)
    for line in format_report(result, raw, cost):
        print(line, flush=True)

    # 数据存储 + 话题发布：场景记录（schema 2.0）+ 算术结果
    data = save_result(result, cost)
    code = result.get('code')
    answer = answer_number(result)
    answer_pub = rospy.Publisher('/vision_answer', Int32, queue_size=1, latch=True)
    code_pub = rospy.Publisher('/vision_result', String, queue_size=1, latch=True)
    code_pub.publish(String(data='' if code is None else str(code)))
    if answer is not None:
        answer_pub.publish(Int32(data=answer))
    print('识别状态：%s' % (data.get('status') if data else '无'), flush=True)
    print('题目原文：%s' % (data.get('question_text') or '无'), flush=True)
    print('场景类型：%s' % (data.get('scene') or '未识别为 火焰/小溪/草地 之一'), flush=True)
    print('场景描述：%s' % (data.get('scene_description') or '无'), flush=True)
    print('旋转靶编号（算术结果）：%s' % (data.get('answer') if data else '无'), flush=True)
    print('移动靶编号（场景编号）：%s' % ('%s（%s）' % (code, data.get('scene', '')) if code else '无'), flush=True)
    rospy.sleep(0.5)

    # 一次性模式进程很快退出，这里同步播报，确保消息真正发出去
    voice_enable = str(rospy.get_param('~voice_enable', True)).lower() in ('true', '1', 'yes', 'on')
    if not voice_enable:
        print('语音播报已关闭', flush=True)
    elif not is_valid_result(result):
        print('未识别到有效题目/场景，跳过语音播报', flush=True)
    else:
        speech = build_speech(result)
        print('播报内容：%s' % speech, flush=True)
        speak(speech)

    return 0


def main():
    opts = parse_cli()
    if opts['once']:
        return run_once(opts)

    rospy.init_node('identify_node', anonymous=False)
    CardRecognizer()
    rospy.spin()
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except rospy.ROSInterruptException:
        sys.exit(1)

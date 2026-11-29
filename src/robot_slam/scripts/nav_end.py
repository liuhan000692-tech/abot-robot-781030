#!/usr/bin/env python
# -*- coding: utf-8 -*-

import json
import os
import threading
import time

import rospy
from std_msgs.msg import String, Int32

# 识别节点（abot_vlm/scripts/identify_service.py）落盘的结果文件
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
VISION_RESULT_FILE = os.path.abspath(os.path.join(
    SCRIPT_DIR, '..', '..', 'abot_vlm', 'temp', 'identify_result.json'))

# 靶位编号不再由语音关键词映射，改为：
#   旋转靶编号 = 题目算术运算结果（answer）
#   移动靶编号 = 水果编号（code：榴莲 6 / 杨桃 7 / 山竹 8）


def load_vision_result(timeout=90.0):
    """读取识别结果；识别还没完成时等待，超时返回 None"""
    deadline = time.time() + timeout
    last_warn = 0.0
    while not rospy.is_shutdown():
        try:
            with open(VISION_RESULT_FILE, 'r') as fp:
                return json.load(fp)
        except (IOError, OSError, ValueError):
            now = time.time()
            if now >= deadline:
                break
            if now - last_warn >= 5.0:
                rospy.loginfo('等待识别结果：%s' % VISION_RESULT_FILE)
                last_warn = now
            rospy.sleep(0.5)
    rospy.logwarn('未读取到识别结果文件：%s' % VISION_RESULT_FILE)
    return None


def apply_target_ids(data, speak_feedback=True):
    """用识别结果更新两个靶位编号，并同步到话题（界面显示与下游数据）"""
    if not data:
        return False

    answer = data.get('answer')
    code = data.get('code')
    fruit = data.get('fruit') or ''

    if answer is None or code is None:
        rospy.logwarn('识别结果不完整：算术结果=%s，水果编号=%s，无法确定靶位' % (answer, code))
        if speak_feedback:
            arrive_pub.publish('识别结果不完整，无法确定靶位编号')
        return False

    target_id1 = int(answer)
    target_id2 = int(code)

    target_id1_pub.publish(Int32(data=target_id1))
    target_id2_pub.publish(Int32(data=target_id2))

    rospy.loginfo('旋转靶编号（算术结果）：%d' % target_id1)
    rospy.loginfo('移动靶编号（水果编号）：%d（%s）' % (target_id2, fruit))

    if speak_feedback:
        feedback = '旋转靶为 %d 号，移动靶为 %s %d 号  比赛开始' % (target_id1, fruit, target_id2)
        arrive_pub.publish(feedback)
    return True


def chinese_callback(msg):
    """语音录制结束的触发信号。
    编号来源已替换为识别结果，语音文本不再参与编号判定。
    """
    rospy.loginfo('语音录制结束（%s），按识别结果确定靶位编号' % (msg.data or ''))
    data = load_vision_result(timeout=10.0)
    if not apply_target_ids(data, speak_feedback=True):
        rospy.logwarn('未能根据识别结果更新靶位编号')


def preload_result():
    """启动后先把识别结果灌入编号话题，latch 保证晚订阅的导航节点也能收到"""
    data = load_vision_result(timeout=120.0)
    if data:
        apply_target_ids(data, speak_feedback=False)


def chinese_subscriber():
    global target_id1_pub, target_id2_pub, arrive_pub
    # 节点初始化
    rospy.init_node('chinese_processor', anonymous=True)

    # 创建发布者（latch=True：导航节点启动较晚也能拿到最后一次编号）
    arrive_pub = rospy.Publisher('/voiceWords', String, queue_size=10)
    target_id1_pub = rospy.Publisher('target_id1_topic', Int32, queue_size=10, latch=True)
    target_id2_pub = rospy.Publisher('target_id2_topic', Int32, queue_size=10, latch=True)

    # 语音录制完成信号
    rospy.Subscriber('chinese_topic', String, chinese_callback)

    loader = threading.Thread(target=preload_result)
    loader.daemon = True
    loader.start()

    rospy.loginfo('中文指令处理器已启动（靶位编号取自识别结果）')
    rospy.spin()


if __name__ == '__main__':
    try:
        chinese_subscriber()
    except rospy.ROSInterruptException:
        pass

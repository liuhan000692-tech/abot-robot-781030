# -*- coding: utf-8 -*-
"""豆包场景识别链路：提示词、解析、落盘记录与播报文本。

identify_service.py 依赖 rospy / cv2 / ROS 消息包，没有 ROS 的机器上整组跳过，
避免把「环境缺失」误报成测试失败。
"""

import json
import os
import sys
import tempfile
import unittest

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.abspath(os.path.join(TESTS_DIR, '..', 'scripts'))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

try:
    import rospy  # noqa: F401
    import cv2  # noqa: F401
    from sensor_msgs.msg import Image  # noqa: F401
    from std_srvs.srv import Trigger  # noqa: F401
    HAS_ROS = True
except Exception:  # pragma: no cover - 无 ROS 环境（如 Windows 评审机）
    HAS_ROS = False

if HAS_ROS:
    import identify_service as service

RAW_OK = (
    '题目：盘子里有 2 个苹果，吃掉 1 个，还剩几个苹果？\n'
    '答案：1\n'
    '场景：白色题卡立在浅灰色桌面上，右侧能看到黑色边框。'
)


@unittest.skipUnless(HAS_ROS, '需要 ROS/cv2 环境（identify_service 依赖）')
class TestPrompt(unittest.TestCase):

    def test_prompt_asks_for_scene_and_drops_fruit(self):
        prompt = service.PROMPT
        self.assertIn('场景：', prompt)
        self.assertIn('题目：', prompt)
        for word in ('水果', '榴莲', '杨桃', '山竹'):
            self.assertNotIn(word, prompt)

    def test_schema_version_matches_scene_review(self):
        self.assertEqual(service.SCHEMA_VERSION, '2.0')


@unittest.skipUnless(HAS_ROS, '需要 ROS/cv2 环境（identify_service 依赖）')
class TestParseResult(unittest.TestCase):

    def test_parse_normal_response(self):
        result = service.parse_result(RAW_OK)
        self.assertEqual(result['question'], '盘子里有 2 个苹果，吃掉 1 个，还剩几个苹果？')
        self.assertEqual(result['answer'], '1')
        self.assertEqual(result['scene'], '白色题卡立在浅灰色桌面上，右侧能看到黑色边框。')

    def test_parse_tolerates_markdown_and_ascii_colon(self):
        raw = '**题目**: 3 + 4 = ?\n- 答案: 7\n场景: 桌面上有一张纸\n'
        result = service.parse_result(raw)
        self.assertEqual(result['question'], '3 + 4 = ?')
        self.assertEqual(result['answer'], '7')
        self.assertEqual(result['scene'], '桌面上有一张纸')

    def test_parse_missing_scene_is_empty(self):
        result = service.parse_result('题目：1+1=？\n答案：2')
        self.assertEqual(result['scene'], '')

    def test_parse_answer_fallback(self):
        result = service.parse_result('看图后我认为答案是 5，因为……')
        self.assertEqual(result['answer'], '5')


@unittest.skipUnless(HAS_ROS, '需要 ROS/cv2 环境（identify_service 依赖）')
class TestBuildRecord(unittest.TestCase):

    def test_success_record_matches_schema(self):
        record = service.build_record(service.parse_result(RAW_OK), 2.3456)
        self.assertEqual(record['schema_version'], '2.0')
        self.assertEqual(record['status'], 'success')
        self.assertIsNone(record['error'])
        self.assertEqual(record['elapsed_time'], 2.346)
        for key in ('question_text', 'scene_description'):
            self.assertTrue(record[key])

    def test_legacy_fields_keep_keys_but_no_code(self):
        record = service.build_record(service.parse_result(RAW_OK), 1.0)
        self.assertEqual(record['answer'], 1)
        self.assertEqual(record['fruit'], '')
        self.assertIsNone(record['code'])

    def test_missing_scene_becomes_failed(self):
        record = service.build_record(service.parse_result('题目：1+1=？\n答案：2'), 0.5)
        self.assertEqual(record['status'], 'failed')
        self.assertIn('内容无法理解', record['error'])

    def test_answer_number_handles_negative_and_missing(self):
        self.assertEqual(service.answer_number({'answer': ' -3 '}), -3)
        self.assertIsNone(service.answer_number({'answer': '无'}))


@unittest.skipUnless(HAS_ROS, '需要 ROS/cv2 环境（identify_service 依赖）')
class TestSpeechAndReport(unittest.TestCase):

    def test_is_valid_requires_question_and_scene(self):
        self.assertTrue(service.is_valid_result(service.parse_result(RAW_OK)))
        self.assertFalse(service.is_valid_result(service.parse_result('题目：只有题目')))
        self.assertFalse(service.is_valid_result(None))

    def test_speech_uses_answer_only(self):
        self.assertEqual(service.build_speech({'answer': '1', 'scene': '很长的场景'}), '答案是1')
        self.assertEqual(service.build_speech({'answer': '', 'scene': '场景'}), '场景识别完成')

    def test_report_has_scene_section_and_no_fruit(self):
        text = '\n'.join(service.format_report(service.parse_result(RAW_OK), RAW_OK, 1.2))
        self.assertIn('[2] 图片中的场景描述', text)
        self.assertNotIn('水果', text)


@unittest.skipUnless(HAS_ROS, '需要 ROS/cv2 环境（identify_service 依赖）')
class TestSaveResult(unittest.TestCase):

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self._old_path = service.RESULT_JSON
        self._old_dir = service.SAVE_DIR
        service.SAVE_DIR = self._tmp.name
        service.RESULT_JSON = os.path.join(self._tmp.name, 'identify_result.json')

    def tearDown(self):
        service.RESULT_JSON = self._old_path
        service.SAVE_DIR = self._old_dir
        self._tmp.cleanup()

    def test_saved_file_is_valid_schema_record(self):
        service.save_result(service.parse_result(RAW_OK), 1.5)

        with open(service.RESULT_JSON, encoding='utf-8') as fp:
            data = json.load(fp)

        self.assertEqual(data['schema_version'], '2.0')
        self.assertEqual(data['status'], 'success')
        self.assertIn('苹果', data['question_text'])
        self.assertIn('题卡', data['scene_description'])
        self.assertIsNone(data['code'])

    def test_failed_record_keeps_reason(self):
        service.save_result({}, 0.4, error='网络异常：连接超时')

        with open(service.RESULT_JSON, encoding='utf-8') as fp:
            data = json.load(fp)

        self.assertEqual(data['status'], 'failed')
        self.assertEqual(data['error'], '网络异常：连接超时')
        self.assertEqual(data['question_text'], '')
        self.assertIsNone(data['code'])

    def test_saved_file_survives_unicode_round_trip(self):
        service.save_result(service.parse_result(RAW_OK), 0.8)
        with open(service.RESULT_JSON, 'rb') as fp:
            text = fp.read().decode('utf-8')
        json.loads(text)
        self.assertIn('还剩几个苹果', text)


if __name__ == '__main__':
    unittest.main()

# -*- coding: utf-8 -*-
"""豆包场景识别链路：提示词、场景映射、解析、落盘记录与播报文本。

identify_service.py 依赖 rospy / cv2 / ROS 消息包，没有 ROS 的机器上整组跳过，
避免把「环境缺失」误报成测试失败。
"""

import json
import os
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.abspath(os.path.join(TESTS_DIR, '..', 'scripts'))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

def _missing_dependency():
    """返回缺失依赖的说明；依赖齐全时返回空串。

    只把 ImportError（依赖没装 / 装坏）当作跳过的理由：依赖齐全但
    identify_service 自身有语法或名称错误时，让 import 直接失败，
    不用 ``except Exception`` 把真实缺陷伪装成「环境不可用」。
    """
    for name in ('rospy', 'cv2', 'sensor_msgs.msg', 'std_srvs.srv'):
        try:
            __import__(name, fromlist=['_'])
        except ImportError as exc:
            return '缺少依赖 %s（%s）' % (name, exc)
    return ''


SKIP_REASON = _missing_dependency()

if not SKIP_REASON:
    import identify_service as service

requires_ros = unittest.skipUnless(not SKIP_REASON, SKIP_REASON or '需要 ROS/cv2 环境')

RAW_OK = (
    '题目：盘子里有 2 个苹果，吃掉 1 个，还剩几个苹果？\n'
    '答案：1\n'
    '场景：火焰\n'
    '描述：深色背景中一堆木柴正在燃烧，火苗很高。'
)


@requires_ros
class TestPromptAndMapping(unittest.TestCase):

    def test_prompt_asks_for_scene_classes(self):
        prompt = service.PROMPT
        for word in ('火焰', '小溪', '草地', '场景：', '题目：'):
            self.assertIn(word, prompt)
        for word in ('水果', '榴莲', '杨桃', '山竹'):
            self.assertNotIn(word, prompt)

    def test_scene_code_keeps_fruit_slots(self):
        self.assertEqual(service.SCENE_CODE,
                         {'火焰': 6, '小溪': 7, '草地': 8})

    def test_schema_version_matches_scene_review(self):
        self.assertEqual(service.SCHEMA_VERSION, '2.0')


@requires_ros
class TestNormalizeScene(unittest.TestCase):

    def test_exact_labels(self):
        self.assertEqual(service.normalize_scene('火焰'), '火焰')
        self.assertEqual(service.normalize_scene('小溪'), '小溪')
        self.assertEqual(service.normalize_scene('草地'), '草地')

    def test_common_aliases(self):
        for text in ('篝火', '火堆', '熊熊明火'):
            self.assertEqual(service.normalize_scene(text), '火焰')
        for text in ('溪流', '溪水', '河水'):
            self.assertEqual(service.normalize_scene(text), '小溪')
        for text in ('草坪', '草原'):
            self.assertEqual(service.normalize_scene(text), '草地')

    def test_fire_wins_over_grass_when_both_mentioned(self):
        self.assertEqual(service.normalize_scene('草地上的火堆'), '火焰')

    def test_unknown_and_empty(self):
        for text in ('', '其他', '城市街道', None):
            self.assertEqual(service.normalize_scene(text), '')

    def test_strips_punctuation(self):
        self.assertEqual(service.normalize_scene('火焰。'), '火焰')
        self.assertEqual(service.normalize_scene(' 小溪，'), '小溪')


@requires_ros
class TestParseResult(unittest.TestCase):

    def test_parse_normal_response(self):
        result = service.parse_result(RAW_OK)
        self.assertEqual(result['question'], '盘子里有 2 个苹果，吃掉 1 个，还剩几个苹果？')
        self.assertEqual(result['answer'], '1')
        self.assertEqual(result['scene'], '火焰')
        self.assertEqual(result['code'], 6)
        self.assertIn('木柴正在燃烧', result['description'])

    def test_description_falls_back_to_label(self):
        result = service.parse_result('题目：1+1=？\n答案：2\n场景：小溪')
        self.assertEqual(result['scene'], '小溪')
        self.assertEqual(result['description'], '小溪')

    def test_parse_tolerates_markdown_and_ascii_colon(self):
        raw = '**题目**: 3 + 4 = ?\n- 答案: 7\n场景: 草坪\n'
        result = service.parse_result(raw)
        self.assertEqual(result['question'], '3 + 4 = ?')
        self.assertEqual(result['answer'], '7')
        self.assertEqual(result['scene'], '草地')

    def test_unknown_scene_has_no_code(self):
        result = service.parse_result('题目：1+1=？\n答案：2\n场景：其他')
        self.assertEqual(result['scene'], '')
        self.assertIsNone(result['code'])

    def test_parse_answer_fallback(self):
        result = service.parse_result('看图后我认为答案是 5，因为……')
        self.assertEqual(result['answer'], '5')


@requires_ros
class TestBuildRecord(unittest.TestCase):

    def test_success_record_matches_schema(self):
        record = service.build_record(service.parse_result(RAW_OK), 2.3456)
        self.assertEqual(record['schema_version'], '2.0')
        self.assertEqual(record['status'], 'success')
        self.assertIsNone(record['error'])
        self.assertEqual(record['elapsed_time'], 2.346)
        self.assertEqual(record['code'], 6)
        self.assertEqual(record['scene'], '火焰')
        self.assertIn('木柴', record['scene_description'])
        self.assertTrue(record['question_text'])

    def test_legacy_fields_stay_compatible(self):
        record = service.build_record(service.parse_result(RAW_OK), 1.0)
        self.assertEqual(record['answer'], 1)
        self.assertEqual(record['answer_text'], '1')
        self.assertEqual(record['fruit'], '')
        self.assertEqual(record['code'], 6)
        self.assertIn('stamp', record)

    def test_unknown_scene_becomes_failed(self):
        record = service.build_record(
            service.parse_result('题目：1+1=？\n答案：2\n场景：其他'), 0.5)
        self.assertEqual(record['status'], 'failed')
        self.assertIn('场景不属于', record['error'])
        self.assertIsNone(record['code'])

    def test_missing_question_becomes_failed(self):
        record = service.build_record({'scene': '火焰', 'description': '火焰'}, 0.5)
        self.assertEqual(record['status'], 'failed')
        self.assertIn('题目原文', record['error'])

    def test_error_object_is_stringified(self):
        """error 传异常对象时不能崩，也不能把对象写进 JSON。"""
        record = service.build_record({}, 0.2, error=TimeoutError('连接超时'))
        self.assertEqual(record['status'], 'failed')
        self.assertEqual(record['error'], '连接超时')
        json.dumps(record, ensure_ascii=False)

    def test_answer_number_handles_negative_and_missing(self):
        self.assertEqual(service.answer_number({'answer': ' -3 '}), -3)
        self.assertIsNone(service.answer_number({'answer': '无'}))


@requires_ros
class TestSpeechAndReport(unittest.TestCase):

    def test_is_valid_requires_question_and_code(self):
        self.assertTrue(service.is_valid_result(service.parse_result(RAW_OK)))
        self.assertFalse(service.is_valid_result(
            service.parse_result('题目：只有题目\n场景：其他')))
        self.assertFalse(service.is_valid_result(None))

    def test_speech_mentions_answer_scene_and_code(self):
        result = service.parse_result(RAW_OK)
        self.assertEqual(service.build_speech(result), '答案是1，场景是火焰，编号6')

    def test_speech_without_answer(self):
        result = {'answer': '', 'scene': '小溪', 'code': 7}
        self.assertEqual(service.build_speech(result), '场景是小溪，编号7')

    def test_report_has_scene_section_and_no_fruit(self):
        text = '\n'.join(service.format_report(service.parse_result(RAW_OK), RAW_OK, 1.2))
        self.assertIn('[2] 图片中的场景', text)
        self.assertIn('场景：火焰', text)
        self.assertIn('编号：6', text)
        self.assertNotIn('水果', text)


@requires_ros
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
        self.assertEqual(data['code'], 6)
        self.assertEqual(data['scene'], '火焰')
        self.assertIn('苹果', data['question_text'])
        self.assertIn('木柴', data['scene_description'])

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
        self.assertIn('火焰', text)


@requires_ros
class TestRequestModelRetry(unittest.TestCase):
    """重试策略：超时不重试（避免叠加吃满时间预算），快速失败才重试。"""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.img = os.path.join(self._tmp.name, 'img.jpg')
        with open(self.img, 'wb') as fp:
            fp.write(b'\xff\xd8fake-jpeg')

    def tearDown(self):
        self._tmp.cleanup()

    def _make_client(self, error):
        holder = {'calls': 0}

        def create(**_kwargs):
            holder['calls'] += 1
            raise error

        client = SimpleNamespace(chat=SimpleNamespace(
            completions=SimpleNamespace(create=create)))
        return client, holder

    def test_timeout_stops_after_first_attempt(self):
        client, holder = self._make_client(TimeoutError('Request timed out.'))
        with mock.patch.object(service.rospy, 'sleep', return_value=None):
            raw, err = service.request_model(client, 'm', self.img, 0.5, 3)
        self.assertEqual(raw, '')
        self.assertEqual(holder['calls'], 1)
        self.assertIn('timed out', err)

    def test_fast_failure_is_retried(self):
        client, holder = self._make_client(ConnectionError('connection reset by peer'))
        with mock.patch.object(service.rospy, 'sleep', return_value=None):
            _raw, err = service.request_model(client, 'm', self.img, 0.5, 3)
        self.assertEqual(holder['calls'], 3)
        self.assertIn('connection reset', err)

    def test_timeout_can_be_retried_when_allowed(self):
        client, holder = self._make_client(TimeoutError('Request timed out.'))
        with mock.patch.object(service.rospy, 'sleep', return_value=None):
            service.request_model(client, 'm', self.img, 0.5, 2, retry_on_timeout=True)
        self.assertEqual(holder['calls'], 2)

    def test_default_timeout_covers_measured_latency(self):
        """实测 8.0~11.3 s，默认超时必须留有余量，否则会稳定超时。"""
        self.assertGreaterEqual(service.MODEL_TIMEOUT_SEC, 12.0)


if __name__ == '__main__':
    unittest.main()

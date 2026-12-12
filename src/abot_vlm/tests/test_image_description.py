# -*- coding: utf-8 -*-
"""独立图文理解工具的数据约定：字段顺序、序列化、异常分类与复用链路。

注意：这些用例只验证「结果如何表达与流转」，不验证模型理解图片的能力。
"""

import io
import json
import os
import sys
import tempfile
import unittest

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.abspath(os.path.join(TESTS_DIR, '..', 'scripts'))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from scene_review import (ERROR_CONTENT, ERROR_IMAGE, ERROR_LABELS,  # noqa: E402
                          ERROR_NETWORK, ERROR_UNKNOWN, ImageDescription,
                          ReviewLogger, display_result, failure, success)

QUESTION = '盘子里有 2 个苹果，吃掉 1 个，还剩几个苹果？'
SCENE = '白色题卡立在桌面中央，背景是浅灰色地面'


class TestImageDescription(unittest.TestCase):

    def test_field_order_and_defaults(self):
        self.assertEqual(ImageDescription._fields,
                         ('question_text', 'scene_description',
                          'status', 'elapsed_time', 'error'))
        description = ImageDescription()
        self.assertEqual(description.question_text, '')
        self.assertEqual(description.scene_description, '')
        self.assertEqual(description.status, 'unknown')
        self.assertEqual(description.elapsed_time, 0.0)
        self.assertEqual(description.error, '')

    def test_to_dict_keeps_design_format(self):
        description = success(QUESTION, SCENE, elapsed_time=2.35)
        data = description.to_dict()
        self.assertEqual(sorted(data), sorted([
            'question_text', 'scene_description', 'status', 'elapsed_time', 'error',
        ]))
        self.assertEqual(data['status'], 'success')
        self.assertEqual(data['elapsed_time'], 2.35)

    def test_chinese_json_round_trip(self):
        text = json.dumps(success(QUESTION, SCENE).to_dict(), ensure_ascii=False)
        self.assertIn(QUESTION, text)
        self.assertEqual(json.loads(text)['scene_description'], SCENE)

    def test_success_factory_is_valid(self):
        description = success(QUESTION, SCENE, elapsed_time=1.5)
        self.assertEqual(description.validate(), [])
        self.assertTrue(description.is_valid())

        record = description.to_result_dict()
        self.assertEqual(record['schema_version'], '2.0')
        self.assertIsNone(record['error'])

    def test_failure_factory_marks_failed_with_label(self):
        cases = [
            (ERROR_IMAGE, '图片读取失败'),
            (ERROR_NETWORK, '网络异常'),
            (ERROR_CONTENT, '内容无法理解'),
            (ERROR_UNKNOWN, '未知错误'),
            ('unexpected', '未知错误'),
        ]
        for category, label in cases:
            with self.subTest(category=category):
                description = failure(category, '补充说明')
                self.assertEqual(description.status, 'failed')
                self.assertTrue(description.error.startswith(label))
                self.assertIn('补充说明', description.error)
                self.assertEqual(description.validate(), [])

    def test_failure_without_detail_still_valid(self):
        description = failure(ERROR_CONTENT)
        self.assertEqual(description.error, ERROR_LABELS[ERROR_CONTENT])
        self.assertEqual(description.validate(), [])

    def test_false_error_is_not_silently_dropped(self):
        """error=False 不能被 or 吞成 None，必须原样留给校验层报错。"""
        description = ImageDescription(status='failed', elapsed_time=1.0, error=False)
        record = description.to_result_dict()
        self.assertIs(record['error'], False)
        self.assertIn('异常信息字段必须是字符串或 null', description.validate())
        self.assertFalse(description.is_valid())

    def test_zero_error_is_not_silently_dropped(self):
        description = ImageDescription(status='failed', elapsed_time=1.0, error=0)
        self.assertEqual(description.to_result_dict()['error'], 0)
        self.assertFalse(description.is_valid())

    def test_failure_accepts_exception_detail(self):
        """直接传异常对象不能让 failure() 崩在 .strip() 上。"""
        description = failure(ERROR_NETWORK, TimeoutError('timed out after 8s'))
        self.assertEqual(description.error, '网络异常：timed out after 8s')
        self.assertEqual(description.validate(), [])

    def test_exception_as_error_field_is_rejected_not_crashed(self):
        description = ImageDescription(status='failed', elapsed_time=0.5,
                                       error=TimeoutError('timed out'))
        self.assertIn('异常信息字段必须是字符串或 null', description.validate())
        self.assertFalse(description.is_valid())

    def test_failed_without_reason_is_invalid(self):
        description = ImageDescription(status='failed', elapsed_time=1.0)
        self.assertFalse(description.is_valid())
        self.assertIn('error 不能为空（status=failed 时必须说明失败原因）',
                      description.validate())

    def test_unknown_status_allows_empty_text(self):
        description = ImageDescription(status='unknown', elapsed_time=0.2)
        self.assertEqual(description.validate(), [])

    def test_invalid_status_and_elapsed_rejected(self):
        self.assertTrue(ImageDescription(status='ok').validate())
        self.assertTrue(ImageDescription(status='unknown', elapsed_time=-1).validate())


class TestReuseExistingModules(unittest.TestCase):

    def test_display_and_logger_share_the_same_record(self):
        description = success(QUESTION, SCENE, elapsed_time=1.2)
        record = description.to_result_dict()

        out = io.StringIO()
        self.assertTrue(display_result(record, stream=out))
        text = out.getvalue()
        self.assertIn(QUESTION, text)
        self.assertIn(SCENE, text)
        self.assertNotIn('None', text)

        with tempfile.TemporaryDirectory() as directory:
            logger = ReviewLogger(os.path.join(directory, 'review.jsonl'))
            logger.log(record)
            entries, skipped = logger.tail(10)
        self.assertEqual(skipped, 0)
        self.assertEqual(entries[0]['question_text'], QUESTION)


if __name__ == '__main__':
    unittest.main()

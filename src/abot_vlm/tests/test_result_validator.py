# -*- coding: utf-8 -*-
"""数据有效性检查：对应任务书 T01/T02/T03/T06 及补充边界。"""

import os
import sys
import unittest

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.abspath(os.path.join(TESTS_DIR, '..', 'scripts'))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from scene_review.result_validator import (format_errors, is_valid_result,  # noqa: E402
                                           validate_result)


def make_result(**overrides):
    data = {
        'schema_version': '2.0',
        'status': 'success',
        'question_text': '盒子里有 3 排铅笔，每排 4 支，一共多少支？',
        'scene_description': '白底题卡居中，右侧放着一个纸盒',
        'elapsed_time': 1.5,
        'error': None,
    }
    data.update(overrides)
    return data


class TestValidateResult(unittest.TestCase):

    def test_t01_valid_result_has_no_error(self):
        self.assertEqual(validate_result(make_result()), [])
        self.assertTrue(is_valid_result(make_result()))

    def test_t02_empty_scene_description(self):
        errors = validate_result(make_result(scene_description='   '))
        self.assertIn('scene_description 不能为空', errors)

    def test_t03_empty_question_text(self):
        errors = validate_result(make_result(question_text=''))
        self.assertIn('question_text 不能为空', errors)

    def test_t06_negative_elapsed_rejected(self):
        self.assertIn('耗时字段无效', validate_result(make_result(elapsed_time=-0.1)))

    def test_elapsed_must_be_finite_number(self):
        for value in (float('nan'), float('inf'), '1.0', None, True):
            with self.subTest(value=value):
                self.assertIn('耗时字段无效', validate_result(make_result(elapsed_time=value)))

    def test_non_dict_rejected(self):
        self.assertEqual(validate_result(['not', 'a', 'dict']), ['数据格式错误'])
        self.assertEqual(validate_result(None), ['数据格式错误'])

    def test_invalid_status_rejected(self):
        self.assertIn('状态字段无效', validate_result(make_result(status='ok')))

    def test_failed_status_needs_no_text_fields(self):
        data = make_result(status='failed', question_text='', scene_description='',
                           error='未识别到题卡')
        self.assertEqual(validate_result(data), [])

    def test_error_field_must_be_str_or_none(self):
        self.assertIn('异常信息字段必须是字符串或 null',
                      validate_result(make_result(error=500)))
        self.assertEqual(validate_result(make_result(error=None)), [])
        self.assertEqual(validate_result(make_result(error='超时')), [])

    def test_schema_version_must_match_exactly(self):
        """版本号严格等于 SCHEMA_VERSION，旧版本/随意字符串/错误类型都拒绝。"""
        expected = 'schema_version 必须为 2.0'
        for value in (None, '', '1.0', 'abc', '2', 2.0, 2, ['2.0']):
            with self.subTest(value=value):
                self.assertIn(expected, validate_result(make_result(schema_version=value)))
        self.assertEqual(validate_result(make_result(schema_version='2.0')), [])

    def test_failed_status_requires_error_reason(self):
        base = make_result(status='failed', question_text='', scene_description='')
        for value in (None, '', '   '):
            with self.subTest(value=value):
                self.assertIn('error 不能为空（status=failed 时必须说明失败原因）',
                              validate_result(dict(base, error=value)))
        self.assertEqual(validate_result(dict(base, error='相机未就绪')), [])

    def test_unknown_status_allows_empty_content(self):
        data = make_result(status='unknown', question_text=None,
                           scene_description=None, error=None)
        self.assertEqual(validate_result(data), [])

    def test_text_fields_type_checked_in_any_status(self):
        for status in ('success', 'failed', 'unknown'):
            overrides = {'status': status, 'error': 'x' if status == 'failed' else None}
            with self.subTest(status=status):
                errors = validate_result(make_result(question_text=123, **overrides))
                self.assertIn('question_text 必须是字符串', errors)
                errors = validate_result(make_result(scene_description=['a'], **overrides))
                self.assertIn('scene_description 必须是字符串', errors)

    def test_huge_integer_elapsed_does_not_raise(self):
        """10**400 转 float 会抛 OverflowError，校验必须自己兜住而不是崩溃。"""
        errors = validate_result(make_result(elapsed_time=10 ** 400))
        self.assertIn('耗时字段无效', errors)

    def test_multiple_errors_collected_at_once(self):
        errors = validate_result(make_result(status='success', question_text='',
                                             scene_description='', elapsed_time=-1))
        self.assertEqual(len(errors), 3)

    def test_format_errors_joins_with_semicolon(self):
        self.assertEqual(format_errors(['甲', '乙']), '甲；乙')
        self.assertEqual(format_errors([]), '')


if __name__ == '__main__':
    unittest.main()

# -*- coding: utf-8 -*-
"""T00 组：展示数据结构本身的默认值、字段与序列化。"""

import json
import os
import sys
import unittest

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.abspath(os.path.join(TESTS_DIR, '..', 'scripts'))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from scene_review.result_schema import (SCHEMA_VERSION, STATUS_FAILED,  # noqa: E402
                                        STATUS_SUCCESS, STATUS_UNKNOWN,
                                        VALID_STATUS, SceneReviewResult)


class TestSceneReviewResult(unittest.TestCase):

    def test_default_values(self):
        result = SceneReviewResult()
        self.assertEqual(result.schema_version, SCHEMA_VERSION)
        self.assertEqual(result.status, STATUS_UNKNOWN)
        self.assertEqual(result.question_text, '')
        self.assertEqual(result.scene_description, '')
        self.assertEqual(result.elapsed_time, 0.0)
        self.assertIsNone(result.error)

    def test_to_dict_keys_match_schema(self):
        data = SceneReviewResult().to_dict()
        self.assertEqual(sorted(data.keys()), sorted([
            'schema_version', 'status', 'question_text',
            'scene_description', 'elapsed_time', 'error',
        ]))

    def test_to_dict_keeps_values(self):
        result = SceneReviewResult(
            status=STATUS_SUCCESS,
            question_text='题面',
            scene_description='场景',
            elapsed_time=1.25,
        )
        data = result.to_dict()
        self.assertEqual(data['status'], STATUS_SUCCESS)
        self.assertEqual(data['question_text'], '题面')
        self.assertEqual(data['scene_description'], '场景')
        self.assertEqual(data['elapsed_time'], 1.25)

    def test_to_dict_is_json_serializable_with_chinese(self):
        result = SceneReviewResult(
            status=STATUS_FAILED,
            question_text='一箱苹果有多少个？',
            scene_description='桌面上放着题卡和一个盒子',
            elapsed_time=3.5,
            error='线缆松动',
        )
        text = json.dumps(result.to_dict(), ensure_ascii=False)
        self.assertIn('一箱苹果有多少个？', text)
        self.assertEqual(json.loads(text), result.to_dict())

    def test_status_constants_are_valid(self):
        self.assertIn(STATUS_SUCCESS, VALID_STATUS)
        self.assertIn(STATUS_FAILED, VALID_STATUS)
        self.assertIn(STATUS_UNKNOWN, VALID_STATUS)


if __name__ == '__main__':
    unittest.main()

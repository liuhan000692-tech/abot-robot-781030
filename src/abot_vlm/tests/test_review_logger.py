# -*- coding: utf-8 -*-
"""复核日志（P1）：只写合法记录、不写半条、可读回。"""

import json
import os
import sys
import tempfile
import unittest

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.abspath(os.path.join(TESTS_DIR, '..', 'scripts'))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from scene_review.review_logger import DEFAULT_LOG_DIR, ReviewLogger  # noqa: E402

VALID_RESULT = {
    'schema_version': '2.0',
    'status': 'success',
    'question_text': '一共有多少支铅笔？',
    'scene_description': '题卡居中，旁边是纸盒',
    'elapsed_time': 2.0,
    'error': None,
}


class TestReviewLogger(unittest.TestCase):

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.path = os.path.join(self._tmp.name, 'nested', 'review.jsonl')
        self.logger = ReviewLogger(self.path)

    def tearDown(self):
        self._tmp.cleanup()

    def test_default_path_lives_under_temp(self):
        self.assertTrue(ReviewLogger().path.endswith('review.jsonl'))
        self.assertIn('temp', DEFAULT_LOG_DIR)

    def test_log_creates_directory_and_appends_line(self):
        self.assertEqual(self.logger.log(VALID_RESULT), self.path)
        self.logger.log(dict(VALID_RESULT, elapsed_time=3.0))

        with open(self.path, encoding='utf-8') as fp:
            lines = [line for line in fp if line.strip()]

        self.assertEqual(len(lines), 2)
        self.assertEqual(json.loads(lines[0])['question_text'], '一共有多少支铅笔？')

    def test_log_rejects_invalid_data_without_writing(self):
        with self.assertRaises(ValueError):
            self.logger.log(dict(VALID_RESULT, status='成功'))
        self.assertFalse(os.path.exists(self.path))

    def test_log_rejects_unserializable_payload(self):
        # 校验只看已知字段，未知字段里的对象要靠序列化阶段兜住
        with self.assertRaises(ValueError):
            self.logger.log(dict(VALID_RESULT, extra=object()))
        self.assertFalse(os.path.exists(self.path))

    def test_tail_reads_back_and_skips_broken_lines(self):
        self.logger.log(VALID_RESULT)
        with open(self.path, 'a', encoding='utf-8') as fp:
            fp.write('{broken line\n')
        self.logger.log(dict(VALID_RESULT, status='failed', question_text='',
                             scene_description='', error='未采集到图像'))

        entries, skipped = self.logger.tail(limit=10)
        self.assertEqual(skipped, 1)
        self.assertEqual(len(entries), 2)
        self.assertEqual(entries[-1]['status'], 'failed')

    def test_tail_on_missing_file_is_empty(self):
        entries, skipped = ReviewLogger(os.path.join(self._tmp.name, 'none.jsonl')).tail()
        self.assertEqual(entries, [])
        self.assertEqual(skipped, 0)


if __name__ == '__main__':
    unittest.main()

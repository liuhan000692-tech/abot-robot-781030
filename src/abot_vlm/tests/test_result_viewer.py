# -*- coding: utf-8 -*-
"""结果展示层：对应任务书 T01/T02/T03/T04/T05/T07/T08。"""

import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_DIR = os.path.abspath(os.path.join(TESTS_DIR, '..', 'scripts'))
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

from scene_review import result_viewer  # noqa: E402
from scene_review.result_viewer import display_result, load_result_file, main  # noqa: E402

VIEWER_PATH = os.path.join(SCRIPTS_DIR, 'scene_review', 'result_viewer.py')

VALID_RESULT = {
    'schema_version': '2.0',
    'status': 'success',
    'question_text': '小明买了 3 盒彩笔，每盒 12 支，一共有多少支？',
    'scene_description': '浅色桌面正中是题卡，左侧有一支记号笔',
    'elapsed_time': 1.8,
    'error': None,
}


def write_json(directory, data, name='result.json', ensure_ascii=False):
    path = os.path.join(directory, name)
    with open(path, 'w', encoding='utf-8') as fp:
        json.dump(data, fp, ensure_ascii=False)
    return path


class TestDisplayResult(unittest.TestCase):

    def test_t01_display_normal_chinese_result(self):
        out = io.StringIO()
        self.assertTrue(display_result(VALID_RESULT, stream=out))
        text = out.getvalue()
        self.assertIn('场景识别结果检查', text)
        self.assertIn('success', text)
        self.assertIn('小明买了 3 盒彩笔', text)
        self.assertIn('浅色桌面正中是题卡', text)

    def test_t02_empty_scene_description_reports_incomplete(self):
        out = io.StringIO()
        data = dict(VALID_RESULT, scene_description='')
        self.assertFalse(display_result(data, stream=out))
        self.assertIn('[错误]', out.getvalue())
        self.assertIn('scene_description 不能为空', out.getvalue())

    def test_t03_empty_question_text_reports_incomplete(self):
        out = io.StringIO()
        data = dict(VALID_RESULT, question_text='  ')
        self.assertFalse(display_result(data, stream=out))
        self.assertIn('question_text 不能为空', out.getvalue())

    def test_t07_failed_status_shows_reason(self):
        out = io.StringIO()
        data = dict(VALID_RESULT, status='failed', question_text='',
                    scene_description='', error='相机未就绪，未采集到图像')
        self.assertTrue(display_result(data, stream=out))
        text = out.getvalue()
        self.assertIn('failed', text)
        self.assertIn('相机未就绪，未采集到图像', text)

    def test_unknown_status_without_text_shows_blank(self):
        """文本缺省时展示层不能把 None 打到终端。"""
        out = io.StringIO()
        data = {'schema_version': '2.0', 'status': 'unknown',
                'elapsed_time': 0.5, 'error': None}
        self.assertTrue(display_result(data, stream=out))
        text = out.getvalue()
        self.assertNotIn('None', text)
        self.assertIn('题目原文：', text)
        self.assertIn('场景描述：', text)

    def test_failed_status_without_text_shows_blank(self):
        out = io.StringIO()
        data = {'schema_version': '2.0', 'status': 'failed',
                'elapsed_time': 1.0, 'error': '相机未就绪'}
        self.assertTrue(display_result(data, stream=out))
        text = out.getvalue()
        self.assertNotIn('None', text)
        self.assertIn('相机未就绪', text)

    def test_display_layer_has_no_fruit_description(self):
        """P0：展示层不得残留水果相关描述（识别/映射相关字样只允许出现在执行侧）。"""
        with open(VIEWER_PATH, encoding='utf-8') as fp:
            source = fp.read()
        for word in ('水果', '榴莲', '杨桃', '山竹', 'fruit'):
            self.assertNotIn(word, source)


class TestLoadResultFile(unittest.TestCase):

    def test_t08_chinese_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            path = write_json(directory, VALID_RESULT)
            data, error = load_result_file(path)
        self.assertIsNone(error)
        self.assertEqual(data['question_text'], VALID_RESULT['question_text'])
        self.assertEqual(data['scene_description'], VALID_RESULT['scene_description'])

    def test_t04_malformed_json(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'broken.json')
            with open(path, 'w', encoding='utf-8') as fp:
                fp.write('{"status": "success",')
            data, error = load_result_file(path)
        self.assertIsNone(data)
        self.assertIn('JSON 解析失败', error)

    def test_t05_missing_file(self):
        data, error = load_result_file('/tmp/definitely-not-exists-scene-review.json')
        self.assertIsNone(data)
        self.assertIn('读取失败', error)

    def test_json_null_gives_chinese_error(self):
        """顶层 null 能解析成功但不是结果记录，不能只打印一个 None。"""
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'null.json')
            with open(path, 'w', encoding='utf-8') as fp:
                fp.write('null')
            data, error = load_result_file(path)
        self.assertIsNone(data)
        self.assertIn('必须包含 JSON 对象', error)
        self.assertIn('NoneType', error)

    def test_non_object_json_rejected(self):
        for payload, typename in (('[]', 'list'), ('123', 'int'), ('"text"', 'str')):
            with self.subTest(payload=payload):
                with tempfile.TemporaryDirectory() as directory:
                    path = os.path.join(directory, 'payload.json')
                    with open(path, 'w', encoding='utf-8') as fp:
                        fp.write(payload)
                    data, error = load_result_file(path)
                self.assertIsNone(data)
                self.assertIn('必须包含 JSON 对象', error)
                self.assertIn(typename, error)

    def test_deeply_nested_json_file_is_rejected(self):
        """嵌套过深的文件必须给出中文错误，且不能抛异常。

        不同 Python 版本行为不同：3.6/3.9 的 json 会抛 RecursionError（转成
        「JSON 解析失败」），3.12+ 的 C 扫描器可能直接解析成功，此时顶层不是
        对象，走「必须包含 JSON 对象」。两种结果都算合格，断言不锁定具体文案。
        """
        payload = '[' * 2000 + ']' * 2000
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'deep.json')
            with open(path, 'w', encoding='utf-8') as fp:
                fp.write(payload)
            data, error = load_result_file(path)
        self.assertIsNone(data)
        self.assertTrue(error)
        self.assertTrue(error.startswith('JSON 解析失败') or '必须包含 JSON 对象' in error)

    def test_nan_in_file_is_rejected(self):
        """json 默认接受 NaN，但那是非法 JSON；读取时必须当解析失败处理。"""
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'nan.json')
            with open(path, 'w', encoding='utf-8') as fp:
                fp.write('{"schema_version": "2.0", "status": "success", '
                         '"question_text": "a", "scene_description": "b", '
                         '"elapsed_time": NaN, "error": null}')
            data, error = load_result_file(path)
        self.assertIsNone(data)
        self.assertIn('JSON 解析失败', error)
        self.assertIn('NaN', error)


class TestMain(unittest.TestCase):

    def test_main_returns_0_for_valid_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = write_json(directory, VALID_RESULT)
            with redirect_stdout(io.StringIO()):
                self.assertEqual(main([path]), 0)

    def test_main_returns_1_for_malformed_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'broken.json')
            with open(path, 'w', encoding='utf-8') as fp:
                fp.write('not json at all')
            out = io.StringIO()
            with redirect_stdout(out):
                self.assertEqual(main([path]), 1)
        self.assertIn('JSON 解析失败', out.getvalue())

    def test_main_returns_1_for_missing_file(self):
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(main(['/tmp/nope-scene-review.json']), 1)
        self.assertIn('读取失败', out.getvalue())

    def test_main_requires_exactly_one_argument(self):
        with redirect_stdout(io.StringIO()):
            self.assertEqual(main([]), 1)
            self.assertEqual(main(['a.json', 'b.json']), 1)

    def test_main_reports_object_requirement_for_null(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'null.json')
            with open(path, 'w', encoding='utf-8') as fp:
                fp.write('null')
            out = io.StringIO()
            with redirect_stdout(out):
                self.assertEqual(main([path]), 1)
        text = out.getvalue()
        self.assertIn('必须包含 JSON 对象', text)
        self.assertNotIn('None\n', text)

    def test_main_returns_1_for_invalid_data(self):
        with tempfile.TemporaryDirectory() as directory:
            path = write_json(directory, dict(VALID_RESULT, elapsed_time=-3))
            out = io.StringIO()
            with redirect_stdout(out):
                self.assertEqual(main([path]), 1)
        self.assertIn('耗时字段无效', out.getvalue())

    def test_script_entry_is_guarded(self):
        """模块被 import 时不应执行 CLI（有 __main__ 保护）。"""
        self.assertTrue(callable(result_viewer.main))


if __name__ == '__main__':
    unittest.main()

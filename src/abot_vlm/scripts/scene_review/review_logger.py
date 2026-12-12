# -*- coding: utf-8 -*-
"""结果复核日志：把通过校验的结果以 JSONL 形式追加落盘，便于赛后复盘。

默认日志路径在 ``src/abot_vlm/temp/scene_review/review.jsonl``，该目录属于运行产物，
已被 .gitignore 忽略（``src/abot_vlm/temp/``），不会误提交到仓库。

用法::

    from scene_review import ReviewLogger

    logger = ReviewLogger()          # 默认路径
    logger.log(data)                 # 数据不合法会抛 ValueError
"""

import json
import os

try:
    from .result_validator import format_errors, validate_result
except ImportError:  # 以脚本方式单独运行时没有包上下文
    from result_validator import format_errors, validate_result

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_LOG_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..', 'temp', 'scene_review'))
DEFAULT_LOG_PATH = os.path.join(DEFAULT_LOG_DIR, 'review.jsonl')


class ReviewLogger(object):
    """按行追加 JSON 结果；只负责落盘，不做任何数据加工。"""

    def __init__(self, path=None):
        self.path = os.path.abspath(path) if path else DEFAULT_LOG_PATH

    def log(self, data):
        """校验通过则追加一行并返回日志路径；不通过抛 ValueError（不写半条记录）。"""
        errors = validate_result(data)
        if errors:
            raise ValueError(format_errors(errors))

        directory = os.path.dirname(self.path)
        if directory and not os.path.isdir(directory):
            os.makedirs(directory)

        try:
            line = json.dumps(data, ensure_ascii=False, sort_keys=True)
        except (TypeError, ValueError) as exc:
            raise ValueError('结果无法序列化为 JSON：%s' % exc)

        with open(self.path, 'a', encoding='utf-8') as fp:
            fp.write(line + '\n')

        return self.path

    def tail(self, limit=10):
        """读回最近 limit 条记录（解析失败的行会被跳过并计数）。"""
        entries, skipped = [], 0
        if not os.path.isfile(self.path):
            return entries, skipped

        with open(self.path, encoding='utf-8') as fp:
            for line in fp:
                line = line.strip()
                if not line:
                    continue
                try:
                    entries.append(json.loads(line))
                except ValueError:
                    skipped += 1

        if limit is not None and limit >= 0:
            entries = entries[-limit:] if limit else []
        return entries, skipped

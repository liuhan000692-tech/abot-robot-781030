# -*- coding: utf-8 -*-
"""结果复核日志：把通过校验的结果以 JSONL 形式追加落盘，便于赛后复盘。

默认日志路径在 ``src/abot_vlm/temp/scene_review/review.jsonl``，该目录属于运行产物，
已被 .gitignore 忽略（``src/abot_vlm/temp/``），不会误提交到仓库。

用法::

    from scene_review import ReviewLogger

    logger = ReviewLogger()          # 默认路径
    logger.log(data)                 # 数据不合法会抛 ValueError
"""

import collections
import json
import os

try:
    from .result_validator import format_errors, validate_result
except ImportError:  # 以脚本方式单独运行时没有包上下文
    from result_validator import format_errors, validate_result

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_LOG_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, '..', '..', 'temp', 'scene_review'))
DEFAULT_LOG_PATH = os.path.join(DEFAULT_LOG_DIR, 'review.jsonl')


def _reject_constant(name):
    """NaN / Infinity 不是合法 JSON，读到就当语法错误处理"""
    raise ValueError('不支持的数值常量 %s（JSON 规范不允许 NaN/Infinity）' % name)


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
            # allow_nan=False：严格 JSON，附加字段里混入 NaN 直接拒绝而不是写出坏行
            line = json.dumps(data, ensure_ascii=False, sort_keys=True, allow_nan=False)
        except (TypeError, ValueError, RecursionError) as exc:
            # 附加字段自引用/嵌套过深时 json 会抛 RecursionError，同样按序列化失败处理
            raise ValueError('结果无法序列化为 JSON：%s' % exc)

        # 上次写入可能在行尾中断（断电/被杀），先补换行，否则本条会拼到残行后面一起坏掉
        self._ensure_trailing_newline()

        with open(self.path, 'a', encoding='utf-8') as fp:
            fp.write(line + '\n')

        return self.path

    def _ensure_trailing_newline(self):
        """日志最后一行若没有以 b'\\n' 结尾，先补一个。

        只判断 b'\\n'：二进制逐行读取以 b'\\n' 为分隔符，末字节是 b'\\r'（CRLF 写到
        一半被打断）时同样需要补 \\n，否则新记录会和残行拼成一条。
        """
        if not os.path.isfile(self.path):
            return
        try:
            with open(self.path, 'rb') as fp:
                fp.seek(0, os.SEEK_END)
                if fp.tell() == 0:
                    return
                fp.seek(-1, os.SEEK_END)
                last = fp.read(1)
        except OSError:
            return

        if last != b'\n':
            with open(self.path, 'ab') as fp:
                fp.write(b'\n')

    def tail(self, limit=10):
        """读回最近 limit 条合法记录，返回 (entries, skipped)。

        - 按二进制行读取，单行非法 UTF-8 只跳过该行，不会让整个 tail() 抛异常；
        - 每条解析后再过一遍 validate_result，``null``、``{}``、结构错误的行都算损坏；
        - 用 deque(maxlen) 只保留最近 limit 条，日志再长也不会把所有记录读进内存。
        """
        maxlen = None if limit is None or limit < 0 else int(limit)
        buffer = collections.deque(maxlen=maxlen)
        skipped = 0

        if not os.path.isfile(self.path):
            return [], 0

        with open(self.path, 'rb') as fp:
            for raw in fp:
                raw = raw.strip()
                if not raw:
                    continue
                try:
                    entry = json.loads(raw.decode('utf-8'), parse_constant=_reject_constant)
                except (UnicodeDecodeError, ValueError, RecursionError):
                    # 嵌套过深的坏行会让 json 抛 RecursionError，同样只算这一行损坏
                    skipped += 1
                    continue
                if validate_result(entry):
                    skipped += 1
                    continue
                buffer.append(entry)

        return list(buffer), skipped

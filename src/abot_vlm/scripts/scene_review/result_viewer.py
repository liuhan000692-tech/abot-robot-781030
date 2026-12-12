# -*- coding: utf-8 -*-
"""独立识别结果展示：读取 JSON 结果文件并打印到终端，供人工检查。

展示层只输出「状态 / 题目原文 / 场景描述 / 耗时 / 异常信息」五项，
不包含任何业务分类与编号描述 —— 那些属于识别与执行侧，不在本模块范围内。

用法::

    python3 result_viewer.py result.json
"""

import json
import sys

try:
    from .result_validator import validate_result
except ImportError:  # 以脚本方式单独运行时没有包上下文
    from result_validator import validate_result

SEPARATOR = '=' * 50


def _reject_constant(name):
    """NaN / Infinity 不是合法 JSON，读到按语法错误处理"""
    raise ValueError('不支持的数值常量 %s（JSON 规范不允许 NaN/Infinity）' % name)


def load_result_file(path):
    """读取一条 JSON 结果，返回 (data, error)；两者必有且仅有一个为 None。"""
    try:
        with open(path, encoding='utf-8') as fp:
            parsed = json.load(fp, parse_constant=_reject_constant)
    except OSError as exc:
        return None, '读取失败：%s' % exc
    except (ValueError, RecursionError) as exc:
        # JSONDecodeError / UnicodeDecodeError / parse_constant 都是 ValueError；
        # 嵌套过深的文件会让 json 抛 RecursionError，同样算解析失败而不是崩掉 CLI
        return None, 'JSON 解析失败：%s' % exc

    if not isinstance(parsed, dict):
        # null / 数组 / 标量都能被 json 解析，但不是一条结果记录，不能直接打印 None
        return None, '结果文件必须包含 JSON 对象（顶层应是 {...}），实际为 %s' % type(parsed).__name__

    return parsed, None


def _display_text(data, key):
    """文本字段的展示值：缺省/None/非字符串统一显示为空白，避免终端出现 None。"""
    value = data.get(key)
    return value.strip() if isinstance(value, str) else ''


def display_result(data, stream=None):
    """打印一条结果；数据不合法时只打印错误信息并返回 False。"""
    out = sys.stdout if stream is None else stream

    errors = validate_result(data)
    if errors:
        for error in errors:
            print('[错误]', error, file=out)
        return False

    print(SEPARATOR, file=out)
    print('          场景识别结果检查', file=out)
    print(SEPARATOR, file=out)

    print('执行状态：', data.get('status'), file=out)
    print('题目原文：', _display_text(data, 'question_text'), file=out)
    print('场景描述：', _display_text(data, 'scene_description'), file=out)
    print('执行耗时：', data.get('elapsed_time'), '秒', file=out)

    if data.get('error'):
        print('异常信息：', data['error'], file=out)

    print(SEPARATOR, file=out)

    return True


def main(argv=None):
    """命令行入口：成功返回 0，数据不合法/读取失败返回 1。"""
    argv = sys.argv[1:] if argv is None else list(argv)

    if len(argv) != 1:
        print('请提供 JSON 结果文件')
        return 1

    data, error = load_result_file(argv[0])
    if data is None:
        print(error)
        return 1

    return 0 if display_result(data) else 1


if __name__ == '__main__':
    sys.exit(main())

# -*- coding: utf-8 -*-
"""展示数据有效性检查：只判断结构/取值能否展示，不改写数据、不做业务映射。

返回「错误信息列表」而不是抛异常，方便展示层一次性把所有问题都提示给使用者。
"""

import math

try:
    from .result_schema import STATUS_SUCCESS, VALID_STATUS
except ImportError:  # 以脚本方式单独运行时没有包上下文
    from result_schema import STATUS_SUCCESS, VALID_STATUS

#: status 为 success 时必填的文本字段
REQUIRED_TEXT_FIELDS = ('question_text', 'scene_description')


def validate_result(data):
    """检查一条展示结果，返回错误列表；空列表表示数据可展示。"""
    errors = []

    if not isinstance(data, dict):
        return ['数据格式错误']

    version = data.get('schema_version')
    if not isinstance(version, str) or not version.strip():
        errors.append('schema_version 缺失或无效')

    status = data.get('status')
    if status not in VALID_STATUS:
        errors.append('状态字段无效')

    if status == STATUS_SUCCESS:
        for key in REQUIRED_TEXT_FIELDS:
            value = data.get(key)
            if not isinstance(value, str) or not value.strip():
                errors.append('%s 不能为空' % key)

    elapsed = data.get('elapsed_time')
    # 用 type() 而不是 isinstance：bool 是 int 的子类，True/False 不应算合法耗时
    if type(elapsed) not in (int, float) or not math.isfinite(elapsed) or elapsed < 0:
        errors.append('耗时字段无效')

    error_text = data.get('error')
    if error_text is not None and not isinstance(error_text, str):
        errors.append('异常信息字段必须是字符串或 null')

    return errors


def is_valid_result(data):
    """validate_result 的布尔封装"""
    return not validate_result(data)


def format_errors(errors):
    """把错误列表拼成一行，供日志/命令行使用"""
    return '；'.join(errors)

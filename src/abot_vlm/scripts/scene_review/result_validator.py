# -*- coding: utf-8 -*-
"""展示数据有效性检查：只判断结构/取值能否展示，不改写数据、不做业务映射。

返回「错误信息列表」而不是抛异常，方便展示层一次性把所有问题都提示给使用者。
"""

import math

try:
    from .result_schema import (SCHEMA_VERSION, STATUS_FAILED, STATUS_SUCCESS,
                                VALID_STATUS)
except ImportError:  # 以脚本方式单独运行时没有包上下文
    from result_schema import (SCHEMA_VERSION, STATUS_FAILED, STATUS_SUCCESS,
                              VALID_STATUS)

#: 文本字段：提供时必须是字符串；status=success 时还必须非空
TEXT_FIELDS = ('question_text', 'scene_description')


def _elapsed_is_valid(value):
    """耗时必须是有限、非负的实数。

    三个容易漏的边界：bool 是 int 子类要单独排除；NaN 与负数比较恒为 False，
    只能靠 isfinite 拦住；超大整数（如 10**400）转 float 会抛 OverflowError。
    """
    if type(value) not in (int, float):
        return False
    if value < 0:
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def validate_result(data):
    """检查一条展示结果，返回错误列表；空列表表示数据可展示。"""
    errors = []

    if not isinstance(data, dict):
        return ['数据格式错误']

    # 版本号严格比对：1.0 / abc / 2.0(float) / '' 一律拒绝，避免旧版数据混进来
    if data.get('schema_version') != SCHEMA_VERSION:
        errors.append('schema_version 必须为 %s' % SCHEMA_VERSION)

    status = data.get('status')
    if status not in VALID_STATUS:
        errors.append('状态字段无效')

    for key in TEXT_FIELDS:
        value = data.get(key)
        if value is None:
            # 未提供：非 success 状态下允许留空，success 由必填规则兜住
            if status == STATUS_SUCCESS:
                errors.append('%s 不能为空' % key)
        elif not isinstance(value, str):
            errors.append('%s 必须是字符串' % key)
        elif status == STATUS_SUCCESS and not value.strip():
            errors.append('%s 不能为空' % key)

    if not _elapsed_is_valid(data.get('elapsed_time')):
        errors.append('耗时字段无效')

    error_text = data.get('error')
    if error_text is not None and not isinstance(error_text, str):
        errors.append('异常信息字段必须是字符串或 null')
    elif status == STATUS_FAILED and not (isinstance(error_text, str) and error_text.strip()):
        # 失败记录的价值就在原因：没有原因等于没有信息
        errors.append('error 不能为空（status=failed 时必须说明失败原因）')

    return errors


def is_valid_result(data):
    """validate_result 的布尔封装"""
    return not validate_result(data)


def format_errors(errors):
    """把错误列表拼成一行，供日志/命令行使用"""
    return '；'.join(errors)

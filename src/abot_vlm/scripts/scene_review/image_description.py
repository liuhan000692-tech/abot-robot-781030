# -*- coding: utf-8 -*-
"""独立图文理解工具的结果结构（通用场景描述，不接入业务执行）。

这一层只约定「一张图 -> 两段自然语言」的输出格式：题目原文 + 场景描述。
真正的图像理解实现（调模型、选模型、写提示词）属于独立应用，另行开发；
本模块不调用任何模型、不含提示词、不做类别/编号映射，也不参与执行控制。

独立的图文理解应用只需产出 :class:`ImageDescription`，即可直接复用
``display_result`` 展示、``validate_result`` 校验、``ReviewLogger`` 记录。
"""

from typing import NamedTuple

try:
    from .result_schema import (SCHEMA_VERSION, STATUS_FAILED, STATUS_SUCCESS,
                                STATUS_UNKNOWN)
    from .result_validator import validate_result
except ImportError:  # 以脚本方式单独运行时没有包上下文
    from result_schema import (SCHEMA_VERSION, STATUS_FAILED, STATUS_SUCCESS,
                              STATUS_UNKNOWN)
    from result_validator import validate_result

# ---------------------------------------------------------------- 异常分类
# 让上层按类别分支，而不是去匹配各家 SDK 的报错文本
ERROR_IMAGE = 'image_read'      # 图片打不开 / 解码失败 / 无图像帧
ERROR_NETWORK = 'network'       # 连接失败 / 超时 / 鉴权失败
ERROR_CONTENT = 'content'       # 图片读到了、请求也成功，但内容无法理解
ERROR_UNKNOWN = 'unknown'

ERROR_LABELS = {
    ERROR_IMAGE: '图片读取失败',
    ERROR_NETWORK: '网络异常',
    ERROR_CONTENT: '内容无法理解',
    ERROR_UNKNOWN: '未知错误',
}


class ImageDescription(NamedTuple):
    """一张图片的理解结果：题目原文 + 场景描述（自然语言）。

    字段顺序与通用结果格式一致；``error`` 用空串而不是 None，
    序列化到 scene_review 的 schema 时再统一收敛成 ``null``。
    """

    question_text: str = ''
    scene_description: str = ''
    status: str = STATUS_UNKNOWN
    elapsed_time: float = 0.0
    error: str = ''

    def to_dict(self):
        """通用结果格式：5 个字段，可直接 json.dump(ensure_ascii=False)"""
        return {
            'question_text': self.question_text,
            'scene_description': self.scene_description,
            'status': self.status,
            'elapsed_time': self.elapsed_time,
            'error': self.error,
        }

    def to_result_dict(self):
        """转成 scene_review 的 schema 2.0 记录，复用现有展示/校验/日志"""
        return {
            'schema_version': SCHEMA_VERSION,
            'status': self.status,
            'question_text': self.question_text,
            'scene_description': self.scene_description,
            'elapsed_time': self.elapsed_time,
            'error': self.error or None,
        }

    def validate(self):
        """返回错误列表；空列表表示可以交给展示与日志"""
        return validate_result(self.to_result_dict())

    def is_valid(self):
        """validate 的布尔封装"""
        return not self.validate()


def success(question_text, scene_description, elapsed_time=0.0):
    """构造一条成功结果"""
    return ImageDescription(question_text=question_text,
                            scene_description=scene_description,
                            status=STATUS_SUCCESS,
                            elapsed_time=elapsed_time)


def failure(category, detail='', elapsed_time=0.0):
    """构造一条失败结果；error 带中文类别前缀，日志里可直接按类别检索"""
    label = ERROR_LABELS.get(category, ERROR_LABELS[ERROR_UNKNOWN])
    detail = (detail or '').strip()
    text = '%s：%s' % (label, detail) if detail else label
    return ImageDescription(status=STATUS_FAILED,
                            elapsed_time=elapsed_time,
                            error=text)

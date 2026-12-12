# -*- coding: utf-8 -*-
"""展示层数据结构：场景识别结果（独立模块，不接入机器人执行控制）。

本模块只定义「展示用」的结果格式，不包含任何识别实现，也不做场景到靶位/编号的
映射：字段内容由调用方（人工整理或外部工具）填入，这里只保证结构统一、可序列化。

JSON 形态（schema_version 2.0）::

    {
        "schema_version": "2.0",
        "status": "success",
        "question_text": "识别到的题目原文",
        "scene_description": "图片的自然语言描述",
        "elapsed_time": 0.0,
        "error": null
    }
"""

from typing import Optional

SCHEMA_VERSION = '2.0'

STATUS_SUCCESS = 'success'
STATUS_FAILED = 'failed'
STATUS_UNKNOWN = 'unknown'

#: 状态字段允许的取值；failed 表示识别失败，但仍是一条合法的结果记录
VALID_STATUS = (STATUS_SUCCESS, STATUS_FAILED, STATUS_UNKNOWN)

try:  # Python 3.7+
    from dataclasses import asdict, dataclass
except ImportError:  # pragma: no cover - Ubuntu 18.04 自带 Python 3.6 没有 dataclasses
    asdict = None
    dataclass = None


if dataclass is not None:

    @dataclass
    class SceneReviewResult(object):
        """一条场景识别展示结果；字段顺序与 JSON 键顺序一致"""

        schema_version: str = SCHEMA_VERSION
        status: str = STATUS_UNKNOWN
        question_text: str = ''
        scene_description: str = ''
        elapsed_time: float = 0.0
        error: Optional[str] = None

        def to_dict(self):
            """转成可直接 json.dump 的 dict"""
            return asdict(self)

else:  # pragma: no cover - 仅在 Python 3.6 上走这条分支

    class SceneReviewResult(object):
        """Python 3.6 的等价实现：字段名、默认值、to_dict 行为与 dataclass 版本一致"""

        FIELDS = ('schema_version', 'status', 'question_text',
                  'scene_description', 'elapsed_time', 'error')

        def __init__(self, schema_version=SCHEMA_VERSION, status=STATUS_UNKNOWN,
                     question_text='', scene_description='', elapsed_time=0.0,
                     error=None):
            self.schema_version = schema_version
            self.status = status
            self.question_text = question_text
            self.scene_description = scene_description
            self.elapsed_time = elapsed_time
            self.error = error

        def to_dict(self):
            return dict((name, getattr(self, name)) for name in self.FIELDS)

        def __eq__(self, other):
            if not isinstance(other, SceneReviewResult):
                return NotImplemented
            return self.to_dict() == other.to_dict()

        def __ne__(self, other):
            result = self.__eq__(other)
            return result if result is NotImplemented else not result

        def __repr__(self):
            return 'SceneReviewResult(%s)' % ', '.join(
                '%s=%r' % (name, getattr(self, name)) for name in self.FIELDS)

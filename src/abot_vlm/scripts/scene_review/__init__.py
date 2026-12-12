# -*- coding: utf-8 -*-
"""场景识别结果复核子模块（独立运行，不接入机器人执行控制）。

只提供数据结构、有效性检查、结果展示与复核日志四件事：
识别模型、场景到靶位的映射、射击联动都不在本模块内。
"""

from .image_description import (ERROR_CONTENT, ERROR_IMAGE, ERROR_LABELS,
                                ERROR_NETWORK, ERROR_UNKNOWN, ImageDescription,
                                failure, success)
from .result_schema import (SCHEMA_VERSION, STATUS_FAILED, STATUS_SUCCESS,
                            STATUS_UNKNOWN, VALID_STATUS, SceneReviewResult)
from .result_validator import format_errors, is_valid_result, validate_result
from .result_viewer import display_result, load_result_file
from .review_logger import DEFAULT_LOG_PATH, ReviewLogger

__all__ = [
    'SCHEMA_VERSION',
    'STATUS_FAILED',
    'STATUS_SUCCESS',
    'STATUS_UNKNOWN',
    'VALID_STATUS',
    'SceneReviewResult',
    'ImageDescription',
    'success',
    'failure',
    'ERROR_IMAGE',
    'ERROR_NETWORK',
    'ERROR_CONTENT',
    'ERROR_UNKNOWN',
    'ERROR_LABELS',
    'display_result',
    'format_errors',
    'is_valid_result',
    'load_result_file',
    'validate_result',
    'DEFAULT_LOG_PATH',
    'ReviewLogger',
]

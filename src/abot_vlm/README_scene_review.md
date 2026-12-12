# 场景识别结果复核模块（scene_review）

独立于机器人执行链的「识别结果展示 / 校验 / 测试」模块。P0 任务，随 `feature/scene-review` 分支提交。

## 1. 范围说明

本模块**只做四件事**：

1. 定义展示层的结果数据结构（`schema_version 2.0`）；
2. 校验一条结果是否完整、可用于展示；
3. 把结果 JSON 打印到终端供人工检查；
4. 把通过校验的结果追加写入本地复核日志。

**明确不包含**：

- 任何图像/场景识别模型的实现；
- 场景到靶位、靶位到编号的映射；
- 射击、选靶等执行控制联动。

因此本模块可以独立运行、独立测试，不需要 ROS 环境、不需要相机、不需要 API Key，也不会影响原有比赛流程。

## 2. 文件结构

```text
src/abot_vlm/
├── scripts/scene_review/
│   ├── __init__.py           # 统一导出，不产生副作用
│   ├── result_schema.py      # 数据结构 SceneReviewResult + 状态常量
│   ├── result_validator.py   # validate_result / is_valid_result
│   ├── result_viewer.py      # display_result / load_result_file / main（CLI）
│   └── review_logger.py      # ReviewLogger：JSONL 追加 + tail 读回
├── tests/
│   ├── test_result_schema.py
│   ├── test_result_validator.py
│   ├── test_result_viewer.py
│   └── test_review_logger.py
└── README_scene_review.md    # 本文件
```

原有工程文件（`identify_service.py`、`navi.py` 等）**未做任何修改**。

## 3. 数据结构

```json
{
    "schema_version": "2.0",
    "status": "success",
    "question_text": "识别到的题目原文",
    "scene_description": "图片的自然语言描述",
    "elapsed_time": 0.0,
    "error": null
}
```

| 字段 | 类型 | 说明 |
|---|---|---|
| `schema_version` | str | 固定 `"2.0"`，缺失或空串视为无效 |
| `status` | str | 只能是 `success` / `failed` / `unknown` |
| `question_text` | str | 题目原文；`status=success` 时必填 |
| `scene_description` | str | 场景自然语言描述；`status=success` 时必填 |
| `elapsed_time` | number | 耗时（秒），必须有限且 ≥ 0，`bool` 不算合法数值 |
| `error` | str \| null | 失败原因；`status=failed` 时建议填写 |

`status=failed` 是**合法记录**：允许题目/场景文本为空，但必须能说明失败原因。

## 4. 用法

### 4.1 命令行查看一条结果

```bash
python3 src/abot_vlm/scripts/scene_review/result_viewer.py result.json
echo $?    # 0=展示成功；1=数据不完整/文件读不到/JSON 损坏
```

输出示例：

```text
==================================================
          场景识别结果检查
==================================================
执行状态： success
题目原文： 一盒彩笔 12 支，3 盒一共多少支？
场景描述： 白色题卡立在桌子中央，右侧有一个收纳盒
执行耗时： 1.42 秒
==================================================
```

### 4.2 作为包调用

```python
import sys
sys.path.insert(0, 'src/abot_vlm/scripts')

from scene_review import (SceneReviewResult, validate_result,
                          display_result, ReviewLogger)
```

### 4.3 复核日志

```python
logger = ReviewLogger()          # 默认 src/abot_vlm/temp/scene_review/review.jsonl
logger.log(data)                 # 校验失败抛 ValueError，且不会写入半条记录
entries, skipped = logger.tail(20)
```

日志目录位于 `src/abot_vlm/temp/` 之下，已被 `.gitignore` 忽略，不会误提交。

## 5. 自动化测试

```bash
python3 -m unittest discover -s src/abot_vlm/tests -v
```

覆盖任务书要求的用例：

| 编号 | 测试内容 | 对应用例 | 结果 |
|---|---|---|---|
| T01 | 正常中文结果 | `test_t01_display_normal_chinese_result`、`test_t01_valid_result_has_no_error` | 通过 |
| T02 | 空场景描述 | `test_t02_empty_scene_description*`（viewer + validator） | 通过 |
| T03 | 空题目文字 | `test_t03_empty_question_text*`（viewer + validator） | 通过 |
| T04 | JSON 格式错误 | `test_t04_malformed_json`、`test_main_returns_1_for_malformed_file` | 通过 |
| T05 | 文件不存在 | `test_t05_missing_file`、`test_main_returns_1_for_missing_file` | 通过 |
| T06 | 耗时负数 | `test_t06_negative_elapsed_rejected`（另含 NaN/Inf/字符串/bool） | 通过 |
| T07 | 状态为失败 | `test_t07_failed_status_shows_reason` | 通过 |
| T08 | 中文编码 | `test_t08_chinese_round_trip`（`ensure_ascii=False` UTF-8 读写） | 通过 |

补充用例：非 dict 输入、非法状态值、`schema_version` 缺失、`error` 类型错误、多错误一次性收集、日志只写合法记录、日志读回跳过损坏行等。当前共 **37 条测试全部通过**。

## 6. 兼容性

- 目标版本 Python 3（在 3.9 上验证）。
- Ubuntu 18.04 自带 Python 3.6 没有 `dataclasses` 标准库，`result_schema.py` 内置等价回退实现（字段名、默认值、`to_dict` 行为一致），因此 Melodic 机器上可直接运行。
- 不依赖第三方库（标准库 `json` / `math` / `os` / `sys` / `unittest` 足够），不依赖 ROS。

## 7. 已知限制

- `question_text` / `scene_description` 的内容由调用方填入，本模块不生成、不改写、不做语义判断；
- 复核日志为纯追加文件，未做按天切分与容量上限（P2 范围）；
- 展示层输出为纯文本，尚未提供 Web/图形界面（P2 范围）。

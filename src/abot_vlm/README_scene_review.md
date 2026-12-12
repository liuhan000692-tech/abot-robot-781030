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

| 字段 | 类型 | 规则 |
|---|---|---|
| `schema_version` | str | **必须严格等于 `"2.0"`**；`"1.0"`、`"abc"`、`""`、数字 `2.0` 一律拒绝 |
| `status` | str | 只能是 `success` / `failed` / `unknown` |
| `question_text` | str | `success` 时必须非空；其它状态可缺省，但提供时必须是字符串 |
| `scene_description` | str | 同上 |
| `elapsed_time` | number | 必须有限、≥ 0；`bool`、`NaN`/`Infinity`、超出 float 范围的超大整数都拒绝 |
| `error` | str \| null | `success`/`unknown` 可为 null；**`failed` 时必须是非空字符串** |

各状态的约束：

- `success`：`question_text` 与 `scene_description` 都必须是非空文本；
- `failed`：文本字段可以为空，但必须给出非空的 `error` 说明失败原因；
- `unknown`：所有文本字段都可以为空，`error` 也可以为 null。

文本字段缺省或为 null 时，展示层统一输出空白，不会在终端打印 `None`。

## 4. 用法

### 4.1 命令行查看一条结果

```bash
python3 src/abot_vlm/scripts/scene_review/result_viewer.py result.json
echo $?    # 0=展示成功；1=数据不完整/文件读不到/JSON 损坏/顶层不是对象
```

正常输出：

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

异常输入会给出中文提示而不是裸的 Python 值，例如文件内容为 `null` 时：

```text
结果文件必须包含 JSON 对象（顶层应是 {...}），实际为 NoneType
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

写入与读取的健壮性约定：

| 场景 | 行为 |
|---|---|
| 上次写入中断，最后一行没有换行 | 追加前先补 `\n`，新记录不会被拼进残行 |
| 上次写入中断在 CRLF 中间（末字节只有 `\r`） | 同样先补 `\n`（只判断 `\n`，不把 `\r` 当作行界） |
| 数据含 `NaN` / `Infinity` | 严格 JSON 序列化（`allow_nan=False`）直接拒绝，不写出坏行 |
| 日志某行是非法 UTF-8 | 只跳过该行并计入 `skipped`，整个 `tail()` 不抛异常 |
| 日志某行嵌套过深（`RecursionError`） | 同样只跳过该行，后续正常记录仍可读出 |
| 日志某行是 `null`、`{}`、数组或结构错误 | 解析后再过 `validate_result`，判定为损坏并计入 `skipped` |
| 日志很长 | 用 `deque(maxlen=limit)` 只保留最近 `limit` 条，不把历史全部读进内存 |
| 日志文件为 `NaN` 字面量 | 读取时按 JSON 语法错误处理（`parse_constant` 拒绝） |

日志目录位于 `src/abot_vlm/temp/` 之下，已被 `.gitignore` 忽略，不会误提交。

## 5. 自动化测试

```bash
python3 -m unittest discover -s src/abot_vlm/tests -v
```

当前共 **57 条测试全部通过**（第一轮 37 条 + 第二轮 15 条回归 + 第三轮 5 条回归），
在 Python 3.9 与 Python 3.6.9 上各跑一遍均通过。

任务书用例：

| 编号 | 测试内容 | 对应用例 | 结果 |
|---|---|---|---|
| T01 | 正常中文结果 | `test_t01_display_normal_chinese_result`、`test_t01_valid_result_has_no_error` | 通过 |
| T02 | 空场景描述 | `test_t02_empty_scene_description*` | 通过 |
| T03 | 空题目文字 | `test_t03_empty_question_text*` | 通过 |
| T04 | JSON 格式错误 | `test_t04_malformed_json`、`test_main_returns_1_for_malformed_file` | 通过 |
| T05 | 文件不存在 | `test_t05_missing_file`、`test_main_returns_1_for_missing_file` | 通过 |
| T06 | 耗时负数 | `test_t06_negative_elapsed_rejected`（另含 NaN/Inf/字符串/bool/超大整数） | 通过 |
| T07 | 状态为失败 | `test_t07_failed_status_shows_reason` | 通过 |
| T08 | 中文编码 | `test_t08_chinese_round_trip` | 通过 |

第二轮评审问题回归：

| 评审问题 | 回归用例 |
|---|---|
| 版本号校验不严格 | `test_schema_version_must_match_exactly` |
| 残缺末行吞掉下一条记录 | `test_partial_last_line_does_not_swallow_next_record` |
| 非法 UTF-8 让 `tail()` 崩溃 | `test_invalid_utf8_line_is_skipped_without_raising` |
| `failed` 缺少错误说明 | `test_failed_status_requires_error_reason` |
| 顶层 `null` 只打印 `None` | `test_json_null_gives_chinese_error`、`test_main_reports_object_requirement_for_null`、`test_non_object_json_rejected` |
| 超大整数耗时 `OverflowError` | `test_huge_integer_elapsed_does_not_raise`、`test_huge_int_elapsed_is_rejected` |
| 非 `success` 状态文本字段类型 | `test_text_fields_type_checked_in_any_status` |
| `tail()` 未重新校验记录 | `test_null_empty_object_and_array_are_broken` |
| `NaN` 被写入日志 | `test_nan_in_extra_field_is_rejected`、`test_nan_in_file_is_rejected` |
| `tail(limit)` 全量驻留内存 | `test_tail_limit_keeps_only_latest`、`test_tail_limit_zero_returns_nothing` |

第三轮评审问题回归：

| 评审问题 | 回归用例 |
|---|---|
| 末字节只有 `\r` 时记录被拼接 | `test_cr_only_ending_does_not_merge_records` |
| 深层嵌套 JSON 触发 `RecursionError` | `test_deeply_nested_json_line_is_skipped`、`test_deeply_nested_json_file_is_rejected` |
| 非成功状态空文本显示 `None` | `test_unknown_status_without_text_shows_blank`、`test_failed_status_without_text_shows_blank` |

## 6. 兼容性

- 目标版本 Python 3，本轮在 Python 3.9 与 Python 3.6.9 上实测（3.6 走 dataclasses 回退分支）。
- Ubuntu 18.04 自带 Python 3.6 没有 `dataclasses` 标准库，`result_schema.py` 内置等价回退实现（字段名、默认值、`to_dict` 行为一致）。
- 只用标准库（`json` / `math` / `os` / `sys` / `collections` / `unittest`），不依赖 ROS 与第三方包。

## 7. 已知限制

- `question_text` / `scene_description` 的内容由调用方填入，本模块不生成、不改写、不做语义判断；
- 复核日志为纯追加文件，未做按天切分、容量上限与并发写锁（P2 范围）；
- 展示层输出为纯文本，尚未提供 Web/图形界面（P2 范围）；
- 本模块不涉及识别、选靶与射击，不能据此认为机器狗已具备新版场景识别能力。

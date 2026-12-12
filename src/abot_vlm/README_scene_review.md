# 场景识别结果复核模块（scene_review）

独立于机器人执行链的「识别结果展示 / 校验 / 测试」模块。P0 任务，随 `feature/scene-review` 分支提交。

## 1. 范围说明

本模块**只做五件事**：

1. 定义展示层的结果数据结构（`schema_version 2.0`）；
2. 定义独立图文理解工具的输出结构（通用场景描述，见第 7 节）；
3. 校验一条结果是否完整、可用于展示；
4. 把结果 JSON 打印到终端供人工检查；
5. 把通过校验的结果追加写入本地复核日志。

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
│   ├── review_logger.py      # ReviewLogger：JSONL 追加 + tail 读回
│   └── image_description.py  # 独立图文理解工具的结果结构（通用场景描述）
├── tests/
│   ├── test_result_schema.py
│   ├── test_result_validator.py
│   ├── test_result_viewer.py
│   ├── test_review_logger.py
│   ├── test_image_description.py
│   └── test_identify_service.py   # 豆包识别链路（无 ROS 环境时整组跳过）
└── README_scene_review.md    # 本文件
```

`scene_review` 包内的模块互不依赖 ROS；`identify_service.py` 现在会产出同一 schema 的结果
（见第 9 节），可以直接用 `result_viewer.py` 打开它落盘的 `temp/identify_result.json`。
`navi.py` / `nav_end.py` 等执行侧代码本轮未改动。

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

### 5.1 测试范围（按依赖划分）

| 分组 | 用例数 | 依赖 | 覆盖内容 |
|---|---:|---|---|
| 独立复核模块 | 57 | 无（纯标准库） | schema、校验、展示、日志 |
| 图文理解数据结构 | 14 | 无（纯标准库） | `ImageDescription`、工厂、异常字段边界 |
| 识别链路 | 30 | rospy / cv2 / ROS 消息包 | 提示词、场景映射、解析、落盘、重试策略 |
| 实机验收 | — | 相机 + 豆包 API | 见第 10 节，尚未执行 |

共 **101 条**。Python 3.9 上 101 条全部执行并通过；Python 3.6.9 上执行 71 条通过、
30 条跳过（该解释器无 rospy，识别链路整组跳过）。

### 5.2 跳过规则

识别链路用 `ImportError` 作为唯一跳过理由，且跳过原因会写明缺哪个依赖：

```text
缺少依赖 rospy（No module named 'rospy'）
```

依赖齐全但 `identify_service` 自身有语法/名称错误时，导入会直接失败、
用例报 error，不会被当成「环境不可用」静默跳过。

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

## 7. 独立图文理解工具的数据约定（image_description.py）

图文理解、结果展示、业务执行三段分离：`image_description` 只负责中间那层的**结果表达**，
理解实现（模型调用、提示词）属于独立应用，另行开发，不在本仓库模块内。

### 7.1 结构

```python
from typing import NamedTuple

class ImageDescription(NamedTuple):
    question_text: str
    scene_description: str
    status: str
    elapsed_time: float
    error: str
```

默认值：`question_text=''`、`scene_description=''`、`status='unknown'`、
`elapsed_time=0.0`、`error=''`。字段顺序即通用结果格式的键顺序。

### 7.2 通用结果格式

```json
{
    "question_text": "图片中的题目原文",
    "scene_description": "图片中的自然环境描述",
    "status": "success",
    "elapsed_time": 2.35,
    "error": ""
}
```

`to_dict()` 输出上面 5 个字段；`to_result_dict()` 额外补齐 `schema_version` 并把空
`error` 收敛为 `null`，从而**直接复用**既有的 `validate_result` / `display_result` /
`ReviewLogger`，无需改动任何既有代码路径。

### 7.3 用法与异常分类

```python
from scene_review import success, failure, display_result, ReviewLogger

logger = ReviewLogger()  # 默认落在 temp/scene_review/review.jsonl

desc = success('盘子里有 2 个苹果，吃掉 1 个，还剩几个苹果？',
               '白色题卡立在桌面中央，背景是浅灰色地面',
               elapsed_time=2.35)
desc.validate()          # [] 表示可展示
logger.log(desc.to_result_dict())

bad = failure('network', '连接超时 8.0s', elapsed_time=8.0)
bad.error                # '网络异常：连接超时 8.0s'
```

| 分类常量 | 中文标签 | 典型场景 |
|---|---|---|
| `ERROR_IMAGE` | 图片读取失败 | 图片打不开、解码失败、没有图像帧 |
| `ERROR_NETWORK` | 网络异常 | 连接失败、超时、鉴权失败 |
| `ERROR_CONTENT` | 内容无法理解 | 请求成功但读不出题目/场景 |
| `ERROR_UNKNOWN` | 未知错误 | 未归类的其它异常 |

失败记录同样必须带原因（schema 层 `status=failed` 要求非空 `error`），
`failure()` 会自动加上中文类别前缀，日志里可直接按类别检索。

### 7.4 对应测试

`test_image_description.py` 共 10 条：字段顺序与默认值、`to_dict` 格式、
中文 JSON 往返、成功/失败工厂、失败原因必填、非法状态与耗时、
以及「同一份记录同时走展示与日志」的复用链路验证。

## 8. 豆包场景识别节点（identify_service.py）

水果分类已替换为场景分类，**编号沿用原水果槽位**：

| 场景 | 编号 |
|---|---|
| 火焰 | 6 |
| 小溪 | 7 |
| 草地 | 8 |

| 项目 | 改动前 | 改动后 |
|---|---|---|
| 提示词 | 题目 / 答案 / 水果 | 题目 / 答案 / 场景 / 描述 |
| 解析 | `normalize_fruit` + `FRUIT_CODE` | `normalize_scene` + `SCENE_CODE`（含 篝火/溪流/草坪 等别名） |
| 话题 `/vision_result` | 水果编号（6/7/8） | 场景编号（6/7/8） |
| 话题 `/vision_answer` | 算术结果 | 不变 |
| 服务名 | `/fruit_detection` | `/scene_detection` |
| 播报 | 答案 + 水果 + 编号 | 答案 + 场景 + 编号 |
| 落盘字段 | question / answer / fruit / code | schema 2.0 六个字段 + 旧键（`code` 重新有值，`fruit=''`） |

判定规则：题目原文缺失、或场景不属于三类之一时，`status=failed`、`code=null`，
`error` 写明原因（不会凭空给编号）。

落盘示例（`temp/identify_result.json`，可被 `result_viewer.py` 直接打开）：

```json
{
    "schema_version": "2.0",
    "status": "success",
    "question_text": "盘子里有 2 个苹果，吃掉 1 个，还剩几个苹果？",
    "scene_description": "深色背景中一堆木柴正在燃烧，火苗很高。",
    "elapsed_time": 2.346,
    "error": null,
    "question": "……",
    "answer": 1,
    "answer_text": "1",
    "fruit": "",
    "scene": "火焰",
    "code": 6,
    "stamp": 1797076088.03
}
```

由于 `code` 恢复为 6/7/8，`navi.apply_vision_targets()` 与 `nav_end.apply_target_ids()`
**无需改动**即可继续工作：旋转靶编号取算术答案，移动靶编号取场景编号。

### 8.1 请求超时与重试（实机踩坑记录）

2026-12-12 现场一次识别报 `Request timed out.`，排查结论：

| 检查项 | 结果 |
|---|---|
| DNS / TLS / 端口 | 正常（dns 28 ms，tls 113 ms，`/api/v3/models` 返回 401 说明可达） |
| 抓图 | 640×480，52 KB，正常 |
| 模型真实耗时（正式提示词） | **8.0 / 8.9 / 10.1 / 11.3 s**（4 次） |
| 当时代码的每次超时 | **8.0 s** ← 恰好卡在实测下限，必然超时 |

修复：单次超时 8.0 s → **15.0 s**，且**超时不重试**（只有连接重置这类快速失败才重试），
最坏总耗时仍是 15 s，留在「20 s 无状态变化」红线内。失败日志现在会打印每次实际耗时：

```text
第 1 次调用失败（耗时 15.0 s / 上限 15.0 s）：Request timed out.
超时不再重试：单次已用满 15.0 s，继续重试会顶穿整环节时间上限
```

现场可调参数（不用改代码）：

```bash
# 一次性模式
python3 identify_service.py --once --model-timeout 20
# 节点模式
rosparam set /identify_node/model_timeout 20
```

注意：`--timeout` 仍然只控制「等图像帧」的时长，与模型请求超时无关。

## 9. 已知限制

- `question_text` / `scene_description` 的内容由调用方填入，本模块不生成、不改写、不做语义判断；
- `image_description` 只定义结果格式，**不含图像理解实现与提示词**，不能据此认为工具已具备识图能力；
- 复核日志为纯追加文件，未做按天切分、容量上限与并发写锁（P2 范围）；
- 展示层输出为纯文本，尚未提供 Web/图形界面（P2 范围）；
- `scene_review` 包本身不做识别与选靶；识别节点按「场景 → 编号」驱动靶位（第 8 节），
  但识别效果依赖豆包模型与现场光照，需实机验证后才能认为具备场景识别能力。
## 10. 实机验收记录

未填写的项一律按「未验证」处理，不要用单元测试结果代替实机结论。

| 项目 | 验收方法 | 结果 | 日期 |
|---|---|---|---|
| 场景标签稳定性 | `identify_service.py --once` 同一张图连跑 5 次，标签应一致 | 未执行 | — |
| 三类场景判定 | 火焰 / 小溪 / 草地 各 3 张，统计误判 | 未执行 | — |
| 识别耗时 | 读日志 `elapsed_time`，需 < 17 s | 未执行 | — |
| 编号联动 | `/vision_result` 与 `temp/identify_result.json` 的 code 一致 | 未执行 | — |
| 播报链路 | 断网触发播报，确认上报 `ERROR:` 而非成功 | 未执行 | — |
| 干净构建 | `rm -rf build devel && catkin_make` 后 TTS 节点重编 | 未执行 | — |

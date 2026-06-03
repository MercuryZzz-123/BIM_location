# Python 离线处理模块代码范式

本文档整理一种可复用的 Python 模块写法。它适用于本项目中类似 `extract_walls.py`、`build_corners.py`、`build_descriptors.py` 这类“读取配置 -> 加载输入 -> 处理数据 -> 保存输出”的离线处理脚本。

重点不是某个具体算法，而是代码应该如何组织，方便阅读、调试、测试和后续扩展。

---

## 1. 推荐文件结构

一个离线处理模块建议采用以下结构：

```python
"""模块说明。

Inputs:
  输入数据说明

Outputs:
  输出数据说明

Purpose:
  本模块负责什么，不负责什么
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from . import io_utils


def main() -> None:
    ...


def small_helper_a(...):
    ...


def small_helper_b(...):
    ...


def build_xxx(...) -> io_utils.SomeMap:
    ...


if __name__ == "__main__":
    main()
```

推荐顺序：

1. 文件级 docstring
2. 标准库导入
3. 第三方库导入
4. 项目内部导入
5. `main()`
6. 小工具函数
7. 核心构建函数 `build_xxx()`
8. 脚本入口

---

## 2. main() 的职责

`main()` 只做入口编排，不放复杂算法。

推荐职责：

```text
解析命令行参数
读取 YAML 配置
加载输入文件
调用 build_xxx()
保存输出文件
打印简短结果
```

推荐写法：

```python
def main() -> None:
    """命令行入口。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    paths = io_utils.load_yaml(args.config)
    cfg = io_utils.load_yaml(args.extraction)["xxx"]

    input_obj = load_input(paths["input_path"])
    result = build_xxx(input_obj, cfg)

    out_path = Path(paths["output_dir"]) / "XXX.npz"
    io_utils.save_xxx(out_path, result)
    print(f"XXX: {len(result)} items -> {out_path}")
```

原则：

1. `main()` 不直接写核心算法。
2. `main()` 不硬编码路径。
3. `main()` 只负责把输入、配置、处理函数和输出串起来。

---

## 3. build_xxx() 的职责

`build_xxx()` 是模块核心函数，负责把输入数据转换成目标数据结构。

推荐写法：

```python
def build_xxx(input_obj, cfg: dict) -> io_utils.SomeMap:
    """构建目标数据结构。

    作用：
      描述这个函数负责完成什么转换。

    输入：
      input_obj: 已加载的输入数据。
      cfg: 当前模块对应的配置字段。

    输出：
      io_utils.SomeMap，项目统一的数据结构。
    """
    values = []

    for item in input_obj:
        processed = process_one_item(item, cfg)
        if processed is None:
            continue
        values.append(processed)

    if not values:
        raise ValueError("No valid output was generated.")

    return io_utils.SomeMap(...)
```

原则：

1. 输入尽量是已经加载好的对象，不在内部反复读文件。
2. 输出使用 `io_utils` 中定义的数据结构。
3. 空结果要明确报错。
4. 复杂步骤拆到小函数里，不把所有逻辑堆在一个函数中。

---

## 4. 小函数的职责

小函数应该只做一件事。

推荐形式：

```python
def compute_xxx(a: np.ndarray, b: np.ndarray) -> float:
    """计算某个局部结果。

    作用：
      说明这个函数为什么存在。

    输入：
      a: 输入含义。
      b: 输入含义。

    输出：
      float，输出含义。
    """
    ...
```

适合拆成小函数的内容：

1. 几何计算
2. 坐标变换
3. 数据过滤
4. 类型转换
5. 单个元素的属性提取
6. 输出字段构造

不建议的小函数：

1. 只包一行且没有语义提升的函数
2. 名字比代码本身还难懂的函数
3. 隐式修改全局状态的函数

---

## 5. docstring 范式

每个重要函数建议写 docstring，格式保持一致：

```python
def function_name(arg1, arg2) -> ReturnType:
    """一句话说明函数做什么。

    作用：
      说明这个函数在模块中的职责。

    输入：
      arg1: 含义、单位、shape。
      arg2: 含义、单位、shape。

    输出：
      返回值类型、含义、单位、shape。

    说明：
      只写必要的边界情况或设计原因。
    """
```

如果函数很简单，可以只写一句话：

```python
def compute_length(p1: np.ndarray, p2: np.ndarray) -> float:
    """计算二维线段长度，单位 m。"""
```

---

## 6. 注释范式

注释用于解释“为什么这样做”，不要重复“代码正在做什么”。

推荐：

```python
# 线段没有正反方向之分，因此角度对 pi 取模。
angle = math.atan2(dy, dx) % math.pi
```

不推荐：

```python
# 计算 dx
dx = x2 - x1
```

适合写注释的位置：

1. 坐标系转换
2. 单位转换
3. 数据结构约定
4. 容错或兜底逻辑
5. 看起来不直观但必要的判断

---

## 7. 配置和路径范式

路径不要硬编码在模块里。

推荐：

```python
paths = io_utils.load_yaml(args.config)
cfg = io_utils.load_yaml(args.extraction)["module_name"]

input_path = paths["input_path"]
out_path = Path(paths["output_dir"]) / "XXX.npz"
```

原则：

1. 路径来自 `bim_paths.yaml`。
2. 算法参数来自 `extraction.yaml`。
3. 代码中只拼接输出文件名，不写绝对路径。
4. 保存函数负责创建输出目录。

---

## 8. 数据结构范式

模块输出优先使用 `io_utils.py` 中的 dataclass。

推荐：

```python
return io_utils.SomeMap(
    field_a=np.asarray(field_a, dtype=np.float32),
    field_b=np.asarray(field_b, dtype=np.int32),
)
```

保存时：

```python
io_utils.save_some_map(out_path, result)
```

读取时：

```python
result = io_utils.load_some_map(path)
```

原则：

1. 不在业务模块里重复写 `.npz` 保存细节。
2. dtype 在构造输出对象时统一确定。
3. shape 和字段含义应和 `INTERFACES.md` 保持一致。

---

## 9. 错误处理范式

错误处理要区分“可跳过”和“必须失败”。

可跳过：

```python
if item_has_no_required_field:
    return None
```

必须失败：

```python
if unsupported_type:
    raise NotImplementedError(f"Unsupported type: {type_name}")

if not outputs:
    raise ValueError("No valid output was generated.")
```

原则：

1. 单个元素坏了，可以跳过或记录。
2. 算法不支持的输入类型，要明确报错。
3. 整体没有生成有效结果，要明确报错。
4. 不要静默生成空文件或明显错误的文件。

---

## 10. 类型和单位范式

涉及几何、地图、点云时，必须明确：

1. 坐标系
2. 单位
3. shape
4. dtype

推荐写在 docstring 或字段构造附近：

```python
points = np.asarray(points, dtype=np.float32)  # [N, 2], world xy, m
ids = np.asarray(ids, dtype=np.int32)          # [N], source element id
```

常见 dtype：

| 数据 | dtype |
|---|---|
| 坐标、长度、角度、距离 | `float32` |
| 索引、id、offset | `int32` |
| 类别、小枚举 | `uint8` |
| 栅格状态 | `uint8` |

---

## 11. 推荐模块模板

可以直接参考下面这个骨架：

```python
"""Build XXX from YYY.

Inputs:
  输入文件或输入数据结构

Outputs:
  输出文件或输出数据结构
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from . import io_utils


def main() -> None:
    """命令行入口。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    paths = io_utils.load_yaml(args.config)
    cfg = io_utils.load_yaml(args.extraction)["xxx"]

    input_obj = io_utils.load_xxx(paths["input_path"])
    result = build_xxx(input_obj, cfg)

    out_path = Path(paths["output_dir"]) / "XXX.npz"
    io_utils.save_xxx(out_path, result)
    print(f"XXX: {len(result)} items -> {out_path}")


def helper_one(item, cfg: dict):
    """处理单个元素。"""
    ...


def helper_two(values: np.ndarray) -> np.ndarray:
    """执行一个独立的计算步骤。"""
    ...


def build_xxx(input_obj, cfg: dict) -> io_utils.SomeMap:
    """构建目标数据结构。"""
    outputs = []

    for item in input_obj:
        output = helper_one(item, cfg)
        if output is None:
            continue
        outputs.append(output)

    if not outputs:
        raise ValueError("No valid output was generated.")

    return io_utils.SomeMap(...)


if __name__ == "__main__":
    main()
```

---

## 12. 检查清单

写完一个模块后，至少检查：

- [ ] 能通过 `python3 -m compileall`
- [ ] 能用 `python3 -m package.module` 方式运行
- [ ] 没有硬编码绝对路径
- [ ] 输入来自配置或 `io_utils`
- [ ] 输出使用 `io_utils` dataclass
- [ ] 保存使用 `io_utils.save_*`
- [ ] 空结果会报错
- [ ] 关键函数有 docstring
- [ ] 坐标、单位、dtype 清楚
- [ ] 打印输出简短但能说明结果数量和输出路径

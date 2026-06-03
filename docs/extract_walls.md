# extract_walls.py 设计文档

**模块**：`bim_offline.extract_walls`
**输入**：IFC 文件
**输出**：`output/L_map.npz`
**契约**：`/home/zyj/bim_ws/INTERFACES.md` §4
**配套**：`/home/zyj/Report_Friday/IMPLEMENTATION.md` §3（简版）

---

## 1. 模块目的

从 IFC 文件读取所有 `IfcWallStandardCase`，把每面墙的**中轴线**（Axis Curve）转成 2D 线段，写入 `L_map.npz`。

**为什么不是 footprint 中线**：
- BIM 中 `IfcWallStandardCase` 自带 `Axis` 表示——是设计建模时画的中轴线，最准确
- Footprint 中线需要从墙体几何（mesh / extrusion）自己推断，麻烦且易错
- inspect_ifc 已确认本 BIM 144 面墙**全部**有 Axis 表示，无需降级

**为什么是 2D**：
- 室内墙体几乎全是竖直的 prism（沿 z 拉伸）
- 中轴线 + thickness + 楼层 z 范围足以重建 3D 墙面
- M2 Pose Hough / M3 ICP 主要在 xy 平面工作，2D 表示足够

**为什么不直接从 M_sem 提墙线**：
- M_sem 是表面采样点云，提线段需要 RANSAC + 拟合，引入误差
- 既然 IFC 里设计模型本来就有精确中轴线，直接读最准

---

## 2. 在 pipeline 中的位置

```
                ┌──► extract_walls ──► L_map.npz ──► build_corners ──► C_map.npz ──► build_descriptors ──► D_map.npz
   IFC ─────────┤
                ├──► ifc_to_sem_cloud   (并行，与本模块互不依赖)
                └──► build_occupancy    (并行)
```

- **唯一输入**：IFC 文件 + 配置
- **唯一输出**：`L_map.npz`
- **下游**：`build_corners.py`（用 p1/p2/length），未来 M2 也可能直接用 wall_angle 做哈希
- **与其他读 IFC 模块的关系**：完全独立。共用 ifcopenshell helper 函数，但不共享状态

---

## 3. 输入输出契约

### 3.1 输入：IFC 文件

`bim_paths.yaml`：
```yaml
ifc_path: /home/zyj/Report_Friday/all_room_changed2.ifc
storey_selector: "F2"
```

本 BIM 已 inspect 过的关键事实：
- IFC schema: IFC2X3
- unit_scale: 0.001（mm → m）
- 144 面 `IfcWallStandardCase`，全部有 `Axis` `Curve2D` 表示
- 2 个 storey: F2 (z=0)、F3 (z=4)，本模块只处理 F2

### 3.2 输出：`L_map.npz`

| 字段 | shape | dtype | 说明 |
|---|---|---|---|
| `p1` | `[L, 2]` | float32 | 段起点 (x, y)，map_bim 系，单位 m |
| `p2` | `[L, 2]` | float32 | 段终点 (x, y) |
| `thickness` | `[L]` | float32 | 墙厚 m |
| `wall_angle` | `[L]` | float32 | 方向角 ∈ [0, π)，弧度，由 atan2 模 π |
| `element_index` | `[L]` | int32 | `wall.id()`，IFC step id |
| `length` | `[L]` | float32 | 段长 m（冗余但好用） |

**预期 L ≈ 130~144**（少量被 min_wall_length_m 过滤）

### 3.3 配置：`extraction.yaml::l_map`

| 参数 | 默认 | 含义 |
|---|---|---|
| `min_wall_length_m` | 0.20 | 短于这个的段丢弃 |
| `use_axis_curve` | true | 当前只支持 true（IFC 无 Axis 时会报错） |
| `storey_z_padding_m` | 0.20 | storey z_range 上下扩展，容差用 |

---

## 4. 函数级架构

8 个函数，自下而上：

```
       ┌────────────────────────────────────────────────────┐
       │  main()                                            │
       │  ─ 解析 CLI                                        │
       │  ─ 调用 build_l_map()                             │
       │  ─ 写 L_map.npz                                    │
       └─────────┬──────────────────────────────────────────┘
                 │
       ┌─────────▼──────────────────────────────────────────┐
       │  build_l_map(model, storey_name, cfg) → dict       │  ★ 顶层管道
       └─┬──────────────┬──────────────┬──────────┬─────────┘
         │              │              │          │
         ▼              ▼              ▼          ▼
   pick_storey()  filter_walls_   extract_axis_   compute_
                  by_storey()     segments()      wall_props()
                                    │
                                    ▼
                              get_polyline_points()
                              apply_placement()
```

| 函数 | 输入 | 输出 | 纯函数？ |
|---|---|---|---|
| `pick_storey()` | model, selector | `IfcBuildingStorey` | ❌（读 IFC） |
| `compute_storey_z_range()` | storey, padding | (z_lo, z_hi) | ❌ |
| `filter_walls_by_storey()` | walls, storey | walls 子集 | ❌ |
| `get_polyline_points()` | IfcCurve (typically Polyline) | `[(x, y), ...]` | ✅ 给定 IFC 实体后纯 |
| `apply_placement()` | wall, local_pts, unit_scale | world_pts (np.ndarray) | ✅ |
| `polyline_to_segments()` | points list | `[(p1, p2), ...]` | ✅ 纯 |
| `compute_thickness()` | wall, default | float | ❌（查 IFC 属性） |
| `compute_wall_angle()` | p1, p2 | float | ✅ 纯 |
| `build_l_map()` | model, cfg | dict | ❌（编排） |
| `main()` | argv | — | ❌ |

**测试策略**：
- 纯函数（`polyline_to_segments`, `apply_placement`, `compute_wall_angle`）写单元测试
- 涉及 IFC 的函数写集成测试，跑实际 `all_room_changed2.ifc`，断言输出数量在区间

---

## 5. 算法细节

### Step 1：`main()` 入口

```python
import argparse
from pathlib import Path

import ifcopenshell
import numpy as np
from ifcopenshell.util.unit import calculate_unit_scale

from . import io_utils
from .utils import load_yaml  # 自己写或放 io_utils 里


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    paths = load_yaml(args.config)
    cfg = load_yaml(args.extraction)["l_map"]

    model = ifcopenshell.open(paths["ifc_path"])
    l_map = build_l_map(model, paths["storey_selector"], cfg)
    out_path = Path(paths["output_dir"]) / "L_map.npz"
    io_utils.save_l_map(out_path, **l_map)
    print(f"L_map: {len(l_map['p1'])} segments → {out_path}")
```

### Step 2：`pick_storey()` — 楼层查找

```python
def pick_storey(model, selector: str):
    """selector 可以是楼层 Name / GlobalId / 索引('0'/'1')。"""
    storeys = model.by_type("IfcBuildingStorey")
    if not storeys:
        raise ValueError("IFC has no IfcBuildingStorey")
    # 尝试按 Name
    for s in storeys:
        if s.Name == selector:
            return s
    # 尝试按 GlobalId
    for s in storeys:
        if s.GlobalId == selector:
            return s
    # 尝试按索引
    try:
        idx = int(selector)
        return storeys[idx]
    except (ValueError, IndexError):
        pass
    raise ValueError(f"Storey '{selector}' not found. "
                     f"Available: {[s.Name for s in storeys]}")
```

### Step 3：`compute_storey_z_range()` — 楼层高度范围

```python
def compute_storey_z_range(storey, padding_m: float = 0.2,
                            unit_scale: float = 0.001) -> tuple[float, float]:
    """从 IfcBuildingStorey.Elevation 取 z_lo，下一层 Elevation - padding 取 z_hi。

    若无下一层，z_hi = z_lo + 5m（默认层高估计）。
    """
    z_lo = storey.Elevation * unit_scale  # IFC mm → m
    # 同 building 下所有 storey，按 z 升序
    building = storey.Decomposes[0].RelatingObject
    all_storeys = sorted(
        [r.RelatedObjects for r in building.IsDecomposedBy
         for s in r.RelatedObjects if s.is_a("IfcBuildingStorey")],
        key=lambda s: s.Elevation
    )
    # 找 storey 在序列里的下一层
    elevations = sorted(s.Elevation * unit_scale for s in all_storeys)
    idx = elevations.index(z_lo)
    if idx + 1 < len(elevations):
        z_hi = elevations[idx + 1]
    else:
        z_hi = z_lo + 5.0  # fallback
    return z_lo - padding_m, z_hi + padding_m
```

**注意**：本 BIM F2 z=0, F3 z=4，所以 F2 范围 ≈ [-0.2, 4.2]。inspect_ifc 报告的实际墙 z 范围 [-0.2, 3.95]，足够覆盖。

### Step 4：`filter_walls_by_storey()` — 楼层过滤

```python
def filter_walls_by_storey(walls, storey) -> list:
    """通过 IfcRelContainedInSpatialStructure 关系筛选。"""
    storey_walls = set()
    for rel in storey.ContainsElements:
        for elem in rel.RelatedElements:
            if elem.is_a("IfcWallStandardCase"):
                storey_walls.add(elem.id())
    return [w for w in walls if w.id() in storey_walls]
```

**替代方案**：按 z 坐标过滤（计算每面墙的 ObjectPlacement z 是否落在 storey z_range 内）。但 IFC 提供的 ContainsElements 关系最准，优先用。

### Step 5：`get_polyline_points()` + `apply_placement()` ★ 核心

```python
def get_polyline_points(curve) -> list[tuple[float, float]]:
    """从 IfcCurve 提取 2D 点序列。

    只支持 IfcPolyline；遇到 IfcTrimmedCurve / IfcCircle 直接 raise。
    """
    if not curve.is_a("IfcPolyline"):
        raise NotImplementedError(
            f"Curve type {curve.is_a()} not supported (only IfcPolyline)"
        )
    return [(pt.Coordinates[0], pt.Coordinates[1]) for pt in curve.Points]


def apply_placement(wall, local_pts: list, unit_scale: float) -> np.ndarray:
    """把本地 2D 坐标 (mm) 应用 ObjectPlacement 转到世界 m 系。

    用 ifcopenshell.util.placement.get_local_placement 帮你递归乘 placement chain。
    """
    from ifcopenshell.util.placement import get_local_placement
    M = get_local_placement(wall.ObjectPlacement)  # 4x4 ndarray, 单位 mm

    pts_local = np.array([[x, y, 0.0, 1.0] for x, y in local_pts])  # [N, 4]
    pts_world = (M @ pts_local.T).T  # [N, 4]
    pts_xy = pts_world[:, :2] * unit_scale  # 取 xy + 单位转换
    return pts_xy.astype(np.float32)
```

**关键点**：
- `get_local_placement` **已经**递归乘了 `LocalPlacement.PlacementRelTo` 链，你不用自己写
- 矩阵单位是 mm（IFC 原生），最后 `* unit_scale` 转 m
- 本地坐标 z=0 是 Axis Curve 的约定（在墙的局部坐标系里 axis 是平面曲线）

### Step 6：`extract_axis_segments()` — 整合提取流程

```python
def extract_axis_segments(wall, unit_scale: float) -> list[tuple[np.ndarray, np.ndarray, int]]:
    """返回 [(p1, p2, polyline_seg_index), ...]，已转世界坐标 m。"""
    # 找 Axis Representation
    if not wall.Representation:
        return []
    axis_rep = None
    for rep in wall.Representation.Representations:
        if rep.RepresentationIdentifier == "Axis":
            axis_rep = rep
            break
    if axis_rep is None:
        return []

    if not axis_rep.Items:
        return []
    curve = axis_rep.Items[0]  # 通常一个 IfcPolyline

    local_pts = get_polyline_points(curve)
    if len(local_pts) < 2:
        return []

    world_pts = apply_placement(wall, local_pts, unit_scale)  # [N, 2]

    # polyline → segments
    segs = []
    for k in range(len(world_pts) - 1):
        segs.append((world_pts[k], world_pts[k + 1], k))
    return segs
```

### Step 7：`compute_thickness()` — 墙厚

```python
def compute_thickness(wall, default: float = 0.2,
                     unit_scale: float = 0.001) -> float:
    """优先级：Pset_WallCommon.Width → MaterialLayerSet 总厚 → default。"""
    # 路线 1: Pset_WallCommon.Width
    for rel in getattr(wall, "IsDefinedBy", []):
        if not rel.is_a("IfcRelDefinesByProperties"):
            continue
        pset = rel.RelatingPropertyDefinition
        if pset.Name == "Pset_WallCommon":
            for prop in pset.HasProperties:
                if prop.Name == "Width" and prop.NominalValue is not None:
                    return float(prop.NominalValue.wrappedValue) * unit_scale

    # 路线 2: IfcMaterialLayerSet 总厚
    for assoc in getattr(wall, "HasAssociations", []):
        if not assoc.is_a("IfcRelAssociatesMaterial"):
            continue
        mat = assoc.RelatingMaterial
        if mat.is_a("IfcMaterialLayerSetUsage"):
            mat = mat.ForLayerSet
        if mat.is_a("IfcMaterialLayerSet"):
            total = sum(layer.LayerThickness for layer in mat.MaterialLayers)
            return total * unit_scale

    return default
```

### Step 8：`compute_wall_angle()` — 方向角

```python
import math

def compute_wall_angle(p1: np.ndarray, p2: np.ndarray) -> float:
    """方向角，atan2 取模 π，范围 [0, π)。"""
    dy = float(p2[1] - p1[1])
    dx = float(p2[0] - p1[0])
    angle = math.atan2(dy, dx) % math.pi
    return angle
```

**为什么模 π**：墙的方向 `→` 和 `←` 是同一面墙，不应该有两套角度。

### Step 9：`build_l_map()` — 顶层编排

```python
def build_l_map(model, storey_selector: str, cfg: dict) -> dict:
    unit_scale = calculate_unit_scale(model)
    storey = pick_storey(model, storey_selector)
    z_range = compute_storey_z_range(storey, cfg["storey_z_padding_m"],
                                      unit_scale=unit_scale)

    all_walls = model.by_type("IfcWallStandardCase")
    walls = filter_walls_by_storey(all_walls, storey)
    print(f"  storey {storey.Name}: {len(walls)} walls (of {len(all_walls)} total)")

    p1_list, p2_list = [], []
    thickness_list, angle_list = [], []
    elem_idx_list, length_list = [], []
    dropped_short = 0

    for wall in walls:
        thickness = compute_thickness(wall, default=0.2, unit_scale=unit_scale)
        segs = extract_axis_segments(wall, unit_scale)
        for p1, p2, _ in segs:
            L = float(np.linalg.norm(p2 - p1))
            if L < cfg["min_wall_length_m"]:
                dropped_short += 1
                continue
            p1_list.append(p1)
            p2_list.append(p2)
            thickness_list.append(thickness)
            angle_list.append(compute_wall_angle(p1, p2))
            elem_idx_list.append(wall.id())
            length_list.append(L)

    print(f"  dropped {dropped_short} segments < {cfg['min_wall_length_m']}m")

    return {
        "p1": np.stack(p1_list).astype(np.float32),
        "p2": np.stack(p2_list).astype(np.float32),
        "thickness": np.array(thickness_list, dtype=np.float32),
        "wall_angle": np.array(angle_list, dtype=np.float32),
        "element_index": np.array(elem_idx_list, dtype=np.int32),
        "length": np.array(length_list, dtype=np.float32),
    }
```

---

## 6. 边界情况与处理

| 情况 | 处理 |
|---|---|
| 墙没有 Representation | `extract_axis_segments` 返回空，跳过 |
| 墙有 Representation 但无 Axis | 同上 |
| Axis curve 是 IfcTrimmedCurve / 圆弧 | `get_polyline_points` raise NotImplementedError，提示扩展 |
| Polyline 只有 1 个点 | 同上跳过 |
| ObjectPlacement 是 nullptr | `get_local_placement` 返回 identity 矩阵，正常处理 |
| 墙不在指定楼层 | `filter_walls_by_storey` 提前过滤掉 |
| 极短墙（length < min） | 累加 `dropped_short`，最后打印 |
| Pset_WallCommon.Width 不存在 | 退化 MaterialLayerSet |
| 都不存在 | 用默认 0.2m，**打印 warning** 不静默 |
| unit_scale 不是 0.001 | 函数都接收 unit_scale 参数，自动适配（但 IFC2X3 mm 是常态） |

---

## 7. 配置参数详解

### `min_wall_length_m`（默认 0.20m）

**意义**：丢弃极短的 Axis 段。

**为什么需要**：
- BIM 里有时有"装饰墙"或"造型支柱"被建成短墙（0.1m 以下）
- 极短墙在 M2 角点检测里产生噪声角点
- 0.2m 是经验阈值：既保留小立柱墙，又过滤建模噪声

**怎么调**：
- 跑完看 `dropped_short` 数。本 BIM 预期 < 10
- 如果 dropped > 20：检查 BIM，可能有大量短墙是设计需要的，调到 0.1 试试
- 如果输出 L < 100：调到 0.05 看是否过滤太严

### `use_axis_curve`（默认 true）

**意义**：本 BIM 全部走 Axis 路径，false 路径未实现。

**未来扩展**：如果遇到没 Axis 的 IfcWall（不是 StandardCase）：
1. 取 wall 的 footprint（IfcExtrudedAreaSolid 的 SweptArea）
2. 对 footprint 做骨架化 (skeletonize) 取中线
3. 拟合直线段

暂不实现。

### `storey_z_padding_m`（默认 0.20m）

**意义**：storey z 范围上下扩展。

**用途**：实际上本 BIM 用 IFC 的 `IfcRelContainedInSpatialStructure` 关系判定墙归属，不依赖 z 范围。但保留参数以备：
- 未来按 z 过滤（不靠关系而靠几何）
- 跨楼层墙体（楼梯间）的边缘情况

---

## 8. 单元 + 集成测试方案

`tests/test_extract_walls.py`

### 单元测试 1：`compute_wall_angle` 模 π

```python
def test_wall_angle_mod_pi():
    p1 = np.array([0, 0], dtype=np.float32)
    p2 = np.array([1, 0], dtype=np.float32)
    assert compute_wall_angle(p1, p2) == pytest.approx(0.0)
    assert compute_wall_angle(p2, p1) == pytest.approx(0.0)  # 反向同角度
    p3 = np.array([0, 1], dtype=np.float32)
    assert compute_wall_angle(p1, p3) == pytest.approx(np.pi / 2)
    p4 = np.array([-1, 0], dtype=np.float32)
    assert compute_wall_angle(p1, p4) == pytest.approx(0.0)  # 反向 → mod π → 0
```

### 单元测试 2：`polyline_to_segments`

```python
def test_polyline_to_segments_n_points():
    pts = np.array([[0,0], [1,0], [1,1], [0,1]], dtype=np.float32)
    segs = polyline_to_segments(pts)
    assert len(segs) == 3
    assert np.allclose(segs[0][0], [0,0])
    assert np.allclose(segs[0][1], [1,0])
```

### 集成测试 1：跑实际 IFC

```python
def test_extract_walls_on_real_ifc():
    model = ifcopenshell.open("/home/zyj/Report_Friday/all_room_changed2.ifc")
    cfg = {"min_wall_length_m": 0.2, "storey_z_padding_m": 0.2}
    l_map = build_l_map(model, "F2", cfg)

    L = len(l_map["p1"])
    assert 120 <= L <= 160, f"expected ~144 segments, got {L}"

    # 所有线段长度 >= min
    assert (l_map["length"] >= 0.2).all()

    # wall_angle 都在 [0, π)
    assert (l_map["wall_angle"] >= 0).all()
    assert (l_map["wall_angle"] < np.pi).all()

    # thickness 集中在墙厚典型范围
    assert (l_map["thickness"] >= 0.05).all()
    assert (l_map["thickness"] <= 0.5).all()

    # bbox 大致与已知一致 (x[-14.5, 29.5], y[-17.4, 17.1])
    xs = np.concatenate([l_map["p1"][:, 0], l_map["p2"][:, 0]])
    ys = np.concatenate([l_map["p1"][:, 1], l_map["p2"][:, 1]])
    assert xs.min() > -15 and xs.max() < 30
    assert ys.min() > -18 and ys.max() < 18
```

---

## 9. 验收映射

对应 `ACCEPTANCE.md` §M1.3：

| 验收点 | 怎么在本模块保证 |
|---|---|
| 线段总数 ≈ 144（±10%） | 集成测试断言 |
| 最短长度 ≥ min_wall_length_m | `build_l_map` 内部过滤 |
| 平均长度 1~10m | 输出后检查（viz_maps 报告） |
| 端点在 G_occ occupied 上 | 不在本模块负责，build_dist_field + viz_maps 验证 |
| 墙厚分布合理 | `compute_thickness` 三档回退 |
| 角度分布集中 | `compute_wall_angle` 模 π |
| Viz 叠图无错位 | 跑 viz_maps 验证 |

跑完应该看到这样的输出：
```
[extract_walls] storey F2: 144 walls (of 144 total)
[extract_walls] dropped 3 segments < 0.2m
[extract_walls] L_map: 141 segments → /home/zyj/bim_ws/bim_offline/output/L_map.npz
```

---

## 10. 已知局限与未来扩展

| 局限 | 影响 | 何时解决 |
|---|---|---|
| 只支持 IfcPolyline，不支持曲线 | 圆弧墙会 raise | 遇到再加 |
| 不支持 IfcWall（非 StandardCase） | 漏掉非标墙 | 本 BIM 无此问题；遇到再加 footprint 中线降级 |
| Polyline 多点时切成多个独立段 | 折线墙的连续性丢失（segments 不共享端点信息） | build_corners 会通过端点 merge 补回连续性，不影响下游 |
| 不输出 wall_z_range | 3D 重建时缺信息 | M3 需要时再加 |
| 不输出 axis polyline 完整点序列 | 折线墙信息部分丢失 | 同上 |
| 不验证 normal 朝向 | 墙的"哪一面朝内"信息缺失 | M_sem 那边解决，本模块不需要 |

---

## 11. 实现 checklist

按这个顺序填代码：

- [ ] **环境准备**：`pip install ifcopenshell pyyaml numpy` + 跑 `python -m bim_offline.inspect_ifc` 确认能读 IFC
- [ ] `compute_wall_angle()` + 单元测试
- [ ] `polyline_to_segments()` + 测试
- [ ] `get_polyline_points()` + 用 inspect_ifc 报告里的第一面墙手动验证一次
- [ ] `apply_placement()` + 验证（取一面墙的 local 第一个点，手动算世界坐标，比对）
- [ ] `pick_storey()` + 跑通选出 F2
- [ ] `compute_storey_z_range()`
- [ ] `filter_walls_by_storey()` + 打印过滤后墙数
- [ ] `compute_thickness()` + 抽查 3 面墙，比对 Revit / BIM viewer
- [ ] `extract_axis_segments()` 串前面几个
- [ ] `build_l_map()` 顶层串联
- [ ] `main()` + CLI 跑通：`python -m bim_offline.extract_walls`
- [ ] `output/L_map.npz` 能被 `io_utils.load_l_map()` 读回
- [ ] 集成测试通过：墙数、长度、角度、bbox 都断言合理
- [ ] 用 matplotlib 简单画一下所有线段，**肉眼看 BIM 平面图**确认对得上（可以暂时不走 viz_maps，先一行 plot 验证）

---

## 12. 卡住时的求助路径

1. **IFC 实体的字段不确定** → 用 `inspect_ifc.py` 加几行打印
2. **ObjectPlacement 算出来世界坐标不对** → 单独写个小脚本：取一面墙，打印 local 点和 placement 矩阵，手算一下
3. **Pset / MaterialLayerSet 读不出** → `wall.IsDefinedBy` 和 `wall.HasAssociations` 都打印一遍看实际结构
4. **ifcopenshell.util.placement 找不到 get_local_placement** → 老版本 ifcopenshell 可能在 `ifcopenshell.util.placement.get_local_placement` 或 `ifcopenshell.geom.local_placement`，import 不到查文档版本号
5. **以上都不行** → 把卡住的代码 + IFC 那条实体的 `dir()` 输出丢给 Claude

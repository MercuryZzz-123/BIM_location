"""Extract_walls — build L_map (2D wall line segments) from IFC.

Inputs:  IFC file (path from configs/bim_paths.yaml)
Outputs: output/L_map.npz  (see INTERFACES.md §4)

整体流程：
  1. 从 YAML 读取 IFC 路径和提取参数
  2. 打开 IFC，遍历所有 IfcWallStandardCase
  3. 对每面墙读取 Axis 表示，得到墙的局部中轴线
  4. 应用 ObjectPlacement，把局部坐标转成世界坐标，并统一转成米
  5. 计算长度、厚度、方向角，组装成 io_utils.LMap
  6. 保存为 output/L_map.npz，供 build_corners 等下游模块使用
"""

import argparse
import math
from pathlib import Path

import ifcopenshell
import numpy as np
from ifcopenshell.util.element import get_container
from ifcopenshell.util.unit import calculate_unit_scale

from . import io_utils


def main():
    """命令行入口。

    作用：
      读取命令行参数和 YAML 配置，打开 IFC 文件，调用 build_l_map()
      生成墙线地图，然后保存成 output/L_map.npz。

    输入：
      --config: 路径配置文件，默认 configs/bim_paths.yaml
      --extraction: 提取参数配置文件，默认 configs/extraction.yaml

    输出：
      不直接返回值；在磁盘写入 L_map.npz。
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    # 路径配置和提取参数分开管理：
    # - bim_paths.yaml 负责输入 IFC 和输出目录
    # - extraction.yaml::l_map 负责 min_wall_length_m 等算法参数
    paths = io_utils.load_yaml(args.config)
    cfg = io_utils.load_yaml(args.extraction)["l_map"]

    model = ifcopenshell.open(paths["ifc_path"])
    l_map = build_l_map(model, cfg, storey_selector=paths.get("storey_selector"))

    out_path = Path(paths["output_dir"]) / "L_map.npz"
    io_utils.save_l_map(out_path, l_map)
    print(f"L_map: {len(l_map)} segments -> {out_path}")


def get_polyline_points(curve) -> list[tuple[float, float]]:
    """从 IFC 曲线对象里提取二维点序列。

    作用：
      把 IfcPolyline 里的点读出来，得到墙 Axis 在墙局部坐标系下的
      [(x1, y1), (x2, y2), ...]。

    输入：
      curve: IFC 中的曲线对象，目前只支持 IfcPolyline。

    输出：
      list[tuple[float, float]]，单位还是 IFC 原始单位，通常是 mm。
    """
    if not curve.is_a("IfcPolyline"):
        raise NotImplementedError(
            f"Curve type {curve.is_a()} not supported (only IfcPolyline)"
        )
    # IfcPolyline.Points 里每个点保存的是墙局部坐标系下的二维坐标。
    return [(pt.Coordinates[0], pt.Coordinates[1]) for pt in curve.Points]


def apply_placement(wall, local_pts: list, unit_scale: float) -> np.ndarray:
    """把墙局部坐标转换到世界坐标。

    作用：
      get_polyline_points() 得到的是墙自身局部坐标系下的点。
      这个函数读取 wall.ObjectPlacement，把这些点变换到 BIM 世界坐标系，
      并乘以 unit_scale，把 IFC 原始单位转换成米。

    输入：
      wall: 当前 IfcWallStandardCase。
      local_pts: 墙局部坐标系下的二维点。
      unit_scale: IFC 单位到米的比例，例如 mm 模型中为 0.001。

    输出：
      np.ndarray，shape 为 [N, 2]，表示世界坐标系下的 xy 点，单位 m。
    """
    from ifcopenshell.util.placement import get_local_placement
    M = get_local_placement(wall.ObjectPlacement)  # 4x4 ndarray, 单位 mm

    # 使用齐次坐标 [x, y, z, 1] 才能同时应用旋转和平移。
    # Axis 是墙的平面中轴线，所以这里把 z 固定为 0。
    pts_local = np.array([[x, y, 0.0, 1.0] for x, y in local_pts])  # [N, 4]
    pts_world = (M @ pts_local.T).T  # [N, 4]
    pts_xy = pts_world[:, :2] * unit_scale  # 取 xy + 单位转换
    return pts_xy.astype(np.float32)


def extract_axis_segments(wall, unit_scale: float) -> list[tuple[np.ndarray, np.ndarray, int]]:
    """从单面墙中提取中轴线线段。

    作用：
      在墙的 Representations 里找到 RepresentationIdentifier == "Axis"
      的表示，读取其中的 IfcPolyline，并把 polyline 相邻点拆成线段。

    输入：
      wall: 当前 IfcWallStandardCase。
      unit_scale: IFC 单位到米的比例。

    输出：
      list[(p1, p2, polyline_seg_index)]：
      p1/p2 是世界坐标系下的二维端点，单位 m；
      polyline_seg_index 是该线段在原始 polyline 中的段序号。

    说明：
      如果墙没有 Representation、没有 Axis，或 Axis 点数不足 2 个，
      返回空列表。
    """
    # IFC 墙体可能有 Body、Axis 等多个 Representation。
    # 这里专门取 Axis，因为它就是建模时画出的墙中轴线。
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

    # 第一步：从 IFC 曲线取局部点；第二步：转到世界坐标。
    local_pts = get_polyline_points(curve)
    if len(local_pts) < 2:
        return []

    world_pts = apply_placement(wall, local_pts, unit_scale)  # [N, 2]

    # polyline → segments
    segs = []
    for k in range(len(world_pts) - 1):
        segs.append((world_pts[k], world_pts[k + 1], k))
    return segs


def compute_thickness(wall, default: float = 0.2,
                     unit_scale: float = 0.001) -> float:
    """计算墙厚。

    作用：
      为 L_map 的 thickness 字段提供每面墙的厚度。

    输入：
      wall: 当前 IfcWallStandardCase。
      default: 找不到厚度信息时使用的默认厚度，单位 m。
      unit_scale: IFC 单位到米的比例。

    输出：
      float，墙厚，单位 m。

    查找优先级：
      1. Pset_WallCommon.Width
      2. IfcMaterialLayerSet 中所有材料层厚度之和
      3. default
    """
    # 路线 1：优先使用属性集中的墙宽。
    # 这是最直接的厚度字段，但不是所有 BIM 都会填写。
    for rel in getattr(wall, "IsDefinedBy", []):
        if not rel.is_a("IfcRelDefinesByProperties"):
            continue
        pset = rel.RelatingPropertyDefinition
        if pset.Name == "Pset_WallCommon":
            for prop in pset.HasProperties:
                if prop.Name == "Width" and prop.NominalValue is not None:
                    return float(prop.NominalValue.wrappedValue) * unit_scale

    # 路线 2：如果没有 Width，则尝试从材料层累加厚度。
    for assoc in getattr(wall, "HasAssociations", []):
        if not assoc.is_a("IfcRelAssociatesMaterial"):
            continue
        mat = assoc.RelatingMaterial
        if mat.is_a("IfcMaterialLayerSetUsage"):
            mat = mat.ForLayerSet
        if mat.is_a("IfcMaterialLayerSet"):
            total = sum(layer.LayerThickness for layer in mat.MaterialLayers)
            return total * unit_scale

    # 最后兜底。这个值只影响 thickness 字段，不影响墙线位置。
    return default


def compute_wall_angle(p1: np.ndarray, p2: np.ndarray) -> float:
    """计算墙线方向角。

    作用：
      根据线段两个端点计算墙的方向，用于 L_map 的 wall_angle 字段。

    输入：
      p1: 线段起点 [x, y]，单位 m。
      p2: 线段终点 [x, y]，单位 m。

    输出：
      float，方向角，弧度制，范围 [0, pi)。

    说明：
      墙没有正反方向之分，所以 p1->p2 和 p2->p1 会得到同一个角度。
    """
    dy = float(p2[1] - p1[1])
    dx = float(p2[0] - p1[0])
    # 墙线没有正反方向之分，所以 angle 和 angle + pi 应视为同一个方向。
    angle = math.atan2(dy, dx) % math.pi
    return angle


def build_l_map(
    model,
    cfg: dict,
    storey_selector: str | None = None,
) -> io_utils.LMap:
    """构建墙线地图 L_map。

    作用：
      这是本文件的核心编排函数。它遍历单层 IFC 中全部
      IfcWallStandardCase，提取每面墙的 Axis 中轴线，过滤过短线段，
      并整理成 io_utils.LMap 数据结构。

    输入：
      model: ifcopenshell.open() 打开的 IFC 模型对象。
      cfg: extraction.yaml 中的 l_map 配置，例如 min_wall_length_m。
      storey_selector: 可选楼层 name / GlobalId；None 时不过滤。

    输出：
      io_utils.LMap，包含：
        p1, p2, thickness, wall_angle, element_index, length。

    说明：
      当前项目使用 F2 单层地图；CLI 会从 bim_paths.yaml 传入楼层选择器。
    """
    return _build_l_map_impl(model, cfg, storey_selector=storey_selector)


def wall_in_storey(wall, storey_selector: str | None) -> bool:
    """Return True if wall belongs to the selected IfcBuildingStorey."""
    if storey_selector is None:
        return True
    container = get_container(wall)
    if container is None:
        return False
    return storey_selector in {
        getattr(container, "Name", None),
        getattr(container, "GlobalId", None),
    }


def _build_l_map_impl(
    model,
    cfg: dict,
    storey_selector: str | None = None,
) -> io_utils.LMap:
    """Implementation with optional storey filtering."""
    unit_scale = calculate_unit_scale(model)

    all_walls = model.by_type("IfcWallStandardCase")
    walls = [wall for wall in all_walls if wall_in_storey(wall, storey_selector)]
    print(f"  found {len(all_walls)} IfcWallStandardCase walls")
    if storey_selector is not None:
        print(f"  kept {len(walls)} walls in storey {storey_selector!r}")

    p1_list, p2_list = [], []
    thickness_list, angle_list = [], []
    elem_idx_list, length_list = [], []
    dropped_short = 0

    for wall in walls:
        # 每面墙先取厚度，再取 Axis 中轴线段；一条 polyline 可能拆成多段。
        thickness = compute_thickness(wall, default=0.2, unit_scale=unit_scale)
        segs = extract_axis_segments(wall, unit_scale)

        for p1, p2, _ in segs:
            L = float(np.linalg.norm(p2 - p1))
            if L < cfg["min_wall_length_m"]:
                dropped_short += 1
                continue

            # 每条有效线段对应 L_map 的一行。
            p1_list.append(p1)
            p2_list.append(p2)
            thickness_list.append(thickness)
            angle_list.append(compute_wall_angle(p1, p2))
            elem_idx_list.append(wall.id())
            length_list.append(L)

    print(f"  dropped {dropped_short} segments < {cfg['min_wall_length_m']}m")

    if not p1_list:
        raise ValueError("No wall axis segments were extracted from the IFC.")

    # io_utils.LMap 是项目统一的数据结构；save_l_map() 会按接口写成 npz。
    return io_utils.LMap(
        p1=np.stack(p1_list).astype(np.float32),
        p2=np.stack(p2_list).astype(np.float32),
        thickness=np.array(thickness_list, dtype=np.float32),
        wall_angle=np.array(angle_list, dtype=np.float32),
        element_index=np.array(elem_idx_list, dtype=np.int32),
        length=np.array(length_list, dtype=np.float32),
    )


if __name__ == "__main__":
    main()

"""ifc_to_sem_cloud — sample IFC geometry into M_sem.

Inputs:
  IFC file, configs/label_map.yaml, extraction.yaml::m_sem

Outputs:
  output/M_sem.npz
  output/M_sem_manifest.json

The npz schema follows INTERFACES.md §1:
  xyz / normals / label / stability_id / element_index
"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import ifcopenshell
import ifcopenshell.geom
import numpy as np
from ifcopenshell.util.element import get_container
from ifcopenshell.util.unit import calculate_unit_scale

from . import io_utils

try:
    from tqdm import tqdm
except Exception:  # pragma: no cover - tqdm is optional
    tqdm = None


TARGET_TYPES = ("IfcWallStandardCase", "IfcColumn", "IfcSlab", "IfcDoor")


@dataclass
class Mesh:
    vertices: np.ndarray
    faces: np.ndarray


@dataclass
class SampledElement:
    xyz: np.ndarray
    normals: np.ndarray
    label: str
    stability_id: int
    element_index: int
    ifc_type: str
    surface_area_m2: float


def round_float(value: float, digits: int = 6) -> float:
    return round(float(value), digits)


def unique_elements(
    model: ifcopenshell.file,
    type_names: Sequence[str],
) -> list[ifcopenshell.entity_instance]:
    """Return target elements once, keyed by GlobalId."""
    by_guid: dict[str, ifcopenshell.entity_instance] = {}
    for type_name in type_names:
        for element in model.by_type(type_name):
            guid = getattr(element, "GlobalId", None)
            if guid:
                by_guid.setdefault(guid, element)
    return list(by_guid.values())


def storey_elevation_m(storey, unit_scale: float) -> float:
    elevation = getattr(storey, "Elevation", None)
    return 0.0 if elevation is None else float(elevation) * unit_scale


def sorted_storeys(model: ifcopenshell.file, unit_scale: float) -> list:
    return sorted(
        model.by_type("IfcBuildingStorey"),
        key=lambda s: (storey_elevation_m(s, unit_scale), getattr(s, "Name", "")),
    )


def pick_storey(model: ifcopenshell.file, selector: str | None, unit_scale: float):
    """Select storey by name, GlobalId, or zero-based sorted index."""
    if selector is None:
        return None

    storeys = sorted_storeys(model, unit_scale)
    if not storeys:
        raise ValueError("No IfcBuildingStorey found in IFC.")

    for storey in storeys:
        if selector in {getattr(storey, "Name", None), getattr(storey, "GlobalId", None)}:
            return storey

    if selector.isdigit():
        idx = int(selector)
        if 0 <= idx < len(storeys):
            return storeys[idx]

    raise ValueError(f"Storey selector {selector!r} did not match any IfcBuildingStorey.")


def storey_z_range_m(
    storeys: Sequence,
    selected_storey,
    unit_scale: float,
) -> tuple[float, float]:
    """Return [z_lo, z_hi] for the selected storey in meters."""
    ordered = list(storeys)
    selected_idx = ordered.index(selected_storey)
    z0 = storey_elevation_m(selected_storey, unit_scale)

    if selected_idx + 1 < len(ordered):
        z1 = storey_elevation_m(ordered[selected_idx + 1], unit_scale)
    else:
        z1 = z0 + 5.0
    if z1 <= z0 + 0.5:
        z1 = z0 + 5.0
    return z0 - 0.2, z1 - 0.05


def make_geom_settings() -> ifcopenshell.geom.settings:
    settings = ifcopenshell.geom.settings()
    settings.set(settings.USE_WORLD_COORDS, True)
    settings.set(settings.WELD_VERTICES, True)
    settings.set(settings.DISABLE_OPENING_SUBTRACTIONS, False)
    return settings


def vertices_to_meters(vertices: np.ndarray, unit_scale: float) -> np.ndarray:
    """ifcopenshell 0.8 returns this IFC's geometry in meters; detect mm fallback."""
    if vertices.size == 0:
        return vertices.astype(np.float64)
    span = float(np.max(np.ptp(vertices, axis=0)))
    if span > 500.0:
        return vertices.astype(np.float64) * unit_scale
    return vertices.astype(np.float64)


def mesh_for_element(settings, element, unit_scale: float) -> Mesh | None:
    try:
        shape = ifcopenshell.geom.create_shape(settings, element)
    except Exception:
        return None

    vertices = np.asarray(shape.geometry.verts, dtype=np.float64).reshape(-1, 3)
    faces = np.asarray(shape.geometry.faces, dtype=np.int64).reshape(-1, 3)
    if len(vertices) == 0 or len(faces) == 0:
        return None

    return Mesh(vertices=vertices_to_meters(vertices, unit_scale), faces=faces)


def element_in_storey(element, selected_storey, z_range: tuple[float, float] | None, mesh: Mesh | None) -> bool:
    """Prefer IFC containment; fall back to z overlap for uncontained elements."""
    if selected_storey is None or z_range is None:
        return True

    container = get_container(element)
    if container is not None and getattr(container, "GlobalId", None) == getattr(selected_storey, "GlobalId", None):
        return True
    if container is not None and container.is_a("IfcBuildingStorey"):
        return False
    if mesh is None:
        return False

    z = mesh.vertices[:, 2]
    return bool(float(z.max()) >= z_range[0] and float(z.min()) <= z_range[1])


def triangle_areas_and_normals(vertices: np.ndarray, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    p0 = vertices[faces[:, 0]]
    p1 = vertices[faces[:, 1]]
    p2 = vertices[faces[:, 2]]
    cross = np.cross(p1 - p0, p2 - p0)
    doubled_area = np.linalg.norm(cross, axis=1)
    areas = doubled_area * 0.5

    normals = np.zeros_like(cross)
    valid = doubled_area > 1e-12
    normals[valid] = cross[valid] / doubled_area[valid, None]
    return areas, normals


def sample_mesh_surface(
    mesh: Mesh,
    points_per_m2: float,
    max_points_per_element: int | None,
    rng: np.random.Generator,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Area-weighted triangle sampling with uniform barycentric coordinates."""
    areas, face_normals = triangle_areas_and_normals(mesh.vertices, mesh.faces)
    valid = areas > 1e-9
    if not np.any(valid):
        return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32), 0.0

    valid_faces = mesh.faces[valid]
    valid_areas = areas[valid]
    valid_normals = face_normals[valid]
    total_area = float(valid_areas.sum())
    point_count = max(1, int(np.ceil(total_area * points_per_m2)))
    if max_points_per_element is not None and max_points_per_element > 0:
        point_count = min(point_count, int(max_points_per_element))

    probabilities = valid_areas / valid_areas.sum()
    chosen = rng.choice(len(valid_faces), size=point_count, p=probabilities)
    sampled_faces = valid_faces[chosen]
    sampled_normals = valid_normals[chosen]

    p0 = mesh.vertices[sampled_faces[:, 0]]
    p1 = mesh.vertices[sampled_faces[:, 1]]
    p2 = mesh.vertices[sampled_faces[:, 2]]

    u = rng.random(point_count)
    v = rng.random(point_count)
    sqrt_u = np.sqrt(u)
    w0 = 1.0 - sqrt_u
    w1 = sqrt_u * (1.0 - v)
    w2 = sqrt_u * v
    points = p0 * w0[:, None] + p1 * w1[:, None] + p2 * w2[:, None]
    return points.astype(np.float32), sampled_normals.astype(np.float32), total_area


def label_for_slab(slab_element, mode: str, params: dict) -> str:
    """Map an IfcSlab to floor / ceiling / slab_other per slab_split config."""
    if mode == "by_predefined_type":
        predefined = getattr(slab_element, "PredefinedType", None)
        key = str(predefined).upper() if predefined is not None else ""
        return str(params.get(key, "slab_other"))

    if mode == "by_object_type":
        object_type = (getattr(slab_element, "ObjectType", "") or "").lower()
        name = (getattr(slab_element, "Name", "") or "").lower()
        text = f"{object_type} {name}"
        if "ceiling" in text or "天花" in text or "屋顶" in text:
            return "ceiling"
        if "floor" in text or "楼板" in text or "地" in text:
            return "floor"
        return "slab_other"

    if mode == "by_z":
        # Native IFC export uses by_predefined_type. by_z is only reliable for
        # legacy point clouds after xyz is already available, so keep this safe.
        return "slab_other"

    raise ValueError(f"Unsupported slab_split.mode={mode!r}.")


def label_for_element(element, label_cfg: dict) -> str:
    """Top-level dispatch: IfcSlab → label_for_slab; others → direct lookup."""
    if element.is_a("IfcSlab"):
        slab_cfg = label_cfg["slab_split"]
        mode = str(slab_cfg["mode"])
        return label_for_slab(element, mode, slab_cfg.get(mode, {}))
    return str(label_cfg["ifc_type_to_label"].get(element.is_a(), "unknown"))


def stability_for_label(label: str, label_cfg: dict) -> int:
    ids = label_cfg.get("stability_id", {"hard": 1, "semi": 2, "dynamic": 3})
    if label in {"wall", "column", "floor", "ceiling", "slab_other"}:
        return int(ids["hard"])
    if label in {"door", "window"}:
        return int(ids["semi"])
    return int(ids["dynamic"])


def orient_normals_best_effort(
    points: np.ndarray,
    normals: np.ndarray,
    label: str,
    floor_center_xy: np.ndarray | None,
) -> np.ndarray:
    """Keep normals unit length and fix the stable cases used downstream."""
    oriented = normals.astype(np.float32, copy=True)
    norms = np.linalg.norm(oriented, axis=1)
    valid = norms > 1e-12
    oriented[valid] /= norms[valid, None]

    if label == "floor":
        flip = oriented[:, 2] < 0.0
        oriented[flip] *= -1.0
    elif label == "ceiling":
        flip = oriented[:, 2] > 0.0
        oriented[flip] *= -1.0
    elif label in {"wall", "column", "door"} and floor_center_xy is not None:
        horiz_norm = np.linalg.norm(oriented[:, :2], axis=1)
        side = horiz_norm > 0.5
        to_center = floor_center_xy[None, :] - points[:, :2]
        flip = side & (np.sum(oriented[:, :2] * to_center, axis=1) < 0.0)
        oriented[flip] *= -1.0

    norms = np.linalg.norm(oriented, axis=1)
    valid = norms > 1e-12
    oriented[valid] /= norms[valid, None]
    return oriented.astype(np.float32)


def progress(items: Sequence, desc: str):
    if tqdm is None:
        return items
    return tqdm(items, desc=desc, unit="elem")


def build_m_sem(
    model: ifcopenshell.file,
    paths_cfg: dict,
    extraction_cfg: dict,
    label_cfg: dict,
) -> tuple[dict[str, np.ndarray], dict]:
    unit_scale = calculate_unit_scale(model)
    storeys = sorted_storeys(model, unit_scale)
    selected_storey = pick_storey(model, paths_cfg.get("storey_selector"), unit_scale)
    z_range = storey_z_range_m(storeys, selected_storey, unit_scale) if selected_storey else None

    settings = make_geom_settings()
    rng = np.random.default_rng(int(extraction_cfg.get("seed", 42)))
    points_per_m2 = float(extraction_cfg["points_per_m2"])
    max_points_per_element = extraction_cfg.get("max_points_per_element")
    max_points_per_element = None if max_points_per_element is None else int(max_points_per_element)

    elements = unique_elements(model, TARGET_TYPES)
    element_meshes: list[tuple[ifcopenshell.entity_instance, Mesh]] = []
    skipped_geom = 0
    skipped_storey = 0
    for element in progress(elements, "loading IFC meshes"):
        mesh = mesh_for_element(settings, element, unit_scale)
        if mesh is None:
            skipped_geom += 1
            continue
        if not element_in_storey(element, selected_storey, z_range, mesh):
            skipped_storey += 1
            continue
        element_meshes.append((element, mesh))

    floor_centers = [
        mesh.vertices[:, :2].mean(axis=0)
        for element, mesh in element_meshes
        if label_for_element(element, label_cfg) == "floor"
    ]
    floor_center_xy = (
        np.mean(np.stack(floor_centers, axis=0), axis=0).astype(np.float32)
        if floor_centers
        else None
    )

    sampled: list[SampledElement] = []
    for element, mesh in progress(element_meshes, "sampling M_sem"):
        label = label_for_element(element, label_cfg)
        xyz, normals, area_m2 = sample_mesh_surface(
            mesh,
            points_per_m2=points_per_m2,
            max_points_per_element=max_points_per_element,
            rng=rng,
        )
        if z_range is not None and len(xyz) > 0:
            z_mask = (xyz[:, 2] >= z_range[0]) & (xyz[:, 2] <= z_range[1])
            xyz = xyz[z_mask]
            normals = normals[z_mask]
        if len(xyz) == 0:
            continue
        normals = orient_normals_best_effort(xyz, normals, label, floor_center_xy)
        sampled.append(
            SampledElement(
                xyz=xyz,
                normals=normals,
                label=label,
                stability_id=stability_for_label(label, label_cfg),
                element_index=int(element.id()),
                ifc_type=element.is_a(),
                surface_area_m2=area_m2,
            )
        )

    if not sampled:
        raise ValueError("No semantic points were sampled from the IFC.")

    xyz = np.concatenate([s.xyz for s in sampled], axis=0).astype(np.float32)
    normals = np.concatenate([s.normals for s in sampled], axis=0).astype(np.float32)
    labels = np.concatenate(
        [np.full(len(s.xyz), s.label, dtype="<U16") for s in sampled],
        axis=0,
    )
    stability_id = np.concatenate(
        [np.full(len(s.xyz), s.stability_id, dtype=np.uint8) for s in sampled],
        axis=0,
    )
    element_index = np.concatenate(
        [np.full(len(s.xyz), s.element_index, dtype=np.int32) for s in sampled],
        axis=0,
    )

    label_counts = Counter(labels.tolist())
    type_counts = Counter(s.ifc_type for s in sampled)
    manifest = {
        "source_ifc": str(paths_cfg["ifc_path"]),
        "storey_selector": paths_cfg.get("storey_selector"),
        "selected_storey_name": getattr(selected_storey, "Name", None) if selected_storey else None,
        "selected_storey_guid": getattr(selected_storey, "GlobalId", None) if selected_storey else None,
        "storey_z_range_m": [round_float(v) for v in z_range] if z_range else None,
        "unit_scale_to_meters": round_float(unit_scale),
        "geometry_coordinates_scaled_by_unit_scale": False,
        "points_per_m2": points_per_m2,
        "max_points_per_element": max_points_per_element,
        "seed": int(extraction_cfg.get("seed", 42)),
        "target_types": list(TARGET_TYPES),
        "candidate_elements": int(len(elements)),
        "sampled_elements": int(len(sampled)),
        "skipped_geometry": int(skipped_geom),
        "skipped_storey": int(skipped_storey),
        "point_count": int(len(xyz)),
        "label_counts": {k: int(v) for k, v in sorted(label_counts.items())},
        "sampled_ifc_type_counts": {k: int(v) for k, v in sorted(type_counts.items())},
        "xyz_min": [round_float(v) for v in xyz.min(axis=0)],
        "xyz_max": [round_float(v) for v in xyz.max(axis=0)],
        "element_stats": [
            {
                "element_index": int(s.element_index),
                "ifc_type": s.ifc_type,
                "label": s.label,
                "stability_id": int(s.stability_id),
                "surface_area_m2": round_float(s.surface_area_m2),
                "sampled_points": int(len(s.xyz)),
            }
            for s in sampled
        ],
    }

    return {
        "xyz": xyz,
        "normals": normals,
        "label": labels,
        "stability_id": stability_id,
        "element_index": element_index,
    }, manifest


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    parser.add_argument("--label-map", default="configs/label_map.yaml")
    args = parser.parse_args()

    paths = io_utils.load_yaml(args.config)
    extraction_cfg = io_utils.load_yaml(args.extraction)["m_sem"]
    label_cfg = io_utils.load_yaml(args.label_map)

    model = ifcopenshell.open(paths["ifc_path"])
    m_sem, manifest = build_m_sem(model, paths, extraction_cfg, label_cfg)

    out_dir = Path(paths["output_dir"])
    out_path = out_dir / "M_sem.npz"
    manifest_path = out_dir / "M_sem_manifest.json"
    io_utils.save_m_sem(out_path, **m_sem)
    io_utils.save_json(manifest_path, manifest)

    norm = np.linalg.norm(m_sem["normals"], axis=1)
    label_counts = manifest["label_counts"]
    print(f"M_sem: {len(m_sem['xyz'])} points -> {out_path}")
    print(f"  labels: {label_counts}")
    print(f"  sampled elements: {manifest['sampled_elements']}")
    print(f"  xyz min: {manifest['xyz_min']}")
    print(f"  xyz max: {manifest['xyz_max']}")
    print(f"  normal norm max error: {float(np.max(np.abs(norm - 1.0))):.6g}")
    print(f"  manifest -> {manifest_path}")


if __name__ == "__main__":
    main()

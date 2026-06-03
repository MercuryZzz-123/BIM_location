"""Small helpers for loading/saving the offline products and configs.

All file IO goes through this module so domain code stays focused.
Paths come from configs/bim_paths.yaml; do not hardcode in modules.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, NamedTuple

import numpy as np
import yaml


# ---------------------------------------------------------------------------
# Dataclasses (mirror INTERFACES.md schemas)
# ---------------------------------------------------------------------------

@dataclass
class GOcc:
    grid: np.ndarray          # [H, W] uint8 (0=free, 1=occupied, 255=unknown)
    origin: np.ndarray        # [2] float64, [x_min, y_min] in map_bim (m)
    resolution: float         # m / cell

    @property
    def shape_hw(self) -> tuple[int, int]:
        return tuple(self.grid.shape)  # type: ignore[return-value]

    def cell_to_world(self, ij: np.ndarray) -> np.ndarray:
        """ij of shape [..., 2] in (row=i, col=j) → world (x, y)."""
        i = ij[..., 0]
        j = ij[..., 1]
        x = self.origin[0] + (j + 0.5) * self.resolution
        y = self.origin[1] + (i + 0.5) * self.resolution
        return np.stack([x, y], axis=-1)


@dataclass
class LMap:
    p1: np.ndarray            # [L, 2] float32
    p2: np.ndarray            # [L, 2] float32
    thickness: np.ndarray     # [L] float32
    wall_angle: np.ndarray    # [L] float32, rad in [0, pi)
    element_index: np.ndarray # [L] int32
    length: np.ndarray        # [L] float32

    def __len__(self) -> int:
        return int(self.p1.shape[0])


@dataclass
class CMap:
    xy: np.ndarray                       # [M, 2] float32
    corner_type: np.ndarray              # [M] uint8
    incident_walls_offsets: np.ndarray   # [M+1] int32 (CSR offsets)
    incident_walls: np.ndarray           # [K] int32   (flattened wall ids)
    incident_angles: np.ndarray          # [K] float32 (per-incidence angle, rad in [0, 2π))

    def __len__(self) -> int:
        return int(self.xy.shape[0])

    def walls_of(self, corner_idx: int) -> np.ndarray:
        s = self.incident_walls_offsets[corner_idx]
        e = self.incident_walls_offsets[corner_idx + 1]
        return self.incident_walls[s:e]


@dataclass
class DMap:
    triplet: np.ndarray        # [T, 3] int32
    side_lengths: np.ndarray   # [T, 3] float32, ascending
    wall_angles: np.ndarray    # [T, 3] float32, optional descriptor term
    perimeter: np.ndarray      # [T] float32
    hash: np.ndarray           # [T] uint64

    def __len__(self) -> int:
        return int(self.triplet.shape[0])


@dataclass
class GDist:
    dist_m: np.ndarray       # [H, W] float32
    origin: np.ndarray       # [2] float32
    resolution: float        # m / cell

    @property
    def shape_hw(self) -> tuple[int, int]:
        return tuple(self.dist_m.shape)  # type: ignore[return-value]


class RMap(NamedTuple):
    rooms: list[dict]
    doors: list[dict]


# ---------------------------------------------------------------------------
# YAML / JSON
# ---------------------------------------------------------------------------

def load_yaml(path: str | Path) -> dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def load_json(path: str | Path) -> Any:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def save_json(path: str | Path, obj: Any, *, indent: int = 2) -> None:
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=indent, ensure_ascii=False)


# ---------------------------------------------------------------------------
# R_map
# ---------------------------------------------------------------------------

def load_r_map(json_path: str | Path) -> RMap:
    data = load_json(json_path)
    return RMap(
        rooms=list(data["rooms"]),
        doors=list(data["doors"]),
    )


def save_r_map(json_path: str | Path, r_map: RMap | dict[str, Any]) -> None:
    if isinstance(r_map, RMap):
        data = {
            "rooms": r_map.rooms,
            "doors": r_map.doors,
        }
    else:
        data = {
            "rooms": list(r_map["rooms"]),
            "doors": list(r_map["doors"]),
        }
    save_json(json_path, data)


# ---------------------------------------------------------------------------
# G_occ
# ---------------------------------------------------------------------------

def load_g_occ(npy_path: str | Path, meta_path: str | Path | None = None) -> GOcc:
    """Load occupancy grid + metadata.

    Metadata lookup order (when meta_path is None):
      1. <npy_path stem>_meta.json next to the .npy
      2. floor_world.json in the same directory (legacy single_floor_world_output)
    """
    npy_path = Path(npy_path)
    grid = np.load(npy_path).astype(np.uint8)

    if meta_path is None:
        candidate = npy_path.with_name(npy_path.stem + "_meta.json")
        if candidate.exists():
            meta_path = candidate
        else:
            legacy = npy_path.parent / "floor_world.json"
            if legacy.exists():
                meta_path = legacy
            else:
                raise FileNotFoundError(
                    f"No metadata found for {npy_path}. Looked for "
                    f"{candidate.name} and floor_world.json."
                )

    meta = load_json(meta_path)

    # Two shapes we accept:
    #   (a) flat dict: {resolution, origin, shape}
    #   (b) legacy floor_world.json: metadata.occupancy_map.{resolution_m, origin_xy_m, shape_hw}
    if "resolution" in meta and "origin" in meta:
        resolution = float(meta["resolution"])
        origin = np.asarray(meta["origin"], dtype=np.float64)
    else:
        occ = meta["metadata"]["occupancy_map"]
        resolution = float(occ["resolution_m"])
        origin = np.asarray(occ["origin_xy_m"], dtype=np.float64)

    return GOcc(grid=grid, origin=origin, resolution=resolution)


def save_g_occ(
    npy_path: str | Path,
    meta_path: str | Path,
    g_occ: GOcc,
) -> None:
    Path(npy_path).parent.mkdir(parents=True, exist_ok=True)
    np.save(npy_path, g_occ.grid.astype(np.uint8))
    save_json(
        meta_path,
        {
            "resolution": float(g_occ.resolution),
            "origin": [float(v) for v in g_occ.origin],
            "shape": [int(v) for v in g_occ.grid.shape],
        },
    )


# ---------------------------------------------------------------------------
# G_dist
# ---------------------------------------------------------------------------

def load_g_dist(npz_path: str | Path) -> GDist:
    with np.load(npz_path) as data:
        return GDist(
            dist_m=data["dist_m"].astype(np.float32),
            origin=data["origin"].astype(np.float32),
            resolution=float(data["resolution"]),
        )


def save_g_dist(npz_path: str | Path, g_dist: GDist) -> None:
    Path(npz_path).parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        npz_path,
        dist_m=g_dist.dist_m.astype(np.float32),
        origin=g_dist.origin.astype(np.float32),
        resolution=np.float32(g_dist.resolution),
        shape=np.asarray(g_dist.dist_m.shape, dtype=np.int32),
    )


# ---------------------------------------------------------------------------
# L_map
# ---------------------------------------------------------------------------

def load_l_map(npz_path: str | Path) -> LMap:
    with np.load(npz_path) as data:
        return LMap(
            p1=data["p1"].astype(np.float32),
            p2=data["p2"].astype(np.float32),
            thickness=data["thickness"].astype(np.float32),
            wall_angle=data["wall_angle"].astype(np.float32),
            element_index=data["element_index"].astype(np.int32),
            length=data["length"].astype(np.float32),
        )


def save_l_map(npz_path: str | Path, l_map: LMap) -> None:
    Path(npz_path).parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        npz_path,
        p1=l_map.p1.astype(np.float32),
        p2=l_map.p2.astype(np.float32),
        thickness=l_map.thickness.astype(np.float32),
        wall_angle=l_map.wall_angle.astype(np.float32),
        element_index=l_map.element_index.astype(np.int32),
        length=l_map.length.astype(np.float32),
    )


# ---------------------------------------------------------------------------
# C_map
# ---------------------------------------------------------------------------

def load_c_map(npz_path: str | Path) -> CMap:
    with np.load(npz_path) as data:
        return CMap(
            xy=data["xy"].astype(np.float32),
            corner_type=data["corner_type"].astype(np.uint8),
            incident_walls_offsets=data["incident_walls_offsets"].astype(np.int32),
            incident_walls=data["incident_walls"].astype(np.int32),
            incident_angles=data["incident_angles"].astype(np.float32),
        )


def save_c_map(npz_path: str | Path, c_map: CMap) -> None:
    Path(npz_path).parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        npz_path,
        xy=c_map.xy.astype(np.float32),
        corner_type=c_map.corner_type.astype(np.uint8),
        incident_walls_offsets=c_map.incident_walls_offsets.astype(np.int32),
        incident_walls=c_map.incident_walls.astype(np.int32),
        incident_angles=c_map.incident_angles.astype(np.float32),
    )


# ---------------------------------------------------------------------------
# D_map
# ---------------------------------------------------------------------------

def load_d_map(npz_path: str | Path) -> DMap:
    with np.load(npz_path) as data:
        wall_angles = (
            data["wall_angles"].astype(np.float32)
            if "wall_angles" in data.files
            else np.zeros_like(data["side_lengths"], dtype=np.float32)
        )
        return DMap(
            triplet=data["triplet"].astype(np.int32),
            side_lengths=data["side_lengths"].astype(np.float32),
            wall_angles=wall_angles,
            perimeter=data["perimeter"].astype(np.float32),
            hash=data["hash"].astype(np.uint64),
        )


def save_d_map(npz_path: str | Path, d_map: DMap) -> None:
    Path(npz_path).parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        npz_path,
        triplet=d_map.triplet.astype(np.int32),
        side_lengths=d_map.side_lengths.astype(np.float32),
        wall_angles=d_map.wall_angles.astype(np.float32),
        perimeter=d_map.perimeter.astype(np.float32),
        hash=d_map.hash.astype(np.uint64),
    )


def csr_from_lists(items_per_row: list[list[int]]) -> tuple[np.ndarray, np.ndarray]:
    """Flatten a variable-length list-of-lists into (offsets, values) CSR arrays."""
    offsets = np.zeros(len(items_per_row) + 1, dtype=np.int32)
    for k, row in enumerate(items_per_row):
        offsets[k + 1] = offsets[k] + len(row)
    if offsets[-1] == 0:
        values = np.zeros(0, dtype=np.int32)
    else:
        values = np.fromiter(
            (v for row in items_per_row for v in row),
            dtype=np.int32,
            count=int(offsets[-1]),
        )
    return offsets, values


# ---------------------------------------------------------------------------
# M_sem (with legacy translation)
# ---------------------------------------------------------------------------

def load_m_sem(
    npz_path: str | Path,
    label_map_yaml: str | Path | None = None,
) -> dict[str, np.ndarray]:
    """Load M_sem.

    Returns dict with keys: xyz, normals, label, stability_id, element_index.

    Two supported on-disk formats:
      (a) v0.2 native: has 'label' field (string array)
      (b) legacy bim_point_cloud.npz: has 'class_id' (uint8); translated on the
          fly via label_map.yaml. IfcSlab is split by z (legacy npz has no
          PredefinedType info preserved, so z-split is the only option).
    """
    with np.load(npz_path) as data:
        xyz = data["xyz"].astype(np.float32)
        normals = data["normals"].astype(np.float32)
        element_index = data["element_index"].astype(np.int32)
        stability_id = data["stability_id"].astype(np.uint8)

        if "label" in data.files:
            label = data["label"].astype("<U16")
        else:
            if label_map_yaml is None:
                raise ValueError(
                    f"{npz_path} uses legacy class_id and label_map_yaml was "
                    f"not provided for translation."
                )
            class_id = data["class_id"].astype(np.int32)
            label = _translate_legacy_class_id(
                class_id=class_id,
                xyz=xyz,
                label_map_yaml=label_map_yaml,
            )

    return {
        "xyz": xyz,
        "normals": normals,
        "label": label,
        "stability_id": stability_id,
        "element_index": element_index,
    }


def save_m_sem(
    npz_path: str | Path,
    *,
    xyz: np.ndarray,
    normals: np.ndarray,
    label: np.ndarray,
    stability_id: np.ndarray,
    element_index: np.ndarray,
) -> None:
    """Save M_sem in the native v0.2 schema."""
    Path(npz_path).parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        npz_path,
        xyz=xyz.astype(np.float32),
        normals=normals.astype(np.float32),
        label=label.astype("<U16"),
        stability_id=stability_id.astype(np.uint8),
        element_index=element_index.astype(np.int32),
    )


def _translate_legacy_class_id(
    class_id: np.ndarray,
    xyz: np.ndarray,
    label_map_yaml: str | Path,
) -> np.ndarray:
    """Translate legacy uint8 class_id → string label using label_map.yaml.

    IfcSlab (class_id=4 by default) is split into floor/ceiling/slab_other
    using the by_z rule, since the legacy npz has no PredefinedType preserved.
    """
    cfg = load_yaml(label_map_yaml)
    id_to_type: dict[int, str] = {int(k): v for k, v in cfg["legacy_class_id_to_ifc_type"].items()}
    type_to_label: dict[str, str] = cfg["ifc_type_to_label"]

    slab_cfg = cfg["slab_split"]
    z_rules = slab_cfg["by_z"]
    floor_z_max = float(z_rules["floor_z_max"])
    ceiling_z_min = float(z_rules["ceiling_z_min"])

    label = np.empty(class_id.shape[0], dtype="<U16")
    for cid in np.unique(class_id):
        mask = class_id == cid
        ifc_type = id_to_type.get(int(cid))
        if ifc_type is None:
            label[mask] = "unknown"
            continue

        if ifc_type == "IfcSlab":
            z = xyz[mask, 2]
            sub = np.full(z.shape, "slab_other", dtype="<U16")
            sub[z < floor_z_max] = "floor"
            sub[z > ceiling_z_min] = "ceiling"
            label[mask] = sub
        else:
            label[mask] = type_to_label.get(ifc_type, "unknown")

    return label

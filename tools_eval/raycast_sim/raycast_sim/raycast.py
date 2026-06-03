"""Core point-cloud raycast simulation."""

from __future__ import annotations

import math
from typing import Mapping

import numpy as np

from .sensor_model import MID360, lidar_height_m, vertical_fov_limits_rad


def _rotation_minus_yaw(yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.array(
        [
            [c, s, 0.0],
            [-s, c, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float32,
    )


def _labels_for_points(m_sem_xyz: np.ndarray, selected_idx: np.ndarray) -> np.ndarray:
    labels = getattr(m_sem_xyz, "label", None)
    if labels is None:
        labels = getattr(m_sem_xyz, "labels", None)
    if labels is not None:
        labels = np.asarray(labels)
        if labels.shape[0] == m_sem_xyz.shape[0]:
            return labels[selected_idx].astype("<U16", copy=False)
    return np.full(selected_idx.shape[0], "unknown", dtype="<U16")


def _empty_scan() -> dict:
    return {
        "xyz": np.empty((0, 3), dtype=np.float32),
        "intensity": np.empty((0,), dtype=np.float32),
        "range": np.empty((0,), dtype=np.float32),
        "label": np.empty((0,), dtype="<U16"),
        "stamp_ns": 0,
    }


def _origin_embedded_in_surface(p_local: np.ndarray) -> bool:
    near_height = np.abs(p_local[:, 2]) <= 0.35
    near_xy = (p_local[:, 0] * p_local[:, 0] + p_local[:, 1] * p_local[:, 1]) <= 0.08 * 0.08
    return bool(np.any(near_height & near_xy))


def simulate_scan(
    pose: tuple[float, float, float],
    m_sem_xyz: np.ndarray,
    m_sem_normals: np.ndarray,
    sensor: dict = MID360,
    seed: int | None = None,
) -> dict:
    """Simulate one Mid-360 style scan from a map pose."""

    xyz_world = np.asarray(m_sem_xyz, dtype=np.float32)
    normals_world = np.asarray(m_sem_normals, dtype=np.float32)
    if xyz_world.size == 0 or normals_world.size == 0:
        return _empty_scan()
    if xyz_world.shape != normals_world.shape or xyz_world.ndim != 2 or xyz_world.shape[1] != 3:
        raise ValueError("m_sem_xyz and m_sem_normals must both have shape [N, 3]")

    x, y, yaw = pose
    origin = np.array([x, y, lidar_height_m(sensor)], dtype=np.float32)
    rot = _rotation_minus_yaw(float(yaw))

    p_local = (xyz_world - origin) @ rot.T
    if _origin_embedded_in_surface(p_local):
        return _empty_scan()

    normals_local = normals_world @ rot.T

    r = np.linalg.norm(p_local, axis=1)
    r_safe = np.clip(r, 1e-6, None)
    theta = np.arctan2(p_local[:, 1], p_local[:, 0])
    phi = np.arcsin(np.clip(p_local[:, 2] / r_safe, -1.0, 1.0))

    v_min, v_max = vertical_fov_limits_rad(sensor)
    mask = (
        (r >= float(sensor["min_range_m"]))
        & (r <= float(sensor["max_range_m"]))
        & (phi >= v_min)
        & (phi <= v_max)
    )

    if float(sensor["h_fov_deg"]) < 360.0:
        h_half = math.radians(float(sensor["h_fov_deg"])) * 0.5
        mask &= (theta >= -h_half) & (theta <= h_half)

    if not np.any(mask):
        return _empty_scan()

    ray_dir = p_local / r_safe[:, None]
    dot = np.einsum("ij,ij->i", normals_local, ray_dir)
    mask &= dot < -0.1

    if not np.any(mask):
        return _empty_scan()

    candidate_idx = np.flatnonzero(mask)
    theta_candidates = theta[candidate_idx]
    phi_candidates = phi[candidate_idx]
    r_candidates = r[candidate_idx]

    h_resolution = math.radians(float(sensor["h_resolution_deg"]))
    v_resolution = math.radians(float(sensor["v_resolution_deg"]))
    num_phi_bins = int(math.ceil(math.radians(float(sensor["v_fov_deg"])) / v_resolution))

    theta_bin = np.floor((theta_candidates + math.pi) / h_resolution).astype(np.int64)
    phi_bin = np.floor((phi_candidates - v_min) / v_resolution).astype(np.int64)
    phi_bin = np.clip(phi_bin, 0, num_phi_bins - 1)
    bin_key = theta_bin * num_phi_bins + phi_bin

    order = np.lexsort((r_candidates, bin_key))
    sorted_keys = bin_key[order]
    first_in_bin = np.empty(sorted_keys.shape[0], dtype=bool)
    first_in_bin[0] = True
    first_in_bin[1:] = sorted_keys[1:] != sorted_keys[:-1]
    selected_idx = candidate_idx[order[first_in_bin]]

    max_points = int(sensor.get("points_per_frame", 0))
    if max_points > 0 and selected_idx.shape[0] > max_points:
        keep_positions = np.linspace(
            0,
            selected_idx.shape[0] - 1,
            max_points,
            dtype=np.int64,
        )
        selected_idx = selected_idx[keep_positions]

    rng = np.random.default_rng(seed)
    selected_r = r[selected_idx]
    selected_local = p_local[selected_idx]
    sigma = float(sensor["range_noise_sigma_m"])
    if sigma > 0.0:
        r_noisy = selected_r + rng.normal(0.0, sigma, selected_r.shape[0]).astype(np.float32)
        r_noisy = np.clip(r_noisy, 1e-6, None)
        p_local_noisy = (r_noisy / np.clip(selected_r, 1e-6, None))[:, None] * selected_local
    else:
        r_noisy = selected_r.astype(np.float32, copy=True)
        p_local_noisy = selected_local.astype(np.float32, copy=True)

    dropout_rate = float(sensor["dropout_rate"])
    if dropout_rate > 0.0:
        keep_mask = rng.random(selected_idx.shape[0]) > dropout_rate
    else:
        keep_mask = np.ones(selected_idx.shape[0], dtype=bool)

    kept_idx = selected_idx[keep_mask]
    p_final = p_local_noisy[keep_mask].astype(np.float32, copy=False)
    r_final = r_noisy[keep_mask].astype(np.float32, copy=False)

    return {
        "xyz": p_final,
        "intensity": np.ones(p_final.shape[0], dtype=np.float32),
        "range": r_final,
        "label": _labels_for_points(m_sem_xyz, kept_idx),
        "stamp_ns": 0,
    }

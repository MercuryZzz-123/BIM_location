"""Mid-360 sensor defaults used by the raycast simulator."""

from __future__ import annotations

import math
from typing import Mapping

MID360 = {
    "h_fov_deg": 360.0,
    "v_fov_deg": 59.0,
    "v_fov_center_deg": 22.5,
    "h_resolution_deg": 0.2,
    "v_resolution_deg": 0.25,
    "max_range_m": 40.0,
    "min_range_m": 0.1,
    "frame_hz": 10.0,
    "points_per_frame": 24000,
    "range_noise_sigma_m": 0.03,
    "dropout_rate": 0.01,
}


def vertical_fov_limits_rad(sensor: Mapping[str, float] = MID360) -> tuple[float, float]:
    center = math.radians(float(sensor["v_fov_center_deg"]))
    half = math.radians(float(sensor["v_fov_deg"])) * 0.5
    return center - half, center + half


def lidar_height_m(sensor: Mapping[str, float] = MID360) -> float:
    return float(sensor.get("z_lidar_m", sensor.get("lidar_height_m", 0.45)))

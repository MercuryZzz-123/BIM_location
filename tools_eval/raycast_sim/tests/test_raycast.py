from pathlib import Path
import json

import numpy as np

from raycast_sim.raycast import simulate_scan
from raycast_sim.sensor_model import MID360


REPO_ROOT = Path(__file__).resolve().parents[3]


def _m_sem():
    return np.load(REPO_ROOT / "bim_offline/output/M_sem.npz")


def _first_room_pose(yaw=0.0):
    with open(REPO_ROOT / "bim_offline/output/R_map.json", "r", encoding="utf-8") as f:
        r_map = json.load(f)
    x, y = r_map["rooms"][0]["centroid"]
    return float(x), float(y), float(yaw)


def test_empty_pose_returns_some_points():
    m_sem = _m_sem()

    scan = simulate_scan(_first_room_pose(), m_sem["xyz"], m_sem["normals"], seed=1)

    assert scan["xyz"].shape[0] >= 1000


def test_pose_inside_wall_returns_empty():
    m_sem = _m_sem()
    xyz = m_sem["xyz"]
    labels = m_sem["label"]
    wall_idx = np.flatnonzero((labels == "wall") & (np.abs(xyz[:, 2] - 0.45) < 0.02))[0]
    pose = (float(xyz[wall_idx, 0]), float(xyz[wall_idx, 1]), 0.0)

    scan = simulate_scan(pose, xyz, m_sem["normals"], seed=2)

    assert scan["xyz"].shape[0] < 100


def test_two_close_poses_similar():
    m_sem = _m_sem()
    x, y, yaw = _first_room_pose()

    scan_a = simulate_scan((x, y, yaw), m_sem["xyz"], m_sem["normals"], seed=3)
    scan_b = simulate_scan((x + 0.01, y, yaw), m_sem["xyz"], m_sem["normals"], seed=3)

    mean_shift = np.linalg.norm(scan_a["xyz"].mean(axis=0) - scan_b["xyz"].mean(axis=0))
    assert mean_shift < 0.05


def test_yaw_pi_shifted_consistent():
    pts = []
    normals = []
    values = np.linspace(-4.0, 4.0, 17, dtype=np.float32)
    for v in values:
        pts.extend([[5.0, v, 1.0], [-5.0, v, 1.0], [v, 5.0, 1.0], [v, -5.0, 1.0]])
        normals.extend([[-1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]])
    xyz = np.asarray(pts, dtype=np.float32)
    normal_arr = np.asarray(normals, dtype=np.float32)
    sensor = {**MID360, "range_noise_sigma_m": 0.0, "dropout_rate": 0.0}

    scan_0 = simulate_scan((0.0, 0.0, 0.0), xyz, normal_arr, sensor=sensor, seed=4)["xyz"]
    scan_pi = simulate_scan((0.0, 0.0, np.pi), xyz, normal_arr, sensor=sensor, seed=4)["xyz"]
    scan_pi_rotated = scan_pi * np.array([-1.0, -1.0, 1.0], dtype=np.float32)

    def sorted_rows(arr):
        rounded = np.round(arr, 5)
        return rounded[np.lexsort((rounded[:, 2], rounded[:, 1], rounded[:, 0]))]

    np.testing.assert_allclose(sorted_rows(scan_0), sorted_rows(scan_pi_rotated), atol=1e-5)


def test_seed_reproducible():
    m_sem = _m_sem()

    scan_a = simulate_scan(_first_room_pose(), m_sem["xyz"], m_sem["normals"], seed=5)
    scan_b = simulate_scan(_first_room_pose(), m_sem["xyz"], m_sem["normals"], seed=5)

    assert np.array_equal(scan_a["xyz"], scan_b["xyz"])
    assert np.array_equal(scan_a["intensity"], scan_b["intensity"])
    assert np.array_equal(scan_a["range"], scan_b["range"])
    assert np.array_equal(scan_a["label"], scan_b["label"])

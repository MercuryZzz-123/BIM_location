import numpy as np

from raycast_sim.sensor_model import MID360
from raycast_sim.window import simulate_window


def test_window_5s_frame_count():
    xyz = np.array([[1.0, 0.0, 0.45]], dtype=np.float32)
    normals = np.array([[-1.0, 0.0, 0.0]], dtype=np.float32)

    scans = simulate_window((0.0, 0.0, 0.0), 5.0, xyz, normals, sensor=MID360, seed=1)

    assert len(scans) == 50


def test_window_stamps_monotonic():
    xyz = np.array([[1.0, 0.0, 0.45]], dtype=np.float32)
    normals = np.array([[-1.0, 0.0, 0.0]], dtype=np.float32)

    scans = simulate_window((0.0, 0.0, 0.0), 1.0, xyz, normals, sensor=MID360, seed=1)
    stamps = [scan["stamp_ns"] for scan in scans]

    assert all(a < b for a, b in zip(stamps, stamps[1:]))

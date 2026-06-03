from __future__ import annotations

from pathlib import Path
import argparse
import sys

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from raycast_sim.raycast import simulate_scan
from raycast_sim.sensor_model import MID360
from raycast_sim.viz import render_scan_overlay


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--pose", nargs=3, type=float, required=True, metavar=("X", "Y", "YAW"))
    parser.add_argument("--m-sem", "--m_sem", default="bim_offline/output/M_sem.npz")
    parser.add_argument("--output", required=True)
    parser.add_argument("--seed", type=int, default=209)
    args = parser.parse_args()

    m_sem = np.load(args.m_sem)
    pose = (args.pose[0], args.pose[1], args.pose[2])
    scan = simulate_scan(pose, m_sem["xyz"], m_sem["normals"], sensor=MID360, seed=args.seed)
    output = render_scan_overlay(m_sem["xyz"], scan["xyz"], pose, args.output, sensor=MID360)
    print(f"pose: {pose}")
    print(f"points: {scan['xyz'].shape[0]}")
    print(f"png: {output}")


if __name__ == "__main__":
    main()

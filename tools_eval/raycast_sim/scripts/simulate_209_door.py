from __future__ import annotations

from pathlib import Path
import argparse
import json
import math
import shutil
import sys

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from raycast_sim.rosbag_writer import write_rosbag
from raycast_sim.sensor_model import MID360
from raycast_sim.window import simulate_window


REPO_ROOT = Path(__file__).resolve().parents[3]


def _room_id(room: dict) -> int:
    return int(room["id"])


def _room_matches_209(room: dict) -> bool:
    for key in ("id", "name", "room_id", "label"):
        if key in room and "209" in str(room[key]):
            return True
    return False


def _select_room(r_map: dict, requested_room_id: int | None) -> tuple[dict, bool]:
    rooms = r_map["rooms"]
    if requested_room_id is not None:
        for room in rooms:
            if _room_id(room) == requested_room_id:
                return room, False
        raise ValueError(f"room id not found: {requested_room_id}")

    for room in rooms:
        if _room_matches_209(room):
            return room, True
    return rooms[0], False


def _select_door(r_map: dict, room: dict) -> dict | None:
    room_id = _room_id(room)
    doors = [door for door in r_map.get("doors", []) if room_id in door.get("connects", [])]
    if not doors:
        return None

    rooms_by_id = {_room_id(item): item for item in r_map["rooms"]}
    room_centroid = np.asarray(room["centroid"], dtype=np.float32)
    room_areas = {room_id_: float(item.get("area_m2", 0.0)) for room_id_, item in rooms_by_id.items()}

    def score(door: dict) -> tuple[int, float, float]:
        connects = door.get("connects", [])
        other_ids = [int(item) for item in connects if int(item) != room_id and int(item) in rooms_by_id]
        has_other = 0 if other_ids else 1
        other_area = -max((room_areas[item] for item in other_ids), default=0.0)
        door_xy = np.asarray(door["xy"], dtype=np.float32)
        distance = float(np.linalg.norm(door_xy - room_centroid))
        return has_other, other_area, distance

    return sorted(doors, key=score)[0]


def _fallback_normal_from_polygon(room: dict) -> np.ndarray:
    polygon = np.asarray(room["polygon_xy"], dtype=np.float32)
    centroid = np.asarray(room["centroid"], dtype=np.float32)
    edge_mid = (polygon + np.roll(polygon, -1, axis=0)) * 0.5
    edge_vec = np.roll(polygon, -1, axis=0) - polygon
    normals = np.column_stack([edge_vec[:, 1], -edge_vec[:, 0]])
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-6
    normals = normals[valid] / lengths[valid, None]
    edge_mid = edge_mid[valid]
    outward = normals[np.argmax(np.linalg.norm(edge_mid - centroid, axis=1))]
    return outward.astype(np.float32)


def _door_pose(r_map: dict, room: dict) -> tuple[tuple[float, float, float], int | None]:
    centroid = np.asarray(room["centroid"], dtype=np.float32)
    door = _select_door(r_map, room)
    if door is None:
        normal = _fallback_normal_from_polygon(room)
        door_id = None
        base = centroid
    else:
        door_xy = np.asarray(door["xy"], dtype=np.float32)
        normal = door_xy - centroid
        door_id = int(door["id"])
        base = door_xy

    norm = float(np.linalg.norm(normal))
    if norm < 1e-6:
        normal = _fallback_normal_from_polygon(room)
        norm = float(np.linalg.norm(normal))
    normal = normal / norm
    position = base + normal * 1.5
    yaw = math.atan2(float(centroid[1] - position[1]), float(centroid[0] - position[0]))
    return (float(position[0]), float(position[1]), float(yaw)), door_id


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--room-id", type=int, default=None)
    parser.add_argument("--r-map", default=str(REPO_ROOT / "bim_offline/output/R_map.json"))
    parser.add_argument("--m-sem", default=str(REPO_ROOT / "bim_offline/output/M_sem.npz"))
    parser.add_argument(
        "--output",
        default=str(REPO_ROOT / "tools_eval/raycast_sim/output/209_door_static.bag"),
    )
    parser.add_argument("--duration-s", type=float, default=5.0)
    parser.add_argument("--seed", type=int, default=209)
    args = parser.parse_args()

    with open(args.r_map, "r", encoding="utf-8") as f:
        r_map = json.load(f)

    room, matched_209 = _select_room(r_map, args.room_id)
    pose, door_id = _door_pose(r_map, room)
    m_sem = np.load(args.m_sem)
    scans = simulate_window(
        pose,
        args.duration_s,
        m_sem["xyz"],
        m_sem["normals"],
        sensor=MID360,
        seed=args.seed,
    )

    output = Path(args.output)
    if output.exists():
        shutil.rmtree(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    write_rosbag(scans, str(output), topic_name="/livox/lidar", frame_id="livox_frame")

    print(f"matched_209: {matched_209}")
    print(f"room_id: {_room_id(room)}")
    print(f"door_id: {door_id}")
    print(f"pose: {pose}")
    print(f"frames: {len(scans)}")
    print(f"points_first_frame: {scans[0]['xyz'].shape[0] if scans else 0}")
    print(f"rosbag: {output}")


if __name__ == "__main__":
    main()

"""ROS2 bag writer for simulated Livox point clouds."""

from __future__ import annotations

from pathlib import Path

import numpy as np


def _pointcloud2_data(scan: dict) -> np.ndarray:
    xyz = np.asarray(scan["xyz"], dtype=np.float32)
    intensity = np.asarray(scan["intensity"], dtype=np.float32)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError("scan['xyz'] must have shape [N, 3]")
    if intensity.shape[0] != xyz.shape[0]:
        raise ValueError("scan['intensity'] length must match scan['xyz']")

    points = np.empty((xyz.shape[0], 4), dtype="<f4")
    points[:, :3] = xyz
    points[:, 3] = intensity
    return points.view(np.uint8).reshape(-1).copy()


def write_rosbag(
    scans: list[dict],
    output_path: str,
    topic_name: str = "/livox/lidar",
    frame_id: str = "livox_frame",
):
    """Write simulated scans as sensor_msgs/msg/PointCloud2 messages."""

    from rosbags.rosbag2 import StoragePlugin, Writer
    from rosbags.typesys import Stores, get_typestore

    path = Path(output_path)
    if path.exists():
        raise FileExistsError(f"rosbag output path already exists: {path}")

    typestore = get_typestore(Stores.ROS2_HUMBLE)
    Time = typestore.types["builtin_interfaces/msg/Time"]
    Header = typestore.types["std_msgs/msg/Header"]
    PointCloud2 = typestore.types["sensor_msgs/msg/PointCloud2"]
    PointField = typestore.types["sensor_msgs/msg/PointField"]

    fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    ]

    with Writer(path, version=8, storage_plugin=StoragePlugin.SQLITE3) as writer:
        connection = writer.add_connection(
            topic_name,
            "sensor_msgs/msg/PointCloud2",
            typestore=typestore,
        )
        for scan in scans:
            stamp_ns = int(scan["stamp_ns"])
            sec = stamp_ns // 1_000_000_000
            nanosec = stamp_ns % 1_000_000_000
            data = _pointcloud2_data(scan)
            width = int(np.asarray(scan["xyz"]).shape[0])
            msg = PointCloud2(
                header=Header(stamp=Time(sec=sec, nanosec=nanosec), frame_id=frame_id),
                height=1,
                width=width,
                fields=fields,
                is_bigendian=False,
                point_step=16,
                row_step=16 * width,
                data=data,
                is_dense=True,
            )
            writer.write(
                connection,
                stamp_ns,
                typestore.serialize_cdr(msg, "sensor_msgs/msg/PointCloud2"),
            )

# 真实 rosbag 录制 SOP

**目的**:为 Phase 3 / M3 后续验收录制 209 房间真实 LiDAR 数据
**前置**:Mid-360 已上电,ROS2 LiDAR 驱动已起,机器人在 F2 楼层

---

## 1. 必录 topic

```bash
ros2 bag record -o 209_door_static \
  /livox/lidar \
  /livox/imu \
  /tf_static
```

- `/livox/lidar` —— 必须是 `sensor_msgs/msg/PointCloud2`(**不是** livox `CustomMsg`)
- `/livox/imu` —— `sensor_msgs/msg/Imu`,spec 模式 B 以后用
- `/tf_static` —— livox→base_link 等静态外参,M3 用

---

## 2. 录制前 3 条检查命令

```bash
ros2 topic info /livox/lidar     # 类型必须 sensor_msgs/msg/PointCloud2
ros2 topic info /livox/imu       # 类型必须 sensor_msgs/msg/Imu
ros2 topic hz /livox/lidar       # 频率 ≈ 10 Hz
```

若 `/livox/lidar` 类型是 `livox_ros_driver/CustomMsg`,**先去驱动 launch 改 `xfer_format`/`data_type` 输出 PointCloud2**,不要硬录 CustomMsg(下游 bim_scan_features 不认)。

---

## 3. 小车运动规划

参照 memory `raycast-sim-spec` 测试 pose `(22.325, 6.691, 1.732 rad)` —— **209 房间南侧靠墙,朝北面向房间内部**。

| 步骤 | 动作 |
|---|---|
| 1 | 小车开进 209,停到**南侧靠门口**位置,**背对门、车头朝北**(对着房间内部) |
| 2 | **关门**(让门作为静态边界) |
| 3 | 启 `ros2 bag record`,**人离开 LiDAR 视野** |
| 4 | 小车完全静止 **8~10 秒**,全程不动 |
| 5 | `Ctrl-C` 停止录制 |

### 不能犯的错
1. **不能动** —— spec 当前是模式 A 静止积累,微动会让累积帧错位
2. **人不能在视野里** —— Mid-360 是 360° 视野,人体即动态干扰
3. **门要关严** —— 半开门会泄出走廊远墙
4. **车头朝向**:朝**最多墙角的方向**,不要朝门或大窗

---

## 4. 录后验证

```bash
ros2 bag info 209_door_static
```

预期关键字段:
- Duration: ~8~10 s
- `/livox/lidar`:Type `sensor_msgs/msg/PointCloud2`,Count ~80~100,~10 Hz
- `/livox/imu`:Type `sensor_msgs/msg/Imu`,Count ~1600~2000,~200 Hz

**任一项不对就重录**,在错的数据上调参更费时间。

---

## 5. 录完之后

把 bag 目录路径告诉主 session,会:
1. 把 `src/bim_bringup/config/scan_features.yaml` 切回 spec 默认 profile
   (`min_points_per_cell=3` / `merge_angle_deg=5` / `merge_dist_m=0.10` / `corner_merge_eps_m=0.05`)
2. 用真实 bag 重跑 `bim_scan_features`,核对 distinct corner ≥ 6 且无大量伪交点
3. 通过 → commit Phase 3 + 更新 memory

---

## 6. 相关文档

- M3 设计 agent 派遣 —— `docs/m3_dispatch.md`
- Phase 3 当前状态 —— `docs/m2_phase3_status.md`
- M2 spec —— `docs/m2_scan_features.md`

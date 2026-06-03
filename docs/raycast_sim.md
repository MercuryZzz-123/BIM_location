# raycast_sim — Mid-360 LiDAR 仿真器规格说明

**模块路径**：`tools_eval/raycast_sim/`
**目的**：在没有真实 rosbag 时，给定 `(x, y, yaw)` 真值位姿，生成一帧 Mid-360 风格的点云，喂给 M2 各节点做端到端测试。
**面向对象**：实现 agent。本文档是 self-contained 的实现规格——所有接口、参数、验证方法都已明确，**无需再回问需求**。

---

## 1. 模块用途

M2 的 4 个节点（scan_features / pose_hough / verifier / init_node）在真实 rosbag 到位前**无法测试**。本仿真器提供两种输出：

1. **Python 函数**：直接返回 numpy 点云 → M2 算法的 Python 单元测试用
2. **ROS2 bag**：写成 rosbag2 文件 → C++ pipeline 端到端冒烟测试用

仿真基于 M1 已产出的 `M_sem.npz`（296734 点 + 法向量 + 标签）。

---

## 2. 模块布局

```
tools_eval/raycast_sim/
├── raycast_sim/              # Python 包(注意:tool 根**不要**放 __init__.py,否则与同名子包冲突,pytest 自动发现会失败)
│   ├── __init__.py
│   ├── sensor_model.py       # Mid-360 规格常量 + 噪声参数
│   ├── raycast.py            # 核心 simulate_scan() 算法
│   ├── window.py             # simulate_window() 多帧累积
│   ├── rosbag_writer.py      # 写 ROS2 bag
│   └── viz.py                # 可视化叠加（debug 用）
├── scripts/
│   ├── simulate_209_door.py  # 端到端示例：209 门口 5s 静止
│   └── viz_scan.py           # 单帧仿真 + 立即可视化（验证脚本）
├── tests/
│   ├── test_raycast.py       # 单元测试
│   └── test_window.py
├── configs/
│   └── sensor.yaml           # Mid-360 默认参数
└── README.md                 # 简短使用说明
```

依赖：`numpy`, `scipy`, `open3d`, `rosbags`（纯 Python，不需要 ROS2 编译）。
不依赖 `rclpy` / `roscpp`。

---

## 3. 传感器模型（Mid-360 默认值）

写在 `sensor_model.py`：

```python
MID360 = {
    "h_fov_deg": 360.0,        # 水平视场 360°
    "v_fov_deg": 59.0,         # 垂直视场 ≈ -7° ~ +52°
    "v_fov_center_deg": 22.5,  # V 视场中心（不对称）
    "h_resolution_deg": 0.2,   # 水平角分辨率（等效采样）
    "v_resolution_deg": 0.25,  # 垂直角分辨率
    "max_range_m": 40.0,
    "min_range_m": 0.1,
    "frame_hz": 10.0,
    "points_per_frame": 24000, # 期望点数（≤，遮挡会更少）
    "range_noise_sigma_m": 0.03,   # 测距噪声 σ
    "dropout_rate": 0.01,          # 1% 随机丢点
}
```

**注**：Mid-360 真实扫描模式是非重复（Lissajous-like），但本仿真**不复现**该模式，用等角度采样替代。理由：测试 M2 算法不需要扫描模式真实性，只需要点云密度和遮挡正确。

---

## 4. 核心接口

### 4.1 `simulate_scan()` — 单帧仿真

```python
def simulate_scan(
    pose: tuple[float, float, float],     # (x, y, yaw)，map_bim 系，yaw 弧度
    m_sem_xyz: np.ndarray,                # [N, 3] float32, M_sem 点云
    m_sem_normals: np.ndarray,            # [N, 3] float32, 朝向室内
    sensor: dict = MID360,
    seed: int | None = None,
) -> dict:
    """
    Returns:
      {
        "xyz": np.ndarray,           # [M, 3] float32, livox_frame 系
        "intensity": np.ndarray,     # [M] float32, 占位（全 1.0 即可）
        "range": np.ndarray,         # [M] float32, 沿 ray 的距离
        "label": np.ndarray,         # [M] '<U16', 从 M_sem.label 继承（debug 用）
        "stamp_ns": int,             # 时间戳（纳秒），调用方设
      }
    """
```

### 4.2 算法（写在 `raycast.py`）

**核心思路:把 M_sem 整体投影到以 (x, y, yaw) 为原点的球面坐标，按角度网格做最近点剔除（自然产生遮挡）**。

```
1. 把 M_sem 点云从 map_bim 变到 livox_frame:
     p_local = R(-yaw) · (p_map - [x, y, z_lidar])
   其中 z_lidar 是 LiDAR 安装高度（默认 0.45m，可配置）

2. 计算每个点的球坐标 (r, theta, phi):
     r = ||p_local||
     theta = atan2(p_local.y, p_local.x)        # 水平角，∈ [-π, π)
     phi = asin(p_local.z / r)                  # 垂直角

3. FOV 过滤:
     mask_fov = (r >= min_range)
              & (r <= max_range)
              & (phi >= v_fov_min) & (phi <= v_fov_max)
              # h_fov_deg == 360 时不限制 theta

4. 朝向过滤（背面剔除）:
     ray_dir = p_local / r
     dot = (R(-yaw) · n_world) · ray_dir       # n 已在 map_bim 系下,需变到 livox_frame
     mask_facing = dot < -0.1                   # 法向应与 ray 反向（撞到正面）

5. 角度栅格化 + 遮挡剔除:
     theta_bin = floor((theta + π) / h_resolution_rad)
     phi_bin = floor((phi - v_fov_min) / v_resolution_rad)
     bin_key = theta_bin * num_phi_bins + phi_bin
     对每个 bin_key,只保留 r 最小的那个点
     向量化实现:np.lexsort 排序后 unique 取第一个

6. 噪声:
     r_noisy = r + np.random.randn(M) * range_noise_sigma_m
     p_local_noisy = (r_noisy / r)[:, None] * p_local

7. Dropout:
     keep_mask = np.random.rand(M) > dropout_rate
     p_final = p_local_noisy[keep_mask]
```

复杂度：单帧 ~50ms（296k 点向量化处理）。

### 4.3 `simulate_window()` — 多帧累积

```python
def simulate_window(
    pose: tuple[float, float, float],     # 静止位姿
    duration_s: float,                    # 累积时长，默认 5.0
    m_sem_xyz, m_sem_normals,
    sensor: dict = MID360,
    seed: int | None = None,
) -> list[dict]:
    """
    返回 [num_frames] 个单帧 dict;每帧 stamp_ns 递增 (1/frame_hz) 秒。
    模式 A（静止）下,各帧 pose 都一样,只差噪声;不做 motion compensation。
    """
```

### 4.4 `write_rosbag()` — 输出 rosbag2

```python
def write_rosbag(
    scans: list[dict],
    output_path: str,                     # *.bag 目录（rosbag2 是目录格式）
    topic_name: str = "/livox/lidar",
    frame_id: str = "livox_frame",
):
    """
    用 rosbags 库写 ROS2 bag(MCAP 或 SQLite3 格式都可,默认 SQLite3)。
    每个 scan 写一条 sensor_msgs/msg/PointCloud2 消息。
    PointCloud2 字段:x, y, z (float32), intensity (float32)。
    """
```

---

## 5. 默认测试位姿:209 门口

`scripts/simulate_209_door.py` 应该：

1. 读 `bim_offline/output/R_map.json`，找出 room 名/id 含 "209" 的房间(或最接近的)
2. 从该房间的 polygon 算 centroid，**取走廊侧的门外位置**(centroid + 房间外法向 × 1.5m)
3. yaw 朝向 209 门(从门外位置指向 centroid)
4. 调用 `simulate_window(pose, duration_s=5.0)`
5. 调 `write_rosbag()` 输出到 `tools_eval/raycast_sim/output/209_door_static.bag/`

注:如果 R_map 中 room id/name 不含 "209" 字样,**让脚本接受 `--room-id <int>` 参数**,默认值用 `R_map.rooms[0].id`,用户可指定。

---

## 6. 单元测试

`tests/test_raycast.py` 至少包含：

| 测试 | 验证什么 | 期望 |
|---|---|---|
| `test_empty_pose_returns_some_points` | 在 R_map.rooms[0] centroid 跑一帧 | M ≥ 1000 点 |
| `test_pose_inside_wall_returns_empty` | 在 G_occ occupied cell 处跑(墙体内部) | M < 100 点(只可能扫到自身周围近距噪声) |
| `test_two_close_poses_similar` | (x,y,yaw) 和 (x+0.01, y, yaw) 跑 | 点云均值偏移 < 0.05m |
| `test_yaw_pi_shifted_consistent` | yaw=0 vs yaw=π,前者点应等于后者点绕 z 转 180° | 验证 yaw 符号正确 |
| `test_seed_reproducible` | 同 seed 跑两次 | 完全一致 |

`tests/test_window.py`：

| 测试 | 期望 |
|---|---|
| `test_window_5s_frame_count` | duration=5.0, hz=10 → 50 frame |
| `test_window_stamps_monotonic` | stamp_ns 严格递增 |

---

## 7. 可视化(debug 用)

`scripts/viz_scan.py`(命令行)：

```bash
python -m raycast_sim.scripts.viz_scan \
    --pose 12.3 8.4 1.57 \
    --m_sem bim_offline/output/M_sem.npz \
    --output /tmp/scan_check.png
```

效果：用 open3d 或 matplotlib 在同一张 2D 图上叠加：
- M_sem 全部点(灰色 alpha=0.1)
- 该位姿下的仿真 scan(红色)
- LiDAR 原点(蓝色 ×)+ yaw 方向箭头

人眼检查：红色点应该**只覆盖** LiDAR 视野范围内的墙面,**不应**穿透墙到墙后面去。

---

## 8. 实现注意事项

| 项 | 注意 |
|---|---|
| 法向变换 | M_sem 法向在 map_bim 系,变到 livox_frame 只乘 R 不平移 |
| 球坐标 r=0 | 加 `np.clip(r, 1e-6, None)` 防除零 |
| 角度环绕 | h_fov=360° 时 theta_bin 不需要环绕处理(全圆都收) |
| dropout 在最后 | 先做遮挡剔除再 dropout,否则被 dropout 的近点会让远点穿透 |
| stamp_ns | 用 `int(time.time() * 1e9)` 起点 + 帧间隔,**不要**让 `simulate_scan` 自己生成,由 `simulate_window` 编号 |
| PointCloud2 字段顺序 | x, y, z, intensity (float32, 总 16 bytes/point) —— Mid-360 实际格式 |

---

## 9. 验收标准

实现完成后应满足：

1. **所有单元测试通过**(pytest)
2. **`scripts/simulate_209_door.py` 跑通**,产生一个非空的 rosbag2 目录
3. **`scripts/viz_scan.py`** 输出的 PNG 肉眼检查无穿墙
4. **性能**:单帧 < 200ms(M_sem 296k 点),5s window 全程 < 5s 时钟时间
5. **rosbag 可被 `ros2 bag info` 读取**,显示 50 条 `/livox/lidar` 消息

---

## 10. 不在本仿真器范围

- Mid-360 真实非重复扫描模式(等角度采样近似足够)
- IMU 仿真(M2 不需要)
- 多个 LiDAR 仿真
- 运动模糊 / motion compensation 仿真(模式 A 静止,不需要)
- 动态物体仿真(L0 不做)

---

## 11. 与上下游的对齐项

| 项 | 来源 | 说明 |
|---|---|---|
| M_sem 字段 | `bim_offline/output/M_sem.npz`,见 `INTERFACES.md §1` | xyz / normals / label / stability_id |
| R_map polygon | `bim_offline/output/R_map.json`,见 `INTERFACES.md §3` | 209 门口位姿推算用 |
| PointCloud2 topic | `/livox/lidar`,frame_id = `livox_frame` | 必须和 `bim_scan_features` 订阅一致 |
| 时间戳来源 | 仿真时手设,M2 流程不依赖绝对时间 | — |

---

## 12. 接手提示(给实现 agent)

- 先实现 `simulate_scan()` 内核 + 单元测试
- 通过后做 `simulate_window()` + `write_rosbag()`
- 最后做 `scripts/` + `viz_scan.py`,跑通 209 门口端到端
- 全程不需要装 ROS2,纯 Python 即可完成
- 不要为了"扫描模式真实性"过度工程化—第一版能用就行

# M2 基础设施：bim_msgs + bim_map_server + TF tree

**范围**：所有 M2 节点共享的"管道"——自定义消息类型、M1 产物的静态分发、坐标系骨架。
**对应文档**：与 `docs/m2_init_node.md` 配套；不包含算法细节。

---

## 1. bim_msgs（自定义消息包）

### 1.1 包结构

```
src/bim_msgs/
├── CMakeLists.txt
├── package.xml
└── msg/
    ├── ScanFeatures2D.msg
    ├── Pose2DHypothesis.msg
    ├── CandidateList.msg
    ├── LocalizationStatus.msg
    └── StateInfo.msg
```

### 1.2 msg 定义

#### `ScanFeatures2D.msg`

```
std_msgs/Header header        # frame_id = "livox_frame"

# Wall lines (L_lidar)
geometry_msgs/Point[] wall_p1   # p1.z 强制为 0
geometry_msgs/Point[] wall_p2
float32[] wall_angle            # [0, π)
float32[] wall_length

# Corners (C_lidar)
geometry_msgs/Point[] corner_xy
uint8[] corner_type             # 简化版统一为 2 = corner
int32[] incident_walls_offsets  # CSR 偏移，长度 = num_corners + 1
int32[] incident_walls          # CSR 内容，长度 = K
float32[] incident_angles       # 同上

# Window quality
uint32 num_frames
uint32 num_points
uint32 num_wall_points
uint32 num_lines
uint32 num_corners
```

#### `Pose2DHypothesis.msg`

```
float64 x
float64 y
float64 yaw                      # [-π, π)
float32 hough_score              # = total_weight
uint32 support_count             # unique scan triangles
float32 support_coverage         # centroid bbox 对角线长度 (m)
int32 bin_ix
int32 bin_iy
int32 bin_iyaw
```

#### `CandidateList.msg`

```
std_msgs/Header header           # frame_id = "map_bim"
Pose2DHypothesis[] candidates    # 长度 ≤ K（默认 K=10）
```

#### `LocalizationStatus.msg`

```
std_msgs/Header header

# 状态枚举（uint8 常量，ROS2 msg 没原生 enum）
uint8 STATUS_SUCCESS = 1
uint8 STATUS_AMBIGUOUS = 2
uint8 STATUS_FAILURE = 3
uint8 status

string failure_reason            # 见 m2_verifier.md §4.5

geometry_msgs/PoseWithCovariance best_pose  # T_refined (ICP 后)
float32 confidence               # = S_best
uint32 num_candidates_passed     # 通过硬门关的数量

# 可选：每个候选的全部 metric（调试用）
# 第一版可以先空着，TODO 字段或单独 debug topic
```

#### `StateInfo.msg`

```
std_msgs/Header header

# 通用状态字段（M2 与 M3 共用此 msg）
uint8 STATE_IDLE = 0
uint8 STATE_ACCUMULATING = 1
uint8 STATE_DONE = 2
uint8 STATE_FAILED = 3
uint8 STATE_WAITING_INIT = 10
uint8 STATE_TRACKING = 11
uint8 STATE_LOST = 12
uint8 state

builtin_interfaces/Duration uptime
builtin_interfaces/Time last_transition_time
string current_state_name        # 字符串形式，方便 RViz overlay 看
float32 tracking_confidence      # M3 用；M2 阶段填 0
```

### 1.3 服务（Service）

#### `ScanFeaturesControl.srv`

```
# Request
uint8 ACTION_START = 1
uint8 ACTION_STOP = 2
uint8 ACTION_RESET = 3
uint8 action
---
# Response
bool success
string message
```

---

## 2. bim_map_server（静态分发节点）

### 2.1 模块目的

启动时一次性加载 M1 产物，**只为 RViz 可视化**而存在；算法节点直接从 `bim_data_dir` 读文件，**不通过 topic 拿数据**。

### 2.2 启动参数

```yaml
# src/bim_bringup/config/map_server.yaml
bim_data_dir: /home/zyj/bim_ws/bim_offline/output
publish_M_sem: true
M_sem_downsample_voxel: 0.10     # 50 万点降采样到 ~5 万,避免 RViz 卡
publish_G_occ: true
publish_G_dist: true
publish_L_map: true
publish_C_map: true
heartbeat_rate_hz: 1.0
```

### 2.3 发布的 latched topic

| Topic | Type | 来源文件 | 说明 |
|---|---|---|---|
| `/bim/M_sem` | sensor_msgs/PointCloud2 | `M_sem.npz` | XYZ + label(rgb) + stability_id；启动时降采样 |
| `/bim/G_occ` | nav_msgs/OccupancyGrid | `G_occ.npy` + meta | 直接转 0/100/-1 三态 |
| `/bim/G_dist` | nav_msgs/OccupancyGrid | `G_dist.npz` | 距离量化到 0-100（uint8） |
| `/bim/L_map` | visualization_msgs/MarkerArray | `L_map.npz` | LINE_LIST，每段 (p1, p2) |
| `/bim/C_map` | visualization_msgs/MarkerArray | `C_map.npz` | SPHERE 标记 |

全部 QoS = `transient_local` (latched)，订阅端晚启动也能收到。

### 2.4 算法节点的读取约定

| 节点 | 读什么 | 通过什么 |
|---|---|---|
| `bim_scan_features` | 无（不依赖 BIM 产物） | — |
| `bim_pose_hough` | `D_map.npz` + `D_map_index.json` + `L_map.npz` + `G_occ.npy` + meta | 启动时直接读 `bim_data_dir/*.npz` |
| `bim_verifier` | `G_occ.npy` + `G_dist.npz` + `L_map.npz` + `R_map.json` | 同上 |
| `bim_init_node` | 无 | — |

C++ 端用 `cnpy` 读 `.npz`、`nlohmann::json` 读 `.json`。每个节点 launch 文件统一传 `bim_data_dir` 参数。

---

## 3. TF tree

### 3.1 第一版（无 odom）

```
   map_bim                                        ← 全局 BIM 坐标系，z 朝上
       │
       │ M3 (bim_tracking_node) 在 TRACKING 期间以 10Hz 广播
       │ WAITING_INIT / LOST 期间不广播
       ▼
   base_link                                      ← 机器人本体
       │
       │ static，由 URDF 或 static_transform_publisher 提供
       │ （LiDAR 在 base_link 上的安装外参，需要标定）
       ▼
   livox_frame                                    ← Mid-360 自带系
```

**TF 广播责任划分**：

| frame 关系 | 谁发 | 频率 | 何时发 |
|---|---|---|---|
| `map_bim → base_link` | M3 (`bim_tracking_node`) | 10Hz | TRACKING 期间 |
| `base_link → livox_frame` | URDF / `static_transform_publisher` | 一次性 | 启动后永驻 |

**M2 完全不发 TF**：
- `bim_init_node` 在 DONE 时只发 `/bim/init_pose`，不广播 TF
- 道理：M2 输出是单点位姿，但 base_link 是动的，单帧 TF 几秒后就失效

### 3.2 未来（引入 odom）

```
   map_bim ─(10Hz, M3)─→ odom ─(10~50Hz, wheel_odom_node)─→ base_link → livox_frame
                          ↑
              map_bim→odom 在 M2 SUCCESS 时初始化（identity），
              之后 M3 ICP 慢慢校正它
```

第一版不引入。

### 3.3 LiDAR 外参的获取

| 来源 | 优先级 |
|---|---|
| URDF 文件（机器人模型） | 优先（生产环境必须有 URDF） |
| `static_transform_publisher` 硬编码 | 第一版 demo 临时用 |
| 在线手眼标定 | 不在本工程范围 |

第一版 launch 文件里加一行：

```bash
ros2 run tf2_ros static_transform_publisher \
    0.10 0.0 0.45 0 0 0 base_link livox_frame
```

（数值是占位，需要实测）

---

## 4. Topic 总线全图

```
[Input]
   /livox/lidar                  sensor_msgs/PointCloud2          (10Hz)
   /livox/imu                    sensor_msgs/Imu                  (200Hz, 可选)
   /bim/start_init               std_msgs/Empty                   (手动)

[Map server, latched]
   /bim/M_sem                    sensor_msgs/PointCloud2
   /bim/G_occ                    nav_msgs/OccupancyGrid
   /bim/G_dist                   nav_msgs/OccupancyGrid
   /bim/L_map                    visualization_msgs/MarkerArray
   /bim/C_map                    visualization_msgs/MarkerArray

[M2 内部链]
   /bim/scan_features            bim_msgs/ScanFeatures2D          (累积完毕一次)
   /bim/init_candidates          bim_msgs/CandidateList           (随 verify 周期)
   /bim/localization_status      bim_msgs/LocalizationStatus      (随 verify 周期)

[M2 输出, latched]
   /bim/init_pose                geometry_msgs/PoseWithCovarianceStamped
   /bim/init_done                std_msgs/Empty
   /bim/init_failed              std_msgs/Empty
   /bim/m2_state                 bim_msgs/StateInfo               (1Hz)

[M2 服务]
   /bim/scan_features/control    bim_msgs/ScanFeaturesControl     (init_node → scan_features)

[M3 输出, 未来]
   /bim/pose                     geometry_msgs/PoseStamped        (10Hz, TRACKING)
   /bim/m3_state                 bim_msgs/StateInfo               (1Hz)
   TF: map_bim → base_link                                        (10Hz, TRACKING)
   /bim/request_reinit           std_msgs/Empty                   (可选)

[Static TF]
   base_link → livox_frame       (URDF / static_transform_publisher)
```

---

## 5. 设计决策记录

| 决策 | 选择 | 替代方案（已放弃） |
|---|---|---|
| M1 产物分发 | 算法节点直接读文件；map_server 只服务 RViz | 全 topic 化：序列化开销大、字段表达受限 |
| msg 状态枚举 | uint8 常量 | string：易拼错 / enum class：ROS2 不原生支持 |
| StateInfo msg | M2 / M3 共用一个 msg | 各自一个：重复且字段几乎相同 |
| TF 归属 | M3 独占；M2 不发 | M2 + M3 都发：双源冲突 |
| 外参来源 | URDF → static_transform_publisher 兜底 | 在线标定：第一版不引 |
| Latched QoS | transient_local + depth=1 | volatile：晚订阅就收不到 |

---

## 6. 工作量估算

| 工作 | 估算 |
|---|---|
| `bim_msgs` 包定义 + 编译 | 1 天 |
| `bim_map_server` 实现（含 cnpy / nlohmann_json 接入） | 2~3 天 |
| URDF / static_transform_publisher launch | 0.5 天 |
| 集成调试 | 1 天 |
| **合计** | ~1 周 |

---

## 7. 不在本文档范围

- 算法节点的内部实现细节（见 `m2_scan_features.md` / `m2_pose_hough.md` / `m2_verifier.md`）
- 状态机转换（见 `m2_init_node.md`）
- M3 设计（待写）

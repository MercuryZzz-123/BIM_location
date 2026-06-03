# bim_localizer 设计文档（M3 主节点）

**模块**：`src/bim_localizer/`（C++ / ROS2 Humble，待实现）
**输入**：`/livox/lidar`（sensor_msgs/PointCloud2，10Hz）+ `/bim/init_pose`（latched 入站握手）
**输出**：`/tf`（map_bim→base_link，独占）+ `/bim/localization_status`（LocalizationStatus，对外状态）
**契约对应**：`INTERFACES.md` §4（L_map）/ §7（G_dist）/ §2（G_occ）+ `bim_msgs/msg/{StateInfo,LocalizationStatus,Pose2DHypothesis}`

---

## 1. 模块目的

把 M2 一次性吐出的初始位姿，转成**持续运行的位姿流**：每来一帧 LiDAR，输出一个 (x, y, yaw)
到 `map_bim` 系，10Hz 广播 TF，让小车有"知道自己在哪"的实时反馈。

**与 M2 的关键不对称**（设计上必须区分）：

| 维度 | M2 (init) | M3 (tracking) |
|---|---|---|
| 触发 | 事件式（一次） | 每帧（持续） |
| 输入 | 静止累积 P_win（~10万点） | 单帧 P_t（~2万点） |
| 算法 | 全局 hash 查表（无先验） | 局部 ICP（强先验 = 上一帧位姿） |
| 输出 | 单个 `/bim/init_pose` | 持续 TF + LocalizationStatus |
| TF | 不发（base_link 在动，单帧 TF 几秒后失效） | **独占** map_bim→base_link |
| 失败处理 | 超时退到 FAILED，等操作者重发 start_init | 内部 LOST 重定位，不回退到 M2 |
| 计算预算 | 20s 内一次 | 每帧 < 200ms |

**结论**：M3 不重做 M2 的活。M2 已经把"我在哪"从 ~100m² 楼层里收敛到 ~0.2m / 2° 内；
M3 只需要每帧做一次小窗口位姿微调，**前提是 M2 给的初值是对的**。这个前提一旦破坏
（LOST），M3 内部走重定位逻辑，**不**回头叫 M2。

---

## 2. 在整个 BIM 定位系统中的位置

```
                       离线 (M1)                 在线 (M2)                       在线 (M3, 本文)
                  bim_offline/*.py        bim_init_node + 4 算法节点          bim_localizer (单节点)
                          │                          │                                 │
                          ▼                          ▼                                 ▼
                  output/*.npz/json   ──► (读 M1 产物)              ──► (读 M1 产物 + LiDAR + init_pose)
                                                     │                                 │
                                                     ▼                                 │
                                          /bim/init_pose (latched) ────────────────────┤
                                                     │                                 │
                                                     └──── M2 SUCCESS 即下线           │
                                                                                       ▼
                                                                              /tf (map_bim → base_link, 10Hz)
                                                                              /bim/localization_status (5Hz)
                                                                              /bim/m3_state (1Hz)
```

**M2 / M3 时间线**：
- t0：`/bim/start_init` 触发 → M2 启动
- t0+(2~20)s：M2 SUCCESS → 发 `/bim/init_pose`（latched, transient_local QoS）
- t0+(2~20)s：M3（一直在 WAITING_INIT 等）收到 latched init_pose → 转 TRACKING
- t0+30s 起：M3 独占运行，M2 节点可下线（实际部署可保留进程睡着，不影响）

**M3 只跑一个节点**（命名 `bim_localizer_node`）。不拆子节点。理由：
- 内部模块（预测 / ICP / 评估 / 状态机）共享上下文（上一帧位姿、滚动协方差），拆成多节点要序列化每帧位姿，没必要
- 单节点便于把"每帧 < 200ms"做成硬约束（一个线程 + 一个回调）
- 不和 M2 的"4 节点 + 状态机"对称，因为 M3 的算法天然是串行流水线（无候选生成 / 验证分支）

---

## 3. I/O 契约

### 3.1 订阅

| topic | type | QoS | 说明 |
|---|---|---|---|
| `/livox/lidar` | sensor_msgs/PointCloud2 | BestEffort, depth=2 | Mid-360 原始 scan，10Hz；M3 主输入 |
| `/bim/init_pose` | geometry_msgs/PoseWithCovarianceStamped | **TransientLocal**, depth=1 | M2 SUCCESS 后 latched 发布；M3 启动后即使迟订也能拿到 |

**不订阅** `/bim/scan_features`：那是 M2 init 用的窗口积累抽象，M3 每帧处理单帧 scan，不需要 line/corner 二次抽象，直接对原始 3D 点跑 ICP。

**不订阅** `/odom`（v1）：当前小车未集成 odom；spec §6 给出"未来有 odom 时如何并入"的可选路径。

### 3.2 发布

| topic | type | QoS | 频率 | 说明 |
|---|---|---|---|---|
| `/tf` | tf2_msgs/TFMessage | 默认 | 10Hz | **map_bim → base_link**，TRACKING / LOST 期间都发（LOST 用最后一次有效位姿，frame_id 不变） |
| `/bim/localization_status` | bim_msgs/LocalizationStatus | Reliable, depth=10 | 5Hz | 对外定位状态；`status` 字段语义见 §5.4 |
| `/bim/m3_state` | bim_msgs/StateInfo | Reliable, TransientLocal, depth=1 | 1Hz | 状态机当前状态（供 RViz overlay / 上层 supervisor 看） |

**冲突声明**：派遣 prompt 写"M2→M3 走 LocalizationStatus 消息"，本 spec 改为走 `/bim/init_pose`，
理由见 §10。M3 仍然**发布**同名 LocalizationStatus 作为出站，但**不订阅**它当入口。

### 3.3 提供 service

建议新增**一个**控制 service（不在 `bim_msgs` 包内，由本 spec 提议，主 session 审过再创建文件）：

**`bim_msgs/srv/LocalizerControl.srv`**（建议字段）：

```
# Request
uint8 ACTION_RESET = 1            # 清空内部状态，回到 WAITING_INIT
uint8 ACTION_FORCE_RELOCALIZE = 2 # 强制从 TRACKING / LOST 跳到重定位
uint8 ACTION_PAUSE = 3            # 暂停发 TF（调试用）
uint8 ACTION_RESUME = 4
uint8 action

geometry_msgs/Pose2D seed_pose    # 仅 FORCE_RELOCALIZE 用，可选
bool use_seed
---
# Response
bool success
string message
uint8 prev_state                  # 调用前的状态
uint8 new_state                   # 调用后的状态
```

**为什么需要 service 而不是只用 topic 命令**：reset / relocalize 是同步动作，调用方
（人工 / supervisor）需要确认"已重置"才能继续；topic 没有 ack。

**不要**做以下 service：
- `START` / `STOP`：M3 是节点级常驻，启停由 launch / lifecycle 管，不需要业务级 start
- `GET_POSE`：TF 已经是查询接口，再加 service 是冗余

---

## 4. 算法路线

### 4.1 选型对比

候选 4 个，列出对比：

| 算法 | 速度 (20k pts) | 鲁棒性 | 复用 M1 产物 | 实现复杂度 | 备注 |
|---|---|---|---|---|---|
| (a) scan→G_occ point-to-point ICP | ~30ms | 中（依赖栅格细度） | G_occ (0.10m) | 中 | 0.10m 分辨率限制最终精度 |
| (b) scan→G_dist gradient-based ICP | ~15ms | 中 | G_dist | 低 | G_dist 给的是距离场，可解析梯度，**最快** |
| (c) scan→L_map 2D point-to-line ICP | ~25ms | **高** | L_map | 中-高（需建网格索引） | 与 `bim_verifier` ICP 同款，可代码复用 |
| (d) 二次 pose_hough 每帧 | ~150ms | 极高 | D_map | 高 | 浪费——每帧从零搜索丢失了帧间一致性 |

**选定 (c) scan→L_map 2D point-to-line ICP 作为主算法**，理由：

1. **复用 verifier 代码**：`bim_verifier` §4.4 已经实现了同款 2D point-to-line Gauss-Newton ICP（含解析 Jacobian），M3 可以把这块逻辑抽成 header-only library 共用，**两侧算法字面一致**，减少 bug 面
2. **精度好**：L_map 是 IFC 直读的线段，几何精度 < 1cm；scan→line 的对应是连续的（不像栅格有量化），ICP 收敛到 < 0.05m 残差很自然
3. **L_map=87 段可建空间网格**（0.5m / cell），最近线段查询 O(1) 期望，每帧 ~10ms 可行
4. **鲁棒性最强**：当 scan 看到一面墙的不同子段时，对 line 的距离仍连续；对 G_occ 的距离会因栅格离散化抖动

**辅助 (b) G_dist 作为预测期快查**：每帧 ICP 前用 G_dist 给的距离场快速判断"上一帧位姿是否还在
合理范围"（如果一帧之内位姿跳了 > 1m，G_dist 在该位置的"无解释点比例"会爆掉），用作 LOST 触发的弱信号。

**不选 (d)**：每帧从零跑 Hough 把 ICP 帧间一致性优势全丢了，且 150ms 顶住 5Hz 都吃力。

**不选 (a)**：和 (c) 比，鲁棒性、精度都差；唯一优势是不用建 L_map 索引，但这点开销 M3 启动时一次性做完。

**不选 NDT**：本 BIM 场景里 L_map 已经是结构化的"线段先验"，比 NDT 的"局部协方差"更强；NDT 是无结构点云的折中方案，对我们 overkill。

### 4.2 总体流程（每帧）

```
P_t (单帧, livox_frame, 10Hz)
   │ ① 预滤波（z ∈ [0.20, 2.50] + 半径 [0.5, 12.0]m）
   ▼
P_filt (~5k 点)
   │ ② 体素降采样（voxel = 0.10m，比 init 的 0.05 粗一倍——M3 不要那么细）
   ▼
P_down (~1k~2k 点)
   │ ③ 用 last_pose（上一帧 ICP 收敛结果）+ Δt 做常速度预测 → pose_pred
   │ ④ 把 P_down 用 pose_pred 变换到 map_bim 系 → P_world
   ▼
P_world
   │ ⑤ scan→L_map 2D point-to-line ICP（5~10 iter，初值 = pose_pred）
   │    残差 = 每点到最近线段的垂直距离
   ▼
pose_icp + residual_stats
   │ ⑥ 评估（§4.4）：内点率 / 平均残差 / 协方差 / G_dist 自由空间一致性
   ▼
QualityMetric
   │ ⑦ 状态机决策（§5）：TRACKING 保持 / 转 LOST / 触发重定位
   ▼
publish: TF + LocalizationStatus
```

### 4.3 关键步骤设计

#### ① 预滤波

- **z 滤波**：同 scan_features（z ∈ [0.20, 2.50]，过滤地面 / 天花板）
- **半径裁剪**：
  - `r_min = 0.5m`（小车自身遮挡 / 标定误差范围）
  - `r_max = 12.0m`（同 scan_features §4.2 ②，远点几何不可靠）
- **不**做语义分割（同样原因：M3 不引入 semantic 通道；几何足够）

#### ② 体素降采样

- voxel `voxel_size_m = 0.10m`（**比 init 的 0.05 粗一倍**）
- 理由：M3 每帧只跑 ICP，不需要 init 那种 corner 几何精度；点数从 ~20k 降到 ~2k，每次 ICP iter 的开销线性降低
- 实现：`pcl::VoxelGrid`

#### ③ 常速度预测

- 维护 `velocity_2d = (vx, vy, vyaw)`，每帧 ICP 后用低通滤波器更新：
  - `v_new = α * (pose_curr - pose_prev) / Δt + (1-α) * v_old`，α = 0.3
- 预测：`pose_pred = pose_last + v * Δt_since_last`
- **WAITING_INIT 转 TRACKING 的第一帧** 没有 velocity，pose_pred = init_pose

#### ④ ICP 初值变换

- 用 pose_pred 把 P_down 从 livox_frame 变到 map_bim 系（base_link → livox_frame 静态外参 由 URDF / static_transform_publisher 给）
- 这一步是为了让 ICP 的状态变量直接是 `(x, y, yaw) ∈ map_bim`，而不是相对量

#### ⑤ 2D point-to-line ICP（核心）

- **数据结构**：启动时为 L_map 建 0.5m × 0.5m 的 2D 网格索引（hash table，key = `(ix, iy)`，value = 该 cell 重叠的 L_map 行索引列表），最近线段查询 O(1) 期望
- **每点最近线段查找**：
  1. 查点 (x_w, y_w) 所在 cell + 周围 8 邻居 → 候选线段集（~5 段）
  2. 对每段算 point-to-line 距离，取最小
  3. 距离 > `icp_max_correspondence_m`（默认 0.50m）→ 丢（外点）
- **优化变量**：`ξ = (Δx, Δy, Δyaw)` 增量
- **Jacobian**：复用 `bim_verifier` §4.4 已写好的公式；point-to-line 残差 `r_i = n_i^T (R(ψ) p_i + t - q_i)`，其中 `n_i` = 线段法向，`q_i` = 线段上任意点。雅可比：
  ```
  ∂r/∂Δx   = n_x
  ∂r/∂Δy   = n_y
  ∂r/∂Δψ   = n^T (-y_p, x_p)
  ```
- **迭代**：最多 `icp_max_iter = 10`，提前停：`|ξ| < 1e-4` 或 残差均值变化 < 1%
- **协方差估计**：`Σ = (J^T J)^{-1} * σ²`，σ² = 残差方差；用于发布 LocalizationStatus 的 covariance 字段

#### ⑥ QualityMetric 计算

每帧 ICP 后计算 4 个指标：

| 指标 | 公式 | 阈值（默认） |
|---|---|---|
| `inlier_ratio` | (距离 < 0.30m 的点数) / 总点数 | > 0.50 |
| `mean_residual_m` | inlier 残差平均 | < 0.15m |
| `cov_trace` | trace(Σ_xy) + Σ_yaw | < 0.05 |
| `free_space_consistency` | (P_world 落在 G_dist > 0.20m 的 cell 的比例) | > 0.85 |

**free_space_consistency** 用 G_dist 当 free-space 先验：如果 ICP 收敛到一个"穿墙"位姿，许多点会被映射到 G_dist=0 的 occupied cell 上，比例会跌穿 0.85。这是 LOST 的最敏感信号。

#### ⑦ 输出

- TF：`map_bim → base_link`（livox_frame → base_link 是 URDF 静态）
- LocalizationStatus：
  - `status = STATUS_SUCCESS` if QualityMetric 全过
  - `status = STATUS_AMBIGUOUS` if 1~2 项不过（仍发 TF，但下游知道质量在降）
  - `status = STATUS_FAILURE` 进 LOST 状态后发，且**不再更新 TF**
  - `best_pose.covariance` 用 ICP 协方差填 6×6（z, roll, pitch 维度 = 1e6 哨兵值，表示未估计）
  - `confidence = inlier_ratio * exp(-mean_residual_m / 0.10)` ∈ [0, 1]

---

## 5. 状态机

### 5.1 状态枚举（直接复用 bim_msgs/msg/StateInfo.msg）

| 值 | 名称 | 行为 |
|---|---|---|
| 10 | `STATE_WAITING_INIT` | 等 `/bim/init_pose` 到达；不发 TF；订阅 LiDAR 但不处理 |
| 11 | `STATE_TRACKING` | 每帧跑 ICP；发 TF + LocalizationStatus(SUCCESS/AMBIGUOUS) |
| 12 | `STATE_LOST` | 内部重定位尝试；TF 冻结在最后一次有效位姿；发 LocalizationStatus(FAILURE) |

### 5.2 转移条件

```
                   收到 /bim/init_pose
   WAITING_INIT ─────────────────────►  TRACKING
                  (latched, transient_local)
                                              │
                                              │ N_lost_frames 连续
                                              │ QualityMetric 不过
                                              ▼
   TRACKING ◄─────────────────────────  LOST
              重定位 SUCCESS               │
              (QualityMetric 恢复)         │ 重定位 SUCCESS
                                          │
                                          │ ACTION_RESET (service)
                                          ▼
                              （回 WAITING_INIT，等新 init_pose）
```

**WAITING_INIT → TRACKING**：收到 latched `/bim/init_pose` → 立即设 `last_pose = init_pose`、`velocity = 0`、跑第一帧 ICP；若第一帧 ICP 失败（QualityMetric 不过），**仍转 TRACKING**，但下一帧若仍不过就转 LOST（即"首次允许一帧豁免"，避免 init 时刻和第一帧 LiDAR 时戳不齐导致误判）。

**TRACKING → LOST**：连续 `n_lost_frames`（默认 5 帧 = 0.5s @ 10Hz）QualityMetric 任一项不过。

**LOST → TRACKING**：重定位流程（§5.3）成功，且**连续 3 帧** QualityMetric 全过。

**LOST → WAITING_INIT**：仅通过 service `LocalizerControl.ACTION_RESET`；自动转换路径不存在（按硬约束"M3 失败不回退到 M2"，回 WAITING_INIT 需要外部供给新 init_pose）。

### 5.3 LOST 重定位策略

按"代价递增"三层尝试：

**Layer 1 — 局部 ICP 多次重启**（最便宜，~50ms）
- 以 `last_pose` 为中心，在 ±0.5m × ±0.5m × ±15° 的 3×3×5 网格采样 45 个种子
- 每个种子跑 5-iter ICP，取最佳 QualityMetric
- 若有种子达 SUCCESS 阈值 → 接受，回 TRACKING

**Layer 2 — R_map 房间约束的扩大搜索**（中等，~200ms）
- 用 R_map 查 last_pose 当前房间 id（落入 polygon 的 room）
- 在该房间内（用 polygon 而非 bbox）随机采 200 个种子（x, y 均匀 + yaw 0~2π 步长 30°）
- 跑 3-iter ICP 粗筛 + top-10 跑 10-iter 细化
- **本项目 209 只有 121 m²，单房间约束已是强先验**

**Layer 3 — 二次 pose_hough**（贵，~300ms+，可选实现，v1 可不做）
- 复用 `bim_pose_hough` 节点的核心算法（不是直接 service-call M2，而是把代码做成 library 内部调）
- 用单帧 scan 当 P_win（不积累窗口），跑 D_map hash 查表 → Umeyama → Hough
- 输出 top-3 候选 `Pose2DHypothesis`，每个走 verifier 5 关
- **v1 不实现 Layer 3**：在 yaml 里留 `enable_layer3_relocalize: false` 配置位，留接口给未来扩展

LOST 状态最多停留 `max_lost_seconds = 30s`；超时则把 LocalizationStatus.failure_reason 设为 "lost_timeout"，**继续保持 LOST，不自动回 WAITING_INIT**（按硬约束，要等 supervisor / 人工介入）。

### 5.4 LocalizationStatus.status 与状态机的映射

| 状态机 | LocalizationStatus.status | 是否发 TF |
|---|---|---|
| WAITING_INIT | 不发布该 topic | 否 |
| TRACKING + QualityMetric 全过 | STATUS_SUCCESS = 1 | 是 |
| TRACKING + QualityMetric 1~2 项不过 | STATUS_AMBIGUOUS = 2 | 是 |
| LOST | STATUS_FAILURE = 3 | 否（最后位姿冻结，但**不重发**） |

---

## 6. TF 拓扑选型

三个候选：

| 选项 | 链路 | 优点 | 缺点 |
|---|---|---|---|
| A | `map_bim → odom → base_link` | nav2 标准；odom 给高频低漂移、map 给绝对参考；切 SLAM 友好 | 当前**没有 odom**，要么先搭 odom 要么造假 odom |
| B | `map_bim → base_link` | 独立；不依赖外部组件；最简 | 没有 odom 的话，10Hz 的 ICP 输出直接当 TF，丢失 odom 的平滑性 |
| C | `map_bim → livox_frame` | 只发自己直接估的帧 | 下游消费者要每次手动接 `livox_frame → base_link` 静态外参，破坏标准；nav2 / 任何 navigation 栈都期望 `base_link` 在 map 系下 |

**选定 B：`map_bim → base_link`**（v1）

理由：
1. 当前系统**没有 odom**（小车未集成轮式 / IMU odom）。在 v1 阶段强行架 A 会引入"造假 odom"逻辑，增加 bug 面
2. C 破坏 nav2 / standard navigation stack 假设，未来切外部 stack 会要重做
3. B 在没有 odom 的场景里是 amcl / cartographer 单源定位时的常见选择，标准做法

**未来升级到 A 的路径**（spec 里留出来，**不在 v1 实现**）：
- 引入 odom 源（轮式 / VIO）后，M3 内部把 ICP 输出当成"map → odom 校正"而不是"map → base_link 绝对量"
- 即：`map_bim → odom`（M3 发，低频，校正量） + `odom → base_link`（外部 odom 节点发，高频）
- 此切换不影响 M3 算法，只改 TF 发布的 parent / child；msg 字段无影响
- 在 yaml 里留配置 `tf.publish_mode: direct | via_odom`，v1 默认 `direct`

**额外的 static TF**：`base_link → livox_frame` 由 URDF 或 `static_transform_publisher` 负责（与 M2 同款，参考 `m2_phase_3to7_handoff.md` Phase 7 的 static_tf.launch.py：`0.10 0.0 0.45 0 0 0`）。M3 节点**不发** static TF。

---

## 7. 参数 yaml（建议位置 `src/bim_bringup/config/localizer.yaml`）

```yaml
data:
  bim_data_dir: "/home/zyj/bim_ws/bim_offline/output"   # 与 map_server 共用
  # 启动时加载哪些 M1 产物（见 §8）
  load_l_map: true
  load_g_dist: true
  load_g_occ: true
  load_r_map: true
  load_c_map: false       # v1 不用（仅 Layer 3 重定位需要）
  load_d_map: false       # v1 不用（同上）

filter:
  z_floor_m: 0.20
  z_ceiling_m: 2.50
  r_min_m: 0.5
  r_max_m: 12.0
  voxel_size_m: 0.10     # 比 init 粗一倍

icp:
  max_iter: 10
  max_correspondence_m: 0.50
  convergence_xy_m: 1.0e-4
  convergence_yaw_rad: 1.0e-4
  l_map_grid_cell_m: 0.50   # 空间索引 cell 大小

quality:
  inlier_dist_m: 0.30
  inlier_ratio_thresh: 0.50
  mean_residual_thresh_m: 0.15
  cov_trace_thresh: 0.05
  free_space_consistency_thresh: 0.85
  free_space_safe_dist_m: 0.20   # G_dist > 该值 = "在 free space 里"

state_machine:
  n_lost_frames: 5                  # 连续 5 帧 QualityMetric 不过 → LOST
  n_recover_frames: 3               # 连续 3 帧全过 → LOST → TRACKING
  max_lost_seconds: 30.0
  first_frame_grace: true           # WAITING_INIT → TRACKING 后第一帧豁免

relocalize:
  enable_layer1: true               # 局部 3×3×5 网格重启
  layer1_xy_range_m: 0.5
  layer1_yaw_range_deg: 15.0
  enable_layer2: true               # R_map 房间内随机搜
  layer2_seeds: 200
  enable_layer3: false              # v1 不实现 D_map 二次 hough

predict:
  velocity_lpf_alpha: 0.3
  max_velocity_xy_mps: 2.0          # 超出认为是异常，触发 LOST
  max_velocity_yaw_rad_s: 1.5

tf:
  publish_mode: direct              # direct = map_bim→base_link;  via_odom = map_bim→odom (未来用)
  parent_frame: map_bim
  child_frame: base_link
  publish_rate_hz: 10.0             # ICP 10Hz；TF 也按 10Hz 推
  freeze_on_lost: true              # LOST 时停止更新 TF（last_pose 不再 republish）

status:
  publish_rate_hz: 5.0
  state_publish_rate_hz: 1.0
```

---

## 8. 与 M1 产物的关系

| 产物 | 用途 | v1 必读？ | 大致占用 |
|---|---|---|---|
| `G_occ` | LOST 重定位 Layer 2 的房间内自由空间筛选 | 是 | 158 KB |
| `G_dist` | QualityMetric free_space_consistency 查询 | **是（关键）** | 633 KB |
| `L_map` | scan→line ICP 的对应源 | **是（核心）** | 2.4 KB（+ 网格索引 ~50 KB） |
| `R_map` | LOST Layer 2 房间约束 | 是 | < 5 KB（JSON） |
| `C_map` | 仅 Layer 3 重定位用 | 否（v1 不加载） | 7 KB |
| `D_map` | 仅 Layer 3 重定位用 | 否（v1 不加载） | ~50 KB |
| `M_sem` | 不用（M3 不做 semantic） | **否** | 9.8 MB |

**M1 产物常驻内存总量（v1）** ：~700 KB（L_map + G_dist + G_occ + R_map + 空间索引）。
跟 M2 map_server 比，**M3 不加载 M_sem**（9.8MB），所以内存反而更轻。

**加载策略**：
- M3 启动时直接从文件读（`bim_data_dir/*.npz` + `*.json`），**不订阅** `bim_map_server` 的 topic
- 与 M2 算法节点一致（见 `m2-architecture` memory："算法节点直接读文件，不通过 topic 拿数据"）
- 同样的 io_utils（C++ cnpy + nlohmann_json）可复用 `bim_verifier` / `bim_pose_hough` 的实现

**只读保证**：M3 不写任何 M1 产物，也不创建新文件。launch 里 bim_data_dir 应该挂为只读 mount（部署建议，不强制）。

---

## 9. 验收方法

### 9.1 rosbag 来之前能做的（仿真）

**A. 静止单帧回归**：用 M2 已经走过的 `tools_eval/raycast_sim/output/209_door_static.bag/`
- M3 跑通后，启动 M2 全链路 → 拿到 init_pose
- 让 bag 继续 loop 播 → M3 应在 TRACKING 持续输出 TF，每帧 ICP 残差 < 0.10m
- 真值 `(22.325, 6.691, 1.732 rad)`：M3 输出与真值差 < 0.10m / 1°，因为输入完全静止

**B. 仿真小幅运动**（需在 raycast_sim 加 motion 支持，**不在本 spec 范围内，但需要时再补**）：
- 让仿真 LiDAR 沿 209 内 5×5m 的方形轨迹移动 → bag → M3 跟踪
- 评估：轨迹 RMS 误差 < 0.20m，最大单帧位姿跳变 < 0.30m

**C. 强制 LOST 测试**：
- TRACKING 状态下，手动调 service `ACTION_FORCE_RELOCALIZE` → Layer 1 重启应在 1s 内恢复
- 把 init_pose 改成"穿墙"位置 → M3 第一帧 QualityMetric 应不过 → 5 帧后转 LOST → 30s 后保持 LOST

### 9.2 真实 rosbag 到位后的验收指标

| 项 | 通过标准 |
|---|---|
| 启动 → 第一次 TRACKING | < 5s 内收到 latched init_pose 并切到 TRACKING |
| 静止帧位姿稳定性 | 连续 50 帧位置漂移 < 0.05m，yaw 漂移 < 0.5° |
| 5×5m 房间内 1m/s 运动 | 轨迹 RMS < 0.20m / 2°，无 LOST |
| 处理时延 | 单帧 ICP < 100ms（目标），最坏 < 200ms（硬上限） |
| 实际处理频率 | ≥ 5Hz（目标），≥ 8Hz（伸展） |
| TF 连续性 | TRACKING 期间 `/tf` 间隔均值 100ms ± 20ms，无 gap > 200ms |
| 内存稳定 | RSS 启动后 5min 内涨幅 < 10MB（无泄漏） |
| LOST 鲁棒性 | 人工遮挡 LiDAR 1s → 解除 → 1s 内回 TRACKING |

### 9.3 性能目标论证

**5Hz 目标的可行性**：
- 单帧预算 200ms
- 滤波 + voxel：~5ms
- ICP（2k pts × 10 iter，每 iter O(N log L_grid) ≈ 2k × 几次查找）：~30-50ms
- QualityMetric：~10ms
- 序列化 + 发布：~5ms
- **总计 ~60-80ms，留足余量；实际可达 10Hz**

**最坏 200ms 的来源**：
- 体素降采样退化（场景很满，~10k 点）：voxel 涨到 ~50ms
- ICP 慢收敛（10 iter 全跑满）：~80ms
- Layer 1 重定位触发（45 种子 × 5 iter）：~50ms
- 加起来 ~180ms，仍在预算内

**内存论证**：
- M1 产物常驻：~700 KB（见 §8）
- 每帧滑窗（单帧 + 上一帧）：~50 KB
- L_map 空间索引：~50 KB
- 总 RSS 预期 < 50 MB（含 ROS2 runtime）

---

## 10. 不在本文档范围

明确列出 M3 v1 **不做**的事，防止 scope creep：

1. **多楼层定位**：F2 / F3 切换；R_map 已经只过滤 F2，M3 也只看 F2
2. **多房间长轨迹**：本项目 209 单房间；穿越房间的边界事件不处理（door event）
3. **SLAM 融合 / 后端优化**：无 pose graph、无 loop closure；M3 是纯前端跟踪
4. **里程计融合**：v1 不要 odom（已在 §6 留升级口）
5. **语义分割 / 动态过滤**：不读 M_sem，不做动态物体剔除；F2 实验室假设静态
6. **回到 M2 重 init**：失败永远停在 LOST，由外部 supervisor / 人工通过 LocalizerControl.RESET 重置；不在本节点内调用 M2 的 service
7. **多 LiDAR 融合 / RGB 辅助**：仅 Mid-360 一路
8. **6-DoF 跟踪**：仍是 2.5D（z, roll, pitch 由 URDF 静态外参决定）
9. **D_map v2 升级**：依赖 [[dmap-v2-deferred]]；v1 Layer 3 关闭，所以不受影响
10. **autonomy 接口**：本节点不发 `/cmd_vel`、不实现 `goal_pose` 订阅；纯定位

---

## 附录 A：设计决策记录

| 决策 | 选择 | 替代方案（已放弃） |
|---|---|---|
| init 握手 | `/bim/init_pose` (PoseWithCovarianceStamped, latched, transient_local) | 派遣 prompt 写的 `/bim/localization_status` — **冲突，本 spec 改写**（理由见正文章首段，与 verifier 的发布通道冲突 + memory `m2-architecture` 一致性）；service-based 同步握手 — 多增一个 srv 文件且 M2 init_node 要改，工作量不值 |
| 主算法 | scan→L_map 2D point-to-line ICP (4.1c) | (a) scan→G_occ：分辨率有限；(b) scan→G_dist：精度差一截；(d) 二次 hough：太慢 |
| TF 拓扑 | B：`map_bim → base_link` | A：依赖未存在的 odom；C：破坏 nav2 假设 |
| 节点拆分 | 单节点 | 多节点：每帧序列化 pose 浪费 |
| LOST 后行为 | 停留 LOST，**不回 M2** | 自动 republish 旧 init_pose / 自动重启 M2 — 与硬约束冲突 |
| Layer 3 重定位 | v1 关闭 | v1 启用：依赖 D_map（v2 升级未做），且 209 单房间用 Layer 1+2 通常够 |
| `bim_msgs` 改动 | 新增一个 srv（LocalizerControl.srv） | 改 msg 字段：现有 LocalizationStatus / StateInfo / Pose2DHypothesis 全部够用，**零 msg 改动** |

## 附录 B：与现有 msg / 节点的冲突清单

| 冲突点 | 现状 | 本 spec 的处理 |
|---|---|---|
| 派遣 prompt：M2→M3 走 LocalizationStatus | verifier 已在用 `/bim/localization_status` 作为出站 topic | 改走 `/bim/init_pose`（与 memory `m2-architecture` 一致）；M3 自己也发 LocalizationStatus，但订与发不同 topic 不冲突 |
| 派遣 prompt：建议 service 握手 | 当前 bim_msgs 无 init 用 srv | spec 走 latched topic，理由是 M2 init_node 已实现 `/bim/init_pose` latched 发布；改 service 需要回头改 init_node，性价比低 |
| LocalizerControl.srv 不存在 | bim_msgs/srv 仅有 ScanFeaturesControl | **建议**新增，字段见 §3.3；主 session 审过再让实现 agent 创建 |
| M_sem 在 map_server 上是 latched | M3 不订 | 不影响 M3 — M_sem 9.8MB 不进 M3 内存 |

# M3 实现 agent 派遣文档 (bim_localizer)

**日期**:2026-05-14
**目的**:实现 M3 持续追踪 localizer,跳过 M2 Phase 4-6,init pose 走 **yaml 模式**(每次开机重算后写入)
**前置**:`docs/m3_localizer.md` spec 已就绪;Phase 3 代码冻结(未 commit)但 `bim_msgs` 已包含 M3 用 msg

---

## 1. 背景与解耦策略

| 项 | 状态 / 决策 |
|---|---|
| M2 Phase 4-6 状态 | **暂未实现**,通过 yaml 模式绕开 |
| M3 解耦方式 | **离线 calibration + 在线 tracking** 两步 — 每次开机用 Phase 4 / 手动估计算 init pose → 写入 yaml → 启 M3 |
| 优点 | M3 完全独立可调,不依赖 M2 在线协作;调试时不必每次重跑 M2 |
| 与原 spec 的关系 | spec `/bim/init_pose` 订阅**保留**作为可选,通过 `init_source` 切换;不破坏原架构 |
| ICP 复用计划 | Phase 5 verifier 也用同款 2D point-to-line ICP,**v1 先在 M3 节点内独立实现**,留 TODO 将来抽 `bim_icp_core` lib |
| 包名 | **`bim_localizer`**(spec yaml 文件名暗示) |

---

## 2. 路径校验

| 引用 | 实际路径 | 状态 |
|---|---|---|
| M3 spec | `docs/m3_localizer.md` | ✅ 527 行,9 节 + 附录 A/B |
| ICP Jacobian 公式 | `docs/m2_verifier.md` §4.4 line 187-188 | ✅ |
| L_map 产物 | `bim_offline/output/L_map.npz` | ✅(M1) |
| G_dist 产物 | `bim_offline/output/G_dist.npz` | ✅(M1) |
| G_occ 产物 | `bim_offline/output/G_occ.npy` + `G_occ_meta.json` | ✅(M1) |
| R_map 产物 | `bim_offline/output/R_map.json` | ✅(M1) |
| bim_msgs | `src/bim_msgs/msg/{StateInfo, LocalizationStatus}.msg` | ✅ 字段齐全,不需新增 |
| INTERFACES.md | 根目录 | ✅ |

---

## 3. 关键设计偏离 spec(必须告诉 agent)

下面 4 点是与 `m3_localizer.md` spec 的偏离,**必须**在 prompt 里明确,否则 agent 会按 spec 字面写出错。

### 3.1 init 来源切换(spec §3.1 / §5.2 修订)
原 spec:订 `/bim/init_pose` latched topic(M2 发)→ 进 TRACKING

新方案:yaml 加 `init_source: yaml | topic | both`,**默认 `yaml`**:
- `yaml` 模式:启动后从 yaml 读 `initial_pose: {x, y, yaw}`,**跳过 WAITING_INIT 直接进 TRACKING**
- `topic` 模式:订 `/bim/init_pose`(原 spec 行为),进 WAITING_INIT 等 latched msg
- `both` 模式:两者都启用,yaml 给默认值,topic 来了立即覆盖(将来 M2 实现后切这个)

### 3.2 ICP 算法实现位置(spec §4.1 修订)
原 spec:复用 `bim_verifier` ICP 代码做成 header-only library

新方案:**Phase 5 verifier 未实现**,M3 在节点内独立实现 GN ICP,代码独立。**留 TODO 注释**:`// TODO: 将来抽 bim_icp_core lib, 与 Phase 5 verifier 共用`

### 3.3 v1 不实现的 spec 项(spec 已说但要强调)
- LocalizerControl service(§3.3 建议新增 srv)→ **v1 不做**,留作 v2
- Layer 3 relocalize(§5.3,依赖 D_map / Hough)→ **v1 不做**,yaml `enable_layer3: false` 即可
- C_map / D_map 加载 → **v1 不读**,yaml `load_c_map: false` / `load_d_map: false`

### 3.4 TF 拓扑(spec §6 已选 B,确认无偏离)
- `map_bim → base_link`(direct 模式)
- M3 不发 `base_link → livox_frame`(那是 URDF 或外部 static_transform_publisher 的事)

---

## 4. M3 模块边界(硬约束,从 spec §10 复述给 agent)

- M3 = 持续运行的 localizer,独占 TF 发布
- v1 范围:**F2 单楼层 + 209 单房间**
- 不做:多楼层 / 多房间切换 / 跨房间事件 / SLAM 融合 / 里程计融合 / 语义分割 / 6-DoF / 多 LiDAR
- M3 不修改 M1 产物,只读
- M3 失败永远停在 LOST,**不回退 / 不重启 M2**

---

## 5. 派遣 prompt(直接复制给新 session)

````
你的任务:实现 ROS2 节点 bim_localizer(M3 持续追踪 localizer)。
工程根 /home/zyj/bim_ws,ROS2 Humble,C++17。

【硬性约束】
1. 严格按 spec 实现,不要即兴发挥
2. 不要修改其他已完成包(bim_msgs / bim_map_server / bim_scan_features)
3. 不要新增 spec 之外的字段、参数
4. 不要在工程根创建新目录(只动 src/bim_localizer/ 和 src/bim_bringup/config/)
5. 遇到 spec 不明确的地方,停下来 ASK,不要猜
6. yaml 走 src/bim_bringup/config/localizer.yaml,launch 用 parameters=[yaml_path]
7. colcon build 必须 stderr 完全无 warning
8. 完成时跑通指定的烟测命令,把输出粘到回复里

===== 必读上下文(顺序读完,所有路径已主 session 校验) =====
1. /home/zyj/.claude/projects/-home-zyj-bim-ws/memory/MEMORY.md
   重点:m2-architecture / m1-acceptance-baseline / raycast-sim-spec
2. docs/m3_localizer.md           —— M3 完整 spec (527 行,9 节)
3. docs/m2_verifier.md §4.4       —— 2D point-to-line ICP Jacobian 公式
4. INTERFACES.md §4 §5 §7         —— L_map / C_map / G_dist 字段契约
5. src/bim_msgs/msg/StateInfo.msg + LocalizationStatus.msg  —— M3 用 msg

===== 现有接口(必须复用,不要新建) =====

bim_msgs/msg/StateInfo.msg 已含 M3 状态枚举:
  STATE_WAITING_INIT = 10
  STATE_TRACKING     = 11
  STATE_LOST         = 12
→ 直接用,不要重命名。

bim_msgs/msg/LocalizationStatus.msg 已含:
  geometry_msgs/PoseWithCovariance best_pose
  float32 confidence
  uint8 status (SUCCESS=1 / AMBIGUOUS=2 / FAILURE=3)
  string failure_reason
→ M3 对外发布定位状态用这个,不要新建 msg。

==== 关键偏离 spec(4 点,务必看仔细) =====

【偏离 1】init 来源走 yaml 模式
原 spec §3.1 / §5.2 写订 /bim/init_pose latched topic 进 WAITING_INIT。
新方案:yaml 加 init_source 切换:
  - "yaml" (默认): 启动从 yaml.initial_pose 读 (x, y, yaw), 跳过 WAITING_INIT 直接进 TRACKING
  - "topic": 订 /bim/init_pose, 走原 spec 行为
  - "both": yaml 给默认值, topic 来了覆盖
保留 /bim/init_pose 订阅代码作为可选 (取决于 init_source), 不要删除订阅逻辑。

【偏离 2】ICP 节点内独立实现, 不抽 lib
原 spec §4.1 写"复用 verifier 代码做成 header-only lib"。
新方案:Phase 5 verifier 未实现, M3 节点内独立写 GN ICP, 代码独立。
在 ICP 函数 / 类顶部加一行注释:
  // TODO: 将来抽 bim_icp_core lib, 与 Phase 5 verifier 共用 (m2_verifier.md §4.4)

Jacobian 公式严格按 docs/m2_verifier.md §4.4 line 187-188 写, 不要自己推导:
  对线段 (p1 → p2), 法向 n = perp(p2-p1).normalized()
  残差 e = n · (p_map - p1)
  J = [n.x, n.y, n · (R(yaw + π/2) · p_lidar)]
Gauss-Newton 一般 5~7 iter 收敛, 最多 10 iter。

【偏离 3】v1 不做的功能
- LocalizerControl service: v1 不实现 (spec §3.3 是建议, 不是必须)
- Layer 3 relocalize: v1 不实现, yaml 留 enable_layer3: false 配置位
- C_map / D_map 加载: v1 不读, yaml load_c_map: false / load_d_map: false

【偏离 4】TF 拓扑确认无偏离
按 spec §6 选 B: map_bim → base_link, direct 模式。
M3 节点不发 base_link → livox_frame (那是 URDF / static_transform_publisher)。
但 M3 必须订 /tf_static 拿 base_link → livox_frame 用来变换点云。

===== 实现要点(按顺序) =====

【A】包骨架
- 新建 src/bim_localizer/, ament_cmake + C++17
- 依赖: rclcpp / sensor_msgs / geometry_msgs / nav_msgs / tf2_ros / tf2_eigen
       / pcl_ros (voxel) / Eigen / cnpy (复用 bim_map_server::cnpy_vendor)
       / nlohmann_json / bim_msgs
- 入口: src/localizer_node.cpp, class BimLocalizerNode : public rclcpp::Node
- launch: src/bim_localizer/launch/localizer.launch.py, 加载 yaml + 起节点

【B】启动初始化
1. 读 yaml (走 ROS param)
2. 加载 M1 产物 (按 yaml.data.load_*):
   - L_map.npz (cnpy) → 内存 std::vector<Eigen::Vector4f> wall_segments {p1.x, p1.y, p2.x, p2.y}
   - G_dist.npz → 内存 cv::Mat 或 Eigen::Matrix (float, [H, W])
   - G_occ.npy + G_occ_meta.json → 内存
   - R_map.json (nlohmann_json) → 内存房间列表
3. 建 L_map 0.5m × 0.5m 空间网格索引 (unordered_map<int64_t, vector<int>>, key=(ix<<32)|iy)
   预计算: 每条 line 投影到经过的所有 cell, 把 line index 加入对应 cell 列表
4. 订 /tf_static 拿 base_link → livox_frame 静态外参 (启动等 2s 拿到, 拿不到 FATAL)
5. 按 init_source 进入状态:
   - "yaml": 读 yaml.initial_pose → last_pose = init → state = TRACKING
   - "topic": state = WAITING_INIT, 订 /bim/init_pose
   - "both": yaml 给 last_pose 默认值, 进 TRACKING, 同时订 /bim/init_pose (覆盖)

【C】每帧 ICP 流水线 (严格按 spec §4.2 流程)
sensor_msgs::PointCloud2 callback:
1. 转 pcl::PointCloud<pcl::PointXYZ>
2. 预滤波: z ∈ [z_floor, z_ceiling], r ∈ [r_min, r_max]
   (注意: 这里 z 是 livox_frame 的 z, 不需要先变换到 base_link, 因为 r/z 滤波在哪个系都一样, 后续 ICP 才用变换)
3. 体素降采样 voxel_size_m = 0.10
4. 常速度预测: pose_pred = last_pose + velocity * Δt
5. 用 pose_pred 把 P_down 变到 map_bim 系 (经 base_link → livox_frame static + map_bim → base_link)
6. ICP:
   For iter in range(max_iter):
     For each point p_world:
       查所在 cell + 8 邻居, 拿候选 line 集 (~5 段)
       For each line: 算 point-to-line 垂直距离, 取 min
       若 min > max_correspondence_m → 丢
     用所有 inlier 点构造 J, e
     解 GN: dξ = -(J^T J)^{-1} J^T e
     更新 pose, 若 |dξ| < 1e-4 或 残差均值变化 < 1% → break
7. 算 QualityMetric (4 项, 按 spec §4.3 ⑥)
8. 状态机决策 (按 spec §5)
9. 发布: /tf, /bim/localization_status, /bim/m3_state

【D】yaml (src/bim_bringup/config/localizer.yaml)
完全按 spec §7 写, 但加 init_source 字段:

  init:
    init_source: "yaml"           # yaml / topic / both
    initial_pose:
      x: 0.0                       # 主 session 后续会更新此值
      y: 0.0
      yaw_rad: 0.0
    initial_pose_topic: "/bim/init_pose"

  data:
    bim_data_dir: "/home/zyj/bim_ws/bim_offline/output"
    load_l_map: true
    load_g_dist: true
    load_g_occ: true
    load_r_map: true
    load_c_map: false
    load_d_map: false

  filter:
    z_floor_m: 0.20
    z_ceiling_m: 2.50
    r_min_m: 0.5
    r_max_m: 12.0
    voxel_size_m: 0.10

  icp:
    max_iter: 10
    max_correspondence_m: 0.50
    convergence_xy_m: 1.0e-4
    convergence_yaw_rad: 1.0e-4
    l_map_grid_cell_m: 0.50

  quality:
    inlier_dist_m: 0.30
    inlier_ratio_thresh: 0.50
    mean_residual_thresh_m: 0.15
    cov_trace_thresh: 0.05
    free_space_consistency_thresh: 0.85
    free_space_safe_dist_m: 0.20

  state_machine:
    n_lost_frames: 5
    n_recover_frames: 3
    max_lost_seconds: 30.0
    first_frame_grace: true

  relocalize:
    enable_layer1: true
    layer1_xy_range_m: 0.5
    layer1_yaw_range_deg: 15.0
    enable_layer2: true
    layer2_seeds: 200
    enable_layer3: false

  predict:
    velocity_lpf_alpha: 0.3
    max_velocity_xy_mps: 2.0
    max_velocity_yaw_rad_s: 1.5

  tf:
    publish_mode: "direct"
    parent_frame: "map_bim"
    child_frame: "base_link"
    publish_rate_hz: 10.0
    freeze_on_lost: true

  status:
    publish_rate_hz: 5.0
    state_publish_rate_hz: 1.0

【E】rebuild + 烟测
cd ~/bim_ws
rm -rf build install log
colcon build --packages-select bim_msgs bim_map_server bim_bringup bim_localizer
# stderr 必须完全无 warning
source install/setup.bash

烟测命令 (主 session 后续会单独给 bag 路径, 你先把节点能起来即可):
  ros2 launch bim_localizer localizer.launch.py
  # 期望: 节点起来, 加载 L_map (报 num_walls), 进 TRACKING (因 init_source=yaml 默认), 等 /livox/lidar

===== 完成验收 (你要做的) =====
1. 粘贴: colcon build 完整 stderr (必须 0 warning 0 error)
2. 粘贴: ros2 launch 输出 (包括 L_map 加载日志、状态机进入 TRACKING 的日志)
3. 粘贴: ros2 topic list (确认 /tf, /bim/localization_status, /bim/m3_state 都在)
4. 粘贴: ros2 node info /bim_localizer
5. 报告:
   - L_map 加载多少段 (应 = 87, M1 基线)
   - L_map 网格索引建好后, 平均每 cell 多少条 line
   - ICP 函数文件路径 + 行号 (主 session 复核 Jacobian)

===== 不要做的事 =====
- 不要在没拿到 bag 路径时尝试播 bag (主 session 后续会单独给你 bag 路径 + 跑实测)
- 不要实现 LocalizerControl service (v1 不做)
- 不要实现 Layer 3 relocalize (v1 不做)
- 不要 commit (主 session 操作)
- 不要修改 bim_msgs / bim_scan_features (本任务范围只有 bim_localizer + bim_bringup/config)
- 不要发明新参数 / 新字段
- 不要简化 ICP Jacobian 公式 (按 verifier spec §4.4 字面写)

===== 反馈节奏 =====
- 任何 spec 不明确 / 编译报错 / 代码组织疑问, 先在 chat 问, 不要硬猜
- 写代码中途如果发现 spec 内部冲突 (有可能), 显式 ASK
````

---

## 6. 验收方法(没真值情况下)

### 6.1 阶段 1 验收(本派遣范围,agent 必须达到)

| 项 | 通过标准 |
|---|---|
| 构建 | colcon build 4 包齐过,**stderr 0 warning** |
| 文件范围 | `git status` 新增只有 `src/bim_localizer/` 和 `src/bim_bringup/config/localizer.yaml` |
| 节点起来 | `ros2 launch bim_localizer localizer.launch.py` 不崩溃 |
| L_map 加载 | 日志显示加载 87 段(M1 基线) |
| 状态机 | 启动后日志显示进入 TRACKING(因为 init_source=yaml) |
| topic 完整 | `/tf` `/bim/localization_status` `/bim/m3_state` 都在 list |
| Jacobian 字面对齐 | 主 session 复核 ICP 代码,J = `[n.x, n.y, n·(R(yaw+π/2)·p_lidar)]` |

### 6.2 阶段 2 验收(本派遣不做,主 session 拿到 init pose + bag 后做)

- 用真实 bag + 主 session 提供的 init pose 跑测试
- RViz 看 TF `map_bim → base_link` 是否贴着 BIM 地图、不漂移
- 视觉判定:小车运动时 TF 跟随合理(无跳变、无穿墙)
- ICP 收敛指标:`inlier_ratio > 0.5`,`mean_residual < 0.15m`
- 无真值,**不验位置精度**;只验"算法不发散 + 收敛指标合理"

---

## 7. agent 回来后的检查清单

| 项 | 通过标准 |
|---|---|
| 构建 0 warning | 必过 |
| 文件范围 | 严格 `src/bim_localizer/` + `src/bim_bringup/config/localizer.yaml` |
| init_source 三种模式 | 看代码 yaml/topic/both 三个分支都有实现(即使有的没测) |
| ICP Jacobian | 字面对齐 m2_verifier.md §4.4 line 187-188 |
| L_map 网格索引 | 看代码,构造 + 查询函数齐全 |
| QualityMetric 四项 | 按 spec §4.3 ⑥ 表格,4 项全实现 |
| 状态机 3 状态 | TRACKING / LOST + (yaml 模式下) 跳过 WAITING_INIT |
| TF 拓扑 | `parent=map_bim`,`child=base_link`,不发别的 TF |

任一项不过 → 让 agent 修订,不要主 session 自己改。

---

## 8. 主 session 后续动作(本派遣外)

1. **agent A 完成阶段 1** → 主 session 复核 → 通过
2. **派 agent B 实现 Phase 4 bim_pose_hough**(单次跑产出 init pose),dispatch 在 `docs/phase4_hough_dispatch.md`(待写)
3. **agent B 跑出 init pose** → 主 session 把 (x, y, yaw) 写入 `localizer.yaml`
4. **重启 M3 + 播 bag** → 走阶段 2 验收
5. **通过** → commit 全部 + 更新 memory(`m2-agent-roadmap.md` 加 M3 阶段 1 ✅)

---

## 9. 当前任务状态

| Task # | 状态 | 内容 |
|---|---|---|
| #5 | 即将 in_progress | 派 agent 实现 M3(本派遣) |
| #7 | 仍 pending | 录制 M3 用的运动段 rosbag(用户正在录) |
| 新增 | pending | 派 agent 实现 Phase 4 bim_pose_hough(待 #5 阶段 1 通过) |

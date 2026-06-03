# M2 实现 Roadmap（交付给 Agent 的执行计划）

**面向对象**：你（项目负责人），用来派遣多个 agent 完成 M2 实现。
**核心思路**：M2 太大,**不能**一口气派一个 agent 全干。拆 7 个阶段,每个阶段 self-contained,有明确的规格文档、边界、验收标准和"不做"清单。

---

## 0. 派遣 agent 前的准备

### 0.1 你必须先确认的环境

| 项 | 必须 | 验证命令 |
|---|---|---|
| ROS2 Humble | ✅ | `ros2 --version` 显示 humble |
| colcon | ✅ | `which colcon` |
| Eigen3 (≥ 3.3) | ✅ | `apt list --installed 2>/dev/null \| grep eigen` |
| OpenCV (≥ 4.5) | ✅ | `pkg-config --modversion opencv4` |
| PCL (≥ 1.12) | ✅ | `apt list --installed 2>/dev/null \| grep libpcl` |
| cnpy | ✅(手动 build) | header-only,从 GitHub clone |
| nlohmann_json | ✅ | `apt install nlohmann-json3-dev` |
| small_gicp | ⏳(M3 用) | M2 验收不需要 |
| livox_ros_driver2 | ⏳(真实 rosbag 才需要) | M2 验收可用 raycast_sim 替代 |

**M2 验收所需的最小集合**:ROS2 + colcon + Eigen + OpenCV + cnpy + nlohmann_json,不需要 livox driver(可以用仿真 rosbag)。

### 0.2 必读的设计文档(给 agent 引用)

每个阶段的 prompt 都会**强制 agent 严格按规格执行**,不要让 agent 即兴发挥:

| 节点 | 规格文档 |
|---|---|
| 全局架构 / 决策 | `docs/ARCHITECTURE.md` |
| 数据契约 | `INTERFACES.md` |
| bim_scan_features | `docs/m2_scan_features.md` |
| bim_pose_hough | `docs/m2_pose_hough.md` |
| bim_verifier | `docs/m2_verifier.md` |
| bim_init_node | `docs/m2_init_node.md` |
| bim_msgs / map_server / TF | `docs/m2_infra.md` |
| raycast_sim(并行) | `docs/raycast_sim.md` |

---

## 1. 阶段拆分与依赖

```
Phase 0  ROS2 环境就绪(你的责任,不派 agent)
   │
   ▼
Phase 1  bim_msgs              (1 天)  ── 所有后续阶段的基础
   │
   ├──────────────────────────────────────────┐
   ▼                                            ▼
Phase 2  bim_map_server        (2-3 天)   Phase R  raycast_sim(Python,可并行)
   │                                            │  规格已写 docs/raycast_sim.md
   │                                            │  待你派遣 agent 实现
   ▼                                            │
Phase 3  bim_scan_features     (3-5 天) ◀──────┘ 用 raycast_sim 输出测试
   │
   ▼
Phase 4  bim_pose_hough        (3-5 天)
   │
   ▼
Phase 5  bim_verifier          (4-6 天)
   │
   ▼
Phase 6  bim_init_node         (2-3 天)
   │
   ▼
Phase 7  bim_bringup + 集成测试 (2 天)
```

**总工期估算**:**3~4 周**,按顺序派 6~7 个 agent,每个 agent 一个阶段。

**不要并行派**:除了 Phase R(raycast_sim)和 Phase 2(map_server)以外的阶段必须串行,避免 agent 间互相 push/merge 冲突。

---

## 2. 每阶段的 Agent Prompt 模板

### 2.1 通用前缀(每个 prompt 都加上)

```
你是一名 C++/ROS2 工程师,在以下工程内工作:

工程根:/home/zyj/bim_ws
平台:Ubuntu 22.04 + ROS2 Humble
git 状态:目前 main 分支,所有 M1 产物已就绪(bim_offline/output/)

【硬性约束】
1. 严格按规格文档实现,不要即兴发挥
2. 不要修改其他已完成包的代码,除非规格明确要求
3. 不要新增规格之外的功能、字段、参数
4. 遇到规格不明确的地方,停下来 ASK,不要猜
5. 完成时跑通指定的验收命令,把输出粘到回复里
6. 用 colcon build --packages-select <你的包> 编译,失败必须修复后才算完成
```

---

### 2.2 Phase 1:bim_msgs

**规格**:`docs/m2_infra.md §1`
**输出**:`src/bim_msgs/`(可编译的 ROS2 message 包)
**预期工期**:1 天

**完整 prompt**:

```
[通用前缀]

【本阶段任务】
实现 ROS2 message 包 bim_msgs,提供 M2/M3 所需的 5 个 msg + 1 个 srv。

【规格文档】
/home/zyj/bim_ws/docs/m2_infra.md §1

【工作目录】
/home/zyj/bim_ws/src/bim_msgs/

【实现要点】
1. msg 定义:严格按 §1.2 字段定义,不增不减
   - ScanFeatures2D.msg
   - Pose2DHypothesis.msg
   - CandidateList.msg
   - LocalizationStatus.msg
   - StateInfo.msg
2. srv 定义:严格按 §1.3
   - ScanFeaturesControl.srv
3. CMakeLists.txt + package.xml 走 ROS2 Humble 标准:
   - find_package(rosidl_default_generators REQUIRED)
   - rosidl_generate_interfaces(${PROJECT_NAME} ...)
4. 依赖只声明:std_msgs / geometry_msgs / builtin_interfaces

【完成验收】
执行并把输出粘到回复里:
1. `colcon build --packages-select bim_msgs`(无 error/warning)
2. `source install/setup.bash`
3. `ros2 interface show bim_msgs/msg/ScanFeatures2D`
4. `ros2 interface show bim_msgs/srv/ScanFeaturesControl`

【不要做】
- 不要修改 bim_offline / docs / 任何其他目录
- 不要添加规格外的 msg / 字段
- 不要写实现代码(本阶段只定义接口)
```

---

### 2.3 Phase 2:bim_map_server

**规格**:`docs/m2_infra.md §2`
**依赖**:Phase 1 完成
**预期工期**:2~3 天

```
[通用前缀]

【本阶段任务】
实现 ROS2 节点 bim_map_server,加载 bim_offline/output/ 下的 M1 产物,
latched 发布给 RViz 可视化。

【规格文档】
/home/zyj/bim_ws/docs/m2_infra.md §2

【工作目录】
/home/zyj/bim_ws/src/bim_map_server/

【依赖】
- cnpy(读 .npz):github.com/rogersce/cnpy,header-only
- nlohmann_json(读 .json):apt install nlohmann-json3-dev
- pcl_conversions / sensor_msgs / nav_msgs / visualization_msgs

【实现要点】
1. 启动参数 bim_data_dir 默认 /home/zyj/bim_ws/bim_offline/output
2. 启动时一次性读取 7 个文件(见 INTERFACES.md):
   - M_sem.npz / G_occ.npy + G_occ_meta.json / G_dist.npz
   - L_map.npz / C_map.npz / R_map.json / D_map.npz + index
   * D_map 本节点不发,但读了打印一下数字
3. 5 个 latched topic(QoS = rclcpp::QoS(1).transient_local()):
   - /bim/M_sem (PointCloud2)        — 启动按 voxel 0.10m 降采样
   - /bim/G_occ (OccupancyGrid)
   - /bim/G_dist (OccupancyGrid)      — 距离量化到 0-100 uint8
   - /bim/L_map (MarkerArray)         — LINE_LIST
   - /bim/C_map (MarkerArray)         — SPHERE
4. 1Hz 心跳 timer 打印 "alive",不重发数据
5. launch 文件放 src/bim_bringup/launch/map_server.launch.py
   * 注:bim_bringup 包此阶段先只放这一个 launch 文件,不要做更多

【完成验收】
1. `colcon build --packages-select bim_map_server`
2. `ros2 launch bim_bringup map_server.launch.py`
3. 在另一终端:
   - `ros2 topic list | grep /bim/`(应有 5 个)
   - `ros2 topic echo /bim/G_occ --once`(应非空)
   - `ros2 topic info /bim/M_sem --verbose`(QoS Durability 应为 TRANSIENT_LOCAL)
4. 打开 RViz2,添加各 topic,截图(描述你看到了什么)

【不要做】
- 不要订阅任何 topic
- 不要发布 D_map 到 topic
- 不要实现算法节点逻辑
- 不要修改 bim_msgs
```

---

### 2.4 Phase 3:bim_scan_features

**规格**:`docs/m2_scan_features.md`
**依赖**:Phase 1(bim_msgs)+ Phase R(raycast_sim,用来测试)
**预期工期**:3~5 天

```
[通用前缀]

【本阶段任务】
实现 ROS2 节点 bim_scan_features,订阅 /livox/lidar,按路线 (b)(投影
栅格 + Hough)产出 L_lidar / C_lidar,发布到 /bim/scan_features。

【规格文档】
/home/zyj/bim_ws/docs/m2_scan_features.md

【工作目录】
/home/zyj/bim_ws/src/bim_scan_features/

【依赖】
- bim_msgs(Phase 1 已完成)
- OpenCV(HoughLinesP)
- PCL(voxel downsample)
- Eigen(几何)

【实现要点】
1. 订阅:
   - /livox/lidar (PointCloud2)
   - /bim/start_init(可选,通过 service /bim/scan_features/control 触发更稳)
2. 实现 ScanFeaturesControl service:{start, stop, reset}
3. 算法严格按规格 §4.1 八步流程:
   ring buffer → z 滤波 → voxel → xy 投影栅格 → 形态学闭运算 →
   HoughLinesP → line merging → 角点交点
4. 发布:/bim/scan_features (ScanFeatures2D)
5. yaml 参数走 src/bim_bringup/config/scan_features.yaml(§5)
6. 复用 bim_offline.build_corners 的算法逻辑:**翻译**成 C++,不要 import Python

【完成验收】
1. `colcon build --packages-select bim_scan_features`
2. 准备 raycast_sim 输出的仿真 rosbag(/home/zyj/bim_ws/tools_eval/raycast_sim/output/209_door_static.bag/)
   * 如果该 rosbag 还没生成,先停下找用户
3. 启动节点 → ros2 bag play 仿真包 → 发 service start
4. ros2 topic echo /bim/scan_features --once
5. 数值检查(粘到回复里):
   - num_corners ∈ [4, 15]
   - num_lines ∈ [5, 20]
   - 角点 xy 范围合理(单帧 scan 大约 < 15m 半径)

【不要做】
- 不要做 motion compensation(模式 A 静止)
- 不要在本节点算 triangle / hash(那是 pose_hough 的活)
- 不要修改 bim_msgs / bim_map_server / bim_offline
```

---

### 2.5 Phase 4:bim_pose_hough

**规格**:`docs/m2_pose_hough.md`
**依赖**:Phase 1 + Phase 3
**预期工期**:3~5 天

```
[通用前缀]

【本阶段任务】
实现 ROS2 节点 bim_pose_hough,订阅 /bim/scan_features,启动时加载
D_map,通过 triangle descriptor + hash 查表 + Umeyama + Hough 投票,
发布 top-K 候选位姿到 /bim/init_candidates。

【规格文档】
/home/zyj/bim_ws/docs/m2_pose_hough.md
/home/zyj/bim_ws/docs/ARCHITECTURE.md §11.1(已知风险:D_map 周长门槛偏紧)

【工作目录】
/home/zyj/bim_ws/src/bim_pose_hough/

【依赖】
- bim_msgs / cnpy / nlohmann_json / Eigen

【实现要点】
1. 启动时读 bim_offline/output/D_map.npz + D_map_index.json + L_map.npz + G_occ.npy
2. 算法严格按规格 §4 五步流程:
   triangle 枚举 → hash 查表 → Umeyama + 三重剪枝 → 高斯 splatting → NMS top-K
3. **顶点对应**:按 §4.3"边长 rank 标签法",等腰退化时双投票
4. **Umeyama**:用 Eigen::umeyama(scan_pts, bim_pts, false)
5. **剪枝**:残差 / 手性 / 地图域(§4.3 三重剪枝表)
6. **Hough**:稀疏 hash_map<uint64, BinAccumulator>,3×3×3 splatting,yaw mod 180
7. **启动 assert**:从 D_map_index.json 读出 bin_size / hash_strategy,
   与 yaml 不一致时 RCLCPP_FATAL + return
8. yaml:src/bim_bringup/config/pose_hough.yaml(§6)

【完成验收】
1. `colcon build --packages-select bim_pose_hough`
2. 启动 map_server + scan_features + pose_hough
3. ros2 bag play 仿真 rosbag
4. ros2 topic echo /bim/init_candidates --once
5. 数值检查(粘到回复):
   - candidates 数量 ∈ [1, 10]
   - top-1 候选的 (x, y) 应在 209 门口真值 ±1m,yaw 在真值 ±10°
   - support_count ≥ 3

【不要做】
- 不要重新算 scan-side corners(用上游 scan_features 的输出)
- 不要做 verification(那是 verifier 的活)
- 不要修改 D_map.npz(它是 M1 产物,只读)
- 不要尝试自动调整 min_perim 参数(那是 v2 的事)
```

---

### 2.6 Phase 5:bim_verifier

**规格**:`docs/m2_verifier.md`
**依赖**:Phase 1 + Phase 4
**预期工期**:4~6 天(短 ICP 是难点)

```
[通用前缀]

【本阶段任务】
实现 ROS2 节点 bim_verifier,订阅 /bim/init_candidates,通过 5 关
级联验证产出 best_pose + status,发布到 /bim/localization_status。

【规格文档】
/home/zyj/bim_ws/docs/m2_verifier.md

【工作目录】
/home/zyj/bim_ws/src/bim_verifier/

【依赖】
- bim_msgs / cnpy / nlohmann_json / Eigen
- 不依赖 small_gicp / Ceres(本阶段用手写 2D point-to-line Gauss-Newton)

【实现要点】
1. 启动时读 G_occ.npy + G_dist.npz + L_map.npz + R_map.json + M_sem.npz(M_sem 留给 M3,本阶段可读但不用)
2. 级联严格按规格 §3 五关流程
3. ① Room containment:Ray casting 算法判点在多边形内 + G_occ 查表
4. ② Wall alignment:用 G_dist O(1) 查表(§4.2)
5. ③ Free-space conflict:DDA raycast on G_occ(§4.3)
6. ④ Short ICP:**2D point-to-line on L_map**,Gauss-Newton 10 iter,
   L_map 建网格索引加速最近线段查找(§4.4 算法伪代码 + Jacobian 公式)
7. ⑤ 综合分数 S_k + 三态判定(§4.5)
8. yaml:src/bim_bringup/config/verifier.yaml(§6)

【完成验收】
1. `colcon build --packages-select bim_verifier`
2. 启动全链路 map_server + scan_features + pose_hough + verifier
3. ros2 bag play 仿真 rosbag
4. ros2 topic echo /bim/localization_status --once
5. 数值检查(粘到回复):
   - status == SUCCESS(STATUS_SUCCESS = 1)
   - best_pose 偏离真值 < 0.20m / 2°
   - confidence(S_best)> S_pass(0.6)
   - num_candidates_passed ≥ 1

【不要做】
- 不要用 small_gicp(M3 才用)
- 不要尝试做 6-DoF ICP(本 verifier 是 2D)
- 不要重写 G_dist / L_map(读 M1 产物)
- 不要修改之前阶段的节点
```

---

### 2.7 Phase 6:bim_init_node

**规格**:`docs/m2_init_node.md`
**依赖**:Phase 1 + Phase 3 + Phase 5
**预期工期**:2~3 天

```
[通用前缀]

【本阶段任务】
实现 ROS2 节点 bim_init_node:M2 唯一状态机,编排 scan_features /
pose_hough / verifier 的执行节奏,SUCCESS 时输出一次性 /bim/init_pose。

【规格文档】
/home/zyj/bim_ws/docs/m2_init_node.md

【工作目录】
/home/zyj/bim_ws/src/bim_init_node/

【依赖】
- bim_msgs / rclcpp / geometry_msgs

【实现要点】
1. 3 状态:IDLE / ACCUMULATING / DONE(FAILED 视作 ACCUMULATING 的失败终态)
2. 订阅 /bim/start_init + /bim/localization_status
3. 进 ACCUMULATING 时调 service /bim/scan_features/control{action=START}
   出 ACCUMULATING 时调 {action=STOP}
4. 20s 超时定时器
5. 三个 latched 输出 topic:
   - /bim/init_pose (PoseWithCovarianceStamped, transient_local)
   - /bim/init_done (Empty, transient_local)
   - /bim/init_failed (Empty, transient_local)
6. 1Hz 发 /bim/m2_state (bim_msgs/StateInfo)
7. **本节点不发 TF**(规格 §5.3)
8. yaml:src/bim_bringup/config/init_node.yaml(§7)

【完成验收】
1. `colcon build --packages-select bim_init_node`
2. 集成测试(全 M2 链路):
   a. 启动 map_server + scan_features + pose_hough + verifier + init_node
   b. ros2 bag play 仿真 rosbag(可循环 play 多次)
   c. ros2 topic pub --once /bim/start_init std_msgs/msg/Empty "{}"
3. 数值检查(粘到回复):
   - /bim/m2_state 状态转换序列:IDLE → ACCUMULATING → DONE
   - /bim/init_pose 收到一次,精度同 verifier
   - /bim/init_done 收到一次
4. 超时测试:仿真 rosbag 用墙体内位姿(不会 SUCCESS)→ 20s 后 /bim/init_failed

【不要做】
- 不要发 TF(规格反复强调)
- 不要发 /bim/pose(那是 M3 的活)
- 不要在本节点重做 verification 或 scoring
- 不要让节点 SUCCESS 后 shutdown
```

---

### 2.8 Phase 7:集成 + bim_bringup launch

**规格**:综合所有文档
**依赖**:Phase 2~6 全部完成
**预期工期**:2 天

```
[通用前缀]

【本阶段任务】
完成 src/bim_bringup/ 包:统一 launch 文件、参数文件、URDF / static TF,
让用户一行命令启动整套 M2,并跑通仿真端到端冒烟测试。

【规格文档】
/home/zyj/bim_ws/docs/m2_infra.md §3-§4(TF tree + topic 总线)
/home/zyj/bim_ws/docs/m2_*.md 全部参数 yaml 部分

【工作目录】
/home/zyj/bim_ws/src/bim_bringup/

【实现要点】
1. launch 文件:
   - map_server.launch.py(已有,Phase 2 写过)
   - m2_full.launch.py:启动 map_server + scan_features + pose_hough + verifier + init_node
   - static_tf.launch.py:base_link → livox_frame 占位外参(数值用 0.10 0.0 0.45 0 0 0)
2. 把所有 yaml 配置统一在 config/ 下,每个节点对应一个文件
3. 写 src/bim_bringup/README.md,告诉使用者:
   - 环境依赖
   - 怎么用 raycast_sim 出 rosbag
   - 怎么启 M2 全链路
   - 怎么发 /bim/start_init 触发

【完成验收】
1. `colcon build`(全 workspace)无 error
2. 用 raycast_sim 出 209 门口仿真 rosbag
3. 一行启动:`ros2 launch bim_bringup m2_full.launch.py`
4. 另一终端:
   a. `ros2 bag play <仿真包> --loop`
   b. `ros2 topic pub --once /bim/start_init std_msgs/msg/Empty "{}"`
5. 等待并检查(粘到回复):
   - /bim/init_pose 收到,偏差 < 0.20m / 2°
   - /bim/m2_state 序列 IDLE → ACCUMULATING → DONE
   - 端到端时延 < 30s

【不要做】
- 不要修改任何 Phase 1-6 的节点代码(除非发现 launch 暴露的 bug,这种 case 先报告)
- 不要做 M3 相关的事
- 不要做"无 rosbag 也能跑"的兜底(那不是 M2 验收场景)
```

---

## 3. 派遣 agent 的工作流程

### 3.1 每个阶段开始前

1. 你检查上一阶段 agent 的产出(代码 + 验收输出)
2. 你做 `git status` 看 agent 改了哪些文件,符合预期才合并
3. 你 `colcon build` 重新验证一遍
4. 然后才派下一阶段的 agent

### 3.2 派遣 agent 时

复制本文档 §2 对应阶段的完整 prompt(含通用前缀),粘到 agent 输入框。

### 3.3 agent 完成后

1. 让 agent 把验收命令的输出粘到回复里
2. 你独立跑一遍验收命令复核
3. 如果 agent 偏离规格、自作主张加了字段或功能,**让它回退**,不要妥协(规格漂移会让后面阶段塌方)

### 3.4 卡住时

- agent 说"规格里 X 没说清楚":你来看,补规格文档,**不要让 agent 猜**
- agent 跑不通 colcon build:让它把 error 完整粘出来,你判断是规格问题还是 agent 的代码 bug
- agent 改了非本阶段范围的文件:让它撤销,严格区分阶段边界

---

## 4. 风险清单

| 风险 | 缓解 |
|---|---|
| D_map 周长门槛偏紧导致 Phase 4 init 失败 | 已记在 ARCHITECTURE.md §11.1,Phase 4 agent 看到 prompt 里就有提醒;真出问题再启动 v2 升级,不要在 M2 中途改 |
| 仿真 rosbag 还没出来,Phase 3 卡住 | Phase R(raycast_sim)需要你在 Phase 1-2 期间派出去,否则 Phase 3 会卡;规格在 docs/raycast_sim.md |
| agent 改了 bim_offline 的 Python 代码 | prompt 里反复强调"只动本阶段目录" |
| Phase 5 短 ICP 写不对 | Jacobian 公式已在 m2_verifier.md §4.4 给了,如果 agent 还写错,加一个单元测试要求 |
| Phase 7 集成时发现 msg / topic 名不一致 | 这是规格漂移信号,溯源到第几阶段的 agent 偏离了 INTERFACES.md |

---

## 5. 全 M2 完成后的下一步

1. 用真实 rosbag(209 关门 5s 静止)替换仿真,**真正验收 M2**
2. 进入 M3 设计:semantic ICP / tracking confidence / LOST detection
3. 评估 v2 hash 升级是否启动(D_map.bin_size + 周长门槛 + wall_angles 加入 hash)

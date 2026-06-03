# Phase 4 bim_pose_hough 实现 agent 派遣文档

**日期**:2026-05-14
**目的**:实现 ROS2 节点 bim_pose_hough,**单次跑产出 init pose 数字**,供 M3 yaml 填值用
**与 M3 关系**:解耦——hough 跑完输出 (x, y, yaw),主 session 手动填入 `localizer.yaml`,M3 重启即可用

---

## 1. 背景

| 项 | 状态 / 决策 |
|---|---|
| Phase 4 spec | `docs/m2_pose_hough.md` 已就绪,258 行 |
| 与 M2 全链路关系 | **本任务作为独立工具用**,产出 init pose 数字;M2 Phase 5/6/7 后续单独实现 |
| 与 M3 关系 | 离线 calibration:hough 跑完 → 写 init pose 进 `localizer.yaml` → M3 启 |
| Phase 3 状态 | 已实现,代码冻结(未 commit),但**可以编译运行** |
| 包名 | **`bim_pose_hough`**(spec / handoff §4 名称) |
| D_map 风险 | spec §11.1 + memory `m2-pose-hough` 注:`min_perim=9.0` 偏大,209 视野预期能跑通,失败则启 v2 |

---

## 2. 路径校验

| 引用 | 实际路径 | 状态 |
|---|---|---|
| Phase 4 spec | `docs/m2_pose_hough.md` | ✅ 258 行,11 节 |
| Phase 4 算法 memory | `~/.claude/projects/.../memory/m2-pose-hough.md` | ✅ |
| 已知风险 | `docs/ARCHITECTURE.md §11.1` + memory `dmap-v2-deferred` | ✅ |
| D_map 产物 | `bim_offline/output/D_map.npz` + `D_map_index.json` | ✅(M1 基线) |
| L_map 产物 | `bim_offline/output/L_map.npz` | ✅ |
| G_occ 产物 | `bim_offline/output/G_occ.npy` + `G_occ_meta.json` | ✅ |
| 上游 Phase 3 | `src/bim_scan_features/`(未 commit 但可编译) | ✅ |
| ScanFeatures2D msg | `src/bim_msgs/msg/ScanFeatures2D.msg` | ✅ |
| 输出 msg | `src/bim_msgs/msg/{CandidateList, Pose2DHypothesis}.msg` | ✅ 字段齐全 |
| init2 bag | `<INIT2_PATH>` | ⚠️ 等用户给绝对路径 |
| cnpy 复用 | `src/bim_map_server/third_party/cnpy/` | ✅ Phase 2 已 vendor |

---

## 3. 关键设计偏离 spec(必须告诉 agent)

### 3.1 输出方式:不光发 topic,还要 console 打印 top-1
原 spec:发 `/bim/init_candidates`(CandidateList)给下游 verifier

新增要求:**top-1 候选必须同时 RCLCPP_INFO 打印**,格式:
```
[bim_pose_hough] TOP-1 init_pose: x=22.323 y=6.691 yaw_rad=1.732 (yaw_deg=99.23)
                 hough_score=12.5 support_count=8 coverage=2.34m
                 bin=(112, 33, 50)
```
理由:主 session 要把这个数字**手动复制**到 `localizer.yaml.init.initial_pose`,console 比 ros2 topic echo 直观。

### 3.2 不依赖 verifier
原 handoff §4 验收期望 top-1 距真值 < 1m,这是 verifier 通过后的精度。**本任务 verifier 未实现**,top-1 直接是 hough 输出,精度可能差一些(0.5~1m 范围合理)。

### 3.3 单次跑模式
spec 默认是节点常驻、每次收到新 ScanFeatures2D 就跑一次。**保持这个设计**,但烟测时只触发一次:
- 起节点 → 播 bag → 发 scan_features service trigger → 等 hough 输出 → 看 console 打印 → 主 session 截一次值即可

---

## 4. 验收(没真值情况下)

| 项 | 通过标准 |
|---|---|
| 构建 | colcon build 6 包齐过(含 Phase 3 同步编),stderr 0 warning |
| 文件范围 | `git status` 新增只有 `src/bim_pose_hough/` + `src/bim_bringup/config/pose_hough.yaml` |
| 启动 assert | yaml 里改 `bin_size_m` 为非法值重启,节点必须 RCLCPP_FATAL 退出 |
| candidates 数量 | 1 ≤ K ≤ 10(spec §4.5) |
| top-1 输出 | console 打印 (x, y, yaw, hough_score, support_count, coverage) |
| support_count | top-1 ≥ 3(弱筛过线) |
| coverage | top-1 ≥ 1.0m(弱筛过线) |
| **位置合理性** | top-1 (x, y) 应落在 BIM 209 房间 polygon 内,主 session 用 R_map.json 验证;**没真值,不验绝对精度** |
| **目测合理性** | 主 session 拿用户给的目测真值,top-1 距它 < 1.5m(放宽,因没 verifier 精修) |

**candidates = 0 怎么办**:大概率 D_map `min_perim=9.0` 把 scan 三角形过滤光(已知风险 §11.1)。**先回报告**,不要 agent 自己改 D_map 参数(D_map 是 M1 产物,只读)。

---

## 5. 派遣 prompt(直接复制给新 session)

````
你的任务:实现 ROS2 节点 bim_pose_hough,单次跑产出 BIM init pose 数字。
工程根 /home/zyj/bim_ws,ROS2 Humble,C++17。

【硬性约束】
1. 严格按 spec docs/m2_pose_hough.md 实现,不要即兴
2. 不要修改其他已完成包(bim_msgs / bim_map_server / bim_scan_features / bim_bringup)
3. 不要新增 spec 之外的字段、参数
4. 不要在工程根创建新目录(只动 src/bim_pose_hough/ + src/bim_bringup/config/)
5. spec 不明确停下来 ASK,不要猜
6. yaml 走 src/bim_bringup/config/pose_hough.yaml,launch 用 parameters=[yaml_path]
7. colcon build stderr 必须 0 warning
8. 完成时跑通烟测,贴输出

===== 必读上下文(顺序读完) =====
1. /home/zyj/.claude/projects/-home-zyj-bim-ws/memory/MEMORY.md
   重点:m2-pose-hough / dmap-v2-deferred / m1-acceptance-baseline / raycast-sim-spec
2. docs/m2_pose_hough.md          —— Phase 4 完整 spec (258 行)
3. docs/ARCHITECTURE.md §11.1     —— D_map min_perim 偏大已知风险
4. INTERFACES.md §5 §6            —— C_map / D_map 字段契约
5. src/bim_msgs/msg/{ScanFeatures2D, CandidateList, Pose2DHypothesis}.msg

===== 现有接口(必须复用,不要新建) =====

bim_msgs/msg/Pose2DHypothesis.msg 已含:
  float64 x, y, yaw
  float32 hough_score
  uint32 support_count
  float32 support_coverage
  int32 bin_ix, bin_iy, bin_iyaw
→ 直接用,字段名严格对应 spec §5。

bim_msgs/msg/CandidateList.msg 已含:
  std_msgs/Header header (frame_id="map_bim")
  Pose2DHypothesis[] candidates
→ 直接用,header.frame_id 必填 "map_bim"。

===== 关键偏离 spec(必看) =====

【偏离 1】top-1 console 打印
除了发 /bim/init_candidates topic, 每次出 candidates 时, top-1 必须 RCLCPP_INFO 打印:
  [bim_pose_hough] TOP-1 init_pose: x=<x:.6f> y=<y:.6f> yaw_rad=<yaw:.6f> (yaw_deg=<yaw_deg:.2f>)
                   hough_score=<weight:.2f> support_count=<n> coverage=<cov:.2f>m
                   bin=(<ix>, <iy>, <iyaw>)
理由:主 session 要把这个数字手动复制到 localizer.yaml。

【偏离 2】不依赖 verifier
top-1 是 hough 原始输出, 不经过 ICP 精修。精度可能 0.5-1m, 这是预期。

【偏离 3】启动 assert (spec §4.2 强调)
从 D_map_index.json 读出 bin_size_m / hash_strategy / knn / min_perim / max_perim,
与 pose_hough.yaml 不一致 → RCLCPP_FATAL + return -1。
不一致 abort 防止 hash mis-match 跑出脏候选。

===== 实现要点 =====

【A】包骨架
- 新建 src/bim_pose_hough/, ament_cmake + C++17
- 依赖:rclcpp / sensor_msgs / geometry_msgs / Eigen / cnpy / nlohmann_json / bim_msgs
- cnpy 复用 src/bim_map_server/third_party/cnpy/(target_include + 链接 cnpy_vendor)
  不要再 vendor 一份
- 入口: src/pose_hough_node.cpp
- launch: launch/pose_hough.launch.py

【B】启动加载
1. 读 yaml (ROS param)
2. 加载 M1 产物:
   - D_map.npz (cnpy) → 内存 triplet / side_lengths / hash 数组
   - D_map_index.json (nlohmann_json) → bin_size / hash_strategy /
     hash_to_triplets 倒排表 → unordered_map<uint64, vector<int>>
   - L_map.npz → wall_segments + wall_angles (Phase 4 不直接用 L, 但顶点对应需要 C_map?
     看 spec §4.3, 实际只用 C_map; 但 C_map 在哪里加载? 看 spec §4.1: 上游 scan_features
     提供 C_lidar, BIM 侧的 C_map 已在 D_map.npz 的 triplet 索引里隐式编码)
   - L_map 仍要加载: §4.3 三重剪枝里"地图域"要查 G_occ; G_occ + G_occ_meta 必读
   - C_map.npz → BIM 侧角点坐标, 用于 Umeyama 时反查 triplet 顶点
3. 启动 assert:
   yaml.bin_size_m == D_map_index.json["bin_size_m"]
   yaml.hash_strategy == D_map_index.json["hash_strategy"]  (= "side_lengths_only_v1")
   yaml.knn_for_triplets == D_map_index.json[...knn...]  (如果 json 里有)
   yaml.min_triangle_perimeter_m == D_map_index.json[...min_perim...]
   yaml.max_triangle_perimeter_m == D_map_index.json[...max_perim...]
   任一不一致 RCLCPP_FATAL("yaml mismatch with D_map_index: %s"), return -1

【C】算法严格按 spec §4 五步
① scan triangle 枚举 (§4.1): KNN k=8 (或 min(8, M'-1)), 套周长门槛
② hash 查 D_map_index (§4.2): sorted side_lengths → 量化 bin_size → uint64 hash
③ 顶点对应 + Umeyama (§4.3):
   - rank-label 顶点对应规则
   - 等腰退化时双投票
   - Eigen::umeyama(scan_pts, bim_pts, /*with_scale=*/false)
   - 三重剪枝: 残差 < 0.05 m² / 手性 det(R) ≈ +1 / 地图域 G_occ
④ Hough 投票 (§4.4):
   - 稀疏 unordered_map<uint64, BinAccumulator>, key = (ix<<32)|(iy<<16)|iyaw
   - 3×3×3 高斯 splatting, σ=1 bin
   - yaw mod 180 (不能跨负, splatting 邻居 (iyaw+1) mod 180)
⑤ Top-K + NMS + 弱筛 (§4.5):
   K=10, NMS bin-距离 > 2, support_count ≥ 3, coverage ≥ 1.0m

【D】输出
- 发 /bim/init_candidates (CandidateList), header.frame_id = "map_bim"
- 每次出 candidates 时, top-1 RCLCPP_INFO 打印 (格式见上)

【E】订阅 + 触发
- 订 /bim/scan_features (ScanFeatures2D) - 来自上游 bim_scan_features
- 每收到一条 scan_features 就跑一次 hough, 出 candidates

【F】yaml (src/bim_bringup/config/pose_hough.yaml) — 严格按 spec §6:

  data:
    bim_data_dir: "/home/zyj/bim_ws/bim_offline/output"

  triangle:
    knn_for_triplets: 8                  # 必须等于 D_map 同名 (启动 assert)
    min_triangle_perimeter_m: 9.0        # 同上
    max_triangle_perimeter_m: 30.0       # 同上

  hash:
    bin_size_m: 0.02                     # 必须等于 D_map_index.json (启动 assert)
    strategy: "side_lengths_only_v1"     # 同上

  procrustes:
    residual_threshold_m2: 0.05
    chirality_tolerance: 1.0e-3

  hough:
    dx_m: 0.20
    dy_m: 0.20
    dyaw_deg: 2.0
    splat_neighborhood: 1                # 1 = 3×3×3

  top_k:
    K: 10
    nms_bin_distance: 2
    min_support_count: 3
    min_coverage_m: 1.0

【G】rebuild + 烟测
cd ~/bim_ws
rm -rf build install log
colcon build --packages-select bim_msgs bim_map_server bim_bringup bim_scan_features bim_pose_hough
# stderr 必须完全无 warning
source install/setup.bash

烟测脚本 (4 个终端):
  # 终端 A: 起 bim_scan_features
  ros2 launch bim_scan_features scan_features.launch.py   # (或 m2_phase3_status.md §8 提到的命令)

  # 终端 B: 起 bim_pose_hough
  ros2 launch bim_pose_hough pose_hough.launch.py

  # 终端 C: 播 init2 bag (主 session 后续会给你路径)
  ros2 bag play <INIT2_PATH> --clock

  # 终端 D: 触发 scan_features 累积
  ros2 service call /bim/scan_features/control bim_msgs/srv/ScanFeaturesControl "{action: 1}"

期望:
- 终端 A 输出 ScanFeatures2D 发布日志 (num_corners ≥ 4)
- 终端 B 输出 TOP-1 INFO 日志 (上面 §偏离 1 格式)
- 终端 B 不 abort (说明 yaml/D_map 一致)

===== 完成验收 (你要做的) =====
1. 粘贴: colcon build 完整 stderr (0 warning 0 error)
2. 粘贴: ros2 launch bim_pose_hough 启动输出 (含 D_map 加载日志)
3. 粘贴: TOP-1 console 输出完整一行
4. 粘贴: ros2 topic echo /bim/init_candidates --once (完整 yaml)
5. 报告:
   - D_map.npz 加载多少个 triplet (M1 基线 ~5000-15000)
   - hash_to_triplets 不同 hash 数 / total triplet
   - candidates 数量 (1 ≤ K ≤ 10)
   - top-1 support_count, coverage
   - hough 函数主文件路径 + Umeyama / NMS / 弱筛代码行号 (主 session 复核)

===== 不要做的事 =====
- 不要在没拿到 bag 路径时跑 init2; 主 session 后续会单独给 bag + 真值粗估
- 不要修改 D_map.npz / D_map_index.json (M1 产物, 只读)
- 不要自动调整 min_perim / max_perim (那是 D_map v2 升级, 见 ARCHITECTURE.md §11.1)
- 不要 commit (主 session 操作)
- 不要修改 bim_msgs / bim_scan_features 任何代码
- 不要实现 verifier (那是 Phase 5)
- 不要简化 spec 五步, 一步不能少

===== 反馈节奏 =====
- spec 不明确 / 编译报错 / candidates = 0 / yaml assert 报错, 先在 chat 问
- 跑出 top-1 后, 把数字粘到回复, 主 session 来判定是否合理
````

---

## 6. agent 回来后的检查清单

| 项 | 通过标准 |
|---|---|
| 构建 0 warning | 必过 |
| 文件范围 | 严格 `src/bim_pose_hough/` + `src/bim_bringup/config/pose_hough.yaml` |
| 启动 assert | 改 yaml 非法值实测 abort,看 cpp 代码有对应 `RCLCPP_FATAL` |
| 五步算法齐 | 看 cpp 源码,有 5 个独立函数对应 triangle 枚举 / hash / Umeyama / Hough / NMS |
| top-1 console 打印 | 字面对照 §偏离 1 格式 |
| candidates 落在 209 内 | 主 session 用 R_map.json 验:R_map["rooms"]中 id=4 的 polygon 包含 top-1 (x, y) |
| 与目测真值距离 | < 1.5m(放宽,无 verifier) |
| support_count, coverage | ≥ 3 / ≥ 1.0m |

任一项不过 → 让 agent 修订,不要主 session 自己改。

---

## 7. 主 session 后续动作

1. **agent B 完成** → 主 session 复核 → 通过
2. **拿 top-1 (x, y, yaw)** → 填入 `src/bim_bringup/config/localizer.yaml` `init.initial_pose`
3. 重启 M3(agent A 已完成)+ 播 running2 bag → 走 M3 阶段 2 验收
4. 通过 → 三件一起 commit:bim_scan_features + bim_pose_hough + bim_localizer + 三个 yaml + memory 更新

---

## 8. 当前任务状态

| Task # | 状态 | 内容 |
|---|---|---|
| #5 | in_progress | 派 agent 实现 M3(本派遣的对偶,并行) |
| #8 | 即将 in_progress | 派 agent 实现 Phase 4(本派遣) |
| #7 | pending | 录制 M3 用的运动段 rosbag(用户 running2,已录) |
| 新 | pending | 主 session:用 hough 输出更新 localizer.yaml,跑 M3 阶段 2 |

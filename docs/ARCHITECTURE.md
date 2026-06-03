# 系统架构

**项目**: BIM 先验地图 LiDAR 定位 demo (v0.2)
**日期**: 2026-05-13
**方案文档**: `/home/zyj/Report_Friday/bim_lidar_localization_demo_方案_v0.2_变量说明版.md`

---

## 1. 总体定位

> "BIM 先验地图 + scan-to-BIM"，**不做完整 SLAM**。
> 输入：Mid-360 LiDAR + IMU + BIM 文件
> 输出：机器人在 BIM 坐标系下的 6-DoF 位姿（10Hz+）

**不依赖**任何在线 SLAM（FAST-LIO 之类只作验证基线）。

---

## 2. 三段式流水线

```
┌─────────────────────────┐   ┌─────────────────────────┐   ┌──────────────────────┐
│  M1 离线预处理 (Python) │   │   M2/M3 在线 (C++/ROS2) │   │   评估 (Python)      │
│  bim_offline/           │   │   src/                   │   │   tools_eval/        │
├─────────────────────────┤   ├─────────────────────────┤   ├──────────────────────┤
│  IFC → M_sem            │   │  /livox/lidar  ─┐        │   │  rosbag 回放        │
│       → G_occ           │──▶│  /livox/imu   ──┤        │──▶│  对比基线 (师兄)    │
│       → R_map           │   │                  ▼        │   │  ATE / RPE          │
│       → L_map           │   │  Pose Hough (M2)         │   │  trajectory plots   │
│       → C_map           │   │  Verification             │   │                      │
│       → D_map           │   │  Semantic ICP (M3)       │   │                      │
│       → G_dist          │   │                          │   │                      │
│                          │   │  ▶ /bim/pose            │   │                      │
│  (跑几次，落盘)         │   │    map_bim→base_link     │   │                      │
└─────────────────────────┘   └─────────────────────────┘   └──────────────────────┘
       ▲                                ▲
       │ .npz / .json (语言无关)        │
       └────────────────────────────────┘
```

**关键边界**：Python 和 C++ 仅通过文件交换数据，无运行时耦合。

---

## 3. 技术栈

| 层 | 语言 | 主要库 | 说明 |
|---|---|---|---|
| 离线 | Python 3.10+ | ifcopenshell / numpy / scipy / shapely / open3d | 跑几次，重 IO/几何 |
| 在线 | C++17 | ROS2 Humble / PCL / Eigen / Ceres / small_gicp | 实时 10~50Hz |
| 评估 | Python | rosbags / evo / matplotlib | 离线分析 |
| 平台 | Ubuntu 22.04 | — | — |

---

## 4. 坐标系与命名约定

| frame_id | 角色 |
|---|---|
| `map_bim` | 全局 BIM 坐标系，z 朝上，单位 m。**所有定位输出的目标系** |
| `odom` | 漂移系（可选，用于 IMU 短时积分） |
| `base_link` | 机器人本体 |
| `livox_frame` | Mid-360 自带系 |

**变量命名**：`T_a_b` 表示 "b 在 a 系下的位姿"，对点变换方向为 `p_a = T_a_b @ p_b`。

---

## 5. 数据产物（M1 离线 → M2/M3 在线）

详细字段定义见 `INTERFACES.md`。

| 产物 | 文件 | 形态 | 用途 |
|---|---|---|---|
| `M_sem` | `M_sem.npz` | 语义点云（266k 点，含 normals） | M3 ICP 配准 |
| `G_occ` | `G_occ.npy` + meta | 2D 占据栅格 (351×451, 0.1m) | M2 自由空间约束 |
| `R_map` | `R_map.json` | 房间 + 门拓扑图 | M2 候选剪枝 |
| `L_map` | `L_map.npz` | 2D 墙线段 | M2 / M3 几何特征 |
| `C_map` | `C_map.npz` | 角点 | M2 投票特征 |
| `D_map` | `D_map.npz` + index | 三角描述子 + hash | M2 全局快速匹配 |
| `G_dist` | `G_dist.npz` | 距离场 | M2 verify / M3 outlier |

**依赖关系**：

```
   IFC
    │
    ├──► ifc_to_sem_cloud ─► M_sem
    ├──► build_occupancy ──► G_occ + R_map
    └──► extract_walls ────► L_map
                              │
                              ├──► build_corners ─► C_map
                              │                       │
                              │                       └──► build_descriptors ─► D_map
                              │
                              └─────────────► build_dist_field ─► G_dist
```

---

## 6. 在线节点拓扑（M2/M3）

```
    /livox/lidar ─┐
    /livox/imu ───┤
                  ▼
       bim_scan_features ──► scan corners / lines
                                  │
                                  ▼
       ┌──────────────────────────┴──┐
       │ State Machine               │
       │  INIT    → bim_pose_hough   │
       │              (查 D_map)     │
       │           ↓ top-K           │
       │           bim_verifier       │
       │              (查 G_dist)    │
       │           ↓ best pose        │
       │  TRACKING → bim_semantic_icp│
       │              (查 M_sem)     │
       │  LOST     ↑ 回 INIT          │
       └──────────────────────────────┘
                  │
                  ▼
       /bim/pose (geometry_msgs/PoseStamped)
       TF: map_bim → base_link
```

**bim_map_server**：单独节点，启动时加载所有 M1 产物，发布为 latched topic 供其他节点订阅 + RViz 可视化。

---

## 7. 目录布局

```
bim_ws/
├── README.md                 工作区总览
├── INTERFACES.md             数据契约（字段/shape/dtype）
├── docs/
│   ├── ARCHITECTURE.md       本文档
│   └── ACCEPTANCE.md         验收指标
├── bim_offline/              Python 离线
│   ├── configs/              yaml 配置
│   ├── bim_offline/          模块代码
│   └── output/               产物落盘
├── src/                      C++/ROS2 包（M2 起填充）
│   ├── bim_msgs/
│   ├── bim_map_server/
│   ├── bim_scan_features/
│   ├── bim_pose_hough/
│   ├── bim_verifier/
│   ├── bim_semantic_icp/
│   ├── bim_localizer_node/
│   └── bim_bringup/
├── tools_eval/               评估（M3 起填充）
└── data/                     rosbag + GT
```

---

## 8. 模块职责（在线 C++ 部分）

| 包 | 职责 | 频率 |
|---|---|---|
| `bim_msgs` | 自定义 msg：`Pose2DHypothesis`、`LocalizationStatus` | — |
| `bim_map_server` | 启动加载 M1 产物，发布静态 topic + TF | 1Hz heartbeat |
| `bim_scan_features` | LiDAR 点云 → 2D 角点 / 墙线特征 | 10Hz（每帧 LiDAR） |
| `bim_pose_hough` | 用 D_map 哈希匹配 + Hough 投票出 top-K 候选 | INIT 时调用 |
| `bim_verifier` | 用 G_dist + 部分 ICP 评分，从 top-K 选最佳 | INIT 时调用 |
| `bim_semantic_icp` | 单帧 ICP，按 label 加权（floor 只约束 z，wall 约束 xy/yaw） | 10Hz |
| `bim_localizer_node` | 状态机编排：INIT → TRACKING → LOST 回 INIT | 10Hz |
| `bim_bringup` | launch 文件 + yaml 配置 | — |

---

## 9. 设计决策记录

| 决策 | 选择 | 替代方案（已放弃） |
|---|---|---|
| 离线语言 | Python | C++（ifcopenshell C++ API 文档少、生态弱） |
| 在线语言 | C++ | Python（GIL / 实时性差） |
| 跨语言接口 | 文件（.npz / .json） | gRPC / pybind11（过度耦合） |
| SLAM 依赖 | 无（模式 A） | LIO + BIM 校正（v0.2 不引入） |
| 动态物体处理 | L0 先不做 | L1 距离场 mask（测完再决定） |
| 楼层 | 单层 F2 | 多层（实验室只此一层） |
| ICP 库 | small_gicp | PCL 自带（慢 10x） |
| 验证基线 | 师兄的重定位（仅对比，不融入） | 自己跑 FAST-LIO（增加依赖） |
| M2 初始化窗口模式 | 模式 A 静止积累（第一版） | 模式 B 慢转 / 小范围运动：需要 motion compensation，复杂度高 |
| M2 初始化触发与结束 | 事件驱动 + 20s 超时兜底 | 固定 20s 静止：早成功了浪费时间，没成功也盲动 |
| M2 scan→2D 路线 | (b) 全投影 + 栅格化 + Hough | (a) z=1m 切片：scan 太稀疏 / (c) 3D RANSAC：慢且参数敏感 |
| M2 推荐起始位姿 | 走廊正对 209 关门 | 房间正中：角点稀疏 / 走廊纵深：易和其他走廊混 |
| M2 顶点对应 | 边长 rank 标签法 | 全 6 排列：浪费 5/6 计算 |
| M2 SE(2) 解算 | `Eigen::umeyama` + 残差/手性/地图域三重剪枝 | 2 点定 SE(2) + 第 3 点投票：实测精度更差 |
| M2 Hough 累加器 | 稀疏 hash_map + 3×3×3 高斯 splatting | dense array：99.98% 空 / 单 bin：稀疏数据峰值不稳 |
| M2 Top-K 弱筛 | `support_count ≥ 3` + `coverage > 1m` | 只看 hough_score：易被多命中假象骗 |
| M2 verifier 流程 | 级联 5 关（cheap → expensive） | 齐发：浪费 ICP 在劣质候选上 |
| M2 verifier 短 ICP | 2D point-to-line on L_map | 3D small_gicp on M_sem：慢 3 倍且 verifier 不需要 6-DoF |
| M2 wall_alignment 距离查询 | G_dist O(1) 查表 | L_map KD-tree：慢 100 倍 |
| M2 综合分数 | 硬门关 + 线性加权（首版手设权重） | 纯线性 / 纯硬门关 / 学习方法 |
| M2 / M3 边界 | 拆成两个独立节点，通过 `/bim/init_pose` (latched) 解耦 | 单一 localizer：M2 / M3 难单独测试 |
| M2 状态数 | 3（IDLE / ACCUMULATING / DONE / FAILED, AMBIGUOUS 不独立） | 4+：膨胀且无新动作 |
| TF 归属 | 全部 M3 发；M2 不碰 TF | M2 在 SUCCESS 时也发一次：单帧 TF 无意义 |
| M1 产物分发 | 算法节点直接读文件；map_server 仅服务 RViz | 全 topic 化：序列化开销大、字段表达受限 |
| StateInfo msg | M2 / M3 共用一个 msg + uint8 常量枚举 | 各自一个 msg / string 枚举：易拼错 |
| LOST 重做 init | 第一版手动 `/bim/start_init` | 自动重发：第一版复杂度过高 |
| scan_features 控制 | `ScanFeaturesControl.srv` (start/stop/reset) | 共享参数：通知被动易竞态 |
| LiDAR 外参 | URDF → static_transform_publisher 兜底 | 在线标定：第一版不引 |

---

## 10. 当前状态（截至 2026-05-13）

- ✅ 工作区骨架 + 模块契约
- ✅ `io_utils.py` 实现 + 冒烟测试通过
- ✅ M1 离线产物 9/9 完成，均由 `bim_offline/` 自包含生成
- ✅ M1 验收数字：M_sem 296734 点；G_occ 351×451；R_map 9 rooms / 19 doors；L_map 87 段；C_map 161 角点；D_map unique_hash_ratio=0.743191；G_dist max=4.393177m；viz report 12/12 OK
- ⏳ M2 / M3：下一步进入全局初始化 / 等 rosbag

**已挂起待办**：
- IfcSlab `PredefinedType` 调研（用户）
- 师兄重定位代码（用户索取中）
- ROS2 Humble + livox_ros_driver2 安装（用户）
- F2 rosbag 录制（用户，环境就绪后）

---

## 11. Future Work / 优化方向

> 不阻塞 M2/M3 主线，但等 rosbag/真实 scan 数据回流后需要回头评估。

### 11.1 D_map 描述子升级（hash_strategy v2）

**背景**：2026-05-13 做了 `bin_size_m × perimeter_filter` 的 2×2 消融（C_map=161 corners，KNN k=8，raw triplets=2261）：

| 配置 | bin_size_m | min_perim | max_perim | kept | unique_hash_ratio | avg_collision | max_bucket |
|---|---:|---:|---:|---:|---:|---:|---:|
| 基线（当前） | 0.02 | 9.0 | 30.0 | 257 | 0.743 | 1.35 | 3 |
| 调 bin | 0.10 | 9.0 | 30.0 | 257 | 0.638 | 1.57 | 6 |
| 调周长 | 0.02 | 3.0 | 25.0 | 1826 | 0.340 | 2.94 | 34 |
| 都调 | 0.10 | 3.0 | 25.0 | 1826 | 0.230 | 4.35 | 52 |

**两个真实存在的隐患**（M2 上线后才会暴露）：

1. **`min_triangle_perimeter_m = 9.0` 召回率风险**
   - 基线只保留 11.4%（257/2261）的 raw triplets，主要被周长门槛吃掉
   - 实验室典型房间 3×4m，scan 在小房间内看到的角点三角形周长经常 4~8m，会**整体落在过滤区外**
   - 后果：scan 抛 hash → D_map 无对应项 → top-K 候选缺失真值 → M2 初始化失败
   - 触发条件：机器人 INIT 时所在房间较小 / 视野受限

2. **`bin_size_m = 0.02` 量化太紧**
   - Mid-360 + 墙线拟合的边长误差量级 3~5cm；2cm bin 使「BIM 5.08m」和「scan 5.13m」量化到不同桶
   - 后果：同 1，召回率下降
   - 替代项 `bin=0.10` 在当前 `side_lengths_only_v1` hash 下 ratio 跌到 0.638（< 0.7 验收线），单独放大 bin 不可行

**为什么不在 M1 阶段直接放宽**：单纯把 `min_perim` 放到 3.0、`bin` 放到 0.10 会让 ratio 跌到 0.23、max_bucket 涨到 52，意味着同一 hash 桶塞进 50+ 个几何相似但来自建筑不同位置的三角形 —— Hough 投票理论上能处理（候选量级 1000s × 投票 ~10ms 完全可承受），但目前没有 scan 数据验证 Hough 峰值是否够 sharp，先不动。

**计划做法（hash_strategy v2，等 M2 第一次跑通后启动）**：

- 扩展 hash 维度：当前 `side_lengths_only_v1` 只用 3 条边长 → 升级到 `side_lengths + wall_angles_diff_v2`，加入每个顶点的入射墙角度差（C_map 的 `incident_angles` 已经有了）
  - `build_descriptors.py:151` 的 `default_wall_angles` 目前返回零向量，是 v2 的预留接口位
  - hash 新布局：`(q_side0, q_side1, q_side2, q_angle0, q_angle1, q_angle2)` 打包到两个 uint64，或者主 hash + 二级过滤
- 放宽周长门槛到 `min_perim ≈ 4.0~5.0`、`max_perim ≈ 25.0`（既覆盖小房间，又避免 sub-meter 退化三角对噪声敏感）
- 保持 `bin_size_m = 0.02`（角度新维度承担歧义消解，不需要牺牲边长精度）
- 目标：triplet 数 1500+，unique_hash_ratio 回到 0.7+，max_bucket 控制在 ~15

**验证指标（M2 集成后才能做的真验收）**：
不再看 ratio，改看 **"模拟 scan @ 真值 pose → 查 D_map → top-K 候选里包含真值 pose 的召回率"**。可以用 G_occ raycast 模拟 scan，rosbag 来之前就能跑。

- 2026-05-14: D_map v2 部分实施 (bin_size 0.02→0.10 + hough 端 ±1 邻域
  + hough 端角点方向二级过滤 + verifier 宽召回 shortlist), 剩余角度/法向量
  hash 仍 TODO

### 11.2 其他延后项

- **动态物体 L1**：当前 L0 不做；G_dist 已经备好作为 mask 兜底，等 rosbag 出现动态人/物再决定是否启用
- **多楼层支持**：当前单层 F2；如果未来要扩展到多层，L_map / C_map / D_map 都需要带 storey_id
- **IfcSlab `PredefinedType` 标签精化**：当前 `slab_other` 一锅烩，未来按 `FLOOR/ROOF/LANDING` 拆分可让 M_sem 语义更细

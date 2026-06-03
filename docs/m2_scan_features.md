# bim_scan_features 设计文档（M2 第 1 个节点）

**模块**：`src/bim_scan_features/`（C++ / ROS2 Humble，待实现）
**输入**：`/livox/lidar`（sensor_msgs/PointCloud2，10Hz）+（可选）`/livox/imu`
**输出**：`L_lidar` + `C_lidar`（自定义 msg，发布到 `/bim/scan_features`）
**契约对应**：`INTERFACES.md` §4（L_map）/ §5（C_map）的「简化版 LiDAR 侧」

---

## 1. 模块目的

把累积起来的 3D LiDAR 点云 `P_win`，压成 2D 的**墙线段集合**和**角点集合**，
让下游 `bim_pose_hough` 用同样的几何抽象（三角形描述子）去查 D_map。

**关键不对称**：L_lidar / C_lidar **不需要**和 L_map / C_map 字段完全一致：
- 没有 `thickness`（扫不到墙厚）
- 没有 `element_index`（没 IFC 来源）
- `corner_type` 全部按 corner 处理（视野不全，分不清 endpoint/T/cross）
- 坐标都在 **base_link 局部系**，不是 `map_bim`——pose Hough 输出的就是这两系之间的变换

---

## 2. 在 M2 流水线中的位置

```
/livox/lidar (10Hz)
       │
       │ ① 窗口积累 → P_win
       ▼
┌─────────────────────────┐
│   bim_scan_features      │  ← 本模块
└─────────────────────────┘
       │ L_lidar, C_lidar
       ▼
   bim_pose_hough → bim_verifier
```

- **唯一输入**：连续 LiDAR 帧 + 初始化触发信号
- **唯一输出**：一次性的 L_lidar / C_lidar（窗口结束时发布一次）
- **触发**：由 `bim_localizer_node` 状态机驱动，进入 INIT 状态时启动累积

---

## 3. 输入输出契约

### 3.1 输入

| topic | type | 说明 |
|---|---|---|
| `/livox/lidar` | sensor_msgs/PointCloud2 | Mid-360 原始 scan，10Hz |
| `/bim/start_init` | std_msgs/Empty | INIT 触发信号（由 `bim_localizer_node` 发） |
| `/livox/imu`（可选） | sensor_msgs/Imu | 模式 B 才用，模式 A 忽略 |

### 3.2 输出

**`/bim/scan_features`**（自定义 msg `bim_msgs::ScanFeatures2D`）：

| 字段 | shape | 说明 |
|---|---|---|
| `header.frame_id` | "base_link" | 局部系 |
| `header.stamp` | t1（窗口结束时刻） | 时间戳 |
| `wall_lines.p1` | [L', 2] float | 线段一端 |
| `wall_lines.p2` | [L', 2] float | 线段另一端 |
| `wall_lines.angle` | [L'] float | wall_angle ∈ [0, π) |
| `wall_lines.length` | [L'] float | 冗余 |
| `corners.xy` | [M', 2] float | 角点坐标 |
| `corners.incident_walls_offsets` | [M'+1] int | CSR 偏移 |
| `corners.incident_walls` | [K'] int | 关联墙线索引 |
| `corners.incident_angles` | [K'] float | 入射墙方向角 |
| `window_quality.num_frames` | int | 累积的 LiDAR 帧数 |
| `window_quality.num_points` | int | P_win 总点数 |
| `window_quality.num_wall_points` | int | 滤波后剩余墙体点数 |
| `window_quality.num_lines` | int = L' | |
| `window_quality.num_corners` | int = M' | |

**预期数量级**（模式 A、F2 室内 5×4m 房间）：

| 量 | 量级 |
|---|---|
| num_frames | 20~50（2~5s @ 10Hz） |
| num_points (P_win 累积) | 500k~1M |
| num_wall_points（滤完地面/天花板/家具） | 100k~300k |
| num_lines (L') | 5~15 |
| num_corners (M') | 4~10 |

---

## 4. 算法路线

**选定路线 (b)：全 3D 投影 → 2D 占据栅格 → Hough line detection**
（路线 (a) z=1m 切片 / (c) 3D 垂直面 RANSAC 已对比过，见 ARCHITECTURE.md §11；
当前选 (b) 因为信息利用率高、OpenCV 现成轮子、参数好调。）

### 4.1 总体流程

```
P_t (单帧, 10Hz, livox_frame)
   │ ①.5 transform to base_link（tf_static: base_link ← livox_frame）
   ▼
P_t_base (单帧, base_link)
   │ ① ring buffer 累积（缓 t_window 秒）
   ▼
P_win (3D, 500k~1M 点, base_link)
   │ ② 高度滤波 (z ∈ [z_floor, z_ceiling]) + 近场裁剪 (√(x²+y²) ≤ max_range_m)
   │ ③ 体素降采样 (voxel=0.05m, 防过密)
   ▼
P_wall (3D, ~10万点, 只剩墙体)
   │ ④ xy 投影 + 栅格化 (resolution_2d, 0.05m/cell)
   ▼
I_scan (2D 占据图, uint8)
   │ ⑤ 形态学闭运算 (3×3 kernel)
   ▼
I_clean
   │ ⑥ cv::HoughLinesP
   ▼
raw_segments (一堆短线段, 可能同一面墙被切成多段)
   │ ⑦ line merging (角度+共线性聚类)
   ▼
L_lidar (合并后的墙线段)
   │ ⑧ 两两求交 + 端点合并 (复用 C_map 的角点合并逻辑)
   ▼
C_lidar (角点 + incident_walls)
```

### 4.2 关键步骤设计

#### ① 窗口积累

- 维护一个 `std::deque<sensor_msgs::PointCloud2>` ring buffer
- 收到 `/bim/start_init` 后开始累积，丢弃此前的帧
- 每帧用其 `header.stamp` 标记，**模式 A 静止时所有帧都视为同一坐标系**（不做 motion compensation）
- 累积停止条件：
  - **首次尝试**：累计达到 `min_frames_for_first_try`（默认 20，即 2s）即触发一次下游 Hough
  - **持续累积**：若 Hough 失败，继续累积新帧（追加到 buffer），每 `retry_interval`（默认 0.5s）重试
  - **超时**：累积超过 `max_window_seconds`（默认 20s）仍未 SUCCESS → 发 init_failed

#### ② 高度 + 近场距离 双重滤波

先把点云从 `livox_frame` 变换到 `base_link` 系（用 `tf_static`），后续 z 滤波 / xy 投影都在 `base_link` 系做。

**高度滤波**:
- `z_floor`（默认 0.20m）以下 = 地面噪声 / 杂物 → 丢
- `z_ceiling`（默认 2.50m）以上 = 天花板 / 灯具 → 丢
- 实验室层高 F2 约 3.0m，这两个阈值给定 [0.2, 2.5] 段，留 2.3m 的墙体厚度
- **不在这里做语义分割**（M2 阶段不依赖 label，简化）

**近场距离裁剪**:
- 在 `base_link` 下计算每点的 2D 距离 `r = sqrt(x² + y²)`,`r > max_range_m`（默认 **12.0m**）→ 丢
- 理由 1(几何):室内场景下,> 12m 的点大概率是穿门洞看到的远处墙面,几何信息不可靠
- 理由 2(密度):Mid-360 在 12m 外角分辨率退化到 0.04m,Hough 投票时单 cell 命中数不足
- 理由 3(下游契约):`/bim/scan_features` 验收要求 `corner xy 范围 < 15m`,留 3m 余量
- **不在这里做最低距离裁剪**(min_range 由 LiDAR 驱动自行处理,bim_scan_features 不重复)
- **不在这里做语义分割**(M2 阶段不依赖 label,简化)

#### ③ 体素降采样

- voxel size 0.05m
- 一是控点数（500k → ~50k 点），二是抹掉激光散斑噪声
- 用 PCL 的 `pcl::VoxelGrid` 或 small_gicp 自带的 voxel downsample

#### ④ 投影栅格化

- 把 `P_wall` 的 (x, y) 投影到 2D 平面（直接丢 z）
- 栅格 resolution `resolution_2d` 默认 0.05m/cell（**注意比 G_occ 的 0.10m 更细**，因为 Hough line detection 需要更高分辨率）
- 栅格图大小：根据 P_win bbox 自动算（一般 20~30m 见方 → 400~600 像素）
- 每个 cell：累积点数 ≥ `min_points_per_cell`（realbag profile 默认 **3**)才标 occupied，否则当噪声
- 输出 `cv::Mat I_scan`（CV_8UC1, 0/255）

**profile 说明**(2026-05-14):
- realbag profile 使用 3,按真实 Mid-360 密度抑制孤立噪点
- raycast_sim 静态测试上一轮使用 1,因为 20 帧重放同一角度采样后远场墙单 cell 通常只有 1-2 点

#### ⑤ 形态学

- 3×3 闭运算 1 次：填墙体的小孔（激光斑点造成的）
- 不做开运算（怕把薄墙拆掉）

#### ⑥ Hough line detection

- `cv::HoughLinesP(I_clean, lines, rho=1px, theta=1°, threshold=vote_thresh, minLineLength=min_len_px, maxLineGap=max_gap_px)`
- 默认参数（resolution_2d=0.05m）：
  - `vote_thresh = 20`（约 1m 墙长投票）
  - `min_len_px = 16`（0.8m 物理长度）
  - `max_gap_px = 6`（0.3m 允许间断，处理门洞 / 家具遮挡）
- 输出：一堆短线段（同一面长墙经常被切成 3~5 段）

#### ⑦ Line merging

- 按 `wall_angle` 排序，相邻线段如果：
  - `|Δangle| < merge_angle_deg`（realbag profile 默认 **5°**)
  - 且两条线的垂直距离（中点到对方延长线）< `merge_dist_m`（realbag profile 默认 **0.10m**）
  - 且端点投影到主方向上**有重叠或 gap < 0.5m**
- 满足 → 合并为一条新线段：方向 = 两条线加权平均，端点 = 投影到主方向后的最远两端
- **不实现长链式聚类**（cluster + DBSCAN），按对合并 + 多轮迭代直到稳定即可

**profile 说明**(2026-05-14):
- realbag profile 使用 `merge_angle_deg=5°` / `merge_dist_m=0.10m`,按真实 LiDAR 数据回到严格合并
- raycast_sim 静态测试上一轮使用 `merge_angle_deg=10°` / `merge_dist_m=0.30m`,用于容忍仿真墙面碎片的角度散布和垂直偏移

#### ⑧ 角点 = 线段交点(scan 侧**不包含** endpoint 候选)

- **scan 侧 corner = 仅 intersection**:复用 `bim_offline.build_corners` 的 `segment_intersection()` 函数,**但跳过 build_corners.py:140-141 加 endpoint candidates 那一步**
- 理由:scan 侧"端点"是 LiDAR 视野边界(被遮挡 / 视角不全),不是真实墙端;把它当 corner 会污染 triangle hash,导致 D_map 永远查不中。BIM 侧的 endpoint(门框、墙头)由 IFC 几何保证是真实墙端,所以 C_map 包含 endpoint 是对的 — **两侧不对称是设计的**(见 §1"关键不对称"段)
- 具体算法:
  - 两两求交点(`segment_intersection()`)
  - 只保留落在两条线段内部或端点 `endpoint_extension_m`(默认 0.10m)延长范围内的交点
  - 距离 < `corner_merge_eps_m`(默认 0.05m)的角点合并
  - 每个角点记录所有 incident_walls 和 incident_angles
  - `corner_type` 全部填 2(规格 ScanFeatures2D msg 简化:scan 侧不区分 endpoint/T/cross)
- **可移植性**:考虑把 `bim_offline/build_corners.py:segment_intersection` 翻译成 C++ header-only utility,C++ / Python 共用同一逻辑

---

## 5. 参数 yaml（建议位置 `src/bim_bringup/config/scan_features.yaml`）

```yaml
window:
  min_frames_for_first_try: 20      # 累计 20 帧后第一次尝试 Hough
  retry_interval_s: 0.5             # 失败后每 0.5s 重试
  max_window_seconds: 20.0          # 总超时
  mode: A                            # A=静止积累, B=带运动补偿（未实现）

filter:
  z_floor_m: 0.20
  z_ceiling_m: 2.50
  max_range_m: 12.0                 # 2D xy 距离裁剪,见 §4.2 ②
  voxel_size_m: 0.05

raster:
  resolution_2d_m: 0.05             # 栅格分辨率
  min_points_per_cell: 3            # realbag profile; raycast 上轮测试用 1

hough:
  vote_threshold: 20
  min_line_length_m: 0.80
  max_line_gap_m: 0.30

line_merge:
  merge_angle_deg: 5.0              # realbag profile; raycast 上轮测试用 10.0
  merge_dist_m: 0.10                # realbag profile; raycast 上轮测试用 0.30
  merge_endpoint_gap_m: 0.50

corner:
  corner_merge_eps_m: 0.05          # realbag profile; raycast 上轮测试用 0.20
  endpoint_extension_m: 0.10        # 与 build_corners.py 同名
  intersection_within_segment: true
  use_endpoints: false              # scan 侧只取 intersection,见 §4.2 ⑧
```

---

## 6. 设计决策记录

| 决策 | 选择 | 替代方案（已放弃） |
|---|---|---|
| 3D → 2D 路线 | (b) 投影栅格 + Hough | (a) z=1m 切片：扫描 z 切片太稀疏 / (c) 3D 垂直面 RANSAC：慢且参数敏感 |
| 是否用语义分类 | 不用（M2 仅几何） | 按 label 分类后只对墙类做：依赖 M3 才搭的 scan-side semantic 分类器 |
| 栅格 resolution | 0.05m（比 G_occ 细一倍） | 0.10m：Hough 在 100~300px 图上分辨率不够 |
| 运动补偿 | 模式 A 不做 | 模式 B：第一版 demo 用不上 |
| 角点提取算法 | 复用 build_corners.py 逻辑 | 重写：浪费且容易引入 BIM/scan 不一致 |
| triangle 描述子计算 | 不在本模块做 | 放在下游 `bim_pose_hough`：边界清晰 |

---

## 7. 与下游接口

`bim_pose_hough` 收到 `/bim/scan_features` 后:
1. 取 `corners.xy` 当 `C_lidar`
2. 枚举三元组（同 D_map 的 KNN k=8 策略）
3. 计算 `side_lengths_only_v1` hash
4. 查 D_map_index.json 得 match_list
5. 进入 Hough 投票（见 `docs/m2_pose_hough.md`，待写）

**关键对齐项**（B 实现时必须严格遵守，否则下游 hash 永远查不到）：
- `corner_merge_eps_m = 0.05`（必须等于 D_map 侧）
- 三角形周长门槛（`min/max_triangle_perimeter_m`）由下游 `bim_pose_hough` 持有，不在本模块里施加
- bin_size / hash strategy 也由下游持有

---

## 8. 验收方法（rosbag 来之前能做的）

1. **正向 raycast 仿真**：在 Python 里用 `G_occ` 模拟一个 LiDAR 在 BIM 某个房间 (x, y, yaw) 处的扫描点云 → 跑 (b) 路线 → 看是否能提出预期数量的线段和角点
2. **对照检查**：仿真 scan 提出的 `C_lidar` 应该是 `C_map` 中视野内角点的**子集 + 局部坐标系**变换；可视化叠加上去看是否对齐
3. **真实 rosbag（环境就绪后）**：录一段 209 门口 5s 静止数据，跑完看 L_lidar 是否 ≥ 5 段、C_lidar 是否 ≥ 4 个、栅格图肉眼检查没有大块孤立噪声

---

## 9. 不在本文档范围

- 模式 B 运动补偿（未来如果模式 A 角点不够才考虑）
- 多模态融合（如 RGB / IMU 主动姿态）
- L_lidar / C_lidar 的语义标签（M3 才用）

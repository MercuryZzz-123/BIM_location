# bim_verifier 设计文档（M2 第 3 个节点）

**模块**：`src/bim_verifier/`（C++ / ROS2 Humble，待实现）
**输入**：`/bim/init_candidates`（来自 bim_pose_hough）+ 启动时加载 G_occ / G_dist / L_map / R_map / M_sem
**输出**：`/bim/localization_status`（含 best_pose + status）
**契约对应**：方案文档 §8（Hough 后验证机制）

---

## 1. 模块目的

接收 `bim_pose_hough` 给出的 top-K 候选位姿，通过 5 个独立指标做级联验证，
输出唯一的 best_pose 以及 SUCCESS / AMBIGUOUS / FAILURE 三态判定。

**关键边界**：
- 本模块**不重新提特征**（用 pose_hough 已经提好的 C_lidar 间接 + 直接拿 P_win 当原始输入）
- 本模块**不进行 M3 级别的精修** —— 短 ICP 只为"验证 + 微调"，6-DoF 精修是 M3 tracking 的工作
- 三态判定后只发布 best_pose；AMBIGUOUS 和 FAILURE 由 `bim_localizer_node` 决定下一步动作

---

## 2. 在 M2 流水线中的位置

```
bim_pose_hough → /bim/init_candidates (K=10 个候选)
                                │
                                ▼
                ┌────────────────────────┐
                │     bim_verifier        │  ← 本模块
                └────────────────────────┘
                                │
                                ▼
                /bim/localization_status (best_pose + status)
                                │
                                ▼
                       bim_localizer_node
                       (SUCCESS → TRACKING / 否则重 INIT)
```

启动时一次性加载：
- `G_occ.npy` + meta（free-space conflict raycast + inside_wall_penalty）
- `G_dist.npz`（wall_alignment O(1) 查表）
- `L_map.npz`（短 ICP 的 point-to-line target）
- `R_map.json`（room containment 点在多边形内测试）
- `M_sem.npz`（**M2 verifier 不用**；预留给 M3）

---

## 3. 级联验证流程

便宜 → 贵，每一关淘汰一批，**重在不浪费 ICP**：

```
top-K=10 candidates from pose_hough
   │
   │ ① 硬门关 (~1ms × 10 = 10ms 总)
   │    - origin_in_room == true
   │    - inside_wall_penalty == 0
   ▼
~8 通过
   │ ② Wall alignment via G_dist (~10ms × 8 = 80ms)
   │    投影 scan 墙体点 → G_dist 查表 → wall_inlier_ratio / wall_distance_median
   │    硬门关:wall_inlier_ratio >= 0.30
   ▼
~6 通过
   │ ③ Free-space conflict raycast (~20ms × 6 = 120ms)
   │    抽 500 ray → DDA 走 G_occ → free_conflict_ratio
   │    硬门关:free_conflict_ratio < 0.30
   ▼
~4 通过
   │ ④ Short ICP on L_map (~50ms × 4 = 200ms)
   │    2D point-to-line Gauss-Newton 5~10 iter → T_refined
   │    硬门关:
   │      - delta_translation < 1.0m
   │      - delta_yaw < 10°
   │      - icp_residual_median < 0.15m
   ▼
~3 通过
   │ ⑤ 综合打分 S_k + 三态判定
   ▼
best_pose + status
```

**总耗时预算**：~450ms / 次 init verify。INIT 阶段每 0.5s 重试，可接受。

---

## 4. 5 个指标的具体实现

### 4.1 ① 硬门关:Room Containment

| 子项 | 算法 | 数据源 |
|---|---|---|
| `origin_in_room` | Ray casting algorithm 点在多边形内测试 | `R_map.rooms[*].polygon_xy` |
| `inside_wall_penalty` | `G_occ[round((y - oy)/res), round((x - ox)/res)] == occupied (1)` | `G_occ.npy` + meta |
| 通过条件 | `origin_in_room == true AND inside_wall_penalty == 0` | — |

实现细节：
- Ray casting：从 (x, y) 朝 +x 方向发一条射线，数与 polygon 边的交点；奇数 → 内部，偶数 → 外部
- 复杂度 O(polygon_edges)，每个 polygon < 20 边，10 个 polygon → 200 次判定 < 1ms

### 4.2 ② Wall Alignment（用 G_dist 是 M1 把它落盘的全部理由）

```
N_wall = 抽样的 scan 墙体点数（默认 5000）
for p_lidar in 抽样集合:
  p_map = T_candidate · p_lidar
  i = round((p_map.y - origin.y) / res)
  j = round((p_map.x - origin.x) / res)
  if (i, j) 越界:
    continue
  d_wall_i = G_dist[i, j]
计算:
  wall_inlier_ratio = #{d_wall < τ_wall} / N_valid
  wall_distance_median = median(d_wall)
```

参数：
- `τ_wall = 0.20m`（≈ 3 倍 LiDAR 精度 + 1 倍 G_dist 量化误差）
- 抽样 5000：墙体点可能 50k~200k，抽样足够稳定
- 抽样规则：所有过 z 滤波后的 P_win 点中随机抽（不按密度加权）

硬门关：`wall_inlier_ratio >= 0.30`（30% 以下基本是位姿完全偏掉）

### 4.3 ③ Free-Space Conflict（Raycast）

```
N_ray = 500（抽样 LiDAR 点 / ray）
for hit_lidar in 抽样集合:
  o_map = T_candidate · (0, 0, 0)            # lidar 原点
  h_map = T_candidate · hit_lidar
  # DDA 走 G_occ
  ray = h_map - o_map; dist = ||ray||
  if dist < buffer (0.10m): continue          # 太近的 ray 不查
  for t ∈ [0, dist - buffer], step = 0.5 · res:
    p = o_map + t · ray / dist
    (i, j) = world_to_grid(p)
    if G_occ[i, j] == occupied:
      conflict_count += 1; break
free_space_conflict_ratio = conflict_count / N_valid_ray
```

参数：
- `N_ray = 500`：从 24k 单帧点 / 累积 P_win 中均匀抽
- `buffer = 0.10m`：ray 终点附近就是墙，本身在 occupied 上，跳过最后 10cm
- DDA step `0.5 · res = 0.05m`：保证不漏 occupied 像素

硬门关：`free_conflict_ratio < 0.30`（允许 30% 冲突容忍家具 / 动态人）

### 4.4 ④ Short ICP on L_map（2D point-to-line）

**为什么不用 small_gicp**：
- verifier 只需要"位姿大致对吗 + 局部微调"，不需要 6-DoF 精度
- 2D point-to-line 比 3D small_gicp 快 ~3 倍
- M3 tracking 才上 small_gicp，verifier 不需要

**算法**：

```
state δ = (dx, dy, dyaw)  待优化的小扰动
T_init = T_candidate
for iter in 1..10:
  N = 0; H = 0_3x3; b = 0_3
  for p_lidar in 抽样 scan 墙体点（~2000 点）:
    p_map = (T_init ⊕ δ) · p_lidar
    # 找最近 L_map 线段（用 G_dist 引导提速）
    d_coarse = G_dist[grid(p_map)]
    if d_coarse > τ_icp_max (0.50m): continue   # 超远点不参与
    ℓ_nearest = nearest_segment(p_map, L_map)   # 在 p_map 邻域 KD-tree 查
    e_i = orthogonal_signed_distance(p_map, ℓ_nearest)
    J_i = ∂e_i / ∂δ                             # 1×3 row vector
    H += J_i^T · J_i; b += J_i^T · e_i
    N += 1
  if N < 50: break  # 内点太少 → ICP 失败
  Δδ = solve(H, -b)
  δ ⊕= Δδ
  if ||Δδ|| < 1e-3: break
T_refined = T_init ⊕ δ
delta_translation = ||δ.dx, δ.dy||
delta_yaw = |δ.dyaw|
icp_residual_median = median(|e_i|)
icp_inlier_ratio = #{|e_i| < τ_wall} / N
```

实现说明：
- L_map 启动时建 R²-tree 或简单网格索引，查询 O(log L)
- 2D point-to-line Jacobian 公式：对于线段 `(p1 → p2)`，单位法向 `n = perp(p2-p1)`，残差 `e = n · (p_map - p1)`，对 (dx, dy, dyaw) 的 J = `[n.x, n.y, n · (R(yaw + π/2) · p_lidar)]`
- Gauss-Newton 一般 5~7 iter 收敛

硬门关：
- `delta_translation < 1.0m`：ICP 修正过大 → Hough 候选根本不在邻域
- `delta_yaw < 10°`：同上
- `icp_residual_median < 0.15m`：ICP 没收敛到合理位置

### 4.5 ⑤ 综合打分 + 三态判定

**软分数**（对级联活下来的候选打）：

```
S_k = 1.0 · wall_inlier_ratio_k
    + 0.5 · icp_inlier_ratio_k
    - 1.0 · free_space_conflict_ratio_k
    - 0.5 · (wall_distance_median_k / τ_wall)
```

- 范围 ~ [-1.5, +1.5]
- 权重含义：`wall_inlier` 和 `free_conflict` 直接反映对齐质量，权重最高；ICP 类指标是修正后的信号，权重一半
- 第一版手设，rosbag 数据来了再标定

**三态决策**：

```
if no_candidate_survived_cascade:
  status = FAILURE
  reason = "no_candidate_passed_hard_gates"
elif S_best < S_pass (0.6):
  status = FAILURE
  reason = "best_score_too_low"
elif count(S_k > S_pass) == 1:
  status = SUCCESS
  reason = "single_passing_candidate"
elif S_best - S_second > S_margin (0.3):
  status = SUCCESS
  reason = "clear_winner"
else:
  status = AMBIGUOUS
  reason = "multiple_close_candidates"
```

`reason` 字段进调试日志，AMBIGUOUS 时帮助决定下一步动作（建议重启 INIT 并慢转）。

---

## 5. 输出 `bim_msgs::LocalizationStatus`

```
header.stamp                 ← 对齐 init_candidates
status                       ← uint8: SUCCESS=1 / AMBIGUOUS=2 / FAILURE=3
failure_reason               ← 字符串（见上）
best_pose                    ← geometry_msgs/Pose（T_refined，不是 Hough 原始 pose）
best_pose_cov                ← 6×6 协方差（粗估，diag 由 wall_inlier_ratio 等推）
confidence                   ← float = S_best
num_candidates_passed        ← 通过硬门关的数量
per_candidate_metrics        ← 可选：K × {全 5 项指标}（调试用）
```

---

## 6. 参数 yaml（`src/bim_bringup/config/verifier.yaml`）

```yaml
room_containment:
  use_corridor_polygons: true     # R_map 中 corridor 也算合法 room

wall_alignment:
  tau_wall_m: 0.20
  sample_count: 5000
  min_inlier_ratio: 0.30          # 硬门关

free_space:
  ray_sample_count: 500
  ray_end_buffer_m: 0.10
  dda_step_factor: 0.5            # step = factor · G_occ.resolution
  max_conflict_ratio: 0.30        # 硬门关

short_icp:
  sample_count: 2000
  max_iterations: 10
  convergence_dx: 1.0e-3
  icp_search_radius_m: 0.50
  min_inliers: 50
  max_delta_translation_m: 1.0
  max_delta_yaw_deg: 10.0
  max_residual_median_m: 0.15

score:
  weight_wall_inlier: 1.0
  weight_icp_inlier: 0.5
  weight_free_conflict: -1.0
  weight_wall_dist_norm: -0.5

decision:
  S_pass: 0.6
  S_margin: 0.3
```

---

## 7. 设计决策记录

| 决策 | 选择 | 替代方案（已放弃） |
|---|---|---|
| 验证流程 | 级联（cheap → expensive） | 齐发：浪费 ICP 在劣质候选上 |
| 短 ICP 实现 | 2D point-to-line on L_map | 3D small_gicp on M_sem：慢 3 倍，verifier 不需要 6-DoF 精度 |
| Wall alignment 距离查询 | G_dist O(1) 查表 | L_map KD-tree:慢 100 倍 |
| Free-space 检查 | Raycast DDA on G_occ | 单点 inside_wall:漏掉 ray 穿墙情况 |
| 综合分数 | 线性加权 + 硬门关组合 | 纯线性:无法表达"必要条件" / 纯硬门关:无法排序 |
| 三态阈值 | 手设 S_pass=0.6, S_margin=0.3 | 自动学习:没真实数据，过度工程 |
| M_sem 使用 | M2 阶段不用，预留给 M3 | 在 verifier 用 M_sem 做 ICP:重复 M3 工作 |

---

## 8. 复杂度估算

| 阶段 | 候选数 | 单次耗时 | 总耗时 |
|---|---|---|---|
| ① Room containment | 10 | 1ms | 10ms |
| ② Wall alignment | 8 | 10ms | 80ms |
| ③ Free-space raycast | 6 | 20ms | 120ms |
| ④ Short ICP | 4 | 50ms | 200ms |
| ⑤ Scoring + 判定 | 3 | <1ms | <1ms |
| **合计** | — | — | **~450ms / verify** |

---

## 9. 验收方法

1. **正向 raycast 仿真**：在 Python 里用 G_occ 模拟 209 门口 scan + 完整 M2 流程 → status 必须 SUCCESS，best_pose 偏差 < 0.2m / 2°
2. **歧义场景仿真**：在外观相似的两个房间分别仿真 scan → 期望 status=AMBIGUOUS（验证三态判定的差分能力）
3. **失败场景仿真**：刻意让 P_win 只有 50 个点（角点不足）→ 期望 status=FAILURE
4. **真实 rosbag**：209 关门 5s 静止数据 → status=SUCCESS

---

## 10. 不在本文档范围

- 状态机 INIT ↔ TRACKING ↔ LOST（见 bim_localizer_node 设计，待写）
- M3 semantic ICP / tracking confidence
- 多帧 verifier（连续 N 次 SUCCESS 才真正进入 TRACKING）

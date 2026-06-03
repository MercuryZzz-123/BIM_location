# bim_pose_hough 设计文档（M2 第 2 个节点）

**模块**：`src/bim_pose_hough/`（C++ / ROS2 Humble，待实现）
**输入**：`/bim/scan_features`（来自 bim_scan_features）+ 启动时加载 D_map / L_map / G_occ
**输出**：`/bim/init_candidates`（候选位姿列表，送 bim_verifier）
**契约对应**：方案文档 §7（Pose Hough 初始化）

---

## 1. 模块目的

接收 LiDAR 侧角点集合 `C_lidar`，通过 triangle descriptor + 全图哈希查表 + Hough 投票，
给出机器人在 `map_bim` 中可能的 top-K 个 SE(2) 候选位姿，送下游 `bim_verifier` 验证。

**关键边界**：
- 本模块**不做最终判定**，只产候选（候选可能含错的）
- 输出 K 个候选时**已含弱筛**（`support_count ≥ 3` 且 `coverage > 1m`），verifier 不需要再过最低门槛

---

## 2. 在 M2 流水线中的位置

```
bim_scan_features → /bim/scan_features
                          │
                          ▼
                ┌─────────────────────┐
                │   bim_pose_hough     │   ← 本模块
                └─────────────────────┘
                          │ /bim/init_candidates
                          ▼
                    bim_verifier
```

启动时一次性加载（订阅 latched topic 或读文件）：
- `D_map.npz` + `D_map_index.json` → 哈希表常驻内存
- `L_map.npz` → 用于地图域剪枝（候选不能落在墙体上）
- `G_occ.npy` + meta → 同上

---

## 3. 算法流程（5 步）

```
C_lidar (M' ≈ 4~10 个角点, livox_frame)
   │ ① 枚举 scan 侧 triangle + 套用 BIM 同款周长门槛
   ▼
scan_triangles (T' 个 sorted side_lengths + 哈希)
   │ ② hash 查 D_map_index → match_list
   ▼
matched_pairs (一堆 (scan_tri_id, bim_tri_id))
   │ ③ 顶点对应 + Umeyama 解 SE(2) + 三重剪枝
   ▼
valid_candidates (一堆 (x, y, yaw) + scan_tri_id)
   │ ④ 高斯 splatting 投票到 Hough hash_map
   ▼
hough_map (稀疏 unordered_map<bin_key, BinAccumulator>)
   │ ⑤ 排序 + NMS + 弱筛 → top-K
   ▼
candidates[K] → /bim/init_candidates
```

---

## 4. 关键步骤设计

### 4.1 ① scan 侧 triangle 枚举

- 输入 `C_lidar.xy`(M' × 2)
- 枚举方式：和 D_map 同步——若 D_map 用 KNN k=8，scan 侧也按 KNN k=min(8, M'-1) 枚举；M' ≤ 8 时退化为全枚举（C(M', 3)）
- **直接套用 BIM 侧同款周长门槛**（`min_triangle_perimeter_m`、`max_triangle_perimeter_m`）
- **已知风险**（见 ARCHITECTURE.md §11.1）：当前 `min_perim=9.0` 偏大，小房间 scan 可能产不出三角形 → init 失败。209 关门视野够开阔，预期能跑通；若失败启动 v2

### 4.2 ② Hash 查表

- 对每个 scan triangle 算 `sorted side_lengths` → 量化（bin_size_m=0.02）→ uint64 hash（`side_lengths_only_v1`）
- 在 `D_map_index.hash_to_triplets` 里查 → 拿到 BIM 端的 triplet_id 列表（平均 1~3 个，max_bucket=3）
- 一次 query 是 O(1) hash_map 查找；平均每次 init 总 query 数 ~20~40 次

### 4.2.5 hash 邻域查询 (D_map v2 部分实施, 2026-05-14)

scan 角点位置存在 ~5-15cm 抖动 (Hough 交点本身的不确定性), 配合 bin_size
量化, 单点 hash 精确匹配召回率为 0。两步缓解:
1. bin_size_m 由 0.02 加粗到 0.10, 容许量级与 scan 抖动一致
2. hough 端查询时, 不仅查 (bin_s1, bin_s2, bin_s3), 还查 ±neighbor_radius
   的 3D 邻域 (radius=1 时 27 个 hash)
3. 所有命中的 triplet 全部送入 Umeyama + 三重剪枝, 由后者剔除假匹配
4. 单点 hash 函数本体不变 (仍 side_lengths_only_v1)

代价: hash 碰撞与 Umeyama 调用次数 ~27 倍, 但 Umeyama 本身 ~微秒级, 200ms
预算内可承受。

### 4.2.6 hough 端角点方向二级过滤 (2026-05-14)

hash 本体仍为 `side_lengths_only_v1`。在 hash 邻域召回 + Umeyama 求出候选后,
hough 端读取 scan `incident_angles` 与 C_map `incident_angles`, 将 scan 入射墙方向按
候选 yaw 旋到 map frame, 要求至少 2 个三角形顶点存在 25° 内的方向匹配。

该过滤不进入 D_map hash, 只作为投票前的二级几何一致性检查, 用于压制
`support=1` / 小 coverage 的重复结构假三角。过滤后 hough 改成宽召回 shortlist:
`K=50`, `min_support_count=1`, `min_coverage_m=0.0`; 是否成功由 verifier 的
wall / free-space / line-direction / ICP 硬判定决定。

### 4.3 ③ 顶点对应 + Umeyama

**顶点 label 规则**（解决 6 种排列）：
- 给每个顶点打 label = `(touch_side_rank_1, touch_side_rank_2)`，其中 rank ∈ {0, 1, 2} = 按 sorted side_lengths 的位置
- 非退化三角形：每个顶点的 label 唯一 → scan ↔ BIM 顶点一对一映射唯一
- **等腰退化**（量化后两边长相等）：有 2 种合法映射，**两个都解 + 都投票**（让 Hough 消歧），代价 < 50% 计算量
- 等边退化（三边都等）：概率 ~ 0（bin=0.02 下），不专门处理

**Umeyama 求解**（Eigen 一行：`Eigen::umeyama(scan_pts, bim_pts, /*with_scale=*/false)`）：
- 输出 3×3 齐次矩阵 T，已自动强制 `det(R) = +1`
- 提取 `(x, y, yaw)`：x=T(0,2), y=T(1,2), yaw=atan2(T(1,0), T(0,0))

**三重剪枝**（任一失败 → 丢弃这个 match）：

| 剪枝 | 判定 | 默认阈值 |
|---|---|---|
| 残差 | `Σ ||bim_i - T·scan_i||² / 3 < ε` | ε = 0.05 m² |
| 手性 | `det(R) ≈ +1`（Umeyama 后再次校验） | tolerance 1e-3 |
| 地图域 | `(x, y)` 在 G_occ bbox 内，且 `G_occ[round(y), round(x)] != occupied` | 严格 |

### 4.4 ④ Hough 投票（高斯 splatting）

**参数**：

| 参数 | 默认 | 备注 |
|---|---|---|
| `Δx, Δy` | 0.20 m | ≈ 10× corner 噪声 |
| `Δyaw` | 2°（π/90 rad） | ≈ 5~10× yaw 噪声 |
| 累加器 bbox | 跟 G_occ 一致（35×45m） | 7.09M 名义 bin，实际稀疏 |
| splatting 邻域 | 3×3×3 = 27 个 bin | 中心权重 1.0，邻居 e^(-d²/2σ²)，σ=1 bin |
| yaw wraparound | `iyaw mod 180` | splatting 邻居 `(iyaw + 1) mod 180`，**不能跨负** |

**数据结构**（C++）：

```cpp
struct BinAccumulator {
  float total_weight = 0.0f;
  std::set<int> unique_scan_triangles;
  std::vector<Eigen::Vector2f> scan_centroids;
};

// key = (ix << 32) | (iy << 16) | iyaw  → uint64
std::unordered_map<uint64_t, BinAccumulator> hough_map;
```

**投票算法**：
```
for each valid_candidate (x, y, yaw, scan_tri_id, scan_centroid):
  for each (dx, dy, dyaw) in {-1, 0, +1}³ × Δ:
    bin_key = pack(round((x+dx)/Δx), round((y+dy)/Δy),
                   ((round((yaw+dyaw)/Δyaw)) mod 180))
    weight = exp(-(dx² + dy² + dyaw²) / 2)   // 离散邻居用 (相对 bin 距离)
    bin = hough_map[bin_key]
    bin.total_weight += weight
    bin.unique_scan_triangles.insert(scan_tri_id)
    bin.scan_centroids.push_back(scan_centroid)
```

### 4.5 ⑤ Top-K 提取（NMS + 弱筛）

```
1. 把 hough_map 转 vector<(bin_key, BinAccumulator)>
2. 按 total_weight desc 排序
3. 对每个 bin 从高到低:
     # NMS:与已选 bin 在 (Δx, Δy, Δyaw) 上都隔 >2 bin
     if dist_to_any_selected > 2 bin:
        # 弱筛
        if unique_scan_triangles.size >= min_support_count   # 当前 1
           and centroid_bbox_diagonal >= min_coverage_m:     # 当前 0.0m
          accept
     if selected.size == K (当前 50):
        break
```

**亚 bin 优化（可选）**：选中 bin 周围 3×3×3 邻域做 weighted centroid，给候选 (x, y, yaw) 一个亚 bin 精度的中心值。这一步可以晚点加，第一版直接用 bin 中心。

---

## 5. 输出 `bim_msgs::CandidateList`

```
header.stamp        ← 对齐 /bim/scan_features 的 window stamp
header.frame_id     ← "map_bim"
candidates[K]:
  pose_2d:
    x, y, yaw                     # 候选位姿（lidar 在 map_bim 中）
  hough_score                     # = total_weight，主排名
  support_count                   # = len(unique_scan_triangles)
  support_coverage                # = centroid bbox 对角线长度（m）
  bin_index { ix, iy, iyaw }      # 调试用
```

---

## 6. 参数 yaml（建议 `src/bim_bringup/config/pose_hough.yaml`）

```yaml
triangle:
  knn_for_triplets: 8              # 必须等于 D_map 同名参数
  min_triangle_perimeter_m: 9.0    # 必须等于 D_map 同名参数
  max_triangle_perimeter_m: 30.0   # 必须等于 D_map 同名参数

procrustes:
  residual_threshold_m2: 0.05
  chirality_tolerance: 1.0e-3

hough:
  dx_m: 0.20
  dy_m: 0.20
  dyaw_deg: 2.0
  splat_neighborhood: 1            # 1 = 3×3×3 邻域

top_k:
  K: 10
  nms_bin_distance: 2              # NMS 邻域(bin)
  min_support_count: 3
  min_coverage_m: 1.0
```

---

## 7. 设计决策记录

| 决策 | 选择 | 替代方案（已放弃） |
|---|---|---|
| 顶点对应 | 边长 rank 标签法（通常 1 个，等腰 2 个） | 全 6 排列：浪费 5/6 计算 |
| Procrustes 实现 | `Eigen::umeyama` | 自写 SVD：易错 |
| 投票 splatting | 3×3×3 高斯邻域 | 单 bin：稀疏数据下峰值不稳 |
| 累加器结构 | 稀疏 hash_map | dense array(7.09M cells)：99.98% 空 |
| Top-K 弱筛 | `support_count ≥ 3` + `coverage > 1m` | 只靠 `hough_score`：易被多命中假象骗 |
| 等腰退化 | 双投票 | 任意取一个：错时 Hough 没机会消歧 |
| 等边退化 | 不处理 | 三投票：bin=0.02 下概率几乎为零 |

---

## 8. 复杂度估算

| 阶段 | 复杂度 | 实测预期 |
|---|---|---|
| Triangle 枚举 + 周长过滤 | O(T') | T' ≤ 50, < 0.1ms |
| Hash 查表 | O(T') hash lookup | < 0.1ms |
| Umeyama + 剪枝 | O(matches) ≈ O(50) | ~1ms |
| Hough 投票（splatting） | O(matches × 27) ≈ 1.3k | < 1ms |
| Top-K + NMS | O(n log n), n < 1100 | < 1ms |
| **合计** | — | **< 5ms / init query** |

允许 INIT 阶段每 0.5s 重试一次，CPU 占用可忽略。

---

## 9. 与上下游的对齐项（必须严格遵守）

| 对齐项 | 来源 | 在哪强制 |
|---|---|---|
| `knn_for_triplets` | D_map.yaml | 启动时 assert `pose_hough.yaml::triangle.knn == d_map.knn` |
| `min/max_triangle_perimeter_m` | D_map.yaml | 同上 |
| `bin_size_m` + `hash_strategy` | D_map_index.json | 启动时读 json，本节点不重复配置 |
| `corner_merge_eps_m` | bim_scan_features yaml | 不直接用，但 scan/BIM 两侧必须同值 |
| 坐标系 | `livox_frame` (scan) → `map_bim` (output) | 输出位姿 frame_id 必须为 `map_bim` |

启动时把这些配置打印到日志一并校验，**不一致直接 abort**。

---

## 10. 不在本文档范围

- 模式 B 运动补偿（窗口积累由 bim_scan_features 负责）
- 验证 / 综合分数（见 `docs/m2_verifier.md`，待写）
- 状态机切换（见 bim_localizer_node 设计，待写）
- D_map v2 升级（见 ARCHITECTURE.md §11.1）

---

## 11. 验收方法

1. **正向 raycast 仿真**：在 Python 里用 G_occ 模拟 209 门口 5s 静止 scan → 跑 scan_features → 跑 pose_hough → top-1 候选与真值偏差应 < 1×Δ（即 `Δ_xy < 0.2m, Δ_yaw < 2°`）
2. **重复性测试**：同一仿真 scan 跑 100 次，top-1 候选稳定
3. **歧义场景**：在两个外形相似的房间分别仿真 scan → top-2 候选都应进 verifier，verifier 才能消歧
4. **真实 rosbag**（环境就绪后）：209 关门 5s 静止数据，top-1 必须落在 209 走廊侧

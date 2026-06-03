# BIM 离线处理 + Hough + RANSAC 三平面初始化工作流程报告

日期：2026-05-14  
工作区：`/home/zyj/bim_ws`  
目标：整理当前 BIM 先验地图、Hough 候选初始化、RANSAC 三平面初始化，以及离线候选融合验证流程，作为后续制作 PPT 的文字底稿。

---

## 1. 总体目标

本阶段工作的目标是利用 BIM 先验地图为机器人提供全局初始化位姿，使后续 `bim_localizer` 的局部 ICP / tracking 可以从一个合理初值开始。

当前系统有两条初始化候选来源：

1. **Hough 初始化**
   - 输入 LiDAR 窗口提取出的 2D 角点。
   - 通过三角形描述子和 BIM 侧 `D_map` 哈希表做全图匹配。
   - 输出一组全局 SE(2) 候选位姿。

2. **RANSAC 三平面初始化**
   - 输入累计 LiDAR 点云。
   - 用 RANSAC 提取垂直墙面平面。
   - 选三条 scan 平面，与 BIM `L_map` 墙线组合匹配。
   - 输出一组基于墙面几何约束的全局 SE(2) 候选位姿。

新增的离线评估工具把两路候选统一成 candidate pool，做 NMS / 融合，再用同一个 BIM verifier 重新评分，用于验证融合是否提升初始化鲁棒性。该工具只用于离线评估，不接入当前在线主链路。

---

## 2. 总体架构

```text
IFC / BIM 原始模型
        |
        v
bim_offline 离线处理
        |
        +--> M_sem.npz       语义点云
        +--> G_occ.npy       2D 占据栅格
        +--> L_map.npz       BIM 墙线
        +--> C_map.npz       BIM 角点
        +--> D_map.npz       BIM 三角描述子
        +--> G_dist.npz      到墙距离场
        +--> R_map.json      房间拓扑
        |
        +-------------------------+
                                  |
              +-------------------+-------------------+
              |                                       |
              v                                       v
      Hough 初始化候选                       RANSAC 三平面初始化候选
      src/bim_pose_hough                    src/bim_plane_init
              |                                       |
              +-------------------+-------------------+
                                  |
                                  v
                  离线候选融合与统一 verifier
                  tools_eval/init_fusion
                                  |
                                  v
           fused best pose / candidates CSV / overlay / report
```

设计边界：

- BIM 离线产物统一落在 `bim_offline/output/`。
- Hough 和 Plane 节点各自产生候选，不互相依赖。
- 融合评估工具只读候选 CSV 和 BIM 产物，不修改在线节点。
- 当前不接入 `/bim/init_pose` 主链路。

---

## 3. BIM 离线处理流程

BIM 离线处理模块位于 `bim_offline/`，核心任务是把 IFC 模型转换成在线初始化和定位可直接读取的轻量几何产物。

### 3.1 输入与坐标约定

- 输入：IFC / BIM 模型。
- 输出坐标系：`map_bim`。
- 单位：米。
- 2D 几何产物只使用 `x, y`，丢弃 `z`。
- `G_occ`、`L_map`、`C_map`、`D_map`、`G_dist` 是初始化阶段最关键的数据。

### 3.2 离线产物

| 产物 | 文件 | 用途 |
|---|---|---|
| 语义点云 | `M_sem.npz` | 保存 BIM 语义点、法向和元素索引，主要供可视化和后续语义定位使用 |
| 占据栅格 | `G_occ.npy` + `G_occ_meta.json` | 判断候选位姿是否落在地图范围内、是否压在墙体上 |
| 房间拓扑 | `R_map.json` | 房间 polygon、门连接关系，可用于 room containment |
| 墙线地图 | `L_map.npz` | 2D 墙线段，是 ICP 和三平面匹配的主要几何目标 |
| 角点地图 | `C_map.npz` | BIM 角点及 incident wall 信息，供 Hough 三角描述子使用 |
| 三角描述子 | `D_map.npz` + `D_map_index.json` | BIM 角点三元组哈希索引，供 Hough 全图查表 |
| 距离场 | `G_dist.npz` | O(1) 查询点到最近墙体的距离，供 wall alignment 评分 |

### 3.3 当前离线产物规模

`M_sem / G_occ / L_map / C_map / G_dist` 数字来自 `bim_offline/output/viz/report.txt`；`D_map` 当前以实际 `D_map.npz` 和 `D_map_index.json` 为准，因为 Hough 阶段已切到更宽召回的 v2 配置。

| 项 | 当前数值 |
|---|---:|
| `M_sem` 总点数 | 296,734 |
| wall 点数 | 167,586 |
| column 点数 | 82,118 |
| door 点数 | 38,000 |
| `G_occ` shape | 351 x 451 |
| `G_occ` resolution | 0.10 m |
| occupied / unknown / free | 5.336% / 4.669% / 89.995% |
| `L_map` 墙线段 | 87 |
| `C_map` 角点 | 161 |
| `D_map` triplets | 1,886 |
| `D_map` hash bins | 461 |
| `D_map` unique hash ratio | 0.244433 |
| `D_map` avg collision count | 4.091106 |
| `D_map` perimeter range | 3.157398 m 到 29.721527 m |
| `G_dist` max distance | 4.393177 m |

离线检查全部通过，说明 BIM 侧几何数据可作为初始化的稳定先验。

---

## 4. Hough 初始化流程

Hough 初始化包位于 `src/bim_pose_hough`。它的定位是“候选生成器”，即给出 top-K 个可能位姿，不负责最终判定。

### 4.1 上游 scan features

Hough 的输入来自 `/bim/scan_features`。上游 `bim_scan_features` 的设计是把 LiDAR 窗口点云压缩成 2D 几何特征：

```text
/livox/lidar
    |
    v
窗口积累 P_win
    |
    v
高度 / 距离滤波 + 体素降采样
    |
    v
xy 投影成 2D 栅格
    |
    v
HoughLinesP 提取 scan 侧墙线
    |
    v
线段合并 + 交点提取
    |
    v
L_lidar / C_lidar -> /bim/scan_features
```

关键点：

- scan 侧特征在 `base_link` 局部系。
- BIM 侧特征在 `map_bim` 全局系。
- Hough 要求解的就是 `base_link -> map_bim` 的 SE(2) 变换。
- scan 侧角点主要使用墙线交点，不把 LiDAR 视野边界端点当作真实角点。

### 4.2 Hough 核心算法

```text
C_lidar
   |
   | 1. 枚举 scan 侧三角形
   v
scan_triangles
   |
   | 2. 按边长排序并量化，查 D_map_index 哈希表
   v
matched BIM triplets
   |
   | 3. 顶点对应 + Eigen::umeyama 求 SE(2)
   v
valid pose candidates
   |
   | 4. 高斯 splatting 投票到稀疏 Hough 累加器
   v
hough bins
   |
   | 5. 排序 + NMS + support/coverage 弱筛
   v
/bim/init_candidates
```

主要实现细节：

- BIM 侧 `D_map` 使用角点三元组的 sorted side lengths 作为描述子。
- 哈希策略为 `side_lengths_only_v1`。
- `D_map_index.json` 中保存 `hash_to_triplets` 倒排表。
- 当前 Hough 配置使用 `bin_size = 0.10 m` 和 `neighbor_radius = 1`，即每个 scan triangle 查询 3 x 3 x 3 的 hash 邻域，用于缓解 scan 角点抖动造成的量化 miss。
- 使用 `Eigen::umeyama(scan_pts, bim_pts, false)` 求刚体变换。
- 使用三类剪枝：
  - 三角顶点残差。
  - rotation chirality。
  - 候选原点是否落在 `G_occ` 地图域且不在 occupied cell。
- 使用角点 incident wall direction 二级过滤，减少重复结构假匹配。
- Hough 累加器是稀疏 hash map，bin 分辨率默认：
  - `dx = 0.20 m`
  - `dy = 0.20 m`
  - `dyaw = 2 deg`
- top-K 输出前做 NMS 和弱筛：
  - `support_count`
  - `support_coverage`
- 当前 `pose_hough.yaml` 采用宽召回 shortlist：
  - triangle perimeter：3.0 m 到 30.0 m。
  - `top_k.K = 50`。
  - `min_support_count = 1`。
  - `min_coverage_m = 0.0`。
  - 低 support / coverage 的候选交给 corner direction filter 和后级 verifier 判定。

### 4.3 Hough 输出

Hough 节点发布：

- topic：`/bim/init_candidates`
- frame：`map_bim`
- 字段：
  - `x`
  - `y`
  - `yaw`
  - `hough_score`
  - `support_count`
  - `support_coverage`
  - `bin_ix / bin_iy / bin_iyaw`

同时会在 console 打印 top-1，便于离线阶段人工记录。

当前也已增加离线 CSV 落盘，默认目录：

```text
outputs123/hough_init/latest/
  candidates.csv
  summary.yaml
```

`candidates.csv` 字段包括：

```text
rank,x,y,yaw_rad,yaw_deg,hough_score,support_count,support_coverage,bin_ix,bin_iy,bin_iyaw
```

### 4.4 当前状态与风险

当前融合评估阶段运行时还没有可用的 Hough candidates CSV，因此该次离线融合结果按 `hough_missing: true` 处理，只验证了框架和 Plane baseline。后续重新跑 Hough 后，`outputs123/hough_init/latest/candidates.csv` 可直接作为融合工具输入。

已知风险：

- 早期 `D_map` 最小三角周长偏大的风险已通过 `min_triangle_perimeter_m = 3.0`、`bin_size = 0.10` 和 hash 邻域查询缓解；但小视野或角点不足时仍可能没有足够 scan triangles。
- Hough 原始输出不经过 ICP 精修，单独 top-1 可能有 0.5 到 1.5 m 误差，需要 verifier 兜底。
- 重复结构区域可能产生多个相近得分候选，需要统一 verifier 判定 SUCCESS / AMBIGUOUS / FAILURE。

---

## 5. RANSAC 三平面初始化流程

三平面初始化包位于 `src/bim_plane_init`。它的特点是直接利用累计点云中的墙面平面，与 BIM 墙线做几何约束匹配。

### 5.1 输入与输出

输入：

- `/livox/lidar`
- TF：`base_link <- livox_frame`
- BIM 产物：
  - `M_sem.npz`
  - `L_map.npz`
  - `G_occ.npy` + `G_occ_meta.json`
  - `G_dist.npz`

输出：

- `/bim/plane_init_pose`
- `/bim/plane_init_status`
- `/bim/plane_init_markers`
- 离线调试目录：`outputs123/plane_init/latest/`

当前离线调试目录包含：

- `candidates.csv`
- `summary.yaml`
- `accumulated_points_map.csv`
- `scan_planes_base.csv`
- `matched_bim_planes.csv`
- `debug_overlay_points.png`

### 5.2 点云累积与预处理

默认参数：

| 参数 | 当前默认值 |
|---|---:|
| 累积时间 | 20.0 s |
| z 滤波 | 0.20 m 到 2.50 m |
| 距离滤波 | 0.5 m 到 12.0 m |
| voxel size | 0.08 m |

流程：

```text
/livox/lidar
    |
    v
转到 base_link
    |
    v
z / range 滤波
    |
    v
体素降采样
    |
    v
累计 20s 点云
```

### 5.3 RANSAC 垂直平面提取

使用 PCL `SACSegmentation`：

| 参数 | 当前默认值 |
|---|---:|
| distance threshold | 0.05 m |
| max iterations | 300 |
| min inliers | 300 |
| max planes | 8 |
| vertical `abs(nz)` 上限 | 0.20 |

每次 RANSAC 提取一个平面后，从 remaining cloud 中剔除其内点，再继续提取下一个平面。只保留近似垂直的墙面平面。

随后做平面合并：

- normal 夹角小于 `5 deg`。
- offset 差小于 `0.12 m`。
- 以 inlier 数加权合并 normal / offset / 点集。

### 5.4 三平面选择

从合并后的 scan 平面中选择三条平面：

- 至少存在一对平面夹角大于 `20 deg`，避免三条近似平行线造成位姿退化。
- 选择总 inliers 最大的三平面组合。

当前 `init2` 输出的三条 scan 平面：

| rank | normal_x | normal_y | offset | inliers |
|---:|---:|---:|---:|---:|
| 1 | 0.999970 | -0.007750 | 5.221790 | 2086 |
| 2 | 0.002079 | -0.999998 | 3.381534 | 1818 |
| 3 | -0.007891 | -0.999969 | 3.554271 | 968 |

### 5.5 与 BIM 墙线匹配并求解位姿

三平面初始化把每条 scan 平面表示为 2D 直线：

```text
n_scan · p_base = offset_scan
```

BIM 墙线也表示成：

```text
n_bim · p_map = offset_bim
```

候选生成逻辑：

1. 枚举 BIM `L_map` 中的三墙组合。
2. 枚举三条 scan 平面到三条 BIM 墙的排列。
3. 枚举每条 scan normal 的正负方向。
4. 根据 normal 对齐估计 yaw。
5. 根据 offset 方程线性求解 translation：

```text
n_bim_i · t = offset_bim_i - sign_i * offset_scan_i
```

6. 剔除：
   - normal error 超过 `10 deg`。
   - 线性系统奇异。
   - 位姿非有限。
   - 候选原点落在 `G_occ` occupied cell。

### 5.6 三平面候选验证与精修

候选先用 `G_dist` 做 wall alignment：

```text
p_map = R(yaw) * p_base + t
d = G_dist[p_map]
wall_inlier_ratio = count(d <= 0.18m) / sampled_points
mean_residual = mean(d for inliers)
confidence = wall_inlier_ratio * exp(-mean_residual / 0.10)
```

然后对 top candidates 做 2D point-to-line ICP：

- target：`L_map` 墙线。
- source：累计点云投影到 base_link 的 2D 点。
- max iter：10。
- max correspondence：0.50 m。
- min correspondences：50。
- Jacobian 与 localizer 中 point-to-line ICP 对齐：

```text
J = [n.x, n.y, n · (R(yaw + pi/2) · p_base)]
```

通过条件：

- `wall_inlier_ratio >= 0.35`
- `mean_residual <= 0.18 m`

### 5.7 当前三平面结果

当前 `outputs123/plane_init/latest/summary.yaml`：

| 指标 | 数值 |
|---|---:|
| success | true |
| candidates | 30 |
| passed candidates | 30 |
| best x | -5.086531 |
| best y | -13.763174 |
| best yaw_rad | 0.004705 |
| best yaw_deg | 0.269598 |
| confidence | 0.475840 |
| wall_inlier_ratio | 0.510888 |
| mean_residual | 0.007107 |

对应匹配的 BIM 墙线：

| slot | bim_index | element_index | sign |
|---:|---:|---:|---:|
| 0 | 39 | 7080 | 1 |
| 1 | 19 | 6200 | 1 |
| 2 | 5 | 5479 | 1 |

---

## 6. Hough + RANSAC 候选融合离线评估

新增工具目录：

```text
tools_eval/init_fusion/
  README.md
  scripts/run_init_fusion.py
  init_fusion/
    candidate_io.py
    verifier.py
    viz.py
    report.py
```

该工具的目标不是替换在线节点，而是在离线环境验证：

- Hough 候选和三平面候选是否能互相补强。
- Hough / Plane 一致时是否应提升置信度。
- 统一 verifier 是否能稳定选出更可靠的 best pose。

### 6.1 输入

```text
Plane candidates:
  outputs123/plane_init/latest/candidates.csv

Plane debug points:
  outputs123/plane_init/latest/accumulated_points_map.csv

Optional Hough candidates:
  outputs123/hough_init/latest/candidates.csv

BIM data:
  bim_offline/output/L_map.npz
  bim_offline/output/G_occ.npy
  bim_offline/output/G_occ_meta.json
  bim_offline/output/G_dist.npz
```

如果 Hough CSV 不存在，工具不会失败，而是继续以 Plane-only 模式运行，并在 summary/report 中标记：

```text
hough_missing: true
```

### 6.2 统一候选格式

每个候选被转换为统一字段：

| 字段 | 说明 |
|---|---|
| `rank` | 排名 |
| `source` | `HOUGH` / `PLANE` / `FUSED` |
| `x, y, yaw_rad, yaw_deg` | 初始位姿 |
| `source_score` | 来源节点自己的分数 |
| `support_count` | 支持数量 |
| `support_coverage` | 支持覆盖范围 |
| `raw_fields_json` | 原始 CSV 行，便于回溯 |

### 6.3 融合规则

候选池：

```text
candidate_pool = hough_candidates + plane_candidates
```

NMS / 聚类规则：

- translation distance < 0.30 m。
- yaw difference < 3 deg。

聚类结果：

- 如果同一 cluster 内同时有 Hough 和 Plane：
  - 输出 `source = FUSED`。
  - 使用 source_score 加权平均 pose。
  - `consistency_bonus = 1.0`。
- 如果只有单源：
  - 保持 `source = HOUGH` 或 `source = PLANE`。
  - `consistency_bonus = 0.0`。

### 6.4 统一 verifier

所有融合后候选都使用同一套 BIM 几何重新评分。

验证点云：

- 优先读取 `accumulated_points_map.csv` 中的 `local_x/local_y/local_z`。
- verifier 重新用候选 pose 投影 `local_x/local_y`。
- 不直接使用该 CSV 里旧的 `map_x/map_y`。

验证指标：

1. `origin_valid`
   - 候选 `(x, y)` 在 `G_occ` 范围内。
   - 对应 cell 不是 occupied。

2. `wall_alignment`
   - 将 base_link 点云投影到 `map_bim`。
   - 查 `G_dist`。
   - 统计 `dist < 0.18 m` 的内点比例和平均残差。

3. `L_map` point-to-line ICP
   - 以候选 pose 为初值。
   - max iter = 10。
   - max correspondence = 0.50 m。
   - 输出 refined pose。
   - 用 refined pose 再算 wall alignment。

4. `free_space_conflict`
   - 第一版预留，当前未实现。

评分：

```text
final_confidence = wall_inlier_ratio * exp(-mean_residual / 0.10)

if source == FUSED:
    final_confidence *= 1.2
```

Hard gate：

- `origin_valid == true`
- `wall_inlier_ratio >= 0.35`
- `mean_residual <= 0.18`

三态判定：

```text
if no candidate passes:
    status = FAILURE
elif best_score < 0.25:
    status = FAILURE
elif second_best exists and best_score - second_best < 0.08:
    status = AMBIGUOUS
else:
    status = SUCCESS
```

### 6.5 当前融合评估结果

运行命令：

```bash
python3 tools_eval/init_fusion/scripts/run_init_fusion.py \
  --plane-candidates outputs123/plane_init/latest/candidates.csv \
  --plane-debug-dir outputs123/plane_init/latest \
  --hough-candidates outputs123/hough_init/latest/candidates.csv \
  --bim-data-dir bim_offline/output \
  --output-dir outputs123/init_fusion/init2
```

输出目录：

```text
outputs123/init_fusion/init2/
  fused_candidates.csv
  fusion_summary.yaml
  fusion_overlay.png
  report.md
```

当前结果：

| 指标 | 数值 |
|---|---:|
| status | SUCCESS |
| hough_missing | true |
| Plane candidates | 30 |
| Hough candidates | 0 |
| candidate pool | 30 |
| NMS 后候选数 | 3 |
| passed candidates | 3 |
| best source | PLANE |
| best refined x | -5.091514 |
| best refined y | -13.763440 |
| best refined yaw_rad | 0.004486 |
| best refined yaw_deg | 0.257038 |
| final_confidence | 0.476775 |
| wall_inlier_ratio | 0.510888 |
| mean_residual | 0.006911 |

解释：

- 当前没有 Hough CSV，因此这次不能证明融合优于单独 Plane。
- 这次验证完成的是：
  - 融合框架可运行。
  - Plane candidates 可被统一 verifier 回归验证。
  - 30 个三平面候选经 NMS 后压缩为 3 个主要位姿簇。
  - best pose 经过 ICP 只做了小幅修正，说明三平面初值与 BIM 墙线一致性较好。

---

## 7. 如何判断 Hough / Plane / FUSED 哪个更好

不能直接比较 Hough score 和 Plane confidence，因为两者来源不同、分数不可比。

正确比较方式是：**所有候选进入统一 verifier 后，用同一套指标比较**。

优先级：

1. `passes == 1`
2. `final_confidence` 越高越好
3. `mean_residual` 越低越好
4. 第一名与第二名差距是否足够大

判断融合有效的条件建议设为：

```text
best.source == FUSED
status == SUCCESS
best.final_confidence > best_plane_only.final_confidence
best.final_confidence - second_best.final_confidence >= 0.08
```

如果 Hough 与 Plane 落入同一 NMS cluster，说明两条独立几何路径互相支持，此时 `FUSED` 候选应该优先级更高。

如果 Hough 与 Plane 分别给出高分但不同的候选，状态很可能是 `AMBIGUOUS`，需要：

- 增加更多 LiDAR 累积帧。
- 等机器人轻微移动后重新初始化。
- 或引入 free-space raycast / 房间 containment 进一步判别。

---

## 8. 当前阶段结论

### 8.1 已完成

- BIM 离线产物完整，且基础质量检查通过。
- Hough 初始化节点已有候选生成主逻辑：
  - 读取 `C_map / D_map / G_occ / L_map`。
  - scan triangle 枚举。
  - hash 邻域查询。
  - Umeyama 求解。
  - corner direction filter。
  - Hough 投票、NMS、top-K 输出。
- RANSAC 三平面初始化已经在 `init2` 上跑通：
  - 输出 30 个候选。
  - best pose 成功通过 wall alignment。
  - confidence 约 0.476。
- 新增离线融合评估工具：
  - 支持 optional Hough CSV。
  - 支持 Plane candidates。
  - 支持 NMS / FUSED cluster。
  - 支持统一 BIM verifier 和 ICP refined pose。
  - 输出 CSV、YAML、PNG、Markdown 报告。

### 8.2 当前限制

- 当前没有真实 Hough candidates CSV，因此还不能实证 Hough + Plane 融合优于 Plane-only。
- `free_space_conflict` 在融合 evaluator 中仍是预留字段。
- 当前比较主要基于单个 `init2` 运行，尚不能代表多场景鲁棒性。
- Hough 原始候选需要离线落 CSV，才能进入融合工具做系统评估。

### 8.3 下一步建议

1. 增加 Hough candidates CSV 导出或录制 `/bim/init_candidates`。
2. 重新跑 Hough，在同一 rosbag/init2 上同时收集：
   - Hough top-K。
   - Plane top-K。
   - FUSED top-K。
3. 跑 `tools_eval/init_fusion`，比较：
   - best source。
   - final confidence。
   - wall_inlier_ratio。
   - mean_residual。
   - SUCCESS / AMBIGUOUS / FAILURE。
4. 补充 free-space conflict：
   - 从候选原点到 LiDAR hit 点做 DDA raycast。
   - 统计 ray 穿墙比例。
5. 扩展到多 bag / 多初始点，统计成功率和歧义率。

---

## 9. PPT 制作建议

建议拆成 10 页左右。

| 页码 | 标题 | 内容重点 | 可用素材 |
|---:|---|---|---|
| 1 | 任务目标 | 利用 BIM 先验实现 LiDAR 全局初始化；比较 Hough、RANSAC 三平面和融合候选 | 一句话目标 + 总流程图 |
| 2 | 系统总体架构 | IFC -> BIM 离线产物 -> 两路候选 -> 统一 verifier -> best pose | 本报告第 2 节架构图 |
| 3 | BIM 离线产物 | `G_occ/L_map/C_map/D_map/G_dist` 的作用和当前规模 | `bim_offline/output/viz/06_combined.png` |
| 4 | Hough 初始化 | scan 角点三角描述子、D_map 哈希查表、Umeyama、Hough 投票 | Hough 5 步流程图 |
| 5 | RANSAC 三平面初始化 | 点云累计、RANSAC 垂直面、三平面选择、BIM 墙线匹配 | `outputs123/plane_init/latest/debug_overlay_points.png` |
| 6 | 统一 verifier | origin_valid、G_dist wall alignment、L_map point-to-line ICP、三态判定 | verifier 流程图 |
| 7 | 候选融合策略 | Hough + Plane candidate pool、0.30m/3deg NMS、FUSED bonus | NMS cluster 示意图 |
| 8 | 当前实验结果 | Plane-only 当前结果；Hough 缺失；融合框架已跑通 | `outputs123/init_fusion/init2/fusion_overlay.png` |
| 9 | 如何判断更好 | 用统一 verifier 分数比较，不比较原始 source_score；SUCCESS/AMBIGUOUS/FAILURE | 指标表 |
| 10 | 结论与下一步 | 已完成、限制、下一步接 Hough CSV 和 free-space conflict | roadmap |

推荐 PPT 叙事线：

1. BIM 不是直接拿来定位，而是先离线变成可计算的几何索引。
2. Hough 方法解决“全图搜索”的问题，但可能受角点质量和重复结构影响。
3. RANSAC 三平面方法利用墙面几何，当前在 init2 上已经给出稳定初值。
4. 融合方法不直接相信任何单一路径，而是把候选放进同一个 verifier 里公平比较。
5. 当前实验结论是 Plane verifier 回归成功；真正的融合增益需要补齐 Hough candidates 后统计。

---

## 10. 关键文件索引

### BIM 离线

- `INTERFACES.md`
- `bim_offline/output/`
- `bim_offline/output/viz/report.txt`
- `bim_offline/output/viz/06_combined.png`

### Hough

- `docs/m2_pose_hough.md`
- `docs/phase4_hough_dispatch.md`
- `src/bim_bringup/config/pose_hough.yaml`
- `src/bim_pose_hough/src/pose_hough_node.cpp`
- `src/bim_pose_hough/launch/pose_hough.launch.py`

### RANSAC 三平面

- `src/bim_plane_init/src/bim_plane_init_node.cpp`
- `src/bim_plane_init/launch/plane_init.launch.py`
- `outputs123/plane_init/latest/summary.yaml`
- `outputs123/plane_init/latest/candidates.csv`
- `outputs123/plane_init/latest/debug_overlay_points.png`

### 融合评估

- `tools_eval/init_fusion/README.md`
- `tools_eval/init_fusion/scripts/run_init_fusion.py`
- `outputs123/init_fusion/init2/fusion_summary.yaml`
- `outputs123/init_fusion/init2/fused_candidates.csv`
- `outputs123/init_fusion/init2/fusion_overlay.png`
- `outputs123/init_fusion/init2/report.md`

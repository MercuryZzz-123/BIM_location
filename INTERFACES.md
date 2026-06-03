# INTERFACES — 模块间数据契约

所有离线产物落盘到 `bim_offline/output/`。在线 C++ 节点（M2/M3）读这些文件。
**这份契约是骨架与实现的对齐点**——填实现时必须按字段名 / shape / dtype 输出，否则下游会断。

坐标约定：
- 全局坐标系 `map_bim`，z 朝上，单位 m
- 2D 量（L_map / C_map / G_occ / G_dist）只用 xy，丢 z
- IFC 原始单位是 mm（unit_scale=0.001），所有产物在落盘前转成 m

---

## 1. `M_sem` — 语义点云

**文件**: `output/M_sem.npz`（由 `ifc_to_sem_cloud.py` 从 IFC 重新生成）

| 字段 | shape | dtype | 说明 |
|---|---|---|---|
| `xyz` | [N, 3] | float32 | 点坐标（m，map_bim 系） |
| `normals` | [N, 3] | float32 | 法向量，**朝向室内**，单位向量 |
| `label` | [N] | `<U16` | 字符串标签：`wall`/`column`/`floor`/`ceiling`/`door`/`slab_other` |
| `stability_id` | [N] | uint8 | 1=hard, 2=semi, 3=dynamic |
| `element_index` | [N] | int32 | 反查 IfcElement 用 |

---

## 2. `G_occ` — 2D 占据栅格

**文件**: `output/G_occ.npy` + `output/G_occ_meta.json`（由 `build_occupancy.py` 从 IFC 重新生成）

| 字段 | 说明 |
|---|---|
| `G_occ.npy` | [H, W] uint8，0=free / 1=occupied / 255=unknown |
| meta.resolution | float，m / cell（0.1） |
| meta.origin | [2] float，[x_min, y_min]（m，map_bim 系） |
| meta.shape | [H, W]，行=Y、列=X |

栅格 (i, j) → 世界坐标：`(x, y) = origin + (j+0.5, i+0.5) * resolution`

---

## 3. `R_map` — 房间拓扑

**文件**: `output/R_map.json`（已有，软链 `topology_graph.json`）

```jsonc
{
  "rooms": [
    {"id": 0, "polygon_xy": [[x,y], ...], "centroid": [x,y], "area_m2": ...}
  ],
  "doors": [
    {"id": 5, "xy": [x,y], "connects": [room_id_a, room_id_b]}
  ]
}
```

备注：2026-05-13 验收时发现 `io_utils.py` 曾缺 `load_r_map` / `save_r_map`；现已补齐，JSON 结构仍保持为上面的 `rooms` / `doors` 顶层字段。

---

## 4. `L_map` — 2D 墙线

**文件**: `output/L_map.npz`

| 字段 | shape | dtype | 说明 |
|---|---|---|---|
| `p1` | [L, 2] | float32 | 墙线一端 (x, y) |
| `p2` | [L, 2] | float32 | 墙线另一端 (x, y) |
| `thickness` | [L] | float32 | 墙厚（m） |
| `wall_angle` | [L] | float32 | 墙体方向角 ∈ [0, π)（弧度，atan2 取模 π） |
| `element_index` | [L] | int32 | 反查 `M_sem.element_index` 一致的 IfcWall |
| `length` | [L] | float32 | 线段长度（冗余但好用） |

提取策略（2026-05-13 调研后定）：
- 本 BIM 144 面 `IfcWallStandardCase`（F2=87，F3=57），M1 只取 F2 = 87；均有 `Axis Curve2D` 表示 → 直接读
- 极短墙（<`l_map.min_wall_length_m`，默认 0.2m）丢弃
- 在 storey z_range 内的墙才保留（F2）
- 不实现 footprint 中线降级路径（当前 BIM 用不上）

---

## 5. `C_map` — 角点

**文件**: `output/C_map.npz`

| 字段 | shape | dtype | 说明 |
|---|---|---|---|
| `xy` | [M, 2] | float32 | 角点坐标 |
| `corner_type` | [M] | uint8 | 1=endpoint, 2=corner, 3=T-junction, 4=cross（不变式：`corner_type == min(num_incident_walls, 4)`） |
| `incident_walls_offsets` | [M+1] | int32 | CSR 风格偏移（变长列表） |
| `incident_walls` | [K] | int32 | 关联的 L_map 行索引（flatten） |
| `incident_angles` | [K] | float32 | 每条入射墙的方向角（弧度，范围 [-π, π]，atan2 原生输出，不取模——从角点指向墙远端） |

去重阈值：距离 < `corner_merge_eps`（默认 0.05m）的角点合并。

---

## 6. `D_map` — 三角描述子

**文件**: `output/D_map.npz` + `output/D_map_index.json`

`D_map.npz`:
| 字段 | shape | dtype | 说明 |
|---|---|---|---|
| `triplet` | [T, 3] | int32 | 三个 C_map 行索引 |
| `side_lengths` | [T, 3] | float32 | **升序**的三角形边长（旋转/平移不变量） |
| `wall_angles` | [T, 3] | float32 | 每个顶点关联墙方向角的差分（不变量，可选） |
| `hash` | [T] | uint64 | 量化后的几何哈希 |

`D_map_index.json`:
```jsonc
{
  "bin_size_m": 0.10,            // 边长量化粒度
  "hash_strategy": "side_lengths_only_v1",
  "hash_to_triplets": {           // 哈希倒排表（M2 查询用）
    "1234567890": [42, 1057, ...]
  },
  "unique_hash_ratio": 0.83
}
```

哈希生成（参考）：`uint64(q0) << 42 | uint64(q1) << 21 | uint64(q2)`，其中 `qi = round(side_lengths[i] / bin_size_m)`，限制 21bit 内。

枚举范围：先全枚举所有 C(M,3) 三元组；M > 200 时改为"每个角点取最近 K=8 邻居"裁剪。

---

## 7. `G_dist` — 距离场

**文件**: `output/G_dist.npz`

| 字段 | shape | dtype | 说明 |
|---|---|---|---|
| `dist_m` | [H, W] | float32 | 每个 cell 到最近 occupied cell 的欧氏距离（m） |
| `origin` | [2] | float32 | 同 G_occ.origin |
| `resolution` | scalar | float32 | 同 G_occ.resolution |

实现一行：`scipy.ndimage.distance_transform_edt(G_occ != 1) * resolution`

用途：M2 verification 查询、M3 free-space ray 一致性检查、L1 动态过滤兜底。

---

## 模块依赖图

```
                IFC
                 │
       ┌─────────┼──────────┐
       ▼         ▼          ▼
  ifc_to_sem  build_occ  extract_walls
   (M_sem)    (G_occ)     (L_map)
                │           │
                ▼           ▼
          build_dist    build_corners
            (G_dist)     (C_map)
                            │
                            ▼
                     build_descriptors
                         (D_map)

  viz_maps 依赖 全部上游产物
```

---

## 在线 (C++) 加载约定

C++ 侧用 `cnpy` 读 .npz、`nlohmann::json` 读 .json。
所有产物路径通过 `bim_map_server` 节点参数 `bim_data_dir` 传入，
节点启动时一次性加载，发布到静态 latched topic：

| Topic | Type | 来源 |
|---|---|---|
| `/bim/M_sem` | sensor_msgs/PointCloud2 | M_sem |
| `/bim/G_occ` | nav_msgs/OccupancyGrid | G_occ |
| `/bim/G_dist` | nav_msgs/OccupancyGrid（rescaled）| G_dist |
| `/bim/L_map` | visualization_msgs/MarkerArray | L_map |
| `/bim/C_map` | visualization_msgs/MarkerArray | C_map |
| `/bim/mesh_marker` | visualization_msgs/MarkerArray | （可选）IFC mesh 可视化 |

D_map 是 hash 表，不发 topic，直接由 `bim_pose_hough` 节点加载。

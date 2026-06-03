# build_corners.py 设计文档

**模块**：`bim_offline.build_corners`
**输入**：`output/L_map.npz`
**输出**：`output/C_map.npz`
**契约**：`/home/zyj/bim_ws/INTERFACES.md` §5
**配套**：`/home/zyj/Report_Friday/IMPLEMENTATION.md` §4（简版）

---

## 1. 模块目的

把 2D 墙线段集合（`L_map`）转成**角点集合**（`C_map`），并记录每个角点的入射墙及其方向角，供 M2（Pose Hough）使用。

**为什么需要角点**：
- 角点是 BIM 中**稀疏、稳定、可重复发现**的几何特征
- LiDAR 扫描里也能提角点（`bim_scan_features` 节点做的事）
- 全局定位时把 scan 角点和 `C_map` 匹配（通过 D_map 三元组），就能算出位姿

**为什么角点而不是直接用墙线**：
- 墙线在扫描里是部分可见的（被遮挡、截断），匹配难
- 角点是 0 维特征，旋转/平移变换简单，K 近邻好做

---

## 2. 在 pipeline 中的位置

```
extract_walls ──► L_map.npz ──► [build_corners] ──► C_map.npz ──► build_descriptors ──► D_map.npz
                                                                                              │
                                                                                              ▼
                                                                                       M2 Pose Hough
```

- **唯一上游**：`extract_walls.py`（依赖 L_map 的 `p1/p2/element_index`）
- **下游**：`build_descriptors.py`（只用 `C_map.xy`，其他字段对它透明）
- **不依赖**：IFC、M_sem、G_occ。纯几何变换，输入 ↔ 输出确定性强

---

## 3. 输入输出契约

### 3.1 输入：`L_map.npz`

只用其中三个字段：

| 字段 | shape | dtype | 用途 |
|---|---|---|---|
| `p1` | `[L, 2]` | float32 | 段起点 (x, y) |
| `p2` | `[L, 2]` | float32 | 段终点 (x, y) |
| `length` | `[L]` | float32 | 段长（算容差用） |

其他字段（thickness / wall_angle / element_index）本模块不用。

### 3.2 输出：`C_map.npz`

| 字段 | shape | dtype | 说明 |
|---|---|---|---|
| `xy` | `[M, 2]` | float32 | 角点坐标 |
| `corner_type` | `[M]` | uint8 | 1=endpoint, 2=corner, 3=T, 4+=cross |
| `incident_walls_offsets` | `[M+1]` | int32 | CSR offsets |
| `incident_walls` | `[K]` | int32 | 入射墙索引（指向 L_map） |
| `incident_angles` | `[K]` | float32 | 每条入射墙在该角点处的方向角（弧度，范围 [-π, π]） |

`K = incident_walls_offsets[-1]`，CSR 风格变长列表。

**遍历模式**：
```python
for m in range(M):
    s, e = offsets[m], offsets[m+1]
    walls = incident_walls[s:e]    # 第 m 个角点入射的墙索引列表
    angles = incident_angles[s:e]  # 对应的方向角
```

### 3.3 配置：`extraction.yaml::c_map`

| 参数 | 默认 | 含义 |
|---|---|---|
| `corner_merge_eps_m` | 0.05 | 合并半径：距离 < eps 的候选角点归为一个 |
| `endpoint_extension_m` | 0.10 | 容差延长量：处理 BIM 中墙线没严丝合缝的情况 |
| `intersection_within_segment` | true | 是否限制交点必须落在段内（含 ext 容差） |

---

## 4. 函数级架构

7 个函数，自下而上：

```
       ┌────────────────────────────────────────────────────┐
       │  main()                                            │
       │  ─ 读 L_map + 配置                                 │
       │  ─ 调用下面流水线                                  │
       │  ─ 写 C_map                                        │
       └─────────┬──────────────────────────────────────────┘
                 │
       ┌─────────▼──────────────────────────────────────────┐
       │  build_c_map(l_map, cfg) → dict                    │  ★ 顶层管道
       └─┬─────────┬─────────┬─────────┬─────────┬──────────┘
         │         │         │         │         │
         ▼         ▼         ▼         ▼         ▼
   gather_   merge_    compute_  classify_   to_csr()
   candidates() candidates()  incident_  corner_type()
                            angles()
         │
         ▼
   segment_intersection()    ← 纯几何 helper
```

| 函数 | 输入 | 输出 | 是否纯函数 |
|---|---|---|---|
| `segment_intersection()` | 4 个 2D 点 + eps + ext | `(x, y, t_a, t_b)` 或 None | ✅ 纯 |
| `gather_candidates()` | L_map 字段 + cfg | `[Candidate]` 列表 | ✅ 纯 |
| `merge_candidates()` | candidates + eps | `(merged_xy[M,2], clusters)` | ✅ 纯 |
| `compute_incident_angles()` | clusters + L_map + merged_xy | `[[angle, ...]] × M` | ✅ 纯 |
| `classify_corner_type()` | 入射墙数 | uint8 | ✅ 纯 |
| `to_csr()` | 嵌套列表 | CSR offsets + values | ✅ 纯 |
| `build_c_map()` | L_map dict + cfg | C_map dict | 编排，不直接 IO |
| `main()` | argv | — | 不纯（IO） |

**测试策略**：底层 6 个函数都是纯函数，单元测试覆盖。`build_c_map()` 给个合成 L_map 做集成测试。`main()` 不写测试，只验 CLI 跑通。

---

## 5. 算法细节

### Step 1：`gather_candidates()` — 收集所有候选角点

每个候选角点是一个三元组 `(xy, wall_id, source)`，其中 `source` ∈ `{"endpoint", "intersection"}`。

```python
@dataclass
class Candidate:
    xy: np.ndarray        # shape (2,) float32
    wall_id: int          # 该候选关联的墙索引（L_map 中的索引）
    source: str           # "endpoint" 或 "intersection"
    # 若 source="intersection"，另一个 wall_id 在合并阶段聚合时补
```

**两种来源**：

1. **端点**：对每条墙线段，把 p1 和 p2 都作为候选（wall_id = i）
   - 共 `2L` 个端点候选

2. **交点**：对每对 (i, j)（i < j）墙线，调用 `segment_intersection()`
   - 若 within_segment=true，仅保留 t_i ∈ [-tol_i, 1+tol_i] 且 t_j ∈ [-tol_j, 1+tol_j]
     其中 `tol_i = endpoint_extension_m / length[i]`
   - 平行墙跳过
   - 每个交点产出**两条**候选记录（一个给 wall i，一个给 wall j），xy 相同

**复杂度**：交点检查 O(L²)，L=144 时 ≈ 10k 次操作，可接受。L > 500 再考虑空间索引（BVH / 网格）。

**代码草图**：
```python
def gather_candidates(p1, p2, length, cfg) -> list[Candidate]:
    L = len(p1)
    out = []

    # 1a. 端点
    for i in range(L):
        out.append(Candidate(p1[i], i, "endpoint"))
        out.append(Candidate(p2[i], i, "endpoint"))

    # 1b. 两两交点
    for i in range(L):
        for j in range(i + 1, L):
            tol_i = cfg["endpoint_extension_m"] / length[i]
            tol_j = cfg["endpoint_extension_m"] / length[j]
            res = segment_intersection(
                p1[i], p2[i], p1[j], p2[j],
                within_segment=cfg["intersection_within_segment"],
                tol_a=tol_i, tol_b=tol_j,
            )
            if res is None:
                continue
            xy, t_i, t_j = res
            out.append(Candidate(xy, i, "intersection"))
            out.append(Candidate(xy, j, "intersection"))
    return out
```

### Step 2：`segment_intersection()` — 纯几何

经典 2D 线段求交。给定 `a = p1a + t_a * (p2a - p1a)`，`b = p1b + t_b * (p2b - p1b)`，解 a = b。

```python
def segment_intersection(p1a, p2a, p1b, p2b, *,
                         within_segment=True, tol_a=0.0, tol_b=0.0,
                         eps=1e-9):
    d_a = p2a - p1a
    d_b = p2b - p1b
    cross = d_a[0] * d_b[1] - d_a[1] * d_b[0]
    if abs(cross) < eps:
        return None  # 平行
    diff = p1b - p1a
    t_a = (diff[0] * d_b[1] - diff[1] * d_b[0]) / cross
    t_b = (diff[0] * d_a[1] - diff[1] * d_a[0]) / cross
    if within_segment:
        if not (-tol_a <= t_a <= 1 + tol_a):
            return None
        if not (-tol_b <= t_b <= 1 + tol_b):
            return None
    xy = p1a + t_a * d_a
    return xy.astype(np.float32), float(t_a), float(t_b)
```

### Step 3：`merge_candidates()` — 聚类

把距离 < `corner_merge_eps_m` 的候选合并为一个角点。

**方法**：scipy.spatial.cKDTree + Union-Find

```python
def merge_candidates(candidates, eps):
    xys = np.array([c.xy for c in candidates], dtype=np.float32)
    tree = cKDTree(xys)
    pairs = tree.query_pairs(eps)   # 返回 set of (i, j)

    parent = list(range(len(candidates)))
    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x
    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    for i, j in pairs:
        union(i, j)

    # 收集簇
    clusters = defaultdict(list)
    for idx in range(len(candidates)):
        clusters[find(idx)].append(idx)
    cluster_list = list(clusters.values())

    # 每簇取均值作为最终位置
    merged_xy = np.array([
        xys[ids].mean(axis=0) for ids in cluster_list
    ], dtype=np.float32)

    return merged_xy, cluster_list  # cluster_list[k] = [candidate_idx, ...]
```

**为什么用均值而不是中位数**：交点位置已经有几何意义，端点位置可能稍偏（BIM 误差），均值能起平滑作用。

**为什么不用 DBSCAN**：DBSCAN 会因为密集候选连成长链（"chain effect"），不适合本场景。`query_pairs` + Union-Find 是显式定义"任意一对距离 < eps 就合并"，更可控。

### Step 4：`compute_incident_angles()` — 入射墙 + 方向角

对每个合并后的角点，统计：
- 有哪些不同的 `wall_id` 入射到它（去重）
- 每条入射墙在该角点处的"方向角"

**方向角定义**：从角点出发，沿这条墙**走向远端**的方向角（弧度，atan2 范围 `[-π, π]`）。

为什么不取 mod π：方向有意义。`build_descriptors` 不用方向角，但下游 M2/M3 ICP 可能用——保留信息更安全。

```python
def compute_incident_angles(candidates, clusters, merged_xy, p1, p2):
    M = len(clusters)
    walls_per_corner = [None] * M
    angles_per_corner = [None] * M

    for k, cand_ids in enumerate(clusters):
        c_xy = merged_xy[k]
        wall_to_angle = {}   # dedup by wall_id

        for cid in cand_ids:
            cand = candidates[cid]
            w = cand.wall_id
            if w in wall_to_angle:
                continue
            # 找该墙的远端
            d1 = np.linalg.norm(p1[w] - c_xy)
            d2 = np.linalg.norm(p2[w] - c_xy)
            far = p2[w] if d2 > d1 else p1[w]
            angle = np.arctan2(far[1] - c_xy[1], far[0] - c_xy[0])
            wall_to_angle[w] = float(angle)

        walls_per_corner[k] = sorted(wall_to_angle.keys())
        angles_per_corner[k] = [wall_to_angle[w] for w in walls_per_corner[k]]

    return walls_per_corner, angles_per_corner
```

**易错**：同一墙 i 可能出现在簇里多次（端点 + 多个交点候选都属于墙 i），用 dict 去重。

### Step 5：`classify_corner_type()` — 拓扑分类

```python
def classify_corner_type(n_walls: int) -> int:
    if n_walls <= 1: return 1   # endpoint
    if n_walls == 2: return 2   # corner (普通 L 形)
    if n_walls == 3: return 3   # T-junction
    return 4                    # cross (4 walls or more)
```

注意：**孤立墙线两端 = endpoint 类型**。如果一面墙没和任何其他墙交（实验室角落，或 IFC 画歪了），它的两个端点都是 type=1。

### Step 6：`to_csr()` — 打包变长结构

```python
def to_csr(walls_per_corner, angles_per_corner):
    offsets = np.zeros(len(walls_per_corner) + 1, dtype=np.int32)
    for i, walls in enumerate(walls_per_corner):
        offsets[i + 1] = offsets[i] + len(walls)
    incident_walls = np.concatenate([
        np.array(w, dtype=np.int32) for w in walls_per_corner
    ]) if walls_per_corner else np.empty(0, dtype=np.int32)
    incident_angles = np.concatenate([
        np.array(a, dtype=np.float32) for a in angles_per_corner
    ]) if angles_per_corner else np.empty(0, dtype=np.float32)
    assert offsets[-1] == len(incident_walls)
    return offsets, incident_walls, incident_angles
```

### Step 7：`main()` — 编排

```python
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    paths = load_yaml(args.config)
    cfg = load_yaml(args.extraction)["c_map"]

    l_map = io_utils.load_l_map(Path(paths["output_dir"]) / "L_map.npz")
    c_map = build_c_map(l_map, cfg)
    io_utils.save_c_map(Path(paths["output_dir"]) / "C_map.npz", **c_map)
    print(f"C_map: {len(c_map['xy'])} corners")
```

---

## 6. 边界情况与处理

| 情况 | 处理 |
|---|---|
| 两条墙平行 | `segment_intersection` 返回 None，跳过 |
| 两条墙端点重合（共同角点） | gather_candidates 会同时产出 2 个端点候选 + 1 个交点候选（若 within_segment 容差够），merge 后合并为 1 个角点 |
| 一条墙完全在另一条墙内（重合段） | 一般 IFC 不会有，但若出现：cross 接近 0 → 平行 → 跳过交点；端点会照常加入 |
| 墙画歪了，端点差几 cm | endpoint_extension_m=0.1 给容差；corner_merge_eps_m=0.05 合并 |
| 孤立墙（无邻居） | 两个端点都是 type=1，无 incident wall 对方 |
| 数值精度：极短墙 (length < eps) | 上游 extract_walls 已经过滤 < min_wall_length_m，本模块不再判断 |
| 同一对墙多次交（曲线？） | 当前 L_map 全是直线，每对最多一个交点。若未来加曲线，segment_intersection 需要返回 list |
| 候选数爆炸（L > 1000） | O(L²) 退化，需要换空间索引。暂不处理 |

---

## 7. 配置参数详解

### `corner_merge_eps_m`（默认 0.05m）

**意义**：聚类半径。距离 < eps 的候选归为同一角点。

**怎么调**：
- 太小（< 0.02）：BIM 数值噪声导致一个物理角点被切成多个，corner 数虚高
- 太大（> 0.2）：相邻房间的墙角被错并，corner 数偏少
- 0.05 ≈ 墙厚（0.2m）的 1/4，是常用经验值

**验证**：跑完看 `len(C_map.xy)`，对照肉眼数的 BIM 角点数。

### `endpoint_extension_m`（默认 0.10m）

**意义**：交点容差。允许交点稍微落在段外（处理 BIM 画歪）。

**机制**：转换为参数化容差 `tol = ext / length`，所以长墙的相对容差小、短墙大。

**怎么调**：
- 太小（< 0.05）：墙画歪的角点漏掉
- 太大（> 0.3）：长墙之间会产生远端"幽灵"交点

### `intersection_within_segment`（默认 true）

**意义**：是否限制交点必须落在两条段内。

**false 的后果**：墙的延长线交点全部纳入，角点数会炸（O(L²)），且大量"幽灵"角点不在墙体上。**保持 true**。

---

## 8. 单元测试方案

`tests/test_build_corners.py`（建议位置 `bim_offline/tests/`）

### 测试 1：方形房间
```python
def test_square_room():
    p1 = np.array([[0,0], [10,0], [10,10], [0,10]], dtype=np.float32)
    p2 = np.array([[10,0], [10,10], [0,10], [0,0]], dtype=np.float32)
    length = np.array([10,10,10,10], dtype=np.float32)
    l_map = {"p1": p1, "p2": p2, "length": length}
    cfg = {"corner_merge_eps_m": 0.05, "endpoint_extension_m": 0.10,
           "intersection_within_segment": True}
    c_map = build_c_map(l_map, cfg)
    assert len(c_map["xy"]) == 4
    assert (c_map["corner_type"] == 2).all()
    # 每个角点入射 2 条墙
    assert (np.diff(c_map["incident_walls_offsets"]) == 2).all()
```

### 测试 2：T 形
```python
def test_t_junction():
    # 一条横墙 + 一条竖墙从中间分出
    p1 = np.array([[0,0],   [5,0]], dtype=np.float32)
    p2 = np.array([[10,0],  [5,5]], dtype=np.float32)
    length = np.array([10, 5], dtype=np.float32)
    c_map = build_c_map(...)
    # 应该有 3 个 endpoint (type=1) + 1 个 T (type=3) = 4 corners
    assert len(c_map["xy"]) == 4
    assert (c_map["corner_type"] == 3).sum() == 1
```

### 测试 3：BIM 画歪
```python
def test_imperfect_corner():
    # 两条墙端点差 0.07m，应在 ext=0.1 容差内并入同一角点
    p1 = np.array([[0,0], [10.07, 0]], dtype=np.float32)
    p2 = np.array([[10,0], [10.07, 10]], dtype=np.float32)
    length = np.array([10, 10], dtype=np.float32)
    c_map = build_c_map(...)
    # 期望 3 个 corners（不是 4）
    assert len(c_map["xy"]) == 3
```

### 测试 4：孤立墙
```python
def test_isolated_wall():
    p1 = np.array([[0,0]], dtype=np.float32)
    p2 = np.array([[5,0]], dtype=np.float32)
    length = np.array([5], dtype=np.float32)
    c_map = build_c_map(...)
    assert len(c_map["xy"]) == 2
    assert (c_map["corner_type"] == 1).all()
```

---

## 9. 验收映射

对应 `ACCEPTANCE.md` §M1.4：

| 验收点 | 怎么在本模块保证 |
|---|---|
| 每房间角点 ≥ 3 | gather + merge 设计自带，配方形/L形房间 enough |
| eps=0.05m 内无重复 | merge_candidates 用 query_pairs 强制 |
| corner_type 分布有 endpoint/corner/T 三类 | classify_corner_type 完整覆盖 |
| CSR 一致性 `offsets[-1] == len(incident_walls)` | to_csr 内 assert |
| incident_angles 差值合理 | compute_incident_angles 不取模，方向有意义 |

跑完后建议加 `print` 输出：
```
[build_corners] 144 walls → 287 candidates → 89 merged corners
  type 1 (endpoint): 18
  type 2 (corner):   58
  type 3 (T):        12
  type 4 (cross):     1
  CSR check: offsets[-1]=156 == len(incident_walls)=156 ✓
```

---

## 10. 已知局限与未来扩展

| 局限 | 影响 | 何时解决 |
|---|---|---|
| O(L²) 交点检查 | L > 500 后慢 | 实验室 L=144，不动；多楼层后用 R-tree 改 O(L log L) |
| 不利用 wall_angle 区分近平行 | 个别角点定位偏 | 验收发现问题再加 |
| 不输出 corner_quality 评分 | 下游 verify 无法按质量加权 | M2 调参时若发现需要再加 |
| 不处理曲线墙 | 当前 BIM 全是直线 | 未来 BIM 有 Curve 墙时扩展 |
| Union-Find 簇均值可能受 outlier 影响 | 个别角点偏 1~2cm | 用 medoid 替代 mean 解决 |

---

## 11. 实现 checklist

填代码时按这个清单走：

- [ ] `segment_intersection()` + 单元测试
- [ ] `gather_candidates()` + 测试方形房间
- [ ] `merge_candidates()` + 测试 BIM 画歪
- [ ] `compute_incident_angles()` + 测试 T 形
- [ ] `classify_corner_type()` + 测试孤立墙
- [ ] `to_csr()` + 测试 CSR 一致性
- [ ] `build_c_map()` 串起来
- [ ] `main()` + CLI 验证：`python -m bim_offline.build_corners`
- [ ] `output/C_map.npz` 能被 `io_utils.load_c_map()` 读回
- [ ] 跑出来的 corner 数量肉眼检查合理（看 viz_maps 后续出图）

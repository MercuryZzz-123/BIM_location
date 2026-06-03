# 验收指标

每个阶段必须达成所有指标才能进入下一阶段。**指标量化、可复现**。

---

## M1 — 离线 BIM 地图

### M1.1 `M_sem` 语义点云

| 指标 | 标准 | 验证方法 |
|---|---|---|
| 总点数 | ≥ 200k | `data["xyz"].shape[0]` |
| 字段完整 | xyz / normals / label / stability_id / element_index | `io_utils.load_m_sem()` 不报错 |
| Label 覆盖 | 至少包含 wall / floor / column / door | `np.unique(data["label"])` |
| Normals 单位 | `‖n‖ ≈ 1.0`，误差 < 1e-3 | `np.linalg.norm(normals, axis=1)` |
| Normals 朝向 | 朝向室内 | 抽样几面墙可视化检查 |
| z 范围 | 落在 storey z_range 内（F2：约 -0.2 ~ 3.95） | `xyz[:,2].min/max()` |
| xy 范围 | 与 G_occ origin + shape 匹配 | overlay 检查 |

**当前状态（2026-05-13）**：legacy npz 已通过冒烟测试，266253 点，label = `wall/floor/column/door`（无 ceiling，原因待查）。

---

### M1.2 `G_occ` 占据栅格

| 指标 | 标准 | 验证方法 |
|---|---|---|
| Shape | [351, 451] uint8 | `g_occ.grid.shape` |
| Resolution | 0.1 m / cell | `g_occ.resolution` |
| Origin | [-14.995, -17.644] | `g_occ.origin` |
| Occupied 比例 | 5% ~ 30%（典型室内） | `(grid == 1).mean()` |
| Unknown 比例 | < 50% | `(grid == 255).mean()` |
| 连通性 | 自由空间应有 1 个主连通域（房间通过门连通） | `scipy.ndimage.label` |

**当前状态**：已完成，符合所有指标。

---

### M1.3 `L_map` 2D 墙线 ★ 待实现

| 指标 | 标准 | 验证方法 |
|---|---|---|
| 线段总数 | 接近 IFCWALL + IFCWALLSTANDARDCASE 数量（±10%） | 与 IFC 统计对比 |
| 最短长度 | ≥ `extraction.yaml::l_map.min_wall_length_m`（0.2m） | `length.min()` |
| 平均长度 | 1m ~ 10m（室内典型） | `length.mean()` |
| 端点在 G_occ occupied 上 | > 90% 端点距最近 occupied cell < 0.2m | `G_dist` 查询 |
| 墙厚分布合理 | 大部分 ∈ [0.1, 0.3]m | `thickness` 直方图 |
| 角度分布 | 多数集中在水平 / 垂直（实验室结构化） | `wall_angle` 直方图 |
| 可视化检查 | overlay 到 G_occ 上肉眼无明显错位 / 缺失 | `viz_maps.plot_l_map_over_g_occ` |

**通过判据**：以上指标全部满足，且 viz 图肉眼可接受。

---

### M1.4 `C_map` 角点

| 指标 | 标准 | 验证方法 |
|---|---|---|
| 角点总数 | 每个房间 ≥ 3 个 | 用 R_map polygon 划分后计数 |
| 去重正确 | `eps=0.05m` 内无重复 | `cKDTree.query_pairs` 检查 |
| corner_type 分布 | 正常房间应有 endpoint / corner(2) / T 三类 | `np.bincount(corner_type)` |
| CSR 一致性 | `incident_walls_offsets[-1] == len(incident_walls)` | assert |
| 角度合理 | 每个 corner 的 incident_angles 差值 ≈ π / π/2 等 | 抽查 |

---

### M1.5 `D_map` 三角描述子

| 指标 | 标准 | 验证方法 |
|---|---|---|
| 三元组总数 T | 用 knn=8 时 ≈ M × 28；全枚举时 = C(M,3) | `triplet.shape[0]` |
| **唯一哈希比例** | `unique_hash / total ≥ 0.7` | 倒排表 `len(hash_to_triplets) / T` |
| 平均碰撞数 | < 5 | `mean(len(v) for v in inv_index.values())` |
| 边长范围 | 全部在 [min_perim, max_perim] 内 | 配置中的过滤生效 |
| 哈希查询时间 | 单次 < 0.1ms | `timeit` 抽样 |

**关键**：唯一哈希比例 < 0.7 时，调小 `bin_size_m` 或在 hash 中加入 wall_angles。

---

### M1.6 `G_dist` 距离场

| 指标 | 标准 | 验证方法 |
|---|---|---|
| Shape | 与 G_occ 一致 | assert |
| occupied cell 处值 = 0 | `dist_m[grid == 1].max() < 1e-6` | assert |
| 最大值合理 | 约等于最大房间内切圆半径（实验室估计 < 10m） | `dist_m.max()` |
| 单位正确 | 房间中心实测距离 ≈ dist_m 显示值 | 抽 2~3 个 cell 用直尺量 |

---

### M1 整体验收

| 指标 | 标准 |
|---|---|
| `viz_maps.py` 一图叠 M_sem + G_occ + L_map + C_map | 肉眼无明显错位 |
| `report.txt` 自动生成的统计表 | 所有上面指标的实际值打印出来 |
| 所有产物可被 `io_utils.load_*()` 读回 | 不报错 |

---

## M2 — 全局初始化 (Pose Hough)

### M2.1 特征提取

| 指标 | 标准 |
|---|---|
| 单帧 (LiDAR 10Hz) corner 数 | ≥ 5 |
| 单帧处理时间 | < 50ms |
| 角点与真实墙角对齐 | < 0.1m 误差（rosbag 中静止帧验证） |

### M2.2 Hough 投票

| 指标 | 标准 |
|---|---|
| top-K 候选包含 GT | **top-10 包含正确位姿 ≥ 90%**（Δxy<0.5m, Δyaw<5°） |
| 投票总耗时 | < 200ms |
| K 设置 | 默认 K=10，可调 |

### M2.3 Verification

| 指标 | 标准 |
|---|---|
| 最高分候选为 GT 比例 | ≥ 85% |
| 拒绝错误候选 | 当 GT 不在 top-K 时，verifier 应返回"无置信解"而非随便选一个 |
| 评分耗时 | < 100ms |

### M2 整体验收

| 指标 | 标准 |
|---|---|
| 端到端初始化时间 | ≤ 2s |
| 静止启动 10 次成功率 | ≥ 9/10 |
| 走廊 / 房间 / 门口三种环境分别通过 | — |

---

## M3 — 连续跟踪 (Semantic ICP)

### M3.1 单帧 ICP

| 指标 | 标准 |
|---|---|
| inlier_ratio | > 0.4（实验室典型环境） |
| floor 点权重 | 只贡献 z / roll / pitch（xy/yaw 雅可比 = 0） |
| wall 点权重 | 贡献 xy / yaw |
| 单帧 ICP 耗时 | < 50ms |
| 收敛迭代数 | ≤ 10（10Hz 输入下） |

### M3.2 失锁与重定位

| 指标 | 标准 |
|---|---|
| 失锁触发 | inlier_ratio 连续 3 帧 < 0.2 |
| 失锁后回到 INIT | 自动切换，无需人工 |
| 重新锁定时间 | ≤ 3s |

### M3.3 长程轨迹

| 指标 | 标准 |
|---|---|
| **ATE RMSE** | **< 0.2m** |
| ATE max | < 0.5m |
| 跟踪丢失次数 | 1 段 rosbag 内 ≤ 1 次 |
| 端到端延迟 | LiDAR 帧到 /bim/pose < 100ms |

---

## 系统级验收

| 指标 | 标准 |
|---|---|
| CPU 占用 | tracking 节点 < 1 核 |
| 内存占用 | < 500MB（M_sem + D_map 全加载） |
| 重启稳定性 | 节点 kill -9 后 launch 重启正常 |
| 5 起点 × 3 轨迹 | 全部通过 |
| 与师兄重定位对比 | ATE 差值 < 0.3m（同段 rosbag） |

---

## 验收流程

每个阶段：

```
1. 跑实现脚本 → 产物落盘
2. 跑 viz / report 脚本 → 数字 + 图
3. 对照本文档逐项打勾
4. 不通过 → 调参 / 修代码 → 回 1
5. 全通过 → 进入下一阶段，更新项目记忆
```

**不要跳过验收**。M1 不达标进 M2 会导致 M2 调参时分不清是算法问题还是数据问题。

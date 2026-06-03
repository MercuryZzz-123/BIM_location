# X 方案:D_map bin 加粗 + hough hash 邻域查询(D_map v2 部分实施)

**日期**:2026-05-14
**目的**:解决 209 init2 实测中 `bin_size=0.02m` 与 scan 角点 ~10-15cm 抖动量级不匹配导致 `hash_hits=0` 的根因
**关系**:执行 memory `dmap-v2-deferred` 中"hash 升级"的**部分内容**(只动 bin 粗化 + 邻域查询;暂不加角度/法向量进 hash)

---

## 1. 根因复盘(给 agent 看)

init2 + D_map v1.1 实测:

| 三角形 | sides (m) | bins | hash 命中? |
|---|---|---|---|
| scan t[1] | (0.14, **1.82**, **1.83**) | (7, **91**, **91**) | ❌ |
| D_map t[7] | (0.14, **1.64**, **1.75**) | (7, **82**, **88**) | ❌ |

scan / D_map 拓扑相似,但 bin 偏 3-9 个(实际差 6-18cm)。**scan 角点本身就是 Hough 交点,抖动量级 5-15cm,在 0.02m bin 下永远偏 3-10 个 bin → 精确 hash 永不命中**。

**v1.1 修了 perim 窗口问题(scan 三角形进窗口了),但量化精度问题它修不了。本方案修这一项。**

---

## 2. 设计

### 2.1 改 bin_size 0.02 → 0.10

- 新 bin = 10cm,覆盖 scan 抖动量级
- 但单纯改大 → hash 碰撞爆炸(1886 triplet 挤进 ~30-100 bin)→ 加邻域查询配合

### 2.2 加 hough 端 ±1 bin 邻域查询

- scan triangle 算出 `(bin_s1, bin_s2, bin_s3)` 后,**不**只查这一个 hash
- 查 (bin_s1±1, bin_s2±1, bin_s3±1) 的 **3×3×3=27 个邻居** hash
- 把 27 个 bin 拿到的所有候选 triplet 全送进 Umeyama+三重剪枝(后者会自动剔除假匹配)
- Hough 投票 + NMS 自然把虚警吸收

### 2.3 不动的部分

- ❌ 不加角度 / 法向量进 hash(那是 D_map v2 完整版,留待后续)
- ❌ 不改 hash 函数本体(仍 `side_lengths_only_v1`,只是 bin_size 数字变)
- ❌ 不改 Umeyama / 三重剪枝 / Hough 投票 / NMS 任何算法
- ❌ 不动 C_map / L_map / R_map / G_occ / G_dist

---

## 3. 改动清单

### 3.1 主 session(我做,**不让 agent 做**)

| 项 | 内容 |
|---|---|
| 1 | 备份当前 v1.1 D_map → `D_map.v1_1_bin002.npz.bak` |
| 2 | `bim_offline/configs/extraction.yaml`:`d_map.bin_size_m: 0.02 → 0.10` |
| 3 | `cd ~/bim_ws/bim_offline && python3 -m bim_offline.build_descriptors` |
| 4 | 核对 D_map_index.json `bin_size_m: 0.10`,记录新 triplets / hash_bins / unique_hash_ratio / avg_collision |
| 5 | 更新 memory `m1-acceptance-baseline.md`:加 v1.2 行 |
| 6 | 更新 memory `dmap-v2-deferred.md`:标记部分实施 |

### 3.2 agent(session 2,本派遣)

| 项 | 内容 |
|---|---|
| 1 | `src/bim_bringup/config/pose_hough.yaml`:`hash.bin_size_m: 0.02 → 0.10`,新增 `hash.neighbor_radius: 1` |
| 2 | 启动 assert 同步对 bin_size 用新值 |
| 3 | 实现 27-邻居查询:加一个 `query_hash_neighborhood(bin_s1, bin_s2, bin_s3, radius)` 函数 |
| 4 | 主流程把单点查询替换为邻域查询,后续 pipeline 不动 |
| 5 | 保留(或重新加)[DIAG] 日志,新增一行 `[DIAG] neighbor lookup: scan_hash=... matched_bins=N matched_triplets=M`,主 session 用于复核 |
| 6 | 重跑 init2,贴 candidates 数 + TOP-1 |

### 3.3 spec 同步(agent 顺手)

| 文件 | 改动 |
|---|---|
| `docs/m2_pose_hough.md` §4.2 | 加一节"hash 邻域查询":bin_size=0.10m,±1 邻居共 27 个 hash 查询,Umeyama 剪枝吸收虚警 |
| `docs/ARCHITECTURE.md §11.1` | 加一行:"D_map v2 部分实施(2026-05-14):bin_size 0.02→0.10 + hough 端 ±1 邻域;角度/法向量 hash 仍 TODO" |

---

## 4. 验收

| 项 | 通过标准 |
|---|---|
| D_map 新数 | **实测**:triplets 1886(不变),hash_bins 461(v1.1=666 → v1.2=461),unique_hash_ratio=0.244,avg_collision=4.09 |
| 启动 assert | yaml.bin_size=0.10 必须等于 D_map_index.json["bin_size_m"]=0.10 |
| neighbor lookup 日志 | 每个 scan triangle 报 matched_triplets,期望 ≥ 5 |
| candidates 数 | 1 ≤ K ≤ 10(NMS + 弱筛后) |
| TOP-1 console | 输出格式同 §偏离 1,主 session 拿数字 |
| 位置合理性 | TOP-1 (x, y) 落 R_map id=4 polygon 内 |
| 目测距 | < 1.5m(无 verifier,放宽) |

**candidates 数 0 / >> 10 怎么办**:
- 仍 0 → 邻域不够,radius=2 试一次;还不行 → 走 Z 人工 init pose
- >> 10(几十到几百)→ 碰撞太多,这是 D_map v2 完整版要解的(加角度 hash),本任务范围内不修,先报数

---

## 5. agent 派遣 prompt(主 session 完成 §3.1 后给 session 2)

````
主 session 已完成 D_map v1.2 重建 (bin_size 0.02→0.10)。新产物在
/home/zyj/bim_ws/bim_offline/output/D_map.npz + D_map_index.json。
旧 v1.1 备份在 D_map.v1_1_bin002.npz.bak。

实测新数据:
  - triplets: 1886 (不变, 与 v1.1 同)
  - hash_bins: 461 (v1.1 是 666, 降了)
  - unique_hash_ratio: 0.244
  - avg_collision: 4.09

【你的任务】

实现 hough 端 hash 邻域查询 (±1 bin = 27 个邻居), 配合新 bin_size。
保留之前的诊断日志, 新增邻域匹配统计。

【硬性约束】

1. 不要改 D_map.npz / D_map_index.json (主 session 已生成)
2. 不要改 bim_offline 任何 Python 代码
3. 不要改 hash 函数本体 (仍 side_lengths_only_v1, 只是 bin_size 数字变)
4. 不要改 Umeyama / 三重剪枝 / Hough 投票 / NMS / NMS-bin 任何算法行
5. 改动只限 src/bim_pose_hough/ + src/bim_bringup/config/pose_hough.yaml
6. spec 同步只改 docs/m2_pose_hough.md §4.2 + docs/ARCHITECTURE.md §11.1
7. colcon build stderr 必须 0 warning
8. 不要 commit
9. 不要派下游 agent

【必读上下文(已被主 session 校验)】

1. /home/zyj/.claude/projects/-home-zyj-bim-ws/memory/MEMORY.md
   重点:m2-pose-hough / dmap-v2-deferred / m1-acceptance-baseline
2. docs/phase4_v2_hash_neighbor_dispatch.md  —— 本任务完整说明(你正在被它派出来)
3. docs/m2_pose_hough.md §4.2                —— hash 查询原始 spec
4. docs/ARCHITECTURE.md §11.1                —— D_map 已知风险条目

【步骤 A】yaml 改动

src/bim_bringup/config/pose_hough.yaml:
  hash:
    bin_size_m: 0.02 → 0.10       # 与 D_map v1.2 对齐
    strategy: "side_lengths_only_v1"  # 不变
    neighbor_radius: 1            # 【新增字段】±1 bin 邻域查询 (3×3×3=27 个 hash)

注释说明 neighbor_radius:
  # ±N bin 邻域查询. 0 = 单点精确查 (旧行为). 1 = 3³=27 邻居.
  # 与 bin_size_m 配合吸收 scan 角点 ~10cm 抖动.

【步骤 B】启动 assert 不变

yaml.bin_size_m 仍要等于 D_map_index.json["bin_size_m"] (现在都是 0.10),
yaml.strategy 仍要等于 "side_lengths_only_v1"。
neighbor_radius 是 hough 端独有字段, 不进 assert (D_map 不感知)。

【步骤 C】邻域查询实现

加一个独立函数 (建议位置: pose_hough_node.cpp 主算法循环里, 或抽出工具函数):

  std::vector<int> query_triplets_with_neighbors(
      uint32_t bin_s1, uint32_t bin_s2, uint32_t bin_s3,
      uint32_t radius,
      const std::unordered_map<uint64_t, std::vector<int>>& hash_to_triplets) {
    std::vector<int> out;
    out.reserve(64);
    for (int d1 = -(int)radius; d1 <= (int)radius; ++d1)
      for (int d2 = -(int)radius; d2 <= (int)radius; ++d2)
        for (int d3 = -(int)radius; d3 <= (int)radius; ++d3) {
          int64_t nb1 = (int64_t)bin_s1 + d1;
          int64_t nb2 = (int64_t)bin_s2 + d2;
          int64_t nb3 = (int64_t)bin_s3 + d3;
          if (nb1 < 0 || nb2 < 0 || nb3 < 0) continue;
          uint64_t key = make_hash((uint32_t)nb1, (uint32_t)nb2, (uint32_t)nb3);
          auto it = hash_to_triplets.find(key);
          if (it != hash_to_triplets.end()) {
            out.insert(out.end(), it->second.begin(), it->second.end());
          }
        }
    // 去重 (同一 triplet 不该被多个 neighbor bin 同时引用, 但保险起见)
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
  }

注意: 排序后 sides 是 (s1, s2, s3) ascending, 邻居展开时要保留这个语义。
如果某邻居展开后 nb1 > nb2 或 nb2 > nb3 (排序破坏), 仍然查 hash —— 因为 hash 函数
对排序后的输入定义, 而 D_map 端 hash 也是排序后的, 所以这种"非法 ordering"邻居
只是查不到东西, 不会出脏数据。无需额外过滤。

【步骤 D】调用点替换

原代码 (大概在 hough_query 函数里):
  uint64_t scan_hash = make_hash(bin_s1, bin_s2, bin_s3);
  auto it = hash_to_triplets.find(scan_hash);
  if (it == hash_to_triplets.end()) continue;
  for (int triplet_id : it->second) { ... Umeyama ... }

替换为:
  auto candidate_triplets = query_triplets_with_neighbors(
      bin_s1, bin_s2, bin_s3, params_.neighbor_radius, hash_to_triplets);
  for (int triplet_id : candidate_triplets) { ... Umeyama ... }   // pipeline 不动

【步骤 E】[DIAG] 日志

保留之前加的 [DIAG] D_map sample / scan triangle / scan summary 日志。
新增每个 scan triangle 一行:
  [DIAG] neighbor lookup: scan_bins=(b1, b2, b3) radius=1 matched_bins=N
         matched_triplets=M
其中:
  matched_bins = 27 个邻居 hash 里 hash_to_triplets.find != end 的数量
  matched_triplets = query_triplets_with_neighbors 返回的去重后 triplet 数

scan summary 那行也扩展一下:
  [DIAG] scan summary: total=K in_perim_window=N hash_hits_strict=A
         hash_hits_neighbor=B avg_matched_triplets=X.X

  hash_hits_strict = 不展开邻居时命中的 scan triangle 数 (旧 0)
  hash_hits_neighbor = 邻域展开后命中的 scan triangle 数

【步骤 F】spec 同步

docs/m2_pose_hough.md §4.2 末尾加一小节 (拷贝下面整段):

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

docs/ARCHITECTURE.md §11.1 末尾加一行:
  - 2026-05-14: D_map v2 部分实施 (bin_size 0.02→0.10 + hough 端 ±1 邻域),
    剩余角度/法向量 hash 仍 TODO

【步骤 G】构建 + 烟测

cd ~/bim_ws
colcon build --packages-select bim_pose_hough
source install/setup.bash
stderr 必须 0 warning。

4 终端烟测同上次:
  A: ros2 launch bim_scan_features scan_features.launch.py
  B: ros2 launch bim_pose_hough pose_hough.launch.py
  C: ros2 bag play <INIT2_PATH> --clock     # 主 session 后续会给路径; 你也可以
                                              用上次跑成功的同一 bag (路径在 chat 历史里)
  D: ros2 service call /bim/scan_features/control bim_msgs/srv/ScanFeaturesControl "{action: 1}"

【完成验收 (你要做的)】

把这些贴回 chat:
1. colcon build 完整 stderr (0 warning 0 error)
2. ros2 launch bim_pose_hough 启动日志 (含新 D_map v1.2 加载: bin=0.10,
   triplets=1886 (不变), hash_bins=新数 (预计 30-150), 启动 assert pass)
3. [DIAG] D_map perim stats 一行 (应不变, 与 v1.1 一致)
4. [DIAG] scan summary 一行 (新格式, 含 hash_hits_strict / hash_hits_neighbor /
   avg_matched_triplets)
5. [DIAG] scan triangle 前 5 个 (k=0..4) 详细行 + 对应 5 个 neighbor lookup 日志
6. hough query 主输出行 (含 valid_candidates / hough_bins / published_candidates)
7. 如有 candidates: TOP-1 INFO 完整一行 + ros2 topic echo /bim/init_candidates --once

【不要做的事】

- 不要 commit
- 不要派下游 agent
- 不要改 D_map 任何文件
- 不要改 bim_offline 任何 Python
- 不要改 Umeyama / Hough 投票 / NMS 算法
- 不要新增 hash strategy (本任务仍用 side_lengths_only_v1)
- 不要尝试 angle 加进 hash (那是 D_map v2 完整版, 主 session 后续单立任务)
- candidates 数即使 100+ 也不要自行收紧 (报数即可, 主 session 来判)

【反馈节奏】

- spec 不明确 / 编译报错 → chat 问
- 跑出 candidates > 0 → 贴 TOP-1, 主 session 判
- 跑出 candidates = 0 → 不要 radius=2 自尝, 报告主 session, 我会指挥下一步
````

---

## 6. 主 session 做完 §3.1 后给 agent 的"启动一句话"

新一轮派遣不要重头发完整 prompt,session 2 已有上下文。给一句:

```
主 session 已重建 D_map v1.2 (bin_size=0.10m), triplets=1886 不变,
hash_bins=<新数>。现在请按 docs/phase4_v2_hash_neighbor_dispatch.md §5
执行,做完贴日志。
```

---

## 7. 当前任务状态

| Task # | 状态 | 内容 |
|---|---|---|
| #8 | 进展中(等 X 启动) | 派 agent 实现 Phase 4 |
| #9 | 已完成 | D_map v1.1 重建 |
| 新 #10 | pending | D_map v1.2 重建 + hough hash 邻域(本派遣) |
| 新 #11 | pending(blockedBy #10) | spec 同步 m2_pose_hough.md + ARCHITECTURE.md |

---

## 8. 如果 X 仍 0 candidates(兜底)

不要再加 radius=2 / 改 hash strategy。直接转 Z(人工 init pose),理由:
- radius=1 都不命中 = scan 角点本身错(屏风假角占多数),邻域大也救不了
- D_map v2 完整版(加角度/法向量)需要重新设计 hash 结构,~2-4h 工作量,不在本任务范围
- M3 阶段 2 验收**绝不能再被 hough 卡**,Z 是兜底退路

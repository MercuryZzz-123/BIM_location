# M2 Phase 3 当前状态 + 新 session 接手指南

**写这个文档的目的**:Phase 3 (bim_scan_features) 在多轮调试中,上下文过长。新 Claude session 读这一篇 + memory + spec 即可接续,不要重新探索。

**最后一次更新**:2026-05-14
**当前阶段**:Phase 3 第 4 轮 fix-up 已发送给 agent,等回报。

---

## 1. 你需要先看的文件

| 顺序 | 文件 | 为什么 |
|---|---|---|
| 1 | `/home/zyj/.claude/projects/-home-zyj-bim-ws/memory/MEMORY.md` + 各 entry | 总图、阶段进度、决策史 |
| 2 | `docs/m2_phase_3to7_handoff.md` | Phase 3-7 派遣 prompt + 验收(总纲) |
| 3 | `docs/m2_scan_features.md` | Phase 3 的 spec(已被多轮 fix-up 改过) |
| 4 | 本文档(`docs/m2_phase3_status.md`) | Phase 3 当前迭代细节 |

**不要**:
- 不要重新探索整个仓库(commits 已成型,git log 看得到)
- 不要重新派 Phase 3 agent(它还活着,在那个 session 里等指令)
- 不要重写 spec(已经稳定,只剩参数微调)

---

## 2. 进度速览

| 阶段 | 状态 | commit |
|---|---|---|
| Phase R `raycast_sim` | ✅ | `48fa2ed` |
| Phase 1 `bim_msgs` | ✅ | `02bf5ad` |
| Phase 2 `bim_map_server` | ✅(1 轮 fix-up) | `ea2373b` |
| Phase 3 `bim_scan_features` | 🔄 **第 4 轮 fix-up 进行中** | — |
| Phase 4-7 | 排队 | — |

---

## 3. Phase 3 迭代历史(简版)

| 轮 | 触发问题 | spec 修订 | 结果 |
|---|---|---|---|
| 1 | agent 卡在规格冲突 | §4.2 ② 加近场裁剪 `max_range_m=12.0`;§4.2 ⑧ 写明 scan 侧仅 intersection | 跑通,数字 num_lines=37 / num_corners=14 |
| 2 | num_lines=37 超界 | (诊断) corner_xy 14 个中 12 个挤在 0.3m 范围,3 distinct 角点 | 仅诊断,无 spec 改 |
| 3 | distinct corner=3 不够 Phase 4 | §4.2 ⑦ + §5 yaml:`merge_angle_deg 5→10`、`merge_dist_m 0.10→0.30`、`corner_merge_eps_m 0.05→0.20` | num_lines=30 / corners=4 / distinct=4。**仍不够** |
| 4 | distinct 仍 < 5;诊断 PNG 显示远墙在 raster 阶段就被过滤 | §4.2 ④ + §5 yaml:`min_points_per_cell 3→1`(理由:raycast 静态模式密度低,3 把远墙过滤光) | **等 agent 回报** |

**关键洞察**(每一轮都要复述给自己):
- raycast_sim 静态 20 帧 = 同一角度 + 噪声 20 次,不像真实 LiDAR 有 motion 加密度
- Spec 原默认是按真实 LiDAR 调的;raycast 场景下要放宽 raster / merge 阈值
- 真实 rosbag 到位后大概率要调回去

---

## 4. 第 4 轮 fix-up prompt(已发给 agent,等回应)

```
Phase 3 第四轮:诊断图揭示根因在 raster 步骤,不是 Hough/merge。
spec docs/m2_scan_features.md §4.2 ④ 和 §5 yaml 已更新:

  raster:
    min_points_per_cell: 1     # 原 3

请同步 src/bim_bringup/config/scan_features.yaml,重新跑验收,粘回:
1. window_quality 全字段
2. corner_xy 列表
3. 上次那 4 张 debug PNG(用相同输出路径覆盖)
   - /tmp/scan_features_I_scan.png
   - /tmp/scan_features_I_clean.png
   - /tmp/scan_features_raw_hough.png
   - /tmp/scan_features_merged_lines.png

【数值预期】
- I_scan_px 应显著增加(原 2107 → 期望 5000+)
- num_lines 应在 [10, 35]
- num_corners 应在 [6, 20]
- distinct corner(0.5m eps 聚类后)≥ 6
```

---

## 5. agent 回来后你要做的判定(决策树)

### Path α — **distinct corner ≥ 6**
✅ Phase 3 通过。下一步:
1. 跑独立复核(看 PNG + console 输出合理)
2. 提交 Phase 3:
   ```bash
   git add src/bim_scan_features src/bim_bringup/config/scan_features.yaml docs/m2_scan_features.md
   git commit -m "feat(bim_scan_features): scan→2D wall+corner extraction (Phase 3)"
   ```
3. 更新 memory `m2-agent-roadmap.md` 进度表(Phase 3 ✅,Phase 4 待派)
4. 告诉用户可以派 Phase 4(prompt 在 `docs/m2_phase_3to7_handoff.md §4`)

### Path β — **distinct corner ∈ [4, 5]**
🤔 边界值。看 PNG:
- 如果 I_clean 显示墙体连续了,只是某些位置 line_merge 误合并 → 接受现状进 Phase 4(triangle hash 用 4-5 角点能勉强跑)
- 如果 I_clean 还是稀疏 → 走 Path γ

### Path γ — **distinct corner < 4**
❌ raster 改成 1 也救不了。这说明 raycast_sim 静态模式根本产生不出足够密度。
**回到主用户讨论**,选项:
1. 给 raycast_sim 加 motion jitter(spec mode B,但 spec §10 写过"不在本仿真器范围"),工作量半天
2. 真实 rosbag 到位才能继续 Phase 3 验收
3. 暂时接受现状,带 4 角点跑 Phase 4,但 expect Phase 4 也炸

**不要自己决定走哪条**,这是用户的优先级判断。

---

## 6. 你 NOT 应该做的事

- ❌ **不要自己再加 spec 参数微调**。当前 spec 已经被改了 4 次,继续改会失控。如果第 4 轮还不行,问题在 raycast_sim,不在 scan_features 参数
- ❌ **不要派 Phase 4 / 任何后续 agent**。M2 主线还卡在 Phase 3
- ❌ **不要开 M3 设计讨论**。之前主 session 提过可以并行,但已搁置等 Phase 3 出结果
- ❌ **不要 commit 当前 spec 改动**。Spec 改动应该和 Phase 3 实现一起 commit(避免出现"spec 变了但 Phase 3 没好"的中间态)

---

## 7. 当前未 commit 文件

```
M docs/m2_scan_features.md      # 4 轮 spec 修订累积
?? docs/m2_phase3_status.md      # 本文件
?? src/bim_scan_features/        # Phase 3 agent 代码(还在迭代)
?? src/bim_bringup/config/scan_features.yaml  # 同上
```

加上 M1 残留(`bim_offline/*`, `INTERFACES.md`, `README.md` 等),那些不归你管。

---

## 8. 关键参考数据(避免你重新查)

- **209 房间真值**:R_map `id=4`,centroid `(21.45, 12.05)`,121 m²
- **测试 pose**:`(22.325, 6.691, 1.732 rad)` — 在 r1 内,贴 r4 polygon 南边
- **测试 rosbag**:`tools_eval/raycast_sim/output/209_door_static.bag/`,50 帧 / 23770 pts/frame
- **完整链路 build**:`rm -rf build install log && colcon build --packages-select bim_msgs bim_map_server bim_bringup bim_scan_features`
- **触发 service**:`ros2 service call /bim/scan_features/control bim_msgs/srv/ScanFeaturesControl "{action: 1}"`

---

## 9. 如果出现意外情况

| 情况 | 处理 |
|---|---|
| agent session 关了 | 用 `docs/m2_phase_3to7_handoff.md §3` 的完整 prompt + 本文 §3 的"迭代历史"作为 context,重新开 session 派遣;在 prompt 开头加上"当前 spec 已经迭代 4 轮,直接读 docs/m2_scan_features.md" |
| agent 自己改了 spec 之外的算法逻辑 | 让它回退,不要妥协(M2 经验:规格漂移会塌方) |
| agent 跑 colcon build 报新 error | 把 stderr 完整给主用户看,先别自己改 |
| 用户问"M3 能开始吗" | **不要现在开**,Phase 3 没出结果前先专注 |

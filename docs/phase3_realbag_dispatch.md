# Phase 3 真实 bag 验证 + LiDAR pitch patch — agent 派遣文档

**日期**:2026-05-14
**目的**:用真实 209 静止 bag 验证 bim_scan_features(Phase 3),并 patch LiDAR pitch=29.45° 倾斜带来的几何修正
**前置状态**:Phase 3 在 raycast 仿真上跑通(distinct corner=7);真实 bag 已录制完成

---

## 1. 背景

| 项 | 状态 |
|---|---|
| Phase 3 代码 | 已实现,raycast 仿真验收 distinct corner=7(勉强通过) |
| 真实 bag | 已录,路径 `/home/zyj/bim_ws/rosbag/livox_20260514_144825/`,Duration 28s |
| 房间环境 | 209 房间,东半被屏风围出封闭场景占 ~50%,小车在屏风外西半区域(参考用户给的房间示意图) |
| LiDAR 安装 | 不是水平,**pitch = 29.45°(0.5139946 rad)** —— 现 Phase 3 spec 假设水平,**必须 patch** |
| yaml 当前状态 | 四轮 fix-up 后的 "raycast profile" —— `min_points_per_cell=1` / `merge_angle_deg=10` / `merge_dist_m=0.30` / `corner_merge_eps_m=0.20` |

---

## 2. 路径校验

| 引用 | 实际路径 | 状态 |
|---|---|---|
| bag | `/home/zyj/bim_ws/rosbag/livox_20260514_144825/` | ✅ Duration 28s, lidar 272 msgs, tf_static count=2 |
| Phase 3 实现 | `src/bim_scan_features/` | ✅ |
| Phase 3 yaml | `src/bim_bringup/config/scan_features.yaml` | ✅ |
| Phase 3 spec | `docs/m2_scan_features.md` | ✅ |
| Phase 3 状态文档 | `docs/m2_phase3_status.md` | ✅ |
| msg 契约 | `src/bim_msgs/msg/ScanFeatures2D.msg` | ✅ |
| 决策树 | `docs/m2_phase3_status.md` §5 (Path α/β/γ) | ✅ |

---

## 3. LiDAR 外参(已确认)

bag 的 `/tf_static`(从 `ros2 topic echo --once` 实测):

```yaml
frame_id: base_link
child_frame_id: livox_frame
translation:
  x: 0.12057
  y: 0.02329
  z: 0.30881
rotation:           # quaternion
  x: 0.0
  y: 0.25417761812041345
  z: 0.0
  w: 0.9671575561647819
# 等价 RPY: roll=0, pitch=0.5139946 rad ≈ 29.45°, yaw=0
```

**含义**:LiDAR 在 base_link 之前 12cm、左 2.3cm、上 31cm,绕 Y 轴(pitch)向某方向倾 29.45°。

---

## 4. yaml 必须的改动(切回 spec 默认 "realbag profile")

把 `src/bim_bringup/config/scan_features.yaml` 改回 spec 默认参数:

| 字段 | 当前(raycast profile) | 改为(realbag profile) |
|---|---|---|
| `raster.min_points_per_cell` | 1 | **3** |
| `line_merge.merge_angle_deg` | 10.0 | **5.0** |
| `line_merge.merge_dist_m` | 0.30 | **0.10** |
| `corner.corner_merge_eps_m` | 0.20 | **0.05** |

其余字段保持不变(`max_range_m=12.0`、`voxel_size_m=0.05`、`resolution_2d_m=0.05` 等)。

理由(写进 yaml 注释):真实 Mid-360 在静止时有 motion micro-jitter + 真实角分辨率,密度远高于 raycast 静态仿真,可以走严格 profile。

---

## 5. Phase 3 代码必须的 patch

LiDAR 不是水平安装,**所有几何处理之前必须先把点云变换到 base_link 系**(z 朝上)。

### 5.1 修改位置

`src/bim_scan_features/` 的主处理流水线(具体文件名让 agent 看,大概是 `src/scan_features_node.cpp` 或类似)。

### 5.2 改动逻辑

在现有流水线第 ② 步(高度滤波)**之前**,加一步:

```
P_t (单帧, livox_frame)
   │ ①.5 [NEW] 用 tf2 查 base_link ← livox_frame,把点云变换到 base_link 系
   ▼
P_t_base (单帧, base_link 系)
   │ ② 高度滤波(z ∈ [0.20, 2.50]),现在 z 是 base_link 的 z(等价房间高度)
   │ ③ 体素降采样
   ...(后续不变)
```

### 5.3 具体实现要求

- 启动时订阅 `/tf_static`,缓存 base_link ← livox_frame 的 transform(只查一次,static 永不变)
- 每帧 PointCloud2 来 + cumulative buffer 操作时,先 transform 到 base_link
- 用 `tf2::doTransform` 或 `pcl_ros::transformPointCloud`
- header.frame_id 在变换后改成 `base_link`(下游 xy 投影 / Hough 都基于 base_link 系)
- **输出的 ScanFeatures2D 消息 frame_id 也改成 `base_link`**(原 spec 写的 `livox_frame` 是 bug,一并改)

### 5.4 spec 同步修订

改完代码,顺便在 `docs/m2_scan_features.md` 加两处修订:
- §4.1 总体流程图加 "①.5 transform to base_link"
- §4.2 ② 顶部加一句:"先把点云从 livox_frame 变换到 base_link 系(用 tf_static),后续 z 滤波/xy 投影都在 base_link 系做"
- §3.2 输出契约 `header.frame_id` 从 `livox_frame` 改为 `base_link`

---

## 6. 验收方法

### 6.1 跑测试的流程

```bash
cd ~/bim_ws
rm -rf build install log
colcon build --packages-select bim_msgs bim_map_server bim_bringup bim_scan_features
source install/setup.bash

# 终端 A: 起 bim_scan_features 节点(从 bim_bringup launch)
# (具体 launch 文件让 agent 找,参考 m2_phase3_status.md §8)

# 终端 B: 播 bag,只播前 10s 静止段
ros2 bag play /home/zyj/bim_ws/rosbag/livox_20260514_144825 --start-offset 0.0

# 终端 C: 触发 ScanFeatures
ros2 service call /bim/scan_features/control bim_msgs/srv/ScanFeaturesControl "{action: 1}"

# 终端 D: 收输出
ros2 topic echo /bim/scan_features --once
```

### 6.2 收集的产物

| 产物 | 路径 | 用途 |
|---|---|---|
| `window_quality` 全字段 | console 输出 | 数值验收 |
| `corner_xy` 完整列表 | console 输出 | 看屏风干扰情况 |
| `/tmp/scan_features_I_scan.png` | 文件 | raster 阶段输出 |
| `/tmp/scan_features_I_clean.png` | 文件 | 形态学后 |
| `/tmp/scan_features_raw_hough.png` | 文件 | Hough 原始线段 |
| `/tmp/scan_features_merged_lines.png` | 文件 | 合并后线段 |

### 6.3 验收硬指标

| 指标 | 期望 | 来源 |
|---|---|---|
| `num_lines (L')` | **5-25**(spec 期望 5-15,加屏风干扰放宽上限) | `m2_scan_features.md §3.2` + 屏风调整 |
| `num_corners (M')` | **4-20** | spec §3.2 |
| **`distinct corner`(0.5m eps 聚类)** | **≥ 6** | `m2_phase3_status.md §5` Path α |
| `num_wall_points` | > 50k | spec §3.2 |
| I_clean 肉眼检查 | 209 西/北/南墙连续可见,东半屏风线独立可识别 | spec §8 |

### 6.4 屏风干扰预期(写给 agent 看)

房间东半被屏风围成封闭场景。agent 在分析 corner_xy 时:
- **真墙角点**应该出现在房间西/北/南三面墙的相交位置(参考 BIM L_map.npz 的几何)
- **屏风产生的"假角点"**会聚集在房间东半区域,大致在屏风边界的拐角
- 只要真墙角点 + 屏风角点合计 ≥ 6 个 distinct,Phase 3 通过
- 屏风产生的假角点 Phase 4 时会被 triangle hash 自动剔除(查不到 D_map)— 现在不用做处理

---

## 7. 失败决策树(从 `m2_phase3_status.md §5` 抄)

### Path α — distinct corner ≥ 6
✅ Phase 3 通过。**agent 报告主 session 即可,不要自己 commit**(commit 由主 session 操作,需要更新 memory)。

### Path β — distinct corner ∈ [4, 5]
🤔 边界值。看 PNG:
- 如果 I_clean 显示墙体连续,只是某些位置 line_merge 误合并 → 报告主 session 倾向接受
- 如果 I_clean 还是稀疏 → 走 Path γ

### Path γ — distinct corner < 4
❌ raster / merge 改不动了。报告主 session,**不要自己加新参数 fix-up**。

---

## 8. agent 不要做的事

- ❌ **不要自己 commit**(commit 涉及 memory 更新,主 session 操作)
- ❌ **不要修改 spec 的算法逻辑**,只能加 "transform to base_link" 这一步 + 改 frame_id
- ❌ **不要调 yaml 之外的参数 fix-up**(已经四轮了,继续调会失控)
- ❌ **不要派 Phase 4 / 任何下游 agent**
- ❌ **不要重写 bim_msgs**,frame_id 字段是 std_msgs/Header 的一部分,不用改 msg 文件

---

## 9. 派遣 prompt(直接复制给新 session)

```
你的任务:用真实 209 静止 bag 验证 bim_scan_features (Phase 3),
并 patch LiDAR pitch=29.45° 倾斜带来的几何修正。

===== 必读上下文(顺序读完,所有路径已主 session 校验) =====
1. /home/zyj/.claude/projects/-home-zyj-bim-ws/memory/MEMORY.md
   重点 entry:
   - m2-init-strategy / m2-architecture
   - raycast-sim-spec(知道 209 = room id=4)
2. docs/m2_scan_features.md     —— Phase 3 spec
3. docs/m2_phase3_status.md     —— 当前迭代状态 + 决策树 §5
4. docs/phase3_realbag_dispatch.md  —— 本次任务的完整说明(本文件,你正在被它派出来)
5. src/bim_msgs/msg/ScanFeatures2D.msg  —— 输出契约
6. src/bim_scan_features/        —— 当前实现
7. src/bim_bringup/config/scan_features.yaml  —— 当前 yaml(raycast profile)

===== 已知输入 =====
- bag 路径:/home/zyj/bim_ws/rosbag/livox_20260514_144825/
- bag duration:28s,前 10s 为静止段
- LiDAR 外参(tf_static 实测):
    base_link → livox_frame
    translation: (0.12057, 0.02329, 0.30881)
    rotation:    quat(0, 0.25417761812041345, 0, 0.9671575561647819)
    等价:roll=0, pitch=0.5139946 rad ≈ 29.45°, yaw=0
- 房间环境:209 房间,东半被屏风围成封闭场景占 ~50%,小车在西半屏风外

===== 你要做的事(按序) =====

【A】yaml 切回 spec 默认 realbag profile
src/bim_bringup/config/scan_features.yaml 改这 4 个字段:
  raster.min_points_per_cell:    1   → 3
  line_merge.merge_angle_deg:    10.0 → 5.0
  line_merge.merge_dist_m:       0.30 → 0.10
  corner.corner_merge_eps_m:     0.20 → 0.05
其余字段不动。在 yaml 注释里写明这是 realbag profile,raycast 测试用上轮的值。

【B】给 bim_scan_features 加 pitch patch
在现有处理流水线(高度滤波之前)加一步:
- 启动时订阅 /tf_static,缓存 base_link←livox_frame 的 transform
- 每帧 PointCloud2 累积时,先用 tf2 把点云从 livox_frame 变换到 base_link 系
- 后续 z 滤波 / xy 投影 / Hough 都在 base_link 系做
- 输出 ScanFeatures2D 消息的 header.frame_id 从 "livox_frame" 改成 "base_link"
对应同步修订 docs/m2_scan_features.md:
- §4.1 流程图加 "①.5 transform to base_link"
- §4.2 ② 顶部加一句说明
- §3.2 输出契约 frame_id 改为 base_link

【C】rebuild + 跑
cd ~/bim_ws
rm -rf build install log
colcon build --packages-select bim_msgs bim_map_server bim_bringup bim_scan_features
source install/setup.bash
然后按 m2_phase3_status.md §8 的方式起节点 + 播 bag(只播前 10s 静止段)+ 触发 service。

【D】收集产物并报告
- window_quality 全字段
- corner_xy 完整列表
- 4 张 debug PNG(/tmp/scan_features_*.png)

===== 验收硬指标 =====
- num_lines ∈ [5, 25]
- num_corners ∈ [4, 20]
- distinct corner(0.5m eps 聚类)≥ 6
- num_wall_points > 50k
- I_clean PNG:209 西/北/南墙肉眼可见连续,东半屏风线独立可识别

===== 决策结果(按 m2_phase3_status.md §5)=====
- distinct ≥ 6:Path α(通过),报告主 session,不要自己 commit
- distinct ∈ [4, 5]:Path β(边界),看 PNG 判断,报告主 session
- distinct < 4:Path γ(失败),报告主 session,不要自己加参数 fix-up

===== 不要做的事 =====
- 不要自己 commit(memory 更新涉及主 session)
- 不要修改 spec 的算法逻辑(只能加 transform 这一步)
- 不要调 yaml 之外的参数 fix-up
- 不要派下游 agent
- 不要修改 bim_msgs/msg/ScanFeatures2D.msg(frame_id 是 Header 的字段,不用改 msg)

===== 反馈节奏 =====
- 任何重大不确定(代码改动位置 / 命令报错 / 数值奇怪),先在 chat 里问
- 中途不要静默调参数,失败先报告
```

---

## 10. agent 完成后主 session 的动作

| 情况 | 主 session 做 |
|---|---|
| Path α | 1. 看 PNG 独立复核 2. 询问用户确认 3. commit 4. 更新 memory m2-agent-roadmap |
| Path β | 看 PNG,询问用户走 α 还是 γ |
| Path γ | 和用户讨论:屏风干扰大 / 站位重录 / 参数兜底 |

---

## 11. 当前任务状态

| Task # | 状态 | 内容 |
|---|---|---|
| #2 | 即将进入 in_progress | 真实 rosbag 验证 Phase 3(本派遣任务) |
| #3 | pending | Phase 3 commit + memory 更新(blockedBy #2) |
| #6 | pending(blockedBy #1)| Patch Phase 3 spec 处理 LiDAR pitch(**已被本派遣吸收**,#6 完成即随 #2 完成) |

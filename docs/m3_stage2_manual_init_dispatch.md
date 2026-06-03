# Z 方案:人工 init pose → M3 阶段 2 实测 dispatch

**日期**:2026-05-14
**目的**:绕开 hough(暂未跑通),用人工目测的 init pose 直接走 M3 阶段 2 实测
**给谁用**:session 1(M3 实现 agent),已完成阶段 1 验收

---

## 1. 背景

| 项 | 状态 |
|---|---|
| M3 阶段 1 | ✅ 已通过(Jacobian 字面对齐,ICP 节点内独立,L_map=87 段,网格索引 308 cells/1.25 avg) |
| Phase 4 hough(X 路) | 进行中,可能仍 0 candidates;不要等它 |
| init pose 来源 | **用户从 BIM 平面图人工测量 init2 录制时车的位置** |
| init2 bag | `<INIT2_BAG_PATH>`(主 session 后续填) |
| running2 bag | `<RUNNING2_BAG_PATH>`(主 session 后续填) |

---

## 2. 人工真值(主 session 填入占位)

```
init_x:    <X_METERS>       # map_bim 系下 base_link 的 X 坐标(米)
init_y:    <Y_METERS>       # map_bim 系下 base_link 的 Y 坐标(米)
init_yaw:  <YAW_RADIANS>    # base_link X 轴在 map_bim 系下的角度(弧度,北 = +π/2,东 = 0)
                            # 也可以填度数, agent 自己 deg2rad
```

精度量级:0.5m / 5° 即可,M3 ICP 会自己收敛到精确值。

**判断坐标系约定**:
- map_bim 原点和方向参考 `bim_offline/output/G_occ_meta.json`(`origin` 字段)
- base_link 朝向以**车头方向**为 +X 轴
- 209 房间在地图上的位置参考 `bim_offline/output/viz/R_map_overview.png`
- 主 session 给出真值时会一并验证落点在 R_map id=4 polygon 内

---

## 3. 验收阶段 2 的目标

阶段 1 验收的是"M3 节点能起、L_map 加载对、Jacobian 对、不崩"。
阶段 2 验收的是"用真实 bag,ICP 配准 + TF 发布是否合理"。**没有真值,只能看趋势**:

| 项 | 通过标准 |
|---|---|
| 启动后 5s 内 | 状态机进 TRACKING(因 init_source=yaml,跳过 WAITING_INIT) |
| 第 1 帧 ICP | iter < 10 收敛,`inlier_ratio` > 0.30(首帧豁免,放宽) |
| 静止段(init2 bag)| 连续 50 帧位姿漂移 < 0.10m,yaw 漂移 < 1° |
| 运动段(running2 bag)| ICP `inlier_ratio` 持续 > 0.50,`mean_residual_m` < 0.20m |
| TF 连续性 | `/tf` 间隔 100ms ± 20ms,无 gap > 500ms |
| **RViz 视觉**(主 session 复核)| `map_bim → base_link` 不漂移、不穿墙、点云贴着 L_map |
| 状态机不进 LOST | running2 全程 TRACKING(如果运动正常) |
| **不要求**位置精度 | 没真值,绝不验"距真值 < Xm" |

---

## 4. 烟测脚本(给 agent 用)

```bash
cd ~/bim_ws
source install/setup.bash

# 终端 A:起 M3 节点
ros2 launch bim_localizer localizer.launch.py

# 终端 B:起 static_transform_publisher(LiDAR 外参 pitch=29.45°)
ros2 run tf2_ros static_transform_publisher \
  --x 0.12057 --y 0.02329 --z 0.30881 \
  --roll 0 --pitch 0.5139946 --yaw 0 \
  --frame-id base_link --child-frame-id livox_frame

# 终端 C:播 init2 bag(静止段,验静止漂移)
ros2 bag play <INIT2_BAG_PATH> --clock

# (init2 播完后,Ctrl-C 重起 C 播 running2)
# 终端 C:播 running2 bag(运动段,验跟随)
ros2 bag play <RUNNING2_BAG_PATH> --clock

# 终端 D:监控
ros2 topic echo /bim/localization_status   # 关键指标流
ros2 topic hz /tf                          # 应稳在 ~10Hz
ros2 topic echo /bim/m3_state              # 状态机
```

**RViz 验收**(可选,主 session 复核时用):
```bash
rviz2
# 加 TF, /livox/lidar PointCloud2(frame=livox_frame), L_map markers(frame=map_bim)
# 视觉确认点云贴着墙线
```

---

## 5. 派遣 prompt(主 session 填好占位后给 session 1)

主 session 拿到用户真值后,把下面 `<X> <Y> <YAW> <INIT2_PATH> <RUNNING2_PATH>` 替换成数字,然后复制粘贴:

````
你的任务:M3 阶段 2 实测。绕过 hough,用主 session 给的人工 init pose 直接跑。

【硬性约束】

1. 不要修改算法代码 (Jacobian / ICP / 状态机 / QualityMetric 都不动)
2. 不要修改 bim_msgs / bim_pose_hough / bim_scan_features 任何代码
3. 只允许动 src/bim_bringup/config/localizer.yaml (init.initial_pose 三个数)
4. 不要 commit
5. 不要派下游 agent
6. 任何不确定 (yaml 改不动 / 节点崩 / TF 飘移大) 先 chat 问

【步骤】

[1] 改 src/bim_bringup/config/localizer.yaml:
    init:
      init_source: "yaml"           # 保持 yaml 模式
      initial_pose:
        x: <X>                       # 主 session 给的真值, 米
        y: <Y>                       # 主 session 给的真值, 米
        yaw_rad: <YAW>               # 主 session 给的真值, 弧度
      # initial_pose_topic 保留 (yaml 模式下不订)

[2] 不需要 rebuild (yaml 走 ROS param, 启动时加载)
    source install/setup.bash

[3] 烟测分两段, 各跑一次:

  === 阶段 2a:静止段验证 ===

  4 终端:
    A: ros2 launch bim_localizer localizer.launch.py
    B: ros2 run tf2_ros static_transform_publisher \
         --x 0.12057 --y 0.02329 --z 0.30881 \
         --roll 0 --pitch 0.5139946 --yaw 0 \
         --frame-id base_link --child-frame-id livox_frame
    C: ros2 bag play <INIT2_PATH> --clock
    D: 监控:
       ros2 topic hz /tf
       ros2 topic echo /bim/localization_status   # 跑 30s 看几条

  期望:
    - 节点起 < 5s 内 状态机日志显示 TRACKING (init_source=yaml 跳过 WAITING_INIT)
    - 首帧 ICP 收敛 (iter 5-10), inlier_ratio > 0.30 (首帧豁免)
    - 后续 50 帧:status = SUCCESS, inlier_ratio > 0.50, mean_residual < 0.15m
    - TF 频率 ≈ 10Hz, 间隔无 gap > 500ms
    - 位姿在 5s 窗口内 std < 0.05m / 0.5°(静止 ground truth)

  收集:
    - 节点完整启动日志 (L_map 加载, init_source=yaml, TRACKING 进入)
    - ros2 topic echo /bim/localization_status 前 10 条
    - 50 帧 best_pose.position.x / y / orientation 数据 (列在一起统计 std)
    - 5 张 ros2 topic hz /tf 截屏 (确认 10Hz)
    - 是否进 LOST: 若进, 报告时间戳 + failure_reason

  === 阶段 2b:运动段验证 ===

  Ctrl-C 终端 C, 重起播 running2:
    C: ros2 bag play <RUNNING2_PATH> --clock

  期望:
    - 全程 TRACKING, status 大部分 SUCCESS, 偶尔 AMBIGUOUS 也行
    - inlier_ratio 持续 > 0.40, mean_residual < 0.20m
    - 位姿连续, 不跳变 (单帧位置变化 < 0.30m)
    - TF 频率稳

  收集:
    - 全程 status 流的统计 (SUCCESS/AMBIGUOUS/FAILURE 各占比)
    - inlier_ratio mean / std / min
    - mean_residual_m mean / std / max
    - 最大单帧位置跳变 (Δx² + Δy²)
    - 是否进 LOST: 若进, 报告时间戳 + 当时位姿 + failure_reason
    - 全程时长 vs running2 bag duration (是否中途崩)

【失败兜底 (按优先级 ASK 主 session)】

- 首帧 ICP 不收敛 (iter=10 用满, inlier_ratio < 0.30)
  → 真值偏太多, 主 session 重测; 不要自己改 yaml
- 静止段 50 帧位姿 std > 0.20m
  → ICP 实现可能有 bug, 报告主 session 复核 ICP 代码
- 运动段 inlier_ratio 持续 < 0.30
  → 可能 max_correspondence_m 太严, 报告主 session, 不要自调
- 进 LOST
  → 不要自动 retry, 报告主 session

【不要做的事】

- 不要改 ICP / QualityMetric / 状态机 / 任何算法代码
- 不要改 ROS msg / launch / 其他 yaml
- 不要 commit
- 不要派下游 agent
- 不要尝试 hough 相关 (X 路另有 agent 在跑)
- 不要尝试 LocalizerControl service (v1 未实现)

【回报格式】

跑完后, 把"阶段 2a 收集"和"阶段 2b 收集"两段全部贴回 chat。
不要写结论 ("M3 通过/未通过"), 只贴数据, 主 session 来判。

【参考】

- M3 spec: docs/m3_localizer.md
- M3 实现 dispatch: docs/m3_impl_dispatch.md
- M3 阶段 2 验收: docs/m3_stage2_manual_init_dispatch.md (本派遣)
````

---

## 6. 主 session 后续动作

| 情况 | 主 session 做 |
|---|---|
| 阶段 2a + 2b 都过 | 1. RViz 视觉复核(可选)2. 让用户确认 3. commit 全部 M3 + 三个 yaml + memory 更新 |
| 2a 过, 2b 进 LOST | 看 LOST 时刻 + 当时位姿, 判 ICP / corner_quality / running 速度的问题 |
| 2a std > 0.20m | 让 session 1 输出 ICP iter 详细日志, 看是否 Jacobian 写错 |
| 首帧不收敛 | 用户重测真值; 或主 session 复核 BIM map 是否摆放对 |

---

## 7. X / Z 路并行收尾决策

| X 结果 | Z 结果 | 决策 |
|---|---|---|
| candidates ≥ 1 | 阶段 2 过 | 🎉 拿 X 的 TOP-1 重跑一次 Z 看是否更准;之后 commit X + Z + memory(切回 b 方案:每次开机重跑 hough) |
| candidates 仍 0 | 阶段 2 过 | 接受 a 方案(yaml 固定 init pose),hough/D_map v2 完整版单立任务;commit Z |
| candidates ≥ 1 | 阶段 2 不过 | M3 实现可能有 bug,先修 M3;X 的 hough 是"对的"暂搁 |
| candidates 仍 0 | 阶段 2 不过 | 当前 M2-M3 链路上限,需要更多诊断,可能要朝门重录 bag(Y 路) |

---

## 8. 当前任务状态

| Task # | 状态 | 内容 |
|---|---|---|
| #10 | in_progress | D_map v1.2 + hough hash 邻域(X 路;主 session §3.1 done) |
| #11 | in_progress | 人工 init pose → M3 阶段 2 实测(Z 路;本派遣) |
| #5 | in_progress | 派 agent 实现 M3(M3 阶段 1 已过,阶段 2 由本派遣推进) |

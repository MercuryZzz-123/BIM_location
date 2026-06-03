# M3 设计 agent 派遣文档

**日期**:2026-05-14
**目的**:与 M2 Phase 3 真实 bag 验收并行,派 agent 写 M3 设计 spec
**约束**:仅设计阶段,不写代码、不碰 src/、不 commit

---

## 1. 背景与并行决策

| 项 | 内容 |
|---|---|
| 当前主线 | M2 Phase 3 代码已就位,等真实 rosbag 回归验证 |
| 为何现在并行 M3 | Phase 3 真实 bag 验收只影响**参数**,不影响**接口** → M3 spec 不会被推翻 |
| 设计 agent 工作量 | 估 1~2 小时 → 正好和你录 bag + 主 session 验证窗口重叠 |
| 风险 | agent 中途在算法选型上可能需要主 session 决策(预判:scan-to-map ICP vs 二次 pose_hough) |

---

## 2. 路径校验

派遣 prompt 引用的所有文件已确认存在:

| 引用 | 实际路径 | 状态 |
|---|---|---|
| memory `MEMORY.md` | `~/.claude/projects/-home-zyj-bim-ws/memory/MEMORY.md` | ✅ |
| INTERFACES.md | `bim_ws/INTERFACES.md` | ✅ |
| M2 spec | `bim_ws/docs/m2_scan_features.md` | ✅ |
| M2 后续 roadmap | `bim_ws/docs/m2_phase_3to7_handoff.md` | ✅ |
| msg 包 | `bim_ws/src/bim_msgs/{msg,srv}/` | ✅ |

---

## 3. 关键发现:bim_msgs 已预埋 M3 接口

扫 `src/bim_msgs/` 发现 **3 个 msg 已为 M3 准备好**——agent 必须复用,不能重新设计:

### 3.1 `StateInfo.msg` —— M3 状态机直接用
```
STATE_WAITING_INIT = 10
STATE_TRACKING     = 11
STATE_LOST         = 12
```
M3 状态机三个状态名字已锁,不要发明新枚举。

### 3.2 `LocalizationStatus.msg` —— M2→M3 init 载荷 + M3 对外发布
```
geometry_msgs/PoseWithCovariance best_pose
float32 confidence
uint8  status   (SUCCESS=1 / AMBIGUOUS=2 / FAILURE=3)
string failure_reason
```
M2 把这条消息发给 M3 完成 init 交接;M3 自己也用同一条消息对外广播定位状态。
**spec 待决定**:走 latched topic(简单)还是 service(同步握手)。

### 3.3 `Pose2DHypothesis.msg` —— M3 LOST 重定位若用 Hough,复用
```
float64 x, y, yaw
float32 hough_score
uint32  support_count
float32 support_coverage
int32   bin_ix, bin_iy, bin_iyaw
```

### 3.4 srv 目录现状
目前只有 `ScanFeaturesControl.srv`(M2 用)。M3 若需要 `LocalizerControl.srv`(start/stop/reset/force_relocalize),**在 spec 里提议**字段,不要直接创建文件。

---

## 4. M3 模块边界(硬约束,agent 不能改)

- M3 = **持续运行**的 localizer,**独占 TF** 发布
- M2 完成 init 后**下线**,M3 接管
- M2 → M3 **唯一交接点**:`LocalizationStatus` 消息(topic / service 由 agent 选)
- M3 重定位失败**不回退到 M2**(supervisor 层职责,spec 不管)
- M3 **不修改 M1 产物**,只读
- 范围限定:**单楼层 F2、单房间 209**,不做多楼层、多房间切换、SLAM 融合

---

## 5. 派遣 prompt(复制给新 session)

```
你的任务:为 M3 模块(bim_localizer)写设计 spec,产出物 = docs/m3_localizer.md。
纯设计文档,不写代码,不碰 src/,不 commit。

【写作风格】完全对标 docs/m2_scan_features.md(9 节,约 290 行),详尽度一致。

===== 必读上下文(全部路径已主 session 校验存在,按序读完) =====
1. /home/zyj/.claude/projects/-home-zyj-bim-ws/memory/MEMORY.md
   重点 entry:
   - m2-architecture       —— M2/M3 边界硬约束
   - m2-init-strategy      —— init 策略
   - m1-acceptance-baseline —— M1 产物可用基线
2. INTERFACES.md           —— M1 产物契约(R_map/L_map/C_map/G_occ/G_dist/D_map)
3. docs/m2_scan_features.md —— 对照写作风格 + 理解上游
4. docs/m2_phase_3to7_handoff.md —— M2 后续 Phase 概览
5. src/bim_msgs/msg/ + src/bim_msgs/srv/ —— **关键**,看下面"现有接口"

===== 现有接口(已存在,不要重新设计,只能引用 / 扩展) =====

bim_msgs/msg/StateInfo.msg 已含 M3 状态枚举:
  STATE_WAITING_INIT = 10
  STATE_TRACKING     = 11
  STATE_LOST         = 12
→ M3 状态机**直接复用**这三个,不要发明新名字。

bim_msgs/msg/LocalizationStatus.msg 已含:
  geometry_msgs/PoseWithCovariance best_pose
  float32 confidence
  uint8  status  (SUCCESS=1 / AMBIGUOUS=2 / FAILURE=3)
→ M2 把这个 msg 发给 M3 作为 init 输入,M3 也用它对外发布定位状态。
→ spec 必须明确:M2→M3 走 latched topic 还是 service?推荐方案 + 理由。

bim_msgs/msg/Pose2DHypothesis.msg 已存在
→ M3 LOST 重定位若用 Hough,复用此结构,不要新增。

srv 目前只有 ScanFeaturesControl.srv(M2 用)。
→ M3 若需要控制 service(start/stop/reset/force_relocalize),在 spec 里给出
   srv 文件名 + 字段建议(不要直接创建文件,让主 session 审过再创)。

===== M3 模块边界(硬约束) =====
- M3 是持续运行的 localizer,独占 TF 发布
- M2 完成 init 后下线,M3 接管
- M2 → M3 唯一交接点:LocalizationStatus 消息(topic/service 由你选)
- M3 重定位失败时不回退到 M2(supervisor 层职责,本 spec 不管)
- M3 不修改 M1 产物,只读
- 范围限定:F2 单楼层、209 单房间;不做多楼层、SLAM 融合

===== spec 至少回答(对标 m2_scan_features.md 章节结构) =====
1. 模块目的 + 与 M2 的不对称(类似 m2_scan_features §1)
2. M3 在整个 BIM 定位系统中的位置(流水线图)
3. I/O 契约:
   - 订哪些 topic(/livox/lidar、/bim/scan_features?、TF、init 输入)
   - 发哪些 topic(/bim/localization_status、TF)
   - 提供哪些 service(若有)
4. 算法路线:
   - 持续定位选型 —— scan-to-G_occ ICP / NDT / scan-to-L_map line ICP / 二次 pose_hough?
   - 必须做选型对比矩阵,挑一个,说明放弃其他的理由
5. 状态机:
   - 三个状态间转移条件(置信度阈值 / 残差 / 连续 N 帧失败)
   - WAITING_INIT 收到 LocalizationStatus 之后的握手
   - LOST 之后的重定位策略
6. TF 拓扑选型:
   - 选 A:map_bim → odom → base_link(依赖外部 odom)
   - 选 B:map_bim → base_link(独立)
   - 选 C:map_bim → livox_frame(只发本传感器)
   给出选择 + 理由
7. 参数 yaml(对标 m2_scan_features §5,给出建议位置 `src/bim_bringup/config/localizer.yaml`)
8. 与 M1 产物的关系:G_occ / G_dist / L_map / C_map / D_map 哪些用、怎么用
9. 验收方法:
   - rosbag 来之前能做什么(用 raycast_sim 多帧轨迹?)
   - 真实 rosbag 到位后的验收指标
10. 不在范围(明确列出 M3 不做什么,防 scope creep)

===== 性能目标(写进 spec) =====
- 目标频率:≥ 5 Hz(论证够不够,不够说要降到几)
- 最坏延迟:< 200ms
- 内存:不限,但要论证 M1 产物常驻内存的总量

===== 产出物 =====
- 写到 docs/m3_localizer.md(不存在就创建)
- 写完后简短报告:
  - 章节清单
  - 你做的 3 个最重要决策(算法、TF 拓扑、握手协议)
  - 任何与现有 msg 冲突的地方

===== 不要做的事 =====
- 不要写代码,不要 mkdir src/bim_localizer/
- 不要改 bim_msgs/(看到不够用就在 spec 里提议,主 session 审)
- 不要修改 M2 任何 spec / 代码
- 不要并行设计 M4 / M5 / SLAM 切换 / 多楼层(M3 仅 209 单房间持续定位)
- 接口和 M2 冲突时,在 spec 里**显式标注冲突点**,不要单方面改

===== 反馈节奏 =====
- 设计阶段如有任何重大不确定(算法选型、TF 拓扑、msg 是否够用),先在 chat 里问,不要硬猜
```

---

## 6. agent 回来后的检查清单

收到 agent 写完 `docs/m3_localizer.md` 后,主 session 至少要核对:

| 检查项 | 通过标准 |
|---|---|
| 章节齐 | 对照本文 §5 的 1-10 项,缺一项打回 |
| 状态枚举 | 用了 STATE_WAITING_INIT/TRACKING/LOST,没造新名字 |
| init 握手 | 明确 latched topic vs service,有理由 |
| 算法选型 | 至少 3 个候选 + 取舍矩阵,不是单选 |
| TF 拓扑 | A/B/C 三选一,有理由,且和 nav2 / 后续 SLAM 切换不冲突 |
| msg 复用 | 没有重新发明 LocalizationStatus 或 Pose2DHypothesis |
| 不越界 | 没有写代码、没动 src/、没碰 M2 spec |

任一项不过 → 让 agent 修订,不要主 session 自己改(规格漂移会塌方,Phase 3 教训)。

---

## 7. agent 派遣后的预期问询

预判 agent 大概率会回主 session 问的问题(提前准备答案):

| 问题 | 预备答案 |
|---|---|
| 算法选型倾向?ICP vs NDT vs 二次 Hough? | 我倾向 scan-to-L_map line ICP(轻量、和上游 Phase 3 输出复用),但让 agent 给完整对比再决 |
| TF 拓扑要不要依赖外部 odom? | 不强依赖,但 spec 应提供"有 odom 时怎么用"的可选路径(将来 M4/SLAM 切换需要) |
| init 握手用 topic 还是 service? | 建议 service(M2 一次性调用,有明确返回,M2 才能安全下线) |
| 重定位策略:LOST 后整张图搜还是缩到 R_map 房间内? | 优先用 R_map 当前房间内 D_map 子集查,失败再扩大;具体写进 spec |

---

## 8. 当前任务状态

| Task # | 状态 | 内容 |
|---|---|---|
| #4 | pending | 派 agent 写 M3 设计 spec(待你拍板"现在派 / 等 Phase 3 commit 完再派") |
| #5 | pending | 派 agent 实现 M3(blockedBy #4 + Phase 3 真实 bag 验收) |

**主 session 建议**:**现在就派**,理由见 §1。等你录 bag 这段时间正好 agent 在写 spec,双线推进。

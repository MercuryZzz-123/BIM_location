# bim_init_node 设计文档（M2 状态机 / 唯一驱动节点）

**模块**：`src/bim_init_node/`（C++ / ROS2 Humble，待实现）
**角色**：M2 流水线的唯一状态机；编排 scan_features / pose_hough / verifier 的执行节奏；输出一次性初始位姿
**输入**：`/bim/start_init` + `/bim/localization_status`
**输出**：`/bim/init_pose`（latched）+ 配套状态信号

---

## 1. 模块目的

M2 与 M3 被**明确解耦**：

- **M2** 只负责"找到一个初始位姿"，本节点是 M2 的唯一驱动
- **M3** 启动后等 `/bim/init_pose`（latched）一到就接管，之后所有 TF / pose 发布与 M2 无关

本节点不参与算法（算法在 `bim_pose_hough` / `bim_verifier` 里），它只做**事件编排**：
- 何时让 scan_features 开始累积？
- verifier 给出 status 后该如何转换状态？
- 何时把最终 best_pose 通过 latched topic 发出去？

---

## 2. 在 M2 流水线中的位置

```
/livox/lidar
       │
       ▼
bim_scan_features ───▶ /bim/scan_features ───▶ bim_pose_hough ───▶ /bim/init_candidates ───▶ bim_verifier
                                                                                                    │
                                                                                                    ▼
                                                                                          /bim/localization_status
                                                                                                    │
                                                                                                    ▼
                                                                                          ┌─────────────────┐
   /bim/start_init  ────────────────────────────────────────────────────────────────────▶│ bim_init_node    │
                                                                                          └─────────────────┘
                                                                                                    │
                              ┌────────────────────────────┬──────────────────┬──────────────┐
                              ▼                            ▼                  ▼              ▼
                       /bim/init_pose (latched)    /bim/init_done    /bim/init_failed  /bim/m2_state (1Hz)
                              │
                              └──────────────▶  bim_tracking_node (M3, 在另一个模块)
```

---

## 3. 状态机（3 状态）

```
            ┌─────────┐
            │  IDLE   │  启动后默认；不发任何 init_pose
            └─────────┘
                 │ 收到 /bim/start_init
                 ▼
         ┌──────────────┐
         │ACCUMULATING  │  发命令给 bim_scan_features 开始累积 P_win；
         │              │  每 0.5s 检查一次 verifier 的 status
         └──────────────┘
       SUCCESS│        │ 20s 超时仍未 SUCCESS
              ▼        ▼
       ┌─────────┐  ┌─────────┐
       │  DONE   │  │ FAILED  │
       └─────────┘  └─────────┘
              │        │
              │        │ 操作者再次发 /bim/start_init
              │        └──▶ 回到 ACCUMULATING
              │
              │ 操作者再次发 /bim/start_init（强制重做）
              └──▶ 回到 ACCUMULATING（latched init_pose 会被新 pose 覆盖）
```

**3 个状态、3 个 transition，没有第 4 个**。

---

## 4. 状态转换细则

| Transition | 触发条件 | 动作 |
|---|---|---|
| `IDLE → ACCUMULATING` | 收到 `/bim/start_init` | 通过参数/服务通知 `bim_scan_features` 清空 buffer 并开始累积；启动 20s 超时定时器 |
| `ACCUMULATING → DONE` | `LocalizationStatus.status == SUCCESS` | 发布 `/bim/init_pose` (latched) + `/bim/init_done` (latched, Empty)；停掉超时定时器；通知 scan_features 停止累积 |
| `ACCUMULATING → FAILED` | 20s 超时 / `bim_localizer` 无 SUCCESS | 发布 `/bim/init_failed` (latched)；通知 scan_features 停止累积；保留所有调试 metric 供查看 |
| `FAILED → ACCUMULATING` | 操作者再次发 `/bim/start_init` | 清掉 `init_failed` 标记，重启累积 |
| `DONE → ACCUMULATING` | 操作者再次发 `/bim/start_init`（强制重做） | 不撤销旧 latched init_pose，但接下来的新 SUCCESS 会覆盖它 |

**AMBIGUOUS 不是独立状态**：verifier 返回 AMBIGUOUS 时，本节点仍停在 ACCUMULATING，等下次 0.5s 重试，**直到 SUCCESS 或超时**。这避免了状态机膨胀。

---

## 5. Topic 接口

### 5.1 订阅

| Topic | Type | 说明 |
|---|---|---|
| `/bim/start_init` | std_msgs/Empty | 手动触发（操作者 / 命令行 `ros2 topic pub`） |
| `/bim/localization_status` | bim_msgs/LocalizationStatus | verifier 周期发送（每次试探） |

### 5.2 发布

| Topic | Type | QoS | 说明 |
|---|---|---|---|
| `/bim/init_pose` | geometry_msgs/PoseWithCovarianceStamped | **latched** (transient_local, depth=1) | SUCCESS 时发一次，永驻 |
| `/bim/init_done` | std_msgs/Empty | latched | 简化触发信号（不带数据） |
| `/bim/init_failed` | std_msgs/Empty | latched | 超时报警 |
| `/bim/m2_state` | bim_msgs/StateInfo | 1Hz | 调试用，含当前状态名 + 累积帧数 + 已 SUCCESS 候选数等 |

### 5.3 不参与的 Topic

- **TF**：本节点**不发任何 TF**。`map_bim → base_link` 完全由 M3 (`bim_tracking_node`) 接管
- **/bim/pose**：同上，M3 负责

---

## 6. 与 scan_features 的协同

scan_features 需要知道何时累积 / 何时停。两种实现路径：

| 方案 | 实现 |
|---|---|
| **A. 服务调用**（推荐） | 定义 `/bim/scan_features/control` service：`{start, stop, reset}`；init_node 在状态转换时调一下 |
| B. 共享参数 | scan_features 监听一个全局参数；不推荐，参数变化通知是被动的 |

第一版用方案 A，3 个服务方法，简单清晰。

---

## 7. 参数 yaml

```yaml
# src/bim_bringup/config/init_node.yaml
init_timeout_s: 20.0
status_subscribe_qos: reliable
init_pose_publish_qos: transient_local   # latched
start_init_topic: /bim/start_init
state_publish_rate_hz: 1.0

covariance:
  # 给 PoseWithCovarianceStamped 的协方差（用作 M3 ICP 的初值不确定性）
  xy_sigma_m: 0.20                       # ≈ Hough Δx
  yaw_sigma_deg: 2.0                     # ≈ Hough Δyaw
  # 其他维度（z, roll, pitch）给较大值（M2 是 2D，不限制 3D）
  z_sigma_m: 0.50
  roll_sigma_deg: 5.0
  pitch_sigma_deg: 5.0
```

`xy_sigma` / `yaw_sigma` 设成 Hough 分辨率即可——M2 输出的精度上限就在 Hough bin 量级，M3 会进一步精修。

---

## 8. 设计决策记录

| 决策 | 选择 | 替代方案（已放弃） |
|---|---|---|
| M2 / M3 拆开 | 两个独立节点，通过 latched topic 解耦 | 单一 localizer：M2 / M3 边界混杂，难单独测试 |
| 状态数 | 3（IDLE / ACCUMULATING / DONE / FAILED）—— FAILED 是 ACCUMULATING 的失败终态 | 4+：包含 AMBIGUOUS 状态，膨胀且无用 |
| AMBIGUOUS 处理 | 停在 ACCUMULATING 等下次重试 | 独立 AMBIGUOUS 状态：增加 transition 但无新动作 |
| SUCCESS 后节点状态 | 保持 alive（DONE 永驻） | shutdown：M3 启动顺序变敏感 |
| TF 归属 | 全部 M3 发，M2 不发 | M2 SUCCESS 时发一次：单帧 TF 没意义，base_link 在动 |
| LOST 重做 init | 操作者手动 `/bim/start_init`（第一版） | M3 自动发：复杂度高，第一版不需要 |
| scan_features 控制 | service：`{start, stop, reset}` | 共享参数：通知被动且易竞态 |

---

## 9. 复杂度估算

| 工作 | 估算 |
|---|---|
| 状态机本体 | < 200 行 C++（包含 service client 调用） |
| msg 定义（StateInfo 等） | 已在 `bim_msgs` 集中 |
| yaml + launch | < 50 行 |
| **合计** | 2~3 天可写完 |

---

## 10. 验收方法

1. **mock LocalizationStatus 测试**：写一个 dummy verifier 节点，按预设序列发 `LocalizationStatus`（FAILURE→AMBIGUOUS→SUCCESS）；观察 init_node 状态转换正确，DONE 时 latched 发出 init_pose
2. **超时测试**：dummy verifier 持续发 FAILURE → 20s 后 init_node 进入 FAILED，发 `/bim/init_failed`
3. **重做测试**：进入 DONE 后，再次发 `/bim/start_init` → 回到 ACCUMULATING；之后新 SUCCESS → 新 init_pose 覆盖旧的
4. **集成测试**：用真实 M2 三件套 + 仿真 scan（待 J harness）跑通 IDLE → ACCUMULATING → DONE

---

## 11. 不在本文档范围

- `bim_msgs` 字段细节（见 `docs/m2_infra.md`）
- M3 状态机（M3 设计文档，待写）
- 自动重 init（M3 LOST → 自动 start_init）

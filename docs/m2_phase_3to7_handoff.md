# M2 Phase 3-7 Handoff(剩余阶段 agent 派遣 + 验收清单)

**面向对象**:项目负责人(你)。
**用法**:每次派下一阶段时,把 §0 通用前缀 + §N 对应章节拼起来,粘到新 Claude Code session。
**先决条件**:Phase R / 1 / 2 已交付(commits `48fa2ed` / `02bf5ad` / `ea2373b`)。

---

## 0. 通用前缀(每次都加在 prompt 最前)

```
你是一名 C++/ROS2 工程师,在以下工程内工作:

工程根:/home/zyj/bim_ws
平台:Ubuntu 22.04 + ROS2 Humble
git 状态:目前 main 分支,所有前置阶段产物已就绪

【硬性约束】
1. 严格按规格文档实现,不要即兴发挥
2. 不要修改其他已完成包的代码,除非规格明确要求
3. 不要新增规格之外的功能、字段、参数
4. **不要在工程根创建任何新目录**(只动本阶段对应的 src/<your_package>/ 和 src/bim_bringup/config/)
5. 遇到规格不明确的地方,停下来 ASK,不要猜
6. 完成时跑通指定的验收命令,把输出粘到回复里
7. 用 colcon build --packages-select <你的包> 编译,**stderr 必须完全无 warning**
   * 第三方代码(vendored)如果有 warning,在 CMakeLists 里 target_compile_options 加 -Wno-* 抑制
8. yaml 参数走 src/bim_bringup/config/<node>.yaml,launch 用 parameters=[yaml_path] 加载,不要在 launch 里硬编码默认值
```

> 这 8 条约束是 Phase 1 / 2 经验教训提炼。Phase 2 第一版违反了 #4 #7 #8 全部三条,做了 1 轮 fix-up 才过。**不要省**。

---

## 3. Phase 3:bim_scan_features(3-5 天)

**规格**:`docs/m2_scan_features.md`
**依赖**:Phase 1 + Phase R(rosbag)
**已知风险**:raycast_sim 仿真包有穿墙噪声;如果 Hough 提线结果差,**先回报告**,不要在 scan_features 里硬调参数

### 派遣 prompt(拼通用前缀后粘出)

```
【本阶段任务】
实现 ROS2 节点 bim_scan_features,订阅 /livox/lidar,按路线 (b)(投影
栅格 + Hough)产出 L_lidar / C_lidar,发布到 /bim/scan_features。

【规格文档】
/home/zyj/bim_ws/docs/m2_scan_features.md

【工作目录】
/home/zyj/bim_ws/src/bim_scan_features/

【依赖】
- bim_msgs(Phase 1 已完成)
- OpenCV(HoughLinesP)
- PCL(voxel downsample)
- Eigen(几何)

【实现要点】
1. 订阅:
   - /livox/lidar (PointCloud2)
   - 通过 service /bim/scan_features/control{start, stop, reset} 控制累积窗口
2. 实现 ScanFeaturesControl service:{start, stop, reset}
3. 算法严格按规格 §4.1 八步流程:
   ring buffer → z 滤波 → voxel → xy 投影栅格 → 形态学闭运算 →
   HoughLinesP → line merging → 角点交点
4. 发布:/bim/scan_features (ScanFeatures2D)
5. yaml 参数走 src/bim_bringup/config/scan_features.yaml(§5)
6. 复用 bim_offline.build_corners 的算法逻辑:**翻译**成 C++,不要 import Python

【完成验收】
1. `rm -rf build install log && colcon build --packages-select bim_msgs bim_map_server bim_bringup bim_scan_features`
   stderr 完全无 warning(粘到回复)
2. 启动节点 + `ros2 bag play /home/zyj/bim_ws/tools_eval/raycast_sim/output/209_door_static.bag --loop`
3. 发 service:`ros2 service call /bim/scan_features/control bim_msgs/srv/ScanFeaturesControl "{action: 1}"`
4. `ros2 topic echo /bim/scan_features --once`
5. 数值检查粘到回复:
   - num_corners ∈ [4, 15]
   - num_lines ∈ [5, 20]
   - 角点 xy 范围合理(单帧 scan 大约 < 15m 半径)

【不要做】
- 不要做 motion compensation(模式 A 静止)
- 不要在本节点算 triangle / hash(那是 pose_hough 的活)
- 不要修改 bim_msgs / bim_map_server / bim_offline
```

### 你的复核清单

| 项 | 通过标准 |
|---|---|
| 构建 | 4 包齐过,**stderr 字节数 = 0** |
| 文件范围 | `git status` 新增只能是 `src/bim_scan_features/` 和 `src/bim_bringup/config/scan_features.yaml` |
| topic 接口 | `ros2 topic echo /bim/scan_features --once` 字段与 `docs/m2_infra.md §1.2 ScanFeatures2D` 一一对照,**任一缺字段或多字段就回退** |
| 数值门 | `num_corners ∈ [4, 15]`,`num_lines ∈ [5, 20]`,角点距 LiDAR < 15m |
| 服务接口 | `ros2 service list` 有 `/bim/scan_features/control`,类型 `bim_msgs/srv/ScanFeaturesControl` |
| 算法对应 | 看 cpp 源码,**步骤数 = 8**(规格 §4.1),少一步就是漂移 |

**数值超出区间怎么办**:
- num_lines > 20 → 大概率 raycast_sim 穿墙噪声触发了 Hough 假阳,**先回到主 session 跟我讨论是否启动 raycast_sim 升级**,不要让 agent 调高 minLineLength 兜底
- num_corners < 4 → 角点交点逻辑可能有 bug,让 agent 自查
- num_lines < 5 → 形态学闭运算 kernel 可能太大,或 z 滤波切错高度,让 agent 自查

---

## 4. Phase 4:bim_pose_hough(3-5 天)

**规格**:`docs/m2_pose_hough.md` + `docs/ARCHITECTURE.md §11.1`(D_map 周长门槛偏紧的已知风险)
**依赖**:Phase 1 + Phase 3

### 派遣 prompt

```
【本阶段任务】
实现 ROS2 节点 bim_pose_hough,订阅 /bim/scan_features,启动时加载
D_map,通过 triangle descriptor + hash 查表 + Umeyama + Hough 投票,
发布 top-K 候选位姿到 /bim/init_candidates。

【规格文档】
/home/zyj/bim_ws/docs/m2_pose_hough.md
/home/zyj/bim_ws/docs/ARCHITECTURE.md §11.1(已知风险:D_map 周长门槛偏紧)

【工作目录】
/home/zyj/bim_ws/src/bim_pose_hough/

【依赖】
- bim_msgs / cnpy / nlohmann_json / Eigen
   * cnpy 可以从 src/bim_map_server/third_party/cnpy/ 复用(target_include + 链接 bim_map_server::cnpy_vendor),
     不要再 vendor 一份

【实现要点】
1. 启动时读 bim_offline/output/D_map.npz + D_map_index.json + L_map.npz + G_occ.npy + G_occ_meta.json
2. 算法严格按规格 §4 五步流程:
   triangle 枚举 → hash 查表 → Umeyama + 三重剪枝 → 高斯 splatting → NMS top-K
3. **顶点对应**:按 §4.3"边长 rank 标签法",等腰退化时双投票
4. **Umeyama**:用 Eigen::umeyama(scan_pts, bim_pts, false)
5. **剪枝**:残差 / 手性 / 地图域(§4.3 三重剪枝表)
6. **Hough**:稀疏 hash_map<uint64, BinAccumulator>,3×3×3 splatting,yaw mod 180
7. **启动 assert**:从 D_map_index.json 读出 bin_size / hash_strategy,
   与 yaml 不一致时 RCLCPP_FATAL + return
8. yaml:src/bim_bringup/config/pose_hough.yaml(§6)

【完成验收】
1. `rm -rf build install log && colcon build --packages-select bim_msgs bim_map_server bim_bringup bim_scan_features bim_pose_hough`
   stderr 完全无 warning
2. 启动 map_server + scan_features + pose_hough
3. `ros2 bag play /home/zyj/bim_ws/tools_eval/raycast_sim/output/209_door_static.bag --loop`
4. `ros2 service call /bim/scan_features/control bim_msgs/srv/ScanFeaturesControl "{action: 1}"`
5. `ros2 topic echo /bim/init_candidates --once`
6. 数值检查粘到回复:
   - candidates 数量 ∈ [1, 10]
   - top-1 候选的 (x, y) 应在真值 (22.33, 6.69) ±1m,yaw 在真值 1.73 rad ±10°(0.17 rad)
   - support_count ≥ 3

【不要做】
- 不要重新算 scan-side corners(用上游 scan_features 的输出)
- 不要做 verification(那是 verifier 的活)
- 不要修改 D_map.npz(它是 M1 产物,只读)
- 不要尝试自动调整 min_perim 参数(那是 v2 的事,见 ARCHITECTURE.md §11.1)
```

### 你的复核清单

| 项 | 通过标准 |
|---|---|
| 构建 | 5 包齐过,stderr=0 |
| 文件范围 | 新增 `src/bim_pose_hough/` + `src/bim_bringup/config/pose_hough.yaml` |
| topic 字段 | `Pose2DHypothesis` 9 字段一一对照 `docs/m2_infra.md §1.2` |
| 数值门 | candidates ≤ 10;top-1 (x,y) 距 (22.33, 6.69) < 1m;yaw 距 1.73 < 0.17 rad;support_count ≥ 3 |
| 启动 assert | 改 yaml 里 `bin_size` 为非法值重启,**节点必须 RCLCPP_FATAL 退出**(不能容忍) |

**数值不达标怎么办**:
- candidates = 0 → 大概率 D_map 周长门槛把 scan 三角形过滤光了(ARCHITECTURE.md §11.1 风险),**先回报告**,讨论是否启动 v2 升级
- top-1 偏差 > 1m → Umeyama 或顶点对应实现有 bug,让 agent 自查
- support_count < 3 → 弱筛阈值起作用了说明正常,但如果全部候选都 < 3 说明投票稀疏,可能是 raycast_sim 穿墙噪声造成 triangle hash mis-match

---

## 5. Phase 5:bim_verifier(4-6 天,**短 ICP 是难点**)

**规格**:`docs/m2_verifier.md`
**依赖**:Phase 1 + Phase 4
**已知难点**:§4.4 的 2D point-to-line Gauss-Newton ICP,Jacobian 公式已在 spec 给出,**让 agent 严格按公式写**,不要自己推导

### 派遣 prompt

```
【本阶段任务】
实现 ROS2 节点 bim_verifier,订阅 /bim/init_candidates,通过 5 关
级联验证产出 best_pose + status,发布到 /bim/localization_status。

【规格文档】
/home/zyj/bim_ws/docs/m2_verifier.md

【工作目录】
/home/zyj/bim_ws/src/bim_verifier/

【依赖】
- bim_msgs / cnpy / nlohmann_json / Eigen
- cnpy 复用 bim_map_server 的 vendored 版本
- **不**依赖 small_gicp / Ceres(本阶段用手写 2D point-to-line Gauss-Newton)

【实现要点】
1. 启动时读 G_occ.npy + G_occ_meta.json + G_dist.npz + L_map.npz + R_map.json + M_sem.npz
   (M_sem 留给 M3,本阶段可读但不用)
2. 级联严格按规格 §3 五关流程
3. ① Room containment:Ray casting 算法判点在多边形内 + G_occ 查表
4. ② Wall alignment:用 G_dist O(1) 查表(§4.2)
5. ③ Free-space conflict:DDA raycast on G_occ(§4.3)
6. ④ Short ICP:**2D point-to-line on L_map**,Gauss-Newton 10 iter,
   L_map 建网格索引加速最近线段查找
   **Jacobian 严格按 §4.4 公式写,不要自己推导**
7. ⑤ 综合分数 S_k + 三态判定(§4.5)
8. yaml:src/bim_bringup/config/verifier.yaml(§6)

【完成验收】
1. `rm -rf build install log && colcon build --packages-select bim_msgs bim_map_server bim_bringup bim_scan_features bim_pose_hough bim_verifier`
   stderr 完全无 warning
2. 启动全链路 map_server + scan_features + pose_hough + verifier
3. `ros2 bag play /home/zyj/bim_ws/tools_eval/raycast_sim/output/209_door_static.bag --loop`
4. `ros2 service call /bim/scan_features/control bim_msgs/srv/ScanFeaturesControl "{action: 1}"`
5. `ros2 topic echo /bim/localization_status --once`
6. 数值检查粘到回复:
   - status == 1 (STATUS_SUCCESS)
   - best_pose 偏离真值 (22.33, 6.69, 1.73) < 0.20m / 2° (0.035 rad)
   - confidence(S_best) > 0.6 (S_pass)
   - num_candidates_passed ≥ 1

【不要做】
- 不要用 small_gicp(M3 才用)
- 不要尝试做 6-DoF ICP(本 verifier 是 2D)
- 不要重写 G_dist / L_map(读 M1 产物)
- 不要修改之前阶段的节点
```

### 你的复核清单

| 项 | 通过标准 |
|---|---|
| 构建 | 6 包齐过,stderr=0 |
| 文件范围 | 新增 `src/bim_verifier/` + `src/bim_bringup/config/verifier.yaml` |
| topic 字段 | `LocalizationStatus` 全字段对 spec;`STATUS_*` 三个常量值 1/2/3 |
| 数值门 | status=1, 位置 < 0.20m, yaw < 2°, confidence > 0.6, passed ≥ 1 |
| 五关全跑 | 看 cpp 源码,Stage 1-5 五个独立函数(或方法)`stage_room_containment` / `stage_wall_alignment` / `stage_free_space` / `stage_icp` / `stage_score` |
| ICP Jacobian | 对照 spec §4.4 公式,字面对齐,**不能简化** |

**数值不达标怎么办**:
- status=3 (FAILURE) → 看 failure_reason 字段定位是哪一关挂的;如果是 stage 1-3 之一,可能是 Phase 4 上游候选质量差(回 Phase 4 调试)
- 位置偏差 > 0.20m 但 < 0.5m → ICP 没收敛,看 max_iter 是否真的 10、step size 是否正确
- confidence < 0.6 但 status=1 → 阈值在 yaml 设错,或线性加权权重写反

---

## 6. Phase 6:bim_init_node(2-3 天)

**规格**:`docs/m2_init_node.md`
**依赖**:Phase 1 + Phase 3 + Phase 5

### 派遣 prompt

```
【本阶段任务】
实现 ROS2 节点 bim_init_node:M2 唯一状态机,编排 scan_features /
pose_hough / verifier 的执行节奏,SUCCESS 时输出一次性 /bim/init_pose。

【规格文档】
/home/zyj/bim_ws/docs/m2_init_node.md

【工作目录】
/home/zyj/bim_ws/src/bim_init_node/

【依赖】
- bim_msgs / rclcpp / geometry_msgs / std_msgs

【实现要点】
1. 3 状态:IDLE / ACCUMULATING / DONE(FAILED 视作 ACCUMULATING 的失败终态)
2. 订阅 /bim/start_init (std_msgs/Empty) + /bim/localization_status
3. 进 ACCUMULATING 时调 service /bim/scan_features/control{action=START}
   出 ACCUMULATING(无论 SUCCESS 还是超时)时调 {action=STOP}
4. 20s 超时定时器(yaml 配)
5. 三个 latched 输出 topic(QoS = transient_local):
   - /bim/init_pose (geometry_msgs/PoseWithCovarianceStamped)
   - /bim/init_done (std_msgs/Empty)
   - /bim/init_failed (std_msgs/Empty)
6. 1Hz 发 /bim/m2_state (bim_msgs/StateInfo)
7. **本节点不发 TF**(规格 §5.3 反复强调)
8. yaml:src/bim_bringup/config/init_node.yaml(§7)

【完成验收】
1. `rm -rf build install log && colcon build --packages-select bim_msgs bim_map_server bim_bringup bim_scan_features bim_pose_hough bim_verifier bim_init_node`
   stderr 完全无 warning
2. 集成测试(全 M2 链路):
   a. 启动 map_server + scan_features + pose_hough + verifier + init_node
   b. `ros2 bag play /home/zyj/bim_ws/tools_eval/raycast_sim/output/209_door_static.bag --loop`
   c. `ros2 topic pub --once /bim/start_init std_msgs/msg/Empty "{}"`
3. 数值检查粘到回复:
   - /bim/m2_state 状态转换序列:IDLE → ACCUMULATING → DONE
   - /bim/init_pose 收到一次,精度同 verifier(< 0.20m / 2°)
   - /bim/init_done 收到一次
4. 超时测试:用墙体内位姿 rosbag(临时 raycast_sim 出一个),20s 后 /bim/init_failed
   * 如果没有墙体内 rosbag,可以拒绝订阅 /bim/localization_status 模拟超时

【不要做】
- 不要发 TF(规格反复强调,违反就回退)
- 不要发 /bim/pose(那是 M3 的活)
- 不要在本节点重做 verification 或 scoring
- 不要让节点 SUCCESS 后 shutdown
```

### 你的复核清单

| 项 | 通过标准 |
|---|---|
| 构建 | 7 包齐过,stderr=0 |
| 文件范围 | 新增 `src/bim_init_node/` + `src/bim_bringup/config/init_node.yaml` |
| **TF 检查(critical)** | `ros2 topic info /tf --verbose`;如果 bim_init_node 出现在 Publisher 列表里,**强制回退**(规格 #1 死线) |
| 状态序列 | `ros2 topic echo /bim/m2_state` 看 state 字段:0(IDLE) → 1(ACCUMULATING) → 2(DONE) |
| 一次性输出 | `/bim/init_pose` 应只发一次(transient_local 让晚订阅也能收) |
| 超时路径 | 20s 内无 SUCCESS → `/bim/init_failed` 收到 |

**关键审查点**:本阶段最容易漂移的是"agent 顺手发了 TF"。复核必须**主动跑 `ros2 topic info /tf --verbose`**,而不是只看 cpp 源码 grep `sendTransform`(agent 可能用各种 TF 间接 API)。

---

## 7. Phase 7:bim_bringup + 集成测试(2 天)

**规格**:综合 `docs/m2_infra.md §3-§4` + 全部 `docs/m2_*.md` 的 yaml 参数节
**依赖**:Phase 2-6 全部完成

### 派遣 prompt

```
【本阶段任务】
完成 src/bim_bringup/ 包:统一 launch 文件、参数文件、URDF / static TF,
让用户一行命令启动整套 M2,并跑通仿真端到端冒烟测试。

【规格文档】
/home/zyj/bim_ws/docs/m2_infra.md §3-§4(TF tree + topic 总线)
/home/zyj/bim_ws/docs/m2_*.md 全部参数 yaml 部分

【工作目录】
/home/zyj/bim_ws/src/bim_bringup/

【实现要点】
1. 现有 launch 文件保留:map_server.launch.py(Phase 2 已写)
2. 新增 launch 文件:
   - m2_full.launch.py:启动 map_server + scan_features + pose_hough + verifier + init_node
   - static_tf.launch.py:base_link → livox_frame 占位外参
     * 数值用 `0.10 0.0 0.45 0 0 0`(x y z roll pitch yaw)
3. 所有 yaml 配置应已经在 config/(由各阶段 agent 创建),本阶段确认齐全:
   - map_server.yaml / scan_features.yaml / pose_hough.yaml / verifier.yaml / init_node.yaml
4. 写 src/bim_bringup/README.md,告诉使用者:
   - 环境依赖(ROS2 Humble + OpenCV + PCL + nlohmann_json + cnpy(vendored))
   - 怎么用 raycast_sim 出 rosbag(指向 tools_eval/raycast_sim/scripts/simulate_209_door.py)
   - 怎么启 M2 全链路
   - 怎么发 /bim/start_init 触发

【完成验收】
1. `rm -rf build install log && colcon build`(全 workspace)
   stderr 完全无 warning
2. 用 raycast_sim 出 209 门口仿真 rosbag(已存在 tools_eval/raycast_sim/output/209_door_static.bag/)
3. 一行启动:`ros2 launch bim_bringup m2_full.launch.py`
4. 另一终端:
   a. `ros2 bag play tools_eval/raycast_sim/output/209_door_static.bag --loop`
   b. `ros2 topic pub --once /bim/start_init std_msgs/msg/Empty "{}"`
5. 等待并检查(粘到回复):
   - /bim/init_pose 收到,偏差 < 0.20m / 2°(对照真值 22.33, 6.69, 1.73)
   - /bim/m2_state 序列 IDLE → ACCUMULATING → DONE
   - 端到端时延 < 30s
6. `ros2 run tf2_tools view_frames`,生成 frames.pdf;贴一句话描述 TF 树长什么样

【不要做】
- 不要修改任何 Phase 1-6 的节点代码(除非发现 launch 暴露的 bug,这种 case 先报告)
- 不要做 M3 相关的事
- 不要做"无 rosbag 也能跑"的兜底(那不是 M2 验收场景)
```

### 你的复核清单

| 项 | 通过标准 |
|---|---|
| 全 ws 构建 | `colcon build` 7 包齐过,stderr=0 |
| 一行启动 | `m2_full.launch.py` 一条命令拉起 5 节点 + static TF,看 `ros2 node list` 应有:bim_map_server / bim_scan_features / bim_pose_hough / bim_verifier / bim_init_node / static_transform_publisher |
| TF 树 | `ros2 run tf2_tools view_frames` 出图;**只能有 base_link → livox_frame**(M2 不发 map_bim → base_link) |
| 端到端 | 从 `/bim/start_init` pub 到 `/bim/init_pose` 出,< 30s |
| 精度 | 同 Phase 5 / 6,< 0.20m / 2° |
| README | 至少 4 节:依赖 / 出 rosbag / 启 M2 / 触发 init |

---

## 8. 全 M2 完成后(暂不派 agent,你和我讨论)

1. 用**真实 rosbag**(209 关门 5s 静止)替换仿真,真正验收 M2 — 这一步是评估"raycast_sim 穿墙噪声 vs 真实数据"差异的关键
2. 决定是否启动 **D_map v2 升级**(见 ARCHITECTURE.md §11.1):如果 Phase 4 用真实数据 candidates=0,就启动;否则继续推迟
3. 进入 **M3 设计**:semantic ICP / tracking confidence / LOST detection / map_bim→base_link TF 接管

---

## 附录 A:Phase 1-2 经验教训(应用到 §0 约束)

| 教训来源 | 学到什么 | 已写进 §0 |
|---|---|---|
| Phase 2 第一版 | 工程根冒出 `temple/` 目录 | #4 不要在工程根创建新目录 |
| Phase 2 第一版 | 漏交付 `config/map_server.yaml`,launch 硬编码默认值 | #8 yaml 必须走 bringup/config + parameters=[yaml_path] |
| Phase 2 第一版 | vendored cnpy 带 warning,规格说"无 warning" | #7 第三方代码用 -Wno-* silence |
| Phase R | spec 自身写错(外层 __init__.py 与子包冲突) | spec 是活的,实施过程中发现规格错及时回报修 spec |

---

## 附录 B:派遣节奏建议

| 阶段 | 实际可派的最早时机 |
|---|---|
| Phase 3 | 现在(Phase 1 + 2 + R 已齐) |
| Phase 4 | Phase 3 验收过后 |
| Phase 5 | Phase 4 验收过后 |
| Phase 6 | Phase 5 验收过后 |
| Phase 7 | Phase 6 验收过后 |

**不要并行派**多个阶段(除非是无依赖的两个,roadmap §1 已分析,3-7 完全串行)。

每次复核走标准流程:
1. agent 贴构建 + 验收数字
2. 你独立跑一遍验收命令复核
3. 我帮做字段比对 + git status 检查
4. 偏离 → 让 agent 改回去,**不要妥协**
5. 通过 → 提交 + 更新 memory(`m2-agent-roadmap.md` 的进度表)+ 派下一阶段

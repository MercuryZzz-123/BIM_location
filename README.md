# bim_ws — BIM-based LiDAR Localization (v0.2 demo)

实验室 Mid-360 + 轮式机器人，基于 BIM 先验地图的定位 demo。
方案文档：`/home/zyj/Report_Friday/bim_lidar_localization_demo_方案_v0.2_变量说明版.md`

## 三段式架构

```
离线预处理 (Python)              在线定位 (C++ / ROS2 Humble)         评估 (Python)
─────────────────────            ─────────────────────                ─────────────
bim_offline/                     src/                                 tools_eval/
  IFC → M_sem / G_occ            订阅 /livox/lidar + /livox/imu       回放 rosbag
       / L_map / C_map           发布 /bim/pose (map_bim→base_link)   对比基线
       / D_map / G_dist                                                ATE/RPE
  产物落盘到 output/              加载 bim_offline 的产物
```

## 目录布局

```
bim_ws/
├── INTERFACES.md           ★ 模块间数据契约（先看这个）
├── bim_offline/            Python 离线预处理
│   ├── configs/            bim_paths / label_map / extraction
│   ├── bim_offline/        模块代码
│   └── output/             所有 .npz / .json / .npy 产物（gitignore）
├── src/                    C++/ROS2 packages（M1 阶段先留空）
├── tools_eval/             评估 + rosbag 回放
├── data/                   rosbag 软链 + GT pose（gitignore）
└── docs/                   方案文档软链
```

## 当前状态（2026-05-13）

- ✅ M1 完成：9/9 离线产物均由 `bim_offline/` 自包含生成
- ✅ 关键数字：M_sem 296734 点；G_occ 351×451；L_map 87 段；C_map 161 角点；D_map 257 triplets，unique_hash_ratio=0.743191；G_dist max=4.393177m；viz report 12/12 OK
- ✅ 验收基准已修订：L_map 按 F2 only=87 段验收；M_sem bbox 包含 L_map bbox；R_map 已有 `io_utils.load_r_map/save_r_map`
- ⏳ M2/M3：下一步进入全局初始化 / 等 rosbag

## 开发顺序

1. 看 `INTERFACES.md` 理解每个产物的字段
2. 看 `bim_offline/configs/` 调参数
3. M1 产物可用 `python3 -m bim_offline.viz_maps` 重新生成验收图和报告
4. 下一步实现 M2/M3 时直接读取 `bim_offline/output/`

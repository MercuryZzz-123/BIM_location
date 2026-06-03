# 雷达与机器人外参

## 当前版本结论

当前这一版使用的雷达坐标系是 `livox_frame`，机器人本体坐标系是 `base_link`。

ROS static TF 方向为：

```text
base_link -> livox_frame
```

按点云处理常用写法，矩阵约定为：

```text
p_base = T_base_livox * p_livox
```

即把 `livox_frame` 下的雷达点转换到 `base_link` 下。

## 外参参数

```text
translation xyz [m] = 0.12057, 0.02329, 0.30881
rotation rpy [rad] = 0.0, 0.5139946, 0.0
rotation rpy [deg] = 0.0, 29.449721, 0.0
quat xyzw          = 0.0, 0.254177618, 0.0, 0.967157556
```

含义：

- 雷达在 `base_link` 前方约 `12.1 cm`
- 雷达在 `base_link` 左侧约 `2.3 cm`
- 雷达在 `base_link` 上方约 `30.9 cm`
- 雷达绕 Y 轴 pitch 约 `+29.45 deg`

## 可复制矩阵

`T_base_livox`：

```text
[  0.870787477, 0.000000000, 0.491659608, 0.120570000
   0.000000000, 1.000000000, 0.000000000, 0.023290000
  -0.491659608, 0.000000000, 0.870787477, 0.308810000
   0.000000000, 0.000000000, 0.000000000, 1.000000000 ]
```

NumPy 格式：

```python
import numpy as np

T_base_livox = np.array([
    [ 0.870787477, 0.0, 0.491659608, 0.120570000],
    [ 0.0,         1.0, 0.0,         0.023290000],
    [-0.491659608, 0.0, 0.870787477, 0.308810000],
    [ 0.0,         0.0, 0.0,         1.0],
])
```

如需反方向，把 `base_link` 点转换到 `livox_frame`：

```text
p_livox = T_livox_base * p_base
```

`T_livox_base`：

```text
[ 0.870787477, 0.000000000, -0.491659608,  0.046838560
  0.000000000, 1.000000000,  0.000000000, -0.023290000
  0.491659608, 0.000000000,  0.870787477, -0.328187280
  0.000000000, 0.000000000,  0.000000000,  1.000000000 ]
```

## ROS2 static transform 命令

当前 `localizer.launch.py` 等价于发布：

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0.12057 \
  --y 0.02329 \
  --z 0.30881 \
  --roll 0.0 \
  --pitch 0.5139946 \
  --yaw 0.0 \
  --frame-id base_link \
  --child-frame-id livox_frame
```

## 外参存放位置

当前在线定位实际发布 static TF 的位置：

```text
src/bim_localizer/launch/localizer.launch.py
```

对应字段：

```text
--x 0.12057
--y 0.02329
--z 0.30881
--roll 0.0
--pitch 0.5139946
--yaw 0.0
--frame-id base_link
--child-frame-id livox_frame
```

其他使用同一组数值的位置：

```text
src/bim_bringup/config/plane_init.yaml
src/mid360_to_2d/config/mid360_to_2d.yaml
```

bag 诊断记录中确认的 `/tf_static`：

```text
outputs123/m3_icp_eval/running2/diagnostics/diagnostics.md
```

注意：旧文档中出现过 `0.10 0.0 0.45 0 0 0`，那是早期占位外参，不是当前这一版实际使用的外参。

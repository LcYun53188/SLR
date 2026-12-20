# SLR 硬件映射与物理参数表（Sim2Real 对齐表）

> 本表参数来源于 `slr_description/scripts/build_urdf_and_mjcf.py` 与 `slr_description/mjcf/slr_robot.xml`。
> **带 `TBD` 的列需在实车装调时逐项填入并签字确认。**

## 1. 执行器与电机规格

| 索引 | 仿真电机名 | 实车电机型号 | 减速比 | 额定力矩 (`N·m`) | 峰值力矩 / `ctrlrange` (`N·m`) | 空载转速 (`rad/s`) | 反射惯量 `armature` (`kg·m²`) | 实车 CAN 总线 / ID | 实车方向符号 (`+1`/`-1`) | 实车零点偏置 (`rad`) |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 0 | `left_hip_motor` | DM-J4310-2EC V1.1 | 10:1 (+ 1:1 链轮) | 3.0 | ±7.0 | 20.94 | 0.0018 | `TBD` | `TBD` | `TBD` |
| 1 | `left_crank_motor` | DM-J4310-2EC V1.1 | 10:1 | 3.0 | ±7.0 | 20.94 | 0.0018 | `TBD` | `TBD` | `TBD` |
| 2 | `left_wheel_motor` | DM-J3507-2EC | 7:1 | 0.8 | ±3.0 | 48.17 | 0.0004 | `TBD` | `TBD` | N/A |
| 3 | `right_hip_motor` | DM-J4310-2EC V1.1 | 10:1 (+ 1:1 链轮) | 3.0 | ±7.0 | 20.94 | 0.0018 | `TBD` | `TBD` | `TBD` |
| 4 | `right_crank_motor` | DM-J4310-2EC V1.1 | 10:1 | 3.0 | ±7.0 | 20.94 | 0.0018 | `TBD` | `TBD` | `TBD` |
| 5 | `right_wheel_motor` | DM-J3507-2EC | 7:1 | 0.8 | ±3.0 | 48.17 | 0.0004 | `TBD` | `TBD` | N/A |
| 6 | `yaw_motor` | GM3510 + 2:1 直齿 | 2:1 | — | ±0.8 | 62.83 | 0.0001 | `TBD` | `TBD` | `TBD` |
| 7 | `pitch_motor` | MS3008v2 / 云台机构 | — | — | ±0.3 | 120.0 | 0.00005 | `TBD` | `TBD` | `TBD` |

## 2. 闭链约束清单（MJCF）

每条腿包含 2 个 `connect` 等式约束（`solref="0.004 1"`, `solimp="0.95 0.99 0.001"`）：
- 左腿：`left_loop1`（`left_lever` <-> `left_lower_short`）、`left_loop2`（`left_shank` <-> `left_upper_short`）
- 右腿：`right_loop1`（`right_lever` <-> `right_lower_short`）、`right_loop2`（`right_shank` <-> `right_upper_short`）

## 3. 传感器与主控参数

- **主控板**：DM-MC02（STM32H7，参见 `cad/Model/dm-mc02`）
- **控制频率**：`1000 Hz`（已确认基线）
- **通信与计算总延迟估计**：`1.0 ~ 2.0 ms`（`TBD`，实车示波器/时间戳实测后更新）
- **底盘 IMU（`imu`，DM-MC02 `U18`）**：挂于 `base_link`，相对髋轴 `+X 51.58 mm`、`+Z 15.42 mm`（`base_link` 局部 `(+0.051580, 0.000000, +0.098233) m`）
- **云台 IMU（`gimbal_imu`）**：挂于 `pitch_link`，位于 `pitch` 转轴正上方 `13.5 mm`、左右居中（`pitch_link` 局部 `(0, -0.005302, +0.0135) m`），`+X` 前、`+Z` 上右手系
- **轮毂电机**：已确认实装 `DM-J3507-2EC`（7:1 减速，峰值 `±3 N·m`）
- **轮半径**：`0.041997 m`（碰撞圆柱半径）
- **轮距（左右髋部 Y 间距）**：`0.106467 - (-0.103748) = 0.210215 m`（轮中心距需在运动学文档中进一步核对）

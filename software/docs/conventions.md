# SLR 坐标系、单位与符号约定

本文档为仿真（`slr_description` / `slr_sim`）、控制核心（`slr_control`）与实车固件（`slr_firmware`）之间的唯一坐标系与单位契约。

## 1. 国际单位制（SI）

| 物理量 | 单位 | 说明 |
| :--- | :--- | :--- |
| 长度 / 位置 / 腿长 | `m` | 车轮半径 $R_w = 0.042\ \text{m}$（`0.041997 m`） |
| 质量 | `kg` | 整车总质量 $M \approx 4.146\ \text{kg}$ |
| 时间 / 周期 | `s` | MuJoCo 物理步长 `dt_sim = 0.001 s`（1 kHz） |
| 角度 | `rad` | 禁止在算法内部使用角度制 `deg` |
| 角速度 | `rad/s` | 禁止在算法内部使用 `rpm` |
| 力 / 力矩 | `N` / `N·m` | 关节输出端力矩 |
| 转动惯量 | `kg·m²` | — |

## 2. 车体坐标系（`base_link`）

严格遵循右手定则：
- **`+X`**：车体正前方
- **`+Y`**：车体正左侧（`left_thigh` 在 $y \approx +0.1065\ \text{m}$，`right_thigh` 在 $y \approx -0.1037\ \text{m}$）
- **`+Z`**：车体竖直向上

## 3. 姿态表示（四元数与欧拉角）

- **四元数顺序**：统一为 **`[w, x, y, z]`**（与 MuJoCo `imu_quat` 一致）。若实车 IMU SDK 输出 `[x, y, z, w]`，必须在 HAL 层转换后再填入 `SensorFrame`。
- **欧拉角顺序**：统一为内旋 **Z-Y-X**（`yaw`, `pitch`, `roll`）：
  - `yaw`（绕 `+Z`）：逆时针（车头向左转）为正。
  - `pitch`（绕 `+Y`）：**车头向下低头为正**，车头向上抬头为负。
  - `roll`（绕 `+X`）：车身向右倾倒为正，向左倾倒为负。
- **IMU 安装位姿（双 IMU 架构）**：
  - **底盘 IMU（`imu` site，挂于 `base_link`，DM-MC02 板载 `U18`）**：相对髋关节转轴前移 `+51.58 mm`、竖直向上 `+15.42 mm`（`base_link` 局部 `(+0.051580, 0.000000, +0.098233) m`），`+X` 前、`+Y` 左、`+Z` 上右手系，用于底盘 LQR 平衡控制。
  - **云台 IMU（`gimbal_imu` site，挂于 `pitch_link`）**：位于 `pitch_joint` 转轴正上方 `13.5 mm`、左右居中（`pitch_link` 局部 `(0, -0.005302, +0.0135) m`，对应整车中线 `Y = 0`），`+X` 向前、`+Z` 向上右手系，用于云台稳像与自瞄控制。

## 4. 关节旋转正方向与零点（`home`）

以下定义与 `slr_description/mjcf/slr_robot.xml` 严格一致：

| 驱动关节 | 旋转轴（局部） | 正转物理含义（右手定则） | 机械零点（`qpos = 0`） |
| :--- | :--- | :--- | :--- |
| `left_hip_joint` | `(0, 1, 0)` | 绕 `+Y` 正转（大腿顺着前倾方向摆动） | CAD 装配 `home` 姿态 |
| `left_crank_joint` | `(0, 1, 0)` | 绕 `+Y` 正转 | CAD 装配 `home` 姿态 |
| `left_wheel_joint` | `(0, 1, 0)` | 绕 `+Y` 正转 → **车轮向 `+X` 前进滚动** | 任意（连续旋转） |
| `right_hip_joint` | `(0, 1, 0)` | 与 `left_hip_joint` 同向（均绕 `+Y`） | CAD 装配 `home` 姿态 |
| `right_crank_joint` | `(0, 1, 0)` | 与 `left_crank_joint` 同向（均绕 `+Y`） | CAD 装配 `home` 姿态 |
| `right_wheel_joint` | `(0, 1, 0)` | 绕 `+Y` 正转 → **车轮向 `+X` 前进滚动** | 任意（连续旋转） |
| `yaw_joint` | `(0, 0, 1)` | 绕 `+Z` 正转（云台向左转） | 云台正对车体 `+X` |
| `pitch_joint` | `(0, 1, 0)` | 绕 `+Y` 正转（枪管向下压，限位 `[-0.60, +0.26] rad`） | 枪管水平 |

> **关键提醒**：实车左右腿电机通常镜像安装（物理轴向相反），因此实车右腿（或左腿）在 `slr_firmware/` HAL 层通常需要乘以 `-1` 符号因子，使 `slr_control/` 看到的左右关节**完全同向**。

## 5. 传感器数组顺序约定

`slr_control` 与 `slr_sim`、`slr_firmware` 统一使用以下 8 驱动关节索引顺序（`SlrActuatorIndex`）：

0. `LEFT_HIP` (`left_hip_motor`)
1. `LEFT_CRANK` (`left_crank_motor`)
2. `LEFT_WHEEL` (`left_wheel_motor`)
3. `RIGHT_HIP` (`right_hip_motor`)
4. `RIGHT_CRANK` (`right_crank_motor`)
5. `RIGHT_WHEEL` (`right_wheel_motor`)
6. `GIMBAL_YAW` (`yaw_motor`)
7. `GIMBAL_PITCH` (`pitch_motor`)

---
description: SLR 轮腿机器人项目工作区硬约束（Sim2Real 同构开发与定量验收规范）
---

# SLR Workspace Rules

本工作区目标：在 MuJoCo 4.2.0 中完成轮腿机器人（SLR）闭环控制调试，并无损迁移至实车嵌入式平台。所有代码、配置与分析必须严格遵守以下 5 条硬约束。

## 1. 统一国际单位与坐标系

- **严格 SI 单位制**：长度 `m`、质量 `kg`、时间 `s`、角度 `rad`、角速度 `rad/s`、线速度 `m/s`、力 `N`、力矩 `N·m`、惯量 `kg·m²`。严禁在接口层混用 `deg`、`mm`、`rpm`。
- **车体坐标系（`base_link`）**：前向 `+X`、左侧 `+Y`、竖直向上 `+Z`，严格遵循右手定则。
- **关节旋转正方向**：参见 `software/docs/conventions.md`。`slr_robot.xml` 中 6 个腿/轮驱动关节轴向均为 `axis="0 1 0"`（绕 `+Y` 右手定则：正转对应车轮向 `+X` 前滚、机身前倾/低头）；`yaw_joint` 绕 `+Z`；`pitch_joint` 绕 `+Y`。实车电机安装反向时，**必须在 HAL 硬件适配层做符号映射**，不得污染控制核心。
- **姿态表示**：
  - MuJoCo `imu_quat` 顺序为 `[w, x, y, z]`，跨库/跨语言传递时必须显式标注顺序。
  - 欧拉角统一采用内旋 Z-Y-X（`yaw` -> `pitch` -> `roll`），遵循右手定则。

## 2. 禁止擅自放宽物理极限与手改生成产物

- **禁止为了“让仿真站住”而放宽物理参数**：严禁私自调大 `ctrlrange` 电机力矩上限（Hip/Crank `±7 N·m`、Wheel `±3 N·m`、Yaw `±0.8 N·m`、Pitch `±0.3 N·m`），严禁给地面或关节增加不合理的粘滞阻尼（`damping`）、转动惯量（`armature`）、摩擦系数（`friction`），严禁修改 `gravity` 或擅自软化/硬化闭链 `connect` 约束的 `solref`/`solimp`。
- **单一数据源原则**：
  - 严禁直接手工修改 `software/slr_description/mjcf/slr_robot.xml`、`software/slr_description/urdf/slr_robot.urdf` 以及自动生成的控制参数头 `software/slr_control/src/generated/slr_robot_params_gen.h` 与 `software/slr_control/src/generated/slr_lqr_gains_gen.h`。
  - 任何经核实的机械/惯量/几何/硬件参数变更，必须按统一链路执行：`export_data.json`（或 `build_urdf_and_mjcf.py`）→ `software/slr_description/scripts/build_urdf_and_mjcf.py` → `software/slr_sim/generate_control_params.py` 重新生成，并用 `generate_control_params.py --check` 确认 C 头文件与模型严格同步。
  - 控制策略调参（速度上限、恢复/跳跃目标等）保存在人工维护的 `software/slr_control/src/internal/slr_params.h`，与自动生成的物理参数严格解耦。

## 3. 默认使用新版 MuJoCo Studio 与强制定量验收

- **默认可视化工具（新版 MuJoCo Studio 4.2.0）**：
  - 凡涉及 3D 可视化检查、模型体检或实时闭环演示，**必须默认使用新版 MuJoCo Studio 4.2.0**，不得无故退回旧版 `simulate.exe` 或旧版 `mujoco.viewer`（除非用户显式要求）。
  - 模型静态体检与碰撞体核查：使用 `software/slr_description/launch_mujoco_studio.bat`（`mujoco_studio.exe`）。
  - 闭环控制实时预览与交互调试：使用基于 `mujoco.studio.launch_passive` 的脚本（如 `software/slr_sim/run_viewer.py` / `software/slr_sim/launch_stand_demo.bat`）。
- **强制定量验收（Headless Verification）**：
  - 每次修改控制代码（`software/slr_control/`）或仿真环境/扰动逻辑（`software/slr_sim/`）后，**必须**在终端运行无头验收脚本（如 `software/slr_sim/verify_headless.py`，覆盖基础平衡、抗扰、延时、全姿态恢复含 `recovery_side`、原地/行进间跳远 `jump_forward` 及地形场景），输出定量指标 JSON 并生成波形图（PNG）供审阅。
- **必报定量指标**：
  1. 是否跌倒 / 失稳及存活时长
  2. 稳态机身俯仰/横滚倾角误差（RMS 与峰值）
  3. 各电机峰值力矩及其占 `ctrlrange` 上限的百分比（饱和率）
  4. 4 个闭链 `connect` 约束的最大位置残差（单位 `mm`）
  5. 腿长跟踪误差与轮子位置/速度漂移
- **豁免范围**：仅修改 Markdown 文档、注释、或纯格式化时无需运行无头仿真。

## 4. 修改核心算法前必须走 Planning 模式

- 凡涉及以下核心改动，**动代码前必须先产出书面实施计划（Implementation Plan）**，经用户确认后再实施：
  - 动力学方程、闭链正/逆运动学、VMC 雅可比推导
  - LQR 权重矩阵（`Q`/`R`）、腿长增益调度或拟合多项式
  - 状态估计器（EKF / 互补滤波 / 离地检测）
  - 控制状态机（FSM）状态定义与切换条件
  - 跨平台接口结构体（`SensorFrame` / `ControlCmd`）变更
- 仅修改绘图脚本、日志格式、构建配置或文档时可直接执行。

## 5. Sim2Real 代码隔离与确定性约束

- **零仿真依赖与模块化隔离**：`software/slr_control/` 使用嵌入式 C++20（禁用异常 `-fno-exceptions`、禁用 RTTI `-fno-rtti` / `/GR-`，仅依赖标准库/静态数学库，MSVC `/W4` 零警告，对外保留 `extern "C"` ABI 供 Python 仿真与 C 固件调用），严禁 `#include <mujoco/...>`、严禁 Python 依赖、严禁在控制循环内进行动态内存分配（`malloc`/`new`）或阻塞 I/O。控制核心按职责拆分为顶层入口 `controller.cpp` 与独立子控制器（`balance_ctrl.cpp`、`jump_ctrl.cpp`、`recovery_ctrl.cpp`、`climb_ctrl.cpp`、`gimbal_ctrl.cpp`），各子模块维护独立静态子状态结构体，避免将新逻辑堆回单体文件。
- **跨语言 ABI 安全约束**：`software/slr_sim/slr_bridge.py` 必须通过 `slr_controller_state_size()` 分配不透明 C 状态缓冲，并通过 `slr_controller_get_telemetry()` 读取稳定遥测结构体 `SlrControllerTelemetry`。严禁在 Python ctypes 中逐字段手工镜像内部 `SlrControllerState`，防止内部状态增删导致内存越界或偏移错位。
- **禁止“上帝视角”真值反馈**：控制器只能读取与实车等价的观测数据（机身 IMU 四元数/角速度/加速度 + 8 个驱动关节编码器位置/速度）。MuJoCo 的 `qpos`/`qvel` 世界坐标真值仅可用于 `software/slr_sim/` 中的离线评分与画图，严禁流入 `software/slr_control/`。
- **外部参考仓库隔离**：`references/` 目录已纳入 `.gitignore`，仅供本地对照学习，严禁直接照搬外部代码或将其纳入主仓库版本控制。

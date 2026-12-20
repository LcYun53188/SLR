# SLR — 轮腿机器人（Wheeled-Legged Robot）

本仓库为 **SLR（串联闭链轮腿机器人）** 的一体化工程工作区，包含 **机械 CAD（`cad/`）** 与 **仿真控制软件（`software/`）** 两大部分，目标是在 **MuJoCo 4.2.0** 中完成闭环控制与定量验证，并无损迁移至实车嵌入式平台（DM-MC02 + DM-J4310 / DM-J3507）。

## 目录结构

```text
SLR/
├── cad/                    # 原始 SolidWorks / STEP 三维模型（通过 GitHub Releases 分发，详见 cad/README.md）
├── software/               # 机器人描述、纯 C11 控制核心、MuJoCo 仿真验证与接口文档
│   ├── slr_description/    # URDF / MJCF 模型、无损网格与生成脚本
│   ├── slr_control/        # 零依赖纯 C11 闭环控制核心（运动学 / VMC / 状态估计 / LQR / FSM）
│   ├── slr_sim/            # MuJoCo Studio 4.2.0 实时预览、无头定量验收与 LQR 增益拟合
│   └── docs/               # 坐标系、单位约定与硬件参数映射表
├── AGENTS.md               # Sim2Real 同构开发与定量验收硬约束
└── README.md
```

## 机器人核心参数

- **整车质量**：约 `4.146 kg`（17 个连杆，22 DOF）
- **腿部机构**：左右双腿各含 2 组闭链约束（4 个 `connect` 约束）
- **执行器配置（8 自由度驱动）**：
  - 腿部关节：`left/right_hip_motor`、`left/right_crank_motor`（DM-J4310-2EC，峰值 `±7.0 N·m`）
  - 车轮驱动：`left/right_wheel_motor`（DM-J3507-2EC，峰值 `±3.0 N·m`，轮半径 `0.042 m`）
  - 双轴云台：`yaw_motor`（`±0.8 N·m`）、`pitch_motor`（`±0.3 N·m`）
- **双 IMU 架构**：底盘 IMU（`base_link`）+ 云台 IMU（`pitch_link`），控制频率 `1000 Hz`

## 获取 CAD 模型

原始 SolidWorks 装配体与零件体积较大（约 1.3 GB），未直接纳入 Git 历史。请前往 **[GitHub Releases](https://github.com/LcYun53188/SLR/releases)** 下载对应版本的 3 个独立压缩包并解压至 `cad/` 目录，详见 [cad/README.md](cad/README.md)。

> 仅运行 MuJoCo 仿真与控制算法**无需**下载 CAD 压缩包，仿真所需的网格文件已直接包含在 `software/slr_description/meshes/` 中。

## 快速开始（仿真与控制）

详细的编译、环境配置、MuJoCo Studio 4.2.0 实时交互演示与无头定量验收流程，请参见 **[software/README.md](software/README.md)**。

# SLR Software — 仿真与 Sim2Real 控制软件

本目录包含 SLR 轮腿机器人的全部软件、模型描述、闭环控制算法与验证工具链，遵循 **Sim2Real 代码同构隔离**原则。

## 模块划分

| 目录 | 职责 | 依赖要求 |
| :--- | :--- | :--- |
| [`slr_description/`](slr_description/README.md) | 单一数据源 `export_data.json`、URDF/MJCF 生成脚本、仿真网格（`.STL`/`.obj`）及 MuJoCo Studio 启动脚本 | 无控制依赖 |
| `slr_control/` | 嵌入式 C++20 闭环控制核心（闭链正/逆运动学、VMC、状态估计、变腿长 LQR、状态机与云台稳像，保留 `extern "C"` ABI），可直接复用于实车固件 | **零仿真依赖**（禁异常/RTTI，无动态内存分配） |
| [`slr_firmware/`](slr_firmware/README.md) | DM-MC02（STM32H723VGT6）C++20 固件工程骨架（`arm-none-eabi` CMake/Ninja 工具链、OpenOCD 配置与 HAL 桥接层） | 仅用于实车嵌入式构建与烧录 |
| [`slr_sim/`](slr_sim/README.md) | Python + MuJoCo 4.2.0 仿真壳、ctypes C11 桥接、MuJoCo Studio 实时交互界面、无头定量验收与 LQR 增益拟合 | 仅用于仿真与离线评估，不进入实车 |
| `docs/` | [坐标系与单位约定](docs/conventions.md)、[硬件与物理参数映射表](docs/hardware_map.md) | 跨仿真与实车的唯一接口契约 |

## 快速开始

### 1. 编译纯 C11 控制核心（`slr_control.dll`）

在 Windows 下直接运行批处理脚本（或使用 CMake 构建静态库）：

```powershell
# 编译仿真用动态库 software/slr_control/build/slr_control.dll
.\software\slr_control\build_dll.bat
```

### 2. 配置 Python 仿真环境（一次性）

```powershell
uv venv software\slr_sim\.venv
uv pip install --python software\slr_sim\.venv mujoco numpy matplotlib
```

### 3. 运行无头定量验收（Headless Verification）

```powershell
# 基础物理与闭链残差体检
.\software\slr_sim\.venv\Scripts\python.exe software\slr_sim\check_model_physics.py

# 闭环控制全场景定量验收（输出 JSON 指标与 PNG 波形至 software/slr_sim/results/）
.\software\slr_sim\.venv\Scripts\python.exe software\slr_sim\verify_headless.py
```

### 4. 在 MuJoCo Studio 4.2.0 中实时交互预览

- **闭环控制实时演示**：双击或运行 `software\slr_sim\launch_stand_demo.bat`（基于 `mujoco.studio.launch_passive` 驱动 `slr_control.dll`）
- **模型静态体检与碰撞体核查**：运行 `software\slr_description\launch_mujoco_studio.bat`

## 开发规范要点

- 严格使用 **SI 国际单位制**与车体右手坐标系（前 `+X`、左 `+Y`、上 `+Z`），四元数顺序统一为 `[w, x, y, z]`，详见 [docs/conventions.md](docs/conventions.md)。
- 禁止手工修改生成的 `slr_robot.xml` / `slr_robot.urdf`，参数变更必须通过 `slr_description/config/export_data.json` 或 `build_urdf_and_mjcf.py` 重新生成。
- `slr_control/` 严禁引入任何 MuJoCo / Python 依赖或使用仿真世界坐标真值，仅允许使用与实车等价的 IMU 与关节编码器观测。

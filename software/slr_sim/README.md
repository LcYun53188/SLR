# SLR Simulation & Headless Verification (`slr_sim`)

本目录用于 MuJoCo 无头定量验收、扰动压测以及与 `slr_control/` 的联调，**不进入实车固件**。

## 工具分工

- **可视化与实时交互（默认：新版 MuJoCo Studio 4.2.0）**：
  - 模型静态体检：`..\slr_description\launch_mujoco_studio.bat`（`mujoco_studio.exe`）。
  - 闭环实时预览：`launch_stand_demo.bat`（基于 `mujoco.studio.launch_passive`，运行 C11 `slr_control.dll`）。
- **无头定量验收**：运行本目录下的 Python 脚本，输出 JSON 指标与 PNG 波形图至 `results/`。

## 环境准备（一次性）

```powershell
# 推荐在 slr_sim/.venv 中安装独立仿真环境
uv venv e:\TUP\SLR\slr_sim\.venv
uv pip install --python e:\TUP\SLR\slr_sim\.venv mujoco numpy matplotlib
```

## 常用命令

```powershell
# Phase 1: 模型物理体检（编译校验 + 速度基准 + 零力矩开环闭链残差检查）
python e:\TUP\SLR\slr_sim\check_model_physics.py
```

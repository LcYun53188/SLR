---
name: slr-headless-verify
description: >-
  Run headless MuJoCo verification for the SLR wheeled-legged robot, compute
  quantitative KPIs (attitude error, torque saturation, closed-loop residual,
  leg-length tracking, fall detection), and export waveform PNG plots for review.
  Use after any modification to slr_control/ or slr_sim/ or slr_description/.
---

# SLR Headless Verification Workflow

每次修改控制算法、仿真壳或 MJCF 模型后，按本流程执行定量验收。

## 1. 运行前检查

1. 确认未私自修改 `software/slr_description/mjcf/slr_robot.xml` 中的 `ctrlrange`、`damping`、`armature`、`friction`、`gravity` 及 `solref`/`solimp`。
2. 确认 Python 环境中已安装 `mujoco` 与 `numpy`、`matplotlib`。若当前默认 Python 缺少 `mujoco`，优先使用项目虚拟环境（如 `software/slr_sim/.venv`）或提示用户安装 `mujoco` Python 包。

## 2. 执行无头验收

- **基础物理体检（开环/零力矩/自由落体与闭链检查）**：
  ```powershell
  python e:\TUP\SLR\software\slr_sim\check_model_physics.py
  ```
- **闭环控制定量验收**（当 `verify_headless.py` 就绪后）：
  ```powershell
  python e:\TUP\SLR\software\slr_sim\verify_headless.py --scenario stand --duration 5.0
  ```

## 3. 必须汇总并向用户汇报的定量指标

| 指标 | 说明 | 参考验收基线（按阶段收紧） |
| :--- | :--- | :--- |
| `survived` / `duration_s` | 是否跌倒（`|pitch|` 或 `|roll| > 0.8 rad` 或机身触地） | 全程不跌倒 |
| `pitch_rms_rad` / `pitch_max_rad` | 稳态机身俯仰误差 | 稳态 RMS `< 0.03 rad` |
| `roll_rms_rad` / `roll_max_rad` | 稳态机身横滚误差 | 稳态 RMS `< 0.03 rad` |
| `peak_torque_ratio` | 各电机 `max(|tau|) / ctrlrange_max` | 稳态 `< 70%`，瞬态无持续饱和 |
| `max_loop_residual_mm` | 4 个闭链 `connect` 约束最大位置残差 | `< 0.5 mm`（超过 `2 mm` 判为数值穿帮） |
| `leg_length_rms_m` | 左右腿长跟踪误差（闭环阶段） | `< 0.005 m` |
| `wheel_drift_m` | 定点站立时轮子位移漂移（闭环阶段） | `< 0.05 m` |

## 4. 产物输出与审阅

- 所有定量 JSON 报告和 PNG 波形图统一输出至 `e:\TUP\SLR\software\slr_sim\results\`。
- 回复用户时必须附上指标摘要表，以及生成的 JSON / PNG 文件链接。
- 若需肉眼检查 3D 运动姿态或碰撞体，提示用户通过 `software\slr_description\launch_mujoco_studio.bat` 在 MuJoCo Studio 中核查。

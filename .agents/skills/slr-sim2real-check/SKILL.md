---
name: slr-sim2real-check
description: >-
  Pre-deployment Sim2Real readiness checklist before flashing slr_control/ to
  the real SLR robot hardware (e.g., DM-MC02 + DM-J4310 / DM-J3507 motors).
  Use when preparing to migrate a controller from MuJoCo to real hardware or
  modifying hardware interfaces.
---

# SLR Sim2Real Migration Checklist

在将 `slr_control/` 迁移或更新至实车固件（`slr_firmware/`）前，逐项核查以下清单，任何一项未通过均不得直接着地通电测试。

## 1. 符号与零点核对（对照 `software/docs/conventions.md` 与 `software/docs/hardware_map.md`）

- [ ] **IMU 轴向与四元数顺序**：实车 IMU 输出已转换为车体坐标系（前 `+X`、左 `+Y`、上 `+Z`），四元数顺序为 `[w, x, y, z]`，静止水平时 `acc_z ≈ +9.81 m/s²`。
- [ ] **8 电机方向映射**：悬空单电机微力矩（`< 0.2 N·m`）点动验证，正指令与 [slr_robot.xml](file:///e:/TUP/SLR/software/slr_description/mjcf/slr_robot.xml) 的 `axis` 旋转方向一致。
- [ ] **机械零点偏置**：上电标定姿态与 `home` keyframe（`qpos = 0`）机械位姿一致，零点偏置仅在 HAL 层扣除。

## 2. 控制代码嵌入式安全检查

- [ ] `slr_control/` 无任何 MuJoCo、Python、POSIX/Windows 头文件依赖。
- [ ] 控制主循环 `slr_control_step()` 内无 `malloc`/`free`/`new`/`delete`、无 `printf`、无未保护的除零/NaN 传播。
- [ ] 所有输出力矩均在控制核心出口和 HAL 出口做双重 `clamp`，不超出硬件额定/峰值安全包络。
- [ ] 已验证看门狗/急停逻辑：遥控器离线、IMU 超时、倾角超限（如 `|pitch| > 0.7 rad`）时立即输出零力矩并切入 `SAFE_STOP`。

## 3. 仿真鲁棒性回归（上车前必须通过）

- [ ] 控制周期与实车一致（如 `500 Hz` 或 `1000 Hz`），并已通过 `1~2 ms` 延迟测试。
- [ ] 已通过质量/质心 ±15% 摄动与外力推搡无头验收。

## 4. 实车分步上电规程

1. **空载读数**：电机失能，手掰各关节与摇晃机身，核对编码器与 IMU 曲线符号与量纲。
2. **吊装闭环**：机器人离地吊起，仅开启运动学 + VMC，验证腿部伸缩方向与柔顺性。
3. **吊装 LQR**：轻推车轮与倾倒机身，核对轮毂电机反推方向正确（车头前倾时轮子向前 `+X` 加速）。
4. **限幅着地**：将峰值力矩软限幅降至 40%~50%，保留物理保护绳，原地站立验收后再逐步放开。

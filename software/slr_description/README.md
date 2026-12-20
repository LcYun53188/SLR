# SLR Robot Description (`slr_description`)

轮腿机器人（SLR）URDF 与 MuJoCo（MJCF）模型包，已适配 **MuJoCo 4.2.0**（`E:\Program Files\mujoco-4.2.0`）。

## 目录结构

```text
slr_description/
├── urdf/
│   └── slr_robot.urdf          # URDF 模型（含 <mujoco> 编译扩展标签，可直接导入 MuJoCo）
├── mjcf/
│   ├── slr_robot.xml           # 完整 MJCF 模型（含 4 个腿部闭链约束、8 个电机、IMU/关节传感器与 home keyframe）
│   └── scene.xml               # MuJoCo 完整仿真场景（含地面、灯光、天空盒与相机视角）
├── meshes/                     # 无损网格（base_link/pitch_link 为无损 OBJ 以绕过 MuJoCo STL 200k 面限制，其余为无损 STL；yaw_link 已剔除重复的 pitch 部件）
├── meshes_raw/                 # 原始 SolidWorks 导出高模 STL 备份
├── config/
│   └── export_data.json        # 从 SolidWorks 导出的连杆坐标系、惯性张量与闭链锚点数据（已修正 yaw_link 质量与惯量）
├── scripts/
│   ├── build_urdf_and_mjcf.py  # 由 config/export_data.json 一键重新生成 URDF 与 MJCF
│   └── prepare_meshes.py       # 网格无损转换（STL->OBJ）与 yaw/pitch 去重脚本
├── launch_mujoco.bat           # 一键在 MuJoCo 4.2.0 Simulate 中打开 scene.xml
└── launch_mujoco_studio.bat    # 一键在 MuJoCo 4.2.0 Studio 中打开 scene.xml
```

## 模型参数概览

- **总质量**：约 `4.146 kg`（17 个连杆，全部惯性张量已验证正定且满足三角不等式）
- **自由度**：22 DOF（`base_link` 6 自由度 `freejoint` + 16 个旋转关节）
- **闭链约束（MJCF）**：每条腿 2 个 `connect` 等式约束（`left_loop1`, `left_loop2`, `right_loop1`, `right_loop2`）
  > 注：标准 URDF 不支持闭链约束，因此物理仿真推荐直接加载 `mjcf/scene.xml` 或 `mjcf/slr_robot.xml`。
- **执行器（8 个力矩电机，按实际硬件规格标定）**：
  - 左腿：`left_hip_motor` (±7 Nm, DM-J4310-2EC V1.1 10:1 + 链轮 1:1), `left_crank_motor` (±7 Nm), `left_wheel_motor` (±3 Nm, DM-J3507-2EC 7:1)
  - 右腿：`right_hip_motor` (±7 Nm), `right_crank_motor` (±7 Nm), `right_wheel_motor` (±3 Nm)
  - 云台：`yaw_motor` (±0.8 Nm, GM3510 + 2:1 直齿减速), `pitch_motor` (±0.3 Nm, MS3008v2/云台机构)
- **传感器**：
  - 机身 IMU（挂在 `base_link` 的 `imu` site）：`imu_quat`、`imu_gyro`、`imu_acc`
  - 8 个驱动关节的位置与速度编码器：`*_pos`、`*_vel`

## 在 MuJoCo 4.2.0 中导入与运行

- **双击启动**：运行 `launch_mujoco.bat`（经典 Simulate）或 `launch_mujoco_studio.bat`（MuJoCo Studio）
- **命令行验证编译**：
  ```powershell
  & "E:\Program Files\mujoco-4.2.0\bin\compile.exe" "e:\TUP\SLR\slr_description\mjcf\scene.xml" "scene.mjb"
  ```
- **命令行重新生成 URDF / MJCF**：
  ```powershell
  python scripts\build_urdf_and_mjcf.py
  ```

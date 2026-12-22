# SLR Firmware — DM-MC02 (STM32H723VGT6) C++20 工程

本目录为 SLR 轮腿机器人的实车嵌入式固件工程，目标主控为 **DM-MC02（STM32H723VGT6，Cortex-M7 550 MHz，双精度 FPU `fpv5-d16`）**，通过 CMake 直接复用 `../slr_control`（C++20 零依赖控制核心）。

## 1. 推荐工具链安装（Windows）

建议安装以下工具并加入系统 `PATH`（或直接安装 ST 官方 **STM32CubeCLT**，已内置 Arm GNU Toolchain、CMake、Ninja 与 STM32CubeProgrammer）：

1. **Arm GNU Toolchain**（`arm-none-eabi-gcc` / `arm-none-eabi-g++` 13.x）
2. **CMake**（>= 3.22）与 **Ninja**
3. **OpenOCD**（用于 DAPLink / ST-Link / J-Link 烧录与 GDB 在线调试）
   - 若使用 J-Link 原生调试，可额外安装 **SEGGER J-Link Software Pack**（`JLinkGDBServerCL.exe`）
4. **VS Code 扩展**（仓库 `.vscode/extensions.json` 已预置推荐列表）：
   - `ms-vscode.cpptools`
   - `ms-vscode.cmake-tools`
   - `marus25.cortex-debug`

## 2. 对接 STM32CubeMX 工程

1. 在 STM32CubeMX 中配置 DM-MC02（`STM32H723VGT6`）的 FDCAN、SPI（BMI088）、UART（遥控器/裁判系统）、TIM（1 kHz 控制周期）与 FreeRTOS。
2. 在 **Project Manager → Project → Toolchain / IDE** 中选择 **`CMake`**，将工程生成至 `software/slr_firmware/`。
3. 生成后目录中会出现 `cmake/stm32cubemx/CMakeLists.txt` 与 `STM32H723VGTX_FLASH.ld`，`software/slr_firmware/CMakeLists.txt` 会自动将其纳入构建并生成 `slr_firmware.elf` / `.hex` / `.bin`。
4. 在 CubeMX 生成的 `main.c` 或 1 kHz 控制任务中调用 `extern "C"` 接口：
   - `slr_firmware_init(0.001);`
   - `slr_firmware_tick_1khz(&sensor, &user_cmd, raw_torque_nm, &cmd);`

## 3. 编译、烧录与调试（VS Code）

- **编译**：在 VS Code 中运行任务 `STM32: Build (Debug)` 或 `STM32: Build (RelWithDebInfo)`，或在终端执行：
  ```powershell
  cmake --preset stm32-relwithdebinfo -S software/slr_firmware
  cmake --build --preset stm32-relwithdebinfo
  ```
- **一键烧录**：在 VS Code 按 `Ctrl+Shift+P` → `Tasks: Run Task`，选择对应烧录器：
  - `STM32: Flash (DAPLink / OpenOCD)`
  - `STM32: Flash (ST-Link / OpenOCD)`
  - `STM32: Flash (J-Link / OpenOCD)`
- **在线断点调试**：在 VS Code 左侧 **Run and Debug** 面板中选择：
  - `STM32 Debug (DAPLink / OpenOCD)`
  - `STM32 Debug (ST-Link / OpenOCD)`
  - `STM32 Debug (J-Link / JLinkGDBServer)`
  - `STM32 Debug (J-Link / OpenOCD)`

> 上车前请务必先完成 `.agents/skills/slr-sim2real-check/SKILL.md` 中的全部检查项，并将 `ActuatorCalibration::soft_torque_scale` 设为 `0.4~0.5` 做首次限幅着地测试。

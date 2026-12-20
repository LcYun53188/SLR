@echo off
setlocal
if defined MUJOCO_HOME (
    set "MUJOCO_DIR=%MUJOCO_HOME%"
) else (
    set "MUJOCO_DIR=E:\Program Files\mujoco-4.2.0"
)
if "%MUJOCO_DIR:~-1%"=="\" set "MUJOCO_DIR=%MUJOCO_DIR:~0,-1%"

set "MUJOCO_BIN=%MUJOCO_DIR%\bin\simulate.exe"
set "SCENE_XML=%~dp0mjcf\scene.xml"

if not exist "%MUJOCO_BIN%" (
    echo [ERROR] MuJoCo simulate.exe not found at: %MUJOCO_BIN%
    echo         Please set MUJOCO_HOME or install MuJoCo to E:\Program Files\mujoco-4.2.0
    pause
    exit /b 1
)

echo Launching MuJoCo Simulate (%MUJOCO_BIN%) with %SCENE_XML% ...
start "" "%MUJOCO_BIN%" "%SCENE_XML%"

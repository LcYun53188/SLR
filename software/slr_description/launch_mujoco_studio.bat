@echo off
setlocal
if defined MUJOCO_HOME (
    set "MUJOCO_DIR=%MUJOCO_HOME%"
) else (
    set "MUJOCO_DIR=E:\Program Files\mujoco-4.2.0"
)
if "%MUJOCO_DIR:~-1%"=="\" set "MUJOCO_DIR=%MUJOCO_DIR:~0,-1%"

set "MUJOCO_STUDIO=%MUJOCO_DIR%\bin\mujoco_studio.exe"
set "SCENE_XML=%~dp0mjcf\scene.xml"

if not exist "%MUJOCO_STUDIO%" (
    echo [ERROR] MuJoCo Studio not found at: %MUJOCO_STUDIO%
    echo         Please set MUJOCO_HOME or install MuJoCo to E:\Program Files\mujoco-4.2.0
    pause
    exit /b 1
)

echo Launching MuJoCo Studio (%MUJOCO_STUDIO%) with %SCENE_XML% ...
start "" "%MUJOCO_STUDIO%" "%SCENE_XML%"

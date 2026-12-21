@echo off
setlocal
set "VENV_PY=%~dp0.venv\Scripts\python.exe"
if not exist "%VENV_PY%" (
    echo [ERROR] Python venv not found at: %VENV_PY%
    pause
    exit /b 1
)
"%VENV_PY%" "%~dp0run_viewer.py" --scene terrain %*
if errorlevel 1 pause

@echo off
setlocal
set "ROOT=%~dp0"
set "OUT_DIR=%ROOT%build"
if not exist "%OUT_DIR%" mkdir "%OUT_DIR%"

set "VCVARS="
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if exist "%VSWHERE%" (
    for /f "usebackq tokens=*" %%I in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        if exist "%%I\VC\Auxiliary\Build\vcvars64.bat" (
            set "VCVARS=%%I\VC\Auxiliary\Build\vcvars64.bat"
        )
    )
)

if not defined VCVARS (
    for %%P in (
        "C:\Program Files (x86)\Microsoft Visual Studio\18\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
        "C:\Program Files\Microsoft Visual Studio\18\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
        "C:\Program Files\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
        "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
        "D:\Microsoft\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
        "C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
    ) do (
        if exist %%~P (
            set "VCVARS=%%~P"
            goto :found_vc
        )
    )
)

if not defined VCVARS (
    echo [ERROR] Could not locate vcvars64.bat for MSVC x64.
    exit /b 1
)

:found_vc
call "%VCVARS%" >nul
if errorlevel 1 exit /b 1

cl.exe /nologo /O2 /W4 /std:c++20 /GR- /LD /DSLR_BUILD_DLL ^
    /I"%ROOT%include" /I"%ROOT%src" ^
    "%ROOT%src\core\kinematics.cpp" "%ROOT%src\core\lqr.cpp" "%ROOT%src\core\controller.cpp" ^
    "%ROOT%src\estimation\estimator.cpp" "%ROOT%src\estimation\leso.cpp" ^
    "%ROOT%src\controllers\gimbal_ctrl.cpp" "%ROOT%src\controllers\jump_ctrl.cpp" ^
    "%ROOT%src\controllers\balance_ctrl.cpp" "%ROOT%src\controllers\recovery_ctrl.cpp" ^
    "%ROOT%src\controllers\climb_ctrl.cpp" "%ROOT%src\safety\power_limiter.cpp" ^
    /Fo"%OUT_DIR%\\" ^
    /Fe"%OUT_DIR%\slr_control.dll"
if errorlevel 1 exit /b 1

echo [OK] Built %OUT_DIR%\slr_control.dll (C++20)
exit /b 0

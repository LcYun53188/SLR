@echo off
setlocal
set "ROOT=%~dp0"
set "OUT_DIR=%ROOT%build"
if not exist "%OUT_DIR%" mkdir "%OUT_DIR%"

set "VCVARS="
for %%P in (
    "C:\Program Files\Microsoft Visual Studio\18\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
    "C:\Program Files\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
    "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
    "C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
) do (
    if exist %%~P (
        set "VCVARS=%%~P"
        goto :found_vc
    )
)

echo [ERROR] Could not locate vcvars64.bat for MSVC x64.
exit /b 1

:found_vc
call "%VCVARS%" >nul
if errorlevel 1 exit /b 1

cl.exe /nologo /O2 /W4 /std:c11 /LD /DSLR_BUILD_DLL ^
    /I"%ROOT%include" /I"%ROOT%src" ^
    "%ROOT%src\kinematics.c" "%ROOT%src\lqr.c" "%ROOT%src\leso.c" "%ROOT%src\estimator.c" ^
    "%ROOT%src\gimbal_ctrl.c" "%ROOT%src\jump_ctrl.c" "%ROOT%src\balance_ctrl.c" ^
    "%ROOT%src\recovery_ctrl.c" "%ROOT%src\climb_ctrl.c" "%ROOT%src\controller.c" ^
    /Fo"%OUT_DIR%\\" ^
    /Fe"%OUT_DIR%\slr_control.dll"
if errorlevel 1 exit /b 1

echo [OK] Built %OUT_DIR%\slr_control.dll
exit /b 0

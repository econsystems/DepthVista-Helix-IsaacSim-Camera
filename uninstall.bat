@echo off
REM ---------------------------------------------------------------------------
REM e-con DepthVista Helix iToF - Isaac Sim uninstaller (Windows)
REM
REM Reverts everything build.bat did:
REM   - removes its dependency lines from the Full app .kit files (other extensions' lines stay),
REM   - removes both extensions from <isaac>\extsUser.
REM Same Isaac-Sim detection as build.bat: env -> common locations -> ask.
REM
REM Usage:  uninstall.bat   (or)   set ISAACSIM_PATH=C:\path\to\isaacsim ^& uninstall.bat
REM ---------------------------------------------------------------------------
setlocal enabledelayedexpansion
set "SCRIPT_DIR=%~dp0"
if "%SCRIPT_DIR:~-1%"=="\" set "SCRIPT_DIR=%SCRIPT_DIR:~0,-1%"
if not defined EXT_NAMES set "EXT_NAMES=econ.itof.menu econ.itof.ros"

REM ── Locate Isaac Sim: env wins; otherwise list every install found and ask which
REM    one when there is more than one (same picker as build.bat).
if not defined ISAACSIM_PATH if defined ISAAC_SIM_PATH set "ISAACSIM_PATH=%ISAAC_SIM_PATH%"
set "COUNT=0"
if not defined ISAACSIM_PATH (
    for %%D in (
        "%LOCALAPPDATA%\ov\pkg\isaac-sim-*"
        "%LOCALAPPDATA%\ov\pkg\isaac_sim-*"
        "%USERPROFILE%\isaacsim"
        "%USERPROFILE%\isaac-sim"
        "%USERPROFILE%\Downloads\isaacsim*"
        "%USERPROFILE%\Downloads\isaac-sim*"
        "C:\isaacsim"
        "C:\isaac-sim"
    ) do (
        for /d %%P in (%%~D) do if exist "%%~P\isaac-sim.bat" call :add_install "%%~P"
        if exist "%%~D\isaac-sim.bat" call :add_install "%%~D"
    )
    if !COUNT! EQU 1 set "ISAACSIM_PATH=!INSTALL_1!"
    if !COUNT! GTR 1 (
        echo [INFO] Found !COUNT! Isaac Sim installs:
        for /l %%I in (1,1,!COUNT!) do call :list_one %%I
        set /p "SEL=Uninstall from which one? [1-!COUNT!], or blank to abort: "
        if not defined SEL echo [ERROR] Aborted. & exit /b 1
        for /l %%I in (1,1,!COUNT!) do if "!SEL!"=="%%I" set "ISAACSIM_PATH=!INSTALL_%%I!"
        if not defined ISAACSIM_PATH echo [ERROR] Invalid choice: !SEL! & exit /b 1
    )
)

:ask_isaac
if defined ISAACSIM_PATH if exist "%ISAACSIM_PATH%\isaac-sim.bat" goto :have_isaac
echo [WARN] Isaac Sim not auto-detected.
set "ISAACSIM_PATH="
set /p "ISAACSIM_PATH=Enter the Isaac Sim folder (contains isaac-sim.bat), or blank to abort: "
if not defined ISAACSIM_PATH echo [ERROR] Aborted - no Isaac Sim path given. & exit /b 1
if not exist "%ISAACSIM_PATH%\isaac-sim.bat" echo [ERROR] No isaac-sim.bat in "%ISAACSIM_PATH%". & goto :ask_isaac

:have_isaac
call :isaac_ver "%ISAACSIM_PATH%"
echo [INFO] Using Isaac Sim at: %ISAACSIM_PATH%   Isaac Sim !RESULT_VER!

REM Revert each extension
set "PYEXE="
where py  >nul 2>&1 && set "PYEXE=py"
if not defined PYEXE ( where python >nul 2>&1 && set "PYEXE=python" )
for %%N in (%EXT_NAMES%) do (
    if defined PYEXE (
        "!PYEXE!" "%SCRIPT_DIR%\scripts\patch_kit.py" "%ISAACSIM_PATH%\apps" "%%N" --uninstall || echo [WARN] Could not restore .kit files for %%N.
    ) else (
        echo [ERROR] python not found - cannot restore .kit files automatically.
    )
    if exist "%ISAACSIM_PATH%\extsUser\%%N" rmdir /s /q "%ISAACSIM_PATH%\extsUser\%%N"
    echo [INFO] Removed %ISAACSIM_PATH%\extsUser\%%N
)

echo.
echo [SUCCESS] e-con DepthVista Helix removed.
echo   Re-install anytime with build.bat
exit /b 0

:add_install
REM %1 = install path; append to INSTALL_<n> if not already present (dedupe)
set "_p=%~1"
for /l %%I in (1,1,!COUNT!) do if /i "!INSTALL_%%I!"=="!_p!" goto :eof
set /a COUNT+=1
set "INSTALL_!COUNT!=!_p!"
goto :eof

:list_one
REM %1 = index; print "  <n>) <path>   Isaac Sim <version>"
call :isaac_ver "!INSTALL_%~1!"
echo   %~1) !INSTALL_%~1!   Isaac Sim !RESULT_VER!
goto :eof

:isaac_ver
REM %1 = install path; sets RESULT_VER from its VERSION file (trimmed at '+')
set "RESULT_VER="
if exist "%~1\VERSION" for /f "usebackq delims=" %%V in ("%~1\VERSION") do if not defined RESULT_VER set "RESULT_VER=%%V"
if defined RESULT_VER for /f "tokens=1 delims=+" %%A in ("!RESULT_VER!") do set "RESULT_VER=%%A"
goto :eof

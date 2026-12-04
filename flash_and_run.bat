@echo off
setlocal EnableExtensions EnableDelayedExpansion
title SpineSense - BGK-RA6E2 Flash and 3D Viewer

set "ROOT_DIR=%~dp0"
set "HEX_FILE=%ROOT_DIR%e2studio\Debug\sci_i2c_master_ek_ra6e2_ep.hex"
set "VIEWER_DIR=%ROOT_DIR%spine_viewer"
set "VENV_PY=%ROOT_DIR%.venv\Scripts\python.exe"
set "SKIP_FLASH=0"
if /I "%~1"=="--no-flash" set "SKIP_FLASH=1"

echo ========================================================================
echo   SpineSense - BGK-RA6E2 3-MPU 29-Joint Spine Monitor
echo ========================================================================
echo.

if "%SKIP_FLASH%"=="1" (
    echo [1/3] Skipping flash ^(--no-flash^).
    goto :setup_python
)

if not exist "%HEX_FILE%" (
    echo [ERROR] Firmware HEX not found: "%HEX_FILE%"
    pause
    exit /b 1
)

set "JLINK_EXE="
for /d %%D in ("C:\Program Files\SEGGER\JLink*") do (
    if exist "%%~D\JLink.exe" set "JLINK_EXE=%%~D\JLink.exe"
)
if not defined JLINK_EXE (
    for /d %%D in ("C:\Program Files (x86)\SEGGER\JLink*") do (
        if exist "%%~D\JLink.exe" set "JLINK_EXE=%%~D\JLink.exe"
    )
)
if not defined JLINK_EXE (
    for %%P in (JLink.exe) do set "JLINK_EXE=%%~$PATH:P"
)

if not defined JLINK_EXE (
    echo [ERROR] SEGGER JLink.exe not found!
    echo Install SEGGER J-Link Software Pack from: https://www.segger.com/downloads/jlink/
    pause
    exit /b 1
)

echo [1/3] Flashing BGK-RA6E2 via "%JLINK_EXE%"...
set "JLINK_CMD=%TEMP%\spinesense_flash_%RANDOM%.jlink"
(
    echo r
    echo h
    echo loadfile "%HEX_FILE%"
    echo r
    echo g
    echo q
) > "%JLINK_CMD%"

"%JLINK_EXE%" -device R7FA6E2BB -if SWD -speed 4000 -autoconnect 1 -CommandFile "%JLINK_CMD%"
set "FLASH_ERR=%ERRORLEVEL%"
del /q "%JLINK_CMD%" >nul 2>&1

if not "%FLASH_ERR%"=="0" (
    echo.
    echo [ERROR] Flashing failed ^(code %FLASH_ERR%^). Check USB cable and board power.
    pause
    exit /b %FLASH_ERR%
)
echo [OK] Firmware flashed and MCU running.
timeout /t 2 /nobreak >nul

:setup_python
echo.
echo [2/3] Checking Python environment...
set "PY_EXE="
if exist "%VENV_PY%" set "PY_EXE=%VENV_PY%"
if not defined PY_EXE (
    if exist "C:\Users\linga\Downloads\renesas_fpga\SpineSense\.venv\Scripts\python.exe" (
        set "PY_EXE=C:\Users\linga\Downloads\renesas_fpga\SpineSense\.venv\Scripts\python.exe"
    )
)
if defined PY_EXE goto :check_deps

set "SYS_PY="
where python >nul 2>&1
if %ERRORLEVEL% EQU 0 set "SYS_PY=python"
if not defined SYS_PY (
    where py >nul 2>&1
    if %ERRORLEVEL% EQU 0 set "SYS_PY=py -3"
)
if not defined SYS_PY (
    for /d %%D in ("%LOCALAPPDATA%\Programs\Python\Python3*") do (
        if exist "%%~D\python.exe" set "SYS_PY=%%~D\python.exe"
    )
)
if not defined SYS_PY (
    echo [ERROR] Python 3 not found! Install Python 3.10+ from https://www.python.org/downloads/
    echo         ^(Check "Add python.exe to PATH" during install.^)
    pause
    exit /b 1
)

echo Creating local virtual environment in "%ROOT_DIR%.venv"...
%SYS_PY% -m venv "%ROOT_DIR%.venv"
if not exist "%VENV_PY%" (
    echo [ERROR] Failed to create Python virtual environment.
    pause
    exit /b 1
)
set "PY_EXE=%VENV_PY%"
echo Installing Python dependencies ^(numpy, websockets, pyserial^)...
"%PY_EXE%" -m pip install --upgrade pip >nul 2>&1
"%PY_EXE%" -m pip install -r "%VIEWER_DIR%\requirements.txt"
if %ERRORLEVEL% NEQ 0 (
    echo [ERROR] Failed to install Python packages. Check internet connection.
    pause
    exit /b 1
)

:check_deps
"%PY_EXE%" -c "import numpy, websockets, serial" >nul 2>&1
if %ERRORLEVEL% NEQ 0 (
    echo Installing missing Python dependencies...
    "%PY_EXE%" -m pip install -r "%VIEWER_DIR%\requirements.txt"
    if %ERRORLEVEL% NEQ 0 (
        echo [ERROR] Package installation failed.
        pause
        exit /b 1
    )
)

echo [OK] Python ready: "%PY_EXE%"
echo.
echo [3/3] Starting localhost SpineSense 3D Viewer...
echo       Opening http://localhost:8080/viewer.html
echo       ^(Stand/sit upright and click "Calibrate Neutral" in the browser.^)
echo       Press Ctrl+C in this window to stop.
echo.

start "" "http://localhost:8080/viewer.html"
pushd "%VIEWER_DIR%"
"%PY_EXE%" run.py --rtt
set "RUN_ERR=%ERRORLEVEL%"
popd

if not "%RUN_ERR%"=="0" (
    echo.
    echo Server exited with code %RUN_ERR%.
    pause
)
endlocal

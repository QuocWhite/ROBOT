@echo off
chcp 65001 >nul
setlocal enabledelayedexpansion

echo ============================================
echo  HMI Robot Arm - Setup Virtual Environment
echo ============================================
echo.

set VENV_DIR=venv_hmi

if exist "%VENV_DIR%\Scripts\python.exe" (
    echo [INFO] Virtual environment already exists at %VENV_DIR%
) else (
    echo [INFO] Creating virtual environment "%VENV_DIR%"...
    python -m venv %VENV_DIR%
    if !errorlevel! neq 0 (
        echo [ERROR] Failed to create venv. Make sure Python 3.7+ is installed and on PATH.
        pause
        exit /b 1
    )
    echo [OK] Virtual environment created.
)

echo [INFO] Activating virtual environment...
call "%VENV_DIR%\Scripts\activate.bat"

echo [INFO] Upgrading pip...
python -m pip install --upgrade pip >nul

echo [INFO] Installing dependencies from requirements.txt...
pip install -r requirements.txt
if !errorlevel! neq 0 (
    echo [ERROR] pip install failed.
    pause
    exit /b 1
)

echo.
echo ============================================
echo  Setup complete!
echo.
echo  To run the HMI:
echo    "%VENV_DIR%\Scripts\python" hmi_robot.py
echo.
echo  Or activate first then run:
echo    call %VENV_DIR%\Scripts\activate
echo    python hmi_robot.py
echo ============================================
echo.

pause

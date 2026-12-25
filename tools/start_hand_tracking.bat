@echo off
setlocal

echo ==========================================================
echo   VR-Proyect - Webcam Hand ^& 31-Bone Skeleton Tracker
echo ==========================================================
echo.
python "%~dp0hand-tracker\pc_hand_tracker.py" %*
if errorlevel 1 (
    echo.
    echo [ERROR] El tracker de manos se cerro con un error.
    pause
    exit /b 1
)

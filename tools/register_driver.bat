@echo off
setlocal

set "STEAMVR_REG=C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64\vrpathreg.exe"
set "DRIVER_DIR=%~dp0..\cpp\steamvr-driver\resources"

if not exist "%STEAMVR_REG%" (
    echo [ERROR] No se encontro vrpathreg.exe en "%STEAMVR_REG%".
    echo Ajusta la ruta de tu instalacion de SteamVR dentro de register_driver.bat.
    pause
    exit /b 1
)

echo Registrando driver iosjoycon desde: "%DRIVER_DIR%"
"%STEAMVR_REG%" adddriver "%DRIVER_DIR%"
"%STEAMVR_REG%" show
echo.
echo Recuerda agregar en C:\Program Files (x86)\Steam\config\steamvr.vrsettings:
echo   "forcedDriver": "iosjoycon",
echo   "activateMultipleDrivers": true
pause

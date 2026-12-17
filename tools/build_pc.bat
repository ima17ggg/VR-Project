@echo off
setlocal

echo [1/2] Compilando crates de Rust (release)...
cargo build --manifest-path "%~dp0..\Cargo.toml" --release
if errorlevel 1 (
    echo [ERROR] Fallo la compilacion de Rust.
    pause
    exit /b 1
)

echo [2/2] Compilando driver C++ de SteamVR (driver_iosjoycon.dll)...
call "C:\Program Files (x86)\Microsoft Visual Studio\18\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
cmake -G Ninja -DCMAKE_BUILD_TYPE=Release -B "%~dp0..\build" -S "%~dp0.."
cmake --build "%~dp0..\build"
if errorlevel 1 (
    echo [ERROR] Fallo la compilacion de C++.
    pause
    exit /b 1
)

echo.
echo [OK] Compilacion completada en: cpp\steamvr-driver\resources\bin\win64\driver_iosjoycon.dll
pause

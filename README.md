# iOS SteamVR Streamer + Joy-Con VR (Rust + C++ + Metal/ARKit)

Sistema de streaming VR de ultra-baja latencia desde **SteamVR (Windows + NVIDIA NVENC)** hacia **iOS (VideoToolbox + Metal + ARKit 6DoF)**, preparado para compilar la app `.ipa` en la nube mediante GitHub Actions.

## Estructura del Proyecto

- `crates/vr-protocol`: Protocolo binario compartido por UDP (`HeadPose6DoF` y fragmentos de video `VideoChunkHeader` de 1400 bytes).
- `crates/pc-bridge-ffi`: Puente estático en Rust (`pc_bridge_ffi.lib`) enlazado dentro del driver C++ de SteamVR.
- `crates/ios-client-ffi`: Cliente UDP y `JitterBuffer` en Rust para iOS (`libios_client_ffi.a`).
- `cpp/steamvr-driver`: Driver C++ OpenVR (`IVRVirtualDisplay` + DirectX 11 + `h264_nvenc` para NVIDIA RTX 2000 Ada).
- `ios/`: App nativa iOS (`ARKit` 6DoF + `Vision` Hand Tracking + `VideoToolbox` Annex-B -> AVCC + `Metal` con shader de distorsión de lentes VR).
- `tools/hand-tracker/pc_hand_tracker.py` y `tools/start_hand_tracking.bat`: Tracker óptico de manos y esqueleto de **31 huesos OpenVR** usando la cámara web de la PC (`MediaPipe HandLandmarker`).
- `tools/pc-test-viewer`: Cliente local en Windows para probar el streaming H.264 y movimiento de cámara en SteamVR sin usar el iPhone todavía.
- `tools/register_driver.bat`: Registra el driver en SteamVR usando `vrpathreg.exe`.

## Hand Tracking + Esqueleto de 31 Huesos (Cámara de PC + iPhone)

El driver `driver_iosjoycon.dll` expone `CreateSkeletonComponent` con nivel **`VRSkeletalTracking_Full`** (31 huesos `VRBoneTransform_t` por mano) para mover cada dedo y falange individualmente en **SteamVR, VRChat, Roblox y Vivecraft**:

1. Abre **SteamVR** y conecta tu iPhone con la app del visor.
2. Ejecuta **`tools\start_hand_tracking.bat`** en tu PC para activar el seguimiento de manos con tu webcam:
   - **Pellizco Índice + Pulgar:** Gatillo (`Trigger` / clic en menús).
   - **Cerrar Medio + Anular + Meñique:** Agarre (`Grip`).
   - **Pellizco Medio + Pulgar + mover la mano:** Joystick virtual en el aire (caminar con mano izq. / girar con mano der.).
   - **Pellizco Anular + Pulgar:** Botón `A` (der.) / `X` (izq.).
   - **Pellizco Meñique + Pulgar:** Botón `B` (der.) / `Y` (izq.).
   - Teclas en la vista previa: **`R`** para recentrar tus manos, **`H`** para invertir mano Izq/Der, **`Q`** para salir.
3. Si recompilas e instalas la nueva `.ipa` en tu iPhone y tu carcasa VR deja libre la cámara trasera del iPhone, **Apple Vision** también enviará las articulaciones de tus manos automáticamente y el driver las fusionará con la cámara de la PC.

## Cómo compilar en Windows (PC Driver)

1. **Compilar los módulos de Rust:**
   ```powershell
   cargo build --release
   ```
   Esto genera `target\release\pc_bridge_ffi.lib` y `target\release\pc-test-viewer.exe`.

2. **Requisitos para C++ (`driver_iosjoycon.dll`):**
   - Instala **CMake** y **Visual Studio Build Tools 2022** (carga de trabajo *Desarrollo para el escritorio con C++*).
   - Descarga `openvr_driver.h` del repositorio oficial [ValveSoftware/openvr](https://github.com/ValveSoftware/openvr/blob/master/headers/openvr_driver.h) y colócalo en `cpp/third_party/openvr/openvr_driver.h`.
   - Instala FFmpeg con soporte NVENC mediante `vcpkg`:
     ```powershell
     vcpkg install ffmpeg[nvcodec]:x64-windows
     ```
   - Compila la DLL con CMake:
     ```powershell
     cmake -B build -S . -DCMAKE_TOOLCHAIN_FILE=C:/ruta/a/vcpkg/scripts/buildsystems/vcpkg.cmake
     cmake --build build --config Release
     ```
     CMake copiará automáticamente `driver_iosjoycon.dll` dentro de `cpp/steamvr-driver/resources/bin/win64/`.

3. **Registrar y probar en SteamVR:**
   - Ejecuta `tools\register_driver.bat`.
   - En `C:\Program Files (x86)\Steam\config\steamvr.vrsettings`, dentro de `"steamvr"`, asegúrate de tener:
     ```json
     "forcedDriver": "iosjoycon",
     "activateMultipleDrivers": true
     ```
   - Abre **SteamVR** y ejecuta en otra terminal `cargo run --release -p pc-test-viewer` para verificar los FPS y el bitrate H.264 en tiempo real.

## Cómo compilar e instalar en iPhone (Sin Mac)

1. Sube este proyecto a un repositorio en **GitHub** (rama `main`).
2. En la pestaña **Actions**, se ejecutará `Build iOS VR App (.ipa)` y generará el artefacto descargable **`SteamVRJoyCon-IPA`** (`SteamVRJoyCon.ipa`).
3. En Windows, abre **Sideloadly**, conecta tu iPhone por USB, arrastra `SteamVRJoyCon.ipa` e instálalo con tu Apple ID.

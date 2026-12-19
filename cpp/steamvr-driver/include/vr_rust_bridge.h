#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

struct HeadPoseC {
    double pos[3]; // X, Y, Z en metros
    double rot[4]; // Cuaternión: W, X, Y, Z
};

bool vr_bridge_init(uint16_t port);
HeadPoseC vr_bridge_get_head_pose(void);
void vr_bridge_send_video_frame(
    const uint8_t* data_ptr,
    size_t data_len,
    uint64_t frame_id,
    bool is_keyframe
);

// Se agrega a cpp/steamvr-driver/include/vr_rust_bridge.h
struct ControllerStateC {
    bool connected;      // Si el Joy-Con aún no se conecta por Bluetooth, SteamVR lo muestra apagado sin fallar
    double pos[3];       // X, Y, Z calculados por arm_kinematics
    double rot[4];       // Cuaternión W, X, Y, Z a 200 Hz
    float stick_x;       // -1.0 a +1.0
    float stick_y;       // -1.0 a +1.0
    float trigger;       // 0.0 a 1.0 (ZL / ZR)
    float grip;          // 0.0 a 1.0 (L / R)
    bool btn_primary;    // X (izq) / A (der)
    bool btn_secondary;  // Y (izq) / B (der)
    bool btn_system;     // - (izq) / + (der)
    bool btn_stick;      // Click del stick
};

// hand: 0 = Izquierda, 1 = Derecha
ControllerStateC vr_bridge_get_controller_state(uint8_t hand);
void vr_bridge_trigger_haptic(uint8_t hand, float amplitude);

#ifdef __cplusplus
}
#endif

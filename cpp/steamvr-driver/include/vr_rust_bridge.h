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

struct ControllerStateC {
    bool connected;          // Si la mano o el mando están activos en la sesión
    bool has_skeleton;       // Si posee datos de articulación esquelética de dedos
    double pos[3];           // X, Y, Z en espacio mundo SteamVR (metros)
    double rot[4];           // Cuaternión W, X, Y, Z
    float stick_x;           // -1.0 a +1.0
    float stick_y;           // -1.0 a +1.0
    float trigger;           // 0.0 a 1.0
    float grip;              // 0.0 a 1.0
    float joint_curls[5][3]; // [pulgar..meñique][proximal, intermedia, distal] (0.0 .. 1.0)
    float finger_splays[5];  // Apertura lateral de cada dedo (-1.0 .. +1.0)
    bool btn_primary;        // X (izq) / A (der)
    bool btn_secondary;      // Y (izq) / B (der)
    bool btn_system;         // Menú / Sistema
    bool btn_stick;          // Click del stick
};

// hand: 0 = Izquierda, 1 = Derecha
ControllerStateC vr_bridge_get_controller_state(uint8_t hand);
void vr_bridge_trigger_haptic(uint8_t hand, float amplitude);

#ifdef __cplusplus
}
#endif

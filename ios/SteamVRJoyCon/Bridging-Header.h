#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef void (*VideoFrameCallback)(const uint8_t* data, size_t len, bool is_keyframe);

int32_t ios_client_discover_pcs(uint16_t port, uint32_t timeout_ms, char* out_list_buf, size_t buf_len);
bool ios_client_connect(const char* pc_ip, uint16_t port, VideoFrameCallback on_video_frame);
void ios_client_send_pose(
    double px,
    double py,
    double pz,
    double qw,
    double qx,
    double qy,
    double qz
);

// Envía paquete v2 `SVRJ_HND` (308 bytes) desde iOS (MediaPipe 3D + LiDAR / PnP):
// 35 floats por mano:
// [0..3]=pos(x,y,z), [3..7]=rot(w,x,y,z), [7..9]=ray_uv(rx,ry), [9]=palm_view_cos, [10]=depth_quality,
// [11..26]=15 curls, [26..31]=5 splays, [31..35]=sx,sy,trigger,grip
void ios_client_send_hands_v2(
    uint64_t timestamp_us,
    bool has_lidar,
    bool left_tracked,
    const float* left_floats35,
    uint8_t left_buttons,
    uint8_t left_confidence,
    bool right_tracked,
    const float* right_floats35,
    uint8_t right_buttons,
    uint8_t right_confidence
);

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

#ifdef __cplusplus
}
#endif

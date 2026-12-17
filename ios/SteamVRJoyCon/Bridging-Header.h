#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef void (*VideoFrameCallback)(const uint8_t* data, size_t len, bool is_keyframe);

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

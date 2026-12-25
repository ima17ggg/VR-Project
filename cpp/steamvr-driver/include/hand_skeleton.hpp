#pragma once
#include <openvr_driver.h>

constexpr uint32_t kOpenVRHandBoneCount = 31;

/// Calcula los 31 huesos jerárquicos del esqueleto de mano de OpenVR (`VRBoneTransform_t`)
/// a partir de las 15 flexiones individuales de falanges (`jointCurls[5][3]`) y las 5 aperturas
/// laterales (`fingerSplays[5]`), aplicando reflexión exacta para mano izquierda y cinemática
/// directa para los 5 huesos auxiliares (`eBone_Aux_Thumb` .. `eBone_Aux_Pinky`).
void ComputeOpenVRHandSkeleton(
    bool isRightHand,
    bool withControllerLimit,
    const float jointCurls[5][3],
    const float fingerSplays[5],
    vr::VRBoneTransform_t outBones[kOpenVRHandBoneCount]
);

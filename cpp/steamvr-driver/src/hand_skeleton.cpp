#include "hand_skeleton.hpp"
#include <cmath>
#include <algorithm>

namespace {

// Jerarquía padre de los 31 huesos del esqueleto estándar de OpenVR
constexpr int kBoneParents[kOpenVRHandBoneCount] = {
    -1, 0, 1, 2, 3, 4,
    1, 6, 7, 8, 9,
    1, 11, 12, 13, 14,
    1, 16, 17, 18, 19,
    1, 21, 22, 23, 24,
    0, 0, 0, 0, 0
};

// Pose de mano abierta oficial extraída de SteamVR (hand_right_closeanim.glb frame 0)
const vr::VRBoneTransform_t kRightOpenPose[kOpenVRHandBoneCount] = {
    { { 0.0000000f, 0.0000000f, 0.0000000f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, //  0: Root
    { { 0.0340377f, 0.0365027f, 0.1647216f, 1.0f }, { -0.0551467f, -0.0786082f, 0.9202793f, -0.3792963f } }, //  1: wrist_r
    { { 0.0120832f, 0.0280702f, 0.0250497f, 1.0f }, { 0.5674181f, -0.4641118f, 0.6233740f, -0.2721063f } }, //  2: thumb_0
    { { -0.0404060f, -0.0000001f, 0.0000000f, 1.0f }, { 0.9948384f, 0.0829386f, 0.0194544f, 0.0551299f } }, //  3: thumb_1
    { { -0.0325168f, -0.0000001f, -0.0000000f, 1.0f }, { 0.9747927f, -0.0032133f, 0.0218668f, -0.2220149f } }, //  4: thumb_2
    { { -0.0304639f, 0.0000002f, 0.0000001f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, //  5: thumb_end
    { { -0.0006325f, 0.0268662f, 0.0150019f, 1.0f }, { -0.4219788f, 0.6442515f, -0.4221331f, -0.4782024f } }, //  6: index_meta
    { { -0.0742044f, 0.0050022f, -0.0002338f, 1.0f }, { 0.9953317f, 0.0070068f, -0.0391238f, 0.0879493f } }, //  7: index_0
    { { -0.0439301f, 0.0000001f, 0.0000002f, 1.0f }, { 0.9978909f, 0.0458084f, 0.0021423f, -0.0459431f } }, //  8: index_1
    { { -0.0286955f, -0.0000001f, -0.0000001f, 1.0f }, { 0.9996488f, 0.0018505f, -0.0227825f, -0.0134095f } }, //  9: index_2
    { { -0.0228214f, -0.0000001f, 0.0000001f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, // 10: index_end
    { { -0.0021773f, 0.0071195f, 0.0163187f, 1.0f }, { 0.5412764f, -0.5467230f, 0.4607490f, 0.4425202f } }, // 11: middle_meta
    { { -0.0709529f, -0.0007788f, -0.0009972f, 1.0f }, { 0.9802945f, -0.1672614f, -0.0789587f, 0.0693678f } }, // 12: middle_0
    { { -0.0431085f, -0.0000001f, -0.0000000f, 1.0f }, { 0.9979467f, 0.0184926f, 0.0131923f, 0.0598861f } }, // 13: middle_1
    { { -0.0332660f, -0.0000000f, -0.0000000f, 1.0f }, { 0.9973939f, -0.0033278f, -0.0282252f, -0.0663151f } }, // 14: middle_2
    { { -0.0258924f, 0.0000001f, -0.0000000f, 1.0f }, { 0.9991946f, 0.0000000f, 0.0000000f, 0.0401256f } }, // 15: middle_end
    { { -0.0005134f, -0.0065451f, 0.0163477f, 1.0f }, { 0.5501435f, -0.5166922f, 0.4298879f, 0.4955479f } }, // 16: ring_meta
    { { -0.0658758f, -0.0017858f, -0.0006934f, 1.0f }, { 0.9904201f, -0.0586961f, -0.1018195f, 0.0724954f } }, // 17: ring_0
    { { -0.0406967f, -0.0000001f, -0.0000000f, 1.0f }, { 0.9995450f, -0.0022397f, 0.0000039f, 0.0300810f } }, // 18: ring_1
    { { -0.0287470f, 0.0000001f, 0.0000000f, 1.0f }, { 0.9991019f, -0.0007213f, -0.0126927f, 0.0404204f } }, // 19: ring_2
    { { -0.0224302f, 0.0000001f, -0.0000000f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, // 20: ring_end
    { { 0.0024782f, -0.0189814f, 0.0152136f, 1.0f }, { 0.5239400f, -0.5269183f, 0.3267403f, 0.5840246f } }, // 21: pinky_meta
    { { -0.0628784f, -0.0028441f, -0.0003315f, 1.0f }, { 0.9866092f, -0.0596149f, -0.1351630f, 0.0691321f } }, // 22: pinky_0
    { { -0.0302197f, -0.0000000f, -0.0000001f, 1.0f }, { 0.9943166f, 0.0018961f, -0.0001315f, 0.1064462f } }, // 23: pinky_1
    { { -0.0181866f, -0.0000000f, -0.0000002f, 1.0f }, { 0.9959306f, -0.0020102f, -0.0520791f, -0.0735257f } }, // 24: pinky_2
    { { -0.0180179f, -0.0000000f, 0.0000001f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, // 25: pinky_end
    { { 0.0060591f, 0.0562852f, 0.0600638f, 1.0f }, { -0.7372385f, -0.2027454f, 0.5942666f, 0.2494411f } }, // 26: thumb_aux
    { { 0.0404156f, -0.0430177f, 0.0193446f, 1.0f }, { -0.2903305f, 0.6235273f, 0.6638087f, 0.2937344f } }, // 27: index_aux
    { { 0.0393537f, -0.0756740f, 0.0470483f, 1.0f }, { -0.1870471f, 0.6780624f, 0.6592852f, 0.2656834f } }, // 28: middle_aux
    { { 0.0383401f, -0.0909866f, 0.0825789f, 1.0f }, { -0.1830372f, 0.7367927f, 0.6347570f, 0.1439357f } }, // 29: ring_aux
    { { 0.0318060f, -0.0872143f, 0.1210154f, 1.0f }, { -0.0036594f, 0.7584072f, 0.6393416f, 0.1266781f } }  // 30: pinky_aux
};

// Pose de puño cerrado oficial extraída de SteamVR (hand_right_closeanim.glb frame final)
const vr::VRBoneTransform_t kRightFistPose[kOpenVRHandBoneCount] = {
    { { 0.0000000f, 0.0000000f, 0.0000000f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, //  0: Root
    { { 0.0340377f, 0.0365027f, 0.1647216f, 1.0f }, { -0.0551467f, -0.0786082f, 0.9202793f, -0.3792963f } }, //  1: wrist_r
    { { 0.0163051f, 0.0275287f, 0.0177997f, 1.0f }, { 0.4833319f, -0.2257035f, 0.8363419f, -0.1264134f } }, //  2: thumb_0
    { { -0.0404060f, -0.0000001f, 0.0000000f, 1.0f }, { 0.8943353f, -0.0133020f, -0.0829018f, 0.4394482f } }, //  3: thumb_1
    { { -0.0325168f, -0.0000001f, -0.0000000f, 1.0f }, { 0.8424278f, 0.0006550f, 0.0012444f, 0.5388073f } }, //  4: thumb_2
    { { -0.0304639f, 0.0000002f, 0.0000001f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, //  5: thumb_end
    { { -0.0038021f, 0.0215142f, 0.0128034f, 1.0f }, { -0.3951747f, 0.6173145f, -0.4491851f, -0.5108742f } }, //  6: index_meta
    { { -0.0742044f, 0.0050022f, -0.0002338f, 1.0f }, { 0.7372908f, -0.0320061f, -0.1150126f, 0.6649436f } }, //  7: index_0
    { { -0.0432867f, 0.0000001f, 0.0000002f, 1.0f }, { 0.6113808f, 0.0032871f, 0.0038235f, 0.7913205f } }, //  8: index_1
    { { -0.0282752f, -0.0000001f, -0.0000001f, 1.0f }, { 0.7453884f, -0.0006836f, -0.0009450f, 0.6666294f } }, //  9: index_2
    { { -0.0228214f, -0.0000001f, 0.0000001f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, // 10: index_end
    { { -0.0057869f, 0.0068064f, 0.0165339f, 1.0f }, { 0.5311407f, -0.5122403f, 0.4984660f, 0.4550065f } }, // 11: middle_meta
    { { -0.0709529f, -0.0007788f, -0.0009972f, 1.0f }, { 0.7236531f, -0.0979008f, 0.0485459f, 0.6814580f } }, // 12: middle_0
    { { -0.0431085f, -0.0000001f, -0.0000000f, 1.0f }, { 0.6374636f, -0.0023662f, -0.0028307f, 0.7704717f } }, // 13: middle_1
    { { -0.0332660f, -0.0000000f, -0.0000000f, 1.0f }, { 0.6580081f, 0.0026104f, 0.0031963f, 0.7529995f } }, // 14: middle_2
    { { -0.0258924f, 0.0000001f, -0.0000000f, 1.0f }, { 0.9991946f, 0.0000000f, 0.0000000f, 0.0401256f } }, // 15: middle_end
    { { -0.0041230f, -0.0068583f, 0.0165629f, 1.0f }, { 0.5233740f, -0.4896090f, 0.4639968f, 0.5206435f } }, // 16: ring_meta
    { { -0.0658758f, -0.0017858f, -0.0006934f, 1.0f }, { 0.7599704f, -0.0556094f, 0.0115712f, 0.6474710f } }, // 17: ring_0
    { { -0.0403312f, -0.0000001f, -0.0000000f, 1.0f }, { 0.6643147f, 0.0015946f, 0.0019674f, 0.7474487f } }, // 18: ring_1
    { { -0.0284888f, 0.0000001f, 0.0000000f, 1.0f }, { 0.6269575f, -0.0027844f, -0.0032342f, 0.7790418f } }, // 19: ring_2
    { { -0.0224302f, 0.0000001f, -0.0000000f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, // 20: ring_end
    { { -0.0011315f, -0.0192945f, 0.0154287f, 1.0f }, { 0.4778328f, -0.4797664f, 0.3799345f, 0.6301982f } }, // 21: pinky_meta
    { { -0.0628784f, -0.0028441f, -0.0003315f, 1.0f }, { 0.8270009f, 0.0342822f, 0.0034396f, 0.5611438f } }, // 22: pinky_0
    { { -0.0298742f, -0.0000000f, -0.0000001f, 1.0f }, { 0.7021846f, -0.0067155f, -0.0092892f, 0.7119026f } }, // 23: pinky_1
    { { -0.0179787f, -0.0000000f, -0.0000002f, 1.0f }, { 0.6768525f, 0.0079555f, 0.0099173f, 0.7360089f } }, // 24: pinky_2
    { { -0.0180179f, -0.0000000f, 0.0000001f, 1.0f }, { 1.0000000f, 0.0000000f, 0.0000000f, 0.0000000f } }, // 25: pinky_end
    { { -0.0197163f, 0.0028017f, 0.0939369f, 1.0f }, { -0.3772859f, 0.5408307f, 0.1504464f, -0.7365619f } }, // 26: thumb_aux
    { { -0.0001707f, 0.0164731f, 0.0965153f, 1.0f }, { -0.0064562f, 0.0227471f, 0.9329275f, 0.3592871f } }, // 27: index_aux
    { { -0.0000807f, 0.0008784f, 0.1167089f, 1.0f }, { -0.0609207f, 0.0899815f, 0.9247899f, 0.3646309f } }, // 28: middle_aux
    { { -0.0039487f, -0.0148688f, 0.1306075f, 1.0f }, { -0.0550713f, 0.0686953f, 0.9440162f, 0.3179332f } }, // 29: ring_aux
    { { -0.0032626f, -0.0346851f, 0.1399258f, 1.0f }, { 0.0196901f, -0.1007414f, 0.9573313f, 0.2701486f } }  // 30: pinky_aux
};

vr::HmdQuaternionf_t QuatNormalize(vr::HmdQuaternionf_t q) {
    float n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (n > 1e-7f) {
        float inv = 1.0f / n;
        return { q.w * inv, q.x * inv, q.y * inv, q.z * inv };
    }
    return { 1.0f, 0.0f, 0.0f, 0.0f };
}

vr::HmdQuaternionf_t QuatMul(vr::HmdQuaternionf_t a, vr::HmdQuaternionf_t b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

vr::HmdQuaternionf_t QuatSlerp(vr::HmdQuaternionf_t a, vr::HmdQuaternionf_t b, float t) {
    float dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if (dot < 0.0f) {
        dot = -dot;
        b = { -b.w, -b.x, -b.y, -b.z };
    }
    if (dot > 0.9995f) {
        return QuatNormalize({
            a.w + (b.w - a.w) * t,
            a.x + (b.x - a.x) * t,
            a.y + (b.y - a.y) * t,
            a.z + (b.z - a.z) * t
        });
    }
    float theta0 = std::acos(std::clamp(dot, -1.0f, 1.0f));
    float theta = theta0 * t;
    float sinTheta = std::sin(theta);
    float sinTheta0 = std::sin(theta0);
    float s0 = std::cos(theta) - dot * sinTheta / sinTheta0;
    float s1 = sinTheta / sinTheta0;
    return QuatNormalize({
        s0 * a.w + s1 * b.w,
        s0 * a.x + s1 * b.x,
        s0 * a.y + s1 * b.y,
        s0 * a.z + s1 * b.z
    });
}

vr::HmdVector4_t LerpVec4(vr::HmdVector4_t a, vr::HmdVector4_t b, float t) {
    return {
        a.v[0] + (b.v[0] - a.v[0]) * t,
        a.v[1] + (b.v[1] - a.v[1]) * t,
        a.v[2] + (b.v[2] - a.v[2]) * t,
        1.0f
    };
}

void RotateVec3(vr::HmdQuaternionf_t q, const float inV[3], float outV[3]) {
    float tx = 2.0f * (q.y * inV[2] - q.z * inV[1]);
    float ty = 2.0f * (q.z * inV[0] - q.x * inV[2]);
    float tz = 2.0f * (q.x * inV[1] - q.y * inV[0]);
    outV[0] = inV[0] + q.w * tx + (q.y * tz - q.z * ty);
    outV[1] = inV[1] + q.w * ty + (q.z * tx - q.x * tz);
    outV[2] = inV[2] + q.w * tz + (q.x * ty - q.y * tx);
}

void BoneCurlAndSplay(
    uint32_t boneIdx,
    const float curls[5][3],
    const float splays[5],
    float& outCurl,
    float& outSplayRad
) {
    outCurl = 0.0f;
    outSplayRad = 0.0f;
    constexpr float kMaxSplayRad = 0.30f; // ~17 grados de apertura lateral máxima

    switch (boneIdx) {
        // Pulgar (2..4)
        case 2: outCurl = curls[0][0]; outSplayRad = splays[0] * 0.25f; break;
        case 3: outCurl = curls[0][1]; break;
        case 4: outCurl = curls[0][2]; break;

        // Índice (6..9)
        case 6: outCurl = curls[1][0] * 0.35f; break;
        case 7: outCurl = curls[1][0]; outSplayRad = splays[1] * kMaxSplayRad; break;
        case 8: outCurl = curls[1][1]; break;
        case 9: outCurl = curls[1][2]; break;

        // Medio (11..14)
        case 11: outCurl = curls[2][0] * 0.35f; break;
        case 12: outCurl = curls[2][0]; outSplayRad = splays[2] * (kMaxSplayRad * 0.75f); break;
        case 13: outCurl = curls[2][1]; break;
        case 14: outCurl = curls[2][2]; break;

        // Anular (16..19)
        case 16: outCurl = curls[3][0] * 0.50f; break;
        case 17: outCurl = curls[3][0]; outSplayRad = splays[3] * kMaxSplayRad; break;
        case 18: outCurl = curls[3][1]; break;
        case 19: outCurl = curls[3][2]; break;

        // Meñique (21..24)
        case 21: outCurl = curls[4][0] * 0.70f; break;
        case 22: outCurl = curls[4][0]; outSplayRad = splays[4] * (kMaxSplayRad * 1.15f); break;
        case 23: outCurl = curls[4][1]; break;
        case 24: outCurl = curls[4][2]; break;

        default: break;
    }
}

} // namespace

void ComputeOpenVRHandSkeleton(
    bool isRightHand,
    bool withControllerLimit,
    const float jointCurls[5][3],
    const float fingerSplays[5],
    vr::VRBoneTransform_t outBones[kOpenVRHandBoneCount]
) {
    float maxCurl = withControllerLimit ? 0.82f : 1.0f;

    // 1. Calculamos los huesos principales 0..25 primero en espacio de mano derecha
    //    y aplicamos reflexión exacta si es la mano izquierda (verificado con vr_glove_left_skeleton.glb).
    for (uint32_t i = 0; i < 26; ++i) {
        float c = 0.0f;
        float splayRad = 0.0f;
        BoneCurlAndSplay(i, jointCurls, fingerSplays, c, splayRad);
        c = std::clamp(c, 0.0f, 1.0f) * maxCurl;

        vr::HmdVector4_t pos = LerpVec4(kRightOpenPose[i].position, kRightFistPose[i].position, c);
        vr::HmdQuaternionf_t rot = QuatSlerp(kRightOpenPose[i].orientation, kRightFistPose[i].orientation, c);

        if (std::fabs(splayRad) > 1e-4f) {
            float half = 0.5f * splayRad;
            vr::HmdQuaternionf_t qSplay = { std::cos(half), 0.0f, std::sin(half), 0.0f };
            rot = QuatNormalize(QuatMul(qSplay, rot));
        }

        if (!isRightHand) {
            if (i == 0) {
                pos = { 0.0f, 0.0f, 0.0f, 1.0f };
                rot = { 1.0f, 0.0f, 0.0f, 0.0f };
            } else if (i == 1) {
                // wrist_l (hijo directo de Root)
                pos.v[0] = -pos.v[0];
                rot = { rot.w, rot.x, -rot.y, -rot.z };
            } else if (kBoneParents[i] == 1) {
                // thumb_0 y metacarpianos (hijos directos de wrist)
                pos.v[0] = -pos.v[0];
                rot = { -rot.x, rot.w, -rot.z, rot.y };
            } else {
                // Falanges y puntas (eje local X reflejado en +X)
                pos.v[0] = -pos.v[0];
                pos.v[1] = -pos.v[1];
                pos.v[2] = -pos.v[2];
            }
        }

        outBones[i].position = pos;
        outBones[i].orientation = rot;
    }

    // 2. Cinemática directa (Forward Kinematics) desde Root (0) hasta cada falange distal (4, 9, 14, 19, 24)
    //    para rellenar los 5 huesos auxiliares (26..30) que VRChat y SteamVR IK exigen en espacio Root.
    float globalPos[26][3] = {};
    vr::HmdQuaternionf_t globalRot[26] = {};
    globalRot[0] = { 1.0f, 0.0f, 0.0f, 0.0f };

    for (uint32_t i = 1; i < 26; ++i) {
        int par = kBoneParents[i];
        float localP[3] = {
            outBones[i].position.v[0],
            outBones[i].position.v[1],
            outBones[i].position.v[2]
        };
        float rotP[3] = {};
        RotateVec3(globalRot[par], localP, rotP);
        globalPos[i][0] = globalPos[par][0] + rotP[0];
        globalPos[i][1] = globalPos[par][1] + rotP[1];
        globalPos[i][2] = globalPos[par][2] + rotP[2];
        globalRot[i] = QuatNormalize(QuatMul(globalRot[par], outBones[i].orientation));
    }

    constexpr uint32_t kDistalBones[5] = { 4, 9, 14, 19, 24 };
    for (uint32_t f = 0; f < 5; ++f) {
        uint32_t d = kDistalBones[f];
        uint32_t auxIdx = 26 + f;
        outBones[auxIdx].position = { globalPos[d][0], globalPos[d][1], globalPos[d][2], 1.0f };
        outBones[auxIdx].orientation = globalRot[d];
    }
}

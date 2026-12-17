#include <metal_stdlib>
using namespace metal;

struct VertexOut {
    float4 position [[position]];
    float2 uv;
};

// Triángulo de pantalla completa sin necesidad de vertex buffer
vertex VertexOut vrVertexShader(uint vertexID [[vertex_id]]) {
    float2 grid = float2((vertexID << 1) & 2, vertexID & 2);
    VertexOut out;
    out.position = float4(grid * float2(2.0, -2.0) + float2(-1.0, 1.0), 0.0, 1.0);
    out.uv = grid;
    return out;
}

fragment float4 vrFragmentShader(VertexOut in [[stage_in]],
                                 texture2d<float> videoTex [[texture(0)]]) {
    constexpr sampler s(mag_filter::linear, min_filter::linear);

    // Mitad izquierda = Ojo Izquierdo (0.0..0.5), Mitad derecha = Ojo Derecho (0.5..1.0)
    bool isRightEye = in.uv.x >= 0.5;
    float2 localUV = float2(isRightEye ? (in.uv.x - 0.5) * 2.0 : in.uv.x * 2.0, in.uv.y);

    // Distorsión radial de barril para lentes de visor VR móvil
    float2 centered = localUV * 2.0 - 1.0;
    float r2 = dot(centered, centered);
    float k1 = 0.18;
    float k2 = 0.05;
    float2 warped = (centered * (1.0 + k1 * r2 + k2 * r2 * r2)) * 0.5 + 0.5;

    if (warped.x < 0.0 || warped.x > 1.0 || warped.y < 0.0 || warped.y > 1.0) {
        return float4(0.0, 0.0, 0.0, 1.0);
    }

    float2 finalUV = float2(isRightEye ? (0.5 + warped.x * 0.5) : (warped.x * 0.5), warped.y);
    return videoTex.sample(s, finalUV);
}

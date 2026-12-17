#pragma once
#include <d3d11.h>
#include <dxgiformat.h>
#include <wrl/client.h>
#include <stdint.h>

struct AVCodecContext;
struct AVFrame;
struct AVPacket;
struct AVBufferRef;

class NvencEncoder {
private:
    ID3D11Device* m_device = nullptr;
    ID3D11DeviceContext* m_context = nullptr;
    AVCodecContext* m_codecCtx = nullptr;
    AVBufferRef* m_hwDeviceCtx = nullptr;
    AVBufferRef* m_hwFramesCtx = nullptr;
    AVFrame* m_frame = nullptr;
    AVPacket* m_pkt = nullptr;

    // Conversión GPU ultrarrápida RGBA (SteamVR) -> BGRA (FFmpeg D3D11VA + NVENC)
    Microsoft::WRL::ComPtr<ID3D11VertexShader> m_vs;
    Microsoft::WRL::ComPtr<ID3D11PixelShader> m_ps;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_rgbaCopyTex;
    Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> m_rgbaSrv;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> m_bgraRenderTex;
    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> m_bgraRtv;

    uint32_t m_width = 0;
    uint32_t m_height = 0;
    int m_fps = 60;
    DXGI_FORMAT m_sourceFormat = DXGI_FORMAT_UNKNOWN;
    bool m_loggedFirstPacket = false;

    bool InitConverterShaders();
    bool InitConverterSurfaces(uint32_t width, uint32_t height);
    bool RecreateCodec(uint32_t width, uint32_t height, DXGI_FORMAT texFormat);
    ID3D11Texture2D* ConvertToBgraOnGpu(ID3D11Texture2D* srcRgbaTex);

public:
    NvencEncoder() = default;
    ~NvencEncoder();

    NvencEncoder(const NvencEncoder&) = delete;
    NvencEncoder& operator=(const NvencEncoder&) = delete;

    void SetDevice(ID3D11Device* device, ID3D11DeviceContext* ctx, int fps);
    void Shutdown();
    void EncodeAndSend(ID3D11Texture2D* sharedSteamVrTex, uint64_t frameId);
};

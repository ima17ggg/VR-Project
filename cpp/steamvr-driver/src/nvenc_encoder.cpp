#include "nvenc_encoder.hpp"
#include "vr_rust_bridge.h"
#include <openvr_driver.h>
#include <d3dcompiler.h>
#include <cstdio>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/hwcontext.h>
#include <libavutil/hwcontext_d3d11va.h>
#include <libavutil/opt.h>
}

using Microsoft::WRL::ComPtr;

static const char* kRgbaToBgraHlsl = R"HLSL(
Texture2D srcTex : register(t0);

struct VSOut {
    float4 pos : SV_Position;
};

VSOut VSMain(uint id : SV_VertexID) {
    VSOut o;
    float2 uv = float2((id << 1) & 2, id & 2);
    o.pos = float4(uv * float2(2.0, -2.0) + float2(-1.0, 1.0), 0.0, 1.0);
    return o;
}

float4 PSMain(VSOut i) : SV_Target {
    return srcTex.Load(int3(int2(i.pos.xy), 0));
}
)HLSL";

static void LogDriver(const char* msg) {
    if (vr::VRDriverLog()) {
        vr::VRDriverLog()->Log(msg);
    }
}

NvencEncoder::~NvencEncoder() {
    Shutdown();
}

void NvencEncoder::SetDevice(ID3D11Device* device, ID3D11DeviceContext* ctx, int fps) {
    Shutdown();
    m_device = device;
    m_context = ctx;
    m_fps = (fps > 0) ? fps : 60;
}

void NvencEncoder::Shutdown() {
    if (m_pkt) av_packet_free(&m_pkt);
    if (m_frame) av_frame_free(&m_frame);
    if (m_codecCtx) avcodec_free_context(&m_codecCtx);
    if (m_hwFramesCtx) av_buffer_unref(&m_hwFramesCtx);
    if (m_hwDeviceCtx) av_buffer_unref(&m_hwDeviceCtx);

    m_bgraRtv.Reset();
    m_bgraRenderTex.Reset();
    m_rgbaSrv.Reset();
    m_rgbaCopyTex.Reset();
    m_ps.Reset();
    m_vs.Reset();

    m_width = 0;
    m_height = 0;
    m_sourceFormat = DXGI_FORMAT_UNKNOWN;
    m_loggedFirstPacket = false;
}

bool NvencEncoder::InitConverterShaders() {
    if (m_vs && m_ps) return true;

    ComPtr<ID3DBlob> vsBlob;
    ComPtr<ID3DBlob> psBlob;
    if (FAILED(D3DCompile(kRgbaToBgraHlsl, std::strlen(kRgbaToBgraHlsl), nullptr, nullptr, nullptr,
                          "VSMain", "vs_5_0", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &vsBlob, nullptr))) {
        LogDriver("[iosjoycon] ERROR: Fallo D3DCompile VSMain.\n");
        return false;
    }
    if (FAILED(D3DCompile(kRgbaToBgraHlsl, std::strlen(kRgbaToBgraHlsl), nullptr, nullptr, nullptr,
                          "PSMain", "ps_5_0", D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &psBlob, nullptr))) {
        LogDriver("[iosjoycon] ERROR: Fallo D3DCompile PSMain.\n");
        return false;
    }

    if (FAILED(m_device->CreateVertexShader(vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), nullptr, &m_vs))) {
        return false;
    }
    if (FAILED(m_device->CreatePixelShader(psBlob->GetBufferPointer(), psBlob->GetBufferSize(), nullptr, &m_ps))) {
        return false;
    }
    return true;
}

bool NvencEncoder::InitConverterSurfaces(uint32_t width, uint32_t height) {
    m_bgraRtv.Reset();
    m_bgraRenderTex.Reset();
    m_rgbaSrv.Reset();
    m_rgbaCopyTex.Reset();

    // Textura intermedia R8G8B8A8_TYPELESS compatible con CopyResource desde R8G8B8A8_UNORM_SRGB de SteamVR
    D3D11_TEXTURE2D_DESC copyDesc = {};
    copyDesc.Width = width;
    copyDesc.Height = height;
    copyDesc.MipLevels = 1;
    copyDesc.ArraySize = 1;
    copyDesc.Format = DXGI_FORMAT_R8G8B8A8_TYPELESS;
    copyDesc.SampleDesc.Count = 1;
    copyDesc.Usage = D3D11_USAGE_DEFAULT;
    copyDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;

    if (FAILED(m_device->CreateTexture2D(&copyDesc, nullptr, &m_rgbaCopyTex))) {
        LogDriver("[iosjoycon] ERROR: Fallo CreateTexture2D m_rgbaCopyTex.\n");
        return false;
    }

    D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc = {};
    srvDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    srvDesc.Texture2D.MipLevels = 1;

    if (FAILED(m_device->CreateShaderResourceView(m_rgbaCopyTex.Get(), &srvDesc, &m_rgbaSrv))) {
        LogDriver("[iosjoycon] ERROR: Fallo CreateShaderResourceView.\n");
        return false;
    }

    // Textura destino B8G8R8A8_UNORM (compatible 1:1 con AV_PIX_FMT_BGRA de FFmpeg D3D11VA)
    D3D11_TEXTURE2D_DESC bgraDesc = {};
    bgraDesc.Width = width;
    bgraDesc.Height = height;
    bgraDesc.MipLevels = 1;
    bgraDesc.ArraySize = 1;
    bgraDesc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    bgraDesc.SampleDesc.Count = 1;
    bgraDesc.Usage = D3D11_USAGE_DEFAULT;
    bgraDesc.BindFlags = D3D11_BIND_RENDER_TARGET;

    if (FAILED(m_device->CreateTexture2D(&bgraDesc, nullptr, &m_bgraRenderTex))) {
        LogDriver("[iosjoycon] ERROR: Fallo CreateTexture2D m_bgraRenderTex.\n");
        return false;
    }
    if (FAILED(m_device->CreateRenderTargetView(m_bgraRenderTex.Get(), nullptr, &m_bgraRtv))) {
        LogDriver("[iosjoycon] ERROR: Fallo CreateRenderTargetView.\n");
        return false;
    }
    return true;
}

ID3D11Texture2D* NvencEncoder::ConvertToBgraOnGpu(ID3D11Texture2D* srcRgbaTex) {
    m_context->CopyResource(m_rgbaCopyTex.Get(), srcRgbaTex);

    D3D11_VIEWPORT vp = { 0.0f, 0.0f, static_cast<float>(m_width), static_cast<float>(m_height), 0.0f, 1.0f };
    m_context->RSSetViewports(1, &vp);

    ID3D11RenderTargetView* rtv = m_bgraRtv.Get();
    m_context->OMSetRenderTargets(1, &rtv, nullptr);
    m_context->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    m_context->IASetInputLayout(nullptr);
    m_context->VSSetShader(m_vs.Get(), nullptr, 0);
    m_context->PSSetShader(m_ps.Get(), nullptr, 0);

    ID3D11ShaderResourceView* srv = m_rgbaSrv.Get();
    m_context->PSSetShaderResources(0, 1, &srv);
    m_context->Draw(3, 0);

    // Desvincula RTV y SRV antes de copiar hacia NVENC
    ID3D11ShaderResourceView* nullSrv = nullptr;
    ID3D11RenderTargetView* nullRtv = nullptr;
    m_context->PSSetShaderResources(0, 1, &nullSrv);
    m_context->OMSetRenderTargets(1, &nullRtv, nullptr);

    return m_bgraRenderTex.Get();
}

bool NvencEncoder::RecreateCodec(uint32_t width, uint32_t height, DXGI_FORMAT texFormat) {
    ID3D11Device* savedDev = m_device;
    ID3D11DeviceContext* savedCtx = m_context;
    int savedFps = m_fps;

    Shutdown();
    m_device = savedDev;
    m_context = savedCtx;
    m_fps = savedFps;

    if (!m_device || !m_context) {
        return false;
    }

    char logBuf[256];
    std::snprintf(logBuf, sizeof(logBuf),
                  "[iosjoycon] Inicializando NVENC para textura %ux%u (DXGI_FORMAT=%d) @ %d FPS\n",
                  width, height, static_cast<int>(texFormat), m_fps);
    LogDriver(logBuf);

    bool isBgraNative = (texFormat == DXGI_FORMAT_B8G8R8A8_UNORM || texFormat == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB);
    if (!isBgraNative) {
        if (!InitConverterShaders() || !InitConverterSurfaces(width, height)) {
            return false;
        }
    }

    const AVCodec* codec = avcodec_find_encoder_by_name("h264_nvenc");
    if (!codec) {
        LogDriver("[iosjoycon] ERROR: No se encontro el encoder h264_nvenc en FFmpeg.\n");
        return false;
    }

    m_hwDeviceCtx = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_D3D11VA);
    if (!m_hwDeviceCtx) return false;

    auto* devHw = reinterpret_cast<AVHWDeviceContext*>(m_hwDeviceCtx->data);
    auto* d3d11Hw = reinterpret_cast<AVD3D11VADeviceContext*>(devHw->hwctx);
    d3d11Hw->device = m_device;
    m_device->AddRef();

    if (av_hwdevice_ctx_init(m_hwDeviceCtx) < 0) {
        LogDriver("[iosjoycon] ERROR: Fallo av_hwdevice_ctx_init(D3D11VA).\n");
        Shutdown();
        return false;
    }

    m_hwFramesCtx = av_hwframe_ctx_alloc(m_hwDeviceCtx);
    if (!m_hwFramesCtx) {
        Shutdown();
        return false;
    }

    auto* framesCtx = reinterpret_cast<AVHWFramesContext*>(m_hwFramesCtx->data);
    framesCtx->format = AV_PIX_FMT_D3D11;
    // FFmpeg D3D11VA soporta nativamente AV_PIX_FMT_BGRA (DXGI_FORMAT_B8G8R8A8_UNORM)
    framesCtx->sw_format = AV_PIX_FMT_BGRA;
    framesCtx->width = static_cast<int>(width);
    framesCtx->height = static_cast<int>(height);
    // IMPORTANTE: initial_pool_size DEBE ser 0 para que D3D11VA asigne texturas individuales dinamicamente
    // y no se agote el pool fijo de superficies internas de NVENC.
    framesCtx->initial_pool_size = 0;

    if (av_hwframe_ctx_init(m_hwFramesCtx) < 0) {
        LogDriver("[iosjoycon] ERROR: Fallo av_hwframe_ctx_init(BGRA).\n");
        Shutdown();
        return false;
    }

    m_codecCtx = avcodec_alloc_context3(codec);
    m_codecCtx->width = static_cast<int>(width);
    m_codecCtx->height = static_cast<int>(height);
    m_codecCtx->time_base = { 1, m_fps };
    m_codecCtx->framerate = { m_fps, 1 };
    m_codecCtx->pix_fmt = AV_PIX_FMT_D3D11;
    m_codecCtx->bit_rate = 12'000'000;
    m_codecCtx->rc_max_rate = 12'000'000;
    m_codecCtx->rc_buffer_size = 400'000;
    m_codecCtx->max_b_frames = 0;
    m_codecCtx->gop_size = (m_fps >= 30) ? (m_fps / 2) : 15; // Keyframe IDR cada 0.5s
    m_codecCtx->hw_frames_ctx = av_buffer_ref(m_hwFramesCtx);

    av_opt_set(m_codecCtx->priv_data, "preset", "p1", 0);
    av_opt_set(m_codecCtx->priv_data, "tune", "ull", 0);
    av_opt_set(m_codecCtx->priv_data, "zerolatency", "1", 0);
    av_opt_set(m_codecCtx->priv_data, "delay", "0", 0);
    av_opt_set(m_codecCtx->priv_data, "forced-idr", "1", 0);

    int openRet = avcodec_open2(m_codecCtx, codec, nullptr);
    if (openRet < 0) {
        std::snprintf(logBuf, sizeof(logBuf), "[iosjoycon] ERROR: avcodec_open2(h264_nvenc) fallo con codigo %d\n", openRet);
        LogDriver(logBuf);
        Shutdown();
        return false;
    }

    m_frame = av_frame_alloc();
    m_pkt = av_packet_alloc();
    m_width = width;
    m_height = height;
    m_sourceFormat = texFormat;
    LogDriver("[iosjoycon] NVENC h264_nvenc abierto exitosamente en GPU!\n");
    return true;
}

void NvencEncoder::EncodeAndSend(ID3D11Texture2D* sharedSteamVrTex, uint64_t frameId) {
    if (!sharedSteamVrTex || !m_device || !m_context) {
        return;
    }

    D3D11_TEXTURE2D_DESC desc = {};
    sharedSteamVrTex->GetDesc(&desc);

    if (!m_codecCtx || desc.Width != m_width || desc.Height != m_height || desc.Format != m_sourceFormat) {
        if (!RecreateCodec(desc.Width, desc.Height, desc.Format)) {
            return;
        }
    }

    bool isBgraNative = (desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM || desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB);
    ID3D11Texture2D* bgraSource = isBgraNative ? sharedSteamVrTex : ConvertToBgraOnGpu(sharedSteamVrTex);
    if (!bgraSource) {
        return;
    }

    if (av_hwframe_get_buffer(m_codecCtx->hw_frames_ctx, m_frame, 0) < 0) {
        return;
    }

    auto* dstTex = reinterpret_cast<ID3D11Texture2D*>(m_frame->data[0]);
    UINT dstSubresource = static_cast<UINT>(reinterpret_cast<intptr_t>(m_frame->data[1]));

    m_context->CopySubresourceRegion(dstTex, dstSubresource, 0, 0, 0, bgraSource, 0, nullptr);
    m_frame->pts = static_cast<int64_t>(frameId);

    if (avcodec_send_frame(m_codecCtx, m_frame) == 0) {
        while (avcodec_receive_packet(m_codecCtx, m_pkt) == 0) {
            bool isKeyframe = (m_pkt->flags & AV_PKT_FLAG_KEY) != 0;
            if (!m_loggedFirstPacket) {
                char msg[128];
                std::snprintf(msg, sizeof(msg), "[iosjoycon] Primer frame H.264 codificado (%d bytes, keyframe=%d)\n",
                              m_pkt->size, isKeyframe ? 1 : 0);
                LogDriver(msg);
                m_loggedFirstPacket = true;
            }
            vr_bridge_send_video_frame(m_pkt->data, static_cast<size_t>(m_pkt->size), frameId, isKeyframe);
            av_packet_unref(m_pkt);
        }
    }

    av_frame_unref(m_frame);
}

#include "nvenc_encoder.hpp"
#include "vr_rust_bridge.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/hwcontext.h>
#include <libavutil/hwcontext_d3d11va.h>
#include <libavutil/opt.h>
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
    if (m_pkt) {
        av_packet_free(&m_pkt);
    }
    if (m_frame) {
        av_frame_free(&m_frame);
    }
    if (m_codecCtx) {
        avcodec_free_context(&m_codecCtx);
    }
    if (m_hwFramesCtx) {
        av_buffer_unref(&m_hwFramesCtx);
    }
    if (m_hwDeviceCtx) {
        av_buffer_unref(&m_hwDeviceCtx);
    }
    m_width = 0;
    m_height = 0;
    m_sourceFormat = DXGI_FORMAT_UNKNOWN;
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

    const AVCodec* codec = avcodec_find_encoder_by_name("h264_nvenc");
    if (!codec) {
        return false;
    }

    // Detecta automáticamente si SteamVR entrega BGRA o RGBA para que CopySubresourceRegion sea válido
    AVPixelFormat swPixFmt = AV_PIX_FMT_RGBA;
    if (texFormat == DXGI_FORMAT_B8G8R8A8_UNORM || texFormat == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB) {
        swPixFmt = AV_PIX_FMT_BGRA;
    }

    m_hwDeviceCtx = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_D3D11VA);
    if (!m_hwDeviceCtx) {
        return false;
    }

    auto* devHw = reinterpret_cast<AVHWDeviceContext*>(m_hwDeviceCtx->data);
    auto* d3d11Hw = reinterpret_cast<AVD3D11VADeviceContext*>(devHw->hwctx);
    d3d11Hw->device = m_device;
    m_device->AddRef();

    if (av_hwdevice_ctx_init(m_hwDeviceCtx) < 0) {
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
    framesCtx->sw_format = swPixFmt;
    framesCtx->width = static_cast<int>(width);
    framesCtx->height = static_cast<int>(height);
    framesCtx->initial_pool_size = 2;

    if (av_hwframe_ctx_init(m_hwFramesCtx) < 0) {
        Shutdown();
        return false;
    }

    m_codecCtx = avcodec_alloc_context3(codec);
    m_codecCtx->width = static_cast<int>(width);
    m_codecCtx->height = static_cast<int>(height);
    m_codecCtx->time_base = { 1, m_fps };
    m_codecCtx->framerate = { m_fps, 1 };
    m_codecCtx->pix_fmt = AV_PIX_FMT_D3D11;
    m_codecCtx->bit_rate = 30'000'000;  // 30 Mbps para imagen VR nítida
    m_codecCtx->max_b_frames = 0;       // Cero B-frames = mínima latencia motion-to-photon
    m_codecCtx->gop_size = m_fps * 2;   // Un IDR keyframe cada 2 segundos
    m_codecCtx->hw_frames_ctx = av_buffer_ref(m_hwFramesCtx);

    // Ajustes de ultra-baja latencia para NVIDIA RTX 2000 Ada (NVENC 8va gen)
    av_opt_set(m_codecCtx->priv_data, "preset", "p1", 0);
    av_opt_set(m_codecCtx->priv_data, "tune", "ull", 0);
    av_opt_set(m_codecCtx->priv_data, "zerolatency", "1", 0);
    av_opt_set(m_codecCtx->priv_data, "forced-idr", "1", 0);

    if (avcodec_open2(m_codecCtx, codec, nullptr) < 0) {
        Shutdown();
        return false;
    }

    m_frame = av_frame_alloc();
    m_pkt = av_packet_alloc();
    m_width = width;
    m_height = height;
    m_sourceFormat = texFormat;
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

    if (av_hwframe_get_buffer(m_codecCtx->hw_frames_ctx, m_frame, 0) < 0) {
        return;
    }

    auto* dstTex = reinterpret_cast<ID3D11Texture2D*>(m_frame->data[0]);
    UINT dstSubresource = static_cast<UINT>(reinterpret_cast<intptr_t>(m_frame->data[1]));

    m_context->CopySubresourceRegion(dstTex, dstSubresource, 0, 0, 0, sharedSteamVrTex, 0, nullptr);
    m_frame->pts = static_cast<int64_t>(frameId);

    if (avcodec_send_frame(m_codecCtx, m_frame) == 0) {
        while (avcodec_receive_packet(m_codecCtx, m_pkt) == 0) {
            bool isKeyframe = (m_pkt->flags & AV_PKT_FLAG_KEY) != 0;
            vr_bridge_send_video_frame(m_pkt->data, static_cast<size_t>(m_pkt->size), frameId, isKeyframe);
            av_packet_unref(m_pkt);
        }
    }

    av_frame_unref(m_frame);
}

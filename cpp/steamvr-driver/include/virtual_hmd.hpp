#pragma once
#include <openvr_driver.h>
#include <d3d11.h>
#include <dxgi.h>
#include <wrl/client.h>
#include <chrono>
#include <stdint.h>
#include "nvenc_encoder.hpp"

class VirtualHmdDriver : public vr::ITrackedDeviceServerDriver,
                         public vr::IVRDisplayComponent,
                         public vr::IVRVirtualDisplay {
private:
    uint32_t m_objectId = vr::k_unTrackedDeviceIndexInvalid;
    vr::VRInputComponentHandle_t m_proximityComponent = vr::k_ulInvalidInputComponentHandle;
    uint32_t m_eyeWidth = 1280;
    uint32_t m_eyeHeight = 1440;
    float m_fps = 60.0f;

    Microsoft::WRL::ComPtr<ID3D11Device> m_d3dDevice;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> m_d3dContext;
    uint64_t m_adapterLuid = 0;

    NvencEncoder m_encoder;
    uint64_t m_frameCounter = 0;
    std::chrono::steady_clock::time_point m_lastVsync = std::chrono::steady_clock::now();

    bool CreateNvidiaD3D11Device();

public:
    VirtualHmdDriver() = default;
    ~VirtualHmdDriver() = default;

    // vr::ITrackedDeviceServerDriver
    vr::EVRInitError Activate(uint32_t unObjectId) override;
    void Deactivate() override;
    void EnterStandby() override;
    void* GetComponent(const char* pchComponentNameAndVersion) override;
    void DebugRequest(const char* pchRequest, char* pchResponseBuffer, uint32_t unBufferSize) override;
    vr::DriverPose_t GetPose() override;

    void RunFrame();

    // vr::IVRDisplayComponent
    void GetWindowBounds(int32_t* pnX, int32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) override;
    bool IsDisplayOnDesktop() override;
    bool IsDisplayRealDisplay() override;
    void GetRecommendedRenderTargetSize(uint32_t* pnWidth, uint32_t* pnHeight) override;
    void GetEyeOutputViewport(vr::EVREye eEye, uint32_t* pnX, uint32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) override;
    void GetProjectionRaw(vr::EVREye eEye, float* pfLeft, float* pfRight, float* pfTop, float* pfBottom) override;
    vr::DistortionCoordinates_t ComputeDistortion(vr::EVREye eEye, float fU, float fV) override;
    bool ComputeInverseDistortion(vr::HmdVector2_t* pResult, vr::EVREye eEye, uint32_t unChannel, float fU, float fV) override;

    // vr::IVRVirtualDisplay
    void Present(const vr::PresentInfo_t* pPresentInfo, uint32_t unPresentInfoSize) override;
    void WaitForPresent() override;
    bool GetTimeSinceLastVsync(float* pfSecondsSinceLastVsync, uint64_t* pulFrameCounter) override;
};

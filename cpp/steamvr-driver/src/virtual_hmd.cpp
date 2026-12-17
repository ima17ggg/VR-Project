#include "virtual_hmd.hpp"
#include "vr_rust_bridge.h"
#include <cstdio>
#include <cstring>

using Microsoft::WRL::ComPtr;

// Espacio Chaperone precalibrado (3m x 3m) para que SteamVR NO se quede en negro esperando Room Setup
static const char* kDefaultChaperoneJson = R"JSON({
  "jsonid": "chaperone_info",
  "universes": [
    {
      "collision_bounds": [
        [[-1.5, 0.0, -1.5], [-1.5, 2.4, -1.5], [-1.5, 2.4, 1.5], [-1.5, 0.0, 1.5]],
        [[-1.5, 0.0, 1.5], [-1.5, 2.4, 1.5], [1.5, 2.4, 1.5], [1.5, 0.0, 1.5]],
        [[1.5, 0.0, 1.5], [1.5, 2.4, 1.5], [1.5, 2.4, -1.5], [1.5, 0.0, -1.5]],
        [[1.5, 0.0, -1.5], [1.5, 2.4, -1.5], [-1.5, 2.4, -1.5], [-1.5, 0.0, -1.5]]
      ],
      "play_area": [3.0, 3.0],
      "seated": {
        "translation": [0.0, 0.0, 0.0],
        "yaw": 0.0
      },
      "standing": {
        "translation": [0.0, 0.0, 0.0],
        "yaw": 0.0
      },
      "time": "Thu Dec 17 00:00:00 2026",
      "universeID": "2"
    }
  ],
  "version": 5
})JSON";

bool VirtualHmdDriver::CreateNvidiaD3D11Device() {
    ComPtr<IDXGIFactory1> factory;
    if (FAILED(CreateDXGIFactory1(__uuidof(IDXGIFactory1), reinterpret_cast<void**>(factory.GetAddressOf())))) {
        return false;
    }

    ComPtr<IDXGIAdapter1> selectedAdapter;
    ComPtr<IDXGIAdapter1> adapter;
    for (UINT i = 0; factory->EnumAdapters1(i, adapter.ReleaseAndGetAddressOf()) != DXGI_ERROR_NOT_FOUND; ++i) {
        DXGI_ADAPTER_DESC1 desc = {};
        if (SUCCEEDED(adapter->GetDesc1(&desc))) {
            if (desc.VendorId == 0x10DE) {
                selectedAdapter = adapter;
                m_adapterLuid = (static_cast<uint64_t>(desc.AdapterLuid.HighPart) << 32) |
                                static_cast<uint32_t>(desc.AdapterLuid.LowPart);
                break;
            }
            if (!selectedAdapter) {
                selectedAdapter = adapter;
                m_adapterLuid = (static_cast<uint64_t>(desc.AdapterLuid.HighPart) << 32) |
                                static_cast<uint32_t>(desc.AdapterLuid.LowPart);
            }
        }
    }

    D3D_DRIVER_TYPE driverType = selectedAdapter ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE;
    HRESULT hr = D3D11CreateDevice(
        selectedAdapter.Get(),
        driverType,
        nullptr,
        0,
        nullptr,
        0,
        D3D11_SDK_VERSION,
        m_d3dDevice.ReleaseAndGetAddressOf(),
        nullptr,
        m_d3dContext.ReleaseAndGetAddressOf()
    );
    return SUCCEEDED(hr);
}

vr::EVRInitError VirtualHmdDriver::Activate(uint32_t unObjectId) {
    m_objectId = unObjectId;

    int32_t cfgEyeW = vr::VRSettings()->GetInt32("driver_iosjoycon", "eyeWidth");
    int32_t cfgEyeH = vr::VRSettings()->GetInt32("driver_iosjoycon", "eyeHeight");
    float cfgFps = vr::VRSettings()->GetFloat("driver_iosjoycon", "refreshRate");
    if (cfgEyeW >= 640) m_eyeWidth = static_cast<uint32_t>(cfgEyeW);
    if (cfgEyeH >= 640) m_eyeHeight = static_cast<uint32_t>(cfgEyeH);
    if (cfgFps >= 30.0f) m_fps = cfgFps;

    if (!CreateNvidiaD3D11Device()) {
        if (vr::VRDriverLog()) vr::VRDriverLog()->Log("[iosjoycon] ERROR: No se pudo crear D3D11Device NVIDIA.\n");
        return vr::VRInitError_Driver_Failed;
    }

    m_encoder.SetDevice(m_d3dDevice.Get(), m_d3dContext.Get(), static_cast<int>(m_fps));

    vr::PropertyContainerHandle_t props = vr::VRProperties()->TrackedDeviceToPropertyContainer(m_objectId);
    vr::VRProperties()->SetStringProperty(props, vr::Prop_ModelNumber_String, "iOS_SteamVR_HMD");
    vr::VRProperties()->SetStringProperty(props, vr::Prop_ManufacturerName_String, "CustomRustVR");
    vr::VRProperties()->SetFloatProperty(props, vr::Prop_UserIpdMeters_Float, 0.063f);
    vr::VRProperties()->SetFloatProperty(props, vr::Prop_UserHeadToEyeDepthMeters_Float, 0.0f);
    vr::VRProperties()->SetFloatProperty(props, vr::Prop_DisplayFrequency_Float, m_fps);
    vr::VRProperties()->SetFloatProperty(props, vr::Prop_SecondsFromVsyncToPhotons_Float, 0.011f);
    vr::VRProperties()->SetUint64Property(props, vr::Prop_CurrentUniverseId_Uint64, 2);
    vr::VRProperties()->SetBoolProperty(props, vr::Prop_IsOnDesktop_Bool, false);

    // Evita que el casco entre en Standby (pantalla negra) aunque el casco esté quieto en la mesa
    vr::VRProperties()->SetBoolProperty(props, vr::Prop_IgnoreMotionForStandby_Bool, true);
    vr::VRProperties()->SetBoolProperty(props, vr::Prop_ContainsProximitySensor_Bool, true);
    vr::VRDriverInput()->CreateBooleanComponent(props, "/proximity", &m_proximityComponent);
    vr::VRDriverInput()->UpdateBooleanComponent(m_proximityComponent, true, 0.0);

    // Provee Chaperone listo para entrar directo al entorno VR sin quedarse en Room Setup negro
    vr::VRProperties()->SetStringProperty(props, vr::Prop_DriverProvidedChaperoneJson_String, kDefaultChaperoneJson);
    vr::VRProperties()->SetBoolProperty(props, vr::Prop_DriverProvidedChaperoneVisibility_Bool, false);

    if (m_adapterLuid != 0) {
        vr::VRProperties()->SetUint64Property(props, vr::Prop_GraphicsAdapterLuid_Uint64, m_adapterLuid);
    }

    if (vr::VRDriverLog()) {
        vr::VRDriverLog()->Log("[iosjoycon] HMD activado con sensor de proximidad y Chaperone listo.\n");
    }

    m_lastVsync = std::chrono::steady_clock::now();
    return vr::VRInitError_None;
}

void VirtualHmdDriver::Deactivate() {
    m_encoder.Shutdown();
    m_d3dContext.Reset();
    m_d3dDevice.Reset();
    m_objectId = vr::k_unTrackedDeviceIndexInvalid;
}

void VirtualHmdDriver::EnterStandby() {}

void* VirtualHmdDriver::GetComponent(const char* pchComponentNameAndVersion) {
    if (std::strcmp(pchComponentNameAndVersion, vr::IVRDisplayComponent_Version) == 0) {
        return static_cast<vr::IVRDisplayComponent*>(this);
    }
    if (std::strcmp(pchComponentNameAndVersion, vr::IVRVirtualDisplay_Version) == 0) {
        return static_cast<vr::IVRVirtualDisplay*>(this);
    }
    return nullptr;
}

void VirtualHmdDriver::DebugRequest(const char*, char* pchResponseBuffer, uint32_t unBufferSize) {
    if (unBufferSize >= 1) {
        pchResponseBuffer[0] = '\0';
    }
}

vr::DriverPose_t VirtualHmdDriver::GetPose() {
    HeadPoseC rustPose = vr_bridge_get_head_pose();

    vr::DriverPose_t pose = {};
    pose.poseIsValid = true;
    pose.result = vr::TrackingResult_Running_OK;
    pose.deviceIsConnected = true;
    pose.qWorldFromDriverRotation = { 1.0, 0.0, 0.0, 0.0 };
    pose.qDriverFromHeadRotation = { 1.0, 0.0, 0.0, 0.0 };

    pose.vecPosition[0] = rustPose.pos[0];
    pose.vecPosition[1] = rustPose.pos[1];
    pose.vecPosition[2] = rustPose.pos[2];
    pose.qRotation = { rustPose.rot[0], rustPose.rot[1], rustPose.rot[2], rustPose.rot[3] };
    return pose;
}

void VirtualHmdDriver::RunFrame() {
    if (m_objectId != vr::k_unTrackedDeviceIndexInvalid) {
        if (m_proximityComponent != vr::k_ulInvalidInputComponentHandle) {
            vr::VRDriverInput()->UpdateBooleanComponent(m_proximityComponent, true, 0.0);
        }
        vr::VRServerDriverHost()->TrackedDevicePoseUpdated(m_objectId, GetPose(), sizeof(vr::DriverPose_t));
    }
}

void VirtualHmdDriver::GetWindowBounds(int32_t* pnX, int32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) {
    *pnX = 0;
    *pnY = 0;
    *pnWidth = m_eyeWidth * 2;
    *pnHeight = m_eyeHeight;
}

bool VirtualHmdDriver::IsDisplayOnDesktop() {
    return false;
}

bool VirtualHmdDriver::IsDisplayRealDisplay() {
    return false;
}

void VirtualHmdDriver::GetRecommendedRenderTargetSize(uint32_t* pnWidth, uint32_t* pnHeight) {
    *pnWidth = m_eyeWidth;
    *pnHeight = m_eyeHeight;
}

void VirtualHmdDriver::GetEyeOutputViewport(vr::EVREye eEye, uint32_t* pnX, uint32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) {
    *pnY = 0;
    *pnWidth = m_eyeWidth;
    *pnHeight = m_eyeHeight;
    *pnX = (eEye == vr::Eye_Left) ? 0 : m_eyeWidth;
}

void VirtualHmdDriver::GetProjectionRaw(vr::EVREye, float* pfLeft, float* pfRight, float* pfTop, float* pfBottom) {
    *pfLeft = -1.0f;
    *pfRight = 1.0f;
    *pfTop = -1.0f;
    *pfBottom = 1.0f;
}

vr::DistortionCoordinates_t VirtualHmdDriver::ComputeDistortion(vr::EVREye, float fU, float fV) {
    vr::DistortionCoordinates_t coords = {};
    coords.rfRed[0] = fU;
    coords.rfRed[1] = fV;
    coords.rfGreen[0] = fU;
    coords.rfGreen[1] = fV;
    coords.rfBlue[0] = fU;
    coords.rfBlue[1] = fV;
    return coords;
}

bool VirtualHmdDriver::ComputeInverseDistortion(vr::HmdVector2_t* pResult, vr::EVREye, uint32_t, float fU, float fV) {
    if (pResult) {
        pResult->v[0] = fU;
        pResult->v[1] = fV;
    }
    return true;
}

void VirtualHmdDriver::Present(const vr::PresentInfo_t* pPresentInfo, uint32_t) {
    if (!pPresentInfo || !pPresentInfo->backbufferTextureHandle || !m_d3dDevice) {
        return;
    }

    ComPtr<ID3D11Texture2D> sharedTex;
    HANDLE texHandle = reinterpret_cast<HANDLE>(static_cast<uintptr_t>(pPresentInfo->backbufferTextureHandle));
    HRESULT hr = m_d3dDevice->OpenSharedResource(
        texHandle,
        __uuidof(ID3D11Texture2D),
        reinterpret_cast<void**>(sharedTex.GetAddressOf())
    );
    if (FAILED(hr)) {
        if (m_frameCounter == 0 && vr::VRDriverLog()) {
            char msg[128];
            std::snprintf(msg, sizeof(msg), "[iosjoycon] OpenSharedResource fallo con HRESULT=0x%08X\n", static_cast<unsigned>(hr));
            vr::VRDriverLog()->Log(msg);
        }
        return;
    }

    ComPtr<IDXGIKeyedMutex> keyedMutex;
    bool locked = false;
    if (SUCCEEDED(sharedTex.As(&keyedMutex))) {
        if (keyedMutex->AcquireSync(0, 15) != S_OK) {
            return;
        }
        locked = true;
    }

    m_encoder.EncodeAndSend(sharedTex.Get(), pPresentInfo->nFrameId);

    if (locked) {
        keyedMutex->ReleaseSync(0);
    }

    m_frameCounter++;
    m_lastVsync = std::chrono::steady_clock::now();
}

void VirtualHmdDriver::WaitForPresent() {}

bool VirtualHmdDriver::GetTimeSinceLastVsync(float* pfSecondsSinceLastVsync, uint64_t* pulFrameCounter) {
    auto now = std::chrono::steady_clock::now();
    *pfSecondsSinceLastVsync = std::chrono::duration<float>(now - m_lastVsync).count();
    *pulFrameCounter = m_frameCounter;
    return true;
}

#include "driver_provider.hpp"
#include "vr_rust_bridge.h"

vr::EVRInitError ServerDriverProvider::Init(vr::IVRDriverContext* pDriverContext) {
    VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

    int32_t port = vr::VRSettings()->GetInt32("driver_iosjoycon", "udpPort");
    uint16_t udpPort = (port > 0 && port <= 65535) ? static_cast<uint16_t>(port) : 9944;

    vr_bridge_init(udpPort);

    vr::VRServerDriverHost()->TrackedDeviceAdded(
        "IOS-HMD-001",
        vr::TrackedDeviceClass_HMD,
        &m_hmd
    );
    vr::VRServerDriverHost()->TrackedDeviceAdded(
        "JOYCON-LEFT-001",
        vr::TrackedDeviceClass_Controller,
        &m_leftController
    );
    vr::VRServerDriverHost()->TrackedDeviceAdded(
        "JOYCON-RIGHT-001",
        vr::TrackedDeviceClass_Controller,
        &m_rightController
    );

    return vr::VRInitError_None;
}

void ServerDriverProvider::Cleanup() {
    VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

const char* const* ServerDriverProvider::GetInterfaceVersions() {
    return vr::k_InterfaceVersions;
}

void ServerDriverProvider::RunFrame() {
    m_hmd.RunFrame();
    m_leftController.RunFrame();
    m_rightController.RunFrame();

    // Reenvía eventos de vibración háptica de los juegos VR hacia el HD Rumble del Joy-Con en Rust
    vr::VREvent_t ev = {};
    while (vr::VRServerDriverHost()->PollNextEvent(&ev, sizeof(ev))) {
        if (ev.eventType == vr::VREvent_Input_HapticVibration) {
            const auto& hap = ev.data.hapticVibration;
            if (hap.componentHandle == m_leftController.GetHapticComponent()) {
                vr_bridge_trigger_haptic(0, hap.fAmplitude);
            } else if (hap.componentHandle == m_rightController.GetHapticComponent()) {
                vr_bridge_trigger_haptic(1, hap.fAmplitude);
            }
        }
    }
}

bool ServerDriverProvider::ShouldBlockStandbyMode() {
    // Evita que SteamVR apague la pantalla en negro a los 5 segundos
    return true;
}

void ServerDriverProvider::EnterStandby() {}

void ServerDriverProvider::LeaveStandby() {}

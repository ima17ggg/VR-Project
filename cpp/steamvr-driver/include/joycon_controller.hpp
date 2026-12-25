#pragma once
#include <openvr_driver.h>
#include <stdint.h>

class JoyConControllerDriver : public vr::ITrackedDeviceServerDriver {
private:
    bool m_isRight = false;
    uint32_t m_objectId = vr::k_unTrackedDeviceIndexInvalid;

    vr::VRInputComponentHandle_t m_btnPrimary = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_btnPrimaryTouch = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_btnSecondary = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_btnSecondaryTouch = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_btnSystem = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_btnStick = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_btnStickTouch = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_thumbrestTouch = vr::k_ulInvalidInputComponentHandle;

    vr::VRInputComponentHandle_t m_stickX = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_stickY = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_triggerVal = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_triggerClick = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_triggerTouch = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_gripVal = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_gripTouch = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_skeleton = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t m_haptic = vr::k_ulInvalidInputComponentHandle;

public:
    explicit JoyConControllerDriver(bool isRightHand);
    ~JoyConControllerDriver() = default;

    // vr::ITrackedDeviceServerDriver
    vr::EVRInitError Activate(uint32_t unObjectId) override;
    void Deactivate() override;
    void EnterStandby() override;
    void* GetComponent(const char* pchComponentNameAndVersion) override;
    void DebugRequest(const char* pchRequest, char* pchResponseBuffer, uint32_t unBufferSize) override;
    vr::DriverPose_t GetPose() override;

    void RunFrame();
    vr::VRInputComponentHandle_t GetHapticComponent() const { return m_haptic; }
};

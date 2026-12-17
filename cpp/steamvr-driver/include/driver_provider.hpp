#pragma once
#include <openvr_driver.h>
#include "virtual_hmd.hpp"

class ServerDriverProvider : public vr::IServerTrackedDeviceProvider {
private:
    VirtualHmdDriver m_hmd;

public:
    vr::EVRInitError Init(vr::IVRDriverContext* pDriverContext) override;
    void Cleanup() override;
    const char* const* GetInterfaceVersions() override;
    void RunFrame() override;
    bool ShouldBlockStandbyMode() override;
    void EnterStandby() override;
    void LeaveStandby() override;
};

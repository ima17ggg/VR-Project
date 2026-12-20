#include "joycon_controller.hpp"
#include "vr_rust_bridge.h"
#include <cmath>

JoyConControllerDriver::JoyConControllerDriver(bool isRightHand)
    : m_isRight(isRightHand) {}

vr::EVRInitError JoyConControllerDriver::Activate(uint32_t unObjectId) {
    m_objectId = unObjectId;
    vr::PropertyContainerHandle_t props = vr::VRProperties()->TrackedDeviceToPropertyContainer(m_objectId);

    vr::VRProperties()->SetStringProperty(props, vr::Prop_ControllerType_String, "oculus_touch");
    vr::VRProperties()->SetStringProperty(props, vr::Prop_InputProfilePath_String, "{oculus}/input/touch_profile.json");
    vr::VRProperties()->SetStringProperty(props, vr::Prop_ManufacturerName_String, "Oculus");
    vr::VRProperties()->SetStringProperty(
        props,
        vr::Prop_ModelNumber_String,
        m_isRight ? "Oculus Quest2 (Right Controller)" : "Oculus Quest2 (Left Controller)"
    );
    vr::VRProperties()->SetStringProperty(
        props,
        vr::Prop_RenderModelName_String,
        m_isRight ? "{oculus}oculus_quest2_controller_right" : "{oculus}oculus_quest2_controller_left"
    );
    vr::VRProperties()->SetInt32Property(
        props,
        vr::Prop_ControllerRoleHint_Int32,
        m_isRight ? vr::TrackedControllerRole_RightHand : vr::TrackedControllerRole_LeftHand
    );
    vr::VRProperties()->SetUint64Property(props, vr::Prop_CurrentUniverseId_Uint64, 2);

    auto* input = vr::VRDriverInput();
    if (m_isRight) {
        input->CreateBooleanComponent(props, "/input/a/click", &m_btnPrimary);
        input->CreateBooleanComponent(props, "/input/a/touch", &m_btnPrimaryTouch);
        input->CreateBooleanComponent(props, "/input/b/click", &m_btnSecondary);
        input->CreateBooleanComponent(props, "/input/b/touch", &m_btnSecondaryTouch);
    } else {
        input->CreateBooleanComponent(props, "/input/x/click", &m_btnPrimary);
        input->CreateBooleanComponent(props, "/input/x/touch", &m_btnPrimaryTouch);
        input->CreateBooleanComponent(props, "/input/y/click", &m_btnSecondary);
        input->CreateBooleanComponent(props, "/input/y/touch", &m_btnSecondaryTouch);
    }
    input->CreateBooleanComponent(props, "/input/system/click", &m_btnSystem);
    input->CreateBooleanComponent(props, "/input/joystick/click", &m_btnStick);
    input->CreateBooleanComponent(props, "/input/joystick/touch", &m_btnStickTouch);
    input->CreateBooleanComponent(props, "/input/thumbrest/touch", &m_thumbrestTouch);

    input->CreateScalarComponent(props, "/input/joystick/x", &m_stickX,
                                 vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided);
    input->CreateScalarComponent(props, "/input/joystick/y", &m_stickY,
                                 vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided);

    input->CreateScalarComponent(props, "/input/trigger/value", &m_triggerVal,
                                 vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
    input->CreateBooleanComponent(props, "/input/trigger/click", &m_triggerClick);
    input->CreateBooleanComponent(props, "/input/trigger/touch", &m_triggerTouch);

    input->CreateScalarComponent(props, "/input/grip/value", &m_gripVal,
                                 vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
    input->CreateBooleanComponent(props, "/input/grip/touch", &m_gripTouch);

    input->CreateHapticComponent(props, "/output/haptic", &m_haptic);
    return vr::VRInitError_None;
}

void JoyConControllerDriver::Deactivate() {
    m_objectId = vr::k_unTrackedDeviceIndexInvalid;
}

void JoyConControllerDriver::EnterStandby() {}

void* JoyConControllerDriver::GetComponent(const char*) {
    return nullptr;
}

void JoyConControllerDriver::DebugRequest(const char*, char* pchResponseBuffer, uint32_t unBufferSize) {
    if (unBufferSize >= 1) {
        pchResponseBuffer[0] = '\0';
    }
}

vr::DriverPose_t JoyConControllerDriver::GetPose() {
    ControllerStateC st = vr_bridge_get_controller_state(m_isRight ? 1 : 0);

    vr::DriverPose_t pose = {};
    pose.qWorldFromDriverRotation = { 1.0, 0.0, 0.0, 0.0 };
    pose.qDriverFromHeadRotation = { 1.0, 0.0, 0.0, 0.0 };
    pose.deviceIsConnected = st.connected;
    pose.poseIsValid = st.connected;
    pose.result = st.connected ? vr::TrackingResult_Running_OK : vr::TrackingResult_Uninitialized;

    if (st.connected) {
        pose.vecPosition[0] = st.pos[0];
        pose.vecPosition[1] = st.pos[1];
        pose.vecPosition[2] = st.pos[2];
        pose.qRotation = { st.rot[0], st.rot[1], st.rot[2], st.rot[3] };
    }
    return pose;
}

void JoyConControllerDriver::RunFrame() {
    if (m_objectId == vr::k_unTrackedDeviceIndexInvalid) {
        return;
    }

    ControllerStateC st = vr_bridge_get_controller_state(m_isRight ? 1 : 0);

    vr::DriverPose_t pose = {};
    pose.qWorldFromDriverRotation = { 1.0, 0.0, 0.0, 0.0 };
    pose.qDriverFromHeadRotation = { 1.0, 0.0, 0.0, 0.0 };
    pose.deviceIsConnected = st.connected;
    pose.poseIsValid = st.connected;
    pose.result = st.connected ? vr::TrackingResult_Running_OK : vr::TrackingResult_Uninitialized;
    if (st.connected) {
        pose.vecPosition[0] = st.pos[0];
        pose.vecPosition[1] = st.pos[1];
        pose.vecPosition[2] = st.pos[2];
        pose.qRotation = { st.rot[0], st.rot[1], st.rot[2], st.rot[3] };
    }

    vr::VRServerDriverHost()->TrackedDevicePoseUpdated(m_objectId, pose, sizeof(vr::DriverPose_t));

    if (!st.connected) {
        return;
    }

    auto* input = vr::VRDriverInput();
    bool triggerPressed = st.trigger > 0.5f;
    bool gripPressed = st.grip > 0.5f;

    input->UpdateBooleanComponent(m_btnPrimary, st.btn_primary, 0.0);
    input->UpdateBooleanComponent(m_btnPrimaryTouch, st.btn_primary, 0.0);
    input->UpdateBooleanComponent(m_btnSecondary, st.btn_secondary, 0.0);
    input->UpdateBooleanComponent(m_btnSecondaryTouch, st.btn_secondary, 0.0);
    input->UpdateBooleanComponent(m_btnSystem, st.btn_system, 0.0);

    // IMPORTANTE PARA VRCHAT:
    // En Oculus Touch, si TODOS los sensores capacitivos (/touch) están en false, VRChat activa
    // el gesto "HandOpen" (Gesture = 2), que en casi todos los avatares cambia la cara a ojos
    // cerrados y boca abierta. Al mantener pulgar e índice en reposo capacitivo (true por defecto),
    // el avatar permanece en estado Neutral (Gesture = 0 = expresión facial normal).
    // Si presionas solo Grip (L/R) sin Trigger, soltamos trigger/touch para hacer el gesto de Apuntar (Point).
    bool restingThumbTouch = true;
    bool restingIndexTouch = !gripPressed || triggerPressed;

    input->UpdateBooleanComponent(m_btnStick, st.btn_stick, 0.0);
    input->UpdateBooleanComponent(m_btnStickTouch, restingThumbTouch, 0.0);
    input->UpdateBooleanComponent(m_thumbrestTouch, restingThumbTouch, 0.0);
    input->UpdateScalarComponent(m_stickX, st.stick_x, 0.0);
    input->UpdateScalarComponent(m_stickY, st.stick_y, 0.0);

    input->UpdateScalarComponent(m_triggerVal, st.trigger, 0.0);
    input->UpdateBooleanComponent(m_triggerClick, triggerPressed, 0.0);
    input->UpdateBooleanComponent(m_triggerTouch, restingIndexTouch, 0.0);

    input->UpdateScalarComponent(m_gripVal, st.grip, 0.0);
    input->UpdateBooleanComponent(m_gripTouch, gripPressed, 0.0);
}

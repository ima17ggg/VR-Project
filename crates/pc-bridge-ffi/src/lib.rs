mod udp_streamer;

use joycon_tracker::JoyConManager;
use std::sync::{Arc, OnceLock};
use udp_streamer::UdpStreamer;
use vr_protocol::HeadPose6DoF;

/// Estructura exportada por FFI hacia C++ (mismo layout binario que `HeadPose6DoF`).
pub type HeadPoseC = HeadPose6DoF;

/// Estado completo de un mando Joy-Con exportado a C++ (`vr_rust_bridge.h`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ControllerStateC {
    pub connected: bool,
    pub pos: [f64; 3],
    pub rot: [f64; 4],
    pub stick_x: f32,
    pub stick_y: f32,
    pub trigger: f32,
    pub grip: f32,
    pub btn_primary: bool,
    pub btn_secondary: bool,
    pub btn_system: bool,
    pub btn_stick: bool,
}

impl Default for ControllerStateC {
    fn default() -> Self {
        Self {
            connected: false,
            pos: [0.0; 3],
            rot: [1.0, 0.0, 0.0, 0.0],
            stick_x: 0.0,
            stick_y: 0.0,
            trigger: 0.0,
            grip: 0.0,
            btn_primary: false,
            btn_secondary: false,
            btn_system: false,
            btn_stick: false,
        }
    }
}

static STREAMER: OnceLock<Arc<UdpStreamer>> = OnceLock::new();
static JOYCONS: OnceLock<Arc<JoyConManager>> = OnceLock::new();

/// Inicializa el servidor UDP (ej. 9944) y el hilo Bluetooth de los Joy-Cons a 200 Hz.
#[no_mangle]
pub extern "C" fn vr_bridge_init(port: u16) -> bool {
    if JOYCONS.get().is_none() {
        let _ = JOYCONS.set(JoyConManager::start());
    }
    if STREAMER.get().is_some() {
        return true;
    }
    match UdpStreamer::bind_and_start(port) {
        Ok(streamer) => {
            let _ = STREAMER.set(streamer);
            true
        }
        Err(_) => false,
    }
}

/// Obtiene la última pose 6DoF enviada por ARKit desde el iPhone.
#[no_mangle]
pub extern "C" fn vr_bridge_get_head_pose() -> HeadPoseC {
    if let Some(mgr) = JOYCONS.get() {
        if mgr.take_head_recenter_request() {
            if let Some(s) = STREAMER.get() {
                s.reset_head_origin();
            }
        }
    }
    STREAMER
        .get()
        .map(|s| s.latest_head_pose())
        .unwrap_or_default()
}

/// Obtiene pose 3D + botones del Joy-Con (`hand`: 0 = Izquierdo, 1 = Derecho).
#[no_mangle]
pub extern "C" fn vr_bridge_get_controller_state(hand: u8) -> ControllerStateC {
    let Some(mgr) = JOYCONS.get() else {
        return ControllerStateC::default();
    };
    let head = vr_bridge_get_head_pose();
    let (snap, pos) = mgr.controller_pose_and_inputs(hand as usize, head.pos, head.rot);

    ControllerStateC {
        connected: snap.connected,
        pos,
        rot: snap.rot,
        stick_x: snap.stick_x,
        stick_y: snap.stick_y,
        trigger: snap.trigger,
        grip: snap.grip,
        btn_primary: snap.btn_primary,
        btn_secondary: snap.btn_secondary,
        btn_system: snap.btn_system,
        btn_stick: snap.btn_stick,
    }
}

/// Dispara un pulso de vibración HD Rumble en el Joy-Con (`hand`: 0 = Izq, 1 = Der).
#[no_mangle]
pub extern "C" fn vr_bridge_trigger_haptic(hand: u8, amplitude: f32) {
    if let Some(mgr) = JOYCONS.get() {
        mgr.request_haptic(hand as usize, amplitude);
    }
}

/// Envía un fotograma H.264 Annex-B codificado por NVENC al iPhone fragmentado por UDP.
///
/// # Safety
/// `data_ptr` debe apuntar a un bloque válido de `data_len` bytes durante la llamada.
#[no_mangle]
pub unsafe extern "C" fn vr_bridge_send_video_frame(
    data_ptr: *const u8,
    data_len: usize,
    frame_id: u64,
    is_keyframe: bool,
) {
    if data_ptr.is_null() || data_len == 0 {
        return;
    }
    let Some(streamer) = STREAMER.get() else {
        return;
    };
    let slice = unsafe { std::slice::from_raw_parts(data_ptr, data_len) };
    streamer.send_video_frame(slice, frame_id, is_keyframe);
}

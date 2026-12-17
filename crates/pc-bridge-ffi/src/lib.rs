mod udp_streamer;

use std::sync::{Arc, OnceLock};
use udp_streamer::UdpStreamer;
use vr_protocol::HeadPose6DoF;

/// Estructura exportada por FFI hacia C++ (mismo layout binario que `HeadPose6DoF`).
pub type HeadPoseC = HeadPose6DoF;

static STREAMER: OnceLock<Arc<UdpStreamer>> = OnceLock::new();

/// Inicializa el servidor UDP en el puerto indicado (ej. 9944).
#[no_mangle]
pub extern "C" fn vr_bridge_init(port: u16) -> bool {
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
    STREAMER
        .get()
        .map(|s| s.latest_head_pose())
        .unwrap_or_default()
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

mod jitter_buffer;

use jitter_buffer::JitterBuffer;
use std::ffi::CStr;
use std::net::{SocketAddr, UdpSocket};
use std::os::raw::c_char;
use std::sync::{Arc, OnceLock};
use std::thread;
use vr_protocol::HeadPose6DoF;

pub type VideoFrameCallback = extern "C" fn(data: *const u8, len: usize, is_keyframe: bool);

struct IosClient {
    socket: UdpSocket,
    pc_addr: SocketAddr,
}

static CLIENT: OnceLock<Arc<IosClient>> = OnceLock::new();

/// Conecta con el servidor UDP de la PC y registra el callback que entregará frames H.264 a Swift.
///
/// # Safety
/// `pc_ip` debe ser una cadena C válida terminada en nulo (`\0`).
#[no_mangle]
pub unsafe extern "C" fn ios_client_connect(
    pc_ip: *const c_char,
    port: u16,
    on_video_frame: VideoFrameCallback,
) -> bool {
    if pc_ip.is_null() {
        return false;
    }
    if CLIENT.get().is_some() {
        return true;
    }

    let Ok(ip_str) = unsafe { CStr::from_ptr(pc_ip) }.to_str() else {
        return false;
    };
    let Ok(pc_addr) = format!("{}:{}", ip_str.trim(), port).parse::<SocketAddr>() else {
        return false;
    };
    let Ok(socket) = UdpSocket::bind("0.0.0.0:0") else {
        return false;
    };

    let client = Arc::new(IosClient { socket, pc_addr });

    // Enviamos pose inicial v2 (57 bytes) para que la PC descubra nuestra IP
    let mut init_pkt = [0u8; 57];
    init_pkt[..56].copy_from_slice(&HeadPose6DoF::default().to_le_bytes());
    init_pkt[56] = 2;
    let _ = client.socket.send_to(&init_pkt, pc_addr);

    let client_rx = Arc::clone(&client);
    let _ = thread::Builder::new()
        .name("ios-udp-video-rx".into())
        .spawn(move || {
            let mut buf = [0u8; 2048];
            let mut jitter = JitterBuffer::new(3);

            while let Ok((len, _)) = client_rx.socket.recv_from(&mut buf) {
                if let Some((_frame_id, is_keyframe, full_frame)) = jitter.push_packet(&buf[..len])
                {
                    on_video_frame(full_frame.as_ptr(), full_frame.len(), is_keyframe);
                }
            }
        });

    let _ = CLIENT.set(client);
    true
}

/// Envía la pose 6DoF de ARKit hacia la PC.
#[no_mangle]
pub extern "C" fn ios_client_send_pose(
    px: f64,
    py: f64,
    pz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) {
    let Some(client) = CLIENT.get() else {
        return;
    };
    let pose = HeadPose6DoF {
        pos: [px, py, pz],
        rot: [qw, qx, qy, qz],
    };
    let mut pkt = [0u8; 57];
    pkt[..56].copy_from_slice(&pose.to_le_bytes());
    pkt[56] = 2; // Protocolo v2: orientacion Landscape Right directa sin offset de -90 grados
    let _ = client.socket.send_to(&pkt, client.pc_addr);
}

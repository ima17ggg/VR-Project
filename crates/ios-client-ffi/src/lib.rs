mod jitter_buffer;

use jitter_buffer::JitterBuffer;
use std::ffi::CStr;
use std::net::{IpAddr, Ipv4Addr, SocketAddr, UdpSocket};
use std::os::raw::c_char;
use std::sync::{Arc, Mutex, OnceLock};
use std::thread;
use std::time::{Duration, Instant};
use vr_protocol::{HeadPose6DoF, DISCOVERY_REQ_MAGIC, DISCOVERY_RES_MAGIC};

pub type VideoFrameCallback = extern "C" fn(data: *const u8, len: usize, is_keyframe: bool);

struct IosClient {
    socket: UdpSocket,
    pc_addr: Mutex<SocketAddr>,
}

static CLIENT: OnceLock<Arc<IosClient>> = OnceLock::new();

/// Obtiene la IPv4 local activa del iPhone consultando la tabla de ruteo del SO (sin enviar paquetes).
fn detect_local_ipv4() -> Option<[u8; 4]> {
    let candidates = [
        ("8.8.8.8", 80u16),
        ("192.168.100.1", 80),
        ("192.168.1.1", 80),
        ("192.168.0.1", 80),
        ("10.0.0.1", 80),
        ("172.20.10.1", 80), // Hotspot personal de iOS
    ];

    for target in candidates {
        if let Ok(probe) = UdpSocket::bind("0.0.0.0:0") {
            if probe.connect(target).is_ok() {
                if let Ok(local) = probe.local_addr() {
                    if let IpAddr::V4(ip) = local.ip() {
                        if !ip.is_loopback() && !ip.is_unspecified() {
                            return Some(ip.octets());
                        }
                    }
                }
            }
        }
    }
    None
}

fn check_discovery_reply(sock: &UdpSocket) -> Option<IpAddr> {
    let mut buf = [0u8; 64];
    while let Ok((len, peer)) = sock.recv_from(&mut buf) {
        if len >= DISCOVERY_RES_MAGIC.len()
            && &buf[..DISCOVERY_RES_MAGIC.len()] == DISCOVERY_RES_MAGIC
        {
            return Some(peer.ip());
        }
    }
    None
}

/// Busca automáticamente la IP de la PC con SteamVR abierto en la red Wi-Fi local.
/// Funciona con Apple ID gratuito (Sideloadly) combinando broadcast + barrido rápido de subred `/24`.
///
/// # Safety
/// `out_ip_buf` debe apuntar a un buffer escribible de al menos `buf_len` bytes.
#[no_mangle]
pub unsafe extern "C" fn ios_client_discover_pc(
    port: u16,
    timeout_ms: u32,
    out_ip_buf: *mut c_char,
    buf_len: usize,
) -> bool {
    if out_ip_buf.is_null() || buf_len < 16 {
        return false;
    }

    let Ok(sock) = UdpSocket::bind("0.0.0.0:0") else {
        return false;
    };
    let _ = sock.set_broadcast(true);
    let _ = sock.set_nonblocking(true);

    let write_ip = |ip: IpAddr| -> bool {
        let s = ip.to_string();
        let bytes = s.as_bytes();
        if bytes.len() + 1 > buf_len {
            return false;
        }
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr() as *const c_char, out_ip_buf, bytes.len());
            *out_ip_buf.add(bytes.len()) = 0;
        }
        true
    };

    // 1. Intento inmediato por Broadcast global y Broadcast dirigido de subred
    let _ = sock.send_to(DISCOVERY_REQ_MAGIC, ("255.255.255.255", port));
    let local_octets = detect_local_ipv4();
    if let Some([a, b, c, _]) = local_octets {
        let subnet_bcast = SocketAddr::from((Ipv4Addr::new(a, b, c, 255), port));
        let _ = sock.send_to(DISCOVERY_REQ_MAGIC, subnet_bcast);
    }

    let quick_wait = Instant::now();
    while quick_wait.elapsed() < Duration::from_millis(35) {
        if let Some(ip) = check_discovery_reply(&sock) {
            return write_ip(ip);
        }
        thread::sleep(Duration::from_millis(4));
    }

    // 2. Barrido Unicast ultrarrápido de la subred /24 (no requiere entitlement de Multicast de pago en iOS)
    if let Some([a, b, c, my_host]) = local_octets {
        for host in 1u8..=254u8 {
            if host == my_host {
                continue;
            }
            let target = SocketAddr::from((Ipv4Addr::new(a, b, c, host), port));
            let _ = sock.send_to(DISCOVERY_REQ_MAGIC, target);

            if host % 24 == 0 {
                if let Some(ip) = check_discovery_reply(&sock) {
                    return write_ip(ip);
                }
                thread::sleep(Duration::from_millis(2));
            }
        }
    }

    // 3. Espera restante hasta completar timeout_ms
    let deadline = Instant::now() + Duration::from_millis(timeout_ms.max(100) as u64);
    while Instant::now() < deadline {
        if let Some(ip) = check_discovery_reply(&sock) {
            return write_ip(ip);
        }
        thread::sleep(Duration::from_millis(10));
    }

    false
}

/// Conecta (o actualiza la IP destino) con el servidor UDP de la PC y registra el callback H.264.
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

    let Ok(ip_str) = unsafe { CStr::from_ptr(pc_ip) }.to_str() else {
        return false;
    };
    let Ok(pc_addr) = format!("{}:{}", ip_str.trim(), port).parse::<SocketAddr>() else {
        return false;
    };

    let send_handshake = |sock: &UdpSocket, addr: SocketAddr| {
        let mut init_pkt = [0u8; 57];
        init_pkt[..56].copy_from_slice(&HeadPose6DoF::default().to_le_bytes());
        init_pkt[56] = 2;
        let _ = sock.send_to(&init_pkt, addr);
    };

    if let Some(existing) = CLIENT.get() {
        if let Ok(mut guard) = existing.pc_addr.lock() {
            *guard = pc_addr;
        }
        send_handshake(&existing.socket, pc_addr);
        return true;
    }

    let Ok(socket) = UdpSocket::bind("0.0.0.0:0") else {
        return false;
    };

    let client = Arc::new(IosClient {
        socket,
        pc_addr: Mutex::new(pc_addr),
    });

    send_handshake(&client.socket, pc_addr);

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
    let Ok(target) = client.pc_addr.lock().map(|g| *g) else {
        return;
    };
    let pose = HeadPose6DoF {
        pos: [px, py, pz],
        rot: [qw, qx, qy, qz],
    };
    let mut pkt = [0u8; 57];
    pkt[..56].copy_from_slice(&pose.to_le_bytes());
    pkt[56] = 2;
    let _ = client.socket.send_to(&pkt, target);
}

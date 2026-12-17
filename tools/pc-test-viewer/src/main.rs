use std::collections::BTreeMap;
use std::env;
use std::fs::File;
use std::io::Write;
use std::net::UdpSocket;
use std::time::{Duration, Instant};
use vr_protocol::{HeadPose6DoF, VideoChunkHeader, DEFAULT_UDP_PORT};

/// Cliente de prueba local en Windows:
/// Simula un iPhone moviendo suavemente la cabeza y verifica que SteamVR + NVENC
/// están enviando fotogramas H.264 por UDP (opcionalmente guarda `capture.h264`).
fn main() -> std::io::Result<()> {
    let args: Vec<String> = env::args().collect();
    let dump_h264 = args.iter().any(|a| a == "--dump");
    let server_addr = format!("127.0.0.1:{}", DEFAULT_UDP_PORT);

    let socket = UdpSocket::bind("0.0.0.0:0")?;
    socket.set_read_timeout(Some(Duration::from_millis(16)))?;

    let mut dump_file = if dump_h264 {
        println!("[pc-test-viewer] Guardando stream H.264 en capture.h264 (reproducible con VLC/ffplay)...");
        Some(File::create("capture.h264")?)
    } else {
        None
    };

    println!(
        "[pc-test-viewer] Conectando a SteamVR en {} (usa --dump para grabar capture.h264)...",
        server_addr
    );

    let start = Instant::now();
    let mut stats_timer = Instant::now();
    let mut frames_received = 0u64;
    let mut bytes_received = 0usize;
    let mut keyframes_received = 0u64;

    let mut buf = [0u8; 2048];
    let mut pending: BTreeMap<u64, (u16, bool, BTreeMap<u16, Vec<u8>>)> = BTreeMap::new();

    loop {
        // 1. Simulamos rotación suave de cabeza (yaw) a ~60 Hz para verlo en SteamVR View
        let t = start.elapsed().as_secs_f64();
        let half_yaw = (t.sin() * 0.35) * 0.5;
        let pose = HeadPose6DoF {
            pos: [0.0, 1.6, 0.0],
            rot: [half_yaw.cos(), 0.0, half_yaw.sin(), 0.0],
        };
        let _ = socket.send_to(&pose.to_le_bytes(), &server_addr);

        // 2. Drenamos paquetes UDP de video disponibles
        while let Ok((len, _)) = socket.recv_from(&mut buf) {
            if let Some((hdr, payload)) = VideoChunkHeader::parse(&buf[..len]) {
                let entry = pending
                    .entry(hdr.frame_id)
                    .or_insert_with(|| (hdr.total_chunks, hdr.is_keyframe, BTreeMap::new()));
                entry.2.insert(hdr.chunk_idx, payload.to_vec());

                if entry.2.len() == hdr.total_chunks as usize {
                    let (_, is_idr, chunks) = pending.remove(&hdr.frame_id).unwrap();
                    let mut frame_bytes = Vec::new();
                    for (_, c) in chunks {
                        frame_bytes.extend_from_slice(&c);
                    }

                    frames_received += 1;
                    bytes_received += frame_bytes.len();
                    if is_idr {
                        keyframes_received += 1;
                    }

                    if let Some(f) = dump_file.as_mut() {
                        f.write_all(&frame_bytes)?;
                    }
                    pending.retain(|&id, _| id + 3 >= hdr.frame_id);
                }
            }
        }

        if stats_timer.elapsed() >= Duration::from_secs(1) {
            let mbps = (bytes_received as f64 * 8.0) / 1_000_000.0;
            println!(
                "[SteamVR Stream] {} FPS | {:.2} Mbps | Keyframes IDR: {}",
                frames_received, mbps, keyframes_received
            );
            frames_received = 0;
            bytes_received = 0;
            stats_timer = Instant::now();
        }
    }
}

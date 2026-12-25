use crate::hand_tracker::OpticalHandTracker;
use std::net::{SocketAddr, UdpSocket};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use vr_protocol::{
    HandTrackingPacket, HeadPose6DoF, VideoChunkHeader, DISCOVERY_REQ_MAGIC, DISCOVERY_RES_MAGIC,
    HAND_TRACKING_MAGIC, MAX_VIDEO_CHUNK_PAYLOAD,
};

/// Estabilizador de posición 6DoF contra pérdida de cámara en ARKit (cuando el iPhone está dentro
/// de una carcasa VR con la cámara tapada o jugando sentado frente al escritorio).
struct PositionStabilizer {
    base_height: f64,
    prev_raw: Option<[f64; 3]>,
    local_offset: [f64; 3],
}

impl PositionStabilizer {
    fn new(base_height: f64) -> Self {
        Self {
            base_height,
            prev_raw: None,
            local_offset: [0.0; 3],
        }
    }

    fn reset(&mut self) {
        self.local_offset = [0.0; 3];
    }

    fn filter(&mut self, raw_pos: [f64; 3]) -> [f64; 3] {
        if !raw_pos[0].is_finite() || !raw_pos[1].is_finite() || !raw_pos[2].is_finite() {
            return [0.0, self.base_height, 0.0];
        }

        if let Some(prev) = self.prev_raw {
            let dx = raw_pos[0] - prev[0];
            let dy = raw_pos[1] - prev[1];
            let dz = raw_pos[2] - prev[2];
            let step_dist = (dx * dx + dy * dy + dz * dz).sqrt();

            // Ignora saltos bruscos (> 4.5 cm en un solo paquete de 16ms) causados por pérdida óptica de ARKit
            if step_dist < 0.045 {
                self.local_offset[0] += dx;
                self.local_offset[1] += dy;
                self.local_offset[2] += dz;
            }
        }
        self.prev_raw = Some(raw_pos);

        // Resorte suave anti-deriva: permite inclinarte y asomarte con naturalidad, pero absorbe la deriva
        // continua del acelerómetro cuando la carcasa VR tapa la cámara trasera del iPhone.
        self.local_offset[0] = (self.local_offset[0] * 0.994).clamp(-0.65, 0.65);
        self.local_offset[1] = (self.local_offset[1] * 0.985).clamp(-0.38, 0.22);
        self.local_offset[2] = (self.local_offset[2] * 0.994).clamp(-0.65, 0.65);

        [
            self.local_offset[0],
            self.base_height + self.local_offset[1],
            self.local_offset[2],
        ]
    }
}

pub struct UdpStreamer {
    socket: UdpSocket,
    ios_addr: Mutex<Option<SocketAddr>>,
    latest_pose: Mutex<HeadPose6DoF>,
    stabilizer: Mutex<PositionStabilizer>,
    hand_tracker: Arc<OpticalHandTracker>,
    discovery_reply: Vec<u8>,
}

impl UdpStreamer {
    pub fn bind_and_start(
        port: u16,
        hand_tracker: Arc<OpticalHandTracker>,
    ) -> Result<Arc<Self>, std::io::Error> {
        let socket = UdpSocket::bind(("0.0.0.0", port))?;
        socket.set_nonblocking(false)?;

        let pc_name = std::env::var("COMPUTERNAME")
            .or_else(|_| std::env::var("HOSTNAME"))
            .unwrap_or_else(|_| "SteamVR-PC".to_string());
        let clean_name: String = pc_name
            .chars()
            .filter(|&c| c != '|' && c != '\n' && c != '\r')
            .take(48)
            .collect();
        let final_name = if clean_name.trim().is_empty() {
            "SteamVR-PC"
        } else {
            clean_name.trim()
        };

        let mut discovery_reply = Vec::with_capacity(DISCOVERY_RES_MAGIC.len() + final_name.len());
        discovery_reply.extend_from_slice(DISCOVERY_RES_MAGIC);
        discovery_reply.extend_from_slice(final_name.as_bytes());

        let base_height = 1.45;
        let streamer = Arc::new(Self {
            socket,
            ios_addr: Mutex::new(None),
            latest_pose: Mutex::new(HeadPose6DoF {
                pos: [0.0, base_height, 0.0],
                rot: [1.0, 0.0, 0.0, 0.0],
            }),
            stabilizer: Mutex::new(PositionStabilizer::new(base_height)),
            hand_tracker,
            discovery_reply,
        });

        let rx_streamer = Arc::clone(&streamer);
        thread::Builder::new()
            .name("vr-udp-rx".into())
            .spawn(move || rx_streamer.recv_loop())?;

        Ok(streamer)
    }

    pub fn reset_head_origin(&self) {
        if let Ok(mut stab) = self.stabilizer.lock() {
            stab.reset();
        }
        if let Ok(mut pose) = self.latest_pose.lock() {
            pose.pos = [0.0, 1.45, 0.0];
        }
        self.hand_tracker.reset_calibration();
    }

    fn recv_loop(&self) {
        let mut buf = [0u8; 1024];
        while let Ok((len, src_addr)) = self.socket.recv_from(&mut buf) {
            // 1. Responde al ping de auto-descubrimiento con el nombre de esta PC (COMPUTERNAME)
            if len >= DISCOVERY_REQ_MAGIC.len()
                && &buf[..DISCOVERY_REQ_MAGIC.len()] == DISCOVERY_REQ_MAGIC
            {
                let _ = self.socket.send_to(&self.discovery_reply, src_addr);
                continue;
            }

            // 2. Paquete de Hand Tracking + Esqueleto de dedos (desde Webcam de PC o Vision del iPhone).
            // IMPORTANTE: No sobreescribir `ios_addr` cuando el paquete viene de 127.0.0.1 (Webcam PC).
            if len >= HAND_TRACKING_MAGIC.len()
                && &buf[..HAND_TRACKING_MAGIC.len()] == HAND_TRACKING_MAGIC
            {
                if let Some(hand_pkt) = HandTrackingPacket::from_le_bytes(&buf[..len]) {
                    self.hand_tracker.ingest_packet(hand_pkt);
                }
                continue;
            }

            // 3. Telemetría 6DoF de cabeza enviada por el iPhone (56 bytes v1 o 57 bytes v2)
            if len == HeadPose6DoF::WIRE_SIZE || len == HeadPose6DoF::WIRE_SIZE + 1 {
                if let Ok(mut addr_guard) = self.ios_addr.lock() {
                    *addr_guard = Some(src_addr);
                }

                if let Some(mut pose) = HeadPose6DoF::from_le_bytes(&buf[..len]) {
                    let is_v1_packet = len == HeadPose6DoF::WIRE_SIZE;
                    if is_v1_packet {
                        let [w, x, y, z] = pose.rot;
                        let s = std::f64::consts::FRAC_1_SQRT_2;
                        pose.rot = [
                            (w - z) * s,
                            (x + y) * s,
                            (y - x) * s,
                            (w + z) * s,
                        ];
                    }

                    // Estabiliza X/Y/Z para que el avatar jamás salga volando por el techo
                    if let Ok(mut stab) = self.stabilizer.lock() {
                        pose.pos = stab.filter(pose.pos);
                    }

                    if let Ok(mut pose_guard) = self.latest_pose.lock() {
                        *pose_guard = pose;
                    }
                    self.hand_tracker.record_head_pose(pose);
                }
            }
        }
    }

    pub fn latest_head_pose(&self) -> HeadPose6DoF {
        self.latest_pose
            .lock()
            .map(|g| *g)
            .unwrap_or_default()
    }

    pub fn send_video_frame(&self, data: &[u8], frame_id: u64, is_keyframe: bool) {
        let target_addr = match self.ios_addr.lock().ok().and_then(|g| *g) {
            Some(addr) => addr,
            None => return,
        };

        if data.is_empty() {
            return;
        }

        let chunks: Vec<&[u8]> = data.chunks(MAX_VIDEO_CHUNK_PAYLOAD).collect();
        if chunks.len() > u16::MAX as usize {
            return;
        }
        let total_chunks = chunks.len() as u16;

        let mut packet = Vec::with_capacity(VideoChunkHeader::SIZE + MAX_VIDEO_CHUNK_PAYLOAD);
        for (idx, chunk) in chunks.into_iter().enumerate() {
            packet.clear();
            let header = VideoChunkHeader {
                frame_id,
                chunk_idx: idx as u16,
                total_chunks,
                is_keyframe,
            };
            header.write_into(&mut packet);
            packet.extend_from_slice(chunk);

            let _ = self.socket.send_to(&packet, target_addr);

            if idx > 0 && idx % 8 == 0 {
                let pause_start = Instant::now();
                while pause_start.elapsed() < Duration::from_micros(25) {
                    std::hint::spin_loop();
                }
            }
        }
    }
}

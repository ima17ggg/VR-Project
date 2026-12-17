use std::net::{SocketAddr, UdpSocket};
use std::sync::{Arc, Mutex};
use std::thread;
use vr_protocol::{HeadPose6DoF, VideoChunkHeader, MAX_VIDEO_CHUNK_PAYLOAD};

pub struct UdpStreamer {
    socket: UdpSocket,
    ios_addr: Mutex<Option<SocketAddr>>,
    latest_pose: Mutex<HeadPose6DoF>,
}

impl UdpStreamer {
    pub fn bind_and_start(port: u16) -> Result<Arc<Self>, std::io::Error> {
        let socket = UdpSocket::bind(("0.0.0.0", port))?;
        socket.set_nonblocking(false)?;

        let streamer = Arc::new(Self {
            socket,
            ios_addr: Mutex::new(None),
            latest_pose: Mutex::new(HeadPose6DoF::default()),
        });

        let rx_streamer = Arc::clone(&streamer);
        thread::Builder::new()
            .name("vr-udp-rx".into())
            .spawn(move || rx_streamer.recv_loop())?;

        Ok(streamer)
    }

    fn recv_loop(&self) {
        let mut buf = [0u8; 256];
        while let Ok((len, src_addr)) = self.socket.recv_from(&mut buf) {
            if let Ok(mut addr_guard) = self.ios_addr.lock() {
                *addr_guard = Some(src_addr);
            }

            if let Some(pose) = HeadPose6DoF::from_le_bytes(&buf[..len]) {
                if let Ok(mut pose_guard) = self.latest_pose.lock() {
                    *pose_guard = pose;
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
        }
    }
}

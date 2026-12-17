use std::collections::BTreeMap;
use vr_protocol::{VideoChunkHeader, MAX_VIDEO_CHUNK_PAYLOAD};

struct PartialFrame {
    total_chunks: u16,
    is_keyframe: bool,
    chunks: BTreeMap<u16, Vec<u8>>,
}

/// Reensambla fragmentos UDP fuera de orden y descarta frames viejos si se pierde un paquete en Wi-Fi.
pub struct JitterBuffer {
    pending: BTreeMap<u64, PartialFrame>,
    max_pending_frames: u64,
}

impl JitterBuffer {
    pub fn new(max_pending_frames: u64) -> Self {
        Self {
            pending: BTreeMap::new(),
            max_pending_frames,
        }
    }

    pub fn push_packet(&mut self, packet: &[u8]) -> Option<(u64, bool, Vec<u8>)> {
        let (header, payload) = VideoChunkHeader::parse(packet)?;
        if header.total_chunks == 0 || header.chunk_idx >= header.total_chunks {
            return None;
        }

        let entry = self.pending.entry(header.frame_id).or_insert_with(|| PartialFrame {
            total_chunks: header.total_chunks,
            is_keyframe: header.is_keyframe,
            chunks: BTreeMap::new(),
        });

        entry.chunks.insert(header.chunk_idx, payload.to_vec());

        if entry.chunks.len() == header.total_chunks as usize {
            let completed = self.pending.remove(&header.frame_id)?;
            let mut full_frame =
                Vec::with_capacity(completed.total_chunks as usize * MAX_VIDEO_CHUNK_PAYLOAD);
            for (_, part) in completed.chunks {
                full_frame.extend_from_slice(&part);
            }

            let min_keep = header.frame_id.saturating_sub(self.max_pending_frames);
            self.pending.retain(|&id, _| id >= min_keep);

            return Some((header.frame_id, completed.is_keyframe, full_frame));
        }

        // Evitar acumulación si varios frames seguidos pierden un fragmento
        if self.pending.len() > (self.max_pending_frames as usize * 2) {
            let min_keep = header.frame_id.saturating_sub(self.max_pending_frames);
            self.pending.retain(|&id, _| id >= min_keep);
        }

        None
    }
}

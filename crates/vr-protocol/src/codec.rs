use crate::packets::{HeadPose6DoF, VideoChunkHeader};

impl HeadPose6DoF {
    pub const WIRE_SIZE: usize = 56; // 7 * sizeof(f64)

    pub fn to_le_bytes(&self) -> [u8; Self::WIRE_SIZE] {
        let mut out = [0u8; Self::WIRE_SIZE];
        let floats = [
            self.pos[0],
            self.pos[1],
            self.pos[2],
            self.rot[0],
            self.rot[1],
            self.rot[2],
            self.rot[3],
        ];
        for (i, val) in floats.iter().enumerate() {
            out[i * 8..(i + 1) * 8].copy_from_slice(&val.to_le_bytes());
        }
        out
    }

    pub fn from_le_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() < Self::WIRE_SIZE {
            return None;
        }
        let read_f64 = |offset: usize| -> f64 {
            let bytes: [u8; 8] = buf[offset..offset + 8].try_into().unwrap();
            f64::from_le_bytes(bytes)
        };
        Some(Self {
            pos: [read_f64(0), read_f64(8), read_f64(16)],
            rot: [read_f64(24), read_f64(32), read_f64(40), read_f64(48)],
        })
    }
}

impl VideoChunkHeader {
    pub fn write_into(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(&self.frame_id.to_le_bytes());
        out.extend_from_slice(&self.chunk_idx.to_le_bytes());
        out.extend_from_slice(&self.total_chunks.to_le_bytes());
        out.push(if self.is_keyframe { 1 } else { 0 });
    }

    pub fn parse(buf: &[u8]) -> Option<(Self, &[u8])> {
        if buf.len() <= Self::SIZE {
            return None;
        }
        let frame_id = u64::from_le_bytes(buf[0..8].try_into().ok()?);
        let chunk_idx = u16::from_le_bytes(buf[8..10].try_into().ok()?);
        let total_chunks = u16::from_le_bytes(buf[10..12].try_into().ok()?);
        let is_keyframe = buf[12] != 0;
        Some((
            Self {
                frame_id,
                chunk_idx,
                total_chunks,
                is_keyframe,
            },
            &buf[Self::SIZE..],
        ))
    }
}

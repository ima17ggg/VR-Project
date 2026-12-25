use crate::packets::{
    HandTrackingPacket, HeadPose6DoF, SingleHandState, VideoChunkHeader, HAND_TRACKING_MAGIC,
};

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

impl SingleHandState {
    pub const WIRE_SIZE: usize = 128;

    pub fn write_le_bytes(&self, out: &mut [u8]) {
        debug_assert!(out.len() >= Self::WIRE_SIZE);
        let mut off = 0usize;
        let mut put_f32 = |v: f32| {
            out[off..off + 4].copy_from_slice(&v.to_le_bytes());
            off += 4;
        };

        for &v in &self.pos {
            put_f32(v);
        }
        for &v in &self.rot {
            put_f32(v);
        }
        for finger in &self.joint_curls {
            for &c in finger {
                put_f32(c);
            }
        }
        for &s in &self.finger_splays {
            put_f32(s);
        }
        put_f32(self.stick_x);
        put_f32(self.stick_y);
        put_f32(self.trigger);
        put_f32(self.grip);

        out[off] = self.buttons;
        out[off + 1] = self.confidence;
        out[off + 2] = 0;
        out[off + 3] = 0;
    }

    pub fn from_le_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() < Self::WIRE_SIZE {
            return None;
        }
        let mut off = 0usize;
        let mut get_f32 = || -> f32 {
            let bytes: [u8; 4] = buf[off..off + 4].try_into().unwrap();
            off += 4;
            let val = f32::from_le_bytes(bytes);
            if val.is_finite() { val } else { 0.0 }
        };

        let pos = [get_f32(), get_f32(), get_f32()];
        let mut rot = [get_f32(), get_f32(), get_f32(), get_f32()];
        let norm_sq = rot[0] * rot[0] + rot[1] * rot[1] + rot[2] * rot[2] + rot[3] * rot[3];
        if norm_sq > 1e-8 {
            let inv = 1.0 / norm_sq.sqrt();
            for c in &mut rot {
                *c *= inv;
            }
        } else {
            rot = [1.0, 0.0, 0.0, 0.0];
        }

        let mut joint_curls = [[0.0f32; 3]; 5];
        for finger in &mut joint_curls {
            for c in finger {
                *c = get_f32().clamp(0.0, 1.0);
            }
        }

        let mut finger_splays = [0.0f32; 5];
        for s in &mut finger_splays {
            *s = get_f32().clamp(-1.0, 1.0);
        }

        let stick_x = get_f32().clamp(-1.0, 1.0);
        let stick_y = get_f32().clamp(-1.0, 1.0);
        let trigger = get_f32().clamp(0.0, 1.0);
        let grip = get_f32().clamp(0.0, 1.0);

        let buttons = buf[off];
        let confidence = buf[off + 1];

        Some(Self {
            pos,
            rot,
            joint_curls,
            finger_splays,
            stick_x,
            stick_y,
            trigger,
            grip,
            buttons,
            confidence,
        })
    }
}

impl HandTrackingPacket {
    pub const HEADER_SIZE: usize = 12;
    pub const WIRE_SIZE: usize = Self::HEADER_SIZE + 2 * SingleHandState::WIRE_SIZE; // 268 bytes

    pub fn to_le_bytes(&self) -> [u8; Self::WIRE_SIZE] {
        let mut out = [0u8; Self::WIRE_SIZE];
        out[0..8].copy_from_slice(HAND_TRACKING_MAGIC);
        out[8] = self.source;
        out[9] = self.flags;
        out[10] = 0;
        out[11] = 0;
        self.hands[0].write_le_bytes(&mut out[12..140]);
        self.hands[1].write_le_bytes(&mut out[140..268]);
        out
    }

    pub fn from_le_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() < Self::WIRE_SIZE || &buf[0..8] != HAND_TRACKING_MAGIC {
            return None;
        }
        let source = buf[8];
        let flags = buf[9];
        let left = SingleHandState::from_le_bytes(&buf[12..140])?;
        let right = SingleHandState::from_le_bytes(&buf[140..268])?;
        Some(Self {
            source,
            flags,
            hands: [left, right],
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::packets::{
        HAND_BTN_PRIMARY, HAND_FLAG_LEFT_TRACKED, HAND_FLAG_RIGHT_TRACKED, HAND_SOURCE_PC_WEBCAM,
    };

    #[test]
    fn hand_tracking_packet_wire_roundtrip() {
        assert_eq!(SingleHandState::WIRE_SIZE, 128);
        assert_eq!(HandTrackingPacket::WIRE_SIZE, 268);

        let mut left = SingleHandState::default();
        left.pos = [-0.18, 0.05, -0.42];
        left.rot = [1.0, 0.0, 0.0, 0.0];
        left.joint_curls[1] = [0.25, 0.5, 0.75];
        left.finger_splays[1] = -0.3;
        left.trigger = 0.85;
        left.grip = 0.4;
        left.buttons = HAND_BTN_PRIMARY;
        left.confidence = 240;

        let pkt = HandTrackingPacket {
            source: HAND_SOURCE_PC_WEBCAM,
            flags: HAND_FLAG_LEFT_TRACKED | HAND_FLAG_RIGHT_TRACKED,
            hands: [left, SingleHandState::default()],
        };

        let bytes = pkt.to_le_bytes();
        let decoded = HandTrackingPacket::from_le_bytes(&bytes).expect("valid packet");
        assert_eq!(decoded.source, HAND_SOURCE_PC_WEBCAM);
        assert_eq!(decoded.flags, pkt.flags);
        assert!((decoded.hands[0].pos[2] - (-0.42)).abs() < 1e-6);
        assert!((decoded.hands[0].joint_curls[1][2] - 0.75).abs() < 1e-6);
        assert_eq!(decoded.hands[0].buttons, HAND_BTN_PRIMARY);
        assert_eq!(decoded.hands[0].confidence, 240);
    }
}

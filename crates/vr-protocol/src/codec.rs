use crate::packets::{
    HandTrackingPacket, HeadPose6DoF, SingleHandState, VideoChunkHeader, HAND_PACKET_VERSION_V2,
    HAND_TRACKING_MAGIC,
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
    pub const WIRE_SIZE_V2: usize = 144; // 35 * f32 (140B) + 4B
    pub const WIRE_SIZE_V1: usize = 128; // 31 * f32 (124B) + 4B

    pub fn write_le_bytes_v2(&self, out: &mut [u8]) {
        debug_assert!(out.len() >= Self::WIRE_SIZE_V2);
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
        for &v in &self.ray_uv {
            put_f32(v);
        }
        put_f32(self.palm_view_cos);
        put_f32(self.depth_quality);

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

    pub fn from_le_bytes_v2(buf: &[u8]) -> Option<Self> {
        if buf.len() < Self::WIRE_SIZE_V2 {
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

        let ray_uv = [get_f32().clamp(-3.0, 3.0), get_f32().clamp(-3.0, 3.0)];
        let palm_view_cos = get_f32().clamp(0.02, 1.0);
        let depth_quality = get_f32().clamp(0.05, 1.0);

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
            ray_uv,
            palm_view_cos,
            depth_quality,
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

    pub fn from_le_bytes_v1(buf: &[u8]) -> Option<Self> {
        if buf.len() < Self::WIRE_SIZE_V1 {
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

        let depth = (-pos[2]).max(0.15);
        let ray_uv = [pos[0] / depth, pos[1] / depth];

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
            ray_uv,
            palm_view_cos: 0.65,
            depth_quality: 0.50,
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
    pub const HEADER_SIZE_V2: usize = 20;
    pub const WIRE_SIZE: usize = Self::HEADER_SIZE_V2 + 2 * SingleHandState::WIRE_SIZE_V2; // 308 bytes
    pub const WIRE_SIZE_V1: usize = 12 + 2 * SingleHandState::WIRE_SIZE_V1; // 268 bytes

    pub fn to_le_bytes(&self) -> [u8; Self::WIRE_SIZE] {
        let mut out = [0u8; Self::WIRE_SIZE];
        out[0..8].copy_from_slice(HAND_TRACKING_MAGIC);
        out[8] = HAND_PACKET_VERSION_V2;
        out[9] = self.source;
        out[10] = self.flags;
        out[11] = 0;
        out[12..20].copy_from_slice(&self.timestamp_us.to_le_bytes());
        self.hands[0].write_le_bytes_v2(&mut out[20..164]);
        self.hands[1].write_le_bytes_v2(&mut out[164..308]);
        out
    }

    pub fn from_le_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() < 12 || &buf[0..8] != HAND_TRACKING_MAGIC {
            return None;
        }
        if buf[8] == HAND_PACKET_VERSION_V2 && buf.len() >= Self::WIRE_SIZE {
            let source = buf[9];
            let flags = buf[10];
            let timestamp_us = u64::from_le_bytes(buf[12..20].try_into().ok()?);
            let left = SingleHandState::from_le_bytes_v2(&buf[20..164])?;
            let right = SingleHandState::from_le_bytes_v2(&buf[164..308])?;
            return Some(Self {
                source,
                flags,
                timestamp_us,
                hands: [left, right],
            });
        }
        if buf.len() >= Self::WIRE_SIZE_V1 {
            let source = buf[8];
            let flags = buf[9];
            let left = SingleHandState::from_le_bytes_v1(&buf[12..140])?;
            let right = SingleHandState::from_le_bytes_v1(&buf[140..268])?;
            return Some(Self {
                source,
                flags,
                timestamp_us: 0,
                hands: [left, right],
            });
        }
        None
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
    fn hand_tracking_packet_v2_wire_roundtrip() {
        assert_eq!(SingleHandState::WIRE_SIZE_V2, 144);
        assert_eq!(HandTrackingPacket::WIRE_SIZE, 308);

        let mut left = SingleHandState::default();
        left.pos = [-0.18, 0.05, -0.45];
        left.rot = [1.0, 0.0, 0.0, 0.0];
        left.ray_uv = [-0.40, 0.11];
        left.palm_view_cos = 0.88;
        left.depth_quality = 0.85;
        left.joint_curls[1] = [0.25, 0.5, 0.75];
        left.finger_splays[1] = -0.3;
        left.trigger = 0.85;
        left.grip = 0.4;
        left.buttons = HAND_BTN_PRIMARY;
        left.confidence = 240;

        let pkt = HandTrackingPacket {
            source: HAND_SOURCE_PC_WEBCAM,
            flags: HAND_FLAG_LEFT_TRACKED | HAND_FLAG_RIGHT_TRACKED,
            timestamp_us: 123_456_789,
            hands: [left, SingleHandState::default()],
        };

        let bytes = pkt.to_le_bytes();
        let decoded = HandTrackingPacket::from_le_bytes(&bytes).expect("valid v2 packet");
        assert_eq!(decoded.source, HAND_SOURCE_PC_WEBCAM);
        assert_eq!(decoded.flags, pkt.flags);
        assert_eq!(decoded.timestamp_us, 123_456_789);
        assert!((decoded.hands[0].pos[2] - (-0.45)).abs() < 1e-6);
        assert!((decoded.hands[0].ray_uv[0] - (-0.40)).abs() < 1e-6);
        assert!((decoded.hands[0].palm_view_cos - 0.88).abs() < 1e-6);
        assert!((decoded.hands[0].depth_quality - 0.85).abs() < 1e-6);
        assert!((decoded.hands[0].joint_curls[1][2] - 0.75).abs() < 1e-6);
        assert_eq!(decoded.hands[0].buttons, HAND_BTN_PRIMARY);
        assert_eq!(decoded.hands[0].confidence, 240);
    }
}

/// Puerto UDP por defecto para video (PC -> iOS) y telemetría 6DoF (iOS -> PC).
pub const DEFAULT_UDP_PORT: u16 = 9944;

/// Mensajes mágicos UDP para auto-descubrimiento de la IP de la PC en la red local (LAN).
pub const DISCOVERY_REQ_MAGIC: &[u8; 12] = b"SVRJ_DISC_V1";
pub const DISCOVERY_RES_MAGIC: &[u8; 12] = b"SVRJ_HERE_V1";

/// Tamaño máximo de carga útil por paquete UDP para evitar fragmentación IP en Wi-Fi (MTU 1500).
pub const MAX_VIDEO_CHUNK_PAYLOAD: usize = 1400;

/// Pose 6DoF del casco (posición en metros + rotación en cuaternión W, X, Y, Z).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadPose6DoF {
    pub pos: [f64; 3],
    pub rot: [f64; 4],
}

impl Default for HeadPose6DoF {
    fn default() -> Self {
        Self {
            pos: [0.0, 1.6, 0.0],
            rot: [1.0, 0.0, 0.0, 0.0],
        }
    }
}

/// Encabezado compacto (13 bytes) que precede a cada fragmento UDP de video H.264.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VideoChunkHeader {
    pub frame_id: u64,
    pub chunk_idx: u16,
    pub total_chunks: u16,
    pub is_keyframe: bool,
}

impl VideoChunkHeader {
    pub const SIZE: usize = 13;
}

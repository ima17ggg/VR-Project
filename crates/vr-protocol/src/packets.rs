/// Puerto UDP por defecto para video (PC -> iOS), telemetría 6DoF (iOS -> PC)
/// y paquetes de seguimiento esquelético de manos (PC Webcam / iOS Vision -> PC).
pub const DEFAULT_UDP_PORT: u16 = 9944;

/// Mensajes mágicos UDP para auto-descubrimiento de la IP de la PC en la red local (LAN).
pub const DISCOVERY_REQ_MAGIC: &[u8; 12] = b"SVRJ_DISC_V1";
pub const DISCOVERY_RES_MAGIC: &[u8; 12] = b"SVRJ_HERE_V1";

/// Encabezado mágico UDP (8 bytes) para paquetes de Hand Tracking + Esqueleto de dedos.
pub const HAND_TRACKING_MAGIC: &[u8; 8] = b"SVRJ_HND";

/// Fuentes de seguimiento óptico de manos.
pub const HAND_SOURCE_PC_WEBCAM: u8 = 0;
pub const HAND_SOURCE_IOS_VISION: u8 = 1;

/// Flags de `HandTrackingPacket::flags`.
pub const HAND_FLAG_LEFT_TRACKED: u8 = 1 << 0;
pub const HAND_FLAG_RIGHT_TRACKED: u8 = 1 << 1;
pub const HAND_FLAG_HEAD_LOCAL_SPACE: u8 = 1 << 2;

/// Bits de botones virtuales en `SingleHandState::buttons`.
pub const HAND_BTN_PRIMARY: u8 = 1 << 0;
pub const HAND_BTN_SECONDARY: u8 = 1 << 1;
pub const HAND_BTN_SYSTEM: u8 = 1 << 2;
pub const HAND_BTN_STICK_CLICK: u8 = 1 << 3;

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

/// Estado esquelético y gestual de una mano individual (128 bytes en cable).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SingleHandState {
    /// Posición 3D de la muñeca en metros (relativa al pecho/escritorio o relativa a la cámara HMD).
    pub pos: [f32; 3],
    /// Rotación 3D de la muñeca en cuaternión `[w, x, y, z]`.
    pub rot: [f32; 4],
    /// Flexión (`0.0` = estirado, `1.0` = cerrado) por dedo y falange:
    /// `[pulgar, índice, medio, anular, meñique]` x `[proximal, intermedia, distal]`.
    pub joint_curls: [[f32; 3]; 5],
    /// Apertura lateral (`-1.0` .. `+1.0`) de cada dedo `[pulgar, índice, medio, anular, meñique]`.
    pub finger_splays: [f32; 5],
    pub stick_x: f32,
    pub stick_y: f32,
    pub trigger: f32,
    pub grip: f32,
    pub buttons: u8,
    pub confidence: u8,
}

impl Default for SingleHandState {
    fn default() -> Self {
        Self {
            pos: [0.0; 3],
            rot: [1.0, 0.0, 0.0, 0.0],
            joint_curls: [[0.0; 3]; 5],
            finger_splays: [0.0; 5],
            stick_x: 0.0,
            stick_y: 0.0,
            trigger: 0.0,
            grip: 0.0,
            buttons: 0,
            confidence: 0,
        }
    }
}

/// Paquete UDP completo de seguimiento de ambas manos (268 bytes en cable).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HandTrackingPacket {
    pub source: u8,
    pub flags: u8,
    pub hands: [SingleHandState; 2], // 0 = Izquierda, 1 = Derecha
}

impl Default for HandTrackingPacket {
    fn default() -> Self {
        Self {
            source: HAND_SOURCE_PC_WEBCAM,
            flags: 0,
            hands: [SingleHandState::default(), SingleHandState::default()],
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

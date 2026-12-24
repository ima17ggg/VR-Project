pub mod codec;
pub mod packets;

pub use packets::{
    HeadPose6DoF, VideoChunkHeader, DEFAULT_UDP_PORT, DISCOVERY_REQ_MAGIC, DISCOVERY_RES_MAGIC,
    MAX_VIDEO_CHUNK_PAYLOAD,
};

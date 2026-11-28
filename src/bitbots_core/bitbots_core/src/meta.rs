//! Per-sample metadata transmitted as zenoh attachment.
//!
//! The metadata allows every subscriber (and the CLI tools) to measure without decoding the payload:
//! - transport latency (wall time of reception minus wall time of sending),
//! - age of the data (clock time minus header stamp, i.e. latency since header creation),
//! - lost samples (gaps in the per-publisher sequence number),
//! - which publisher (and therefore node) sent the sample (graph edges for introspection).

/// Fixed size binary layout, little endian
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SampleMeta {
    /// Sequence number per publisher, starting at 0
    pub seq: u64,
    /// Wall clock time of sending (ns since epoch)
    pub send_wall_ns: i64,
    /// Header stamp of the message in clock time (ns), if it has one
    pub stamp_ns: Option<i64>,
    /// Id of the publisher (see graph tokens)
    pub publisher_id: u64,
}

const VERSION: u8 = 1;
pub const SIZE: usize = 40;
const NO_STAMP: i64 = i64::MIN;

impl SampleMeta {
    pub fn encode(&self) -> [u8; SIZE] {
        let mut out = [0u8; SIZE];
        out[0] = VERSION;
        out[8..16].copy_from_slice(&self.seq.to_le_bytes());
        out[16..24].copy_from_slice(&self.send_wall_ns.to_le_bytes());
        out[24..32].copy_from_slice(&self.stamp_ns.unwrap_or(NO_STAMP).to_le_bytes());
        out[32..40].copy_from_slice(&self.publisher_id.to_le_bytes());
        out
    }

    pub fn decode(data: &[u8]) -> Option<Self> {
        if data.len() < SIZE || data[0] != VERSION {
            return None;
        }
        let u64_at = |i: usize| u64::from_le_bytes(data[i..i + 8].try_into().unwrap());
        let stamp = u64_at(24) as i64;
        Some(Self {
            seq: u64_at(8),
            send_wall_ns: u64_at(16) as i64,
            stamp_ns: (stamp != NO_STAMP).then_some(stamp),
            publisher_id: u64_at(32),
        })
    }
}

/// Stable id of a publisher from node, topic and a process local counter
pub fn publisher_id(node_fqn: &str, topic: &str, counter: u64) -> u64 {
    // FNV-1a, stable across processes and languages
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for byte in node_fqn
        .bytes()
        .chain([0])
        .chain(topic.bytes())
        .chain(counter.to_le_bytes())
        .chain(std::process::id().to_le_bytes())
    {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0100_0000_01b3);
    }
    hash
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        for stamp in [None, Some(-5), Some(1_700_000_000_000_000_000)] {
            let m = SampleMeta { seq: 7, send_wall_ns: 123, stamp_ns: stamp, publisher_id: 0xdead_beef };
            assert_eq!(SampleMeta::decode(&m.encode()), Some(m));
        }
        assert_eq!(SampleMeta::decode(&[0; 3]), None);
    }
}

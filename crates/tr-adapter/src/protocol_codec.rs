use serde::{Deserialize, Serialize};
use tr_world::Action;

use crate::AdapterCommandPacket;

const WIRE_MAGIC: &[u8; 4] = b"TADP";

/// Framed wire envelope transmitted over `TransitReflexAdapter/1.0` TCP/Unix streams.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AdapterWireFrame {
    pub seq_no: u64,
    pub tick: u64,
    pub action: Action,
    pub hold_ms: u16,
}

/// Replay-protected stateful wire framer validating strict monotonic `seq_no` ordering.
#[derive(Debug, Clone, Default)]
pub struct AdapterProtocolSession {
    pub last_seq_no: u64,
    pub accepted_frames: u64,
    pub rejected_replays: u64,
}

impl AdapterProtocolSession {
    /// Serializes `packet` into length-and-magic-delimited wire frame (`TADP` + seq + tick + act + hold + parity).
    pub fn encode_packet(seq_no: u64, packet: &AdapterCommandPacket) -> Vec<u8> {
        let mut out = Vec::with_capacity(24);
        out.extend_from_slice(WIRE_MAGIC);
        out.extend_from_slice(&seq_no.to_le_bytes());
        out.extend_from_slice(&packet.tick.to_le_bytes());
        out.push(packet.action.to_u8());
        out.extend_from_slice(&packet.hold_ms.to_le_bytes());
        let parity = out[4..].iter().fold(0xA5u8, |acc, &b| acc ^ b);
        out.push(parity);
        out
    }

    /// Decodes a binary `TADP` wire packet and rejects stale/replayed sequence numbers.
    pub fn decode_and_accept(&mut self, bytes: &[u8]) -> Result<AdapterWireFrame, String> {
        if bytes.len() != 24 {
            return Err(format!("expected 24-byte TADP wire frame, got {}", bytes.len()));
        }
        if &bytes[0..4] != WIRE_MAGIC {
            return Err("invalid TADP wire magic".into());
        }
        let parity_expected = bytes[4..23].iter().fold(0xA5u8, |acc, &b| acc ^ b);
        if bytes[23] != parity_expected {
            return Err("TADP wire parity mismatch".into());
        }
        let seq_no = u64::from_le_bytes(bytes[4..12].try_into().unwrap());
        let tick = u64::from_le_bytes(bytes[12..20].try_into().unwrap());
        let action = Action::from_u8(bytes[20]).ok_or_else(|| "invalid action byte".to_string())?;
        let hold_ms = u16::from_le_bytes(bytes[21..23].try_into().unwrap());

        if seq_no <= self.last_seq_no && self.accepted_frames > 0 {
            self.rejected_replays += 1;
            return Err(format!(
                "stale or replayed sequence number {} <= {}",
                seq_no, self.last_seq_no
            ));
        }
        self.last_seq_no = seq_no;
        self.accepted_frames += 1;
        Ok(AdapterWireFrame {
            seq_no,
            tick,
            action,
            hold_ms,
        })
    }
}

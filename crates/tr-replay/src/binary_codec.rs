use sha2::{Digest, Sha256};
use tr_world::WorldConfig;

use crate::segmented::{rle_decode_actions, rle_encode_actions};
use crate::ReplayBundle;

const MAGIC: &[u8; 4] = b"TRR1";

/// Compact binary replay header decoded without reading full action stream.
#[derive(Debug, Clone, PartialEq)]
pub struct BinaryReplayHeader {
    pub magic: [u8; 4],
    pub seed: u64,
    pub policy_code: u8,
    pub stratum_code: u8,
    pub total_ticks: u64,
    pub coins_collected: u64,
    pub deaths_count: u64,
    pub rle_pairs: u32,
}

/// Encodes core deterministic replay identity + RLE-compressed actions into `TRR1` binary format
/// with trailing 32-byte SHA-256 integrity digest.
pub fn encode_binary_replay(bundle: &ReplayBundle) -> Vec<u8> {
    let rle_bytes = rle_encode_actions(&bundle.actions);
    let mut out = Vec::with_capacity(64 + rle_bytes.len() + 32);
    out.extend_from_slice(MAGIC);
    out.extend_from_slice(&bundle.seed.to_le_bytes());
    out.push(bundle.policy_mode as u8);
    out.push(bundle.stratum as u8);
    out.extend_from_slice(&bundle.total_ticks.to_le_bytes());
    out.extend_from_slice(&bundle.coins_collected.to_le_bytes());
    out.extend_from_slice(&bundle.deaths_count.to_le_bytes());
    out.extend_from_slice(&(rle_bytes.len() as u32).to_le_bytes());
    out.extend_from_slice(&bundle.config.control_latency_ticks.to_le_bytes());
    out.extend_from_slice(&bundle.config.v_fwd_min.to_bits().to_le_bytes());
    out.extend_from_slice(&bundle.config.v_fwd_max.to_bits().to_le_bytes());
    out.extend_from_slice(&rle_bytes);
    let digest = Sha256::digest(&out);
    out.extend_from_slice(&digest);
    out
}

/// Decodes and integrity-verifies a `TRR1` binary replay container, returning `(header, actions, cfg_patch)`.
pub fn decode_binary_replay(
    bytes: &[u8],
) -> Result<(BinaryReplayHeader, Vec<u8>, WorldConfig), String> {
    if bytes.len() < 60 + 32 {
        return Err("TRR1 container shorter than minimum header + digest".into());
    }
    if &bytes[0..4] != MAGIC {
        return Err("invalid magic header (expected TRR1)".into());
    }
    let payload_end = bytes.len() - 32;
    let expected = &bytes[payload_end..];
    let actual = Sha256::digest(&bytes[..payload_end]);
    if actual.as_slice() != expected {
        return Err("TRR1 SHA-256 checksum mismatch".into());
    }

    let seed = u64::from_le_bytes(bytes[4..12].try_into().unwrap());
    let policy_code = bytes[12];
    let stratum_code = bytes[13];
    let total_ticks = u64::from_le_bytes(bytes[14..22].try_into().unwrap());
    let coins_collected = u64::from_le_bytes(bytes[22..30].try_into().unwrap());
    let deaths_count = u64::from_le_bytes(bytes[30..38].try_into().unwrap());
    let rle_byte_len = u32::from_le_bytes(bytes[38..42].try_into().unwrap());
    let latency = u16::from_le_bytes(bytes[42..44].try_into().unwrap());
    let v_min = f64::from_bits(u64::from_le_bytes(bytes[44..52].try_into().unwrap()));
    let v_max = f64::from_bits(u64::from_le_bytes(bytes[52..60].try_into().unwrap()));

    let expected_payload = 60 + (rle_byte_len as usize);
    if payload_end != expected_payload {
        return Err(format!(
            "TRR1 payload length mismatch: header declares {} bytes, got {}",
            expected_payload, payload_end
        ));
    }

    let actions = rle_decode_actions(&bytes[60..payload_end])?;
    let mut cfg = WorldConfig::default();
    cfg.control_latency_ticks = latency;
    cfg.v_fwd_min = v_min;
    cfg.v_fwd_max = v_max;

    let header = BinaryReplayHeader {
        magic: *MAGIC,
        seed,
        policy_code,
        stratum_code,
        total_ticks,
        coins_collected,
        deaths_count,
        rle_pairs: rle_byte_len,
    };
    Ok((header, actions, cfg))
}

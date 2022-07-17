use serde::{Deserialize, Serialize};
use tr_math::Vec3;

/// Computes canonical CRC32 checksum (IEEE 802.3 polynomial `0xEDB88320`) over byte slice.
pub fn crc32_ieee(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &b in bytes {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Compact quantized frame delta relative to the preceding tick state (millimeter precision).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct QuantizedDeltaFrame {
    pub tick: u64,
    pub dx_mm: i16,
    pub dy_mm: i16,
    pub dz_mm: i16,
    pub action_u8: u8,
    pub flags: u8, // bit 0 = alive, bit 1 = grounded, bit 2 = rolling
    pub crc32: u32,
}

impl QuantizedDeltaFrame {
    pub fn compute_crc(&self) -> u32 {
        let mut raw = [0u8; 16];
        raw[0..8].copy_from_slice(&self.tick.to_le_bytes());
        raw[8..10].copy_from_slice(&self.dx_mm.to_le_bytes());
        raw[10..12].copy_from_slice(&self.dy_mm.to_le_bytes());
        raw[12..14].copy_from_slice(&self.dz_mm.to_le_bytes());
        raw[14] = self.action_u8;
        raw[15] = self.flags;
        crc32_ieee(&raw)
    }

    pub fn is_valid(&self) -> bool {
        self.crc32 == self.compute_crc()
    }
}

/// Streaming ring-buffered delta recorder maintaining bounded RAM during multi-million-tick runs.
#[derive(Debug, Clone)]
pub struct DeltaSnapshotStream {
    pub capacity: usize,
    anchor_pos: Vec3,
    prev_pos: Vec3,
    frames: Vec<QuantizedDeltaFrame>,
}

impl DeltaSnapshotStream {
    pub fn new(anchor_pos: Vec3, capacity: usize) -> Self {
        Self {
            capacity: capacity.max(8),
            anchor_pos,
            prev_pos: anchor_pos,
            frames: Vec::new(),
        }
    }

    pub fn anchor_pos(&self) -> Vec3 {
        self.anchor_pos
    }

    /// Appends a quantized frame delta, evicting oldest frames symmetrically if full.
    pub fn push_step(
        &mut self,
        tick: u64,
        pos: Vec3,
        action_u8: u8,
        alive: bool,
        grounded: bool,
        rolling: bool,
    ) {
        let delta = pos - self.prev_pos;
        let to_mm = |m: f64| -> i16 {
            (m * 1000.0)
                .round()
                .clamp(i16::MIN as f64, i16::MAX as f64) as i16
        };
        let flags = (alive as u8) | ((grounded as u8) << 1) | ((rolling as u8) << 2);
        let mut frame = QuantizedDeltaFrame {
            tick,
            dx_mm: to_mm(delta.x),
            dy_mm: to_mm(delta.y),
            dz_mm: to_mm(delta.z),
            action_u8,
            flags,
            crc32: 0,
        };
        frame.crc32 = frame.compute_crc();
        if self.frames.len() >= self.capacity {
            let drain_n = self.capacity / 4;
            for f in self.frames.drain(0..drain_n) {
                self.anchor_pos.x += (f.dx_mm as f64) * 0.001;
                self.anchor_pos.y += (f.dy_mm as f64) * 0.001;
                self.anchor_pos.z += (f.dz_mm as f64) * 0.001;
            }
        }
        self.prev_pos = pos;
        self.frames.push(frame);
    }

    /// Verifies CRC32 integrity across every retained delta record and reconstructs final position.
    pub fn verify_and_reconstruct(&self) -> Result<(usize, Vec3), String> {
        let mut pos = self.anchor_pos;
        for f in &self.frames {
            if !f.is_valid() {
                return Err(format!("CRC32 integrity failure at delta tick {}", f.tick));
            }
            pos.x += (f.dx_mm as f64) * 0.001;
            pos.y += (f.dy_mm as f64) * 0.001;
            pos.z += (f.dz_mm as f64) * 0.001;
        }
        Ok((self.frames.len(), pos))
    }
}

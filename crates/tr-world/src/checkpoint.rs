use std::fs::{self, File};
use std::io::Write;
use std::path::Path;

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::world::WorldState;

/// Checkpoint format version for controlled migration checks.
pub const CHECKPOINT_FORMAT_VERSION: u32 = 1;

/// Atomic serializable simulation checkpoint allowing exact next-tick resume.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorldCheckpoint {
    pub format_version: u32,
    pub source_identity: String,
    pub next_tick: u64,
    pub state_hash: String,
    pub bundle_sha256: String,
    pub world: WorldState,
}

impl WorldCheckpoint {
    /// Constructs a checkpoint from the current world state.
    pub fn capture(world: &WorldState, source_identity: impl Into<String>) -> Result<Self, String> {
        let state_hash = world.state_hash_hex();
        let world_bytes = serde_json::to_vec(world).map_err(|e| e.to_string())?;
        let mut h = Sha256::new();
        h.update(&world_bytes);
        let digest = h.finalize();
        let bundle_sha256 = digest.iter().map(|b| format!("{:02x}", b)).collect();
        Ok(Self {
            format_version: CHECKPOINT_FORMAT_VERSION,
            source_identity: source_identity.into(),
            next_tick: world.clock.tick + 1,
            state_hash,
            bundle_sha256,
            world: world.clone(),
        })
    }

    /// Writes checkpoint atomically via temporary sibling file, fsync, and rename.
    pub fn save_atomic(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|e| format!("create_dir_all failed: {e}"))?;
        }
        let tmp_path = path.with_extension("tmp");
        let payload = serde_json::to_vec_pretty(self).map_err(|e| e.to_string())?;
        {
            let mut file = File::create(&tmp_path).map_err(|e| format!("create tmp failed: {e}"))?;
            file.write_all(&payload)
                .map_err(|e| format!("write tmp failed: {e}"))?;
            file.sync_all()
                .map_err(|e| format!("sync tmp failed: {e}"))?;
        }
        fs::rename(&tmp_path, path).map_err(|e| format!("atomic rename failed: {e}"))?;
        Ok(())
    }

    /// Loads and verifies checkpoint integrity before resuming.
    pub fn load_verified(path: &Path) -> Result<Self, String> {
        let raw = fs::read(path).map_err(|e| format!("read checkpoint failed: {e}"))?;
        let cp: Self = serde_json::from_slice(&raw).map_err(|e| format!("parse failed: {e}"))?;
        cp.verify_integrity()?;
        Ok(cp)
    }

    /// Verifies format version, state hash, and serialized world payload digest.
    pub fn verify_integrity(&self) -> Result<(), String> {
        if self.format_version != CHECKPOINT_FORMAT_VERSION {
            return Err(format!(
                "unsupported checkpoint format version {} (expected {})",
                self.format_version, CHECKPOINT_FORMAT_VERSION
            ));
        }
        let actual_state_hash = self.world.state_hash_hex();
        if actual_state_hash != self.state_hash {
            return Err(format!(
                "checkpoint state hash mismatch: expected {}, got {}",
                self.state_hash, actual_state_hash
            ));
        }
        let world_bytes = serde_json::to_vec(&self.world).map_err(|e| e.to_string())?;
        let mut h = Sha256::new();
        h.update(&world_bytes);
        let actual_bundle_sha: String = h.finalize().iter().map(|b| format!("{:02x}", b)).collect();
        if actual_bundle_sha != self.bundle_sha256 {
            return Err("checkpoint payload sha256 mismatch".into());
        }
        if self.next_tick != self.world.clock.tick + 1 {
            return Err("checkpoint next_tick invariant violated".into());
        }
        Ok(())
    }
}

use std::collections::VecDeque;
use std::fs::{self, File};
use std::io::Write;
use std::path::Path;

use serde::{Deserialize, Serialize};
use tr_world::{Action, Posture, WorldState};

/// Compact per-tick live session telemetry record persisted in bounded JSONL trace buffers.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RecordedSessionStep {
    pub tick: u64,
    pub real_elapsed_secs: f64,
    pub action_u8: u8,
    pub lane: u8,
    pub posture: Posture,
    pub pos_y: f64,
    pub pos_z: f64,
    pub coins_collected: u64,
    pub near_misses: u64,
    pub alive: bool,
    pub min_clearance_m: f64,
    pub state_hash: String,
}

/// Command audit log entry associated with interactive or agent session transitions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RecordedCommandEvent {
    pub tick: u64,
    pub unix_ms: u64,
    pub command_label: String,
}

/// Bounded ring recorder retaining recent live telemetry steps and command transitions.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SessionTraceRecorder {
    pub capacity: usize,
    pub total_recorded: u64,
    pub steps: VecDeque<RecordedSessionStep>,
    pub commands: VecDeque<RecordedCommandEvent>,
}

impl SessionTraceRecorder {
    /// Creates a new bounded recorder holding at most `capacity` recent steps.
    pub fn new(capacity: usize) -> Self {
        let cap = capacity.max(16);
        Self {
            capacity: cap,
            total_recorded: 0,
            steps: VecDeque::with_capacity(cap),
            commands: VecDeque::with_capacity(256),
        }
    }

    /// Pushes one live simulation step, evicting the oldest entry if full.
    pub fn record_step(
        &mut self,
        world: &WorldState,
        real_elapsed_secs: f64,
        applied: Action,
        min_clearance_m: f64,
        state_hash: String,
    ) {
        self.total_recorded += 1;
        if self.steps.len() >= self.capacity {
            self.steps.pop_front();
        }
        self.steps.push_back(RecordedSessionStep {
            tick: world.clock.tick,
            real_elapsed_secs,
            action_u8: applied.to_u8(),
            lane: world.player.target_lane.0,
            posture: world.player.posture,
            pos_y: world.player.pos.y,
            pos_z: world.player.pos.z,
            coins_collected: world.player.coins_collected,
            near_misses: world.player.near_misses,
            alive: world.player.alive,
            min_clearance_m,
            state_hash,
        });
    }

    /// Logs a control or lifecycle command issued to the live session.
    pub fn record_command(&mut self, tick: u64, unix_ms: u64, label: impl Into<String>) {
        if self.commands.len() >= 256 {
            self.commands.pop_front();
        }
        self.commands.push_back(RecordedCommandEvent {
            tick,
            unix_ms,
            command_label: label.into(),
        });
    }

    /// Clears recorded traces on explicit run reset.
    pub fn clear(&mut self) {
        self.steps.clear();
        self.commands.clear();
    }

    /// Serializes buffered step records into newline-delimited JSON.
    pub fn to_jsonl(&self) -> String {
        let mut out = String::new();
        for s in &self.steps {
            if let Ok(line) = serde_json::to_string(s) {
                out.push_str(&line);
                out.push('\n');
            }
        }
        out
    }

    /// Serializes buffered step records into RFC-4180 CSV.
    pub fn to_csv(&self) -> String {
        let mut out = String::from(
            "tick,real_elapsed_secs,action_u8,lane,posture,pos_y,pos_z,coins_collected,near_misses,alive,min_clearance_m,state_hash\n",
        );
        for s in &self.steps {
            out.push_str(&format!(
                "{},{:.4},{},{},{},{:.4},{:.4},{},{},{},{:.4},{}\n",
                s.tick,
                s.real_elapsed_secs,
                s.action_u8,
                s.lane,
                s.posture.as_str(),
                s.pos_y,
                s.pos_z,
                s.coins_collected,
                s.near_misses,
                s.alive,
                s.min_clearance_m,
                s.state_hash
            ));
        }
        out
    }

    /// Atomically persists buffered steps as JSONL using a temporary file and rename.
    pub fn write_atomic_jsonl(&self, path: &Path) -> Result<usize, String> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)
                    .map_err(|e| format!("create parent dir failed: {}", e))?;
            }
        }
        let tmp = path.with_extension("jsonl.tmp");
        let payload = self.to_jsonl();
        {
            let mut f = File::create(&tmp).map_err(|e| format!("create tmp failed: {}", e))?;
            f.write_all(payload.as_bytes())
                .map_err(|e| format!("write tmp failed: {}", e))?;
            f.sync_all().map_err(|e| format!("sync tmp failed: {}", e))?;
        }
        fs::rename(&tmp, path).map_err(|e| format!("rename tmp failed: {}", e))?;
        Ok(self.steps.len())
    }
}

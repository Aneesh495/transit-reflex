use std::collections::BTreeSet;
use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::EvidenceManifest;

/// Artifact difference classification between two released evidence directories.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ArtifactDeltaEntry {
    pub relative_path: String,
    pub status: String,
    pub sha_left: Option<String>,
    pub sha_right: Option<String>,
}

/// Complete differential cryptographic comparison of two acceptance evidence bundles.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct BundleManifestComparison {
    pub left_source_sha: String,
    pub right_source_sha: String,
    pub total_files_compared: usize,
    pub identical_count: usize,
    pub modified_count: usize,
    pub only_left_count: usize,
    pub only_right_count: usize,
    pub entries: Vec<ArtifactDeltaEntry>,
}

/// Compares `manifest.json` SHA-256 trees across two bundle directories without rewriting files.
pub fn compare_evidence_manifests(
    left_dir: &Path,
    right_dir: &Path,
) -> Result<BundleManifestComparison, String> {
    let left: EvidenceManifest = serde_json::from_slice(
        &fs::read(left_dir.join("manifest.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let right: EvidenceManifest = serde_json::from_slice(
        &fs::read(right_dir.join("manifest.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;

    let mut all_keys: BTreeSet<String> = BTreeSet::new();
    for k in left.files.keys() {
        all_keys.insert(k.clone());
    }
    for k in right.files.keys() {
        all_keys.insert(k.clone());
    }

    let mut identical = 0usize;
    let mut modified = 0usize;
    let mut only_left = 0usize;
    let mut only_right = 0usize;
    let mut entries = Vec::with_capacity(all_keys.len());

    for k in all_keys {
        match (left.files.get(&k), right.files.get(&k)) {
            (Some(a), Some(b)) => {
                let status = if a.sha256 == b.sha256 {
                    identical += 1;
                    "identical"
                } else {
                    modified += 1;
                    "modified"
                };
                entries.push(ArtifactDeltaEntry {
                    relative_path: k,
                    status: status.to_string(),
                    sha_left: Some(a.sha256.clone()),
                    sha_right: Some(b.sha256.clone()),
                });
            }
            (Some(a), None) => {
                only_left += 1;
                entries.push(ArtifactDeltaEntry {
                    relative_path: k,
                    status: "only-left".into(),
                    sha_left: Some(a.sha256.clone()),
                    sha_right: None,
                });
            }
            (None, Some(b)) => {
                only_right += 1;
                entries.push(ArtifactDeltaEntry {
                    relative_path: k,
                    status: "only-right".into(),
                    sha_left: None,
                    sha_right: Some(b.sha256.clone()),
                });
            }
            (None, None) => {}
        }
    }

    let total = entries.len();
    Ok(BundleManifestComparison {
        left_source_sha: left.source_sha,
        right_source_sha: right.source_sha,
        total_files_compared: total,
        identical_count: identical,
        modified_count: modified,
        only_left_count: only_left,
        only_right_count: only_right,
        entries,
    })
}

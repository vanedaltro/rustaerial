//! The list of features whose status is reported.

use std::collections::BTreeSet;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::case::read_toml;

/// The content of `features.toml`.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct FeatureFile {
    #[serde(default, rename = "feature")]
    features: Vec<Feature>,
}

/// Something that a case can cover.
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Feature {
    /// Stable identifier, used in cases.
    pub id: String,
    /// Name for readers.
    pub name: String,
    /// Where the feature comes from.
    pub origin: Origin,
}

/// The program that defines how a feature behaves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Origin {
    /// `JSBSim`.
    Jsbsim,
    /// `MuJoCo`.
    Mujoco,
    /// This project.
    Rustaerial,
}

/// Reads `features.toml` in the folder of the suite.
pub fn load(suite: &Path) -> Result<Vec<Feature>, String> {
    let FeatureFile { features } = read_toml(suite, "features.toml")?;
    if features.is_empty() {
        return Err("features.toml: there are no features".to_owned());
    }
    let mut ids = BTreeSet::new();
    for feature in &features {
        if feature.id.trim().is_empty() || feature.name.trim().is_empty() {
            return Err(format!("features.toml: feature `{}` has no id or name", feature.id));
        }
        if !ids.insert(&feature.id) {
            return Err(format!("features.toml: feature `{}` appears twice", feature.id));
        }
    }
    Ok(features)
}

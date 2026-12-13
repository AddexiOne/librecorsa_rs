//! Circuit catalogue (`src/lib/track-registry.ts`).
//!
//! Three kinds of entries:
//! - the circuits built from code ([`super::builder::BUILT_IN`]), always available;
//! - `track_data.json` files found on disk: `test-content/tracks/*`, `public/tracks/*` (where
//!   `npm run fetch-dev-content` puts the hosted circuits), and the user's own data folder;
//! - the hosted catalogue (`public/tracks/index.json`), listed with its metadata so the browser shows every circuit,
//!   marked as not downloaded until its data is on disk.

use super::{builder, from_json_str, Track};
use serde::Deserialize;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, PartialEq)]
pub enum TrackSource {
    BuiltIn,
    File(PathBuf),
    /// Listed in the hosted catalogue, data not on this machine
    Hosted,
}

#[derive(Debug, Clone)]
pub struct TrackEntry {
    pub id: String,
    pub name: String,
    pub layout: String,
    pub country: String,
    pub length_m: f64,
    pub turns: u32,
    pub clockwise: bool,
    pub credit: Option<String>,
    pub source: TrackSource,
}

impl TrackEntry {
    pub fn available(&self) -> bool {
        self.source != TrackSource::Hosted
    }
}

#[derive(Debug, Deserialize)]
#[serde(rename_all = "camelCase")]
struct IndexEntry {
    id: String,
    name: String,
    #[serde(default)]
    layout: String,
    #[serde(default)]
    country: String,
    #[serde(default)]
    length_m: f64,
    #[serde(default)]
    turns: u32,
    #[serde(default)]
    direction: String,
    #[serde(default)]
    credit: Option<IndexCredit>,
}

#[derive(Debug, Deserialize)]
struct IndexCredit {
    #[serde(default)]
    author: String,
}

#[derive(Debug, Clone, Default)]
pub struct TrackRegistry {
    pub entries: Vec<TrackEntry>,
}

impl TrackRegistry {
    /// The built-in circuits only
    pub fn built_in() -> Self {
        let mut r = TrackRegistry::default();
        for id in builder::BUILT_IN {
            let bp = builder::blueprint(id).unwrap();
            let clockwise = bp
                .segments
                .iter()
                .map(|s| match s {
                    builder::Segment::Turn { angle_deg, .. } => *angle_deg,
                    _ => 0.0,
                })
                .sum::<f64>()
                > 0.0;
            r.entries.push(TrackEntry {
                id: bp.id.to_string(),
                name: bp.name.to_string(),
                layout: bp.layout.to_string(),
                country: bp.country.to_string(),
                length_m: bp.target_length,
                turns: bp.segments.iter().filter(|s| matches!(s, builder::Segment::Turn { .. })).count() as u32,
                clockwise,
                credit: None,
                source: TrackSource::BuiltIn,
            });
        }
        r
    }

    /// Built-ins plus everything found under `roots` (each a repository or data folder)
    pub fn discover(roots: &[PathBuf]) -> Self {
        let mut r = Self::built_in();
        for root in roots {
            for sub in ["test-content/tracks", "public/tracks", "tracks"] {
                let dir = root.join(sub);
                let Ok(rd) = std::fs::read_dir(&dir) else { continue };
                let mut found: Vec<PathBuf> = rd.flatten().map(|e| e.path()).filter(|p| p.join("track_data.json").is_file()).collect();
                found.sort();
                for p in found {
                    let id = p.file_name().unwrap().to_string_lossy().to_string();
                    if r.entries.iter().any(|e| e.id == id && e.source != TrackSource::Hosted) {
                        continue;
                    }
                    let file = p.join("track_data.json");
                    let meta = read_meta(&file);
                    r.entries.retain(|e| e.id != id);
                    r.entries.push(TrackEntry {
                        id: id.clone(),
                        name: meta.0.unwrap_or_else(|| id.clone()),
                        layout: "From file".into(),
                        country: meta.1.unwrap_or_default(),
                        length_m: meta.2,
                        turns: meta.3,
                        clockwise: meta.4,
                        credit: None,
                        source: TrackSource::File(file),
                    });
                }
            }
            let index = root.join("public/tracks/index.json");
            if let Ok(text) = std::fs::read_to_string(&index) {
                if let Ok(list) = serde_json::from_str::<Vec<IndexEntry>>(&text) {
                    for e in list {
                        if let Some(existing) = r.entries.iter_mut().find(|x| x.id == e.id) {
                            existing.layout = e.layout.clone();
                            existing.credit = e.credit.as_ref().map(|c| c.author.clone());
                            continue;
                        }
                        r.entries.push(TrackEntry {
                            id: e.id,
                            name: e.name,
                            layout: e.layout,
                            country: e.country,
                            length_m: e.length_m,
                            turns: e.turns,
                            clockwise: !e.direction.starts_with("anti"),
                            credit: e.credit.map(|c| c.author),
                            source: TrackSource::Hosted,
                        });
                    }
                }
            }
        }
        r
    }

    pub fn get(&self, id: &str) -> Option<&TrackEntry> {
        self.entries.iter().find(|e| e.id == id)
    }

    /// Loads a circuit by id
    pub fn load(&self, id: &str) -> Result<Track, String> {
        let entry = self.get(id).ok_or_else(|| format!("unknown circuit '{id}'"))?;
        match &entry.source {
            TrackSource::BuiltIn => builder::build(id),
            TrackSource::File(path) => load_file(id, path),
            TrackSource::Hosted => Err(format!(
                "{} is hosted on librecorsa.org: run `npm run fetch-dev-content` (or place its track_data.json under public/tracks/{id}/) to drive it here",
                entry.name
            )),
        }
    }
}

pub fn load_file(id: &str, path: &Path) -> Result<Track, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    from_json_str(id, &text)
}

/// Name, country, length, turn count and direction from a file, without building it
fn read_meta(path: &Path) -> (Option<String>, Option<String>, f64, u32, bool) {
    #[derive(Deserialize, Default)]
    #[serde(default, rename_all = "camelCase")]
    struct Head {
        metadata: Meta,
        turns: Vec<serde_json::Value>,
    }
    #[derive(Deserialize, Default)]
    #[serde(default, rename_all = "camelCase")]
    struct Meta {
        name: String,
        country: String,
        length_meters: f64,
        direction: String,
    }
    let Ok(text) = std::fs::read_to_string(path) else { return (None, None, 0.0, 0, true) };
    let Ok(h) = serde_json::from_str::<Head>(&text) else { return (None, None, 0.0, 0, true) };
    (
        Some(h.metadata.name).filter(|s| !s.is_empty()),
        Some(h.metadata.country),
        h.metadata.length_meters,
        h.turns.len() as u32,
        !h.metadata.direction.starts_with("anti"),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn discovers_repo_content() {
        let root = PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../.."));
        let r = TrackRegistry::discover(&[root]);
        assert!(r.get("kidogo_lakeside").unwrap().available());
        // The Test Pad is both built in and on disk; the built-in wins
        assert_eq!(r.get("test_pad").unwrap().source, TrackSource::BuiltIn);
        // The hosted catalogue lists RISE Motordrome without its data
        let rise = r.get("rwanda_official_short").unwrap();
        assert!(!rise.available());
        assert!(r.load("rwanda_official_short").is_err());
        assert!(r.load("volt_club").is_ok());
    }
}

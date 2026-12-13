//! The layout of a circuit's `track_data.json` (`src/lib/track-json.ts`). Every field the simulator reads is here;
//! everything is optional or defaulted so the newer circuits' extra fields and the older circuits' missing ones both
//! load. Positions are Three.js world coordinates (Y up), as the converters write them.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
pub struct RawTrackJson {
    pub metadata: RawMetadata,
    pub drs_zones: Vec<RawDrsZone>,
    pub turns: Vec<RawTurn>,
    pub sectors: Vec<RawSector>,
    pub spawn_grid: Vec<RawGridSlot>,
    pub pit_lane: Option<serde_json::Value>,
    pub samples: Vec<RawSample>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
pub struct RawMetadata {
    pub name: String,
    pub short_name: String,
    pub description: String,
    pub country: String,
    pub city: String,
    pub length_meters: f64,
    pub width_meters: Option<serde_json::Value>,
    pub pitboxes: u32,
    pub direction: String,
    pub author: String,
    pub sample_spacing_m: f64,
    pub base_altitude_m: f64,
    pub surfaces: RawSurfaces,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
pub struct RawSurfaces {
    pub road_grip: f64,
    pub tarmac_grip: f64,
    pub kerb_grip: f64,
}
impl Default for RawSurfaces {
    fn default() -> Self {
        RawSurfaces { road_grip: 1.0, tarmac_grip: 0.78, kerb_grip: 0.96 }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct RawDrsZone {
    pub id: String,
    /// Detection point, as a fraction of the lap
    pub detection: f64,
    /// Activation start / end, as fractions of the lap
    pub start: f64,
    pub end: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
pub struct RawTurn {
    pub number: u32,
    pub name: String,
    pub complex_name: String,
    pub sector: u8,
    pub elevation_m: f64,
    pub banking_deg: f64,
    pub apex_speed_kmh: f64,
    pub gear: u8,
    pub direction: String,
    pub radius_m: f64,
    pub angle_deg: f64,
    pub description: String,
    pub s_approx: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
pub struct RawSector {
    pub id: u8,
    pub start_s: f64,
    pub end_s: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
pub struct RawGridSlot {
    pub slot: u32,
    pub s: f64,
    pub lateral: f64,
    pub position: Vec<f64>,
    pub yaw_rad: f64,
}

/// One sample every few metres along the lap
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct RawSample {
    /// Distance along the lap (m)
    pub s: f64,
    /// Centreline position (x, y up, z)
    pub p: Vec<f64>,
    /// Racing line position
    pub r: Vec<f64>,
    /// Unit tangent
    pub t: Vec<f64>,
    /// Racing-line offset from the centreline (m, + right)
    pub ro: f64,
    /// Road width (m)
    pub w: f64,
    /// Banking (rad)
    pub b: f64,
    /// Grip multiplier
    pub g: Option<f64>,
    /// Target speed on the racing line (km/h)
    pub v: f64,
    pub gas: f64,
    pub brk: f64,
    pub sec: u8,
    pub turn: u32,
    pub zone: String,
    /// Kerb on the left / right (0 or 1)
    #[serde(rename = "kL")]
    pub k_l: f64,
    #[serde(rename = "kR")]
    pub k_r: f64,
    /// Painted run-off beyond the asphalt edge, per side (m)
    #[serde(rename = "rL")]
    pub r_l: f64,
    #[serde(rename = "rR")]
    pub r_r: f64,
    /// Gravel beyond the run-off, per side (m)
    #[serde(rename = "gL")]
    pub g_l: f64,
    #[serde(rename = "gR")]
    pub g_r: f64,
    /// Barrier distance from the centreline, per side (m)
    #[serde(rename = "wL")]
    pub w_l: f64,
    #[serde(rename = "wR")]
    pub w_r: f64,
    #[serde(rename = "roGt3")]
    pub ro_gt3: Option<f64>,
}

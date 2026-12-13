//! # LibreCorsa core
//!
//! The simulation side of LibreCorsa, ported from the TypeScript sources under `src/lib/` to Rust. Nothing in this
//! crate draws or reads devices: it is the same split the web game keeps between `src/lib/sim/` (worker-safe, no DOM,
//! no Three.js) and the page. The `librecorsa-app` crate puts a gpui user interface on top of it.
//!
//! - [`track`]: circuits. Reads the game's `track_data.json` (schema of `src/lib/track-json.ts`), builds the
//!   sampled centreline the physics and AI drive on (`src/lib/track-data.ts`), and generates the in-code circuits
//!   (`scripts/tracks/build-test-pad.ts` and its siblings) with their racing lines and speed profiles.
//! - [`physics`]: vehicle dynamics. A 500 Hz fixed step with four 2 kHz sub-steps on the planar-chassis model of
//!   `src/lib/f1-physics-2026.ts`, fed by the LC26 data of `src/lib/sim/lc26-data.ts`: load-sensitive normalised-slip
//!   tyres with a 9-node thermal model, aero elements on ground-height tables with 2026 active aero, turbo ICE plus
//!   MGU-K under the 2026 energy rules, seamless gearbox, ramp LSD, brake-by-wire and thermal brakes, TC and ABS.
//! - [`ai`]: race AI. Speed plan from grip limits (`src/lib/sim/speed-profile.ts`), line following, racecraft.
//! - [`race`]: race control. Sessions, start lights, timing and sectors, track limits, standings, car contact,
//!   results (`src/lib/sim/race-session.ts`, `lap-recorder.ts`, `track-limits.ts`, `race-start.ts`).
//! - [`settings`], [`replay`], [`units`]: persisted player settings, the replay ring buffer and display formats.

// Physics loops index several parallel arrays (wheels, axles, grid slots) by the same counter
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod ai;
pub mod lut;
pub mod math;
pub mod physics;
pub mod race;
pub mod replay;
pub mod settings;
pub mod track;
pub mod units;

pub use lut::Lut;
pub use math::Vec2;

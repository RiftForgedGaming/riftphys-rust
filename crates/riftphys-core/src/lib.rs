// riftphys-core/src/lib.rs

// Optional, but strongly recommended for a “core” crate:
#![forbid(unsafe_code)]

#[cfg(feature = "glam-fast-math")]
compile_error!("glam fast-math enabled. This breaks determinism. Turn it off.");

#[cfg(feature = "glam-core-simd")]
compile_error!("glam core-simd enabled. Do not ship deterministic physics with this on.");

/// The glam code path this build compiled with (P4 M2). glam's scalar path rounds differently
/// from its SSE2/simd128 path (P4-W1: scalar wasm matched 2 of 28 checkpoints), so each path is
/// its own hash family. P4's cross-OS claim (§5) covers `sse2` (x86-64) and `simd128` (wasm32)
/// only. The `deterministic` feature selects glam's scalar path: a separate, unmeasured family,
/// not a "more deterministic" build.
pub const GLAM_PATH: &str = if cfg!(feature = "deterministic") {
    "scalar (feature `deterministic`)"
} else if cfg!(all(target_arch = "wasm32", target_feature = "simd128")) {
    "simd128"
} else if cfg!(any(target_arch = "x86", target_arch = "x86_64")) && cfg!(target_feature = "sse2") {
    "sse2"
} else if cfg!(all(target_arch = "aarch64", target_feature = "neon")) {
    "neon (unmeasured)"
} else {
    "scalar (unmeasured)"
};


pub mod scalar;
pub mod ids;
pub mod types;
pub mod hash;
pub mod time;
pub mod determinism;
pub mod schedule;
pub mod rng;
pub mod epoch;
pub mod hash_world;
pub mod models;
pub mod step_ctx;
pub mod det;

// --- Core context ---
pub use step_ctx::StepCtx;
pub use epoch::{EpochDescriptor, EpochId, EpochManager, epoch_id};

// --- Models / aero / prop ---
pub use models::{
    AeroHandle,
    PropHandle,
    AccelPackHandle,
    ModelPackId,
    ModelPack,
    ModelRegistry,
    AeroModel,
    PropulsionModel,
    AeroQuery,
    PropQuery,
};

// --- Scalar + math / types ---
pub use scalar::Scalar;
pub use types::{
    Vec3,
    Mat3,
    Quat,      // canonical quat type for the entire workspace
    QuatP,     // legacy alias, keep until you delete it everywhere
    Isometry,
    Velocity,
    vec3,
    iso,
    quat_identity,
};

// --- IDs ---
pub use ids::{BodyId, ColliderId, JointId};

// --- Hashing / determinism ---
pub use hash::{StepHasher, hash_vec3, hash_quat};
pub use time::StepStats;

pub use determinism::{
    DeterminismContract,
    Units,
    DeterministicHash,
    qf32,
    Qf32,
    Qv3,
    DEFAULT_QF32,
};

// --- Schedule ---
pub use schedule::{
    StepStage,
    schedule_digest,
    Slot,
    FIXED_ORDER,
};

// --- RNG + world hashing ---
pub use rng::XorShift64;
pub use hash_world::hash_world;

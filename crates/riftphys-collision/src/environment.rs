// File: crates/riftphys-collision/src/environment.rs

use riftphys_core::types::Isometry;
use riftphys_geom::{Aabb, Shape};
use riftphys_materials::materials::MaterialId;

/// A geometric primitive yielded by the environment for narrowphase testing.
#[derive(Clone, Debug)]
pub struct EnvCollider {
    pub shape: Shape,
    pub transform: Isometry,
    pub material: MaterialId,
    /// A generic payload used by game logic to identify what was hit.
    /// For a voxel grid, this might be a packed [i32; 3] coordinate.
    /// For a heightfield, it might be a packed (x, z) cell index.
    pub user_data: u64,
}

/// How a sphere or capsule meets an environment's triangles (PARITY_SPEC 3.4c, design r3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sidedness {
    /// By the winding: a centre behind a triangle's plane, over its face and within
    /// r + contact_dist, penetrates; deeper is no contact. The default (the seam workpiece, and
    /// any environment that declares nothing else).
    OneSided,
    /// A height function, solid below: a centre below a triangle's plane, within its
    /// xz-projection (top-left rule on shared edges), penetrates at any depth. Heightfields only.
    Column,
    /// Both faces: triangles are oriented toward the caller's point (`query_aabb_facing`).
    TwoSided,
}

/// The interface for any static or destructible environment.
pub trait SpatialEnvironment: Send + Sync {
    /// Queries the environment for all colliders overlapping the given AABB.
    /// Results MUST be pushed into `out_buffer` in a strictly deterministic order.
    fn query_aabb(&self, aabb: &Aabb, out_buffer: &mut Vec<EnvCollider>);

    /// The triangle rule for spheres and capsules (3.4c). `OneSided` unless declared.
    fn sidedness(&self) -> Sidedness { Sidedness::OneSided }

    /// `query_aabb`, with each triangle wound to face `point` where the environment is two-sided
    /// (the collider's shape centre for contacts, the origin for rays and sweeps). One-sided and
    /// column environments return exactly `query_aabb`'s triangles.
    fn query_aabb_facing(&self, aabb: &Aabb, _point: riftphys_core::types::Vec3, out_buffer: &mut Vec<EnvCollider>) {
        self.query_aabb(aabb, out_buffer)
    }
}
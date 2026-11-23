//! In-process demo scenes: the visualizer builds and steps a RiftPhys `World` itself, so the
//! engine can be watched with nothing else running. Uses only the public World API.
use std::time::Instant;

use glam::{EulerRot, Quat, Vec3};
use riftphys_core::{BodyId, Isometry, Velocity};
use riftphys_geom::{MassProps, Shape};
use riftphys_materials::materials::{material, MaterialId};
use riftphys_render::{trs, Instance, ShapeKind};
use riftphys_world::world::World;

#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum SceneKind {
    Pyramid,
    MixedDrop,
    HingeChain,
}

impl SceneKind {
    pub const ALL: [SceneKind; 3] = [SceneKind::Pyramid, SceneKind::MixedDrop, SceneKind::HingeChain];

    pub fn label(self) -> &'static str {
        match self {
            SceneKind::Pyramid => "Box pyramid + steel ball",
            SceneKind::MixedDrop => "Mixed drop (spheres, boxes, capsules)",
            SceneKind::HingeChain => "Hinge chain into a tower",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "pyramid" => Some(SceneKind::Pyramid),
            "drop" | "mixed" => Some(SceneKind::MixedDrop),
            "chain" | "hinge" => Some(SceneKind::HingeChain),
            _ => None,
        }
    }
}

/// Simulation rates offered in the panel. RiftEngine steps at 120 Hz.
pub const RATES_HZ: [f32; 3] = [60.0, 120.0, 240.0];
const MAX_STEPS_PER_FRAME: usize = 8;

pub struct Sim {
    pub world: World,
    pub kind: SceneKind,
    pub hz: f32,
    pub ticks: u64,
    pub step_ms_ema: f32,
    acc: f32,
}

impl Sim {
    pub fn new(kind: SceneKind, hz: f32, gravity_y: f32) -> Self {
        let mut world = World::with_capacity(256, 256);
        world.set_gravity(Vec3::new(0.0, gravity_y, 0.0));
        build(&mut world, kind);
        Self { world, kind, hz, ticks: 0, step_ms_ema: 0.0, acc: 0.0 }
    }

    pub fn sim_time(&self) -> f32 { self.ticks as f32 / self.hz }

    /// Fixed-step catch-up to wall time. The step sequence is the same however frames fall;
    /// only how many steps land in each frame varies. A long stall drops the backlog.
    pub fn advance(&mut self, real_dt: f32) {
        let dt = 1.0 / self.hz;
        self.acc += real_dt.min(0.25);
        let mut n = 0;
        while self.acc >= dt && n < MAX_STEPS_PER_FRAME {
            self.step_once();
            self.acc -= dt;
            n += 1;
        }
        if n == MAX_STEPS_PER_FRAME { self.acc = 0.0; }
    }

    pub fn step_once(&mut self) {
        let t0 = Instant::now();
        self.world.step(1.0 / self.hz);
        let ms = t0.elapsed().as_secs_f32() * 1000.0;
        self.step_ms_ema = if self.ticks == 0 { ms } else { self.step_ms_ema * 0.9 + ms * 0.1 };
        self.ticks += 1;
    }

    /// Appends one or more instances per collider. Returns how many colliders couldn't be drawn
    /// (triangles have no mesh in the renderer yet).
    pub fn instances(&self, out: &mut Vec<Instance>) -> usize {
        let mut undrawn = 0;
        for c in self.world.num_colliders() {
            let body = self.world.body_pose(c.body);
            let pose = match c.local {
                Some(l) => Isometry { pos: body.pos + body.rot * l.pos, rot: body.rot * l.rot },
                None => body,
            };
            let color = if self.world.inv_mass_of(c.body) == 0.0 { STATIC } else { color_of(&c.shape) };
            if !push_shape(out, &c.shape, pose.pos, pose.rot, color) { undrawn += 1; }
        }
        undrawn
    }
}

const STATIC: Vec3 = Vec3::new(0.32, 0.33, 0.36);

pub fn color_of(shape: &Shape) -> Vec3 {
    match shape {
        Shape::Sphere { .. } => Vec3::new(0.95, 0.55, 0.20),
        Shape::Box { .. } => Vec3::new(0.25, 0.55, 0.95),
        Shape::Capsule { .. } => Vec3::new(0.30, 0.80, 0.45),
        Shape::Cylinder { .. } => Vec3::new(0.70, 0.45, 0.90),
        _ => STATIC,
    }
}

/// Draws a shape at a world pose. Every unit mesh spans -1..1, so the scale is the shape's
/// half-extents. A capsule is a cylinder plus two end spheres. Returns false if not drawable.
pub fn push_shape(out: &mut Vec<Instance>, shape: &Shape, pos: Vec3, rot: Quat, color: Vec3) -> bool {
    match *shape {
        Shape::Sphere { r } => {
            out.push(Instance { model: trs(pos, rot, Vec3::splat(r)), color, kind: ShapeKind::Sphere { r } });
        }
        Shape::Box { hx, hy, hz } => {
            out.push(Instance { model: trs(pos, rot, Vec3::new(hx, hy, hz)), color, kind: ShapeKind::Box { hx, hy, hz } });
        }
        Shape::Capsule { r, hh } => {
            out.push(Instance { model: trs(pos, rot, Vec3::new(r, hh, r)), color, kind: ShapeKind::CylinderY { r, hh } });
            for s in [-1.0_f32, 1.0] {
                let c = pos + rot * Vec3::new(0.0, s * hh, 0.0);
                out.push(Instance { model: trs(c, rot, Vec3::splat(r)), color, kind: ShapeKind::Sphere { r } });
            }
        }
        Shape::Cylinder { r, hh } => {
            out.push(Instance { model: trs(pos, rot, Vec3::new(r, hh, r)), color, kind: ShapeKind::CylinderY { r, hh } });
        }
        Shape::Plane(p) => {
            // n·x + d = 0 in the collider frame: draw a thin 100 m slab whose top face is the plane.
            const T: f32 = 0.01;
            let n = (rot * p.n).normalize_or_zero();
            if n == Vec3::ZERO { return false; }
            let on_plane = pos + rot * (-p.d * p.n);
            let q = Quat::from_rotation_arc(Vec3::Y, n);
            out.push(Instance {
                model: trs(on_plane - n * T, q, Vec3::new(50.0, T, 50.0)),
                color: STATIC,
                kind: ShapeKind::Box { hx: 50.0, hy: T, hz: 50.0 },
            });
        }
        Shape::Triangle(_) => return false,
    }
    true
}

// ---------- scene builders ----------

fn at(pos: Vec3, rot: Quat) -> Isometry { Isometry { pos, rot } }

fn ground(w: &mut World) {
    let g = w.add_body(at(Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY), Velocity::default(), MassProps::infinite(), false);
    w.add_collider(g, Shape::Box { hx: 50.0, hy: 0.5, hz: 50.0 }, material(MaterialId::Concrete));
}

fn dyn_box(w: &mut World, pos: Vec3, rot: Quat, half: Vec3, mat: MaterialId) -> BodyId {
    let b = w.add_body(at(pos, rot), Velocity::default(), MassProps::from_box(half, mat), true);
    w.add_collider(b, Shape::Box { hx: half.x, hy: half.y, hz: half.z }, material(mat));
    b
}

fn dyn_sphere(w: &mut World, pos: Vec3, vel: Vec3, r: f32, mat: MaterialId) -> BodyId {
    let b = w.add_body(at(pos, Quat::IDENTITY), Velocity { lin: vel, ang: Vec3::ZERO }, MassProps::from_sphere(r, mat), true);
    w.add_collider(b, Shape::Sphere { r }, material(mat));
    b
}

fn dyn_capsule(w: &mut World, pos: Vec3, rot: Quat, r: f32, hh: f32, mat: MaterialId) -> BodyId {
    let b = w.add_body(at(pos, rot), Velocity::default(), MassProps::from_capsule(r, hh, mat), true);
    w.add_collider(b, Shape::Capsule { r, hh }, material(mat));
    b
}

fn build(w: &mut World, kind: SceneKind) {
    ground(w);
    match kind {
        SceneKind::Pyramid => pyramid(w),
        SceneKind::MixedDrop => mixed_drop(w),
        SceneKind::HingeChain => hinge_chain(w),
    }
}

/// An 8-row pyramid of 0.5 m wooden cubes, with a steel ball rolling into its base.
fn pyramid(w: &mut World) {
    let h = 0.25;
    let rows = 8;
    for row in 0..rows {
        let n = rows - row;
        for i in 0..n {
            let x = (i as f32 - (n - 1) as f32 * 0.5) * (2.0 * h + 0.01);
            let y = h + row as f32 * (2.0 * h + 0.001);
            dyn_box(w, Vec3::new(x, y, 0.0), Quat::IDENTITY, Vec3::splat(h), MaterialId::Wood);
        }
    }
    dyn_sphere(w, Vec3::new(-9.0, 0.4, 0.0), Vec3::new(7.0, 0.0, 0.0), 0.4, MaterialId::Steel);
}

/// Three layers of mixed shapes at fixed, varied orientations, dropped onto the ground.
fn mixed_drop(w: &mut World) {
    let mats = [MaterialId::Rubber, MaterialId::Wood, MaterialId::Steel];
    let mut k = 0usize;
    for layer in 0..3 {
        for ix in 0..5 {
            for iz in 0..5 {
                let pos = Vec3::new((ix as f32 - 2.0) * 1.2, 2.0 + layer as f32 * 1.5, (iz as f32 - 2.0) * 1.2);
                let a = k as f32 * 0.61;
                let rot = Quat::from_euler(EulerRot::XYZ, a, a * 1.3, a * 0.7);
                let mat = mats[k % mats.len()];
                match k % 3 {
                    0 => { dyn_sphere(w, pos, Vec3::ZERO, 0.3, mat); }
                    1 => { dyn_box(w, pos, rot, Vec3::new(0.35, 0.2, 0.25), mat); }
                    _ => { dyn_capsule(w, pos, rot, 0.18, 0.3, mat); }
                }
                k += 1;
            }
        }
    }
}

/// A 10-link chain hinged about Z, released horizontal, swinging into a box tower.
/// Links share a collision group that skips link-link pairs; they still hit everything else.
fn hinge_chain(w: &mut World) {
    const LINK_GROUP: u32 = 1 << 1;
    let top = 6.0;
    let anchor = w.add_body(at(Vec3::new(0.0, top, 0.0), Quat::IDENTITY), Velocity::default(), MassProps::infinite(), false);
    let ac = w.add_collider(anchor, Shape::Sphere { r: 0.08 }, material(MaterialId::Steel));
    w.set_collider_filter(ac, LINK_GROUP, !LINK_GROUP);

    let half = Vec3::new(0.25, 0.05, 0.05);
    let mut prev = anchor;
    for k in 0..10 {
        let x = half.x + k as f32 * 2.0 * half.x;
        let link = w.add_body(at(Vec3::new(x, top, 0.0), Quat::IDENTITY), Velocity::default(), MassProps::from_box(half, MaterialId::Steel), true);
        let col = w.add_collider(link, Shape::Box { hx: half.x * 0.9, hy: half.y, hz: half.z }, material(MaterialId::Steel));
        w.set_collider_filter(col, LINK_GROUP, !LINK_GROUP);
        let fa = if k == 0 { at(Vec3::ZERO, Quat::IDENTITY) } else { at(Vec3::new(half.x, 0.0, 0.0), Quat::IDENTITY) };
        w.add_hinge_joint(prev, link, fa, at(Vec3::new(-half.x, 0.0, 0.0), Quat::IDENTITY), 2);
        prev = link;
    }

    // Tower in the chain's sweep, under the anchor, 4 cubes high.
    let h = 0.25;
    for i in 0..4 {
        dyn_box(w, Vec3::new(-0.6, h + i as f32 * (2.0 * h + 0.001), 0.0), Quat::IDENTITY, Vec3::splat(h), MaterialId::Wood);
    }
}

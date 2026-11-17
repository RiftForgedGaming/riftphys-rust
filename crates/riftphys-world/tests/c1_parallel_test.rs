//! RIFTENGINE_BACKEND_SPEC C1 / A5: `set_parallel(false)` gives the same step, bit for bit, as the
//! default parallel solve, on scenes whose batches reach PAR_MIN (64). Compares within one build.
//! The hashes print as `c1 ...` lines for the A5 before/after record.
use riftphys_core::{BodyId, Isometry, Quat, Vec3, Velocity};
use riftphys_geom::{MassProps, Shape};
use riftphys_materials::materials::{material, MaterialId as M};
use riftphys_world::world::World;

fn hex(h: [u8; 32]) -> String { h[..8].iter().map(|b| format!("{:02x}", b)).collect() }

fn ground(w: &mut World) {
    let g = w.add_body(Isometry { pos: Vec3::new(0.0, -0.5, 0.0), rot: Quat::IDENTITY }, Velocity::default(), MassProps::infinite(), false);
    w.add_collider(g, Shape::Box { hx: 50.0, hy: 0.5, hz: 50.0 }, material(M::Concrete));
}

fn brick(w: &mut World, p: Vec3) -> BodyId {
    let half = Vec3::new(0.2, 0.1, 0.2);
    let b = w.add_body(Isometry { pos: p, rot: Quat::IDENTITY }, Velocity::default(), MassProps::from_box_density(half, 2.0 / (8.0 * half.x * half.y * half.z)), true);
    w.add_collider(b, Shape::Box { hx: half.x, hy: half.y, hz: half.z }, material(M::Aluminum));
    w.set_body_sleep_allowed(b, false);
    b
}

/// The 105-brick pyramid (base 14) with a box dropped 1 m onto it, 60 Hz, 2 s in all.
fn pyramid(parallel: bool) -> ([u8; 32], (usize, usize)) {
    let hz = 60.0f32;
    let mut w = World::with_capacity(128, 128);
    w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    w.set_parallel(parallel);
    ground(&mut w);
    let base = 14usize;
    for layer in 0..base {
        let n = base - layer;
        for i in 0..n {
            brick(&mut w, Vec3::new((i as f32 - (n as f32 - 1.0) * 0.5) * 0.4, 0.1 + 0.2 * layer as f32, 0.0));
        }
    }
    let mut widest = (0, 0);
    for _ in 0..hz as usize { w.step(1.0 / hz); widest = widest.max(w.last_max_batch()); }
    brick(&mut w, Vec3::new(0.0, 0.1 + 0.2 * base as f32 + 1.0, 0.0));
    for _ in 0..hz as usize { w.step(1.0 / hz); widest = widest.max(w.last_max_batch()); }
    (w.step_hash(), widest)
}

/// The 20-box pile (6-5-4-3-2) with a box dropped onto it, at 240 Hz, 1 s after the drop.
fn pile(parallel: bool) -> [u8; 32] {
    let hz = 240.0f32;
    let mut w = World::with_capacity(32, 32);
    w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    w.set_parallel(parallel);
    ground(&mut w);
    for (layer, n) in [6usize, 5, 4, 3, 2].iter().enumerate() {
        for i in 0..*n {
            brick(&mut w, Vec3::new((i as f32 - (*n as f32 - 1.0) * 0.5) * 0.4, 0.1 + 0.2 * layer as f32, 0.0));
        }
    }
    for _ in 0..hz as usize { w.step(1.0 / hz); }
    brick(&mut w, Vec3::new(-0.2, 2.0, 0.0));
    for _ in 0..hz as usize { w.step(1.0 / hz); }
    w.step_hash()
}

/// A 12 x 12 grid of separate bricks on the ground with a ball dropped on each: 144 independent
/// stacks, so a contact batch holds well over PAR_MIN (64) rows and the parallel solve runs. (The
/// pyramid's contacts chain through every brick: its widest batch is 14, under PAR_MIN; it still
/// runs the narrowphase's parallel path, with over 64 pairs.)
fn grid(parallel: bool) -> ([u8; 32], (usize, usize)) {
    let hz = 60.0f32;
    let mut w = World::with_capacity(320, 320);
    w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    w.set_parallel(parallel);
    ground(&mut w);
    for i in 0..12 {
        for k in 0..12 {
            let (x, z) = (i as f32 * 0.6 - 3.3, k as f32 * 0.6 - 3.3);
            brick(&mut w, Vec3::new(x, 0.1, z));
            let b = w.add_body(Isometry { pos: Vec3::new(x, 0.5 + 0.01 * ((i * 12 + k) % 7) as f32, z), rot: Quat::IDENTITY }, Velocity::default(), MassProps::from_sphere_density(0.08, 1000.0), true);
            w.add_collider(b, Shape::Sphere { r: 0.08 }, material(M::Rubber));
            w.set_body_sleep_allowed(b, false);
        }
    }
    let mut widest = (0, 0);
    for _ in 0..(2.0 * hz) as usize { w.step(1.0 / hz); widest = widest.max(w.last_max_batch()); }
    (w.step_hash(), widest)
}

#[test]
#[ignore]
fn c1_parallel_matches_serial() {
    let (on, widest) = grid(true);
    let (off, _) = grid(false);
    println!("c1 grid 144 bricks + 144 balls, parallel on: {} off: {} (widest batch: contacts {}, joints {})", hex(on), hex(off), widest.0, widest.1);
    assert!(widest.0 >= 64, "the grid never reached the parallel solve");
    assert_eq!(on, off, "grid: parallel and serial differ");
    let (on, widest) = pyramid(true);
    let (off, _) = pyramid(false);
    println!("c1 pyramid 105, parallel on: {} off: {} (widest batch: contacts {}, joints {})", hex(on), hex(off), widest.0, widest.1);
    assert_eq!(on, off, "pyramid: parallel and serial differ");
    let (on, off) = (pile(true), pile(false));
    println!("c1 pile 240 Hz, parallel on: {} off: {}", hex(on), hex(off));
    assert_eq!(on, off, "pile: parallel and serial differ");
}

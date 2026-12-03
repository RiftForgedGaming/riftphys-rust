//! P4 acceptance 5 (docs/P4_PORTABLE_MATH_SPEC.md §4): the 200-box pile's step time on one
//! thread, median of 5 runs, must stay within 3% of the pre-P4 build. Run on a quiet machine,
//! release, one thread, in both trees (this one and the pre-P4 baseline):
//!   RAYON_NUM_THREADS=1 cargo test --release -j 1 -p riftphys-world --test p4_cost_probe -- --ignored --nocapture --test-threads 1
//! The scene is parallel_replay_test's pile (200 boxes, 240 steps at 120 Hz).
use std::time::Instant;

use riftphys_core::{Isometry, Quat, Vec3, Velocity};
use riftphys_geom::{MassProps, Shape};
use riftphys_materials::materials::{material, MaterialId};
use riftphys_world::world::World;

fn pile() -> World {
    let mut w = World::with_capacity(256, 256);
    w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    let g = w.add_body(Isometry { pos: Vec3::new(0.0, -0.5, 0.0), rot: Quat::IDENTITY }, Velocity::default(), MassProps::infinite(), false);
    w.add_collider(g, Shape::Box { hx: 50.0, hy: 0.5, hz: 50.0 }, material(MaterialId::Concrete));
    let half = Vec3::splat(0.1);
    let mut n = 0;
    for y in 0..2 {
        for x in 0..10 {
            for z in 0..10 {
                let pos = Vec3::new(x as f32 * 0.21 - 1.0, 0.12 + y as f32 * 0.22, z as f32 * 0.21 - 1.0);
                let rot = Quat::from_rotation_y(0.07 * n as f32) * Quat::from_rotation_x(0.03 * (n % 7) as f32);
                let b = w.add_body(Isometry { pos, rot }, Velocity::default(), MassProps::from_box_density(half, 500.0), true);
                w.add_collider(b, Shape::Box { hx: half.x, hy: half.y, hz: half.z }, material(MaterialId::Wood));
                n += 1;
            }
        }
    }
    w
}

#[test]
#[ignore]
fn p4_pile_step_cost() {
    assert_eq!(std::env::var("RAYON_NUM_THREADS").as_deref(), Ok("1"), "run with RAYON_NUM_THREADS=1");
    // One warm-up run, then 5 timed runs of the whole 240-step settle.
    let mut times = Vec::new();
    let mut hash = String::new();
    for rep in 0..6 {
        let mut w = pile();
        let t0 = Instant::now();
        for _ in 0..240 {
            w.step(1.0 / 120.0);
        }
        let ms = t0.elapsed().as_secs_f64() * 1e3 / 240.0;
        hash = w.step_hash().iter().map(|b| format!("{:02x}", b)).collect();
        if rep > 0 {
            times.push(ms);
        }
        println!("P4COST rep {rep}{} {:.4} ms/step", if rep == 0 { " (warm-up)" } else { "" }, ms);
    }
    times.sort_by(|a, b| a.partial_cmp(b).unwrap());
    println!("P4COST median {:.4} ms/step  min {:.4}  max {:.4}  hash {}", times[2], times[0], times[4], &hash[..16]);
}

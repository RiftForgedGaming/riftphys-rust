//! P4-W1: riftphys-detcheck's scenes compiled to wasm32-unknown-unknown, so Node and browsers can be
//! checked against the native libm reference (OVERALL ea6ccaaab6ee49bb). The scene code is
//! copied from crates/riftphys-reality/src/bin/det_check.rs unchanged, except that the cube log
//! arrives as bytes and every hashed body float is checked for NaN. No wasm-bindgen: the host
//! calls p4w1_alloc, writes the cube log, calls p4w1_run, and reads p4w1_result_ptr/len.
#![allow(clippy::missing_safety_doc)]
use std::fmt::Write as _;

use riftphys_articulation::bodies::{D6Drive, D6Limit};
use riftphys_core::{BodyId, Isometry, Quat, Vec3, Velocity};
use riftphys_geom::{MassProps, Shape};
use riftphys_materials::materials::{material, MaterialId};
use riftphys_reality::cube_toss::{table_height, tosses, trace, Params, SIM_HZ};
use riftphys_reality::log::RealityLog;
use std::cell::Cell;
use riftphys_world::world::World;

const G: f32 = 9.81;
const FNV0: u64 = 0xcbf29ce484222325;

fn fnv(h: u64, x: u32) -> u64 { (h ^ x as u64).wrapping_mul(0x100000001b3) }
fn hex(h: [u8; 32]) -> String { h.iter().map(|b| format!("{:02x}", b)).collect() }
fn iso(pos: Vec3) -> Isometry { Isometry { pos, rot: Quat::IDENTITY } }

fn floor(w: &mut World, mat: MaterialId) {
    let g = w.add_body(iso(Vec3::new(0.0, -0.5, 0.0)), Velocity::default(), MassProps::infinite(), false);
    w.add_collider(g, Shape::Box { hx: 50.0, hy: 0.5, hz: 50.0 }, material(mat));
}

fn boxed(w: &mut World, pose: Isometry, half: Vec3, mass: f32, mat: MaterialId) -> BodyId {
    let mp = MassProps::from_box_density(half, mass / (8.0 * half.x * half.y * half.z));
    let b = w.add_body(pose, Velocity::default(), mp, true);
    w.add_collider(b, Shape::Box { hx: half.x, hy: half.y, hz: half.z }, material(mat));
    w.set_body_sleep_allowed(b, false);
    b
}

fn bits(w: &World, ids: &[BodyId]) -> u64 {
    let mut h = FNV0;
    for &b in ids {
        let (q, v) = (w.get_body_pose(b), w.get_body_vel(b));
        for x in [q.pos.x, q.pos.y, q.pos.z, q.rot.x, q.rot.y, q.rot.z, q.rot.w, v.lin.x, v.lin.y, v.lin.z, v.ang.x, v.ang.y, v.ang.z] {
            if x.is_nan() { NANS.with(|n| n.set(n.get() + 1)); }
            h = fnv(h, x.to_bits());
        }
    }
    h
}

/// parallel_replay_test's 200 boxes in two 10 x 10 layers, at 120 Hz.
fn pile200(out: &mut Vec<String>) {
    let mut w = World::with_capacity(256, 256);
    w.set_gravity(Vec3::new(0.0, -G, 0.0));
    let g = w.add_body(iso(Vec3::new(0.0, -0.5, 0.0)), Velocity::default(), MassProps::infinite(), false);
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
    for step in 1..=10_000usize {
        w.step(1.0 / 120.0);
        if step == 240 || step % 1000 == 0 { out.push(format!("pile200_120hz step {:5} {}", step, hex(w.step_hash()))); }
    }
}

/// restitution_toi_test's bounce scenes: the settled 20-box pyramid with a box dropped on it, or
/// the two-box stack with a box 1.2 m above.
fn bounce_scene(pile: bool, hz: f32) -> World {
    let half = Vec3::new(0.2, 0.1, 0.2);
    let mut w = World::with_capacity(32, 32);
    w.set_gravity(Vec3::new(0.0, -G, 0.0));
    w.set_bounce_dense_reference(false);
    floor(&mut w, MaterialId::Concrete);
    if pile {
        for (layer, n) in [6usize, 5, 4, 3, 2].iter().enumerate() {
            for i in 0..*n {
                let x = (i as f32 - (*n as f32 - 1.0) * 0.5) * 0.4;
                boxed(&mut w, iso(Vec3::new(x, 0.1 + 0.2 * layer as f32, 0.0)), half, 2.0, MaterialId::Aluminum);
            }
        }
        for _ in 0..hz as usize { w.step(1.0 / hz); }
        boxed(&mut w, iso(Vec3::new(-0.2, 2.0, 0.0)), half, 2.0, MaterialId::Aluminum);
    } else {
        for y in [0.1f32, 0.3, 1.5] { boxed(&mut w, iso(Vec3::new(0.0, y, 0.0)), half, 2.0, MaterialId::Aluminum); }
    }
    w
}

/// PARITY_SPEC W6's scene hashes (the first 16 hex digits are the spec's goldens).
fn w6_scenes(out: &mut Vec<String>) {
    for hz in [60.0f32, 240.0] {
        let mut w = bounce_scene(true, hz);
        for _ in 0..hz as usize { w.step(1.0 / hz); }
        out.push(format!("w6_pile20_{}hz 1s {}", hz, hex(w.step_hash())));
        let mut w = bounce_scene(false, hz);
        for _ in 0..(3.0 * hz) as usize { w.step(1.0 / hz); }
        out.push(format!("w6_stack_{}hz 3s {}", hz, hex(w.step_hash())));
        let mut w = World::with_capacity(16, 16);
        w.set_gravity(Vec3::new(0.0, -G, 0.0));
        floor(&mut w, MaterialId::Concrete);
        boxed(&mut w, iso(Vec3::new(0.0, 2.0, 0.0)), Vec3::new(0.2, 0.05, 0.2), 1.5, MaterialId::Aluminum);
        for _ in 0..(3.0 * hz) as usize { w.step(1.0 / hz); }
        out.push(format!("w6_drone_box_{}hz 3s {}", hz, hex(w.step_hash())));
    }
}

/// joint_bits_probe: a 4-link hinged chain (limit, motor, free hinges), 5 s.
fn joint_bits(out: &mut Vec<String>) {
    for hz in [60.0f32, 240.0] {
        let mut w = World::with_capacity(16, 16);
        w.set_gravity(Vec3::new(0.0, -G, 0.0));
        let p = w.add_body(iso(Vec3::new(0.0, 10.0, 0.0)), Velocity::default(), MassProps::infinite(), false);
        let (mut prev, mut ids) = (p, Vec::new());
        for k in 0..4 {
            let r = w.add_body(iso(Vec3::new(0.5 + k as f32, 10.0, 0.0)), Velocity::default(), MassProps::from_box_density(Vec3::new(0.5, 0.025, 0.025), 1000.0), true);
            let fa = if k == 0 { iso(Vec3::ZERO) } else { iso(Vec3::new(0.5, 0.0, 0.0)) };
            let j = w.add_hinge_joint(prev, r, fa, iso(Vec3::new(-0.5, 0.0, 0.0)), 2);
            match k {
                0 => w.set_d6_limit_r(j, 2, Some(D6Limit { min: -1.0, max: 1.0 })),
                1 => w.set_d6_drive_r(j, 2, Some(D6Drive { target: 2.0, kp: 0.0, kd: 0.0, max_impulse: 0.05, vel_mode: true })),
                _ => {}
            }
            ids.push(r);
            prev = r;
        }
        for _ in 0..(5.0 * hz) as usize { w.step(1.0 / hz); }
        out.push(format!("joint_chain_{}hz 5s {:016x}", hz, bits(&w, &ids)));
    }
}

/// w6_bits_probe: a hinged rubber rod swung into the floor and a free 2-link chain dropped, 3 s.
fn w6_jointed(out: &mut Vec<String>) {
    for hz in [60.0f32, 240.0] {
        let mut w = World::with_capacity(16, 16);
        w.set_gravity(Vec3::new(0.0, -G, 0.0));
        floor(&mut w, MaterialId::Rubber);
        let half = Vec3::new(0.5, 0.04, 0.04);
        let density = 2.0 / (8.0 * half.x * half.y * half.z);
        let p = w.add_body(iso(Vec3::new(0.0, 0.8, 0.0)), Velocity::default(), MassProps::infinite(), false);
        let rod = w.add_body(iso(Vec3::new(0.5, 0.8, 0.0)), Velocity::default(), MassProps::from_box_density(half, density), true);
        w.add_collider(rod, Shape::Box { hx: half.x, hy: half.y, hz: half.z }, material(MaterialId::Rubber));
        w.set_body_sleep_allowed(rod, false);
        w.add_hinge_joint(p, rod, iso(Vec3::ZERO), iso(Vec3::new(-0.5, 0.0, 0.0)), 2);
        let mut ids = vec![rod];
        let mut prev: Option<BodyId> = None;
        for k in 0..2 {
            let link = w.add_body(iso(Vec3::new(3.0 + k as f32, 1.5 + 0.3 * k as f32, 0.0)), Velocity::default(), MassProps::from_box_density(half, density), true);
            w.add_collider(link, Shape::Box { hx: half.x, hy: half.y, hz: half.z }, material(MaterialId::Rubber));
            w.set_body_sleep_allowed(link, false);
            if let Some(a) = prev { w.add_hinge_joint(a, link, iso(Vec3::new(0.5, 0.0, 0.0)), iso(Vec3::new(-0.5, 0.0, 0.0)), 2); }
            prev = Some(link);
            ids.push(link);
        }
        for _ in 0..(3.0 * hz) as usize { w.step(1.0 / hz); }
        out.push(format!("w6_jointed_{}hz 3s {:016x} {}", hz, bits(&w, &ids), hex(w.step_hash())));
    }
}

/// Every simulated frame of the 570 cube tosses, with the 2026-11-27 compliant fit.
fn cubes(text: &str, out: &mut Vec<String>) -> Result<(), String> {
    let log = RealityLog::parse(text)?;
    let ts = tosses(&log)?;
    let table_y = table_height(&ts);
    let p = Params { restitution: 0.0, mu_s: 0.6926091313362122, mu_k: 0.1851678341627121, stiffness: 20068.109375, dissipation: 2.975994348526001, patch_friction: false };
    let mut h = FNV0;
    for (k, t) in ts.iter().enumerate() {
        for (q, r) in trace(t, &p, table_y, SIM_HZ) {
            for x in [q.x, q.y, q.z, r.x, r.y, r.z, r.w] { if x.is_nan() { NANS.with(|n| n.set(n.get() + 1)); } h = fnv(h, x.to_bits()); }
        }
        if (k + 1) % 100 == 0 || k + 1 == ts.len() { out.push(format!("cube_tosses through {:3} {:016x}", k + 1, h)); }
    }
    Ok(())
}


thread_local! { static NANS: Cell<u64> = const { Cell::new(0) }; }
static mut RESULT: Vec<u8> = Vec::new();

#[no_mangle]
pub extern "C" fn p4w1_alloc(len: usize) -> *mut u8 {
    let mut v = vec![0u8; len];
    let p = v.as_mut_ptr();
    std::mem::forget(v);
    p
}

/// Runs every scene. `cubes_len` 0 skips the cube tosses. Returns the result text's length.
#[no_mangle]
pub unsafe extern "C" fn p4w1_run(cubes_ptr: *const u8, cubes_len: usize) -> usize {
    let mut lines = Vec::new();
    pile200(&mut lines);
    w6_scenes(&mut lines);
    joint_bits(&mut lines);
    w6_jointed(&mut lines);
    if cubes_len == 0 {
        lines.push("cube_tosses skipped (no --cubes file)".to_string());
    } else {
        let bytes = std::slice::from_raw_parts(cubes_ptr, cubes_len);
        match std::str::from_utf8(bytes) {
            Ok(text) => if let Err(e) = cubes(text, &mut lines) { lines.push(format!("cube_tosses ERROR {}", e)); },
            Err(e) => lines.push(format!("cube_tosses ERROR utf8 {}", e)),
        }
    }
    let mut overall = FNV0;
    for l in &lines { for b in l.bytes() { overall = fnv(overall, b as u32); } overall = fnv(overall, b'\n' as u32); }
    let mut text = String::new();
    writeln!(text, "riftphys-p4w1 v1").unwrap();
    writeln!(text, "target {} ({})", std::env::consts::ARCH, if cfg!(target_feature = "simd128") { "simd128 ON" } else { "scalar" }).unwrap();
    writeln!(text, "profile {}", if cfg!(debug_assertions) { "DEBUG" } else { "release" }).unwrap();
    text.push_str("---\n");
    for l in &lines { text.push_str(l); text.push('\n'); }
    writeln!(text, "OVERALL {:016x}", overall).unwrap();
    writeln!(text, "--- (not compared) nan_hashed {}", NANS.with(|n| n.get())).unwrap();
    let r = &mut *std::ptr::addr_of_mut!(RESULT);
    *r = text.into_bytes();
    r.len()
}

#[no_mangle]
pub unsafe extern "C" fn p4w1_result_ptr() -> *const u8 { (*std::ptr::addr_of!(RESULT)).as_ptr() }

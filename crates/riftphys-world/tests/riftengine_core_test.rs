//! RIFTENGINE_BACKEND_SPEC A2, the core parts (C2-C5): masks, sensors, local gravity, the central
//! force (extra acceleration) and the restitution threshold. The game-layer parts of A2 (intents,
//! the step accumulator, the tip lock, teleport, time scale) are tested in riftphys-game.
use riftphys_core::{BodyId, Isometry, Quat, Vec3, Velocity};
use riftphys_geom::{MassProps, Shape};
use riftphys_materials::materials::{material, MaterialId as M};
use riftphys_world::world::World;

fn iso(pos: Vec3) -> Isometry { Isometry { pos, rot: Quat::IDENTITY } }

fn ball(w: &mut World, pos: Vec3, vel: Vec3, mat: M) -> BodyId {
    let b = w.add_body(iso(pos), Velocity { lin: vel, ang: Vec3::ZERO }, MassProps::from_sphere_density(0.1, 1000.0), true);
    w.add_collider(b, Shape::Sphere { r: 0.1 }, material(mat));
    w.set_body_sleep_allowed(b, false);
    b
}

fn slab(w: &mut World, y: f32, mat: M) -> BodyId {
    let g = w.add_body(iso(Vec3::new(0.0, y, 0.0)), Velocity::default(), MassProps::infinite(), false);
    w.add_collider(g, Shape::Box { hx: 20.0, hy: 0.5, hz: 20.0 }, material(mat));
    g
}

/// C2: Bullet's pair rule over RiftEngine's 8 layer bits, with masks of all-ones, none, own bit,
/// the other's bit and all-but-the-other's bit; and rays (mask-0 colliders never hit).
#[test]
fn c2_mask_truth_table() {
    let masks = |own: u32, other: u32| [u32::MAX, 0, own, other, !other];
    let mut cases = 0;
    for ga in 0..8u32 {
        for gb in 0..8u32 {
            let (ba, bb) = (1u32 << ga, 1u32 << gb);
            for ma in masks(ba, bb) {
                for mb in masks(bb, ba) {
                    let mut w = World::with_capacity(4, 4);
                    w.set_gravity(Vec3::ZERO);
                    let s = w.add_body(iso(Vec3::ZERO), Velocity::default(), MassProps::infinite(), false);
                    let ca = w.add_collider(s, Shape::Box { hx: 0.5, hy: 0.5, hz: 0.5 }, material(M::Steel));
                    let d = w.add_body(iso(Vec3::new(0.0, 0.9, 0.0)), Velocity::default(), MassProps::from_box_density(Vec3::splat(0.5), 100.0), true);
                    let cb = w.add_collider(d, Shape::Box { hx: 0.5, hy: 0.5, hz: 0.5 }, material(M::Steel));
                    w.set_collider_filter(ca, ba, ma);
                    w.set_collider_filter(cb, bb, mb);
                    w.step(1.0 / 60.0);
                    let want = (ba & mb) != 0 && (bb & ma) != 0;
                    let got = !w.last_frame_contacts.is_empty();
                    assert_eq!(got, want, "pair: groups {:#x}/{:#x} masks {:#x}/{:#x}", ba, bb, ma, mb);
                    cases += 1;
                }
            }
        }
    }
    // Rays: a hit needs collider.group & ray mask != 0 and collider.mask != 0
    for g in 0..8u32 {
        for cm in [u32::MAX, 0, 1u32 << g] {
            for q in [u32::MAX, 0, 1u32 << g, !(1u32 << g)] {
                let mut w = World::with_capacity(4, 4);
                let s = w.add_body(iso(Vec3::ZERO), Velocity::default(), MassProps::infinite(), false);
                let c = w.add_collider(s, Shape::Box { hx: 0.5, hy: 0.5, hz: 0.5 }, material(M::Steel));
                w.set_collider_filter(c, 1 << g, cm);
                let want = ((1u32 << g) & q) != 0 && cm != 0;
                let ray = w.raycast_masked(Vec3::new(0.0, 5.0, 0.0), Vec3::new(0.0, -1.0, 0.0), 10.0, q, None).is_some();
                let sweep = w.sweep_capsule_masked(Vec3::new(0.0, 5.0, 0.0), Vec3::new(0.0, -5.0, 0.0), 0.1, 0.2, q, None).is_some();
                assert_eq!(ray, want, "ray: group {:#x} collider mask {:#x} ray mask {:#x}", 1u32 << g, cm, q);
                assert_eq!(sweep, want, "sweep: group {:#x} collider mask {:#x} ray mask {:#x}", 1u32 << g, cm, q);
                cases += 1;
            }
        }
    }
    println!("C2: {} cases", cases);
}

/// C3: a ball falling through a sensor follows the same path, bit for bit, as with no sensor, and
/// the sensor reports an event every step it overlaps.
#[test]
fn c3_sensor_is_invisible_to_the_solve() {
    let run = |sensor: bool| {
        let mut w = World::with_capacity(4, 4);
        w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
        let s = w.add_body(iso(Vec3::new(0.0, 1.0, 0.0)), Velocity::default(), MassProps::infinite(), false);
        if sensor {
            let c = w.add_collider(s, Shape::Box { hx: 1.0, hy: 0.5, hz: 1.0 }, material(M::Default));
            w.set_collider_sensor(c, true);
        }
        let b = ball(&mut w, Vec3::new(0.0, 3.0, 0.0), Vec3::ZERO, M::Rubber);
        let mut trace = Vec::new();
        let mut events = 0;
        for _ in 0..60 {
            w.step(1.0 / 60.0);
            let (p, v) = (w.get_body_pose(b), w.get_body_vel(b));
            trace.push([p.pos.x, p.pos.y, p.pos.z, v.lin.x, v.lin.y, v.lin.z].map(f32::to_bits));
            assert!(w.last_frame_contacts.is_empty(), "a sensor contact reached the solve");
            let overlaps = (p.pos.y - 1.0).abs() < 0.5 + 0.1;
            if sensor && overlaps { assert!(!w.sensor_events.is_empty(), "no sensor event while overlapping at y {:.3}", p.pos.y); events += 1; }
        }
        (trace, events)
    };
    let (with, events) = run(true);
    let (without, _) = run(false);
    assert_eq!(with, without, "the fall through a sensor differs from the fall with none");
    assert!(events > 0);
    println!("C3: identical fall, {} overlapping steps reported", events);
}

/// A free flight for C4's checks: `p0`/`v0` at 60 Hz for 1 s under the world's `world_g`, a
/// gravity override and an extra acceleration set before every step. Returns each step's
/// position bits, the largest |error| against the exact parabola of `want_a` (m), and the largest
/// |position| seen.
fn flight(world_g: Vec3, over: Option<Vec3>, extra: Vec3, p0: Vec3, v0: Vec3, want_a: Vec3) -> (Vec<[u32; 3]>, f32, f32) {
    let hz = 60.0f32;
    let mut w = World::with_capacity(4, 4);
    w.set_gravity(world_g);
    let b = ball(&mut w, p0, v0, M::Steel);
    if over.is_some() { w.set_body_gravity(b, over); }
    let (mut bits, mut err, mut big) = (Vec::new(), 0.0f32, 0.0f32);
    for k in 1..=(hz as usize) {
        if extra != Vec3::ZERO { w.set_body_extra_accel(b, extra); }
        w.step(1.0 / hz);
        let t = k as f32 / hz;
        let p = w.get_body_pose(b).pos;
        err = err.max((p - (p0 + v0 * t + want_a * (0.5 * t * t))).length());
        big = big.max(p.abs().max_element());
        bits.push([p.x, p.y, p.z].map(f32::to_bits));
    }
    (bits, err, big)
}

/// Amendment 1 (2026-11-16, after a fail): the parabola checks are bit-identity with world gravity
/// of the same total acceleration, plus a derived guard against a bug both paths share,
/// |err| <= steps x ulp(max |pos|). The relative error against the 1 s displacement is reported,
/// not gated (it measured 1.18e-5 for the central force from a 20 m start: f32 accumulation that
/// world gravity shows identically).
fn c4_gate(label: &str, a: (Vec<[u32; 3]>, f32, f32), b: (Vec<[u32; 3]>, f32, f32), disp: f32) {
    let steps = a.0.len() as f32;
    let guard = steps * a.2 * f32::EPSILON;
    println!("{}: bit-identical to world gravity {}, |err| {:.3e} m (guard {:.3e} m), relative to the 1 s displacement {:.2e}",
             label, a.0 == b.0, a.1, guard, a.1 / disp);
    assert_eq!(a.0, b.0, "{}: not bit-identical to world gravity of the same acceleration", label);
    assert!(a.1 <= guard, "{}: parabola error {:.3e} m above the guard {:.3e} m", label, a.1, guard);
}

/// C4: a gravity override gives the parabola world gravity gives (from 10 m up); clearing it
/// restores the world's gravity.
#[test]
fn c4_local_gravity_parabola() {
    let g = Vec3::new(1.5, -3.0, 0.5);
    let (p0, v0) = (Vec3::new(0.0, 10.0, 0.0), Vec3::new(1.0, 2.0, -0.5));
    let world_g = Vec3::new(0.0, -9.81, 0.0);
    let a = flight(world_g, Some(g), Vec3::ZERO, p0, v0, g);
    let b = flight(g, None, Vec3::ZERO, p0, v0, g);
    c4_gate("C4 local gravity (10 m)", a, b, (v0 + g * 0.5).length());
    let hz = 60.0f32;
    let mut w = World::with_capacity(4, 4);
    w.set_gravity(world_g);
    let id = ball(&mut w, p0, v0, M::Steel);
    w.set_body_gravity(id, Some(g));
    w.step(1.0 / hz);
    w.set_body_gravity(id, None);
    let v = w.get_body_vel(id).lin;
    w.step(1.0 / hz);
    let acc = (w.get_body_vel(id).lin - v) * hz;
    assert!((acc - world_g).length() <= 1e-4 * 9.81, "after reset: acceleration {:?}", acc);
}

/// One trace of a ball bouncing on a floor (sign +1) or, mirrored, on a ceiling under reversed
/// gravity (sign -1); positions are reported mirrored back.
fn mirrored_bounce(sign: f32, extra: bool) -> Vec<(f32, f32)> {
    let hz = 60.0f32;
    let mut w = World::with_capacity(4, 4);
    let g = Vec3::new(0.0, -9.81, 0.0);
    w.set_gravity(if extra { Vec3::ZERO } else { g });
    slab(&mut w, -0.5 * sign, M::Steel);
    let b = ball(&mut w, Vec3::new(0.0, 1.0 * sign, 0.0), Vec3::ZERO, M::Rubber);
    if sign < 0.0 { w.set_body_gravity(b, Some(-g)); }
    let mut out = Vec::new();
    for _ in 0..(3.0 * hz) as usize {
        if extra { w.set_body_extra_accel(b, g * sign); }
        w.step(1.0 / hz);
        let (p, v) = (w.get_body_pose(b).pos.y * sign, w.get_body_vel(b).lin.y * sign);
        out.push((p, v));
    }
    out
}

fn compare(a: &[(f32, f32)], b: &[(f32, f32)], what: &str) {
    let scale = a.iter().map(|x| x.0.abs()).fold(0.0f32, f32::max);
    let worst = a.iter().zip(b).map(|(x, y)| (x.0 - y.0).abs().max((x.1 - y.1).abs() / 10.0)).fold(0.0f32, f32::max) / scale;
    println!("{}: worst relative difference {:.2e}", what, worst);
    assert!(worst <= 1e-5, "{}: {:.2e}", what, worst);
}

/// C4: a bounce off a ceiling under reversed gravity mirrors the floor bounce.
#[test]
fn c4_ceiling_bounce_mirrors_the_floor() {
    compare(&mirrored_bounce(1.0, false), &mirrored_bounce(-1.0, false), "C4 ceiling bounce");
}

/// C4: a 3-box stack resting on a ceiling under reversed gravity settles like its floor mirror.
#[test]
fn c4_ceiling_stack_mirrors_the_floor() {
    let run = |sign: f32| {
        let hz = 60.0f32;
        let mut w = World::with_capacity(8, 8);
        let g = Vec3::new(0.0, -9.81, 0.0);
        w.set_gravity(g);
        slab(&mut w, -0.5 * sign, M::Concrete);
        let mut boxes = Vec::new();
        for k in 0..3 {
            let half = Vec3::new(0.2, 0.1, 0.2);
            let b = w.add_body(iso(Vec3::new(0.01 * k as f32, (0.1 + 0.2 * k as f32 + 0.001) * sign, 0.0)), Velocity::default(), MassProps::from_box_density(half, 500.0), true);
            w.add_collider(b, Shape::Box { hx: half.x, hy: half.y, hz: half.z }, material(M::Wood));
            w.set_body_sleep_allowed(b, false);
            if sign < 0.0 { w.set_body_gravity(b, Some(-g)); }
            boxes.push(b);
        }
        let mut out = Vec::new();
        for _ in 0..(2.0 * hz) as usize {
            w.step(1.0 / hz);
            for &b in &boxes { let p = w.get_body_pose(b).pos; out.push((p.x, p.y * sign)); }
        }
        out
    };
    let (floor, ceiling) = (run(1.0), run(-1.0));
    let scale = floor.iter().map(|x| x.1.abs()).fold(0.0f32, f32::max);
    let worst = floor.iter().zip(&ceiling).map(|(a, b)| (a.0 - b.0).abs().max((a.1 - b.1).abs())).fold(0.0f32, f32::max) / scale;
    println!("C4 ceiling stack: worst relative difference {:.2e}", worst);
    assert!(worst <= 1e-5, "C4 ceiling stack: {:.2e}", worst);
}

/// C4: a constant central force (extra acceleration F/m) gives the parabola world gravity of
/// g + F/m gives (from 20 m up), and a bounce under it mirrors the same bounce under an equal
/// world gravity.
#[test]
fn c4_central_force() {
    let g = Vec3::new(0.0, -9.81, 0.0);
    let x = Vec3::new(2.0, 1.0, 0.0);
    let p0 = Vec3::new(0.0, 20.0, 0.0);
    let a = flight(g, None, x, p0, Vec3::ZERO, g + x);
    let b = flight(g + x, None, Vec3::ZERO, p0, Vec3::ZERO, g + x);
    c4_gate("C4 central force (20 m)", a, b, ((g + x) * 0.5).length());
    compare(&mirrored_bounce(1.0, false), &mirrored_bounce(1.0, true), "C4 bounce under a central force");
}

/// C5: at 0.2 m/s an approach at 0.25 m/s bounces and one at 0.15 m/s doesn't; at the default
/// 1 m/s neither does.
#[test]
fn c5_restitution_threshold() {
    let rebound = |threshold: Option<f32>, speed: f32| {
        let mut w = World::with_capacity(4, 4);
        w.set_gravity(Vec3::ZERO);
        if let Some(t) = threshold { w.set_restitution_threshold(t); }
        slab(&mut w, -0.5, M::Steel);
        let b = ball(&mut w, Vec3::new(0.0, 0.1 + 0.02, 0.0), Vec3::new(0.0, -speed, 0.0), M::Rubber);
        for _ in 0..60 { w.step(1.0 / 60.0); }
        w.get_body_vel(b).lin.y
    };
    let (a, b, c) = (rebound(Some(0.2), 0.25), rebound(Some(0.2), 0.15), rebound(None, 0.25));
    println!("C5: at 0.2, 0.25 m/s rebounds at {:.4}, 0.15 m/s at {:.4}; at the default, 0.25 m/s at {:.4}", a, b, c);
    assert!(a > 0.1, "0.25 m/s at threshold 0.2 didn't bounce ({:.4})", a);
    assert!(b.abs() < 0.01, "0.15 m/s at threshold 0.2 bounced ({:.4})", b);
    assert!(c.abs() < 0.01, "0.25 m/s at the default threshold bounced ({:.4})", c);
}

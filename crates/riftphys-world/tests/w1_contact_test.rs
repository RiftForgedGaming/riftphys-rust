//! WORLD_SENSES_W1_SPEC section 4: the contact readings (tangential impulse, the shock share and
//! the physical normal impulse, slip and the clamp state, patch reports, normal_force and
//! contact_force). Criteria fixed 2026-11-16 (r2). The biped-stand parts are in riftphys-uriel.
use riftphys_core::{BodyId, Isometry, Quat, Vec3, Velocity};
use riftphys_geom::{MassProps, Shape};
use riftphys_materials::materials::{material, MatPairProps, MaterialId as M};
use riftphys_world::world::{Contact, World};

const G: f32 = 9.81;

fn iso(pos: Vec3) -> Isometry { Isometry { pos, rot: Quat::IDENTITY } }

/// The friction coefficient the solver uses at slip speed `s` (solver.rs `mu_dynamic`).
fn mu_dyn(p: &MatPairProps, s: f32) -> f32 { p.mu_k + (p.mu_s - p.mu_k) * (-(s / p.stribeck_v.max(1e-4)).powi(2)).exp() }

fn world(hz_ground_mat: M) -> (World, BodyId) {
    let mut w = World::with_capacity(8, 8);
    w.set_gravity(Vec3::new(0.0, -G, 0.0));
    let g = w.add_body(iso(Vec3::new(0.0, -0.5, 0.0)), Velocity::default(), MassProps::infinite(), false);
    w.add_collider(g, Shape::Box { hx: 50.0, hy: 0.5, hz: 50.0 }, material(hz_ground_mat));
    (w, g)
}

fn cube(w: &mut World, pose: Isometry, vel: Velocity, mass: f32, half: f32, mat: M) -> BodyId {
    let b = w.add_body(pose, vel, MassProps::from_box_density(Vec3::splat(half), mass / (8.0 * half * half * half)), true);
    w.add_collider(b, Shape::Box { hx: half, hy: half, hz: half }, material(mat));
    w.set_body_sleep_allowed(b, false);
    b
}

/// The contacts touching `body`'s colliders, with the sign that makes each impulse act on `body`.
fn on_body<'a>(w: &'a World, body: BodyId) -> Vec<(&'a Contact, f32)> {
    w.last_frame_contacts.iter().filter_map(|c| {
        if w.colliders[c.a_collider].body == body { Some((c, -1.0)) }
        else if c.b_collider != usize::MAX && c.b_collider < w.colliders.len() && w.colliders[c.b_collider].body == body { Some((c, 1.0)) }
        else { None }
    }).collect()
}

/// T3 for one contact: the friction impulse within mu_dyn(slip) x jn.
fn coulomb_ok(p: &MatPairProps, c: &Contact) -> bool {
    c.tangent_impulse.length() <= mu_dyn(p, c.slip.length()) * c.normal_impulse() * (1.0 + 1e-5) + 1e-6
}

/// T1: kinetic friction on a sliding box equals mu_k(v) x the normal load, opposing the slip.
#[test]
fn t1_kinetic_friction() {
    let hz = 240.0f32;
    let (mut w, _) = world(M::Concrete);
    let p = w.pair_props(M::Concrete, M::Concrete);
    let b = cube(&mut w, iso(Vec3::new(0.0, 0.1, 0.0)), Velocity { lin: Vec3::new(2.0, 0.0, 0.0), ang: Vec3::ZERO }, 1.0, 0.1, M::Concrete);
    let mut checked = 0;
    let mut worst = 0.0f32;
    for k in 0..(1.0 * hz) as usize {
        w.step(1.0 / hz);
        if k < 10 || w.get_body_vel(b).lin.length() < 0.1 { continue; }
        let cs = on_body(&w, b);
        let (mut ft, mut lim) = (Vec3::ZERO, 0.0f32);
        let mut slip_dir = Vec3::ZERO;
        for (c, _) in &cs {
            assert!(coulomb_ok(&p, c), "T3: step {} a contact exceeds the Coulomb bound", k);
            assert!(c.sliding, "T1: step {} a sliding contact isn't flagged sliding", k);
            ft += c.tangent_impulse;
            lim += mu_dyn(&p, c.slip.length()) * c.normal_impulse();
            slip_dir += c.slip;
        }
        let rel = (ft.length() - lim).abs() / lim;
        worst = worst.max(rel);
        assert!(rel <= 0.01, "T1: step {} |sum ft| {:.5} against mu jn {:.5} ({:.3}%)", k, ft.length(), lim, rel * 100.0);
        let cos = ft.normalize().dot(slip_dir.normalize());
        assert!(cos <= -0.999, "T1: step {} friction doesn't oppose the slip (cos {:.4})", k, cos);
        checked += 1;
    }
    println!("T1: {} sliding steps, worst |ft| vs mu jn {:.4}%", checked, worst * 100.0);
    assert!(checked > 20);
}

/// T2: a box resting on a slope at 0.8 atan(mu_s) holds: friction m g sin, normal m g cos.
#[test]
fn t2_static_on_a_slope() {
    let hz = 240.0f32;
    let mut w = World::with_capacity(8, 8);
    w.set_gravity(Vec3::new(0.0, -G, 0.0));
    let p = w.pair_props(M::Concrete, M::Concrete);
    let th = 0.8 * p.mu_s.atan();
    let rot = Quat::from_rotation_z(th);
    let n = rot * Vec3::Y;
    let g = w.add_body(Isometry { pos: -n * 0.5, rot }, Velocity::default(), MassProps::infinite(), false);
    w.add_collider(g, Shape::Box { hx: 50.0, hy: 0.5, hz: 50.0 }, material(M::Concrete));
    let m = 1.0f32;
    let b = cube(&mut w, Isometry { pos: n * 0.1, rot }, Velocity::default(), m, 0.1, M::Concrete);
    for _ in 0..(1.0 * hz) as usize { w.step(1.0 / hz); }
    let cs = on_body(&w, b);
    let dt = 1.0 / hz;
    let (mut ft, mut fnn, mut slip, mut sliding, mut at_limit) = (Vec3::ZERO, 0.0f32, 0.0f32, false, 0);
    for (c, _) in &cs {
        println!("T2 contact: jn {:.5} |jt| {:.5} mu jn {:.5} ratio {:.5} slip {:.3e} sliding {} shock {:.5}", c.normal_impulse(), c.tangent_impulse.length(),
                 mu_dyn(&p, c.slip.length()) * c.normal_impulse(), c.tangent_impulse.length() / (mu_dyn(&p, c.slip.length()) * c.normal_impulse()).max(1e-12), c.slip.length(), c.sliding, c.shock_impulse);
        assert!(coulomb_ok(&p, c), "T3: a resting contact exceeds the Coulomb bound");
        ft += c.tangent_impulse;
        fnn += c.normal_impulse();
        slip = slip.max(c.slip.length());
        sliding |= c.sliding;
        if c.at_limit { at_limit += 1; }
    }
    // Amendment 2 (2026-11-16): `sliding` needs the clamp and slip >= SLIDING_SLIP; the clamp alone
    // (`at_limit`) is reported, since Gauss-Seidel saturates a lightly loaded corner at rest
    println!("T2: {} of {} contacts at their friction limit", at_limit, cs.len());
    let (ft, fnn) = (ft.length() / dt, fnn / dt);
    let (want_t, want_n) = (m * G * th.sin(), m * G * th.cos());
    println!("T2: slope {:.2} deg, friction {:.4} N (want {:.4}), normal {:.4} N (want {:.4}), slip {:.2e} m/s, sliding {}",
             th.to_degrees(), ft, want_t, fnn, want_n, slip, sliding);
    assert!((ft - want_t).abs() <= 0.01 * want_t, "T2: friction {:.4} against {:.4}", ft, want_t);
    assert!((fnn - want_n).abs() <= 0.01 * want_n, "T2: normal {:.4} against {:.4}", fnn, want_n);
    assert!(slip < 1e-3, "T2: slip {:.3e} m/s", slip);
    assert!(!sliding, "T2: a resting contact is flagged sliding");
}

/// T4: patch friction's equal split reproduces the patch impulse and the moment it applied, and
/// a spinning box's torsion opposes the spin.
#[test]
fn t4_patch_friction_report() {
    for (spin, label) in [(0.0f32, "sliding"), (3.0, "sliding and spinning")] {
        let hz = 240.0f32;
        let (mut w, _) = world(M::Concrete);
        let mut p = w.pair_props(M::Concrete, M::Concrete);
        p.patch_friction = true;
        w.set_pair_props(M::Concrete, M::Concrete, p);
        let b = cube(&mut w, iso(Vec3::new(0.0, 0.1, 0.0)), Velocity { lin: Vec3::new(2.0, 0.0, 0.0), ang: Vec3::new(0.0, spin, 0.0) }, 1.0, 0.1, M::Concrete);
        let mut checked = 0;
        for k in 0..(0.5 * hz) as usize {
            w.step(1.0 / hz);
            if k < 10 || w.last_frame_patches.is_empty() { continue; }
            let pr = w.last_frame_patches[0];
            let pts: Vec<&Contact> = w.last_frame_contacts.iter().filter(|c| c.a_collider == pr.a_collider && c.b_collider == pr.b_collider).collect();
            let sum = pts.iter().fold(Vec3::ZERO, |s, c| s + c.tangent_impulse);
            let scale = pr.tangent_impulse.length().max(1e-9);
            assert!((sum - pr.tangent_impulse).length() <= 1e-6 * scale.max(1.0), "T4: step {} points sum to {:?}, patch {:?}", k, sum, pr.tangent_impulse);
            for x in [pr.centroid, w.get_body_pose(b).pos] {
                let m_pts = pts.iter().fold(Vec3::ZERO, |s, c| s + (c.point - x).cross(c.tangent_impulse)) + pr.normal * pr.torsion_impulse;
                let m_patch = (pr.centroid - x).cross(pr.tangent_impulse) + pr.normal * pr.torsion_impulse;
                assert!((m_pts - m_patch).length() <= 1e-6 * (scale * 0.2 + pr.torsion_impulse.abs()).max(1e-6) * 10.0,
                        "T4: step {} moment about {:?}: points {:?}, patch {:?}", k, x, m_pts, m_patch);
            }
            if spin > 0.0 && w.get_body_vel(b).ang.y > 0.1 {
                assert!(pr.torsion_impulse * w.get_body_vel(b).ang.y < 0.0, "T4: step {} torsion {:.3e} doesn't oppose the spin", k, pr.torsion_impulse);
            }
            checked += 1;
        }
        println!("T4 ({}): {} steps checked", label, checked);
        assert!(checked > 10);
    }
}

/// T5: a 1000 kg box resting on a 1 kg box: the interface carries 1000 g and the ground 1001 g,
/// on the physical normal impulse. A fail is a solver finding (the "heavy" word stays unavailable).
/// The Reviewer's check (2026-11-16): read over a 60-step window after 1 s, with the heavy box's
/// momentum budget per step, to separate a step-to-step alternation, the shock pass's share and
/// a velocity write outside the contact impulses.
#[test]
fn t5_heavy_on_light() {
    let hz = 240.0f32;
    let dt = 1.0 / hz;
    let (mut w, _) = world(M::Concrete);
    let p = w.pair_props(M::Concrete, M::Concrete);
    let light = cube(&mut w, iso(Vec3::new(0.0, 0.1, 0.0)), Velocity::default(), 1.0, 0.1, M::Concrete);
    let heavy = cube(&mut w, iso(Vec3::new(0.0, 0.3, 0.0)), Velocity::default(), 1000.0, 0.1, M::Concrete);
    for _ in 0..(1.0 * hz) as usize { w.step(dt); }
    let (mh, ml) = (1000.0f32, 1.0f32);
    let n = 60;
    let (mut s_inter, mut s_ground, mut s_ishock, mut s_gshock, mut s_dp, mut s_res, mut s_resl) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
    println!("T5 step | interface phys, shock, total (N s) | ground phys, shock | heavy d(m vy) | heavy residual | light residual");
    for k in 0..n {
        let (vh0, vl0) = (w.get_body_vel(heavy).lin.y, w.get_body_vel(light).lin.y);
        w.step(dt);
        let (vh1, vl1) = (w.get_body_vel(heavy).lin.y, w.get_body_vel(light).lin.y);
        let (mut ip, mut is, mut it, mut gp, mut gs, mut gt) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for c in &w.last_frame_contacts {
            let (ba, bb) = (w.colliders[c.a_collider].body, w.colliders[c.b_collider].body);
            assert!(coulomb_ok(&p, c), "T3: a T5 contact exceeds the Coulomb bound");
            if (ba == light && bb == heavy) || (ba == heavy && bb == light) { ip += c.normal_impulse(); is += c.shock_impulse; it += c.impulse; }
            else if ba == light || bb == light { gp += c.normal_impulse(); gs += c.shock_impulse; gt += c.impulse; }
        }
        // Heavy: d(m vy) = interface total (up) - m g dt + anything else written into its velocity
        let dph = mh * (vh1 - vh0);
        let res_h = dph - (it - mh * G * dt);
        // Light: d(m vy) = ground total - interface total - m g dt + ...
        let res_l = ml * (vl1 - vl0) - (gt - it - ml * G * dt);
        if k < 8 || k % 10 == 0 {
            println!("T5 {:3} | {:.4} {:+.4} {:.4} | {:.4} {:+.4} | {:+.5} | {:+.5} | {:+.5}", k, ip, is, it, gp, gs, dph, res_h, res_l);
        }
        s_inter += ip as f64; s_ground += gp as f64; s_ishock += is as f64; s_gshock += gs as f64; s_dp += dph as f64; s_res += res_h as f64; s_resl += res_l as f64;
    }
    let nf = n as f64;
    let (inter, ground) = ((s_inter / nf) as f32 / dt, (s_ground / nf) as f32 / dt);
    println!("T5 window of {} steps: interface {:.1} N (want {:.1}), ground {:.1} N (want {:.1}); shock means: interface {:+.4}, ground {:+.4} N s; heavy d(m vy) sum {:+.4}; residual sums: heavy {:+.4}, light {:+.4} N s",
             n, inter, 1000.0 * G, ground, 1001.0 * G, s_ishock / nf, s_gshock / nf, s_dp, s_res, s_resl);
    assert!((inter - 1000.0 * G).abs() <= 0.01 * 1000.0 * G, "T5: interface {:.1} N against {:.1}", inter, 1000.0 * G);
    assert!((ground - 1001.0 * G).abs() <= 0.01 * 1001.0 * G, "T5: ground {:.1} N against {:.1}", ground, 1001.0 * G);
}

/// T5b (pre-registered 2026-11-16, before any run): the T5 stack over 0-20 s in 60-step windows.
/// A pair's reading is settled when its shock share over the window, sum shock / sum impulse, is
/// <= 0.5% (W1.4's settled rule). In every settled window the pair reads within 1% (interface
/// 1000 g, ground 1001 g); each pair has a settled window before 5 s.
#[test]
fn t5b_settled_readings() {
    let hz = 240.0f32;
    let dt = 1.0 / hz;
    let (mut w, _) = world(M::Concrete);
    let light = cube(&mut w, iso(Vec3::new(0.0, 0.1, 0.0)), Velocity::default(), 1.0, 0.1, M::Concrete);
    let heavy = cube(&mut w, iso(Vec3::new(0.0, 0.3, 0.0)), Velocity::default(), 1000.0, 0.1, M::Concrete);
    let (want_i, want_g) = (1000.0 * G, 1001.0 * G);
    let (mut first_i, mut first_g, mut settled_i, mut settled_g) = (None, None, 0, 0);
    for win in 0..80usize {
        // [phys, shock, total] for the interface and the ground
        let (mut i, mut g) = ([0.0f64; 3], [0.0f64; 3]);
        for _ in 0..60 {
            w.step(dt);
            for c in &w.last_frame_contacts {
                let (ba, bb) = (w.colliders[c.a_collider].body, w.colliders[c.b_collider].body);
                let x = [c.normal_impulse() as f64, c.shock_impulse as f64, c.impulse as f64];
                let acc = if (ba == light && bb == heavy) || (ba == heavy && bb == light) { &mut i } else if ba == light || bb == light { &mut g } else { continue };
                for k in 0..3 { acc[k] += x[k]; }
            }
        }
        let end = (win + 1) as f32 * 60.0 * dt;
        for (label, acc, want, first, n) in [("interface", i, want_i, &mut first_i, &mut settled_i), ("ground", g, want_g, &mut first_g, &mut settled_g)] {
            let share = acc[1] / acc[2];
            if share > 0.005 { continue; }
            let f = (acc[0] / 60.0 / dt as f64) as f32;
            if first.is_none() { *first = Some(end); println!("T5b {}: first settled window ends {:.2} s (shock share {:.4}%), reads {:.1} N against {:.1}", label, end, share * 100.0, f, want); }
            *n += 1;
            assert!((f - want).abs() <= 0.01 * want, "T5b: {} window ending {:.2} s is settled (share {:.4}%) but reads {:.1} N against {:.1}", label, end, share * 100.0, f, want);
        }
    }
    println!("T5b: settled windows: interface {} of 80, ground {} of 80", settled_i, settled_g);
    assert!(first_i.map_or(false, |t| t <= 5.0), "T5b: no settled interface window before 5 s");
    assert!(first_g.map_or(false, |t| t <= 5.0), "T5b: no settled ground window before 5 s");
}

/// T5c (pre-registered 2026-11-16, before any run; cases not seen before): the island-wide
/// settled rule, W1.4 r2 candidate. An island is the dynamic bodies a stack's contacts connect
/// (the static ground doesn't connect stacks). In every 60-step window, 0-20 s, where the island's
/// largest pair shock share is <= 0.5%, every pair in it reads within 1% of its static load (g x
/// the mass above); each island has a settled window before 5 s; in case (iii) the 1:1 island is
/// settled before the 1000:1 island is, or by 0.5 s.
fn t5c_case(label: &str, hz: f32, stacks: &[(f32, &[f32])]) -> Vec<Option<f32>> {
    let dt = 1.0 / hz;
    let (mut w, ground) = world(M::Concrete);
    let mut bodies: Vec<Vec<BodyId>> = Vec::new();
    for (x, masses) in stacks {
        let mut col = Vec::new();
        for (k, m) in masses.iter().enumerate() {
            col.push(cube(&mut w, iso(Vec3::new(*x, 0.1 + 0.2 * k as f32, 0.0)), Velocity::default(), *m, 0.1, M::Concrete));
        }
        bodies.push(col);
    }
    let mut first = vec![None; stacks.len()];
    let windows = (20.0 * hz / 60.0) as usize;
    for win in 0..windows {
        // Per stack, per pair (below body k): [phys, shock, total]
        let mut acc: Vec<Vec<[f64; 3]>> = stacks.iter().map(|(_, m)| vec![[0.0; 3]; m.len()]).collect();
        for _ in 0..60 {
            w.step(dt);
            for c in &w.last_frame_contacts {
                let (ba, bb) = (w.colliders[c.a_collider].body, w.colliders[c.b_collider].body);
                for (s, col) in bodies.iter().enumerate() {
                    for k in 0..col.len() {
                        let below = if k == 0 { ground } else { col[k - 1] };
                        if (ba == below && bb == col[k]) || (ba == col[k] && bb == below) {
                            let x = [c.normal_impulse() as f64, c.shock_impulse as f64, c.impulse as f64];
                            for q in 0..3 { acc[s][k][q] += x[q]; }
                        }
                    }
                }
            }
        }
        let end = (win + 1) as f32 * 60.0 * dt;
        for (s, (_, masses)) in stacks.iter().enumerate() {
            // |share| (2026-11-17): the shock pass can lower an earlier impulse, so a share can be
            // negative, and it mustn't pass as more settled than zero
            let share = acc[s].iter().map(|a| if a[2] > 0.0 { (a[1] / a[2]).abs() } else { 0.0 }).fold(f64::MIN, f64::max);
            // Diagnosis (the Reviewer, 2026-11-17): every box's pose and which pairs carried contact
            let poses: Vec<String> = bodies[s].iter().map(|&b| { let p = w.get_body_pose(b); let r = p.rot; format!("({:+.4}, {:+.4}, {:+.4}) rot ({:+.3}, {:+.3}, {:+.3}, {:+.3})", p.pos.x, p.pos.y, p.pos.z, r.x, r.y, r.z, r.w) }).collect();
            let carried: Vec<bool> = acc[s].iter().map(|a| a[2] > 0.0).collect();
            println!("T5c {} window ending {:.2} s, stack {}: largest share {:.4}%, pairs carrying contact {:?}, poses {}", label, end, s, share * 100.0, carried, poses.join(" "));
            if share > 0.005 { continue; }
            // Premise (the Reviewer, 2026-11-17, after (i)'s fail; no criterion changed): a pair with
            // no contact isn't settled, it's gone. The test's island is the stack as built; W1.4 itself
            // builds the island from contacts.
            if let Some(k) = carried.iter().position(|&c| !c) {
                panic!("T5c {}: premise broken: stack {} pair {} carried no contact in the window ending {:.2} s; poses {}", label, s, k, end, poses.join(" "));
            }
            for k in 0..masses.len() {
                let load: f32 = masses[k..].iter().sum::<f32>() * G;
                let f = (acc[s][k][0] / 60.0 / dt as f64) as f32;
                assert!((f - load).abs() <= 0.01 * load, "T5c {}: stack {} window ending {:.2} s is settled (largest share {:.4}%) but pair {} reads {:.2} N against {:.2}",
                        label, s, end, share * 100.0, k, f, load);
            }
            if first[s].is_none() { first[s] = Some(end); println!("T5c {}: stack {} first settled window ends {:.2} s (largest share {:.4}%)", label, s, end, share * 100.0); }
        }
    }
    for (s, f) in first.iter().enumerate() {
        assert!(f.map_or(false, |t| t <= 5.0), "T5c {}: stack {} has no settled window before 5 s ({:?})", label, s, f);
    }
    first
}

// One test per case (the Reviewer, 2026-11-17), so an assert in one can't hide the others.
#[test]
fn t5c_i_three_stack_60hz() {
    t5c_case("(i) 1/100/1000 kg at 60 Hz", 60.0, &[(0.0, &[1.0, 100.0, 1000.0])]);
}

/// (iv), pre-registered 2026-11-17 before any run: (i)'s stack at 240 Hz, to widen W1.4 r2's
/// scope to three-high.
#[test]
fn t5c_iv_three_stack_240hz() {
    t5c_case("(iv) 1/100/1000 kg at 240 Hz", 240.0, &[(0.0, &[1.0, 100.0, 1000.0])]);
}

#[test]
fn t5c_ii_pair_120hz() {
    t5c_case("(ii) 1000:1 at 120 Hz", 120.0, &[(0.0, &[1.0, 1000.0])]);
}

#[test]
fn t5c_iii_light_beside_heavy_240hz() {
    let f = t5c_case("(iii) 1:1 beside 1000:1 at 240 Hz", 240.0, &[(2.0, &[1.0, 1.0]), (-2.0, &[1.0, 1000.0])]);
    let (light, heavy) = (f[0].unwrap(), f[1].unwrap());
    assert!(light <= heavy || light <= 0.5, "T5c (iii): the 1:1 island settled at {:.2} s, after the 1000:1 island ({:.2} s)", light, heavy);
}

/// T6: a sphere rolling without slipping reads no slip; one launched with back-spin reads sliding
/// until it rolls.
#[test]
fn t6_rolling() {
    let hz = 240.0f32;
    let r = 0.1f32;
    for backspin in [false, true] {
        let (mut w, _) = world(M::Concrete);
        let v = 5.0f32;
        let wz = if backspin { v / r } else { -v / r };
        let s = w.add_body(iso(Vec3::new(0.0, r, 0.0)), Velocity { lin: Vec3::new(v, 0.0, 0.0), ang: Vec3::new(0.0, 0.0, wz) },
                           MassProps::from_sphere_density(r, 1000.0), true);
        w.add_collider(s, Shape::Sphere { r }, material(M::Concrete));
        w.set_body_sleep_allowed(s, false);
        let (mut worst, mut slid, mut rolled_at) = (0.0f32, 0usize, None);
        for k in 0..(1.0 * hz) as usize {
            w.step(1.0 / hz);
            for (c, _) in on_body(&w, s) {
                if c.normal_impulse() <= 0.0 { continue; }
                if !backspin {
                    worst = worst.max(c.slip.length());
                    assert!(!c.sliding, "T6: step {} a rolling sphere is flagged sliding (slip {:.3e})", k, c.slip.length());
                } else if c.sliding { slid += 1; } else if rolled_at.is_none() { rolled_at = Some(k); }
            }
        }
        if !backspin {
            println!("T6 rolling: worst slip {:.3e} m/s", worst);
            assert!(worst < 1e-3, "T6: rolling sphere slip {:.3e} m/s", worst);
        } else {
            println!("T6 back-spin: sliding for {} steps, rolling from step {:?}", slid, rolled_at);
            assert!(slid > 0, "T6: a back-spinning sphere never reads sliding");
        }
    }
}

/// F1: normal_force is the sum of the body's physical normal impulses over dt, bit for bit, and
/// contact_force the signed sum of (n jn + t).
#[test]
fn f1_force_readings() {
    let hz = 240.0f32;
    let dt = 1.0 / hz;
    let (mut w, _) = world(M::Concrete);
    let light = cube(&mut w, iso(Vec3::new(0.0, 0.1, 0.0)), Velocity { lin: Vec3::new(0.5, 0.0, 0.0), ang: Vec3::ZERO }, 1.0, 0.1, M::Concrete);
    let heavy = cube(&mut w, iso(Vec3::new(0.0, 0.3, 0.0)), Velocity::default(), 5.0, 0.1, M::Concrete);
    for k in 0..(0.5 * hz) as usize {
        w.step(dt);
        for b in [light, heavy] {
            let cs = on_body(&w, b);
            let mut jn = 0.0f32;
            let mut j = Vec3::ZERO;
            // The world sums in contact order, A side then B side per contact
            for c in &w.last_frame_contacts {
                let a = w.colliders[c.a_collider].body == b;
                let bb = w.colliders[c.b_collider].body == b;
                if a || bb {
                    jn += c.normal_impulse();
                    let ji = c.normal * c.normal_impulse() + c.tangent_impulse;
                    if a { j -= ji; } else { j += ji; }
                }
            }
            assert_eq!((w.normal_force(b, dt) * dt).to_bits(), (jn / dt * dt).to_bits(), "F1: step {} normal_force differs from the contacts' sum", k);
            let cf = w.contact_force(b, dt);
            assert!((cf - j / dt).length() <= 1e-6 * (j / dt).length().max(1.0), "F1: step {} contact_force {:?} against {:?}", k, cf, j / dt);
            let _ = cs;
        }
    }
}

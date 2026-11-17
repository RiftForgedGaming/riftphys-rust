//! PARITY_SPEC 3.4c, design r3: sphere- and capsule-triangle contacts A -> B, one-sided by the
//! winding (the default), column on heightfields (solid below, any depth, one triangle per
//! column), and the landing criterion that FIX 1's grounding snap can't satisfy.
use riftphys_collision::environment::Sidedness;
use riftphys_collision::heightfield::Heightfield;
use riftphys_collision::narrowphase::{collide_env, collide_shapes};
use riftphys_core::{Isometry, Quat, Vec3, Velocity};
use riftphys_geom::{MassProps, Shape, Triangle};
use riftphys_materials::materials::{material, MaterialId as M};
use riftphys_world::world::world::TERRAIN_CI;
use riftphys_world::world::World;

const CD: f32 = 0.05;
const R: f32 = 0.1;
const SLOP: f32 = 0.005;

fn iso(pos: Vec3) -> Isometry { Isometry { pos, rot: Quat::IDENTITY } }

/// An upward-wound triangle and a two-triangle quad (a heightfield cell), both in y = 0.
fn tris() -> Vec<(&'static str, Vec<Triangle>)> {
    let (v00, v10, v01, v11) = (Vec3::new(-1.0, 0.0, -1.0), Vec3::new(1.0, 0.0, -1.0), Vec3::new(-1.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 1.0));
    vec![("triangle", vec![Triangle::new(v00, v01, v10)]),
         ("quad", vec![Triangle::new(v00, v01, v10), Triangle::new(v10, v01, v11)])]
}

/// The depth series over the face interior: centre heights from 1 mm in front to 20 r behind.
#[test]
fn depth_series_one_sided_and_column() {
    let allowed = R + CD;
    for (label, set) in tris() {
        for (y, what) in [(R + 0.001, "1 mm in front"), (-0.5 * R, "r/2 behind"), (-R, "r behind"), (-2.0 * R, "2r behind"), (-20.0 * R, "20r behind")] {
            let at = Vec3::new(-0.4, y, -0.4); // over the first triangle's interior
            for sided in [Sidedness::OneSided, Sidedness::Column] {
                let hits: Vec<_> = set.iter().filter_map(|t| collide_env(&Shape::Sphere { r: R }, &iso(at), &Shape::Triangle(*t), &Isometry::IDENTITY, sided, CD)).collect();
                // Expected: in front, the closest point (the face, here); behind, OneSided while
                // the sphere straddles the face (-s < r, r4) and Column at any depth
                let want = y >= 0.0 || sided == Sidedness::Column || -y < R;
                assert_eq!(hits.len(), want as usize, "{} {} {:?}: {} contacts", label, what, sided, hits.len());
                if let Some(m) = hits.first() {
                    assert!((m.normal - Vec3::new(0.0, -1.0, 0.0)).length() < 1e-5, "{} {} {:?}: normal {:?} (A -> B is down)", label, what, sided, m.normal);
                    let pen = if y >= 0.0 { allowed - y } else { allowed - y };
                    assert!((m.points[0].penetration - pen).abs() < 1e-5, "{} {} {:?}: penetration {} want {}", label, what, sided, m.points[0].penetration, pen);
                }
            }
            // Both argument orders through collide_shapes (one-sided): swapped gives +n
            if y >= 0.0 || -y < R {
                let a = collide_shapes(&Shape::Sphere { r: R }, &iso(at), &Shape::Triangle(set[0]), &Isometry::IDENTITY, CD).expect("contact");
                let b = collide_shapes(&Shape::Triangle(set[0]), &Isometry::IDENTITY, &Shape::Sphere { r: R }, &iso(at), CD).expect("contact");
                assert!(a.normal.y < -0.99999 && b.normal.y > 0.99999, "{} {}: orders give {:?} / {:?}", label, what, a.normal, b.normal);
            }
        }
    }
    // A capsule (axis vertical), its lowest sample at the same depths
    let set = &tris()[1].1;
    for y in [R + 0.001, -0.5 * R, -R] {
        let at = Vec3::new(-0.4, y + 0.2, -0.4);
        let m = set.iter().filter_map(|t| collide_env(&Shape::Capsule { r: R, hh: 0.2 }, &iso(at), &Shape::Triangle(*t), &Isometry::IDENTITY, Sidedness::Column, CD)).next().expect("capsule contact");
        assert!(m.normal.y < -0.99999, "capsule at {}: normal {:?}", y, m.normal);
        assert!((m.points[0].penetration - (R + CD - y)).abs() < 1e-5, "capsule at {}: penetration {}", y, m.points[0].penetration);
    }
    // The edge region: a centre in front, beyond the triangle's hypotenuse, takes the closest
    // point on that edge (A -> B: from the centre toward the edge)
    let t = tris()[0].1[0];
    let at = Vec3::new(0.05, 0.05, 0.05);
    let m = collide_env(&Shape::Sphere { r: R }, &iso(at), &Shape::Triangle(t), &Isometry::IDENTITY, Sidedness::OneSided, CD).expect("edge contact");
    let edge_pt = Vec3::new(0.0, 0.0, 0.0);
    let want = (edge_pt - at).normalize();
    assert!((m.normal - want).length() < 1e-5, "edge: normal {:?} want {:?}", m.normal, want);
    println!("3.4c depth series: one-sided, column, both orders, capsule and the edge case as stated");
}

/// Exactly one triangle claims each column on a heightfield, edges and vertices included.
#[test]
fn one_triangle_per_column() {
    let hf = Heightfield::new(4, 4, 1.0, 1.0, M::Concrete, (0..16).map(|i| ((i * 7) % 5) as f32 * 0.1).collect());
    use riftphys_collision::environment::SpatialEnvironment;
    let mut buf = Vec::new();
    hf.query_aabb(&riftphys_geom::Aabb::new(Vec3::splat(-1.0), Vec3::new(4.0, 2.0, 4.0)), &mut buf);
    let mut worst = (0, 0);
    // Interior points of the 3 x 3 cells, the shared edges and vertices at 1 and 2 m included
    for ix in 1..30 {
        for iz in 1..30 {
            let p = Vec3::new(ix as f32 / 10.0, -5.0, iz as f32 / 10.0);
            let n = buf.iter().filter(|e| collide_env(&Shape::Sphere { r: R }, &iso(p), &e.shape, &e.transform, Sidedness::Column, CD).is_some()).count();
            worst = worst.max((n, ix * 100 + iz));
            assert_eq!(n, 1, "column at ({:.1}, {:.1}) claimed by {} triangles", p.x, p.z, n);
        }
    }
    // Every cell's triangles wind up
    for e in &buf {
        if let Shape::Triangle(t) = e.shape { assert!((t.b - t.a).cross(t.c - t.a).y > 0.0, "a heightfield triangle winds down"); }
    }
    println!("3.4c columns: 841 points over 9 cells, shared edges and vertices included, each claimed once");
}

/// Landing (design r3 F): a sphere and a capsule dropped 0.5 m onto a flat heightfield rest at
/// r +- the slop, and their terrain contacts carry m g within 1% (W1's reading on terrain).
fn landing(shape: Shape, rest_y: f32, hz: f32, v0: f32) -> (f32, f32, f32, usize) {
    let mut w = World::with_capacity(4, 4);
    w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    w.add_environment(Box::new(Heightfield::new(5, 5, 1.0, 1.0, M::Concrete, vec![0.0; 25])));
    let mp = MassProps::from_sphere_density(0.1, 1000.0);
    let m = 1.0 / mp.inv_mass;
    let b = w.add_body(iso(Vec3::new(2.3, rest_y + 0.5, 2.3)), Velocity { lin: Vec3::new(0.0, -v0, 0.0), ang: Vec3::ZERO }, mp, true);
    w.add_collider(b, shape, material(M::Steel));
    w.set_body_sleep_allowed(b, false);
    let dt = 1.0 / hz;
    // Amendment (2026-11-16): the rest is read at 6 s, after the slowest case's analytic settle
    // (about 4.02 s for 20 m/s) + 1 s; r3 read at 3 s (0.6376 against the analytic 0.6378)
    let mut low = f32::MAX;
    for _ in 0..(6.0 * hz) as usize { w.step(dt); low = low.min(w.get_body_pose(b).pos.y); }
    println!("  (lowest centre over the 6 s: {:.4})", low);
    let (mut jn, mut snaps) = (0.0f64, 0usize);
    let n = 60;
    for _ in 0..n {
        w.step(dt);
        jn += w.last_frame_contacts.iter().filter(|c| c.b_collider == TERRAIN_CI).map(|c| c.normal_impulse() as f64).sum::<f64>();
        if w.grounding_snapped(b) { snaps += 1; }
    }
    let force = (jn / n as f64 / dt as f64) as f32;
    (w.get_body_pose(b).pos.y, force, m * 9.81, snaps)
}

/// Gates (FIX 1 item, registered 2026-11-17 before the (i') build): every case rests in the band
/// and its terrain contacts carry m g within 1%, both rates and every speed; and at 120 Hz FIX 1
/// doesn't fire in the force window. Every case is reported before any failure.
#[test]
fn landing_rests_on_the_contact() {
    let mut fails = Vec::new();
    for (label, shape, rest) in [("sphere", Shape::Sphere { r: R }, R), ("capsule", Shape::Capsule { r: R, hh: 0.2 }, 0.3f32)] {
        for (hz, v0) in [(60.0f32, 0.0f32), (60.0, 10.0), (120.0, 10.0), (60.0, 20.0), (120.0, 20.0)] {
            let (y, f, mg, snaps) = landing(shape, rest, hz, v0);
            println!("3.4c landing, {} at {} Hz from {} m/s: centre {:.4} (rest {:.3} +- {}), terrain force {:.3} N against m g {:.3} N ({:+.3}%), FIX 1 window firings {}",
                     label, hz, v0, y, rest, SLOP, f, mg, (f / mg - 1.0) * 100.0, snaps);
            if (y - rest).abs() > SLOP { fails.push(format!("{} at {} Hz from {} m/s: centre {:.4}, rest {:.3}", label, hz, v0, y, rest)); }
            if (f - mg).abs() > 0.01 * mg { fails.push(format!("{} at {} Hz from {} m/s: terrain force {:.3} N against {:.3}", label, hz, v0, f, mg)); }
            if hz == 120.0 && snaps > 0 { fails.push(format!("{} at {} Hz from {} m/s: FIX 1 fired {} times in the force window", label, hz, v0, snaps)); }
        }
    }
    assert!(fails.is_empty(), "landing: {}", fails.join("; "));
}

/// A capsule pushed 5 m over a sloped field doesn't sink more than the slop, rotation free.
/// Ignored (the Reviewer, 2026-11-17): a test artifact. The loop zeroes spin and resets the
/// rotation every step, and about 29% of each push-out went into that spin, so it sank 0.0071 m
/// (recorded fail). The gate is `capsule_crosses_a_slope_rotation_locked`, same criterion.
#[test]
#[ignore]
fn capsule_crosses_a_slope() {
    slope_cross(MassProps::from_sphere_density(0.1, 1000.0), "");
}

/// The same with the capsule's rotation locked, gate unchanged (the Reviewer, 2026-11-17). The
/// test zeroes spin and resets the rotation every step, so with rotation free about 29% of each
/// push-out went into spin that was then thrown away. Locked by a very large finite inertia:
/// World::add_body takes an infinite one (non-finite determinant) as "none" and falls back to
/// diag(inv_mass), which would loosen rotation, not lock it.
#[test]
fn capsule_crosses_a_slope_rotation_locked() {
    let mut mp = MassProps::from_sphere_density(0.1, 1000.0);
    mp.inertia = riftphys_core::Mat3::from_diagonal(Vec3::splat(1.0e9));
    assert!(mp.inertia.determinant().is_finite() && mp.inertia.determinant() > 0.0);
    slope_cross(mp, " (rotation locked)");
}

fn slope_cross(mp: MassProps, label: &str) {
    let hz = 60.0f32;
    let mut w = World::with_capacity(4, 4);
    w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    let heights: Vec<f32> = (0..64).map(|i| { let (c, r) = (i % 8, i / 8); 0.15 * c as f32 + 0.05 * ((r * 3 + c) % 4) as f32 }).collect();
    let hf = Heightfield::new(8, 8, 1.0, 1.0, M::Concrete, heights.clone());
    w.add_environment(Box::new(hf));
    let h_at = |x: f32, z: f32| {
        // The surface height under (x, z), from the same two-triangle cells
        let (c, r) = ((x.floor() as usize).min(6), (z.floor() as usize).min(6));
        let (fx, fz) = (x - c as f32, z - r as f32);
        let h = |c: usize, r: usize| heights[r * 8 + c];
        if fx + fz <= 1.0 { h(c, r) + (h(c + 1, r) - h(c, r)) * fx + (h(c, r + 1) - h(c, r)) * fz }
        else { h(c + 1, r + 1) + (h(c, r + 1) - h(c + 1, r + 1)) * (1.0 - fx) + (h(c + 1, r) - h(c + 1, r + 1)) * (1.0 - fz) }
    };
    let b = w.add_body(iso(Vec3::new(1.0, h_at(1.0, 3.5) + 0.45, 3.5)), Velocity::default(), mp, true);
    w.add_collider(b, Shape::Capsule { r: R, hh: 0.2 }, material(M::Steel));
    w.set_body_sleep_allowed(b, false);
    let mut worst = 0.0f32;
    for k in 0..(5.0 * hz) as usize {
        let mut v = w.get_body_vel(b);
        v.lin.x = 1.0;
        v.lin.z = 0.0;
        v.ang = Vec3::ZERO;
        w.set_body_vel(b, v);
        w.set_body_pose(b, Isometry { pos: w.get_body_pose(b).pos, rot: Quat::IDENTITY });
        w.step(1.0 / hz);
        let p = w.get_body_pose(b).pos;
        if k > 30 && p.x < 6.5 {
            let sink = (h_at(p.x, p.z) + 0.3) - p.y;
            worst = worst.max(sink);
        }
    }
    println!("3.4c slope{}: capsule crossed to x {:.2}; worst sink below the surface + 0.3 m: {:.4} m", label, w.get_body_pose(b).pos.x, worst);
    assert!(worst <= SLOP + 0.001, "the capsule{} sank {:.4} m into the slope", label, worst);
}

/// One big upward triangle under (0, 0): a OneSided environment (the trait default).
struct OneTri(Triangle);
impl riftphys_collision::environment::SpatialEnvironment for OneTri {
    fn query_aabb(&self, _aabb: &riftphys_geom::Aabb, out: &mut Vec<riftphys_collision::environment::EnvCollider>) {
        out.push(riftphys_collision::environment::EnvCollider { shape: Shape::Triangle(self.0), transform: Isometry::IDENTITY, material: M::Steel, user_data: 0 });
    }
}

/// r4, pre-registered: a plate of thickness `t` (near face y = 0 up, far face y = -t down), a
/// sphere of radius `r` with its centre `d` below the near face. Returns the near and far faces'
/// penetrations (true depth, contact_dist taken off), if they report.
fn plate(t: f32, r: f32, d: f32) -> (Option<f32>, Option<f32>) {
    let (a, b, c) = (Vec3::new(-1.0, 0.0, -1.0), Vec3::new(-1.0, 0.0, 1.0), Vec3::new(1.0, 0.0, -1.0));
    let near = Triangle::new(a, b, c);
    let far = Triangle::new(a - Vec3::Y * t, c - Vec3::Y * t, b - Vec3::Y * t);
    let at = iso(Vec3::new(-0.3, -d, -0.3));
    let pen = |tri: Triangle| collide_env(&Shape::Sphere { r }, &at, &Shape::Triangle(tri), &Isometry::IDENTITY, Sidedness::OneSided, CD).map(|m| m.points[0].penetration - CD);
    (pen(near), pen(far))
}

#[test]
fn r4_thin_plates() {
    // A 10 mm plate, r 8 mm: only the near face reports
    for d_mm in [-1.0f32, 0.0, 1.0, 1.9] {
        let (n, f) = plate(0.010, 0.008, d_mm * 1e-3);
        println!("r4 10 mm plate, r 8 mm, d {:+.1} mm: near {:?}, far {:?}", d_mm, n, f);
        assert!(n.is_some() && f.is_none(), "10 mm plate at d {} mm: near {:?} far {:?}", d_mm, n, f);
    }
    // A plate 2r thick: for d in [0, T/2) the far face never out-depths the near face
    let (r, t) = (0.008f32, 0.016f32);
    for k in 0..80 {
        let d = k as f32 * 0.0001;
        let (n, f) = plate(t, r, d);
        if let Some(f) = f { assert!(f <= n.unwrap_or(0.0), "2r plate at d {:.4}: far {:.5} out-depths near {:?}", d, f, n); }
    }
    println!("r4 2r plate: the far face never out-depths the near face for d in [0, T/2)");
}

/// r4, pre-registered: r1's intent kept: a sphere whose centre is behind a single face by less
/// than r is pushed out to the front.
#[test]
fn r4_behind_a_single_face_is_pushed_out() {
    let mut w = World::with_capacity(4, 4);
    w.set_gravity(Vec3::ZERO);
    w.add_environment(Box::new(OneTri(Triangle::new(Vec3::new(-5.0, 0.0, -5.0), Vec3::new(-5.0, 0.0, 5.0), Vec3::new(5.0, 0.0, -5.0)))));
    let b = w.add_body(iso(Vec3::new(-1.0, -0.5 * R, -1.0)), Velocity::default(), MassProps::from_sphere_density(R, 1000.0), true);
    w.add_collider(b, Shape::Sphere { r: R }, material(M::Steel));
    w.set_body_sleep_allowed(b, false);
    for _ in 0..60 { w.step(1.0 / 60.0); }
    let y = w.get_body_pose(b).pos.y;
    println!("r4 push-out: centre from {:.3} to {:.4} after 1 s (in front once above 0)", -0.5 * R, y);
    assert!(y > 0.0, "the sphere wasn't pushed out to the front: centre at {:.4}", y);
}

/// The slope diagnostics the Reviewer asked for (report-only, run with --ignored --nocapture):
/// the capsule and a sphere crossing the same field at 60, 120 and 240 Hz, with the worst step's
/// x, z, cell, triangle and contact normals.
#[test]
#[ignore]
fn slope_sink_diagnostics() {
    let heights: Vec<f32> = (0..64).map(|i| { let (c, r) = (i % 8, i / 8); 0.15 * c as f32 + 0.05 * ((r * 3 + c) % 4) as f32 }).collect();
    let h = |c: usize, r: usize| heights[r * 8 + c];
    let h_at = |x: f32, z: f32| {
        let (c, r) = ((x.floor() as usize).min(6), (z.floor() as usize).min(6));
        let (fx, fz) = (x - c as f32, z - r as f32);
        if fx + fz <= 1.0 { h(c, r) + (h(c + 1, r) - h(c, r)) * fx + (h(c, r + 1) - h(c, r)) * fz }
        else { h(c + 1, r + 1) + (h(c, r + 1) - h(c + 1, r + 1)) * (1.0 - fx) + (h(c + 1, r) - h(c + 1, r + 1)) * (1.0 - fz) }
    };
    for (label, shape, half) in [("capsule", Shape::Capsule { r: R, hh: 0.2 }, 0.3f32), ("sphere", Shape::Sphere { r: R }, R)] {
        for hz in [60.0f32, 120.0, 240.0] {
            let mut w = World::with_capacity(4, 4);
            w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
            w.add_environment(Box::new(Heightfield::new(8, 8, 1.0, 1.0, M::Concrete, heights.clone())));
            let b = w.add_body(iso(Vec3::new(1.0, h_at(1.0, 3.5) + half + 0.15, 3.5)), Velocity::default(), MassProps::from_sphere_density(0.1, 1000.0), true);
            w.add_collider(b, shape, material(M::Steel));
            w.set_body_sleep_allowed(b, false);
            let mut worst = (f32::MIN, Vec3::ZERO, Vec::new());
            let (mut snaps, mut measured, mut worst_snapped) = (0usize, 0usize, false);
            for k in 0..(5.0 * hz) as usize {
                let mut v = w.get_body_vel(b);
                v.lin.x = 1.0; v.lin.z = 0.0; v.ang = Vec3::ZERO;
                w.set_body_vel(b, v);
                w.set_body_pose(b, Isometry { pos: w.get_body_pose(b).pos, rot: Quat::IDENTITY });
                w.step(1.0 / hz);
                let p = w.get_body_pose(b).pos;
                let snapped = w.grounding_snapped(b);
                if k as f32 > 0.5 * hz && p.x < 6.5 {
                    if snapped { snaps += 1; }
                    measured += 1;
                    let sink = (h_at(p.x, p.z) + half) - p.y;
                    if sink > worst.0 {
                        let ns: Vec<(Vec3, f32, f32)> = w.last_frame_contacts.iter().filter(|c| c.b_collider == TERRAIN_CI).map(|c| (c.normal, c.depth - 0.05, c.normal_impulse())).collect();
                        worst = (sink, p, ns);
                        worst_snapped = snapped;
                    }
                }
            }
            let (s, p, ns) = worst;
            let (c, r) = ((p.x.floor() as usize).min(6), (p.z.floor() as usize).min(6));
            let tri = if (p.x - c as f32) + (p.z - r as f32) <= 1.0 { 1 } else { 2 };
            println!("slope {} at {:3} Hz: worst sink {:.4} m at x {:.3} z {:.3} (cell {},{} triangle {}; local heights {:.2} {:.2} / {:.2} {:.2})",
                     label, hz, s, p.x, p.z, c, r, tri, h(c, r), h(c + 1, r), h(c, r + 1), h(c + 1, r + 1));
            println!("    FIX 1 fired on {} of {} measured steps; at the worst step: {}", snaps, measured, if worst_snapped { "fired" } else { "not fired" });
            for (n, pen, jn) in ns { println!("    contact normal ({:+.3}, {:+.3}, {:+.3}), penetration {:+.4} m, impulse {:.4}", n.x, n.y, n.z, pen, jn); }
        }
    }
}

/// FIX 1 diagnostics (the Reviewer, 2026-11-17; report-only, run with --ignored --nocapture):
/// the landing cases at 120 Hz, with how often the terrain grounding snap fires in the force
/// window and what the contacts carried at each firing. The snap supplies exactly m |vy| at a
/// firing (the downward velocity it zeroes); if that sum accounts for the force deficit, the snap
/// is confirmed. Firings x m g dt, which over-counts partly loaded steps, is printed beside it.
/// The position revert costs no momentum, so firings that reverted a nonzero dy are counted too:
/// a hover held by position alone shows there.
#[test]
#[ignore]
fn fix1_landing_diagnostics() {
    for (label, shape, rest) in [("sphere", Shape::Sphere { r: R }, R), ("capsule", Shape::Capsule { r: R, hh: 0.2 }, 0.3f32)] {
        for (hz, v0) in [(120.0f32, 10.0f32), (120.0, 20.0), (60.0, 10.0), (60.0, 20.0)] {
            let mut w = World::with_capacity(4, 4);
            w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
            w.add_environment(Box::new(Heightfield::new(5, 5, 1.0, 1.0, M::Concrete, vec![0.0; 25])));
            let mp = MassProps::from_sphere_density(0.1, 1000.0);
            let m = 1.0 / mp.inv_mass;
            let b = w.add_body(iso(Vec3::new(2.3, rest + 0.5, 2.3)), Velocity { lin: Vec3::new(0.0, -v0, 0.0), ang: Vec3::ZERO }, mp, true);
            w.add_collider(b, shape, material(M::Steel));
            w.set_body_sleep_allowed(b, false);
            let dt = 1.0 / hz;
            let (mut settle_snaps, mut first) = (0usize, None);
            for k in 0..(6.0 * hz) as usize {
                w.step(dt);
                if w.grounding_snapped(b) { settle_snaps += 1; first.get_or_insert(k as f32 * dt); }
            }
            let n = 60;
            let (mut jn, mut fired, mut snap_j) = (0.0f64, 0usize, 0.0f64);
            let (mut moved, mut dy_sum) = (0usize, 0.0f64);
            let mut log = Vec::new();
            for k in 0..n {
                w.step(dt);
                let terrain: Vec<_> = w.last_frame_contacts.iter().filter(|c| c.b_collider == TERRAIN_CI).collect();
                jn += terrain.iter().map(|c| c.normal_impulse() as f64).sum::<f64>();
                if let Some(vy) = w.grounding_snap_vy(b) {
                    fired += 1;
                    snap_j += m as f64 * vy.abs() as f64;
                    let dy = w.grounding_snap_dy(b).unwrap_or(0.0);
                    if dy != 0.0 { moved += 1; dy_sum += dy.abs() as f64; }
                    if log.len() < 6 {
                        for c in &terrain {
                            log.push(format!("    step {:2}: zeroed vy {:+.5} m/s, reverted dy {:+.6} m, impulse {:.5}, shock {:.5}, gap {:+.5} m, centre {:.5}", k, vy, w.grounding_snap_dy(b).unwrap_or(0.0), c.impulse, c.shock_impulse, -(c.depth - 0.05), w.get_body_pose(b).pos.y));
                        }
                        if terrain.is_empty() { log.push(format!("    step {:2}: zeroed vy {:+.5} m/s, no terrain contact", k, vy)); }
                    }
                }
            }
            let want = m as f64 * 9.81 * dt as f64 * n as f64;
            let deficit = want - jn;
            let by_snaps = fired as f64 * m as f64 * 9.81 * dt as f64;
            let pct = |x: f64| if deficit.abs() > 1e-9 { x / deficit * 100.0 } else { f64::NAN };
            println!("FIX 1, {} at {} Hz from {} m/s: settle firings {} (first at {}), window firings {} of {}; contact impulse {:.5} of m g dt n {:.5}, deficit {:.5}; snap impulse sum m |vy| {:.5} ({:.1}% of the deficit, exact); firings x m g dt {:.5} ({:.1}%, upper estimate)",
                     label, hz, v0, settle_snaps, first.map_or("never".to_string(), |t| format!("{:.3} s", t)), fired, n, jn, want, deficit, snap_j, pct(snap_j), by_snaps, pct(by_snaps));
            println!("    window firings that reverted a nonzero dy: {} of {} (sum |dy| {:.6} m)", moved, fired, dy_sum);
            for l in log { println!("{}", l); }
        }
    }
}

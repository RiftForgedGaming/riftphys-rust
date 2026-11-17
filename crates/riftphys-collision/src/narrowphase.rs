// File: crates/riftphys-collision/src/narrowphase.rs

use riftphys_core::det::sort_key6;
use riftphys_core::types::{Isometry, Vec3};
use riftphys_geom::{Shape, Triangle};
use crate::environment::Sidedness;

#[derive(Copy, Clone, Debug, Default)]
pub struct ContactPoint {
    pub position:    Vec3,
    pub normal:      Vec3, // points from A → B
    pub penetration: f32,  // includes contact slop
}

/// Zero-allocation manifold. Max 4 points (sufficient for Box-Box).
#[derive(Clone, Debug, Default)]
pub struct ContactManifold {
    pub normal: Vec3,           // shared normal for manifold
    pub points: [ContactPoint; 4],
    pub len: usize,
}

impl ContactManifold {
    #[inline]
    pub fn push(&mut self, pt: ContactPoint) {
        if self.len < 4 {
            self.points[self.len] = pt;
            self.len += 1;
        }
    }
}

// Contact geometry is not rounded (PRECISION_SPEC P1); these guard against non-finite values,
// which become 0 (or the fallback normal).
#[inline]
fn fin(x: f32) -> f32 {
    if x.is_finite() { x } else { 0.0 }
}

#[inline]
fn fin_v(v: Vec3) -> Vec3 {
    Vec3::new(fin(v.x), fin(v.y), fin(v.z))
}

#[inline]
fn norm_or(v: Vec3, fallback: Vec3) -> Vec3 {
    let v = fin_v(v);
    let len2 = v.length_squared();

    if len2 > 1.0e-12 {
        v * (1.0 / len2.sqrt())
    } else {
        fallback
    }
}

#[inline]
fn finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

#[inline]
pub fn flip_manifold(mut m: ContactManifold) -> ContactManifold {
    m.normal = -m.normal;
    for i in 0..m.len {
        m.points[i].normal = m.normal;
    }
    m
}

/// Canonical public entry for dynamic collider pairs.
/// - `normal` points from A → B.
/// - `contact_dist` is a slop / speculative distance (meters).
pub fn collide_shapes(
    shape_a: &Shape,
    xf_a: &Isometry,
    shape_b: &Shape,
    xf_b: &Isometry,
    contact_dist: f32,
) -> Option<ContactManifold> {
    use Shape::*;

    if !finite_vec3(xf_a.pos) || !finite_vec3(xf_b.pos) {
        return None;
    }

    let contact_dist = fin(contact_dist.max(0.0));

    match (shape_a, shape_b) {
        (Sphere { r: ra }, Sphere { r: rb }) => {
            collide_sphere_sphere(xf_a.pos, *ra, xf_b.pos, *rb, contact_dist)
        }
        (Capsule { r: ra, hh: ha }, Sphere { r: rb }) => {
            collide_capsule_sphere(xf_a, *ra, *ha, xf_b.pos, *rb, contact_dist)
        }
        (Sphere { r: ra }, Capsule { r: rb, hh: hb }) => {
            collide_capsule_sphere(xf_b, *rb, *hb, xf_a.pos, *ra, contact_dist)
                .map(flip_manifold)
        }
        (Capsule { r: ra, hh: ha }, Capsule { r: rb, hh: hb }) => {
            collide_capsule_capsule(xf_a, *ra, *ha, xf_b, *rb, *hb, contact_dist)
        }
        (Box { hx, hy, hz }, Sphere { r }) => {
            collide_box_sphere(xf_a, Vec3::new(*hx, *hy, *hz), xf_b.pos, *r, contact_dist)
        }
        (Sphere { r }, Box { hx, hy, hz }) => {
            collide_box_sphere(xf_b, Vec3::new(*hx, *hy, *hz), xf_a.pos, *r, contact_dist)
                .map(flip_manifold)
        }
        (Box { hx, hy, hz }, Capsule { r, hh }) => {
            collide_box_capsule(xf_a, Vec3::new(*hx, *hy, *hz), xf_b, *r, *hh, contact_dist)
        }
        (Capsule { r, hh }, Box { hx, hy, hz }) => {
            collide_box_capsule(xf_b, Vec3::new(*hx, *hy, *hz), xf_a, *r, *hh, contact_dist)
                .map(flip_manifold)
        }
        (Box { hx: ax, hy: ay, hz: az }, Box { hx: bx, hy: by, hz: bz }) => {
            collide_box_box(xf_a, Vec3::new(*ax, *ay, *az), xf_b, Vec3::new(*bx, *by, *bz), contact_dist)
        }

        // --- NEW: TRIANGLE MATH HANDLERS ---
        (Sphere { r }, Triangle(tri)) => {
            collide_sphere_triangle(xf_a.pos, *r, tri, xf_b, contact_dist, Sidedness::OneSided)
        }
        (Triangle(tri), Sphere { r }) => {
            collide_sphere_triangle(xf_b.pos, *r, tri, xf_a, contact_dist, Sidedness::OneSided)
                .map(flip_manifold)
        }
        (Capsule { r, hh }, Triangle(tri)) => {
            collide_capsule_triangle(xf_a, *r, *hh, tri, xf_b, contact_dist, Sidedness::OneSided)
        }
        (Triangle(tri), Capsule { r, hh }) => {
            collide_capsule_triangle(xf_b, *r, *hh, tri, xf_a, contact_dist, Sidedness::OneSided)
                .map(flip_manifold)
        }
        // --- ROBUST BOX-TRIANGLE ROUTING ---
        (Shape::Box { .. }, Shape::Triangle(tri)) => {
            // Re-extract extents safely
            if let Shape::Box { hx, hy, hz } = shape_a {
                collide_box_triangle(xf_a, Vec3::new(*hx, *hy, *hz), tri, xf_b, contact_dist)
            } else {
                None
            }
        }
        (Shape::Triangle(tri), Shape::Box { .. }) => {
            if let Shape::Box { hx, hy, hz } = shape_b {
                collide_box_triangle(xf_b, Vec3::new(*hx, *hy, *hz), tri, xf_a, contact_dist)
                    .map(flip_manifold)
            } else {
                None
            }
        }

        // --- CATCH-ALL DEBUGGER ---
        (a, b) => {
            // This will tell us EXACTLY what the two shapes are that failed
            // println!("Narrowphase Dispatch Miss: {:?} vs {:?}", a, b);
            None
        }
        _ => None,
    }
}

/* ───────────────────────── Box / Box ───────────────────────── */

/// Box vs box: separating-axis test over the 15 candidate axes (3 face normals of each box and
/// the 9 edge-edge cross products). On a face axis, the other box's most anti-parallel face is
/// clipped against the reference face's side planes (Sutherland-Hodgman) and the clipped points
/// within the contact distance are kept, 4 of them spanning the patch (`reduce_to_4`). Face
/// axes win ties (within 5%) over edge axes so resting contacts stay stable; an edge axis gives
/// one point between the two supports. Normal points A -> B; `penetration` includes
/// `contact_dist`, as for the other pairs. (AT_REST_SPEC R3: the corner-inside test this replaces
/// missed patches where neither box has a corner inside the other, e.g. a box over a ledge.)
fn collide_box_box(xa: &Isometry, ea: Vec3, xb: &Isometry, eb: Vec3, contact_dist: f32) -> Option<ContactManifold> {
    let a_axes = [xa.rot * Vec3::X, xa.rot * Vec3::Y, xa.rot * Vec3::Z];
    let b_axes = [xb.rot * Vec3::X, xb.rot * Vec3::Y, xb.rot * Vec3::Z];
    let (ea_a, eb_a) = (ea.to_array(), eb.to_array());
    let t = xb.pos - xa.pos;

    let radius = |axes: &[Vec3; 3], e: &[f32; 3], l: Vec3| -> f32 {
        e[0] * axes[0].dot(l).abs() + e[1] * axes[1].dot(l).abs() + e[2] * axes[2].dot(l).abs()
    };

    // (overlap, axis, which: 0..3 A's faces, 3..6 B's faces, 6 an edge pair)
    let mut best: Option<(f32, Vec3, usize)> = None;
    let mut consider = |l: Vec3, which: usize| -> bool {
        let len2 = l.length_squared();
        if len2 < 1.0e-10 { return true; } // parallel edges: no information
        let l = l / len2.sqrt();
        let overlap = radius(&a_axes, &ea_a, l) + radius(&b_axes, &eb_a, l) - t.dot(l).abs();
        if overlap < -contact_dist { return false; } // separated
        let is_face = which < 6;
        let better = match best {
            None => true,
            Some((o, _, w)) => {
                let face = w < 6;
                if is_face && face && (which >= 3) != (w >= 3) {
                    // A's face against B's: B takes the reference only when clearly shallower
                    // (as Box2D, 2% and 1 mm). Parallel faces tie exactly (a yawed box on
                    // another), and a choice flipping on ulp noise keeps a different 4 of the
                    // clipped points each step, so the warm start never matches.
                    overlap < o - (0.02 * o.abs() + 1.0e-3)
                } else if is_face == face { overlap < o } else if is_face { overlap < o * 1.05 + 1.0e-4 } else { overlap < o * 0.95 - 1.0e-4 }
            }
        };
        if better { best = Some((overlap, l, which)); }
        true
    };
    for (k, ax) in a_axes.iter().chain(b_axes.iter()).enumerate() {
        if !consider(*ax, k) { return None; }
    }
    for aa in a_axes.iter() {
        for bb in b_axes.iter() {
            if !consider(aa.cross(*bb), 6) { return None; }
        }
    }
    let (overlap, axis, which) = best?;
    let n = if t.dot(axis) < 0.0 { -axis } else { axis };
    let normal = norm_or(n, Vec3::Y);

    let mut manifold = ContactManifold { normal, ..Default::default() };
    let edge_point = |manifold: &mut ContactManifold| {
        let sa = xa.pos + normal * radius(&a_axes, &ea_a, normal);
        let sb = xb.pos - normal * radius(&b_axes, &eb_a, normal);
        manifold.push(ContactPoint { position: fin_v((sa + sb) * 0.5), normal, penetration: fin(overlap + contact_dist) });
    };
    if which == 6 {
        edge_point(&mut manifold);
        return Some(manifold);
    }

    // Reference box and its outward face normal toward the other box; the incident box
    let (rx, re, raxes, ix, ie, iaxes, k, nr) = if which < 3 {
        (xa, ea_a, a_axes, xb, eb_a, b_axes, which, normal)
    } else {
        (xb, eb_a, b_axes, xa, ea_a, a_axes, which - 3, -normal)
    };
    let mut cands: Vec<(f32, Vec3)> = Vec::with_capacity(8);
    if let Some(poly) = clip_incident_face(&rx.pos, &re, &raxes, k, nr, &ix.pos, &ie, &iaxes) {
        let plane = rx.pos.dot(nr) + re[k];
        for p in poly {
            let depth = plane - p.dot(nr);
            if depth > -contact_dist {
                cands.push((depth, p + nr * (0.5 * depth)));
            }
        }
    }
    if cands.is_empty() {
        edge_point(&mut manifold);
        return Some(manifold);
    }
    for k in reduce_to_4(&cands, normal) {
        let (depth, pos) = cands[k];
        manifold.push(ContactPoint { position: fin_v(pos), normal, penetration: fin(depth + contact_dist) });
    }
    Some(manifold)
}

/// The incident box's face most anti-parallel to `nr` (the reference face's outward normal),
/// clipped against the reference face's four side planes. `k` is the reference face's axis.
#[allow(clippy::too_many_arguments)]
fn clip_incident_face(rc: &Vec3, re: &[f32; 3], raxes: &[Vec3; 3], k: usize, nr: Vec3,
                      ic: &Vec3, ie: &[f32; 3], iaxes: &[Vec3; 3]) -> Option<Vec<Vec3>> {
    // Incident face: the axis most aligned with nr, on the side facing against it; lowest index
    // wins ties
    let mut f = 0usize;
    let mut fd = f32::NEG_INFINITY;
    for i in 0..3 {
        let d = iaxes[i].dot(nr).abs();
        if d > fd { fd = d; f = i; }
    }
    let s = if iaxes[f].dot(nr) > 0.0 { -1.0 } else { 1.0 };
    let (u, v) = ((f + 1) % 3, (f + 2) % 3);
    let c = *ic + iaxes[f] * (s * ie[f]);
    let (du, dv) = (iaxes[u] * ie[u], iaxes[v] * ie[v]);
    let mut poly = vec![c + du + dv, c - du + dv, c - du - dv, c + du - dv];
    // Side planes of the reference face: |(p - rc) . axis_j| <= e_j for the two axes j != k
    for j in [(k + 1) % 3, (k + 2) % 3] {
        let a = raxes[j];
        let mid = rc.dot(a);
        poly = clip_poly(&poly, a, mid + re[j]);
        if poly.is_empty() { return None; }
        poly = clip_poly(&poly, -a, -(mid - re[j]));
        if poly.is_empty() { return None; }
    }
    Some(poly)
}

/// Sutherland-Hodgman: keeps the part of `poly` with p . n <= d.
fn clip_poly(poly: &[Vec3], n: Vec3, d: f32) -> Vec<Vec3> {
    let mut out = Vec::with_capacity(poly.len() + 2);
    for i in 0..poly.len() {
        let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
        let (dp, dq) = (p.dot(n) - d, q.dot(n) - d);
        if dp <= 0.0 { out.push(p); }
        if (dp <= 0.0) != (dq <= 0.0) {
            let t = dp / (dp - dq);
            out.push(p + (q - p) * t);
        }
    }
    out
}

/// Up to 4 of the candidate (depth, point) pairs that span the contact patch: the deepest, the
/// one farthest from it, the one farthest from the line through those two, and the one farthest
/// on the other side of that line. Keeping the 4 deepest instead put every point of a box lying
/// flat on one edge (its 8 corner candidates tie on depth), which tipped stacks over.
/// Comparisons use 1e-6 keys (`sort_key6`) with the lowest index winning ties, so ulp noise
/// doesn't change the choice from step to step. Distances and areas are compared in m^2, so a
/// patch under about 1 mm across ties at key 0 and keeps only 1 or 2 points.
/// Box-box and box-triangle pass it their clipped face points; the world runs it on each
/// collider's terrain contacts too (AT_REST_SPEC R3).
pub fn reduce_to_4(cands: &[(f32, Vec3)], n: Vec3) -> Vec<usize> {
    if cands.len() <= 4 { return (0..cands.len()).collect(); }
    let argmax = |f: &dyn Fn(usize) -> f32| -> (usize, f32) {
        let mut best = (0usize, f32::NEG_INFINITY, i64::MIN);
        for i in 0..cands.len() {
            let v = f(i);
            let k = sort_key6(v);
            if k > best.2 { best = (i, v, k); }
        }
        (best.0, best.1)
    };
    let (i0, _) = argmax(&|i| cands[i].0);
    let p0 = cands[i0].1;
    let mut out = vec![i0];
    let (i1, d1) = argmax(&|i| (cands[i].1 - p0).length_squared());
    if !(d1 > 1.0e-12) { return out; }
    out.push(i1);
    let e = cands[i1].1 - p0;
    let side = |i: usize| (cands[i].1 - p0).cross(e).dot(n);
    let (i2, a2) = argmax(&|i| side(i).abs());
    if !(a2 > 1.0e-12) { return out; }
    out.push(i2);
    let s2 = side(i2).signum();
    let (i3, a3) = argmax(&|i| -side(i) * s2);
    if a3 > 1.0e-12 { out.push(i3); }
    out
}

/* ───────────────────────── Box / Triangle ───────────────────────── */

/// Box vs one-sided triangle (terrain): the triangle is the reference face, with its own normal.
/// The box's face most anti-parallel to it is clipped against the triangle's three side planes,
/// and the clipped points within `contact_dist` of the triangle's plane are kept, up to 4
/// spanning the patch. A box beside the triangle, not over or under it, gets nothing from it; on
/// a heightfield the neighbouring triangle supplies those points. Normal points box -> terrain.
/// (AT_REST_SPEC R3: the closest point on the triangle to the deepest corner, one per triangle,
/// put points outside the box's footprint and threw a box resting on a heightfield.)
fn collide_box_triangle(
    box_xf: &Isometry,
    box_extents: Vec3,
    tri: &Triangle,
    tri_xf: &Isometry,
    contact_dist: f32,
) -> Option<ContactManifold> {
    let ta = tri_xf.pos + tri_xf.rot * tri.a;
    let tb = tri_xf.pos + tri_xf.rot * tri.b;
    let tc = tri_xf.pos + tri_xf.rot * tri.c;
    let raw = (tb - ta).cross(tc - ta);
    if !(raw.length_squared() > 1.0e-12) || !finite_vec3(raw) { return None; }
    let n = raw.normalize();

    let axes = [box_xf.rot * Vec3::X, box_xf.rot * Vec3::Y, box_xf.rot * Vec3::Z];
    let e = box_extents.to_array();
    // The box's lowest point along n must be within contact_dist of the plane
    let r = e[0] * axes[0].dot(n).abs() + e[1] * axes[1].dot(n).abs() + e[2] * axes[2].dot(n).abs();
    let centre = (box_xf.pos - ta).dot(n);
    if centre - r > contact_dist { return None; }

    // Incident face: most anti-parallel to n, lowest index on ties
    let mut f = 0usize;
    let mut fd = f32::NEG_INFINITY;
    for i in 0..3 {
        let d = axes[i].dot(n).abs();
        if d > fd { fd = d; f = i; }
    }
    let sgn = if axes[f].dot(n) > 0.0 { -1.0 } else { 1.0 };
    let (u, v) = ((f + 1) % 3, (f + 2) % 3);
    let c = box_xf.pos + axes[f] * (sgn * e[f]);
    let (du, dv) = (axes[u] * e[u], axes[v] * e[v]);
    let mut poly = vec![c + du + dv, c - du + dv, c - du - dv, c + du - dv];

    // Side planes: through each edge, perpendicular to the triangle, normal pointing out
    for (p, q) in [(ta, tb), (tb, tc), (tc, ta)] {
        let out = (q - p).cross(n);
        if !(out.length_squared() > 1.0e-12) { return None; }
        let out = out.normalize();
        poly = clip_poly(&poly, out, p.dot(out));
        if poly.is_empty() { return None; }
    }

    let mut cands: Vec<(f32, Vec3)> = Vec::with_capacity(8);
    for x in poly {
        let dist = (x - ta).dot(n);
        if dist <= contact_dist {
            // Halfway between the box's point and the plane, as for box-box
            cands.push((-dist, x - n * (0.5 * dist)));
        }
    }
    if cands.is_empty() { return None; }

    let normal = -n; // box -> terrain
    let mut manifold = ContactManifold { normal, ..Default::default() };
    for k in reduce_to_4(&cands, normal) {
        let (depth, pos) = cands[k];
        manifold.push(ContactPoint { position: fin_v(pos), normal, penetration: fin(contact_dist + depth) });
    }
    Some(manifold)
}

/* ───────────────────────── Sphere / Capsule Logic ───────────────────────── */
fn collide_sphere_sphere(
    center_a: Vec3,
    ra: f32,
    center_b: Vec3,
    rb: f32,
    contact_dist: f32,
) -> Option<ContactManifold> {
    let delta = center_b - center_a;
    let dist2 = delta.length_squared();

    let ra = fin(ra.max(0.0));
    let rb = fin(rb.max(0.0));
    let allowed = fin(ra + rb + contact_dist);

    if !dist2.is_finite() || dist2 > allowed * allowed {
        return None;
    }

    let dist = dist2.sqrt();
    let raw_n = if dist > 1.0e-6 { delta / dist } else { Vec3::new(1.0, 0.0, 0.0) };
    let normal = norm_or(raw_n, Vec3::new(1.0, 0.0, 0.0));

    let penetration = fin((allowed - dist).max(0.0));
    let pa = center_a + normal * ra;
    let pb = center_b - normal * rb;
    let position = fin_v((pa + pb) * 0.5);

    let mut manifold = ContactManifold { normal, ..Default::default() };
    manifold.push(ContactPoint { position, normal, penetration });
    Some(manifold)
}

#[inline]
fn capsule_segment_world(xf: &Isometry, half: f32) -> (Vec3, Vec3) {
    let axis = xf.rot * Vec3::Y;
    let h = half.abs();
    (xf.pos - axis * h, xf.pos + axis * h)
}

#[inline]
fn closest_point_segment(p: Vec3, a: Vec3, b: Vec3) -> (Vec3, f32) {
    let ab = b - a;
    let ab_len2 = ab.length_squared();
    if ab_len2 <= 1.0e-12 {
        return (a, 0.0);
    }
    let t = ((p - a).dot(ab) / ab_len2).clamp(0.0, 1.0);
    (a + ab * t, t)
}

fn closest_points_segment_segment(p0: Vec3, p1: Vec3, q0: Vec3, q1: Vec3) -> (Vec3, Vec3) {
    let u = p1 - p0;
    let v = q1 - q0;
    let w = p0 - q0;
    let a = u.dot(u);
    let b = u.dot(v);
    let c = v.dot(v);
    let d = u.dot(w);
    let e = v.dot(w);
    let d0 = a * c - b * b;

    let mut s_n;
    let mut t_n;
    let mut s_d = d0;
    let mut t_d = d0;

    const EPS: f32 = 1.0e-6;

    if d0 < EPS {
        s_n = 0.0; s_d = 1.0;
        t_n = e;   t_d = c;
    } else {
        s_n = b * e - c * d;
        t_n = a * e - b * d;
        if s_n < 0.0 {
            s_n = 0.0; t_n = e; t_d = c;
        } else if s_n > s_d {
            s_n = s_d; t_n = e + b; t_d = c;
        }
    }

    if t_n < 0.0 {
        t_n = 0.0;
        if -d < 0.0 { s_n = 0.0; }
        else if -d > a { s_n = s_d; }
        else { s_n = -d; s_d = a; }
    } else if t_n > t_d {
        t_n = t_d;
        if (-d + b) < 0.0 { s_n = 0.0; }
        else if (-d + b) > a { s_n = s_d; }
        else { s_n = -d + b; s_d = a; }
    }

    let sc = if s_n.abs() < EPS { 0.0 } else { s_n / s_d };
    let tc = if t_n.abs() < EPS { 0.0 } else { t_n / t_d };

    (p0 + u * sc, q0 + v * tc)
}

fn collide_capsule_sphere(
    cap_xf: &Isometry,
    cap_r: f32,
    cap_half: f32,
    sphere_center: Vec3,
    sphere_r: f32,
    contact_dist: f32,
) -> Option<ContactManifold> {
    let (a, b) = capsule_segment_world(cap_xf, cap_half);
    let (q, _t) = closest_point_segment(sphere_center, a, b);
    collide_sphere_sphere(q, cap_r, sphere_center, sphere_r, contact_dist)
}

fn collide_capsule_capsule(
    xf_a: &Isometry,
    ra: f32,
    ha: f32,
    xf_b: &Isometry,
    rb: f32,
    hb: f32,
    contact_dist: f32,
) -> Option<ContactManifold> {
    let (a0, a1) = capsule_segment_world(xf_a, ha);
    let (b0, b1) = capsule_segment_world(xf_b, hb);
    let (pa, pb) = closest_points_segment_segment(a0, a1, b0, b1);
    collide_sphere_sphere(pa, ra, pb, rb, contact_dist)
}

/* ───────────────────────── Box Logic (Voxel Ready) ───────────────────────── */
fn collide_box_sphere(
    box_xf: &Isometry,
    box_extents: Vec3,
    sphere_center: Vec3,
    sphere_r: f32,
    contact_dist: f32,
) -> Option<ContactManifold> {
    let p_local = fin_v(box_xf.rot.conjugate() * (sphere_center - box_xf.pos));
    let closest_local = p_local.clamp(-box_extents, box_extents);
    let r = fin(sphere_r.max(0.0));
    let allowed = fin(r + contact_dist);

    if closest_local == p_local {
        // The centre is inside the box: push it out through the nearest face, at any depth.
        // Measured from the face point, as outside, the normal pointed into the box and the
        // penetration shrank with depth until the contact vanished past r + contact_dist, so a
        // compliant contact sinking a small sphere's centre under the surface lost its force and
        // then the contact (the RiftPhys Reviewer's finding, PARITY_SPEC W4).
        let dist_to_face = box_extents - p_local.abs();
        let (axis, depth) = if dist_to_face.x < dist_to_face.y && dist_to_face.x < dist_to_face.z {
            (Vec3::X * if p_local.x > 0.0 { 1.0 } else { -1.0 }, dist_to_face.x)
        } else if dist_to_face.y < dist_to_face.z {
            (Vec3::Y * if p_local.y > 0.0 { 1.0 } else { -1.0 }, dist_to_face.y)
        } else {
            (Vec3::Z * if p_local.z > 0.0 { 1.0 } else { -1.0 }, dist_to_face.z)
        };
        let normal = norm_or(box_xf.rot * axis, box_xf.rot * Vec3::Y);
        let face_world = fin_v(sphere_center + normal * depth);
        let penetration = fin(allowed + depth.max(0.0));
        // Halfway between the face and the sphere's deepest point, as outside
        let position = fin_v((face_world + (sphere_center - normal * r)) * 0.5);
        let mut manifold = ContactManifold { normal, ..Default::default() };
        manifold.push(ContactPoint { position, normal, penetration });
        return Some(manifold);
    }

    let closest_world = fin_v(box_xf.pos + box_xf.rot * closest_local);
    let delta = sphere_center - closest_world;
    let dist2 = delta.length_squared();
    let dist = dist2.sqrt();

    if dist > allowed {
        return None;
    }

    let raw_n = if dist > 1.0e-6 { delta / dist } else { box_xf.rot * Vec3::Y };
    let normal = norm_or(raw_n, box_xf.rot * Vec3::Y);
    let penetration = fin(allowed - dist);
    let position = fin_v((closest_world + (sphere_center - normal * r)) * 0.5);

    let mut manifold = ContactManifold { normal, ..Default::default() };
    manifold.push(ContactPoint { position, normal, penetration });
    Some(manifold)
}

fn collide_box_capsule(
    box_xf: &Isometry,
    box_extents: Vec3,
    cap_xf: &Isometry,
    cap_r: f32,
    cap_hh: f32,
    contact_dist: f32,
) -> Option<ContactManifold> {
    let (a_w, b_w) = capsule_segment_world(cap_xf, cap_hh);
    let inv_rot = box_xf.rot.conjugate();
    let a_l = fin_v(inv_rot * (a_w - box_xf.pos));
    let b_l = fin_v(inv_rot * (b_w - box_xf.pos));

    let (mid_l, _) = closest_point_segment(Vec3::ZERO, a_l, b_l);

    let test_points_l = [a_l, b_l, mid_l];
    let mut best_m: Option<ContactManifold> = None;

    for p_l in test_points_l {
        let p_w = box_xf.pos + box_xf.rot * p_l;
        if let Some(m) = collide_box_sphere(box_xf, box_extents, p_w, cap_r, contact_dist) {
            if best_m.is_none() || m.points[0].penetration > best_m.as_ref().unwrap().points[0].penetration {
                best_m = Some(m);
            }
        }
    }
    best_m
}

/* ───────────────────────── TRIANGLE LOGIC (NEW) ───────────────────────── */

/// Analytic closest point on a 3D triangle to a point P
fn closest_point_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;

    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);

    if d1 <= 0.0 && d2 <= 0.0 { return a; }

    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 { return b; }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + v * ab;
    }

    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 { return c; }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + w * ac;
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + w * (c - b);
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a + ab * v + ac * w
}

/// An environment shape against a collider's shape, under the environment's triangle rule
/// (PARITY_SPEC 3.4c). Normal A -> B (the collider toward the environment), as `collide_shapes`.
/// Spheres and capsules on triangles follow `sidedness`; every other pair is `collide_shapes`.
pub fn collide_env(shape: &Shape, xf: &Isometry, env_shape: &Shape, env_xf: &Isometry, sidedness: Sidedness, contact_dist: f32) -> Option<ContactManifold> {
    match (shape, env_shape) {
        (Shape::Sphere { r }, Shape::Triangle(tri)) => {
            if !finite_vec3(xf.pos) || !finite_vec3(env_xf.pos) { return None; }
            collide_sphere_triangle(xf.pos, *r, tri, env_xf, fin(contact_dist.max(0.0)), sidedness)
        }
        (Shape::Capsule { r, hh }, Shape::Triangle(tri)) => {
            if !finite_vec3(xf.pos) || !finite_vec3(env_xf.pos) { return None; }
            collide_capsule_triangle(xf, *r, *hh, tri, env_xf, fin(contact_dist.max(0.0)), sidedness)
        }
        _ => collide_shapes(shape, xf, env_shape, env_xf, contact_dist),
    }
}

/// Whether (x, z) of `p` lies in the xz-projection of triangle a, b, c, with shared edges and
/// vertices owned by exactly one of the triangles that share them (the rasteriser's top-left
/// rule on the counter-clockwise xz winding): on a heightfield one triangle claims each column.
fn in_xz_column(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> bool {
    let cross2 = |o: Vec3, u: Vec3, q: Vec3| (u.x - o.x) * (q.z - o.z) - (u.z - o.z) * (q.x - o.x);
    let (a, b, c) = if cross2(a, b, c) < 0.0 { (a, c, b) } else { (a, b, c) };
    if cross2(a, b, c) == 0.0 { return false; }
    let owns = |p0: Vec3, p1: Vec3| { let (dx, dz) = (p1.x - p0.x, p1.z - p0.z); dz < 0.0 || (dz == 0.0 && dx > 0.0) };
    // Each edge's function is evaluated with its endpoints in one canonical order (and negated
    // when traversed the other way), so the two triangles sharing an edge get exactly opposite
    // values and rounding can't leave a point on it outside both
    let edge = |p0: Vec3, p1: Vec3| if (p0.x, p0.z) < (p1.x, p1.z) { cross2(p0, p1, p) } else { -cross2(p1, p0, p) };
    [(a, b), (b, c), (c, a)].iter().all(|&(p0, p1)| {
        let e = edge(p0, p1);
        e > 0.0 || (e == 0.0 && owns(p0, p1))
    })
}

/// Sphere against one triangle (PARITY_SPEC 3.4c). The normal points from the sphere to the
/// triangle (A -> B). In front of the winding's face (or two-sided): the closest point on the
/// triangle. Behind it, per `sidedness`: `OneSided`, penetrating with -n over the face while
/// the sphere still straddles it (-s < r), else nothing; `Column`, penetrating with -n at any depth within the
/// triangle's xz-projection, else nothing. `TwoSided` environments orient triangles toward the
/// centre (`query_aabb_facing`), so their centres are in front.
fn collide_sphere_triangle(
    sphere_center: Vec3,
    sphere_r: f32,
    tri: &Triangle,
    tri_xf: &Isometry,
    contact_dist: f32,
    sidedness: Sidedness,
) -> Option<ContactManifold> {
    // Transform triangle to world space
    let a = tri_xf.pos + tri_xf.rot * tri.a;
    let b = tri_xf.pos + tri_xf.rot * tri.b;
    let c = tri_xf.pos + tri_xf.rot * tri.c;

    let r = fin(sphere_r.max(0.0));
    let allowed = fin(r + contact_dist);
    let tri_n = (b - a).cross(c - a).normalize_or_zero();
    let s = (sphere_center - a).dot(tri_n);

    if s < 0.0 && sidedness != Sidedness::TwoSided && tri_n != Vec3::ZERO {
        // Behind the face
        let on_plane = sphere_center - tri_n * s;
        // OneSided (3.4c r4, the Reviewer's option (a)): behind only while the sphere still
        // straddles the face, -s < r strictly; contact_dist is a speculative distance for an
        // approach from the front and doesn't apply behind. (r3 used r + contact_dist, which
        // claimed through the fillet's 10 mm web.)
        let claims = match sidedness {
            Sidedness::Column => in_xz_column(sphere_center, a, b, c),
            _ => -s < r && closest_point_triangle(on_plane, a, b, c).distance_squared(on_plane) <= 1.0e-12,
        };
        if !claims { return None; }
        let normal = -tri_n;
        let mut manifold = ContactManifold { normal, ..Default::default() };
        manifold.push(ContactPoint { position: fin_v(on_plane), normal, penetration: fin(allowed - s) });
        return Some(manifold);
    }

    let closest = closest_point_triangle(sphere_center, a, b, c);
    let delta = sphere_center - closest;
    let dist2 = delta.length_squared();

    if dist2 > allowed * allowed {
        return None;
    }

    let dist = dist2.sqrt();

    // Sphere -> triangle; the face normal's reverse if the centre is exactly on the triangle
    let raw_n = if dist > 1.0e-6 { -delta / dist } else { -tri_n };
    let normal = norm_or(raw_n, -tri_n);

    let penetration = fin(allowed - dist);
    let position = fin_v(closest);

    let mut manifold = ContactManifold { normal, ..Default::default() };
    manifold.push(ContactPoint { position, normal, penetration });
    Some(manifold)
}

fn collide_capsule_triangle(
    cap_xf: &Isometry,
    cap_r: f32,
    cap_hh: f32,
    tri: &Triangle,
    tri_xf: &Isometry,
    contact_dist: f32,
    sidedness: Sidedness,
) -> Option<ContactManifold> {
    let (a_w, b_w) = capsule_segment_world(cap_xf, cap_hh);

    // Evaluate 3 points along the capsule (Top, Bottom, Middle) to find the deepest penetration
    let mid_w = (a_w + b_w) * 0.5;
    let test_points = [a_w, b_w, mid_w];

    let mut best_m: Option<ContactManifold> = None;

    for p in test_points {
        if let Some(m) = collide_sphere_triangle(p, cap_r, tri, tri_xf, contact_dist, sidedness) {
            if best_m.is_none() || m.points[0].penetration > best_m.as_ref().unwrap().points[0].penetration {
                best_m = Some(m);
            }
        }
    }
    best_m
}

#[cfg(test)]
mod box_box_tests {
    use super::*;
    use riftphys_core::types::Quat;

    fn iso(p: Vec3, r: Quat) -> Isometry { Isometry { pos: p, rot: r } }
    fn bx(h: Vec3) -> Shape { Shape::Box { hx: h.x, hy: h.y, hz: h.z } }

    #[test]
    fn resting_box_gets_four_upward_contacts() {
        let ground = (bx(Vec3::new(50.0, 0.5, 50.0)), iso(Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY));
        let foot = (bx(Vec3::new(0.06, 0.03, 0.12)), iso(Vec3::new(0.0, 0.025, 0.0), Quat::IDENTITY)); // 5 mm into the ground
        let m = collide_shapes(&ground.0, &ground.1, &foot.0, &foot.1, 0.01).expect("contact");
        assert_eq!(m.len, 4);
        assert!((m.normal - Vec3::Y).length() < 1e-5, "normal {:?}", m.normal);
        for p in &m.points[..4] {
            assert!((p.penetration - 0.015).abs() < 1e-4, "penetration {}", p.penetration);
        }
        // Swapped order flips the normal
        let m2 = collide_shapes(&foot.0, &foot.1, &ground.0, &ground.1, 0.01).expect("contact");
        assert!((m2.normal + Vec3::Y).length() < 1e-5);
    }

    #[test]
    fn separated_boxes_do_not_touch() {
        let a = bx(Vec3::splat(0.5));
        assert!(collide_shapes(&a, &iso(Vec3::ZERO, Quat::IDENTITY), &a, &iso(Vec3::new(1.2, 0.0, 0.0), Quat::IDENTITY), 0.01).is_none());
    }

    #[test]
    fn tilted_box_touches_with_its_low_edge() {
        let ground = bx(Vec3::new(10.0, 0.5, 10.0));
        let b = bx(Vec3::splat(0.2));
        let rot = Quat::from_rotation_z(0.3);
        // Lowest point of the tilted box sits 2 mm into the ground
        let low = 0.2 * (0.3f32.cos() + 0.3f32.sin());
        let m = collide_shapes(&ground, &iso(Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY), &b, &iso(Vec3::new(0.0, low - 0.002, 0.0), rot), 0.0).expect("contact");
        assert!(m.len >= 1 && m.len <= 2, "edge contact, got {} points", m.len);
        assert!((m.normal - Vec3::Y).length() < 1e-4);
        assert!((m.points[0].penetration - 0.002).abs() < 1e-4, "penetration {}", m.points[0].penetration);
    }
}

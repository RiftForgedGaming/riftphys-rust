//! PARITY_SPEC 3.4c, design r2, C0 (before any change): which way sphere- and capsule-triangle
//! normals point, and what a sphere and a capsule dropped on a flat heightfield do. Report-only:
//! run with --ignored --nocapture. Expected from the code reading: the narrowphase returns
//! triangle -> sphere (B -> A for (Sphere, Triangle)), the solver reads A -> B, so the sphere is
//! pushed into the terrain. If it doesn't sink, find out why before rewriting 3.4c section 1.
use riftphys_collision::heightfield::Heightfield;
use riftphys_collision::narrowphase::collide_shapes;
use riftphys_core::{Isometry, Quat, Vec3, Velocity};
use riftphys_geom::{MassProps, Shape, Triangle};
use riftphys_materials::materials::{material, MaterialId as M};
use riftphys_world::world::world::TERRAIN_CI;
use riftphys_world::world::World;

fn iso(pos: Vec3) -> Isometry { Isometry { pos, rot: Quat::IDENTITY } }

#[test]
#[ignore]
fn c0_triangle_convention() {
    // The narrowphase alone: a sphere 5 cm above an upward-wound triangle, both argument orders
    let tri = Shape::Triangle(Triangle { a: Vec3::new(-1.0, 0.0, -1.0), b: Vec3::new(-1.0, 0.0, 1.0), c: Vec3::new(1.0, 0.0, -1.0) });
    let s = Shape::Sphere { r: 0.1 };
    let (ps, pt) = (iso(Vec3::new(-0.3, 0.1 - 0.01, -0.3)), iso(Vec3::ZERO));
    let m1 = collide_shapes(&s, &ps, &tri, &pt, 0.05).expect("sphere-triangle contact");
    let m2 = collide_shapes(&tri, &pt, &s, &ps, 0.05).expect("triangle-sphere contact");
    let bx = Shape::Box { hx: 0.1, hy: 0.1, hz: 0.1 };
    let m3 = collide_shapes(&bx, &ps, &tri, &pt, 0.05).expect("box-triangle contact");
    println!("C0 narrowphase: (Sphere, Triangle) normal.y {:+.3} (A -> B would be -1); (Triangle, Sphere) {:+.3} (A -> B would be +1); (Box, Triangle) {:+.3}",
             m1.normal.y, m2.normal.y, m3.normal.y);

    // A sphere and a capsule dropped 0.5 m onto a flat 4 x 4 heightfield, 60 Hz, 1 s
    for (label, shape, half) in [("sphere r 0.1", Shape::Sphere { r: 0.1 }, 0.1f32), ("capsule r 0.1 hh 0.2", Shape::Capsule { r: 0.1, hh: 0.2 }, 0.3)] {
        let mut w = World::with_capacity(4, 4);
        w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
        w.add_environment(Box::new(Heightfield::new(5, 5, 1.0, 1.0, M::Concrete, vec![0.0; 25])));
        let b = w.add_body(iso(Vec3::new(2.3, half + 0.5, 2.3)), Velocity::default(), MassProps::from_sphere_density(0.1, 1000.0), true);
        w.add_collider(b, shape, material(M::Steel));
        w.set_body_sleep_allowed(b, false);
        let (mut first, mut ups, mut downs) = (None, 0, 0);
        for k in 0..60 {
            w.step(1.0 / 60.0);
            for c in &w.last_frame_contacts {
                if c.b_collider != TERRAIN_CI { continue; }
                if first.is_none() { first = Some((k, c.normal.y, c.impulse)); }
                if c.normal.y > 0.0 { ups += 1; } else { downs += 1; }
            }
        }
        let y = w.get_body_pose(b).pos.y;
        println!("C0 drop, {}: first terrain contact (step, normal.y, impulse) {:?}; contacts with normal up {}, down {}; centre after 1 s at y {:+.4} (resting would be {:+.4})",
                 label, first, ups, downs, y, half);
    }
}

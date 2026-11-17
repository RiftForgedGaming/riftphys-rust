//! PARITY_SPEC 3.4c, design r3, C0 (D): the seam torch's contacts with the workpiece ribbon's
//! triangles, as `normal . up` with A = the torch (terrain contacts are never flipped), over the
//! golden JSONL's own episodes: `riftphys-uriel-seam --out` defaults (joint V, seed 1, episodes
//! 0-19, the rollout's 5% exploration noise), line and ring. The loop is `SeamRollout::run_episode`'s
//! without the lines. Contacts are counted at the end of each control tick (the last substep's).
//! Report-only: run with --ignored --nocapture.
use riftphys_core::Vec3;
use riftphys_uriel::arm::{ArmArmature, ArmConfig, CONTROL_HZ, JOINTS, MAX_TORQUE, SUBSTEPS};
use riftphys_uriel::seam::{JointType, SeamConfig, SeamEnv, SeamShape, SeamTracker};
use riftphys_world::world::world::TERRAIN_CI;

#[test]
#[ignore]
fn c0_seam_torch_normals() {
    for shape in ["line", "ring"] {
        let cfg = SeamConfig { shape: SeamShape::parse(shape).unwrap(), joint: JointType::V, arm: ArmConfig::for_armature(ArmArmature::Isotropic), ..Default::default() };
        let noise = 0.05f32;
        let (mut n, mut up, mut down, mut loaded, mut eps_with) = (0usize, 0usize, 0usize, 0usize, 0usize);
        let mut results = std::collections::BTreeMap::<String, u32>::new();
        for e in 0..20u64 {
            let mut env = SeamEnv::new(&cfg, e, 1);
            let mut ctl = SeamTracker::teacher(&env);
            let dt = 1.0 / (CONTROL_HZ * SUBSTEPS) as f32;
            let mut had = false;
            while !env.done() {
                let scan = env.scan.clone();
                ctl.observe(&env, &scan);
                let demo = ctl.torques(&env.world, &env.arm, 0, dt);
                let nz: [f32; JOINTS] = std::array::from_fn(|j| env.rng.range(-1.0, 1.0) * noise * MAX_TORQUE[j]);
                let act: [f32; JOINTS] = std::array::from_fn(|j| (demo[j] + nz[j]).clamp(-MAX_TORQUE[j], MAX_TORQUE[j]));
                env.step(|w, a, k, dt| if k == 0 { act } else {
                    let t = ctl.torques(w, a, k, dt);
                    std::array::from_fn(|j| t[j] + nz[j])
                });
                for c in &env.world.last_frame_contacts {
                    if c.b_collider != TERRAIN_CI { continue; }
                    let ny = c.normal.dot(Vec3::Y);
                    n += 1;
                    had = true;
                    if ny > 0.0 { up += 1; } else { down += 1; }
                    if c.impulse > 0.0 { loaded += 1; }
                }
            }
            if had { eps_with += 1; }
            *results.entry(env.result.unwrap_or("timeout").to_string()).or_default() += 1;
        }
        println!("C0 seam {} (joint V, seed 1, episodes 0-19, noise 0.05): results {:?}; episodes with terrain contacts {}; contacts {} (normal.up > 0: {}, < 0: {}; loaded {})",
                 shape, results, eps_with, n, up, down, loaded);
    }
}

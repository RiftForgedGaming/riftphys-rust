# RiftPhys parity lab in the browser: feasibility note

**Status:** feasibility only, 2026-11-30, by RiftPhys Orchestration. Nothing was built, run, committed or pushed. The request came from the SR&ED Bookkeeper, relaying Brinn's "Yes, add it". The page plan it feeds is `R:\RiftForged Development Corp\Website\Platform_Plan_2026-11-30.md` §8.

**The short answer:** yes, it's feasible.
- **The engine:** two small source changes, plus one already-planned change (P4) landing first.
- **The data:** one licence needs checking (the double pendulum), and the meshes' provenance needs checking.
- **Before anything is public:** the patent and trade-secret questions in 5 come first.

## 1. Do the engine crates build for `wasm32-unknown-unknown`?

The browser needs `riftphys-reality`'s library and the Base crates under it: core, geom, collision, dynamics, viz, world, gravity, terrain, query, materials, controllers, vehicles, articulation and vox. Nothing has been compiled for wasm yet; the wasm32 target isn't installed. This list comes from reading the dependencies and grepping the source.

| Item | Where | Effect on wasm32-unknown-unknown | Fix |
|---|---|---|---|
| `std::time::Instant::now()` | `world/src/world/solver.rs:1108` (`pass_clock`, inside the step) | **Compiles, but panics at runtime** on the first step that reaches it ("time not implemented on this platform") | **Blocker.** Gate it with `cfg(not(target_arch = "wasm32"))`. It's a timing statistic, not physics, so hashes don't move. |
| `rayon` | `collision`, and `world/src/world/{solver,step}.rs` (`par_iter`) | Expected to compile, with rayon running on the calling thread when threads aren't available. Confirm it with the probe. | Probably none. Batches below `PAR_MIN` already run serially, and `parallel_replay_test` shows results don't depend on thread count. A `parallel` cargo feature, off for wasm, is the fallback. |
| `std::fs` | `viz/src/viz.rs:149` (debug dump) | Compiles; it would return an error only if called | None; the lab doesn't call it. |
| File-path loaders | `reality/src/cassie.rs` (`read_npy_f64(&Path)`, `load_traj`, `load_urdf`, `data_dir()`), plus the bins' `--log FILE` | No filesystem in the browser | **Small API change:** `*_from_bytes(&[u8])` twins beside the path loaders. Then `cube_toss::tosses(&RealityLog)` and the Cassie builders work unchanged. |
| `blake3` (`std`) | core, world | Compiles to its portable code path | None |
| `glam` | workspace `features = ["libm"]` | Scalar on wasm unless `simd128` is enabled | **Build with `-C target-feature=+simd128`.** P4-W1 (below) showed the scalar path differs from x86's SSE2 path on 26 of 28 lines, while simd128 matches it exactly. Every current browser supports simd128: Chrome and Edge 91+, Firefox 89+, Safari 16.4+. |
| `wgpu`, `pollster`, `bytemuck`, `image` | vox (`gpu-wgpu`), terrain (`image`) | Optional and off | Build with `-p`, never workspace-wide: `benchtests` turns `gpu-wgpu` on |
| Threads / SharedArrayBuffer | none needed | None | Single-threaded wasm keeps static hosting simple: no COOP/COEP headers |

**Speed:** the native detcheck takes about 30 s on one thread. Single-threaded wasm usually runs 1.3 to 2 times slower, so expect about 40 to 60 s.
- Every run belongs in a Web Worker, so the page stays responsive.
- How long the Cassie and pendulum replays take in the browser needs measuring.
- The cube **fit** (CMA-ES, 350 evaluations) isn't for the browser. The lab replays the frozen fit only.

## 2. Will the wasm build give the same hashes as the four native runs?

**For the step path, it's likely, but unproven.** The reasons:
- **Basic arithmetic:** wasm scalar `f32` and `f64` operations (add, sub, mul, div, sqrt) are IEEE 754, round-to-nearest, and specified bit-exactly. So are x86-64's SSE2 operations.
- **No hidden fusion:** Rust never fuses a multiply and add on its own. Neither build turns on `fma` or `relaxed-simd`.
- **The P4 libm swap** is the same Rust code on wasm as on Windows and Linux.

**The libm reference** (`OVERALL ea6ccaaab6ee49bb`) only applies to a P4 build. Today's master would match neither, since it calls the platform maths library.

| Risk | How likely | Effect | What controls it |
|---|---|---|---|
| **NaN bit patterns.** Wasm doesn't fix the sign or payload of a NaN that an operation produces, and engines differ. | Low (a sane scene makes no NaNs) | A hashed NaN would differ between browsers | The state hash already runs on `to_bits`. The probe also reports whether any NaN was hashed. |
| **`min`/`max` with ±0.** Rust's `f32::min` and `max` leave the result unspecified for `-0.0` against `+0.0`, and LLVM lowers them differently on x86 and on wasm. | **Medium:** the step uses `f32::max` folds (for example `solver.rs:1106`), and clamps | A `-0.0` against `+0.0` flips `to_bits`, so the hash changes while the physics doesn't | The probe finds out. If it bites: normalise `-0.0` to `+0.0` before hashing (`x + 0.0`), or use explicit compare-and-select in the few step-path folds. |
| **FMA or relaxed SIMD** | None unless enabled | — | Build without `+relaxed-simd`. Build **with** `+simd128` (see glam above). Record the target features in the module's header, as P4-W1 does. |
| **glam's SIMD path against its scalar path** (found by P4-W1) | **Certain for a scalar build** | glam's SSE2 and simd128 code orders some sums differently from its scalar code, so the rounding differs | Build wasm with simd128. The same question applies to ARM (NEON) and any scalar-only target: not measured, not claimed. |
| **Different browsers** | Low | Engines may differ only on NaN bits; everything else is specified exactly | Run the probe on V8 (Chrome and Edge), SpiderMonkey (Firefox) and JavaScriptCore (Safari; that needs a Mac or iPhone). |
| **Tier C maths in the harness.** On wasm, std's `f64::sin`, `acos` and the rest use Rust's own libm port. Natively they use the UCRT or glibc. | **High for the error figures, none for the step hash** | Cassie (`cassie.rs`, `urdf.rs`), the pendulum and the cube pose errors call std f64 maths. Browser figures can differ from the Windows reference files in the last bits. **The double pendulum is chaotic, so last-bit differences in its replay can grow into visible differences.** | **Recommended:** extend P4 to the replay and scoring paths in `riftphys-reality` (about 20 sites in `cassie`, `urdf`, `double_pendulum` and `cube_toss`). Then wasm and native agree exactly, and plan §8.3's "exactly the same figures" can be met. Otherwise the bar has to be "the same to printed precision". |
| **JavaScript maths** | High if the scoring is written in JS | `Math.sin` and the like are implementation-defined, so browsers differ | **Do the scoring in Rust/wasm, not JavaScript.** JS only draws. |

**The smallest probe: "P4-W1 wasm determinism probe".** Not run; it waits for Brinn's word.
1. **Built from the P4 code** (branch `probe/libm-p4` today), with the `Instant` gate added.
2. **The module:** a tiny `cdylib` exporting `run() -> *const u8` (a UTF-8 string, no wasm-bindgen). It runs detcheck's scenes that need no data files: the 200-box pile, W6's six scenes, `joint_chain` and `w6_jointed`. That's 29 of the 30 lines; the cube line needs the 8.7 MB log, so it's left for later.
3. **First run:** in **Node** (already installed; it uses V8, the same engine as Chrome). Compare line by line against `reference/results_laptop_windows_libm.txt`.
4. **Then:** a bare HTML page loading the same `.wasm`, opened in Chrome, Edge and Firefox. Safari if a Mac or iPhone is available.
5. **What it needs:** `rustup target add wasm32-unknown-unknown`, a roughly 20 MB download from the Rust project. That needs Brinn's OK. No other tools are needed.
6. **The pass bar:** 29 of 29 identical lines in Node and in each browser, and no NaN hashed.

### P4-W1 result (run 2026-11-30, 17:25–17:31, on Brinn's "Yes, run P4-W1")

**The build:** `probe/libm-p4` plus the `Instant` gate, built with rustc stable for `wasm32-unknown-unknown`, release. A new uncommitted crate, `tools/p4w1-wasm`, holds detcheck's scene code copied unchanged (the cube log is passed in as bytes, and hashed floats are checked for NaN). It runs all 30 checks, cube tosses included.

**The files** are in `R:\BACKUP REPOS ETC\riftphys-p4w1-wasm-probe\`:
- the Node runner;
- a page that runs the check in a Web Worker;
- a localhost server that saves each browser's result to `results/`.

| Host | Module | Lines identical to the native libm reference | OVERALL | NaNs hashed | Time |
|---|---|---|---|---|---|
| Node 24.14 (V8 13.6) | scalar (`p4w1_scalar.wasm`) | **2 of 28** (only the two single-box drone scenes) | cc4a11d5eb5bbeed | 0 | 30.1 s |
| Node 24.14 (V8 13.6) | simd128 (`p4w1.wasm`) | **28 of 28** | **ea6ccaaab6ee49bb** | 0 | 32.8 s |
| Claude's built-in browser (Chromium 156) | simd128 | **28 of 28** | ea6ccaaab6ee49bb | 0 | 29.8 s |
| Edge 158 | simd128 | **28 of 28** | ea6ccaaab6ee49bb | 0 | 34.0 s |
| Firefox 161 (SpiderMonkey) | simd128 | **28 of 28** | ea6ccaaab6ee49bb | 0 | 28.1 s |

The 28 lines are the 27 checkpoints plus OVERALL.

**What it shows:**
- **The same bits everywhere.** With the P4 libm swap and glam's SIMD path, the browser gives the same bits as laptop Windows, laptop Linux and both of Trillilium1's systems.
- **Two engines are covered:** V8 and SpiderMonkey.
- **Speed:** about as fast as native on one thread (28.5 s).
- **Not yet covered:** JavaScriptCore (Safari, which needs Apple hardware), ARM devices, and phones.
- **What found it:** the scalar result shows that P4's own claim depends on glam's SIMD path, not only on libm. Native x86-64 always uses SSE2, so the four native runs never exposed it.

**The ±0 `min`/`max` risk** didn't show: 28 of 28 is bit-identical.

## 3. The parity harness: what's Rust already, what's Python, what a browser downloads

**Already Rust**, so it compiles into the wasm module:
- `cube_toss` (replay, `pose_error`, `summary`; the held-out error figures);
- `cassie` (confirm with the frozen fit, URDF loader);
- `double_pendulum`;
- `RealityLog` parsing (`serde_json`);
- the detcheck scenes.

**Python, to port** into the Rust scoring step:

| Script | Lines | What it does | Port |
|---|---|---|---|
| `tools/parity/cassie_confirm_pair.py` | 39 | Pairs RiftPhys with MuJoCo per jump: mean difference, SE, 95% interval, lower-on-N | Small; numpy only |
| `tools/parity/cassie_pair.py` | 71 | The 22-jump pairing, with stable-row filtering | Small |
| `tools/parity/double_pendulum_compare.py` | 182 | Paired errors, block-bootstrap interval (seeded RNG), energy milestones | Medium. The bootstrap needs a seeded RNG that matches numpy's draws, or a new reference recorded once from the Rust port. |
| `mujoco_cassie.py`, `mujoco_cube_toss.py`, `mujoco_double_pendulum.py` | 852 | Run MuJoCo to make the baselines | **Not ported.** Their saved output files ship as baselines, per plan §8. |

**Downloads:** current files on disk. These are uncompressed; gzip or brotli on Cloudflare Pages typically cuts JSON to a quarter or a third.

| Dataset | On disk | The browser needs | Notes |
|---|---|---|---|
| ContactNets cube tosses (`cube_tosses.jsonl`, converted) | 8.7 MB (570 tosses) | The 285 held-out tosses: about 4.4 MB, perhaps 1 to 1.5 MB compressed | Plus the saved Drake and MuJoCo figures (32 KB) |
| Cassie jumping data (`cassie_impact_dataset-main/jumping_data`) | 1.3 MB | The 22 jumps' `.npy` files (the 6 held out are a subset) | Plus `cassie_v2.urdf` (8 KB), the frozen fit `riftphys_240hz.json`, and MuJoCo's saved confirm file (small) |
| Cassie meshes (`cassie/meshes`, OBJ) | 7.6 MB | Only for drawing | Can be decimated or replaced by capsules |
| Double pendulum (`double_pendulum_reality/double_pendulum.jsonl`, converted from Myers et al. 2020) | **26 MB** | Too large as it is | Ship fewer runs or decimate (500 Hz raw). The full raw archives are 71 MB and aren't needed. |
| The wasm module | — | Estimated 0.5 to 1.5 MB, a guess until the probe builds it | Single file |

## 4. What can go up without data licences, and what needs checking first

**Fine with no third-party data:**
- the determinism probe (2): synthetic scenes only, with its hash against the libm reference;
- the closed-form benchmarks and W6's scenes;
- the 200-box pile, the joint chain and the cube drop.

**Needs a check before anything is redistributed:**

| Data | Licence on file | Status |
|---|---|---|
| ContactNets cube tosses | BSD-3, © 2020 DAIR Lab (`riftphys-parity-data/contact-nets/LICENSE`) | **Redistribution is allowed.** Keep the copyright notice, the conditions and the disclaimer next to the files, and don't imply DAIR endorses RFDC (clause 3). The detcheck package already ships it this way. |
| Cassie jumping data | BSD-3, © 2020 DAIR Lab (`cassie_impact_dataset-main/LICENSE`) | Same as ContactNets: allowed with the notice |
| `cassie_v2.urdf` | dairlib, BSD-3 (PARITY_SPEC:357) | Allowed with the notice |
| Cassie meshes (`cassie/meshes`, includes an `agility/` folder) | **Provenance not confirmed** | Check where they came from before shipping, or draw capsules instead. The Agility MJCF meshes (`cassie-mujoco-sim`) have no licence file in the fork; Menagerie says Agility released them under MIT. |
| Double pendulum (Myers et al., HardwareX 2020) | **Conflicting:** the paper says GNU GPL v3, Mendeley says CC BY 4.0 (PARITY_SPEC:138) | **Check first.** Under CC BY 4.0 it's fine with attribution. Under GPL v3, redistributing the data may carry GPL terms for the page's data bundle. Fallback: show the pendulum figures only, from saved results, without serving the recordings. |
| MuJoCo and Drake baseline figures | Our own output files | Fine; plan §8 shows them as saved results |

## 5. The keep-out list

**Build from `riftphys-reality` with `-p`,** so cargo pulls in only Base crates. `reality`'s dependencies are core, geom, world, articulation, materials, glam, serde and serde_json, and through world the Base crates in 1. None are URIEL or Pro.

**Must stay out of the wasm build and the page's files:**
- **Enterprise / URIEL:** `riftphys-uriel` (arm, biped, drone, seam scenarios and teachers) and `riftphys-bridge-uriel`.
  - The parity lab therefore shows **no** arm, biped or drone parity. Under option (b) those are "verified privately".
  - In public it's JANT, never URIEL (plan §2). `reality/src/log.rs:3` mentions "the URIEL protocol" in a doc comment. Doc comments don't compile into wasm, but keep them out of any source map or source listing the page serves. **Ship no source maps.**
- **Pro crates:** `acceleration`, `aero`, `bench-helpers`, `io`, `locomotion` and `riftnet`. Also `benchtests`, which pulls in Pro crates plus `bridge-uriel` and turns `gpu-wgpu` on.
- **Not needed:** `riftphys-render`, `tools/riftphys-vis-tool` and `riftphys-ffi`. The page draws with its own JS/WebGL from the positions wasm returns.
- **Unpushed code:** the P4 libm change exists only on the local branch `probe/libm-p4`. A wasm built from it **publishes it**. So P4 must land, through the Reviewer and Brinn, and be pushed with its own confirmation before any build goes public.

**Patent and trade secret, for Brinn rather than me to decide:**
- The patent advisor's guidance (2026-11-26) was "trade secrets, just don't disclose them".
- A public wasm module can be decompiled. It discloses whatever it contains, as of the date it goes up.
- If it's built only from commits already public on `RiftForgedGaming/riftphys-rust`, it adds no new disclosure of the engine. The P4 change and the ported scoring code would be new.
- **The licence label:** the repo's licence today is still the v2.0 proprietary text (LICENSING_TIERS_PROPOSAL §1). The page shouldn't call the engine MIT or Apache until the post-consult licence change. No licence text was touched for this note.

## Suggested order

1. ~~Brinn's OK for the wasm target download, then **P4-W1** in Node and browsers (2).~~ **Done 2026-11-30:** 28 of 28 in Node, Chromium, Edge and Firefox with simd128. Safari is still open.
2. P4 is reviewed and lands. Also decide whether to extend P4 to `riftphys-reality`'s replay and scoring paths (recommended; 2, Tier C row).
3. Make the `Instant` gate and the `*_from_bytes` loaders, then port the three scoring scripts into Rust (3).
4. Check the double pendulum licence and the Cassie meshes' provenance (4).
5. The website session builds the page against the wasm module.
6. Brinn confirms the public disclosure (5).

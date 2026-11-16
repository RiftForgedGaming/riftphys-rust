# RiftPhys licensing tiers: proposal

**Status: draft r3, 2026-11-16. Proposal only.**

**The Designer's decisions,** 2026-11-16, typed and relayed by the SR&ED Bookkeeper:
- Base takes the **recommended permissive licence**, read as MIT OR Apache-2.0, not AGPL. §6 is
  rewritten for this.
- The Unreal plugin is left out of every tier.
- RiftNet (C++) and riftnet-rust ship as one dual library package under the same permissive
  licence.
- Nothing derived from RiftForged is published before the valuation. RiftPhys isn't
  RiftForged-derived.
- A patent agent is consulted before any licence change.

**Decided 2026-11-16, for now:** option **(b)** in §2. `riftphys-uriel` stays whole and private
(Enterprise), and the arm, biped and drone parity is verified privately. The Designer may revisit
this later.

**Unchanged:**
- No LICENSE file, header, Cargo `license` field or repository setting has been changed.
- Nothing here is committed or published until the Designer decides.
- A lawyer reviews any licence text before it is published.
- Figures were read from the repository at f065ccb.
- r1 was fact-checked by the RiftPhys Reviewer: 10 findings, all applied (§7). That review
  covered facts and the split only, not the law.

**The request.** The SR&ED Bookkeeper relayed the Designer's words of 2026-11-16: "start
notifying orchestration agents regarding splitting licensing tiers and possibly having an open
license tier." The model is open core:
- **Base:** open source.
- **Pro:** RFDC's commercial EULA, per seat or per project, renewed yearly.
- **Enterprise:** a negotiated contract with SLA support, indemnity, source access and private
  deployment.

## 1. What is in place now

**The repository.** github.com/RiftForgedGaming/riftphys-rust is **public**. It was created
2025-11-03 and has 0 forks, 1 star, no GitHub releases and no tags. GitHub detects its licence as
`NOASSERTION`. These GitHub facts come from `gh api` and were not checked by the Reviewer.

**Licence history,** from git:

| Period | Commits | Root licence files | Notes |
|---|---|---|---|
| 2025-11-03 → 11-05 | bdf01d2 … 543dfd1 (the first 5) | none | All rights reserved by default |
| 2025-11-05 → 2026-03-13 | **11 commits:** 3dc532e … a3ecc64 on master (9), plus f3e10d5 (2025-11-28, the Codex FFI branch, still public as `origin/codex/create-ffi/…`) and 89b0eed (2026-03-13, a readme edit merged by 350680f) | `license_mit.md` and `license_apache.md` | The readme says it outright: "Public code in this branch is **dual-licensed** under **MIT OR Apache-2.0** (your choice)" (readme.md at 3dc532e) |
| 2026-03-13 → today | dbed156 … f065ccb | `license_proprietary.md` ("RiftPhys Proprietary License v2.0") | dbed156 deleted the MIT and Apache files |

**The URIEL crates are public today.** Raised by the SR&ED Bookkeeper on 2026-11-16 and checked
with `git ls-tree origin/master` at f065ccb.
- `crates/riftphys-uriel` and `crates/riftphys-bridge-uriel` are on the public origin/master. So
  are the arm, biped and drone workloads and the teacher controllers.
- Option (b)'s "stays private" can therefore only apply **from here on**.
- Every push to origin/master that touches those crates publishes more URIEL code. W1.4, the
  protocol v0.3 contacts block, is planned in `riftphys-uriel`.
- Moving the crates to a private repository doesn't remove the history already pushed. The
  patent agent should review that history too.
- Whether to pause such pushes, and how to move the crates, is the Designer's call.

**Snapshots from the open period keep their licence.** Anyone holding a copy from those 11
commits has it under MIT OR Apache-2.0. The commits are still in public history.

**v2.0's own text, quoted exactly** (license_proprietary.md:16): "The release of Version 2.0
supersedes any previous open-source licenses (including MIT) applied to prior iterations of this
codebase (Version 1.x)." That reads as a retroactive claim over the open period.
- **Lawyer point:** what effect that sentence can have on copies already granted under MIT or
  Apache.

**Already open (Reviewer finding 7).** Every crate that §2 places in Pro already existed in open
history at a3ecc64: `locomotion, riftnet, io, aero, acceleration, render, bench-helpers,
riftphys-vis-tool`. So did the Enterprise crate `bridge-uriel`, which d1c4e2b later rewrote
heavily. Pro and Enterprise value therefore lies in **what changed after 2026-03-13 and what is
yet to come**, not in the crates under those names.

**Inconsistencies to fix once the Designer decides** (not fixed now):
1. **The licence file.** `license_proprietary.md` sits inside a stray markdown fence headed
   `PROPRIETARY_LICENSE.md`. Its copyright reads 2026 at the top and 2025 at the bottom. Its name
   isn't one GitHub recognises (`LICENSE`, `LICENSE.md`).
2. **Headers.** 28 of the 173 tracked `.rs` files carry
   `// SPDX-License-Identifier: RiftForged Proprietary License`, which isn't a valid SPDX
   expression; the valid form would be `LicenseRef-RiftForged-Proprietary`. The rest carry no
   header.
3. **Cargo fields.** Three crates still declare open licences in Cargo.toml: `riftphys-locomotion`
   (`MIT OR Apache-2.0`), `riftphys-riftnet` (`MIT`) and `riftphys-vehicles` (`MIT`). No other
   crate declares one. `riftphys-ffi` has `publish = false`.
4. **The readme** describes v2.0 as proprietary. Whatever the Designer chooses, it needs one
   paragraph per tier.

## 2. The split

**What Base must contain.** Base has to build and run on its own. `riftphys-world` depends,
directly or through `terrain`, on `core, geom, materials, collision, dynamics, controllers,
articulation, gravity, query, terrain, vehicles, viz` and `vox`, so all of them are in Base.

**Base is already CPU-only.** `vox`'s wgpu, pollster and bytemuck sit behind the optional
`gpu-wgpu` feature, and `world` doesn't turn it on. `terrain`'s `image` dependency is also
optional and off. `cargo tree` for world, ffi and reality shows no wgpu, winit or pollster.
- **Caveat:** a workspace-wide build unifies features, and `benchtests` turns `gpu-wgpu` on. Base
  builds must therefore use `-p`, or Base gets its own workspace, which it would after the split
  anyway.

**Base's evidence lives partly in `riftphys-uriel`.** The Designer chose **(b), for now**
(2026-11-16). Both options are kept below in case the choice is revisited.

**What (b) means in practice:**
- Base claims parity only for what `riftphys-reality` and Base's own tests can reproduce: the
  closed-form benchmarks, the cube tosses, the double pendulum and Cassie.
- The arm, biped and drone parity reports are cited as verified privately.
- Base's specs keep gates that Base users can't run. Those gates are labelled as private.
- None of the teacher controllers fall under Base's Apache patent grant.
- **Where it shows up.** Base's parity and regression criteria run in `riftphys-uriel` without
  depending on it through cargo:
  - PARITY_SPEC:33 lists the F1 seam arm, the biped and the drone as "crate riftphys-uriel";
  - AT_REST_SPEC:12 and PRECISION_SPEC:399 use its `standing_still_drift` and
    `push_sensitivity_20`;
  - JOINT_ENERGY_SPEC:238 and JOINT_CONDITIONING_SPEC:246 and :496 gate on the F1 seam suite and
    the biped teacher.
- **(a) Split the crate** (recommended in r2; not chosen).
  - A new Base crate, for example `riftphys-workloads`, holds the scene builders for the arm,
    biped and drone, the scripted teacher controllers those gates use, and the regression tests.
  - Enterprise keeps the URIEL protocol producer, the data-generation scenarios, closed-loop
    command serving and the world-senses protocol block.
  - Effect: outsiders can reproduce "the biped is at parity", and a future Base change can run
    the gates its own specs require.
  - Cost: the scripted teachers become open. They are PD and heuristic controllers, not URIEL's
    learned policies, and they are already public in this repository (§5).
- **(b) Keep `riftphys-uriel` whole in Enterprise** (chosen, for now).
  - §2 then has to say that the arm, biped and drone parity is verified privately, and it drops
    "evidence that it is right" for those workloads.
  - Base's specs keep gates that Base users can't run.

| Tier | Crates and contents | Why |
|---|---|---|
| **Base** (open) | `riftphys-core, geom, materials, collision, dynamics, controllers, articulation, gravity, query, terrain, vehicles, viz, vox` (CPU path; the `gpu-wgpu` feature can stay in Base or go to Pro), `world`; `riftphys-ffi` (C ABI); `riftphys-reality` (closed-form, dataset and parity harness); `tools/parity/*.py`; the behaviour and criteria docs (PARITY_SPEC, PHYSICS_FIDELITY, AT_REST, JOINT_*, PRECISION) | The deterministic engine and the evidence that it is right. Under a permissive licence, anyone may embed it, closed or open, at no charge. Pro has to earn its price through what it adds, not through licence terms. |
| **Base, free binary** | The planned **parity-test SDK and executable**, built from **`riftphys-reality`'s binaries only**: fidelity, cube-toss, double-pendulum, cassie, fit, synth. (Under option (b), the arm, biped and drone runs are not included.) **Not `benchtests`:** it depends on six Pro crates (`acceleration, aero, bench-helpers, io, locomotion, riftnet`) and on Enterprise's `bridge-uriel`, turns on `gpu-wgpu`, and pulls in `statrs` → `nalgebra`, so it can't build from Base | The free showcase. Because RFDC holds every copyright (§4), this binary could also be offered under a separate free EULA instead of MIT OR Apache-2.0. |
| **Pro** (EULA) | The planned **`riftphys-game`** layer (RIFTENGINE_BACKEND_SPEC G: Bullet-compatible stepping, intents, material tags, quirks); `riftphys-io`; `riftphys-locomotion`; `riftphys-aero`, `riftphys-acceleration`; `riftphys-render`, `tools/riftphys-vis-tool`; `riftphys-riftnet`, the bridge, which depends on the planned RiftNet + riftnet-rust dual library package (permissive, released separately) and today loads the RiftNet DLL through `libloading`; `bench-helpers`, `benchtests` | Game-ready behaviour, the content pipeline, tooling and networking. Base doesn't need any of it to build or to verify itself. Versions of these crates up to a3ecc64 are already open (§1). |
| **Enterprise** (contract) | The URIEL protocol producer, data-generation scenarios and closed-loop serving (all of `riftphys-uriel` under option (b)); `riftphys-bridge-uriel`; the world-senses protocol block (WORLD_SENSES W1.4 onward); private deployment, source access to Pro, SLA support, indemnity | Closed-loop control and the URIEL interface are the most valuable parts and the most sensitive (§5). |

**Further notes on the split:**
- **The protocol format** (docs/URIEL_PROTOCOL.md) could stay open, so third parties can produce
  data for URIEL, while what produces it stays Enterprise. That is the Designer's choice.
- **W1.1–W1.3 belong in Base:** the contact force and slip readings are core engine reporting.
- **The RiftEngine backend.** Its C++ adapter lives in RiftEngine's repository under RiftEngine's
  licence. It sits on the Base C ABI plus Pro's `riftphys-game`.

## 3. Third-party licences

**Rust dependencies.** Cargo.lock lists 445 packages, 418 of them from the registry. Licences were
read from the local registry cache for **259**. The other **159 are not cached**: they are
platform crates for macOS, Android, Linux, Wayland and X11, pulled in by winit and wgpu. **All 159
are off the Base path.** They belong to Pro tooling (render, vis-tool) and to the benchtests GPU
path. Confirming them needs a network fetch (`cargo-deny` or `cargo metadata` online), which waits
for a go-ahead.

**Base's whole external closure** (world, ffi and reality; normal, build and dev dependencies) is
**34 crates, all cached, all permissive:**
- mostly MIT OR Apache-2.0;
- `bitvec`, `funty`, `radium`, `tap`, `wyz`, `libm`: MIT;
- `arrayref`: BSD-2-Clause;
- `ryu`: Apache-2.0 OR BSL-1.0;
- `memchr`: Unlicense OR MIT;
- `blake3`: CC0-1.0 OR Apache-2.0 (with or without the LLVM exception);
- `constant_time_eq`: CC0-1.0 OR MIT-0 OR Apache-2.0;
- `bytemuck`: Zlib OR Apache-2.0 OR MIT;
- `unicode-ident`: (MIT OR Apache-2.0) AND Unicode-3.0.

**The 259 cached packages across the whole workspace:**

| Licence (as declared) | Count | Notes |
|---|---|---|
| MIT and/or Apache-2.0 (all spellings) | ~200 | Permissive. Works in a permissive Base and in closed Pro. |
| Unicode-3.0 | 18 (icu_*, zerovec …) | Permissive. A notice is required. Pro tooling only. |
| Unlicense OR MIT, Zlib, ISC, BSL-1.0, BSD-2/3, CC0, 0BSD | ~20 | Permissive. `nalgebra` (BSD-3) comes only through `statrs` in `benchtests`. |
| `r-efi`: MIT OR Apache-2.0 OR LGPL-2.1+ | 1 | Take MIT or Apache; no copyleft is forced. |
| `epaint_default_fonts`: (MIT OR Apache) AND OFL-1.1 AND UFL-1.0 | 1 | The egui fonts, in render and vis-tool (Pro). Shippable with the font licence texts. |

**No dependency forces copyleft.** Shipping binaries needs an attribution file covering every
dependency's notices; `cargo-about` generates one.

**Parity references and data.** None of the third-party data, models or meshes is committed.
`git ls-files` shows none: it all sits outside the repository, downloaded with the Designer's
go-ahead. The one exception is `crates/riftphys-reality/scenes/*.json` (5 files), which hold
published physical parameters such as the Crazyflie's mass and inertia. Those are facts taken from
papers, not copied data.

| Item | Licence (as recorded in PARITY_SPEC / PHYSICS_FIDELITY) | Ship it? |
|---|---|---|
| MuJoCo, the comparison engine in `tools/parity/mujoco_*.py` | Apache-2.0 | Not bundled: the scripts call an installed MuJoCo. The scripts themselves can ship in Base. |
| Cassie model, `cassie.xml` plus 11 STL files (the osudrl fork `cassie-mujoco-sim` at 188d3d7) | **The fork has no licence file.** MuJoCo Menagerie says Agility released the original under MIT (PARITY_SPEC 2606-2608) | **No.** Point to the source. Menagerie's `agility_cassie` is MIT but isn't the paper's model. |
| The Cassie impact dataset (DAIRLab) and `cassie_v2.urdf` (dairlib) | BSD-3 (PARITY_SPEC 336, 357) | Could ship with attribution; fetching is better. |
| ContactNets cube tosses (DAIRLab/contact-nets) | BSD-3 (PHYSICS_FIDELITY 166) | The same. |
| Double pendulum (Mendeley 7yd2ntbh3w v1) | **Conflicting:** the paper says GPL v3, Mendeley says CC BY 4.0 (PARITY_SPEC 138-140; lines 120 and 2626 give only CC BY 4.0) | **No.** Using the measurements in tests is fine. Redistributing them needs the conflict settled. |
| IBM Double Pendulum Chaotic (the fallback) | CDLA-Sharing 1.0 (PARITY_SPEC 141) | No. Its share-alike terms would carry over. |
| Blackbird (MIT AERA) | Not downloaded | Nothing to ship. The converter is ours. |
| Quaternius humanoid rig (mentioned in 0874483) | CC0 | It isn't in the repository. CC0 could ship. |
| Video data | None in RiftPhys. Vision is RiftEngine's (W6). | — |

**Recommendation:** the parity SDK ships our own code and scripts and **fetches** reference data,
checking each file against a checksum. Every third-party licence then stays between that party and
the user.

## 4. Outside contributors

All 79 commits on every branch are by one person under three identities:
- `TheToastiest` (a personal address): 76;
- `Brinn` (GitHub noreply): 2;
- `Brinn Heseltine` (the same noreply): 1.

**There are no outside contributors and no PRs from others, so the existing code needs no CLA.**
- 59 commits carry `Co-Authored-By: Claude Opus 5.5`, which is Claude working for Brinn.
- The FFI sketch came from a Codex-generated branch, f3e10d5, committed by Brinn.
- **Lawyer point:** how copyright applies to AI-assisted code. It bears on what RFDC can license
  exclusively (Pro) and on any indemnity offered (Enterprise).

**A CLA, or a DCO plus copyright assignment, is needed before the first outside
contribution.** Dual licensing only works if RFDC can relicense every line.

## 5. What must never be open

The Designer decides; this is my proposed list.
- **URIEL's policies, training code and learned weights.** They live in argref, not RiftPhys, and
  stay out of Base.
- **URIEL's protocol producer, data-generation scenarios and closed-loop serving** (Enterprise in
  §2), and under option (b), the current choice, the scripted teachers as well.
- **The RiftForged game's own tuning and content,** and anything under RiftNet's or RiftForged's
  own licences.

**Patent caution, for the lawyer.** The repository is public, so everything in it was publicly
disclosed on its commit date:

| What | First public | 12 months after |
|---|---|---|
| `riftphys-bridge-uriel` | 2025-11-05 (543dfd1; under MIT from 3dc532e) | **Ran out 2026-11-05**, 11 days ago |
| The URIEL protocol and `riftphys-uriel` | 2026-10-10 | 2027-10-10 |
| The biped teacher | 2026-10-11 | 2027-10-11 |
| The F1 seam-tracking scenario and its spec | 2026-11-03 | 2027-11-03 |

- Canada and the US give the inventor 12 months after their own disclosure. Most of Europe gives
  none, so European novelty for everything above may already be lost.
- Whether anything is patentable, and by when, is for a patent lawyer, soon.
- **Apache-2.0's patent grant.** Licensing Base as MIT OR Apache-2.0 grants every user a licence
  to any RFDC patent claim that the Base code practises. Under option (b), the current choice,
  the teacher controllers and the URIEL crates stay outside Base, so the grant doesn't cover
  them. If (a) is ever chosen, it would cover them. The patent agent should see the final Base
  crate list (§2) before any licence is applied.
- Separately, making the repository (or the Enterprise crates) private before the split is the
  Designer's decision. I haven't done it and won't.

## 6. The Base licence (decided: permissive)

**The Designer chose "recommended permissives" on 2026-11-16.** The Bookkeeper reads that as
**MIT OR Apache-2.0**, the pair the 2025 readme used. The patent agent confirms it first.

**What follows for the tiers:**
- **Base is free to embed,** closed or open, at no charge. Studios and labs can adopt it freely.
- **Pro is sold on value,** not compelled by licence terms. Its case rests on:
  - the game layer (Bullet-compatible behaviour, RiftEngine integration);
  - the content pipeline;
  - the visual debugger;
  - networking;
  - support with updates.

  With a permissive Base, nothing obliges a closed user to buy it.
- **Enterprise is unchanged:** URIEL integration, closed-loop control, SLA, indemnity and private
  deployment.
- **Apache-2.0 carries an express patent grant** over whatever patent claims the Base code
  practises (§5). MIT alone has none. Offering both lets each user choose, but the Apache grant
  still binds RFDC for anyone who chooses Apache. With (b) chosen for now, the Base crate list in
  §2 is the one the patent agent reviews.
- **Dual licensing still works for Pro and Enterprise,** because RFDC holds every copyright (§4).
  A CLA is still needed before outside contributions, so that Pro can include them.

**Not open source:** BSL, FSL and PolyForm are source-available and shouldn't be described as
open.

**Practical steps once the Designer gives the word after the patent consult.** Each step is a
separately approved change. Until then, nothing is touched, including the malformed licence file
and the SPDX ids:
1. One root `LICENSE` per tier, or a `LICENSES/` folder in the REUSE layout.
2. Valid SPDX headers on every file: `MIT OR Apache-2.0` for Base files,
   `LicenseRef-RiftForged-Commercial` for Pro and Enterprise files.
3. Fix the three stale Cargo `license` fields.
4. Split the workspace: Base gets its own (which settles the feature-unification caveat); Pro and
   Enterprise go to a private repository or submodule.
5. Under option (b), the current choice: label the private gates in PARITY_SPEC, AT_REST,
   PRECISION and the JOINT_* specs, and cite the arm, biped and drone parity as verified
   privately.
6. Add a CLA to CONTRIBUTING.md.
7. Generate a third-party notices file with `cargo-about`.
8. Get a lawyer's review of all of it.

## 7. The r1 fact check (RiftPhys Reviewer, 2026-11-16) and what changed

1. **HIGH: the free binary didn't build from Base.** It is now `riftphys-reality`'s binaries
   only; `benchtests` moved to Pro.
2. **HIGH: Base's parity and regression evidence runs in `riftphys-uriel`.** §2 now gives options
   (a) and (b) and recommends (a).
3. **MEDIUM: Base is already CPU-only.** The wgpu claim is corrected, with the feature-unification
   caveat added.
4. **MEDIUM: the dependency counts.** Corrected to 445 / 418 / 259 / 159. Base's closure is 34
   crates, all permissive, and the 159 unverified crates are off the Base path.
5. **MEDIUM: the open period.** It has 11 commits and runs to 2026-03-13 (f3e10d5 and 89b0eed
   added). The readme's dual-licence sentence is now quoted.
6. **MEDIUM: v2.0 was misquoted.** It is now quoted exactly, as a retroactive claim and a lawyer
   point.
7. **MEDIUM: the Pro and Enterprise crates already exist in open history.** That is now stated in
   §1 and §2.
8. **MEDIUM: bridge-uriel's grace period.** It ran out 2026-11-05, now stated in the §5 table.
9. **LOW: ship calls and nits.** The calls were confirmed. PARITY_SPEC's plain "CC BY 4.0" lines
   and the published parameters in `reality/scenes` are noted.
10. **LOW: facts confirmed by the Reviewer.** The GitHub facts are marked as checked by `gh api`
    only.

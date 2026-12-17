# RiftPhys

> **A new version is coming soon, as open source.** It adds a joint solver for long robot limbs and a robotics package, and it will be published as a new, clean repository. This repository stays up in the meantime. Until the new release, the code here remains under its current licence ([license_proprietary.md](license_proprietary.md)).

**RiftPhys** is a deterministic 3D rigid-body physics engine written in Rust, with a C/C++ interface. It was built for authoritative game servers and rollback networking, and it is also tested against real robots.

Most of the code was written by AI coding agents under one human designer's direction. Each change was checked by tests and by a separate reviewing agent.

## What it does

- **The same result every time.** Given the same inputs, a simulation steps to the same bits, on any thread count. A hash at the end of every tick lets a client and a server confirm they agree.
- **Rigid bodies, contacts and joints.** Boxes, spheres, capsules, triangle meshes and heightfield terrain; hinges and other joints; friction and compliant (soft) contact.
- **Snapshot and rollback.** Save the exact state of every body and restore it later, for lag compensation and rollback.
- **Character controllers.** Capsule controllers with continuous collision detection and slope handling, exposed through the C interface.
- **A C interface** for C and C++ hosts (see [docs/ffi_c_abi.md](docs/ffi_c_abi.md)).

## What has been measured

All of these runs are reported in [docs/PARITY_SPEC.md](docs/PARITY_SPEC.md) and [docs/P4_PORTABLE_MATH_SPEC.md](docs/P4_PORTABLE_MATH_SPEC.md), with how they were run, and including the parts that failed.

**Windows and Linux agree to the bit.** The determinism check (`riftphys-detcheck`) runs a 200-box pile for 10,000 steps, six test scenes, two joint probes and 570 recorded cube tosses. All 27 of its checkpoints are identical on Windows (MSVC) and Linux (GNU), tested on two machines, in release builds. A WebAssembly build matches the same results in Node, Chromium, Edge and Firefox. This holds for the scenes the check covers, on x86-64; other platforms have not been tested.

**A real robot landing jumps.** Cassie is a two-legged robot. A public dataset from the DAIR Lab ([cassie_impact_dataset](https://github.com/DAIRLab/cassie_impact_dataset), BSD-3) records 22 of its jumps around the moment its feet hit the ground. Both RiftPhys and MuJoCo were fitted to the data and scored on jumps left out of each fit, at 240 steps a second:

| | RiftPhys | MuJoCo |
|---|---|---|
| Error on held-out jumps (lower is better) | **28.90** | 48.14 |

RiftPhys was closer on 20 of the 22 jumps. As a final check, both fits were frozen and run on 6 jumps that neither had seen, where RiftPhys scored 43.66 against MuJoCo's 84.73. **Caveat:** six jumps is a small sample, so that last margin is uncertain (95% interval −68 to −17). The data is not included here; the code that replays and scores it is in `crates/riftphys-reality` and `tools/parity`.

## Running the tests

You need a current stable Rust toolchain.

```sh
cargo test --release -p riftphys-world
cargo run --release -p riftphys-reality --bin riftphys-detcheck -- --out results.txt
```

Run the determinism check on two machines and compare the lines of `results.txt` below the header. They should be identical. Compare release builds only: one 240 Hz scene differs between debug and release on the same machine (an open issue).

Three older contact tests in `w1_contact_test` (T5, T5b and T5c) currently fail. They are known and recorded in the parity spec.

## Using it from C or C++

1. **Memory:** the Rust side owns its memory. Don't pass pointers to temporary data (for example a stack-allocated `std::vector`) into functions that keep them, such as `rphys_world_set_heightfield`.
2. **Zero-initialise structs** you pass in (for example `RPhysStepParams params{};`). Leftover stack data breaks determinism.
3. **Apply inputs on the same tick** on the client and the server.
4. **Indexing:** the interface uses 1-based handles, so 0 never refers to a valid object.

When linking the static library (`riftphys.lib`) into a Windows (MSVC) program, also link the system libraries Rust needs:

```cpp
#pragma comment(lib, "ws2_32.lib")
#pragma comment(lib, "userenv.lib")
#pragma comment(lib, "bcrypt.lib")
#pragma comment(lib, "advapi32.lib")
#pragma comment(lib, "ntdll.lib")
```

## Coming in the new version

- **A joint solver for long chains**, such as robot arms and legs, which solves a whole limb at once. It is off by default, so existing results do not change.
- **Robotics**, tested in simulation: a robot-arm comparison with MuJoCo, and a small rover that drives itself to a goal past obstacles over hills, using its own sensors. It reached the goal on 94 of 100 courses it had never seen.
- A clean repository and an open-source licence.

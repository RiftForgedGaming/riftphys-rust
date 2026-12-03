# Parity rerun on the libm probe: pass bar, set before running (2026-11-30, ~11:06)

**Build:** branch probe/libm-p4, which is 2913950 plus the libm swap, uncommitted. Release build, one core, one thread.

**The question:** the swap changes only the last bits of about a dozen maths calls. Do the quoted figures still hold, and do the frozen fits still apply?

## Cassie confirm (PARITY_SPEC 3.4n)

**Method:**
- `riftphys-cassie --confirm riftphys_240hz.json 240 OUT`: the frozen 61a5db0 fit, with no refit.
- Paired with the stored MuJoCo Euler confirm file by `cassie_confirm_pair.py`, the same as on 11-16 and 11-27.

**Pass, all four needed:**
1. 3.4n's own rule still holds: the mean difference is at most 2 SE.
2. "Better" still holds: the mean difference plus 2 SE is below 0.
3. RiftPhys is lower on all 6 jumps.
4. The RiftPhys main-line mean is within 1% of 43.66, so 43.22 to 44.10.

**What 4 decides:** if it holds, "43.66 against 84.73" can still be quoted. If it misses, the figure is restated from this run. The frozen fit still applies when 1 to 3 hold.

## Cubes, compliant contact, held out (PHYSICS_FIDELITY 2, D2)

**Method:** `riftphys-cube-toss --log cube_tosses.jsonl --fit --compliant --evals 350 --seed 2`, the same command as on 11-10 and 11-27.

**Pass, all three needed:**
1. **Held-out figures:** within ±0.2 of 14.0% position, ±0.2 of 16.9 degrees rotation, and ±0.01 of 0.28 e_q, as printed to that precision.
2. **D2 against Drake:** each figure stays no worse than Drake's 13.5 / 16.5 / 0.27 by more than 2 SE (1.16 / 2.2 / 0.063).
3. **Fitted parameters:** compared with the 11-27 fit (k 20068.109, d 2.97599, mu_s 0.69261, mu_k 0.18517).
   - Identical means the frozen fit applies unchanged.
   - Different means the refit is reported, and the frozen fit is also replayed on the held-out tosses, with the same bar as 1.

Both results are reported either way.

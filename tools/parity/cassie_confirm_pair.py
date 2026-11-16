"""The Cassie confirming run's pairing (week-start 2026-11-16, criteria set before the run and
approved by the Designer): per jump, RiftPhys minus MuJoCo on the 6 jumps P4 never fitted or scored
(04, 05, 25-28), both engines with their 22-jump in-sample fits frozen at 240 Hz; the standard
error of the mean difference by a paired bootstrap over the 6 (10,000 resamples, seed 1, as
cassie_pair.py); pass when the mean difference is at most 2 SE. Main line, then the sensitivity line.

    python -I tools/parity/cassie_confirm_pair.py RIFTPHYS.json MUJOCO.json
"""
import json
import sys

import numpy as np


def main():
    rift = {r["jump"]: r for r in json.load(open(sys.argv[1]))["jumps"]}
    ref_doc = json.load(open(sys.argv[2]))
    ref = {r["jump"]: r for r in ref_doc["jumps"]}
    jumps = sorted(rift)
    assert jumps == sorted(ref) == [4, 5, 25, 26, 27, 28], jumps
    print(f"confirming run, {len(jumps)} jumps {jumps}; reference MuJoCo {ref_doc['integrator']} {ref_doc['hz']} Hz")
    for key, label in (("main", "main line"), ("sensitivity", "sensitivity line")):
        d = np.array([rift[j][key] - ref[j][key] for j in jumps])
        rng = np.random.default_rng(1)
        boots = np.array([d[rng.integers(0, len(d), len(d))].mean() for _ in range(10000)])
        se = boots.std(ddof=1)
        lo, hi = np.percentile(boots, [2.5, 97.5])
        verdict = "no worse (pass)" if d.mean() <= 2 * se else "worse (fail)"
        better = "better" if d.mean() + 2 * se < 0 else ("level" if d.mean() <= 2 * se else "behind")
        jan = np.mean([x for j, x in zip(jumps, d) if j in (4, 5)])
        feb26 = np.mean([x for j, x in zip(jumps, d) if j >= 25])
        print(f"  {label}: RiftPhys {np.mean([rift[j][key] for j in jumps]):.2f}, MuJoCo {np.mean([ref[j][key] for j in jumps]):.2f}; "
              f"difference {d.mean():+.2f} (SE {se:.2f}, 95% [{lo:+.2f}, {hi:+.2f}]); {verdict}, {better}; "
              f"by day: Jan 27 (04, 05) {jan:+.2f}, Feb 26 (25-28) {feb26:+.2f}; RiftPhys lower on {int((d < 0).sum())} of {len(d)}")
        print("    per jump: " + ", ".join(f"{j}: {x:+.2f}" for j, x in zip(jumps, d)))


if __name__ == "__main__":
    main()

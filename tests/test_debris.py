"""Checks for bench/debris.py: the analytic tube integral against brute-force numerical integration, determinism
from the seed, and physics sanity (momentum carried, gravity, warhead scaling).

    python3 -I tests/test_debris.py
"""
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "bench"))
import debris  # noqa: E402

fails = []


def check(c, m):
    if not c:
        fails.append(m)


def numeric(o, d, a, b, s, zmax, n=20000, tmax=400.0):
    t = np.linspace(0, min(tmax, zmax), n)
    p = o[None, :] + t[:, None] * d[None, :]
    ab = b - a
    h = np.clip(((p - a) @ ab) / (ab @ ab), 0, 1)
    r2 = np.sum((p - (a + h[:, None] * ab)) ** 2, 1)
    # the analytic form is a Gaussian TUBE cut by an erf window, not rounded capsule ends: compare away from the ends
    return np.trapezoid(np.exp(-r2 / (s * s)), t)


rng = np.random.default_rng(3)
worst = 0.0
for k in range(60):
    o = np.zeros(3)
    a = rng.uniform(-30, 30, 3) + np.array([0, 0, 120.0])
    dirn = rng.normal(size=3); dirn /= np.linalg.norm(dirn)
    b = a + dirn * rng.uniform(20, 60)
    s = rng.uniform(0.5, 3.0)
    # aim the ray at a point in the middle part of the segment, slightly off-axis
    tgt = a + (b - a) * rng.uniform(0.3, 0.7) + rng.normal(size=3) * s * 0.7
    d = tgt / np.linalg.norm(tgt)
    zmax = 1e6 if k % 3 else float(np.linalg.norm(tgt)) + rng.uniform(-2 * s, 2 * s)
    I, _ = debris.tube_integral(o[None, :], d[None, :], a[None, :], b[None, :], np.array([s]), np.array([zmax]))
    ref = numeric(o, d, a, b, s, zmax)
    if ref > 0.05 * s:
        worst = max(worst, abs(I[0, 0] - ref) / ref)
check(worst < 0.08, "analytic tube integral off by %.1f%% (worst of 60 random rays)" % (worst * 100))

# blob integral vs numerical integration
worst_b = 0.0
for k in range(40):
    c = rng.uniform(-20, 20, 3) + np.array([0, 0, 150.0])
    R, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    sig = rng.uniform(1.0, 12.0, 3)
    M = R @ np.diag(1 / sig ** 2) @ R.T
    tgt = c + rng.normal(size=3) * sig.mean() * 0.6
    d = tgt / np.linalg.norm(tgt)
    zmax = 1e6 if k % 2 else float(np.linalg.norm(tgt)) + rng.uniform(-sig.min(), sig.min())
    I, _ = debris.blob_integral(np.zeros((1, 3)), d[None, :], c[None, :], M[None, :, :], np.array([zmax]))
    t = np.linspace(0, min(zmax, 400.0), 40000)
    x = t[:, None] * d[None, :] - c[None, :]
    ref = np.trapezoid(np.exp(-np.einsum("ni,ij,nj->n", x, M, x)), t)
    if ref > 1e-3:
        worst_b = max(worst_b, abs(I[0, 0] - ref) / ref)
check(worst_b < 0.01, "analytic blob integral off by %.2f%%" % (worst_b * 100))

cfg = debris.load_config()
shot = dict(pos=[0.0, 5000.0, 0.0], vel=[700.0, -120.0, 100.0], kg=60.8, weapon="AIM_54A_Mk47", seed=42)
S1, S2 = debris.simulate(shot, cfg), debris.simulate(shot, cfg)
p1, m1, m2 = S1.pieces, S1.meta, S2.meta
check(m1 == m2 and all(np.array_equal(a.p, b.p) for a, b in zip(p1, S2.pieces)), "same seed must give the same debris")
p3 = debris.simulate(dict(shot, seed=43), cfg).pieces
check(not all(len(a.p) == len(b.p) and np.allclose(a.p, b.p) for a, b in zip(p1, p3)), "a different seed must differ")
check(m1["missile"] == "AIM-54" and m1["type"] == "continuous_rod", "AIM_54A_Mk47 must be the AIM-54 rod entry: %s" % m1)
# chunks carry the missile's momentum forward; everything falls eventually
V = np.array(shot["vel"]); u = V / np.linalg.norm(V)
for pc in p1:
    if pc.kind == "chunk" and len(pc.t) > 10:
        disp = pc.p[10] - pc.p[0]
        check(disp @ u > 0, "a chunk did not move with the missile")
        v_end = (pc.p[-1] - pc.p[-2]) / (pc.t[-1] - pc.t[-2])
        check(np.linalg.norm(v_end) < np.linalg.norm(V), "drag did not slow a chunk")
# a bigger warhead throws more sparks
big = debris.simulate(dict(shot, weapon="SA5B55", kg=133.0), cfg).meta
small = debris.simulate(dict(shot, weapon="P_27TE", kg=15.6), cfg).meta
check(big["sparks"] > small["sparks"], "SA-10 should throw more sparks than R-27 (%d vs %d)" % (big["sparks"], small["sparks"]))

# continuous rod: a ring of rods, the smoke disc and the column; no baked cloud. Blast-frag: none of those.
R73 = debris.simulate(dict(shot, weapon="P_73", kg=7.4), cfg)
check(R73.meta["type"] == "continuous_rod" and R73.meta["rods"] > 10, "R-73 must be a rod warhead: %s" % R73.meta)
tb, bl = debris.primitives(R73, 0.5)
check(bl is not None and len(bl["c"]) >= 10, "rod warhead: no smoke disc at 0.5 s")
ring = [p for p in R73.pieces if p.kind == "rod"]
# the ring lies in the plane perpendicular to the missile axis (relative to the carried centre)
cen = np.mean([q.p[3] for q in ring], 0)
off = np.array([q.p[3] for q in ring]) - cen
check(np.abs(off @ R73.axis).max() < 0.1 * np.linalg.norm(off, axis=1).max(), "rod ring is not perpendicular to the missile axis")
check(debris.simulate(dict(shot, weapon="AIM_120C"), cfg).disc is None, "AIM-120 (blast-frag) must not get a rod disc")
# same warhead family, larger warhead: the AIM-54's rod disc is bigger than the R-73's
A54 = debris.simulate(shot, cfg)
check(A54.disc is not None and A54.disc["R"] > 1.5 * R73.disc["R"], "AIM-54 rod disc should be much larger than the R-73's")
# stretch (lead 2026-11-24): at detonation the disc's slices coincide; later they spread far along the flight path
def axial_spread(S, age):
    _, bl = debris.primitives(S, age)
    sm = bl["rho"] > 0
    proj = (bl["c"][sm] - S.p0) @ S.axis
    return proj.max() - proj.min()
early, late = axial_spread(R73, 0.01), axial_spread(R73, 2.0)
check(early < 15.0 and late > 100.0, "rod smoke must stretch along the path: %.1f m at 0.01 s, %.1f m at 2 s" % (early, late))
# billows: smoke blobs are clusters (not one smooth shape per element)
_, b1 = debris.primitives(R73, 0.3)   # still dense at 0.3 s: the sunlit side must be clearly brighter than the buried side
check(len(b1["c"]) >= 8 * 10, "billow clusters missing (%d blobs)" % len(b1["c"]))
# self-shadow: a buried puff is darker than the cloud's sunlit side
lum = b1["col"][b1["rho"] > 0].sum(1)
check(lum.max() > 1.5 * lum.min(), "no self-shadowing across the cloud (lum %.3f..%.3f)" % (lum.min(), lum.max()))

# blast-frag / HE-frag: analytic blast ball (no baked cloud), stretched along the path like the rod disc
A120 = debris.simulate(dict(shot, weapon="AIM_120C", kg=22.0), cfg)
check(A120.meta["ball"], "AIM-120 must use the analytic blast ball: %s" % A120.meta)
check(axial_spread(A120, 0.01) < 15.0 and axial_spread(A120, 2.0) > 80.0, "blast ball must stretch along the path")
# debris variety: chunks of one shot leave with clearly different speeds (heavy keep going, light stop)
ch = [p for p in debris.simulate(dict(shot, weapon="SA5B55", kg=133.0, seed=5), cfg).pieces if p.kind == "chunk"]
sp = [np.linalg.norm(p.p[min(5, len(p.p) - 1)] - p.p[0]) / p.t[min(5, len(p.t) - 1)] for p in ch]
check(max(sp) > 1.6 * min(sp), "burning pieces all leave at similar speeds (%.0f..%.0f m/s)" % (min(sp), max(sp)))

# shading: the analytic composite is finite and in range
col, tr, dep = debris.shade(np.zeros((5, 3)), np.tile([0.0, 0.0, 1.0], (5, 1)), np.full(5, 1e6), tb, bl)
check(np.all(np.isfinite(col)) and np.all((tr >= 0) & (tr <= 1)), "shade produced invalid values")

print("\n".join("FAIL " + f for f in fails) or "debris OK (tube integral worst %.2f%%, blob integral worst %.3f%%)" % (worst * 100, worst_b * 100))
sys.exit(1 if fails else 0)

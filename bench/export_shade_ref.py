"""Exports a fixed set of primitives (an R-73 and an AIM-120 at several ages) plus the bench's shading of chosen
rays, so the C++ port's shade() (== the GPU shader's maths) can be checked against the Python bench exactly.

    python3 -I bench/export_shade_ref.py  -> addon/tests/data/shade_ref.json
"""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import debris  # noqa: E402

cfg = debris.load_config()
cases = []
rng = np.random.default_rng(11)
for weapon, kg, vel, age in (("P_73", 7.4, [480, -110, 360], 0.04), ("P_73", 7.4, [480, -110, 360], 0.8),
                             ("AIM_120C", 22.0, [700, -100, 500], 0.12), ("AIM_120C", 22.0, [700, -100, 500], 2.0)):
    S = debris.simulate(dict(pos=[0.0, 5000.0, 0.0], vel=vel, kg=kg, weapon=weapon, seed=3), cfg)
    tb, bl = debris.primitives(S, age)
    cam = np.array([60.0, 5030.0, -250.0])
    target = S.p0 + debris.carry(np.array(vel, float), age, 0.3)
    rays, exp = [], []
    for k in range(48):
        aim = target + rng.normal(size=3) * 12.0
        d = (aim - cam) / np.linalg.norm(aim - cam)
        z = 1e7 if k % 4 else float(np.linalg.norm(aim - cam)) * rng.uniform(0.9, 1.1)
        c, t, dep = debris.shade(cam[None, :], d[None, :], np.array([z]), tb, bl)
        rays.append(dict(d=d.tolist(), z=z)); exp.append(dict(col=c[0].tolist(), trans=float(t[0])))
    cases.append(dict(weapon=weapon, age=age, cam=cam.tolist(),
                      tubes=[dict(a=a.tolist(), b=b.tolist(), s=float(s), rho=float(r), col=c.tolist(), em=e.tolist())
                             for a, b, s, r, c, e in zip(tb["a"], tb["b"], tb["s"], tb["rho"], tb["col"], tb["em"])] if tb else [],
                      blobs=[dict(c=c.tolist(), M=M.tolist(), rho=float(r), col=col.tolist(), em=e.tolist())
                             for c, M, r, col, e in zip(bl["c"], bl["M"], bl["rho"], bl["col"], bl["em"])] if bl else [],
                      rays=rays, expected=exp))
out = os.path.join(debris.ROOT, "addon", "tests", "data", "shade_ref.json")
json.dump(dict(cases=cases), open(out, "w"))
print("wrote %s (%d cases, %d rays)" % (out, len(cases), sum(len(c["rays"]) for c in cases)))

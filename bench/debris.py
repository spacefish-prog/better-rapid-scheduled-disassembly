"""Missile break-up for the bench: physics from config/impacts.json, drawn analytically (no ray-march steps, no grain).

Everything is built from two soft primitives whose optical depth along a ray has a closed form:
  tube   Gaussian tube around a segment a..b (radius sigma): smoke trails, glowing streaks, the rod ring
         tau = rho * sqrt(pi) * sigma / sin(theta) * exp(-D^2 / sigma^2), cut to the segment and the scene depth by erf windows
  blob   anisotropic Gaussian ellipsoid: smoke puffs, the continuous-rod smoke disc, the fireball column
         tau = rho * sqrt(pi / a) / 2 * exp(-(c - b^2 / a)) * [erf(...)] with a = d'Md, b = d'M(o-c0), c = (o-c0)'M(o-c0)
Emission (glow) integrates the same way and is soft-saturated at the end, so a hot core never clips to flat white.

simulate(shot, cfg) -> Shot (pieces + rod features), deterministic from shot["seed"].
primitives(shot, age) -> tubes, blobs for that age.
"""
import json
import math
import os

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(ROOT, "config", "impacts.json")
G = np.array([0.0, -9.81, 0.0])  # DCS world: y up
HOT = np.array([1.0, 0.42, 0.10])
WHITE = np.array([1.0, 0.85, 0.55])


def load_config(path=CONFIG):
    return json.load(open(path))


def missile_entry(cfg, weapon_name):
    for key, m in cfg["missiles"].items():
        if any(p in weapon_name for p in m["match"]):
            return key, m
    return None, None


def _erf(x):
    # Abramowitz-Stegun 7.1.26 (|error| < 1.5e-7), vectorised
    s = np.sign(x)
    x = np.abs(x)
    t = 1.0 / (1.0 + 0.3275911 * x)
    y = 1.0 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * np.exp(-x * x)
    return s * y


class Piece:
    def __init__(self, kind):
        self.kind = kind
        self.t, self.p = None, None
        self.life = self.burn = self.smoke_s = 0.0
        self.smoke = self.glow = 0.0
        self.width, self.head_w, self.r0, self.grow = 0.15, 0.35, 0.5, 0.5
        self.ring = -1  # continuous rod: index along the ring


class Shot:
    pass


def _integrate(p0, v0, drag, t_end, dt=1.0 / 120.0, keep_every=2):
    n = int(math.ceil(t_end / dt))
    ts, ps = [], []
    p, v = p0.copy(), v0.copy()
    for i in range(n + 1):
        if i % keep_every == 0 or i == n:
            ts.append(i * dt)
            ps.append(p.copy())
        sv = np.linalg.norm(v)
        v = v + (G - drag * sv * v) * dt
        p = p + v * dt
    return np.array(ts), np.array(ps)


def carry(V, t, tau):
    """Displacement of something born at missile speed that the air stops with time constant tau."""
    return V * tau * (1.0 - math.exp(-t / tau))


def simulate(shot, cfg, t_max=20.0):
    """shot: pos (world), vel (world m/s), kg (DCS warhead mass), weapon (DCS type name), seed."""
    key, m = missile_entry(cfg, shot["weapon"])
    wtype = m["type"] if m else "blast_frag"
    wt = cfg["warhead_types"][wtype]
    kg = shot["kg"] * (cfg["a2a_kg_factor"] if (m and m.get("a2a")) else 1.0)
    scale = (max(kg, 0.1) / cfg["ref_kg"]) ** (1.0 / 3.0)
    rng = np.random.default_rng(shot["seed"])
    V = np.asarray(shot["vel"], float)
    speed = float(np.linalg.norm(V))
    axis = V / max(speed, 1e-6)
    tmp = np.array([0.0, 1.0, 0.0]) if abs(axis[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    e1 = np.cross(axis, tmp); e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    # the warhead does not sit symmetric: each shot gets its own slight roll of the pattern
    roll = rng.uniform(0, 2 * math.pi)
    U = lambda r: rng.uniform(r[0], r[1]) if isinstance(r, (list, tuple)) else r
    p0 = np.asarray(shot["pos"], float)
    S = Shot()
    S.cfg, S.key, S.type, S.kg, S.scale, S.V, S.axis, S.e1, S.e2, S.p0 = cfg, key, wtype, kg, scale, V, axis, e1, e2, p0
    S.pieces = []

    sp = wt["sparks"]
    for _ in range(int(round(U(sp["count"]) * scale ** 1.5))):
        phi = rng.uniform(0, 2 * math.pi) + roll
        tilt = math.radians(rng.normal(0, sp["spread_deg"]))
        d = math.cos(tilt) * (math.cos(phi) * e1 + math.sin(phi) * e2) + math.sin(tilt) * axis
        pc = Piece("spark")
        pc.life = U(sp["life_s"])
        pc.glow, pc.width = sp["glow"], sp["width_m"] * scale
        pc.t, pc.p = _integrate(p0, V + d * U(sp["speed_ms"]), sp["drag"], min(pc.life, t_max))
        S.pieces.append(pc)

    if "ring" in wt:  # continuous rod: one ring of pieces in the plane perpendicular to the axis
        rg = wt["ring"]
        n = int(round(U(rg["pieces"])))
        vr = U(rg["speed_ms"])
        S.ring_break = U(rg["break_radius_m"]) * scale
        S.ring_break_t = S.ring_break / vr
        tilt0 = math.radians(rng.normal(0, rg["spread_deg"]))
        for i in range(n):
            phi = roll + 2 * math.pi * i / n + rng.normal(0, 0.02)
            tilt = tilt0 + math.radians(rng.normal(0, rg["spread_deg"] * 0.3))
            d = math.cos(tilt) * (math.cos(phi) * e1 + math.sin(phi) * e2) + math.sin(tilt) * axis
            pc = Piece("rod")
            pc.ring = i
            pc.life = U(rg["life_s"])
            pc.glow, pc.width = rg["glow"], rg["width_m"] * scale
            pc.t, pc.p = _integrate(p0, V * rg["inherit"] + d * vr * rng.uniform(0.97, 1.03), 0.004, min(pc.life, t_max))
            S.pieces.append(pc)
        S.ring_n = n
    else:
        S.ring_n = 0

    ch = wt["chunks"]
    for _ in range(int(round(U(ch["count"])))):
        dirr = rng.normal(size=3); dirr /= np.linalg.norm(dirr)
        pc = Piece("chunk")
        pc.burn = U(ch["burn_s"])
        pc.smoke_s = U(ch["smoke_s"])
        pc.smoke, pc.glow = ch["smoke"], ch["glow"]
        pc.r0, pc.grow = ch["trail_r0_m"] * scale, ch["trail_grow_m_per_s"] * scale
        pc.head_w = ch.get("head_width_m", 0.35) * scale
        heavy = rng.uniform(0, 1) ** 0.8                    # 1 = heavy section, 0 = light scrap
        lerp = lambda r, k: r[0] + (r[1] - r[0]) * k if isinstance(r, (list, tuple)) else r
        inh, drg = lerp(ch["inherit"], heavy), lerp(ch["drag"], 1.0 - heavy)
        pc.t, pc.p = _integrate(p0, V * inh + dirr * U(ch["eject_ms"]) * scale, drg / scale, min(pc.burn, t_max))
        pc.spin = rng.uniform(0, 100)
        pc.wig = U(ch.get("wiggle_m_per_s", [0.8, 0.8]))
        pc.wig_f = U(ch.get("wiggle_freq", [0.11, 0.11]))
        S.pieces.append(pc)

    S.disc = None
    if "disc" in wt:
        dc = wt["disc"]
        S.disc = dict(R=U(dc["radius_m"]) * scale, rise=dc["rise_s"], grow=dc["grow_m_per_s"] * scale,
                      th=dc["thickness_m"] * scale, rho=dc["density"], life=U(dc["life_s"]), carry=dc["carry_s"],
                      n=dc["blobs"], jitter=rng.uniform(0.75, 1.25, dc["blobs"]), roll=roll)
    S.ball = None
    if "ball" in wt:
        b = wt["ball"]
        S.ball = dict(R=U(b["radius_m"]) * scale, rise=b["rise_s"], grow=b["grow_m_per_s"] * scale, rho=b["density"],
                      life=U(b["life_s"]), burn=U(b["burn_s"]) * scale ** 0.5, glow=b["glow"], lumps=b["lumps"],
                      spread=b["lump_spread"], stretch=b["stretch"],
                      lump_off=rng.normal(size=(64, 3)), lump_sz=rng.uniform(0.7, 1.3, 64))
    S.column = None
    if "column" in wt:
        co = wt["column"]
        S.column = dict(L=U(co["length_m"]) * scale, r=co["radius_m"] * scale, glow=co["glow"], burn=co["burn_s"],
                        smoke=co["smoke_s"], rho=co["density"], carry=co["carry_s"])
    bl = cfg.get("billow", {})
    S.billow_off = rng.normal(size=(8192, 3))
    S.billow_sz = rng.uniform(*bl.get("size", [0.35, 0.65]), size=8192)
    S.trail_phase = rng.uniform(0, 2 * math.pi, size=(64, 4))
    if S.disc is not None:
        S.disc["stretch"] = wt["disc"].get("stretch")
    if S.column is not None:
        S.column["stretch"] = wt["column"].get("stretch")
    fl = wt.get("flash")
    S.flash = dict(R=fl["radius_m"] * scale, grow=fl["grow_m"] * scale, glow=fl["glow"], decay=fl["decay_s"] * scale ** 0.5) if fl else None
    S.meta = dict(missile=key, type=wtype, kg_drawn=round(kg, 2), scale=round(scale, 3),
                  sparks=sum(pc.kind == "spark" for pc in S.pieces), rods=S.ring_n,
                  chunks=sum(pc.kind == "chunk" for pc in S.pieces),
                  ball=S.ball is not None)
    return S


def _at(pc, t):
    return np.array([np.interp(t, pc.t, pc.p[:, k]) for k in range(3)])


def primitives(S, age):
    """Tubes (a, b, sigma, rho, colour_for_smoke, emission) and blobs (centre, M, rho, colour, emission) at this age."""
    cfg = S.cfg
    ex = cfg.get("exposure_s", 0.0125)
    L = cfg["light"]
    lit = lambda alb: np.array(alb) * (np.array(L["sun"]) * 0.6 + np.array(L["sky"]) * 0.9)
    smoke_c, soot_c = lit(L["smoke_albedo"]), lit(L["soot_albedo"])
    T = dict(a=[], b=[], s=[], rho=[], col=[], em=[])
    Bl = dict(c=[], M=[], rho=[], alb=[], em=[])
    bcfg = cfg.get("billow", {})
    K = int(bcfg.get("puffs", 1))
    counter = [0]

    def tube(a, b, s, rho, col, em):
        T["a"].append(a); T["b"].append(b); T["s"].append(s); T["rho"].append(rho); T["col"].append(col); T["em"].append(em)

    def blob(c, axes, sig, rho, alb, em, billow=True):
        """One soft element; with billow, a seeded cluster of K smaller puffs (same total smoke and light)."""
        R = np.array(axes).T
        sig = np.asarray(sig, float)
        n = K if (billow and K > 1) else 1
        idx = counter[0]
        counter[0] += n
        for j in range(n):
            if n == 1:
                cj, sj, kj = c, sig, 1.0
            else:
                o = S.billow_off[(idx + j) % len(S.billow_off)]
                sz = S.billow_sz[(idx + j) % len(S.billow_sz)]
                spread = bcfg.get("spread", 0.6) * (1.0 + bcfg.get("drift_per_s", 0.12) * age)
                cj = c + R @ (o * sig * spread)
                sj = sig * sz
                kj = 1.0 / (n * sz ** 3)          # conserve the integral: rho * prod(sigma)
            M = R @ np.diag(1.0 / np.square(sj)) @ R.T
            Bl["c"].append(cj); Bl["M"].append(M); Bl["rho"].append(rho * kj); Bl["alb"].append(np.asarray(alb, float)); Bl["em"].append(np.asarray(em, float) * kj)

    rods = sorted([pc for pc in S.pieces if pc.kind == "rod"], key=lambda p: p.ring)
    if rods and age <= max(p.life for p in rods):
        pts = [_at(pc, age) for pc in rods]
        fade = max(0.0, 1.0 - age / np.mean([p.life for p in rods])) ** 1.2
        if age < S.ring_break_t:   # still one continuous ring: connect neighbours
            for i in range(len(pts)):
                tube(pts[i], pts[(i + 1) % len(pts)], rods[i].width, 0.0, np.zeros(3), WHITE * rods[i].glow * 1.5)
        else:                      # broken: each piece a short motion streak
            for pc, p in zip(rods, pts):
                if age <= pc.life:
                    tube(_at(pc, max(0.0, age - ex)), p, pc.width, 0.0, np.zeros(3), (WHITE * 0.6 + HOT * 0.4) * pc.glow * fade)

    for pc in S.pieces:
        if pc.kind == "spark" and age <= pc.life:
            k = age / pc.life
            tube(_at(pc, max(0.0, age - ex)), _at(pc, age), pc.width, 0.0, np.zeros(3),
                 ((WHITE * 0.6 + HOT * 0.4) * (1 - k) + HOT * k) * pc.glow * (1 - k) ** 1.5)
        elif pc.kind == "chunk":
            lay = np.nonzero(pc.t <= min(age, pc.burn))[0]
            ph = S.trail_phase[int(pc.spin) % len(S.trail_phase)]

            def wander(i):
                # older smoke drifts sideways (turbulence) and rises a little
                since_i = max(0.0, age - pc.t[i])
                f = pc.wig_f
                w = since_i * np.array([pc.wig * math.sin(f * i + ph[0]), 0.4 * pc.wig * math.sin(0.65 * f * i + ph[1]) + 0.3,
                                        pc.wig * math.cos(1.2 * f * i + ph[2])])
                return pc.p[i] + w

            for i0, i1 in zip(lay[:-1:3], lay[3::3]):  # coarser polyline: segments of ~25 ms
                since = age - 0.5 * (pc.t[i0] + pc.t[i1])
                if since > pc.smoke_s:
                    continue
                r = pc.r0 + pc.grow * since
                dens = pc.smoke * (pc.r0 / r) ** 2 * (1.0 - since / pc.smoke_s) ** 1.5 / max(pc.r0, 0.2)
                dens *= 0.45 + 1.1 * (0.5 + 0.5 * math.sin(0.37 * i0 + ph[3])) ** 2   # puffs along the trail
                # fresh smoke near the burning head is darker (soot), older smoke greys out
                g = min(1.0, since / 3.0)
                tube(wander(i0), wander(i1), r, dens, soot_c * (1 - g) + smoke_c * g, np.zeros(3))
            if age <= pc.burn:
                flick = 0.8 + 0.2 * math.sin(age * 37.0 + pc.spin)
                tube(_at(pc, max(0.0, age - ex)), _at(pc, age), pc.head_w, 0.0, np.zeros(3),
                     HOT * pc.glow * flick * (1.0 - 0.6 * age / pc.burn))

    soot_a, smoke_a = np.array(L["soot_albedo"]), np.array(L["smoke_albedo"])
    if S.disc and age <= S.disc["life"]:
        d = S.disc
        st = d.get("stretch") or {"slices": 1, "tau_s": [d["carry"], d["carry"]], "neck": 0.0, "ring_blobs": d["n"]}
        n_sl = st["slices"]
        k_age = age / d["life"]
        fade = (1.0 - k_age) ** 1.5
        r_open = d["R"] * (1.0 - math.exp(-age / d["rise"])) + d["grow"] * age
        cs = []
        for i in range(n_sl):
            k = i / max(n_sl - 1, 1)                          # 0 = rear (stops first) .. 1 = front
            tau = math.exp(math.log(st["tau_s"][0]) * (1 - k) + math.log(st["tau_s"][1]) * k)
            cs.append(S.p0 + carry(S.V, age, tau) + np.array([0.0, 0.6 * age, 0.0]))
        for i in range(n_sl):
            k = i / max(n_sl - 1, 1)
            gap = np.linalg.norm(cs[min(i + 1, n_sl - 1)] - cs[max(i - 1, 0)]) * 0.5
            r = max(r_open * (1.0 - st["neck"] * k * (1.0 - math.exp(-age / 0.2))), 0.3 * d["R"] * min(1.0, age / d["rise"] + 0.05))
            ax_s = max(d["th"] + 0.5 * d["grow"] * age, 0.6 * gap)
            # each slice carries 1/n of the soot; its peak density falls as it spreads (radius^2 x axial length)
            rho = d["rho"] * (d["R"] ** 2 * d["th"]) / (max(r, 0.3) ** 2 * ax_s) / n_sl * fade * (1.0 - 0.45 * k)
            m = st["ring_blobs"]
            for j in range(m):
                phi = d["roll"] + 2 * math.pi * j / m + 0.37 * i
                radial = math.cos(phi) * S.e1 + math.sin(phi) * S.e2
                tang = np.cross(S.axis, radial)
                sz = d["jitter"][(i * m + j) % len(d["jitter"])]
                blob(cs[i] + radial * r * 0.8, [radial, tang, S.axis], [r * 0.32 * sz, r * 0.38 * sz, ax_s], rho * sz, soot_a, np.zeros(3))
            blob(cs[i], [S.e1, S.e2, S.axis], [r * 0.6, r * 0.6, ax_s * 0.8], rho * 0.6, soot_a, np.zeros(3))

    if S.ball and age <= S.ball["life"]:
        b = S.ball
        st = b["stretch"]
        n_sl = st["slices"]
        fade = (1.0 - age / b["life"]) ** 1.5
        r_open = b["R"] * (1.0 - math.exp(-age / b["rise"])) + b["grow"] * age
        hot = max(0.0, 1.0 - age / b["burn"])
        cool = WHITE * hot + HOT * (1 - hot) * np.array([1.0, 0.75 * hot + 0.25, 0.5 * hot + 0.2])
        cs = []
        for i in range(n_sl):
            k = i / max(n_sl - 1, 1)
            tau = math.exp(math.log(st["tau_s"][0]) * (1 - k) + math.log(st["tau_s"][1]) * k)
            cs.append(S.p0 + carry(S.V, age, tau) + np.array([0.0, 0.8 * age, 0.0]))
        for i in range(n_sl):
            k = i / max(n_sl - 1, 1)
            gap = np.linalg.norm(cs[min(i + 1, n_sl - 1)] - cs[max(i - 1, 0)]) * 0.5
            r = max(r_open * (1.0 - st["neck"] * k * (1.0 - math.exp(-age / 0.2))), 0.25 * b["R"] * min(1.0, age / b["rise"] + 0.1))
            ax_s = max(r * 0.85, 0.6 * gap)
            rho = b["rho"] * b["R"] ** 3 / (r * r * ax_s) / n_sl * fade * (1.0 - 0.4 * k) * (1.0 - hot) ** 0.5
            em = cool * b["glow"] * hot ** 1.3 / n_sl / max(r / b["R"], 0.5)
            for j in range(b["lumps"]):  # a few lumps per slice: an irregular ball, not a sphere
                o = b["lump_off"][(i * b["lumps"] + j) % 64] * r * b["spread"]
                sz = b["lump_sz"][(i * b["lumps"] + j) % 64]
                blob(cs[i] + o, [S.e1, S.e2, S.axis], [r * 0.6 * sz, r * 0.6 * sz, ax_s * 0.6 * sz],
                     rho * sz / b["lumps"] * 3.0, soot_a * (1 - 0.3 * k) + smoke_a * 0.3 * k, em / b["lumps"])

    if S.column and age <= S.column["smoke"]:
        co = S.column
        st = co.get("stretch") or {"slices": 1, "tau_s": [co["carry"], co["carry"]]}
        n_sl = st["slices"]
        hot = max(0.0, 1.0 - age / co["burn"])
        Lc = co["L"] * (0.4 + 0.6 * (1 - math.exp(-age / 0.08)))
        rr = co["r"] * (0.6 + 0.4 * (1 - math.exp(-age / 0.1))) + 0.4 * age
        k_age = age / co["smoke"]
        for i in range(n_sl):
            k = i / max(n_sl - 1, 1)
            tau = math.exp(math.log(st["tau_s"][0]) * (1 - k) + math.log(st["tau_s"][1]) * k)
            c = S.p0 + carry(S.V, age, tau)
            blob(c, [S.e1, S.e2, S.axis], [rr * (1 - 0.4 * k), rr * (1 - 0.4 * k), Lc * 0.5 / n_sl ** 0.5],
                 co["rho"] * (1 - k_age) ** 1.5 * (1 - hot) / n_sl, soot_a,
                 (WHITE * hot + HOT * (1 - hot)) * co["glow"] * hot ** 1.5 / n_sl)

    if S.flash and age <= 8 * S.flash["decay"]:
        f = S.flash
        c = S.p0 + carry(S.V, age, 0.4)
        r = f["R"] + f["grow"] * (1 - math.exp(-age / f["decay"]))
        e = math.exp(-age / f["decay"])
        blob(c, [S.e1, S.e2, S.axis], [r, r, r * 1.3], 0.0, np.zeros(3), (WHITE * e + HOT * (1 - e)) * f["glow"] * e / max(r, 1.0))

    tubes = {k: np.array(v) for k, v in T.items()} if T["a"] else None
    blobs = None
    if Bl["c"]:
        blobs = {k: np.array(v) for k, v in Bl.items()}
        blobs["col"] = light_blobs(blobs, L)
    return tubes, blobs


def sun_vector(L):
    sd = L.get("sun_dir_deg", {"azimuth": 120.0, "elevation": 35.0})
    az, el = math.radians(sd["azimuth"]), math.radians(sd["elevation"])
    return np.array([math.cos(el) * math.cos(az), math.sin(el), math.cos(el) * math.sin(az)])  # DCS x north, y up, z east


def light_blobs(blobs, L):
    """Per-blob radiance: albedo x (sun through all the smoke between this blob and the sun + sky light, dimmed by
    how buried the blob is). The sun's optical depth is the same closed-form blob integral, from each blob's centre."""
    c = blobs["c"]
    n = len(c)
    sun = sun_vector(L)
    smoke = blobs["rho"] > 0
    tau_s = np.zeros(n)
    if smoke.any():
        I, _ = blob_integral(c, np.tile(sun, (n, 1)), c[smoke], blobs["M"][smoke], np.full(n, 1e7))
        tau_s = I @ blobs["rho"][smoke]
        I2, _ = blob_integral(c, np.tile(-sun, (n, 1)), c[smoke], blobs["M"][smoke], np.full(n, 1e7))
        tau_b = I2 @ blobs["rho"][smoke]              # toward the far side: how deep inside the cloud it sits
    else:
        tau_b = np.zeros(n)
    sunlight = np.array(L["sun"])[None, :] * (np.exp(-tau_s) * 0.8 + 0.2 * np.exp(-0.25 * tau_s))[:, None]
    skylight = np.array(L["sky"])[None, :] * (0.35 + 0.65 * np.exp(-0.35 * (tau_s + tau_b) * 0.5))[:, None]
    return blobs["alb"] * (sunlight + skylight)


def footprint(tubes, blobs, cam_pos, px_angle, min_px):
    """Widen primitives narrower than min_px pixels at their distance, conserving smoke and light per metre
    (density and emission scale by old/new width): sub-pixel streaks stay visible and do not flicker."""
    if tubes is not None:
        mid = 0.5 * (tubes["a"] + tubes["b"])
        smin = np.linalg.norm(mid - cam_pos, axis=1) * px_angle * min_px
        k = np.where(tubes["s"] < smin, tubes["s"] / np.maximum(smin, 1e-9), 1.0)
        tubes = dict(tubes, s=np.maximum(tubes["s"], smin), rho=tubes["rho"] * k, em=tubes["em"] * k[:, None])
    if blobs is not None:
        smin = np.linalg.norm(blobs["c"] - cam_pos, axis=1) * px_angle * min_px
        Ms, ks = [], []
        for M, sm in zip(blobs["M"], smin):
            w, V = np.linalg.eigh(M)
            sig = 1.0 / np.sqrt(w)
            sig2 = np.maximum(sig, sm)
            Ms.append(V @ np.diag(1.0 / sig2 ** 2) @ V.T)
            ks.append(float(np.min(sig / sig2)))  # thinnest widened axis sets the density / glow reduction
        k = np.array(ks)
        blobs = dict(blobs, M=np.array(Ms), rho=blobs["rho"] * k, em=blobs["em"] * k[:, None])
    return tubes, blobs


def tube_integral(o, d, a, b, s, zmax):
    """Rays o + t d (d unit, (N,3)) against segments a..b (M,3), Gaussian radius s (M,): (N, M) integral of
    exp(-r^2/s^2) dt and (N, M) distance of closest approach along the ray."""
    ax = b - a
    L = np.maximum(np.linalg.norm(ax, axis=1), 1e-6)
    u = ax / L[:, None]
    w0 = a[None, :, :] - o[:, None, :]
    du = d @ u.T
    sin2 = np.maximum(1.0 - du * du, 1e-6)
    wd = np.einsum("nmk,nk->nm", w0, d)
    wu = np.einsum("nmk,mk->nm", w0, u)
    t_r = (wd - du * wu) / sin2
    s_l = (du * wd - wu) / sin2
    D2 = np.maximum(np.einsum("nmk,nmk->nm", w0, w0) - wd * t_r + wu * s_l, 0.0)
    sig = s[None, :]
    sin = np.sqrt(sin2)
    full = math.sqrt(math.pi) * sig / sin * np.exp(-D2 / (sig * sig))
    wa = sig * np.maximum(np.abs(du), 1e-3) / sin + 1e-6
    # free ends (the bench has no joints) fade over the tube's radius (impacts_sim.hpp tube_end_w, the project lead
    # 2026-12-18: "our smoke ends with a hard square edge")
    je = sig
    we = np.sqrt(wa * wa + je * je)
    win = 0.5 * (_erf((L[None, :] - s_l) / we) - _erf((0.0 - s_l) / we))
    full = np.minimum(full * np.clip(win, 0, 1), L[None, :] + 2 * sig + 2 * je)
    wz = sig / sin + 1e-6
    occl = 0.5 * (1 + _erf((zmax[:, None] - t_r) / wz)) * 0.5 * (1 + _erf(t_r / wz))
    I = full * occl
    tc = t_r
    # a ray nearly along the tube: the smoke summed along the ray at 9 points (impacts_sim.hpp tube_integral, the
    # project lead 2026-12-18: "psychadelic double concentric ring fields")
    near = sin < 0.3
    if near.any():
        hh = np.clip((sin - 0.1) / 0.2, 0.0, 1.0)
        hb = hh * hh * (3.0 - 2.0 * hh)
        sg = sig / (sin * math.sqrt(2.0))
        adu = np.maximum(np.abs(du), 1e-3)
        dus = np.where(np.abs(du) < 1e-6, 1e-6, du)
        Lb = L[None, :]
        zb = zmax[:, None]

        def span(e0, e1):
            ta, tb = (wu - e0) / dus, (Lb + e1 + wu) / dus
            A = np.maximum(np.maximum(np.minimum(ta, tb), t_r - 3.0 * sg), 0.0)
            B = np.minimum(np.minimum(np.maximum(ta, tb), t_r + 3.0 * sg), zb)
            return A, B
        A, B = span(je, je)
        hs = np.maximum(B - A, 0.0) / 8.0 * adu
        e0 = np.maximum(je, hs)
        e1 = e0
        A, B = span(e0, e1)
        h = (B - A) / 8.0
        sw = np.zeros_like(I); swt = np.zeros_like(I)
        for k in range(9):
            tk = A + h * k
            pk = d[:, None, :] * tk[:, :, None] - w0
            sk = np.einsum("nmk,mk->nm", pk, u)
            dist2 = np.maximum(np.einsum("nmk,nmk->nm", pk, pk) - sk * sk, 0.0)
            ramp = np.clip((sk + e0) / (2.0 * e0), 0, 1) * np.clip((Lb + e1 - sk) / (2.0 * e1), 0, 1)
            wk = np.exp(-dist2 / (sig * sig)) * ramp * (0.5 if k in (0, 8) else 1.0)
            sw += wk; swt += wk * tk
        ok = B > A
        In = np.where(ok, sw * h, 0.0)
        tn = np.where(ok & (sw > 1e-300), swt / np.maximum(sw, 1e-300), t_r)
        I = np.where(near, In * (1.0 - hb) + I * hb, I)
        tc = np.where(near, tn * (1.0 - hb) + t_r * hb, t_r)
    return I, tc


def blob_integral(o, d, c, M, zmax):
    """Rays o + t d against Gaussian ellipsoids exp(-(x-c)'M(x-c)): (N, K) integral over t in (0, zmax) and the
    distance of the density peak along each ray."""
    w = o[:, None, :] - c[None, :, :]                              # (N,K,3)
    Md = np.einsum("kij,nj->nki", M, d)                            # (N,K,3)
    a = np.maximum(np.einsum("nki,ni->nk", Md, d), 1e-12)
    b = np.einsum("nki,nki->nk", Md, w)
    cc = np.einsum("nki,kij,nkj->nk", w, M, w)
    t0 = -b / a
    sa = np.sqrt(a)
    core = np.sqrt(np.pi / a) * 0.5 * np.exp(-np.maximum(cc - b * b / a, 0.0))
    win = _erf(sa * (zmax[:, None] - t0)) - _erf(sa * (0.0 - t0))
    return core * np.clip(win, 0, 2), t0


def shade(o, d, zmax, tubes, blobs):
    """Composite of all primitives along the rays: premultiplied colour (N,3), transmittance (N,), mean depth (N,)."""
    N = len(d)
    tau = np.zeros(N); tc = np.zeros((N, 3)); em = np.zeros((N, 3)); wt = np.zeros(N); wz = np.zeros(N)
    # where the smoke and the glow sit along each ray (impacts_sim.hpp Occl): s0..sw the smoke's depth spread, e0/e1 the glow's
    s0 = np.zeros(N); s1 = np.zeros(N); s2 = np.zeros(N); sw = np.zeros(N); e0 = np.zeros(N); e1 = np.zeros(N)

    def occ(tt, I, emax, t, w):
        nonlocal s0, s1, s2, sw, e0, e1
        ee = I * emax[None, :]
        s0 = s0 + tt.sum(1); s1 = s1 + (tt * t).sum(1); s2 = s2 + (tt * t * t).sum(1); sw = sw + (tt * w * w).sum(1)
        e0 = e0 + ee.sum(1); e1 = e1 + (ee * t).sum(1)
    if tubes is not None:
        I, tr_ = tube_integral(o, d, tubes["a"], tubes["b"], tubes["s"], zmax)
        tt = I * tubes["rho"][None, :]
        tau += tt.sum(1); tc += tt @ tubes["col"]; em += I @ tubes["em"]
        wt += I.sum(1); wz += (I * tr_).sum(1)
        occ(tt, I, tubes["em"].max(1), tr_, np.broadcast_to(tubes["s"][None, :], I.shape))
    if blobs is not None:
        I, tr_ = blob_integral(o, d, blobs["c"], blobs["M"], zmax)
        tt = I * blobs["rho"][None, :]
        tau += tt.sum(1); tc += tt @ blobs["col"]; em += I @ blobs["em"]
        wt += I.sum(1); wz += (I * tr_).sum(1)
        aa = np.maximum(np.einsum("nki,ni->nk", np.einsum("kij,nj->nki", blobs["M"], d), d), 1e-12)
        occ(tt, I, blobs["em"].max(1), tr_, 1.0 / np.sqrt(2.0 * aa))
    a = 1.0 - np.exp(-tau)
    smoke = np.where(tau[:, None] > 1e-9, tc / np.maximum(tau, 1e-9)[:, None], 0.0) * a[:, None]
    # our smoke hides our fire behind it: the glow dimmed by the smoke in front of it (a logistic stand-in for the normal CDF)
    ok = (s0 > 1e-6) & (e0 > 1e-9)
    m = s1 / np.maximum(s0, 1e-30); te = e1 / np.maximum(e0, 1e-30)
    sd = np.sqrt(np.maximum(s2 / np.maximum(s0, 1e-30) - m * m, 0.0) + sw / np.maximum(s0, 1e-30)) + 0.5
    before = 1.0 / (1.0 + np.exp(-1.702 * (te - m) / sd))
    em = em * np.where(ok, np.exp(-s0 * before), 1.0)[:, None]
    glow = 1.0 - np.exp(-em)                       # soft saturation: hot cores stay coloured, never flat white blocks
    col = smoke * (1 - glow.max(1, keepdims=True)) + glow
    return col, np.exp(-tau), np.where(wt > 1e-6, wz / np.maximum(wt, 1e-9), np.inf)

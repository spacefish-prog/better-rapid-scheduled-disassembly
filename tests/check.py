#!/usr/bin/env python3
"""Offline checks for the missile_fx hook. Run: python3 tests/check.py   (exit 0 = all pass)

Runs the REAL loader + logic under tests/hook_sim.lua (stubbed DCS, fake LuaSocket) and checks what reaches our
renderer: a camera packet every frame (exactly the camera, in mfx_math.hpp's format) and one event line per missile
air burst (impacts_sim.hpp's format) - only while the renderer's heartbeat is fresh. Writes the real Lua output to
addon/tests/data/lua_events.txt and lua_camera.txt; addon/tests/test_impacts.cpp parses both with the C++ parsers.
"""
import json, math, os, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
tmp = os.environ.get("MFX_TMP_DIR", "/tmp")
fails = []


def check(ok, msg):
    print(("PASS " if ok else "FAIL ") + msg)
    if not ok:
        fails.append(msg)


ev_path = os.path.join(tmp, "mfx_") + "Scripts\\MissileFX\\mfx_events.txt"


def run(**env):
    o = subprocess.run(["luajit", os.path.join(HERE, "hook_sim.lua"), os.path.join(ROOT, "src", "missile_fx_hook.lua"),
                        os.path.join(ROOT, "src", "missile_fx", "mfx_logic.lua")], capture_output=True, text=True,
                       env={**os.environ, "MFX_TMP": os.path.join(tmp, "mfx_"), **env})
    if o.returncode != 0:
        print(o.stderr)
        sys.exit("hook_sim.lua crashed")
    lines = [json.loads(l) for l in o.stdout.splitlines() if l.strip()]
    meta = lines[0]["meta"]
    logs = [l["log"] for l in lines[1:] if "log" in l]
    udp = [l["udp"] for l in lines[1:] if "udp" in l]
    second = [l["meta2"] for l in lines[1:] if "meta2" in l]
    menu = [l["menu"] for l in lines[1:] if "menu" in l]
    check(menu == [], "no terrain or export reads outside a mission (the main menu: DCS crashes) - " + (", ".join(sorted(set(menu))) or "none"))
    evs = open(ev_path).read().splitlines() if os.path.exists(ev_path) else []
    return meta, logs, udp, evs, second


# ---------------------------------------------------------------- renderer running
meta, logs, udp, evs, _ = run(MFX_CORE_ALIVE="1")

# loader: logic loaded at start, a live edit picked up, a broken save refused while the hook keeps running
check(any("logic loaded (DCS start)" in l for l in logs), "loader loads the logic at DCS start")
check(sum("logic loaded (file changed)" in l for l in logs) == 1, "loader picks up a live edit of the logic file")
check(any("compile error, keeping the previous logic" in l for l in logs), "loader refuses a broken logic file and keeps the last good one")
check(not any("frame error" in l for l in logs), "no Lua errors in the frame loop")

# camera: one packet per frame, exactly the camera, in the C++ format (the sun's MFXG1 packets share the port)
cam = [u.split("|", 2) for u in udp if u.split("|", 2)[2].startswith("MFXC1")]
geo = [u.split("|", 2) for u in udp if u.split("|", 2)[2].startswith("MFXG1")]
check(all(h == "127.0.0.1" and p == "42071" for h, p, _ in cam), "every packet goes to 127.0.0.1:42071")
pk = [d.split() for _, _, d in cam]
check(len(pk) == meta["frames"], f"one camera packet per frame ({len(pk)} for {meta['frames']} frames)")
check(all(p[0] == "MFXC1" and len(p) == 16 for p in pk), "packets are 'MFXC1' + 15 fields")
check(all(p[15] == "0.0" for p in pk), "the last camera field is the terrain height under the camera")
seqs = [int(p[1]) for p in pk]
check(all(b > a for a, b in zip(seqs, seqs[1:])), "sequence numbers rise, across the live reloads too")
ts = [float(p[2]) for p in pk]
check(abs(ts[0] - 1 / 60) < 1e-3 and abs(ts[-1] - 15.0) < 1e-3, f"model time carried ({ts[0]:.4f} .. {ts[-1]:.4f})")
c = [float(x) for x in pk[100][3:]]
want = list(meta["cam"]) + [0.6, 0.0, 0.8, 0, 1, 0, -0.8, 0, 0.6]
check(max(abs(a - b) for a, b in zip(c, want)) < 1e-3, "position and the forward / up / right axes exactly as DCS gave them")
open(os.path.join(ROOT, "addon", "tests", "data", "lua_camera.txt"), "w").write("\n".join(d for _, _, d in cam[:5]) + "\n")

# the sun: where and when, about every 2 s, to the same port (900 frames -> 7 or 8 packets)
check(all(h == "127.0.0.1" and p == "42071" for h, p, _ in geo) and 6 <= len(geo) <= 8, f"a geo packet about every 2 s ({len(geo)} in 15 s)")
g = [d.split() for _, _, d in geo]
check(all(len(x) == 8 for x in g) and all(x[1:6] == ["42.25000", "41.75000", "2026", "6", "21"] and x[7] == "4.00" for x in g),
      "geo packets: place from DCS's conversion, the mission date, Caucasus UTC+4")
ts_g = [float(x[6]) - 43200 for x in g]
want_g = [(2 + 120 * k) / 60 for k in range(len(ts_g))]   # frame 2, then every 120 frames
check(all(abs(a - b) < 0.06 for a, b in zip(ts_g, want_g)), f"geo time = mission start + model time ({ts_g[:3]}... vs {[round(w, 2) for w in want_g[:3]]})")
open(os.path.join(ROOT, "addon", "tests", "data", "lua_geo.txt"), "w").write("\n".join(d for _, _, d in geo) + "\n")

# bursts: the four missile air bursts, nothing for the bomb or for the missile that only left the export
ev = [l.split() for l in evs]
# 14 fields, then the ground block: "g 150.0 9" + 81 terrain heights + the water flag + "m" and the water mask (the
# harness's terrain is sea level)
check(len(ev) == 4 and all(len(e) == 14 + 3 + 81 + 1 + 2 for e in ev), f"four bursts, 14 fields + a 9 x 9 ground block each (got {len(ev)})")
check(all(e[14:17] == ["g", "150.0", "9"] and all(h == "0.0" for h in e[17:98]) and e[98] == "1" and e[99:] == ["m", "1" * 81] for e in ev),
      "ground block: a 9 x 9 grid 150 m apart, the terrain's heights, water at sea level, at every grid point")
by = {e[10]: e for e in ev}
check(set(by) == {"SA-6_3M9", "SA5B55", "AIM_120C", "SA2V755"}, f"SAM, SA-10, AIM-120 and SA-2 bursts, names made safe ({sorted(by)})")
check(not any("MK_82" in l or "AIM_9X" in l for l in evs), "no burst for the bomb's ground impact or the missile that only left the export")
check([int(e[0]) for e in ev] == [1, 2, 3, 4], "burst sequence numbers 1, 2, 3, 4")
# time since launch (the runaway motor needs the motor still burning): unknown (-1) for missiles already in the air on
# the hook's first pass; the SA-2 launched at 6 s and burst at 9 s, across the live reload at 7.5 s
if len(by) == 4:
    check(all(float(by[k][13]) == -1 for k in ("SA-6_3M9", "SA5B55", "AIM_120C")), "missiles already flying when the hook started: launch time unknown (-1)")
    check(abs(float(by["SA2V755"][13]) - 3.0) < 0.05, f"SA-2: {by['SA2V755'][13]} s since launch (3.0), kept across the live reload")
if len(by) == 4:
    s6, a1, s10 = by["SA-6_3M9"], by["AIM_120C"], by["SA5B55"]
    check(abs(float(s6[1]) - 2.0) < 0.05 and abs(float(a1[1]) - 8.0) < 0.05, f"model times of the bursts ({s6[1]}, {a1[1]} s)")
    vs = [float(x) for x in s6[5:8]]
    check(all(abs(a - b) < 0.5 for a, b in zip(vs, meta["sam_v"])), "SAM velocity carried (slow-motion repeat handled)")
    ps = [float(x) for x in s6[2:5]]
    want = [1000 + meta["sam_v"][0] * 2.0, 3000 + meta["sam_v"][1] * 2.0, 2000 + meta["sam_v"][2] * 2.0]
    check(math.dist(ps, want) < 30, f"SAM burst point within one frame of the true one ({math.dist(ps, want):.1f} m)")
    check(float(s6[8]) == 59 and s6[9] == "0", "SA-6: 59 kg from the mission script, not air-to-air")
    check(float(s10[8]) == 133, "SA-10: 133 kg")
    check(float(a1[8]) == 3 and a1[9] == "1", "AIM-120: no mass from DCS -> 3 kg fallback, flagged air-to-air")
    check(all(abs(float(e[11]) - meta["wind"][0]) < 0.01 and abs(float(e[12]) - meta["wind"][1]) < 0.01 for e in ev),
          "every burst carries the mission wind")
open(os.path.join(ROOT, "addon", "tests", "data", "lua_events.txt"), "w").write("\n".join(evs) + "\n")

# the terrain for test bursts: every 30 frames, the burst grid centred 550 m ahead of the camera (level)
ter = [d.split() for h, p, d in (u.split("|", 2) for u in udp) if d.startswith("MFXT1")]
check(len(ter) == 30 and all(len(t) == 3 + 3 + 81 + 1 + 2 for t in ter), f"a terrain packet every 30 frames, a 9 x 9 grid each ({len(ter)} in 900 frames)")
check(all(t[1:6] == ["330.0", "440.0", "g", "150.0", "9"] and all(h == "0.0" for h in t[6:87]) and t[87] == "1" and t[88:] == ["m", "1" * 81] for t in ter),
      "terrain packet: centred 550 m ahead of the camera along its level forward, sea level = water")


def grid_ok(cx, cz, f, hs, step=150.0, n=9):
    half = (n - 1) / 2
    return all(abs(float(hs[i * n + j]) - f(cx + (i - half) * step, cz + (j - half) * step)) < 0.06 for i in range(n) for j in range(n))


# hilly terrain: the grids carry the terrain's real heights, x-major, and no water off sea level
hill = lambda x, z: 200 + 0.1 * x + 0.05 * z
_, logs_h, udp_h, evs_h, _ = run(MFX_CORE_ALIVE="1", MFX_HILLY="1")
ter_h = [d.split() for h, p, d in (u.split("|", 2) for u in udp_h) if d.startswith("MFXT1")]
check(len(ter_h) == 30 and all(grid_ok(float(t[1]), float(t[2]), hill, t[6:87]) and t[87] == "0" and t[89] == "0" * 81 for t in ter_h),
      "hilly terrain packet: the terrain's heights at every grid point, x-major, not water")
ev_h = [l.split() for l in evs_h]
check(len(ev_h) == 4 and all(grid_ok(float(e[2]), float(e[4]), hill, e[17:98]) and e[98] == "0" and e[100] == "0" * 81 for e in ev_h),
      "hilly burst ground blocks: the terrain's heights round each burst, x-major, not water")

# a shoreline (lead 2026-12-02: splashes on the land were water): DCS's surface type at every grid point - sea below
# x = 300, land above - and each new surface answer logged once
def mask_ok(cx, cz, m, step=150.0, n=9):
    half = (n - 1) / 2
    return len(m) == n * n and all(m[i * n + j] == ("1" if cx + (i - half) * step < 300 else "0") for i in range(n) for j in range(n))


_, logs_s, udp_s, evs_s2, _ = run(MFX_CORE_ALIVE="1", MFX_SHORE="1")
ter_s = [d.split() for h, p, d in (u.split("|", 2) for u in udp_s) if d.startswith("MFXT1")]
ev_s = [l.split() for l in evs_s2]
check(len(ter_s) == 30 and all(mask_ok(float(t[1]), float(t[2]), t[89]) and "0" in t[89] and "1" in t[89] for t in ter_s),
      "shoreline terrain packet: water at the sea grid points, land at the others")
check(len(ev_s) == 4 and all(mask_ok(float(e[2]), float(e[4]), e[100]) for e in ev_s), "shoreline burst ground blocks: water mask from DCS's surface type")
check(sum("terrain surface type seen: string:sea" in l for l in logs_s) == 1 and sum("terrain surface type seen: string:land" in l for l in logs_s) == 1,
      "each surface type DCS answers is logged once")
data = os.path.join(ROOT, "addon", "tests", "data")
open(os.path.join(data, "lua_terrain.txt"), "w").write(" ".join(ter[0]) + "\n" + " ".join(ter_h[0]) + "\n" + " ".join(ter_s[0]) + "\n")

# ---------------------------------------------------------------- renderer not running / switched off / far away
_, _, udp_n, evs_n, _ = run()
check(evs_n == [] and len(udp_n) > 0, "no heartbeat: no bursts sent (DCS's own explosions), the camera still flows")
_, _, _, evs_s, _ = run(MFX_CORE_ALIVE="1", MFX_CORE_STALE="1")
check(evs_s == [], "stale heartbeat (renderer stopped): no bursts sent")
_, _, _, evs_o, _ = run(MFX_CORE_ALIVE="1", MFX_AIRBURST_OFF="1")
check(evs_o == [], "desktop toggle off: no bursts sent")
_, _, _, evs_f, _ = run(MFX_CORE_ALIVE="1", MFX_CAM_FAR="1")
check(evs_f == [], "bursts 200 km from the camera are not sent")

# ---------------------------------------------------------------- one loader only
_, logs2, udp2, evs2, second = run(MFX_CORE_ALIVE="1", MFX_SECOND_LOADER="1")
check(second == ["true"] and any("another copy is already running" in l for l in logs2), "a second loader copy stays idle")
_, logs_nm, udp_nm, _, _ = run(MFX_CORE_ALIVE="1", MFX_NO_MISSION="1")
check(not any("MFXG1" in u for u in udp_nm) and sum("MFXC1" in u for u in udp_nm) == 900 and any("fixed sun" in l for l in logs_nm),
      "no mission data (multiplayer client): no geo packets, the camera unaffected, said once in the log")
check(len(evs2) == 4 and sum("MFXC1" in u for u in udp2) == 900, "with two loaders installed, still one packet per frame and one line per burst")

# ---------------------------------------------------------------- diagnostics
_, logs_d, udp_d, evs_d, _ = run(MFX_CORE_ALIVE="1", MFX_DIAG="1")
diag = [l for l in logs_d if l.startswith("diag ")]
check(len(diag) >= 5 and all("world-object list" in l and "objects" in l for l in diag), f"diagnostics on: a diag line every 2 s ({len(diag)} lines)")
check(len(evs_d) == 4 and sum("MFXC1" in u for u in udp_d) == 900, "diagnostics on: bursts and camera unchanged")
check(not any(l.startswith("diag ") for l in logs), "diagnostics off by default: no diag lines")

if fails:
    print(f"{len(fails)} FAILED")
    sys.exit(1)
print("hook OK")

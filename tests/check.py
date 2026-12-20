#!/usr/bin/env python3
"""Offline checks for the missile_fx hook. Run: python3 tests/check.py   (exit 0 = all pass)

Runs the REAL loader + logic under tests/hook_sim.lua (stubbed DCS, fake LuaSocket) and checks what reaches our
renderer: a camera packet every frame (exactly the camera, in mfx_math.hpp's format) and one event line per missile
air burst (impacts_sim.hpp's format) - only while the renderer's heartbeat is fresh. Writes the real Lua output to
addon/tests/data/lua_events.txt and lua_camera.txt; addon/tests/test_impacts.cpp parses both with the C++ parsers.
"""
import re, json, math, os, subprocess, sys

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
    global last_all_lines
    last_all_lines = evs
    return meta, logs, udp, [l for l in evs if not l.startswith("C ")], second


# ---------------------------------------------------------------- renderer running
meta, logs, udp, evs, _ = run(MFX_CORE_ALIVE="1")
all_lines = last_all_lines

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

# bursts: the four missile air bursts, nothing for the bomb; the slow, high missile that only left the export is sent
# as a POSSIBLE burst ("C " line: drawn only where the game's own burst effect starts with it)
cand = [l.split()[1:] for l in all_lines if l.startswith("C ")]
check([c[10] for c in cand] == ["AIM_9X"], f"the missile that only left the export is sent as a possible burst, nothing else is ({[c[10] for c in cand]})")
ev = [l.split() for l in evs]
# 14 fields, then the ground block: "g 150.0 9" + 81 terrain heights + the water flag + "m" and the water mask (the
# harness's terrain is sea level)
check(len(ev) == 4 and all(len(e) == 14 + 3 + 81 + 1 + 2 for e in ev), f"four bursts, 14 fields + a 9 x 9 ground block each (got {len(ev)})")
check(all(e[14:17] == ["g", "150.0", "9"] and all(h == "0.0" for h in e[17:98]) and e[98] == "1" and e[99:] == ["m", "1" * 81] for e in ev),
      "ground block: a 9 x 9 grid 150 m apart, the terrain's heights, water at sea level, at every grid point")
by = {e[10]: e for e in ev}
check(set(by) == {"SA-6_3M9", "SA5B55", "AIM_120C", "SA2V755"}, f"SAM, SA-10, AIM-120 and SA-2 bursts, names made safe ({sorted(by)})")
check(not any("MK_82" in l or "AIM_9X" in l for l in evs), "no real burst for the bomb's ground impact or the missile that only left the export")
seq_all = [int(l.split()[1] if l.startswith("C ") else l.split()[0]) for l in all_lines]
check(seq_all == list(range(1, len(all_lines) + 1)), f"sequence numbers 1, 2, 3, ... over real and possible bursts ({seq_all})")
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

# ---------------------------------------------------------------- aircraft (wakes, damage smoke): MFXA1 packets
air = [d.split() for h, p, d in (u.split("|", 2) for u in udp) if d.startswith("MFXA1")]
check(len(air) > 0 and all(h == "127.0.0.1" and p == "42071" for h, p, d in (u.split("|", 2) for u in udp) if d.startswith("MFXA1")), "aircraft packets go to 127.0.0.1:42071")
check(all(len(a) == 22 for a in air), "aircraft packets are 'MFXA1' + 21 fields")
ids = {a[3] for a in air}
check(ids == {"401", "402", "404", "405", "407"}, f"the aircraft near the camera are sent, the one 150 km away is not ({sorted(ids)})")
jet = [a for a in air if a[3] == "401"]
helo = [a for a in air if a[3] == "402"]
check(all(a[4] == "1" and a[21] == "MiG-29S" for a in jet) and all(a[4] == "2" and a[21] == "Mi-8MT" for a in helo), "kind 1 aeroplane / 2 helicopter, the DCS type name")
listed = [a for a in jet if float(a[2]) < 12.0 - 1e-9]
tail = [a for a in jet if float(a[2]) >= 12.0 - 1e-9]
check(len(helo) == meta["frames"] and len(listed) == sum(1 for a in helo if float(a[2]) < 12.0 - 1e-9), f"one packet per aircraft per frame while it is listed ({len(listed)} jet, {len(helo)} helicopter)")
check(tail == [], f"no aircraft packets once the killed jet left the export ({len(tail)})")
# the kill packet: the aircraft as last seen, then " G 500" and 12 ground heights along its heading; sent three times
kills = [d for h, p, d in (u.split("|", 2) for u in udp) if d.startswith("MFXK1")]
kj = [k for k in kills if k.split()[3] == "401"]
check(len(kj) == 3 and len(set(kj)) == 1, f"the killed jet's kill packet, sent three times, the same each time ({len(kj)})")
if kj:
    f = kj[0].split()
    g = f.index("G")
    check(g == 22 and f[1:22][1:3] and abs(float(f[2]) - 11.9833) < 0.02 and abs(float(f[5]) - (-2000 + 200 * float(f[2]))) < 0.5 and abs(float(f[6]) - 3000) < 0.01,
          f"as last seen: time {f[2]}, x {f[5]}, height {f[6]}")
    check(f[21] == "MiG-29S" and f[16] == "11.36" and abs(float(f[8]) - 200) < 1 and float(f[15]) == 1, "its type, span, velocity, damage 1")
    fi = f.index("F") if "F" in f else len(f)
    check(f[g + 1] == "500" and fi - g - 2 == 12 and all(abs(float(x)) < 1e4 for x in f[g + 2:fi]), f"the ground every 500 m along its heading ({fi - g - 2} heights)")
    # its fuel as the mission last read it alive (the project lead 2026-12-17: burn by the fuel on board)
    check(f[fi:] == ["F", "1240", "3376"], f"its fuel: {f[fi:]} (should be F 1240 3376)")
    open(os.path.join(ROOT, "addon", "tests", "data", "lua_kill.txt"), "w").write(kj[0] + "\n")
red2 = [a for a in air if a[3] == "404"]
check(len(red2) > 0 and max(float(a[2]) for a in red2) < 6.0, "an unhurt aircraft that leaves the export is not carried on")
check(sum("aircraft killed near the camera: Red-1" in l for l in logs) == 1, "the kill near the camera is logged once")
check(not any("wreck probe" in l for l in logs) and not any("frame error" in l for l in logs), "the wreck probe is off by default; no frame error")
crash = [a for a in air if a[3] == "405"]
check(len(crash) > 0 and not [k for k in kills if k.split()[3] == "405"] and any("ended, not destroyed (damage 0.30): Red-3" in l for l in logs),
      "an aircraft its pilot ejected from is not a kill: its in-sim damage decides (the project lead 2026-12-17)")
# DCS's own falling wreck (its mission handle), sent as read (~10 a second) until it is down
wr = [d.split() for h, p, d in (u.split("|", 2) for u in udp) if d.startswith("MFXW1")]
w401 = [w for w in wr if w[3] == "401"]
check(len(w401) >= 15 and all(len(w) in (11, 17) for w in w401) and all(len(w) == 17 for w in w401[:-1]) and w401[0][11:] == ["0.000", "-0.600", "0.800", "0.000", "0.800", "0.600"],
      f"the killed jet's wreck is sent as the mission reports it, how it lies too ({len(w401)} reports)")
check(all(abs(float(w[4]) - (-2000 + 200 * min(float(w[2]), 14.0))) < 25 and abs(float(w[5]) - (3000 - 25 * max(min(float(w[2]), 14.0) - 12, 0) ** 2)) < 6 for w in w401),
      "each report where the mission's handle put the wreck")
check(w401 and w401[-1][10] == "0" and sum(1 for w in w401 if w[10] == "0") == 1, "the last report says it is down, and then they stop")
check(min(float(w[2]) for w in w401) >= 11.9, "wreck reports start with the kill")
check(sum("wreck of Red-1 down at" in l for l in logs) == 1, "the wreck coming down is logged once")
w407 = [w for w in wr if w[3] == "407"]
check(len(w407) >= 5 and float(w407[0][2]) >= 9.3, f"a pilotless airframe gone from the export, its first wreck report a few reads late, is still followed ({len(w407)} reports)")
check(not any("no wreck reported" in l for l in logs if "Red-1" in l or "Red-4" in l), "no 'no wreck reported' for kills whose wreck was reported")
open(os.path.join(ROOT, "addon", "tests", "data", "lua_wreck.txt"), "w").write("\n".join(" ".join(w) for w in w401) + "\n")
check(not [k for k in kills if k.split()[3] == "404"], "an unhurt aircraft that left the export is no kill")
check(all(h == "127.0.0.1" and p == "42071" for h, p, d in (u.split("|", 2) for u in udp) if d.startswith("MFXK1")), "kill packets go to 127.0.0.1:42071")
jv = [[float(x) for x in a[8:11]] for a in jet[5:] if float(a[2]) < 12.0]
check(all(abs(v[0] - 200) < 1 and abs(v[1]) < 1e-6 and abs(v[2]) < 1e-6 for v in jv), "the jet's velocity worked out from its positions (200 m/s north)")
check(all(abs(float(a[11]) - 1) < 1e-3 and abs(float(a[13])) < 1e-3 for a in jet), "the nose's direction from heading 0 = north")
check(all(abs(float(a[14]) - 3000) < 0.2 for a in listed) and all(abs(float(a[14]) - 300) < 0.2 for a in helo), "height above the ground carried")
check(all(a[16:19] == ["11.36", "17.32", "14000"] for a in jet) and all(a[16:19] == ["21.30", "25.20", "11000"] for a in helo), "span, length and mass from the unit's description")
check(all(abs(float(a[19]) - meta["wind"][0]) < 0.01 and abs(float(a[20]) - meta["wind"][1]) < 0.01 for a in jet), "the mission wind at the aircraft")
dmg = [(float(a[2]), float(a[15])) for a in jet]
check(all(d == 0 for t, d in dmg if t < 4.0), "no damage before the hit")
check(all(abs(d - 0.6) < 1e-6 for t, d in dmg if 4.6 <= t < 8.0), "after the hit: damage 1 - life / life0 = 0.6, within a poll")
check(all(d == 1 for t, d in dmg if t >= 8.6), "destroyed: damage 1, within a poll")
check(all(float(a[15]) == 0 for a in helo), "the untouched helicopter: no damage")
check(sum("aircraft hit: Red-1, hit 1 time(s), life 40.000 of 100.000 -> damage 0.60" in l for l in logs) == 1, "the hit is logged once, with what DCS reported")
check(sum("aircraft destroyed: Red-1 (mission event 28, events 2,28,, unit gone); still in the export: yes" in l for l in logs) == 1, "the destruction is logged once, with the mission's events, and whether the wreck is still listed")
check(sum("no longer in the export near the camera: Red-1 (damage 1.00" in l for l in logs) == 1, "the wreck leaving the export is logged once")
check(any("aircraft damage recorder in the mission (scripting): true" in l for l in logs), "the damage recorder goes into the mission")
check(any("(object id 401: in the export by id yes, by name yes)" in l for l in logs), "the hit line says how the export matched the unit")
check(sum("aircraft seen: Red-1, export id 401, mission id 401 (same)" in l for l in logs) == 1 and sum("aircraft seen: Red-H, export id 402, mission id 16781825 (different)" in l for l in logs) == 1, "each aircraft's export and mission ids logged once")
open(os.path.join(ROOT, "addon", "tests", "data", "lua_aircraft.txt"), "w").write(
    "\n".join(" ".join(a) for a in (jet[:2] + helo[:2] + [x for x in jet if float(x[15]) > 0][:2])) + "\n")

# ---------------------------------------------------------------- renderer not running / switched off / far away
_, _, udp_n, evs_n, _ = run()
check(evs_n == [] and len(udp_n) > 0, "no heartbeat: no bursts sent (DCS's own explosions), the camera still flows")
check(not any("MFXA1" in u for u in udp_n), "no heartbeat: no aircraft packets")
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
# the test range in a stub mission: a battery put down, replaced by the next kind (each in its own place) once out of missiles; aircraft (blue) sent over; all
# removed on stop
rr = subprocess.run(["luajit", os.path.join(ROOT, "tests", "range_sim.lua"), os.path.join(ROOT, "src", "missile_fx", "mfx_range.lua")], capture_output=True, text=True)
m = re.search(r"RANGE sams (\d+) aircraft (\d+) emptied (\d+) errors (\d+) bad (\d+) left (\d+)", rr.stdout)
check(m and int(m[1]) >= 2 and int(m[2]) >= 5 and int(m[3]) == 1 and m[4] == "0" and m[5] == "0" and m[6] == "0", f"the test range: {rr.stdout.strip()} {rr.stderr.strip()[-300:]}")
mr = re.search(r"RELOAD at (\d+)", rr.stdout)
check(mr and 74 <= int(mr[1]) <= 82, f"the test range asks for a reload 25 s after its fifth launch (T 50): {rr.stdout.strip()[-80:]}")
# missile motors (MFXM1): each type's motor read from the game's data (resource_by_unique_name), sent only for missiles
# whose launch the hook saw; the renderer lays smoke only while that motor burns (the C++ test reads these lines)
msl = [d for h, p, d in (u.split("|", 2) for u in udp) if d.startswith("MFXM1")]
mo = {}
for d in msl:
    f = d.split()
    mo.setdefault(f[4], f[14:f.index("G")] if "G" in f else f[14:])
check(mo.get("AIM_120C") == "0.00 0.00 8.00 0.050 0.00 0.00 0.000 0.800 0.800 0.800 1 1.80 0.178 6.410 16325 0.000 0".split(), f"AIM_120C's motor from its stage table: {mo.get('AIM_120C')}")
check(mo.get("SA5B55") == "0.90 0.90 11.50 1.000 0.00 0.00 0.000 1.000 1.000 1.000 0 4.10 0.860 87.740 210000 0.000 0".split(), f"SA5B55's motor (0.9 s delay, 10.6 s boost): {mo.get('SA5B55')}")
check(mo.get("AIM_9X") == "0.00 0.00 0.00 0.000 0.00 5.20 0.500 0.700 0.700 0.700 1 1.50 0.127 0.000 0 5.231 12059".split(), f"AIM_9X's motor from booster/march: {mo.get('AIM_9X')}")
# the terrain round the launcher (the burst lines' ground block, " G cx cz g ..."), centred where it was first seen and
# sent for its first 5 s only: the renderer's launch cloud reads it
g818 = [d.split() for d in msl if d.split()[3] == "818"]
with_g = [f for f in g818 if "G" in f]
first = g818[0] if g818 else None
check(with_g and all(float(f[11]) < 5.0 + 0.1 for f in with_g) and any(float(f[11]) > 5.5 for f in g818 if "G" not in f),
      f"SA5B55: the launcher's ground block in its first 5 s only ({len(with_g)} of {len(g818)} packets)")
check(with_g and with_g[0][with_g[0].index("G") + 1:with_g[0].index("G") + 3] == [f"{float(first[5]):.1f}", f"{float(first[7]):.1f}"] and with_g[0][with_g[0].index("G") + 3] == "g",
      f"SA5B55: the ground block centred where it was first seen: {with_g[0][with_g[0].index('G'):with_g[0].index('G') + 6] if with_g else None}")
check(mo.get("SA2V755") == ["-"], f"SA2V755: not in the game's data, sent as '-': {mo.get('SA2V755')}")
check(mo.get("SA-6_3M9") == ["-"] and not any(d.split()[3] == "121" and d.split()[4] != "SA-6_3M9" for d in msl), f"a name with a space goes out as one field, and a type in the game's data with no motor in any layout (built in, like P_27T) goes out as '-', not as a smokeless motor (SA-6_3M9): {sorted(mo)} {mo.get('SA-6_3M9')}")
unseen = {d.split()[3] for d in msl} & {"303", "808", "909", "101"}
check(not unseen, f"missiles already flying when the hook started (launch unseen) get no motor smoke: {sorted(unseen)}")
fl = sorted(float(d.split()[11]) for d in msl if d.split()[3] == "818")
check(fl and fl[0] < 0.2 and fl[-1] > 12, f"SA5B55's time since launch runs from its launch: {fl[:1]} .. {fl[-1:]}")
# a position the game repeats over frames goes out with the time it was taken, so position and time always agree (the
# renderer carries the newest smoke forward along the velocity from it): on a 1000 m/s missile moved every third frame
p717 = [(float(d.split()[2]), float(d.split()[6])) for d in msl if d.split()[3] == "717"]
bad717 = [(t, y) for t, y in p717 if abs(y - (1000 + 1000 * (t - 1.0))) > 0.5]
check(len(p717) > 100 and len({t for t, y in p717}) < 0.5 * len(p717) and not bad717,
      f"a repeated position keeps its own time ({len(p717)} packets, {len({t for t, y in p717})} times, first mismatches {bad717[:3]})")
open(os.path.join(ROOT, "addon", "tests", "data", "lua_missile.txt"), "w").write("\n".join(d for i, d in enumerate(msl) if d.split()[3] in ("313", "818", "919", "505", "121") and i % 2 == 0) + "\n")
# the mission-side recorder itself (its real chunks, stub DCS): fuel read at the hit, kept after death
rc = subprocess.run(["luajit", os.path.join(HERE, "recorder_sim.lua"), os.path.join(ROOT, "src", "missile_fx", "mfx_logic.lua")], capture_output=True, text=True)
check("RECORDER hit-kill 2000,4000 live 800,4000 dead-listed 800,4000" in rc.stdout,
      f"the recorder's fuel: {rc.stdout.strip()} {rc.stderr.strip()[-300:]} (should be 2000 at the hit-kill, 800 live, 800 kept once dead)")
print("hook OK")

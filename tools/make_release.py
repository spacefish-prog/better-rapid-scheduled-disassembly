#!/usr/bin/env python3
"""Build the player release zip: python3 -I tools/make_release.py VERSION [--diag]
Needs a finished build (cd addon && ./build.sh). Writes build/release/BRSD-VERSION.zip laid out as a player
installs it (see README.md "Install"):
  ReShade folder/      -> the folder holding ReShade's dxgi.dll (e.g. DCS World\\bin-mt)
  Saved Games DCS/     -> %USERPROFILE%\\Saved Games\\DCS (or DCS.openbeta)
  Extras/              -> optional desktop on/off toggle
--diag: a diagnostic package (BRSD-VERSION-diag.zip): the hook and the renderer each write a timing line every 5 s
(dcs.log "MISSILE_FX diag", mfx.log "diag"); the repo's defaults stay off
"""
import os, sys, zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
args = [a for a in sys.argv[1:] if not a.startswith("--")]
diag = "--diag" in sys.argv[1:]
ver = args[0] if args else "dev"
top = f"BRSD-{ver}" + ("-diag" if diag else "")
DIAG_S = 5


def content(src):
    """the file's bytes as shipped: in a diagnostic package, the diagnostics switched on"""
    data = open(os.path.join(ROOT, src), "rb").read()
    if not diag:
        return data
    if src == "src/missile_fx/mfx_logic.lua":
        old = b"\tdiag_every_s = 0,"
        assert data.count(old) == 1, "mfx_logic.lua: diag_every_s default not found"
        return data.replace(old, b"\tdiag_every_s = %d," % DIAG_S)
    if src == "config/impacts.json":
        old = b'"diag_every_s": 0,'
        assert data.count(old) == 1, "impacts.json: diag_every_s not found"
        return data.replace(old, b'"diag_every_s": %d,' % DIAG_S)
    return data
   # Better Rapid Scheduled Disassembly (formerly missile_fx; installed file names unchanged)
files = [   # (source in the repo, path inside the zip)
    ("addon/build/mfx_loader.addon64", "ReShade folder/mfx_loader.addon64"),
    ("addon/build/mfx_core.dll", "ReShade folder/missile_fx/mfx_core.dll"),
    ("addon/shaders/impacts.hlsl", "ReShade folder/missile_fx/impacts.hlsl"),
    ("config/impacts.json", "ReShade folder/missile_fx/impacts.json"),
    ("config/impacts_classic.json", "ReShade folder/missile_fx/impacts_classic.json"),
    ("src/missile_fx_hook.lua", "Saved Games DCS/Scripts/Hooks/missile_fx_hook.lua"),
    ("src/missile_fx/mfx_logic.lua", "Saved Games DCS/Scripts/MissileFX/mfx_logic.lua"),
    ("box/missile_fx_toggle.ps1", "Extras/missile_fx_toggle.ps1"),
    ("README.md", "README.md"),
    ("LICENSE", "LICENSES/BRSD-LICENSE.txt"),   # GPL-3.0-or-later: the licence text ships with the binaries
    # our DLLs compile ReShade's add-on headers (BSD-3-Clause): its notice must ship with the binaries
    ("addon/third_party/reshade/LICENSE.md", "LICENSES/ReShade-LICENSE.md"),
]
missing = [s for s, _ in files if not os.path.exists(os.path.join(ROOT, s))]
if missing:
    sys.exit("missing (build first: cd addon && ./build.sh): " + ", ".join(missing))
out_dir = os.path.join(ROOT, "build", "release")
os.makedirs(out_dir, exist_ok=True)
out = os.path.join(out_dir, f"{top}.zip")
with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
    for src, dst in files:
        z.writestr(f"{top}/{dst}", content(src))
print(out)
for src, dst in files:
    print(f"  {top}/{dst}")

# Better Rapid Scheduled Disassembly (BRSD)

"The missile looks better, subtracting whatever is, from where it was." 

\- the "the missile" guy



| SA-10 | SA-6 | SA-11 |
|---|---|---|
| ![SA-10 burst](docs/media/sa10.gif) | ![SA-6 burst](docs/media/sa6.gif) | ![SA-11 burst](docs/media/sa11.gif) |
| **AIM-54** (continuous rod) ;) | **AIM-120** | **AIM-9X** (continuous rod) ;) |
| ![AIM-54 burst](docs/media/aim54.gif) | ![AIM-120 burst](docs/media/aim120.gif) | ![AIM-9X burst](docs/media/aim9x.gif) |


**SA-2 with its motor still burning:** the warhead goes off, the motor keeps going.

![SA-2 runaway motor](docs/media/sa2_runaway.gif)

Attempts to portray the violence of an airborne missile detonating. This
mod adds physics based volumetric **missile detonations** to DCS world. Small
warheads look appropriately like if you threw a handgrenade at the speed of sound, annular rod
warheads look like they throw glowing hot rebar in a ring around themeselves, and large HE
explosions leave ponderous, burning clouds and showers of shrapnel.

Features:
- **Physics based volumetric detonations.** Every burst has a flash, a fireball and a smoke cloud. Size, shape and
  timing account for the warhead's mass and type (continuous-rod, blast, or HE-fragmentation) and the
  missile's speed and direction. No two bursts look the same because they are
  dynamically created. 
- **Explosive breakups.** Burning pieces of the missile scatter, tumble, trail smoke, slow down and
  fall. A big SAM throws many of them; an air-to-air missile throws a few.
- **Runaway motors.** Based on footage of an actual guideline detonation. There is a probability that an SA-2 whose warhead goes off while its motor is still burning can keep flying: the motor
  booster section carries on through the burst, damaged and unguided.
- **Smoke clouds.** Clouds stretch along the missile's path, linger for half a minute or more, spread, grey
  with age and drift with the mission's wind.
- **Lightweight volumetrics.** Performance on mid range consumer hardware is important. A large SAM burst costs well under 1 ms of GPU time at 1080p on an RTX 4070. Your mileage may vary and all that.

Only missiles are affected. Bombs, rockets, shells and ground impacts keep DCS's default effects.

## Requirements

- **DCS World 2.9** Tested on 2.9.32.
- **ReShade 6.x "with full add-on support"**, from [reshade.me](https://reshade.me). The standard ReShade download
  cannot load add-ons. Tested with 6.8.0.  

## Install

1. **Install ReShade "with full add-on support"** for DCS, if you haven't already.
   - Run the installer and pick the DCS executable you start the game with. With DCS's multithreaded build that is
     `DCS World\bin-mt\DCS.exe`; with the older single-threaded build it is `DCS World\bin\DCS.exe`.
   - Choose **DirectX 10/11/12**.
   - You can skip the effect packages.
2. **Download** `BRSD-<version>.zip` from the
   [Releases page](https://github.com/spacefish-prog/better-rapid-scheduled-disassembly/releases) and unzip it anywhere.
3. **Copy the contents of `ReShade folder\`** (the file `mfx_loader.addon64` and the folder `missile_fx\`) into the
   folder where ReShade was installed, the one that now holds `dxgi.dll`, for example `DCS World\bin-mt\`.
   - If your `ReShade.ini` has an `AddonPath=` line, copy them into that folder instead.
4. **Copy the contents of `Saved Games DCS\`** (the folders `Scripts\Hooks\` and `Scripts\MissileFX\`) into your
   DCS Saved Games folder: `%USERPROFILE%\Saved Games\DCS\`, or `Saved Games\DCS.openbeta\` on older installs. Let
   them merge with the existing `Scripts` folder.
5. **Start DCS.**
   - In the ReShade overlay (Home key), the **Add-ons** tab should list **mfx_loader**.
   - In `Saved Games\DCS\Logs\dcs.log` you should see `MISSILE_FX ... loader active`.

## Quick Testing

You can dynamically adjust the effects impacts.json and the hook will reload them live - no DCS restart required! 

To test an explosion:
In a mission, hold **Ctrl + Alt + Shift** and press:

| Key | Test burst in front of you |
|---|---|
| F1 | AIM-9X |
| F2 | R-73 |
| F3 | AIM-120C |
| F4 | R-27 |
| F5 | AIM-7M |
| F6 | AIM-54 |
| F7 | SA-6 |
| F8 | SA-11 |
| F9 | SA-10 |
| F10 | the earlier look, for comparison |
| F11 | SA-2 with its motor still burning: weeeeeeeee! |
| F12 | saves two frames for bug reports, to `missile_fx\captures\` |


## Settings

- **On/off switch:** run `Extras\missile_fx_toggle.ps1` (right-click → *Run with PowerShell*). It shows one big
  ON/OFF button. It applies to the next burst; no restart needed.
- **The look:** `missile_fx\impacts.json` in your ReShade folder. Changes apply within a second while you fly, and
  the file's notes describe each setting. Useful ones:

  | Setting | What it changes |
  |---|---|
  | `light.soot_albedo`, `light.sky_floor`, `light.sun_floor` | How dark or grey the smoke is |
  | `glow_hdr_gain`, `glow_halo` | How bright the fire and flash are, and their glow |
  | `warhead_types.*.ball.life_s` / `disc.life_s` | How long the cloud lingers |
  | `billow.noise.*` | Billow detail |

- **Emergency off:** create an empty file named `impacts_off` in the `missile_fx\` folder. Drawing stops at once.
  Delete the file to switch back on.

## Known limits

- **DirectX 11 only.** A future move of DCS to Vulkan would need a new version.
- **VR has not been tested.**
- **Multiplayer:** bursts are only picked up if the server lets clients export objects. Many do. As a client the mod
  cannot read warhead masses, so it uses typical sizes.

## Uninstall

Delete these, then restart DCS:
- `mfx_loader.addon64` and the `missile_fx\` folder, in your ReShade folder;
- `Scripts\Hooks\missile_fx_hook.lua` and the `Scripts\MissileFX\` folder, in Saved Games.


## Troubleshooting

- **Nothing changes:**
  - Is **mfx_loader** in ReShade's Add-ons tab? If not, you probably have the ReShade build without add-on
    support, or the files are in the wrong folder.
  - Does `dcs.log` show `MISSILE_FX` lines? If not, the Saved Games files are in the wrong folder.


## Bug reports:
- for bugs please include at least one Ctrl+Alt+Shift+F12 capture! These include lots of info that helps to reconstruct
  what you're seeing and more importantly *why*. Be mindful though, the files these create are tens of MB, so a dab will do ya...
- attach `mfx.log`, `status.txt`, your `dcs.log`.

## Credits and licences

Better Rapid Scheduled Disassembly is free software: you can redistribute it and/or modify it under the terms of the
GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your
option) any later version. It is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See [`LICENSE`](LICENSE) for the full
text (the release zip carries it as `LICENSES\BRSD-LICENSE.txt`). Copyright (C) 2026 the BRSD authors.

The add-on is built against ReShade's add-on API headers (© Patrick Mours, BSD-3-Clause). The release zip carries
their licence in `LICENSES\`. ReShade itself is installed separately from [reshade.me](https://reshade.me).

---

## For developers

| Piece | Source | Installed as | Reloads |
|---|---|---|---|
| Loader (ReShade add-on, fixed) | `addon/src/loader.cpp` | `mfx_loader.addon64` | DCS start |
| Renderer | `addon/src/core.cpp`, `addon/src/impacts_*.hpp` | `missile_fx\mfx_core.dll` | live (hot swap) |
| Shader | `addon/shaders/impacts.hlsl` | `missile_fx\impacts.hlsl` | live |
| Look and physics | `config/impacts.json` | `missile_fx\impacts.json` | live |
| Hook loader | `src/missile_fx_hook.lua` | `Scripts\Hooks\missile_fx_hook.lua` | DCS start |
| Hook logic | `src/missile_fx/mfx_logic.lua` | `Scripts\MissileFX\mfx_logic.lua` | live |

How the hook reaches the renderer:
- The camera and model time go over UDP to `127.0.0.1:42071`, one packet per frame.
- Missile bursts go to `Scripts\MissileFX\mfx_events.txt`.
- The renderer writes a heartbeat file there. Without a fresh heartbeat the hook sends nothing.

How the renderer fits its bursts into DCS's picture (camera, depth, draw order, cloud occlusion) is in `docs/CAMERA.md`.

```
cd addon && ./build.sh                     # native tests + MinGW cross-build (needs mingw-w64-gcc, clang, and the
                                           # ReShade headers in addon/third_party/reshade - build.sh prints the clone)
python3 tests/check.py                     # the real hook under a stubbed DCS (needs luajit)
python3 -I tools/make_release.py 0.5       # player zip -> build/release/
./deploy.sh core | lua | status            # dev-box deployment (LAN, ssh)
```

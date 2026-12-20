#!/bin/bash
# Copy the built add-on to the DCS box (LAN; MFX_BOX_HOST=100.118.105.27 for the tailnet).
#   ./deploy.sh install   loader + core into G:\DCS World OpenBeta\bin (loader takes effect at the NEXT DCS start)
#                         and creates bin\missile_fx\disabled, so nothing runs until ./deploy.sh enable
#   ./deploy.sh core      replace the core (+ impacts.hlsl, impacts.json); a running DCS hot-reloads it (no restart)
#   ./deploy.sh impacts   shader + config only (reloaded live within ~0.5 s)
#   ./deploy.sh detonate [WEAPON KG SPEED RANGE]   test detonation ahead of the camera (default AIM-54)
#   ./deploy.sh enable | disable   remove / create bin\missile_fx\disabled (live)
#   ./deploy.sh capture [N]        ask the running core for an N-frame capture (default 2)
#   ./deploy.sh status             print bin\missile_fx\status.txt and the tail of the logs
#   ./deploy.sh fetch              copy bin\missile_fx\captures\ to captures/
#   ./deploy.sh uninstall          remove the loader from bin (next DCS start runs without it)
#   ./deploy.sh range | range-off  the test range (src/missile_fx/mfx_range.lua) on / off in the running mission (live)
#   ./deploy.sh lua                the hook: src/missile_fx/mfx_logic.lua -> Saved Games\DCS.openbeta\Scripts\MissileFX\ (live),
#                                  src/missile_fx_hook.lua -> Scripts\Hooks\ (next DCS start)
set -euo pipefail
cd "$(dirname "$0")"
HOST="${MFX_BOX_HOST:-192.168.1.76}"
SSH_OPTS=(-o UserKnownHostsFile="$PWD/box_known_hosts" -o BatchMode=yes -o ConnectTimeout=8 -i "$HOME/.ssh/id_ed25519_dcsbox" -o IdentitiesOnly=yes)
TARGET="jaek snaek@$HOST"
BIN='G:\DCS World OpenBeta\bin'
BINF='G:/DCS World OpenBeta/bin'
quiet() { grep -v -i "post-quantum\|store now\|upgraded" || true; }
run() { ssh "${SSH_OPTS[@]}" "$TARGET" "$1" 2>&1 | quiet; }
put() { scp -q "${SSH_OPTS[@]}" "$1" "$TARGET:$2" 2>&1 | quiet; }

case "${1:-}" in
install)
  run "if not exist \"$BIN\\missile_fx\" mkdir \"$BIN\\missile_fx\""
  run "echo disabled by deploy.sh install > \"$BIN\\missile_fx\\disabled\""
  put build/mfx_core.dll "$BINF/missile_fx/mfx_core.dll.new"
  run "move /Y \"$BIN\\missile_fx\\mfx_core.dll.new\" \"$BIN\\missile_fx\\mfx_core.dll\""
  put build/mfx_loader.addon64 "$BINF/mfx_loader.addon64.new"
  run "move /Y \"$BIN\\mfx_loader.addon64.new\" \"$BIN\\mfx_loader.addon64\""
  run "dir \"$BIN\\mfx_loader.addon64\" \"$BIN\\missile_fx\""
  ;;
core)
  put shaders/impacts.hlsl "$BINF/missile_fx/impacts.hlsl.new"   # (swapped in whole: DCS reads it as soon as it changes)
  run "move /Y \"$BIN\\missile_fx\\impacts.hlsl.new\" \"$BIN\\missile_fx\\impacts.hlsl\""
  put ../config/impacts.json "$BINF/missile_fx/impacts.json"
  put ../config/impacts_classic.json "$BINF/missile_fx/impacts_classic.json"
  put build/mfx_core.dll "$BINF/missile_fx/mfx_core.dll.new"
  run "move /Y \"$BIN\\missile_fx\\mfx_core.dll.new\" \"$BIN\\missile_fx\\mfx_core.dll\""
  ;;
impacts)
  put shaders/impacts.hlsl "$BINF/missile_fx/impacts.hlsl.new"   # (swapped in whole: DCS reads it as soon as it changes)
  run "move /Y \"$BIN\\missile_fx\\impacts.hlsl.new\" \"$BIN\\missile_fx\\impacts.hlsl\""
  put ../config/impacts.json "$BINF/missile_fx/impacts.json"
  put ../config/impacts_classic.json "$BINF/missile_fx/impacts_classic.json"
  ;;
detonate) run "echo ${2:-AIM_54A_Mk47} ${3:-60.8} ${4:-723} ${5:-450} > \"$BIN\\missile_fx\\detonate_now\"" ;;
enable)  run "del \"$BIN\\missile_fx\\disabled\"" ;;
disable) run "echo disabled > \"$BIN\\missile_fx\\disabled\"" ;;
capture) run "echo ${2:-2} > \"$BIN\\missile_fx\\capture_now\"" ;;
status)
  run "type \"$BIN\\missile_fx\\status.txt\""
  echo "--- mfx_loader.log"; run "powershell -NoProfile -Command Get-Content -Tail 15 '$BIN\\missile_fx\\mfx_loader.log'"
  echo "--- mfx.log"; run "powershell -NoProfile -Command Get-Content -Tail 40 '$BIN\\missile_fx\\mfx.log'"
  ;;
fetch)
  mkdir -p ../captures
  scp -q -r "${SSH_OPTS[@]}" "$TARGET:$BINF/missile_fx/captures/*" ../captures/ 2>&1 | quiet
  ls -la ../captures
  ;;
uninstall) run "del \"$BIN\\mfx_loader.addon64\"" ;;
range)
  # the test range (src/missile_fx/mfx_range.lua): the hook runs it in the mission while the file is there
  put ../src/missile_fx/mfx_range.lua "Saved Games/DCS.openbeta/Scripts/MissileFX/mfx_range.lua.new"
  run "move /Y \"%USERPROFILE%\\Saved Games\\DCS.openbeta\\Scripts\\MissileFX\\mfx_range.lua.new\" \"%USERPROFILE%\\Saved Games\\DCS.openbeta\\Scripts\\MissileFX\\mfx_range.lua\""
  ;;
range-off) run "del \"%USERPROFILE%\\Saved Games\\DCS.openbeta\\Scripts\\MissileFX\\mfx_range.lua\"" ;;
lua)
  # the hook: logic -> Scripts\MissileFX\ (reloaded live), loader -> Scripts\Hooks\missile_fx_hook.lua (read at DCS start),
  # desktop toggle -> the box's missile_fx\box\
  SG='%USERPROFILE%\Saved Games\DCS.openbeta\Scripts'
  run "if not exist \"$SG\\MissileFX\" mkdir \"$SG\\MissileFX\""
  put ../src/missile_fx/mfx_logic.lua "Saved Games/DCS.openbeta/Scripts/MissileFX/mfx_logic.lua.new"
  run "move /Y \"$SG\\MissileFX\\mfx_logic.lua.new\" \"$SG\\MissileFX\\mfx_logic.lua\""
  put ../src/missile_fx_hook.lua "Saved Games/DCS.openbeta/Scripts/Hooks/missile_fx_hook.lua"
  put ../box/missile_fx_toggle.ps1 "missile_fx/box/missile_fx_toggle.ps1"
  run "dir \"$SG\\MissileFX\\mfx_logic.lua\" \"$SG\\Hooks\\missile_fx_hook.lua\""
  ;;
*) sed -n 2,12p "$0"; exit 2 ;;
esac

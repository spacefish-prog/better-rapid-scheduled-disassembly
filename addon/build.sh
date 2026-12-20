#!/bin/bash
# Build the missile_fx add-on with the MinGW-w64 cross compiler (pacman: mingw-w64-gcc).
#   ./build.sh          -> build/mfx_loader.addon64, build/mfx_core.dll (+ native math test)
#   ./build.sh test     -> native math test only
# Everything links statically (libgcc, libstdc++, winpthread): the DLLs need nothing on the box but Windows,
# d3d11 and (loaded at run time) d3dcompiler_47.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
RS=third_party/reshade/include
[ -d "$RS" ] || { echo "missing $RS: git clone --depth 1 --branch v6.8.0 https://github.com/crosire/reshade third_party/reshade"; exit 1; }

clang++ -std=c++20 -O1 -Wall -Wextra -o build/test_math tests/test_math.cpp
./build/test_math
clang++ -std=c++20 -O2 -Wall -Wextra -o build/test_wake tests/test_wake.cpp
./build/test_wake ..
clang++ -std=c++20 -O2 -Wall -Wextra -Wno-missing-field-initializers -o build/test_plume tests/test_plume.cpp
./build/test_plume ..
# the shader's trail surface against its CPU copy: its own text, HLSL's marks taken out
sed -n '/^float3 gnoise_grad/,/^float tube_erosion/p' shaders/impacts.hlsl | sed '$d' | sed -E 's/\[(branch|loop|unroll|flatten)\]//g; s/\bout float /float\& /g' > build/surface.inc
clang++ -std=c++20 -O2 -w -o build/test_shader tests/test_shader.cpp
./build/test_shader
clang++ -std=c++20 -O2 -Wall -Wextra -o build/test_impacts tests/test_impacts.cpp
./build/test_impacts ..
clang++ -std=c++20 -O2 -Wall -Wextra -Wno-missing-field-initializers -o build/test_trail_occlusion tests/test_trail_occlusion.cpp
./build/test_trail_occlusion
[ "${1:-}" = test ] && exit 0

# ReShade (MSVC) and MinGW return structs from C++ methods differently: any ReShade API call that RETURNS a struct
# crashes (DCS crash 2026-11-24, sc->get_current_back_buffer()). Refuse them; use native D3D11 instead.
FORBIDDEN='get_resource_desc|get_resource_from_view|get_back_buffer|get_current_back_buffer|get_resource_view_desc|get_resource_view\b|get_pipeline_layout_param|get_descriptor_heap_offset|get_resource_region|get_render_targets|get_depth_stencil'
forbidden_calls() { for f in "$@"; do sed 's://.*$::' "$f" | grep -nE "(->|\.)($FORBIDDEN)\(" | sed "s|^|$f:|"; done; }
if [ -n "$(forbidden_calls src/*.cpp)" ]; then forbidden_calls src/*.cpp; echo "build refused: struct-returning ReShade API call (see core.cpp 'native D3D11 access')"; exit 1; fi
CXX=x86_64-w64-mingw32-g++
command -v $CXX >/dev/null || { echo "no $CXX - install mingw-w64-gcc"; exit 1; }
FLAGS="-std=c++20 -O2 -Wall -Wextra -Wno-attributes -Wno-unknown-pragmas -Wno-cast-function-type -Wno-ignored-qualifiers -Wno-missing-field-initializers -shared -static -static-libgcc -static-libstdc++ -Ishim -I$RS -DWIN32_LEAN_AND_MEAN -DNOMINMAX -D_WIN32_WINNT=0x0A00"
$CXX $FLAGS -o build/mfx_loader.addon64 src/loader.cpp
# MFX_EXTRA_INCLUDE: an optional extra include folder for local, unpublished additions
$CXX $FLAGS ${MFX_EXTRA_INCLUDE:+-I"$MFX_EXTRA_INCLUDE"} -o build/mfx_core.dll src/core.cpp -ld3d11 -luuid -lws2_32 -lshell32 -lole32
x86_64-w64-mingw32-strip --strip-debug build/mfx_loader.addon64 build/mfx_core.dll
# a thread_local with a destructor links in the C++ runtime's per-thread destructor key; unloading the DLL then
# deadlocks in the threads runtime's own key lock (DCS hung on exit after any burst, 2026-12-12)
for f in build/mfx_loader.addon64 build/mfx_core.dll; do
  if x86_64-w64-mingw32-nm "$f" | grep -q " __tcf_ZZN12_GLOBAL__N_1L8key_initEvE2ks$"; then
    echo "build refused: $f has a thread_local with a destructor (hangs DCS on exit) - keep such state in a normal object"; exit 1
  fi
done
for f in build/mfx_loader.addon64 build/mfx_core.dll; do
  echo "$f imports: $(x86_64-w64-mingw32-objdump -p "$f" | awk '/DLL Name/{print $3}' | tr '\n' ' ')"
  echo "$f exports: $(x86_64-w64-mingw32-objdump -p "$f" | awk '/\[Ordinal\/Name Pointer\] Table/{t=1;next} t&&NF==0{t=0} t{print $NF}' | tr '\n' ' ')"
done
ls -l build/mfx_loader.addon64 build/mfx_core.dll

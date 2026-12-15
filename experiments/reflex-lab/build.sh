#!/usr/bin/env bash
# Builds the reflex lab: native measurement programs and the WebAssembly modules used by docs/lab/.
# SRNet itself is used unmodified from the repository root. Emscripten (emcc) is needed for the web modules.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); SRNET=$(cd "$HERE/../.." && pwd); OUT=${OUT:-$SRNET/docs/lab}; BIN=${BIN:-$HERE/bin}
mkdir -p "$BIN"
g++ -O2 -std=c++17 -I"$SRNET" -I"$HERE/cartpole" "$HERE/cartpole/measure.cpp" -o "$BIN/measure_cartpole"
g++ -O2 -std=c++17 -I"$SRNET" -I"$HERE/drone/src" "$HERE/drone/measure.cpp" -o "$BIN/measure_drone"
[ "${NATIVE_ONLY:-0}" = 1 ] && exit 0
EXP=_cp_init,_cp_tick,_cp_get,_cp_set
emcc -O3 -std=c++17 -I"$SRNET" -I"$HERE/cartpole" "$HERE/cartpole/wasm_api.cpp" -o "$OUT/srnet_cartpole.js" -sMODULARIZE=1 -sEXPORT_NAME=SRNetCartPole -sEXPORTED_FUNCTIONS=$EXP -sENVIRONMENT=web,node
emcc -O3 -std=c++17 -I"$SRNET" -I"$HERE/cartpole" "$HERE/cartpole/wasm_api.cpp" -o "$OUT/srnet_cartpole_js.js" -sWASM=0 -sMODULARIZE=1 -sEXPORT_NAME=SRNetCartPoleJS -sEXPORTED_FUNCTIONS=$EXP -sENVIRONMENT=web,node
EXP=_dr_init,_dr_storm,_dr_tick,_dr_get
emcc -O3 -std=c++17 -I"$SRNET" -I"$HERE/drone/src" "$HERE/drone/src/wasm_api.cpp" -o "$OUT/srnet_drone.js" -sMODULARIZE=1 -sEXPORT_NAME=SRNetDrone -sEXPORTED_FUNCTIONS=$EXP -sENVIRONMENT=web,node
emcc -O3 -std=c++17 -I"$SRNET" -I"$HERE/drone/src" "$HERE/drone/src/wasm_api.cpp" -o "$OUT/srnet_drone_js.js" -sWASM=0 -sMODULARIZE=1 -sEXPORT_NAME=SRNetDroneJS -sEXPORTED_FUNCTIONS=$EXP -sENVIRONMENT=web,node

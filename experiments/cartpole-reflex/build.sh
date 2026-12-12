#!/usr/bin/env bash
# Builds the native benchmark and the browser module. Run from the repository root.
set -euo pipefail
D=experiments/cartpole-reflex
g++ -O2 -std=c++17 -Wall -Wextra -I. -I$D/src $D/src/bench.cpp -o $D/bench
EXP=_cp_init,_cp_tick,_cp_get,_cp_set
emcc -O3 -std=c++17 -I. -I$D/src $D/src/wasm_api.cpp -o $D/web/srnet_cartpole.js -sMODULARIZE=1 -sEXPORT_NAME=SRNetCartPole -sEXPORTED_FUNCTIONS=$EXP -sENVIRONMENT=web,node
emcc -O3 -std=c++17 -I. -I$D/src $D/src/wasm_api.cpp -o $D/web/srnet_cartpole_js.js -sWASM=0 -sMODULARIZE=1 -sEXPORT_NAME=SRNetCartPoleJS -sEXPORTED_FUNCTIONS=$EXP -sENVIRONMENT=web,node
echo "built: $D/bench and $D/web/srnet_cartpole.{js,wasm} + srnet_cartpole_js.js"

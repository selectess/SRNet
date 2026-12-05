#!/usr/bin/env bash
# SRNet v1.0 — Live Real-Flux Demo (macOS / Linux)
#
# Feeds REAL host telemetry (plug_macos.py or plug_linux.py) into the frozen
# srnet binary, injects a controlled CPU/IO perturbation mid-run, and reports
# the observed state trajectory HOMEOSTASIS -> DOUBT -> REFLEX -> HOMEOSTASIS
# with detection latency.
#
# Usage:  bash examples/live_demo.sh [--edge|--server] [--seconds N] [--hz HZ]
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

MODE="server"; SECONDS=48; HZ=10
while [ $# -gt 0 ]; do case "$1" in
  --edge) MODE="edge";; --server) MODE="server";;
  --seconds) SECONDS="$2"; shift;; --hz) HZ="$2"; shift;;
  *) echo "unknown arg: $1" >&2; exit 2;; esac; shift; done

# 1. Build the frozen binary if missing (bit-exact source, -Werror)
if [ ! -x ./srnet ]; then
  CXX="$(command -v clang++ || command -v g++)"
  "$CXX" -O3 -std=c++17 -Wall -Wextra -Werror -I. srnet.cpp -o srnet
fi

# 2. Pick the OS plug
if [ "$(uname -s)" = "Darwin" ]; then PLUG=plug_macos.py; else PLUG=plug_linux.py; fi
[ -f "$PLUG" ] || { echo "plug not found: $PLUG" >&2; exit 1; }

TICKS=$(( SECONDS * HZ ))
OUT="$(mktemp -t srnet_live_demo).jsonl"
CALM_TICKS=$(( 12 * HZ ))          # ~12 s of calm baseline before perturbation
BURST_TICKS=$(( 8 * HZ ))          # ~8 s perturbation

echo "== SRNet v1.0 live demo =="
echo "mode=$MODE hz=$HZ ticks=$TICKS plug=$PLUG"
echo "stream -> $OUT"

# 3. Perturbation injector: real CPU+IO burn starting after the calm window
(
  sleep $(( CALM_TICKS / HZ ))
  echo "[demo] perturbation ON  (t≈$((CALM_TICKS/HZ))s)"
  python3 - <<'PY' &
import threading, subprocess, time
def burn():
    end=time.time()+7
    x=0.0
    while time.time()<end:
        for i in range(200000): x+=i*1.000001
ts=[threading.Thread(target=burn) for _ in range(4)]; [t.start() for t in ts]
subprocess.run(["dd","if=/dev/zero","of=/tmp/srnet_demo_load.bin","bs=1m","count=48"],capture_output=True)
[t.join() for t in ts]
PY
  wait
  echo "[demo] perturbation OFF (t≈$(( (CALM_TICKS+BURST_TICKS)/HZ ))s)"
) &
PIDSRNET=""

# 4. Pipeline: plug -> srnet (full JSONL tick stream for latency analysis)
python3 "$PLUG" --mode "$MODE" --hz "$HZ" --ticks "$TICKS" \
  | ./srnet run --mode "$MODE" --in stdin:// --out "jsonl://$OUT" &
SRV=$!

# 5. Live tail of state transitions
( sleep 1; tail -f "$OUT" 2>/dev/null | python3 -u -c '
import sys, json
last=None
for line in sys.stdin:
    try:
        d=json.loads(line); s=d.get("state")
    except Exception:
        continue
    if s!=last:
        print("[live] t=%5d  state -> %s" % (d.get("t",-1), s), flush=True)
        last=s
' ) &
TAILPID=$!

wait $SRV || true
sleep 0.3; kill $TAILPID 2>/dev/null || true

# 6. Offline analysis: trajectory + detection latency
echo "== analysis =="
python3 - "$OUT" "$CALM_TICKS" "$HZ" <<'PY'
import sys, json
path, calm_end = sys.argv[1], int(sys.argv[2])
rows=[json.loads(l) for l in open(path) if l.strip()]
print(f"ticks={len(rows)}")
from collections import Counter
print("states:", dict(Counter(r["state"] for r in rows)))
# transitions
trans=[]; prev=None
for r in rows:
    if r["state"]!=prev:
        trans.append((r["t"], r["state"])); prev=r["state"]
print("transitions:", trans[:14])
# latency: first alert at/after perturbation start (calm_end), ignoring pre-existing blips
alerts=[r["t"] for r in rows if r["state"] in ("DOUBT","REFLEX") and r["t"]>=calm_end]
if alerts:
    lat=(min(alerts)-calm_end)
    print("first alert tick=%d  detection latency ≈ %d ticks (%.1fs @%dHz)" % (min(alerts), lat, lat/float(sys.argv[3] if len(sys.argv)>3 else 10), int(sys.argv[3]) if len(sys.argv)>3 else 10))
else:
    print("no DOUBT/REFLEX raised during perturbation window")
# recovery: last non-HOMEOSTASIS tick
nonhome=[r["t"] for r in rows if r["state"]!="HOMEOSTASIS"]
if nonhome: print(f"alert window: ticks {min(nonhome)}..{max(nonhome)}")
PY
rm -f "$OUT" /tmp/srnet_demo_load.bin
echo "== demo done =="

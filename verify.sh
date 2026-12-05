#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]:-$0}")" 2>/dev/null || true

CXX="${CXX:-$(command -v clang++ || command -v g++)}"
echo "[1/5] Compiling srnet (-O3 -std=c++17 -Wall -Wextra -Werror) with $CXX..."
"$CXX" -O3 -std=c++17 -Wall -Wextra -Werror -I. srnet.cpp -o srnet

echo "[2/5] Running srnet verify (EDGE + SERVER endurance, WN, corruption <50)..."
./srnet verify

echo "[3/5] Running srnet bench (reproducible 10-attack cyber benchmark)..."
./srnet bench

echo "[4/5] Testing native POSIX Ports (unix:// + jsonl:// + --on-change --debounce 2)..."
python3 - << 'PY'
import json, os, socket, subprocess, tempfile, time

sock_path = os.path.join(tempfile.gettempdir(), f"srnet_test_{os.getpid()}.sock")
log_path  = os.path.join(tempfile.gettempdir(), f"srnet_test_{os.getpid()}.jsonl")
for p in (sock_path, log_path):
    if os.path.exists(p): os.remove(p)

proc = subprocess.Popen(
    ["./srnet", "run", "--mode", "edge", "--in", f"unix://{sock_path}",
     "--out", f"jsonl://{log_path}", "--on-change", "--debounce", "2"]
)
for _ in range(50):
    if os.path.exists(sock_path): break
    time.sleep(0.02)

s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.connect(sock_path)
for t in range(120):
    s.sendall(b"10,20,5,30,15,8\n")
s.close()
assert proc.wait(timeout=5) == 0
lines = [json.loads(l) for l in open(log_path) if l.strip()]
assert len(lines) >= 2 and lines[-1]["state"] == "HOMEOSTASIS", f"Bad port output: {lines}"
os.remove(log_path)
print(f"POSIX unix:// -> jsonl:// (--on-change --debounce 2) -> PASS ({len(lines)} transitions, final={lines[-1]['state']})")
PY

echo "[5/5] Testing SIGSTOP/SIGCONT resilience on BOTH edge and server..."
python3 - << 'PY'
import json, signal, subprocess, time
for mode, row in [("edge", "10,20,5,30,15,8\n"), ("server", "10,20,5,30,15,8,12,4,25\n")]:
    p = subprocess.Popen(["./srnet", "run", "--mode", mode], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    for _ in range(100): p.stdin.write(row); p.stdin.flush(); p.stdout.readline()
    p.send_signal(signal.SIGSTOP); time.sleep(0.3); p.send_signal(signal.SIGCONT)
    last = None
    for _ in range(50): p.stdin.write(row); p.stdin.flush(); last = json.loads(p.stdout.readline())
    p.stdin.close(); rc = p.wait(timeout=5)
    assert rc == 0 and last["state"] == "HOMEOSTASIS", f"{mode} failed: {last}"
    print(f"SIGSTOP/SIGCONT ({mode}) -> PASS (exit={rc}, state={last['state']})")
PY

python3 -m py_compile plug_linux.py plug_macos.py plug_action.py
echo "ALL SRNet v1.0 PORTS & PLUGS CHECKS PASSED."

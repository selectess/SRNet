#!/usr/bin/env python3
"""SRNet Prometheus exporter — reads morphism JSONL on stdin, serves /metrics.

Usage:
  python3 plug_macos.py --mode server --hz 10 | \
  ./srnet run --mode server --in stdin:// --out jsonl://- | \
  python3 examples/plug_prometheus.py --port 9109

Handles BOTH output schemas:
  SERVER: {"state","r1_7":[7],"doubt":scalar,...}
  EDGE:   {"state","r1_sout":int,"r1_uni":int,"doubt":[2],...}

Metrics:
  srnet_state{state="..."}        gauge 0/1 (one-hot)
  srnet_doubt                     gauge [0,1]
  srnet_ticks_total               counter
  srnet_reflex_episodes_total     counter (REFLEX entries)
  srnet_r1_7{domain="0".."6"}      gauge (SERVER)
  srnet_r1_sout / srnet_r1_uni     gauge (EDGE)
"""
import argparse, json, sys, threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

STATE_NAMES = ["LEARNING", "HOMEOSTASIS", "DOUBT", "REFLEX"]
_lock = threading.Lock()
_state = {s: 0.0 for s in STATE_NAMES}
_doubt = 0.0
_r17 = [0.0] * 7
_r_sout = 0.0
_r_uni = 0.0
_ticks = 0
_reflex_episodes = 0
_prev_state = None

def _scalar(v):
    if isinstance(v, list):
        return max((float(x) for x in v), default=0.0)
    try:
        return float(v)
    except Exception:
        return 0.0

def ingest(line):
    global _doubt, _ticks, _reflex_episodes, _prev_state
    global _r_sout, _r_uni
    try:
        m = json.loads(line)
    except Exception:
        return
    st = m.get("state", "")
    with _lock:
        for s in STATE_NAMES:
            _state[s] = 1.0 if st == s else 0.0
        _doubt = _scalar(m.get("doubt", 0.0))
        r = m.get("r1_7")
        if isinstance(r, list):
            for i in range(7):
                _r17[i] = float(r[i]) if i < len(r) else 0.0
        else:
            _r_sout = _scalar(m.get("r1_sout", 0))
            _r_uni = _scalar(m.get("r1_uni", 0))
        _ticks += 1
        if st == "REFLEX" and _prev_state != "REFLEX":
            _reflex_episodes += 1
        _prev_state = st

def render():
    with _lock:
        lines = [
            "# HELP srnet_state Current SRNet morphism state (one-hot).",
            "# TYPE srnet_state gauge",
        ]
        for s in STATE_NAMES:
            lines.append('srnet_state{state="%s"} %.0f' % (s, _state[s]))
        lines += [
            "# HELP srnet_doubt Doubt-Loop tension observable [0,1].",
            "# TYPE srnet_doubt gauge",
            "srnet_doubt %.6f" % _doubt,
            "# HELP srnet_ticks_total Ticks processed by SRNet.",
            "# TYPE srnet_ticks_total counter",
            "srnet_ticks_total %d" % _ticks,
            "# HELP srnet_reflex_episodes_total REFLEX episode entries (edges).",
            "# TYPE srnet_reflex_episodes_total counter",
            "srnet_reflex_episodes_total %d" % _reflex_episodes,
            "# HELP srnet_r1_7 Per-domain R1 sentinel flag (SERVER mode).",
            "# TYPE srnet_r1_7 gauge",
        ]
        for i, v in enumerate(_r17):
            lines.append('srnet_r1_7{domain="%d"} %.0f' % (i, v))
        lines += [
            "# HELP srnet_r1_sout EDGE-mode S_out sentinel flag.",
            "# TYPE srnet_r1_sout gauge",
            "srnet_r1_sout %.0f" % _r_sout,
            "# HELP srnet_r1_uni EDGE-mode universal sentinel flag.",
            "# TYPE srnet_r1_uni gauge",
            "srnet_r1_uni %.0f" % _r_uni,
        ]
    return "\n".join(lines) + "\n"

class H(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.split("?")[0] in ("/metrics", "/"):
            body = render().encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; version=0.0.4")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404); self.end_headers()
    def log_message(self, *a):
        pass

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=9109)
    ap.add_argument("--host", default="0.0.0.0")
    args = ap.parse_args()
    srv = ThreadingHTTPServer((args.host, args.port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print("[plug_prometheus] /metrics on http://%s:%d/metrics" % (args.host, args.port), file=sys.stderr)
    for line in sys.stdin:
        ingest(line)

if __name__ == "__main__":
    main()

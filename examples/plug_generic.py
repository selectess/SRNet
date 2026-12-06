#!/usr/bin/env python3
"""SRNet Generic Input Plug — ANY JSON telemetry source -> SRNet tick stream.

SRNet's input contract is one line of N comma/space-separated floats per tick:
  EDGE   : 6 values  (load-like pressure, faults, deltas, memory, io)
  SERVER : 9 values  (per-domain instantaneous derivatives)

This plug accepts JSON Lines on stdin (or a file) and projects chosen numeric
fields into that contract — so Prometheus textfile exports, APM metrics,
custom app telemetry, syslog-derived counters, or lab sensor JSON all feed
SRNet with zero C++ changes.

Input formats accepted (one JSON object per line):
  {"cpu": 12.3, "mem": 45.6, ...}            flat object
  {"metrics": {"cpu": 12.3, ...}}            nested under "metrics"
  {"values": [12.3, 45.6, ...]}              positional array

Field selection:
  --fields cpu,mem,io,...   explicit ordered list (missing/non-numeric -> 0.0)
  (default)                 all numeric values of the object, in document order

Usage:
  # EDGE mode, explicit mapping
  tail -f app_metrics.jsonl | python3 examples/plug_generic.py \
      --mode edge --fields cpu,mem_delta,page_faults,pageouts,cow,pids | \
      ./srnet run --mode edge --in stdin:// --out jsonl://-

  # SERVER mode, positional array
  python3 examples/plug_generic.py --mode server --fields - < stream.jsonl \
      | ./srnet run --mode server --in stdin:// --out jsonl://alerts.jsonl

  # Replay a file at realistic rate
  python3 examples/plug_generic.py --mode edge --hz 10 --fields a,b,c,d,e,f \
      --in-file metrics.jsonl | ./srnet run --mode edge --in stdin://
"""
import argparse, json, sys, time


def _num(v):
    try:
        f = float(v)
        return f if f == f and abs(f) != float("inf") else 0.0  # NaN/Inf -> 0.0
    except (TypeError, ValueError):
        return 0.0


def extract(obj):
    """Return list of numeric values from one JSON object."""
    if isinstance(obj, list):
        return [_num(x) for x in obj]
    if isinstance(obj, dict):
        if isinstance(obj.get("metrics"), dict):
            obj = obj["metrics"]
        elif isinstance(obj.get("values"), list):
            return [_num(x) for x in obj["values"]]
        return [_num(v) for v in obj.values() if isinstance(v, (int, float))]
    return []


def pick(obj, fields):
    """Map explicit field names (dot-paths allowed) to ordered values."""
    out = []
    for f in fields:
        cur = obj
        for part in f.split("."):
            cur = cur.get(part) if isinstance(cur, dict) else None
            if cur is None:
                break
        out.append(_num(cur))
    return out


def main():
    ap = argparse.ArgumentParser(description="SRNet generic JSON -> tick-stream adapter")
    ap.add_argument("--mode", choices=["edge", "server"], default="edge")
    ap.add_argument("--hz", type=float, default=0, help="0 = as-fast-as-input (realtime pacing optional)")
    ap.add_argument("--ticks", type=int, default=0, help="0 = all input")
    ap.add_argument("--fields", default="", help="comma-separated field names, or '-' for positional values")
    ap.add_argument("--in-file", default="", help="read JSONL from file instead of stdin")
    args = ap.parse_args()

    need = 9 if args.mode == "server" else 6
    fields = [f.strip() for f in args.fields.split(",") if f.strip()]
    use_positional = (args.fields.strip() == "-")
    src = open(args.in_file) if args.in_file else sys.stdin

    dt = 1.0 / args.hz if args.hz > 0 else 0.0
    n = 0
    for line in src:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue

        if use_positional:
            vals = extract(obj)[:need]
        elif fields:
            vals = pick(obj, fields)
        else:
            vals = extract(obj)

        vals = (vals + [0.0] * need)[:need]
        print(",".join(f"{v:.6g}" for v in vals), flush=True)
        n += 1
        if args.ticks and n >= args.ticks:
            break
        if dt:
            time.sleep(dt)


if __name__ == "__main__":
    main()

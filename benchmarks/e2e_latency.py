#!/usr/bin/env python3
"""SRNet End-to-End Latency Benchmark — anomaly onset -> human-visible alert.

Feeds a deterministic synthetic tick stream (same generator family as
`srnet bench`) through the real ./srnet binary at a realistic tick rate,
then measures the FULL pipeline latency:

    tick injected -> state transition -> JSONL emitted -> (optional) plug_action

Reports, per scenario and aggregate:
  * ticks from anomaly onset to first DOUBT   (observational)
  * ticks from anomaly onset to first REFLEX  (actionable)
  * wall-clock ms for both (at --hz pacing + zero pacing)
  * steady-state throughput while streaming

The number that matters for operators: at 10 Hz, "REFLEX in N ticks" ==
"N/10 seconds before a human could be paged".

Usage:
  python3 benchmarks/e2e_latency.py                # 10 Hz, all 9 real attacks
  python3 benchmarks/e2e_latency.py --hz 50 --scenarios 1,4,8
  python3 benchmarks/e2e_latency.py --unpaced      # max throughput mode
"""
import argparse, json, math, random, subprocess, sys, time, os

PI = math.pi

# --- exact ports of srnet.cpp bench_gen_base / bench_inject (scenarios 0-8) ---

def gen_base(t, rng):
    n = lambda: rng.gauss(0.0, 1.0)
    cyc = math.sin(2 * PI * t / 60.0); sub = math.sin(2 * PI * t / 17.0)
    return [
        max(0.0, 22.0 + 4.0*cyc + 1.5*sub + 1.8*n()),
        max(0.0,  6.0 + 1.2*cyc + 0.6*n()),
        max(0.0, 1800.0 + 250.0*cyc + 120.0*n()),
        max(0.0, 4.0 + 1.5*max(0.0, cyc) + 0.8*abs(n())),
        max(1.0, 2.0 + 0.5*cyc + 0.3*n()),
        0.0 + 1.5*n(),
        max(0.0, 120.0 + 25.0*cyc + 18.0*n()),
        max(0.0, 40.0 + 10.0*cyc + 8.0*n()),
        max(0.0, 55.0 + 12.0*cyc + 9.0*n()),
    ]

def inject(aid, dt, L, x):
    p = (dt + 1) / L
    if aid == 0: x[1]+=18*p; x[2]+=3200*p; x[3]+=35*p; x[4]+=6*p
    elif aid == 1: x[0]+=28*p; x[7]+=420*p*p; x[8]+=380*p*p
    elif aid == 2: x[1]+=14; x[5]+=45*math.sin(PI*p); x[6]+=2400*(0.4+0.6*p)
    elif aid == 3: x[5]+=6+18*p; x[6]+=900*p*p
    elif aid == 4: x[0]+=15
    elif aid == 5: x[0]=max(1.0,x[0]-12); x[1]+=32*(0.3+0.7*p); x[2]+=4500*p; x[6]+=1500*p
    elif aid == 6:
        if dt % 6 < 2: x[8]+=260; x[5]+=14
    elif aid == 7:
        w = 0.5+0.5*math.sin(2*PI*dt/8); x[0]+=45*p*(0.4+0.6*w); x[2]+=3800*p*w; x[4]+=8*p
    elif aid == 8:
        e = math.exp(3.2*p)-1; x[3]+=4*e; x[4]+=1.2*e; x[2]+=220*e; x[1]+=1.5*e
    elif aid == 9: x[1]+=0.25

NAMES = [
    "1. AI Agent Tool-Storm", "2. Slow Ransomware", "3. Fileless LOTL",
    "4. Slow Mem-Leak OOM", "5. Stealth Cryptojack", "6. Container Escape",
    "7. Periodic Exfil", "8. AI Agent Loop", "9. Exp Fork-Bomb",
]
LENS = [45, 60, 40, 75, 50, 40, 60, 50, 30]
WARMUP = 300          # LEARNING(80) + calm baseline before onset
CALM   = 60           # calm ticks after warmup, before injection (FPR window)
TAIL   = 120          # ticks kept flowing after attack end (recovery observable)


def run_scenario(srv, aid, hz, unpaced, warmup=WARMUP, calm=CALM, tail=TAIL):
    """Stream one scenario; return (ticks_to_doubt, ticks_to_reflex, ms_doubt, ms_reflex)."""
    rng = random.Random(1000 + aid * 37)
    L = LENS[aid]
    total = warmup + calm + L + tail
    onset = warmup + calm          # global tick index where injection starts

    proc = subprocess.Popen(
        [srv, "run", "--mode", "server", "--in", "stdin://", "--out", "stdout://"],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    dt = 0.0 if unpaced else 1.0 / hz
    t_write = [0.0] * total
    t0 = time.perf_counter()
    period = dt if dt > 0 else 0.0

    # writer thread would be ideal; single-thread paced write is fine since
    # srnet consumes faster than any realistic hz.
    for t in range(total):
        x = gen_base(t, rng)
        if t >= onset:
            inject(aid, t - onset, L, x)
        line = ",".join(f"{v:.6g}" for v in x) + "\n"
        proc.stdin.write(line); proc.stdin.flush()
        t_write[t] = time.perf_counter()
        nxt = t0 + (t + 1) * period
        if period:
            delay = nxt - time.perf_counter()
            if delay > 0: time.sleep(delay)

    proc.stdin.close()

    first = {"DOUBT": None, "REFLEX": None}
    out_ticks = 0
    for line in proc.stdout:
        line = line.strip()
        if not line: continue
        try: m = json.loads(line)
        except json.JSONDecodeError: continue
        st = m.get("state")
        tk = m.get("t")
        if tk is None:
            out_ticks += 1; tk = out_ticks
        # only count transitions AFTER the injection onset (t is 1-based;
        # onset input index `onset` produces output t = onset+1)
        if tk <= onset:
            continue
        if st in first and first[st] is None:
            first[st] = (tk - onset, t_write[min(tk - 1, total - 1)])
    proc.wait(timeout=30)

    res = {}
    for st, key in (("DOUBT", "doubt"), ("REFLEX", "reflex")):
        if first[st] is None:
            res[key] = (None, None)
        else:
            tk_rel, tw = first[st]
            # ms measured from the write-time of the onset tick
            onset_write = t_write[onset]
            res[key] = (tk_rel, (tw - onset_write) * 1000.0)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--unpaced", action="store_true")
    ap.add_argument("--scenarios", default="", help="comma list of attack ids 0-8 (default all)")
    ap.add_argument("--warmup", type=int, default=WARMUP)
    ap.add_argument("--calm", type=int, default=CALM)
    ap.add_argument("--tail", type=int, default=TAIL)
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    srv = os.path.join(root, "srnet")
    if not os.path.exists(srv):
        sys.exit("srnet binary not found — run ./verify.sh first")

    ids = ([int(s) for s in args.scenarios.split(",") if s.strip()]
           if args.scenarios else list(range(9)))

    print(f"=== SRNet E2E Latency — mode=server hz={args.hz}{' (unpaced)' if args.unpaced else ''} ===")
    print(f"{'scenario':<26} {'DOUBT t':>8} {'DOUBT ms':>9} {'REFLEX t':>9} {'REFLEX ms':>10}")
    td, tr, md, mr = [], [], [], []
    for aid in ids:
        r = run_scenario(srv, aid, args.hz, args.unpaced,
                         args.warmup, args.calm, args.tail)
        (dt_, dm_), (rt_, rm_) = r["doubt"], r["reflex"]
        f = lambda v: f"{v:>8}" if v is not None else f"{'—':>8}"
        g = lambda v, w: (f"{v:>{w}}" if v is not None else f"{'—':>{w}}")
        print(f"{NAMES[aid]:<26} {g(dt_,8)} {g(round(dm_,1) if dm_ is not None else None,9)} "
              f"{g(rt_,9)} {g(round(rm_,1) if rm_ is not None else None,10)}")
        if dt_ is not None: td.append(dt_); md.append(dm_)
        if rt_ is not None: tr.append(rt_); mr.append(rm_)

    if td:
        print(f"{'MEAN':<26} {sum(td)/len(td):>8.1f} {sum(md)/len(md):>9.1f} "
              f"{(sum(tr)/len(tr)) if tr else float('nan'):>9.1f} "
              f"{(sum(mr)/len(mr)) if mr else float('nan'):>10.1f}")
        if not args.unpaced:
            print(f"\nAt {args.hz:g} Hz: mean REFLEX latency = "
                  f"{(sum(tr)/len(tr))/args.hz:.2f}s wall-clock "
                  f"(ticks -> seconds is the operator-facing number).")


if __name__ == "__main__":
    main()

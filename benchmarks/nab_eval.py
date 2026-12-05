#!/usr/bin/env python3
"""NAB benchmark eval for SRNet edge (e00363ee) — honest F1/AUROC/delay.
Each NAB file = univariate series + anomaly windows [start,end] (labels/combined_windows.json).
Features per tick (6ch edge): multi-scale deltas + rolling stats, robustly normalized on warmup.
Alert = r1_sout. Score = max(doubt) for AUROC.
"""
import json, math, os, subprocess, sys, csv
import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
SRNET = "/Users/mehdiwhb/Desktop/stpmc_prod/srnet_v1_release/SRNet_v1_Ports/srnet"
DATA = os.path.join(ROOT, "nab")
WINDOWS = json.load(open(os.path.join(DATA, "combined_windows.json")))

def load_series(path):
    ts, val = [], []
    with open(path) as f:
        r = csv.DictReader(f)
        for row in r:
            ts.append(row["timestamp"]); val.append(float(row["value"]))
    return ts, np.array(val, dtype=float)

def features(v):
    """6 channels from univariate series: multi-scale deltas + rolling abs-mean."""
    n = len(v)
    d1 = np.zeros(n); d3 = np.zeros(n); d10 = np.zeros(n)
    for i in range(1, n):
        d1[i] = v[i] - v[i-1]
        if i >= 3:  d3[i]  = v[i] - v[i-3]
        if i >= 10: d10[i] = v[i] - v[i-10]
    k = 5
    dma = np.convolve(np.abs(d1), np.ones(k)/k, mode="same")
    return np.stack([d1, d3, d10, dma, np.abs(d3), np.abs(d10)], axis=1)

def run_srnet(feat):
    """Stream 6-col CSV to srnet edge; return states, r1_sout, doubt_max per tick."""
    inp = "\n".join(",".join(f"{x:.6f}" for x in row) for row in feat) + "\n"
    p = subprocess.run([SRNET, "run", "--mode", "edge"], input=inp,
                       capture_output=True, text=True, timeout=300)
    states, alerts, scores = [], [], []
    for line in p.stdout.splitlines():
        try: m = json.loads(line)
        except: continue
        states.append(m["state"]); alerts.append(m.get("r1_sout", 0))
        d = m.get("doubt", [0, 0]); scores.append(max(d[0], d[1]))
    return states, np.array(alerts), np.array(scores)

def eval_file(path, rel):
    ts, v = load_series(path)
    if len(v) < 200: return None
    # robust normalize features on first 15% (warmup-ish)
    feat = features(v)
    w = max(20, int(0.15 * len(v)))
    mu = feat[:w].mean(0); sd = feat[:w].std(0) + 1e-9
    feat = np.clip((feat - mu) / sd, -8, 8)
    states, alerts, scores = run_srnet(feat)
    n = min(len(ts), len(alerts))
    # label per timestamp
    wins = WINDOWS.get(rel, [])
    lab = np.zeros(n, dtype=bool)
    for a, b in wins:
        for i, t in enumerate(ts[:n]):
            if a <= t <= b: lab[i] = True
    # window detection + delay
    det = 0; delays = []
    alert_idx = np.where(alerts[:n] > 0)[0]
    for a, b in wins:
        inside = [i for i in alert_idx if a <= ts[i] <= b]
        if inside:
            det += 1
            # delay vs window start (in ticks)
            si = next(i for i, t in enumerate(ts[:n]) if t >= a)
            delays.append(max(0, inside[0] - si))
    tp_w = det; fn_w = len(wins) - det
    pos = lab.sum(); neg = n - pos
    tp_t = int((alerts[:n] * lab).sum()); fp_t = int((alerts[:n] * (~lab)).sum())
    prec = tp_t / max(1, tp_t + fp_t); rec = tp_t / max(1, pos)
    f1 = 2*prec*rec/max(1e-9, prec+rec)
    # AUROC on doubt score
    order = np.argsort(scores[:n]); ranks = np.empty(n); ranks[order] = np.arange(1, n+1)
    pos_r = ranks[lab].sum(); auc = (pos_r - pos*(pos+1)/2) / max(1, pos*neg)
    return dict(file=rel, n=n, wins=len(wins), det=tp_w, prec=prec, rec=rec, f1=f1,
                auc=auc, delay=float(np.median(delays)) if delays else -1,
                fp_rate=fp_t/max(1,neg))

files = []
for d in ("realKnownCause", "realAWSCloudwatch"):
    for fn in sorted(os.listdir(os.path.join(DATA, d))):
        if fn.endswith(".csv"):
            files.append((os.path.join(DATA, d, fn), f"{d}/{fn}"))

rows = []
for path, rel in files:
    if rel not in WINDOWS: continue
    r = eval_file(path, rel)
    if r: rows.append(r); print(f"{rel}: det {r['det']}/{r['wins']} F1={r['f1']:.3f} AUC={r['auc']:.3f} delay={r['delay']:.0f} fpr={r['fp_rate']:.3f}", flush=True)

if rows:
    import statistics as st
    agg = dict(
        files=len(rows), windows=sum(r["wins"] for r in rows), det=sum(r["det"] for r in rows),
        f1=st.mean(r["f1"] for r in rows), auc=st.mean(r["auc"] for r in rows),
        delay=st.mean(r["delay"] for r in rows if r["delay"] >= 0),
        fp=st.mean(r["fp_rate"] for r in rows))
    print("\n=== AGGREGATE (mean per file) ===")
    print(json.dumps(agg, indent=1))
    json.dump(rows, open(os.path.join(ROOT, "nab_results.json"), "w"), indent=1)

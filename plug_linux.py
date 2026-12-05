#!/usr/bin/env python3
"""SRNet Input Plug (Linux /proc) — 100% instantaneous derivative fluxes -> stdout or unix://"""
import argparse, socket, sys, time

def read_linux():
    u = s = idl = tot = ctxt = forks = prun = 0
    with open("/proc/stat") as f:
        for l in f:
            if l.startswith("cpu "):
                p = [int(x) for x in l.split()[1:]]
                u, s = p[0], p[2]; idl = p[3] + (p[4] if len(p) > 4 else 0); tot = sum(p)
            elif l.startswith("ctxt "): ctxt = int(l.split()[1])
            elif l.startswith("processes "): forks = int(l.split()[1])
            elif l.startswith("procs_running "): prun = int(l.split()[1])
    mt = ma = 0
    with open("/proc/meminfo") as f:
        for l in f:
            if l.startswith("MemTotal:"): mt = int(l.split()[1])
            elif l.startswith("MemAvailable:"): ma = int(l.split()[1])
    mem = (mt - ma) / 1024.0
    pgf = pgo = pgi = 0
    with open("/proc/vmstat") as f:
        for l in f:
            if l.startswith("pgfault "): pgf = int(l.split()[1])
            elif l.startswith("pgpgout "): pgo = int(l.split()[1])
            elif l.startswith("pgpgin "): pgi = int(l.split()[1])
    return dict(u=u, s=s, idl=idl, tot=tot, ctxt=ctxt, forks=forks, prun=prun, mem=mem, pgf=pgf, pgo=pgo, pgi=pgi)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["edge", "server"], default="edge")
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--ticks", type=int, default=0, help="0 = infinite")
    ap.add_argument("--to", default="stdout://", help="stdout:// or unix:///path")
    args = ap.parse_args()

    out = sys.stdout
    sock = None
    if args.to.startswith("unix://"):
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.connect(args.to[7:])
        out = sock.makefile("w")

    dt = 1.0 / args.hz
    prev = read_linux(); time.sleep(dt)
    n = 0
    try:
        while args.ticks == 0 or n < args.ticks:
            time.sleep(dt)
            cur = read_linux()
            dtot = max(1, cur["tot"] - prev["tot"])
            cu = 100.0 * max(0, cur["u"] - prev["u"]) / dtot
            cs = 100.0 * max(0, cur["s"] - prev["s"]) / dtot
            dc = float(max(0, cur["ctxt"] - prev["ctxt"]))
            df = float(max(0, cur["forks"] - prev["forks"]))
            pr = float(cur["prun"])
            dm = cur["mem"] - prev["mem"]
            pgf = float(max(0, cur["pgf"] - prev["pgf"]))
            pgo = float(max(0, cur["pgo"] - prev["pgo"]))
            pgi = float(max(0, cur["pgi"] - prev["pgi"]))
            prev = cur
            line = (f"{cu+cs:.3f},{dc:.1f},{pr+df:.1f},{dm:.3f},{pgf:.1f},{pgo:.1f}\n"
                    if args.mode == "edge" else
                    f"{cu:.3f},{cs:.3f},{dc:.1f},{df:.1f},{pr:.1f},{dm:.3f},{pgf:.1f},{pgo:.1f},{pgi:.1f}\n")
            out.write(line); out.flush()
            n += 1
    except (KeyboardInterrupt, BrokenPipeError):
        pass
    finally:
        if sock: out.close(); sock.close()

if __name__ == "__main__":
    main()

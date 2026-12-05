#!/usr/bin/env python3
"""SRNet Input Plug (macOS Mach) — 100% instantaneous derivative fluxes (ZERO loadavg!) -> stdout or unix://"""
import argparse, ctypes, socket, sys, time

libc = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
class HostCpuLoadInfo(ctypes.Structure):
    _fields_ = [("cpu_ticks", ctypes.c_uint32 * 4)]
class VmStatistics64(ctypes.Structure):
    _fields_ = [
        ("free_count", ctypes.c_uint32), ("active_count", ctypes.c_uint32),
        ("inactive_count", ctypes.c_uint32), ("wire_count", ctypes.c_uint32),
        ("zero_fill_count", ctypes.c_uint64), ("reactivations", ctypes.c_uint64),
        ("pageins", ctypes.c_uint64), ("pageouts", ctypes.c_uint64),
        ("faults", ctypes.c_uint64), ("cow_faults", ctypes.c_uint64),
        ("lookups", ctypes.c_uint64), ("hits", ctypes.c_uint64),
        ("purges", ctypes.c_uint64), ("purgeable_count", ctypes.c_uint32),
        ("speculative_count", ctypes.c_uint32), ("decompressions", ctypes.c_uint64),
        ("compressions", ctypes.c_uint64), ("swapins", ctypes.c_uint64),
        ("swapouts", ctypes.c_uint64), ("compressor_page_count", ctypes.c_uint32),
        ("throttled_count", ctypes.c_uint32), ("external_page_count", ctypes.c_uint32),
        ("internal_page_count", ctypes.c_uint32), ("total_uncompressed_pages_in_compressor", ctypes.c_uint64),
    ]

def read_macos():
    host = libc.mach_host_self()
    cpu = HostCpuLoadInfo(); cnt = ctypes.c_uint32(ctypes.sizeof(cpu) // 4)
    libc.host_statistics(host, 3, ctypes.byref(cpu), ctypes.byref(cnt))
    u, s, idl, nice = cpu.cpu_ticks
    vm = VmStatistics64(); vcnt = ctypes.c_uint32(ctypes.sizeof(vm) // 4)
    libc.host_statistics64(host, 4, ctypes.byref(vm), ctypes.byref(vcnt))
    psize = ctypes.c_size_t(4096); libc.host_page_size(host, ctypes.byref(psize))
    mem_mb = (vm.active_count + vm.wire_count + vm.compressor_page_count) * psize.value / (1024.0 * 1024.0)
    n_pids = max(0, libc.proc_listpids(1, 0, None, 0) // 4)
    # 100% instantaneous counters (ZERO 60s loadavg!)
    return dict(u=u+nice, s=s, idl=idl, tot=u+s+idl+nice,
                cow=vm.cow_faults + vm.reactivations, pids=n_pids, zero_fill=vm.zero_fill_count,
                mem=mem_mb, pgf=vm.faults, pgo=vm.pageouts + vm.swapouts, pgi=vm.pageins + vm.swapins)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["edge", "server"], default="edge")
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--ticks", type=int, default=0, help="0 = infinite")
    ap.add_argument("--to", default="stdout://", help="stdout:// or unix:///path")
    args = ap.parse_args()

    out = sys.stdout; sock = None
    if args.to.startswith("unix://"):
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.connect(args.to[7:])
        out = sock.makefile("w")

    dt = 1.0 / args.hz
    prev = read_macos(); time.sleep(dt)
    n = 0
    try:
        while args.ticks == 0 or n < args.ticks:
            time.sleep(dt)
            cur = read_macos()
            dtot = max(1, cur["tot"] - prev["tot"])
            cu = 100.0 * max(0, cur["u"] - prev["u"]) / dtot
            cs = 100.0 * max(0, cur["s"] - prev["s"]) / dtot
            dcow = float(max(0, cur["cow"] - prev["cow"]))
            dpid = float(cur["pids"] - prev["pids"])
            dzf  = float(max(0, cur["zero_fill"] - prev["zero_fill"]))
            dm   = cur["mem"] - prev["mem"]
            pgf  = float(max(0, cur["pgf"] - prev["pgf"]))
            pgo  = float(max(0, cur["pgo"] - prev["pgo"]))
            pgi  = float(max(0, cur["pgi"] - prev["pgi"]))
            prev = cur
            line = (f"{cu+cs:.3f},{dcow:.1f},{abs(dpid):.1f},{dm:.3f},{pgf:.1f},{pgo:.1f}\n"
                    if args.mode == "edge" else
                    f"{cu:.3f},{cs:.3f},{dcow:.1f},{dpid:.1f},{dzf:.1f},{dm:.3f},{pgf:.1f},{pgo:.1f},{pgi:.1f}\n")
            out.write(line); out.flush()
            n += 1
    except (KeyboardInterrupt, BrokenPipeError):
        pass
    finally:
        if sock: out.close(); sock.close()

if __name__ == "__main__":
    main()

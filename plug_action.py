#!/usr/bin/env python3
"""SRNet Output Plug — Reads Morphism JSON from stdin -> Webhook POST / exec hook

Doctrine v1.0.0: REFLEX is the sole default actionable alert.
DOUBT is observational telemetry (opt-in via --alert-on doubt|both|all
or --all-transitions). --debounce N requires N consecutive qualifying
messages before the first webhook emit (resets on non-qualifying state).
"""
import argparse, json, socket, subprocess, sys, time, urllib.request

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host-id", default=socket.gethostname())
    ap.add_argument("--webhook", default="")
    ap.add_argument("--token", default="")
    ap.add_argument("--exec", dest="exec_cmd", default="")
    ap.add_argument("--alert-on", choices=["reflex", "doubt", "both", "all"],
                    default="reflex",
                    help="States eligible for webhook/exec (default: reflex only)")
    ap.add_argument("--all-transitions", action="store_true",
                    help="Alias for --alert-on all (log/observability mode)")
    ap.add_argument("--debounce", type=int, default=1,
                    help="Consecutive qualifying messages before first webhook emit (prod recommendation: 10)")
    args = ap.parse_args()

    alert_on = "all" if args.all_transitions else args.alert_on
    eligible = {"REFLEX"} if alert_on == "reflex" else \
               {"DOUBT"} if alert_on == "doubt" else \
               {"REFLEX", "DOUBT"} if alert_on == "both" else None

    streak = 0
    for line in sys.stdin:
        line = line.strip()
        if not line: continue
        msg = json.loads(line)
        env = json.dumps({"host_id": args.host_id, "ts": time.time(), "morphism": msg}, ensure_ascii=False)
        print(env, flush=True)
        state = msg.get("state")
        qualifies = (eligible is None) or (state in eligible)
        if qualifies:
            streak += 1
        else:
            streak = 0
        if not qualifies or streak < args.debounce:
            continue
        if args.webhook:
            headers = {"Content-Type": "application/json"}
            if args.token: headers["Authorization"] = f"Bearer {args.token}"
            try:
                req = urllib.request.Request(args.webhook, data=env.encode(), headers=headers, method="POST")
                with urllib.request.urlopen(req, timeout=2.0): pass
            except Exception as e:
                print(f"[plug_action] webhook err: {e}", file=sys.stderr)
        if args.exec_cmd and state == "REFLEX":
            subprocess.Popen(args.exec_cmd, shell=True, stdin=subprocess.PIPE).communicate(env.encode())

if __name__ == "__main__":
    main()

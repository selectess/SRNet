#!/usr/bin/env bash
# SRNet v1.0 — Webhook/SIEM alert bridge (production wiring example)
#
# Pipes SRNet morphism JSON -> plug_action.py with doctrine defaults:
#   --alert-on reflex   (REFLEX only; DOUBT stays observational)
#   --debounce 10       (production recommendation: <1 actionable alert/campaign)
#   --all-transitions   optional: also log every DOUBT/REFLEX transition to syslog
#
# Env:
#   SRNET_WEBHOOK_URL   required for webhook POST (Slack/Discord/PagerDuty/any JSON endpoint)
#   SRNET_WEBHOOK_TOKEN optional Bearer token (NEVER hardcode — export it)
#   SRNET_EXEC          optional shell command run on each REFLEX (gated)
#
# Usage:
#   python3 plug_macos.py --mode server --hz 10 | \
#   ./srnet run --mode server --in stdin:// --out jsonl://- | \
#   bash examples/webhook_alert.sh
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

URL="${SRNET_WEBHOOK_URL:-}"
TOKEN="${SRNET_WEBHOOK_TOKEN:-}"
EXEC="${SRNET_EXEC:-}"
LOG_ALL="${SRNET_LOG_ALL_TRANSITIONS:-0}"

ARGS=(--host-id "$(hostname -s 2>/dev/null || hostname)" --debounce 10)
[ -n "$URL" ]   && ARGS+=(--webhook "$URL")
[ -n "$TOKEN" ] && ARGS+=(--token "$TOKEN")
[ -n "$EXEC" ]  && ARGS+=(--exec "$EXEC")
[ "$LOG_ALL" = "1" ] && ARGS+=(--all-transitions)

# Syslog mirror — only actionable states (REFLEX, +DOUBT if SRNET_LOG_ALL_TRANSITIONS=1).
# plug_action.py prints every morphism line for observability; webhook POSTs are
# already gated internally by --alert-on/--debounce.
python3 plug_action.py "${ARGS[@]}" | python3 -u -c '
import sys, json, subprocess, os
log_all = os.environ.get("SRNET_LOG_ALL_TRANSITIONS", "0") == "1"
allowed = {"REFLEX", "DOUBT"} if log_all else {"REFLEX"}
prev = None
for line in sys.stdin:
    try:
        env = json.loads(line)
        morph = env.get("morphism", {})
        st = morph.get("state", "?")
        if st not in allowed or st == prev:
            prev = st
            continue
        prev = st
        doubt = morph.get("doubt", 0)
        if isinstance(doubt, list):
            doubt = max(doubt) if doubt else 0
        host = env.get("host_id", "?")
        msg = "srnet alert host=%s state=%s doubt=%.3f" % (host, st, float(doubt))
    except Exception:
        msg = "srnet alert (unparsed)"
    subprocess.run(["logger", "-t", "srnet", "-p", "local0.warning", msg], check=False)
    print(msg, flush=True)
'

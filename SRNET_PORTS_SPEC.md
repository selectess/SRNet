# SRNet v1.0 — System Sub-0 (STPMC `068902f7`) Ports & Plugs Specification

**Positioning**: System Sub-0 is a non-modal thermodynamic self-model of host or stream normality. It emits two causal, zero-backprop, fixed-RAM signals (`DOUBT` = normality deforming, `REFLEX` = confirmed surprise) consumable by any actuator, EDR, SOAR, or AI agent.

## Closed Core Files
- `stpmc_core.hpp` — Exact lines 1–1971 of `stpmc_v02_monolith.cpp` (`068902f7`), zero algorithmic changes.
- `srnet.cpp` — Zero-dependency C++17 runtime:
  - `EDGE`: `1 x SRNet-9` (`~264 KB` fixed RAM, 6 input channels -> `S_out`).
  - `SERVER`: `3 x SRNet-9` parallel (`Compute / Memory / IO`, `~822 KB` fixed RAM, 9 input channels -> `7` structured outputs `r1_7`).
  - Native POSIX Ports: `stdin://`, `file://`, `stdout://`, `jsonl://`, `unix://` (Unix domain sockets), `--on-change`, `--debounce N`, embedded `srnet verify`, `srnet bench`, `srnet status`.
- Decoupled Plugs:
  - `plug_linux.py` — Linux `/proc` instantaneous derivative-flux sensor plug.
  - `plug_macos.py` — macOS Mach/sysctl instantaneous derivative-flux sensor plug (zero `getloadavg()`).
  - `plug_action.py` — Downstream webhook/action consumer (strictly decoupled from core).
    Doctrine v1.0.0: `--alert-on {reflex,doubt,both,all}` (default `reflex`), `--all-transitions` for observability, `--debounce N` (production recommendation: `10`), `--exec` gated on REFLEX only.
- `verify.sh` — Reproducible verification suite (`-O3 -Wall -Wextra -Werror`, `verify`, `bench`, `unix:// -> jsonl://`, `SIGSTOP/SIGCONT` on EDGE & SERVER).

## Quickstart
```bash
bash verify.sh
```

## Example Pipeline (Linux / macOS)
```bash
# Edge mode on Linux
python3 plug_linux.py --mode edge --hz 10 | ./srnet run --mode edge --on-change --debounce 2

# Server mode on macOS via Unix socket + JSONL log
./srnet run --mode server --in unix:///tmp/srnet.sock --out jsonl:///tmp/srnet_alerts.jsonl --on-change --debounce 2 &
python3 plug_macos.py --mode server --hz 10 --out unix:///tmp/srnet.sock
```

## License
Code released under **Apache License 2.0** (`LICENSE`).

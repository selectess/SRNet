# Before Rules, Before Training: Adaptive Instinct for Systems and Infrastructure

### SRNet v1.0 — Sub-Reflexive Anomaly Defense

SRNet tells you when a server or machine starts behaving abnormally, with no training, no GPU and 264 KB of RAM. Open source under the Apache-2.0 license.

**264 KB static RAM · Zero GPU · Zero Training · Zero Dependencies — a sub-reflexive self-model that senses when a machine's physical normality breaks, before any rule, signature, or trained model can name it.**

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)
[![Standard: C++17](https://img.shields.io/badge/Standard-C%2B%2B17-informational.svg)]()
[![Verify](https://img.shields.io/badge/verify.sh-PASS-brightgreen.svg)]()
[![Paper: CC-BY-4.0](https://img.shields.io/badge/Monograph-CC--BY--4.0-lightgrey.svg)](docs/SRNet_Before_Rules_Before_Training_v1.0.pdf)
[![DOI: 10.5281/zenodo.24866964](https://img.shields.io/badge/DOI-10.5281%2Fzenodo.24866964-00639b.svg)](https://doi.org/10.5281/zenodo.24866964)
[![Site](https://img.shields.io/badge/site-live-brightgreen.svg)](https://selectess.github.io/SRNet/)

<p align="center">
  <img src="docs/fig_architecture.png" alt="SRNet v1.0 architecture — STPMC node, SO(4) connectome, EDGE/SERVER modes" width="900">
</p>

<p align="center">
  <a href="https://selectess.github.io/SRNet/"><img src="docs/assets/poster.jpg" alt="SRNet v1.0 — watch the 1:50 film with sound" width="420"></a>
</p>
<p align="center"><sub>▶ <a href="https://selectess.github.io/SRNet/"><strong>Watch the 1:50 film</strong></a> — cinematic overview with voice-over &amp; sound design · or keep scrolling for the technical proof</sub></p>

<p align="center"><img src="docs/assets/live_demo.gif" alt="SRNet live demo — LEARNING → HOMEOSTASIS → DOUBT → REFLEX on real macOS telemetry" width="760"></p>
<p align="center"><sub><code>bash examples/live_demo.sh</code> — real host flux, controlled perturbation, detection ≈3 ticks</sub></p>

* **264.4 KB** fixed RAM (`EDGE`) · **822.5 KB** fixed RAM (`SERVER`) · **0** GPU · **0** backpropagation · **0** external dependencies
* **109,204 ticks/s** on Linux (`g++ -O3`) · **28,804 ticks/s** on macOS (`clang++ -O3`)
* **Two native signals**: `DOUBT` (observational normality deformation) and `REFLEX` (actionable surprise for webhooks, EDR, SOAR, or AI agents)
* Frozen artifacts pinned by SHA-256: `srnet.cpp` `e00363ee` · `stpmc_core.hpp` `f46a0998`
* Author: [Mehdi Wahbi](https://github.com/selectess) (ORCID: [`0009-0007-0110-9437`](https://orcid.org/0009-0007-0110-9437))

## Quickstart — verified in < 30 s

```bash
git clone https://github.com/selectess/SRNet && cd SRNet
bash verify.sh                                        # 1. compile + full self-verify
python3 plug_macos.py --mode edge --hz 10 | ./srnet run --mode edge   # 2. live macOS flux (or plug_linux.py on Linux)
python3 examples/plug_prometheus.py --port 9109       # 3. optional: /metrics for Prometheus/Grafana
```

`verify.sh` compiles `srnet.cpp` (`-O3 -std=c++17 -Wall -Wextra -Werror`), verifies `EDGE` and `SERVER` zero-drift invariants (`L1 ~ 2.2e-16`, `Ω = 0`), runs the reproducible 10-scenario benchmark (`srnet bench`), tests native POSIX `unix://` → `jsonl://` ports with `--on-change --debounce 2`, and validates `SIGSTOP/SIGCONT` resilience.

Live demo with a controlled perturbation: `bash examples/live_demo.sh`

## Use Cases & Platform Matrix

| Status | Platform / Integration | Evidence |
| :--- | :--- | :--- |
| **Verified on Real Hardware** | Linux `/proc` instantaneous derivatives | Live double-cycle proof: 0.0% calm FPR, 0.5 ms attack detection, 2.09 s lead before ramp peak |
| | macOS Mach/VM counters (`plug_macos.py`) | `EDGE` replay `1.20%` FPR (36/3,000, bit-exact); `SERVER` `REFLEX 1.40%` on 3,000 live ticks |
| | Public benchmark NAB (24 files, 49 windows) | **47/49 windows detected (95.9%)**, median delay 31 ticks — onset tripwire role |
| | `NaN`/`Inf`/`1e200` sensor corruption | Self-healing in 20–21 ticks, zero propagation |
| | Slow poisoning ramps | Doubt Loop blocks re-education; TPR plateau across 30 seeds |
| | Endurance soak (864k ticks ≈ 24 h @10 Hz) | `HOMEOSTASIS 97.5%`, `REFLEX 1.32%`, 1 episode @`--debounce 10`, RSS ≤ 1.75 MB |
| **Integration Templates Ready** | Docker / K8s sidecar | `examples/Dockerfile` + `docker-compose.yml` (< 10 MB image) |
| | Prometheus / Grafana | `examples/plug_prometheus.py` — `srnet_state`, `srnet_doubt`, `srnet_reflex_episodes_total`, `srnet_r1_7` |
| | SIEM / Webhook / PagerDuty | `examples/webhook_alert.sh` + `plug_action.py --debounce 10` (REFLEX-only default) |
| | Any JSON telemetry source | `examples/plug_generic.py` — JSON-lines → tick stream via `--fields` mapping, zero C++ per source |
| | ARM / Edge C++17 | Single static binary, zero deps, O(1) memory |
| **Explicit v1.0 Boundaries** | Passive rootkit < 0.3σ | Honestly scores `0.0%` — below the physical noise floor |
| | Windows | Via WSL2 only (POSIX ports) |
| | Semantic attribution | Zero by design — SRNet says *when/where*, your EDR says *what* |

## Frozen v1.0.0 Mirror Qualification (Linux ↔ macOS)

Identical source (`srnet.cpp` SHA-256 `e00363ee`, `stpmc_core.hpp` SHA-256 `f46a0998`):

| Criterion | Linux (`g++ -O3`) | macOS (`clang++ -O3`) |
| :--- | :--- | :--- |
| Build `-Wall -Wextra -Werror` | PASS (0 warnings) | PASS (0 warnings) |
| Memory Sanitizers | ASan + UBSan PASS | UBSan PASS |
| `EDGE` (`264.4 KB`) Verify | `109,204 t/s` · `FPR99k 3.17%` · `CorrRec 21` PASS | `28,804 t/s` · `FPR99k 3.96%` · `CorrRec 21` PASS |
| `EDGE` Live Replay (`mac_clean2.csv`) | — | **`1.20%`** (`36/3,000`, 0 divergent ticks) |
| `SERVER` (`822.5 KB`) Verify | `36,607 t/s` · `FPR49k 0.29%` · **`WN_FPR 0.00%`** · `CorrRec 20` PASS | `10,623 t/s` · `FPR49k 0.30%` · **`WN_FPR 0.00%`** · `CorrRec 20` PASS |
| `SERVER` Live Capture (3,000 ticks @10 Hz) | — | **`REFLEX 1.40%`** (`DOUBT 2.6%`, `RSS ~1.2 MB`, `CPU ~0.2%`) |
| POSIX `unix:// → jsonl://` & `SIGSTOP/SIGCONT` | PASS (`edge` & `server`) | PASS (`edge` & `server`) |

## Soak & External Validation (macOS, frozen `e00363ee`)

* **Real-time soak**: ~485k ticks @10 Hz over ~14 h before host reboot (`REFLEX 1.38%`, `3` distinct episodes @`--debounce 10`, `RSS 852–880 KB`, `CPU ~0.17%`).
* **Compressed soak**: **864,000 ticks** in 48 min via `plug_macos` (~300 Hz) — tick-equivalent of 24 h @10 Hz, *excluding* sleep/wake and calendar drift (`HOMEOSTASIS 97.5%`, `REFLEX 1.32%`, `1` episode @`--debounce 10`, `RSS 1,112 KB` final, zero `r1_7` saturation). Raw JSONL: `soak_24h_compressed/`.
* **NAB public benchmark** (`benchmarks/nab_eval.py` + `nab_results.json`): **47/49 anomaly windows detected (95.9%)**, median detection delay 31 ticks, 4.7% tick-level FPR outside windows — onset tripwire role, not a point-wise classifier.
* **E2E latency benchmark** (`benchmarks/e2e_latency.py`): anomaly onset → first `REFLEX` through the real binary at 10 Hz — mean **2.1 ticks ≈ 0.21 s wall-clock** across 9 attack scenarios (slow ransomware: `DOUBT` at 19 ticks ≈ 1.8 s).
* **EDGE replay** `benchmarks/mac_clean2.csv`: `36/3,000 = 1.20%` `r1_sout`, bit-exact vs qualified kit.

## Operational Doctrine & Honest Boundaries

* **`DOUBT` vs `REFLEX`**: `DOUBT` is an observational state logged in telemetry; `REFLEX` is the sole default actionable alert (`plug_action.py --alert-on reflex`, configurable via `doubt`, `both`, or `all`; `--all-transitions` for full observability). Production recommendation: `--debounce 10`.
* **Physical noise floor**: A strictly passive rootkit staying below `+0.3σ` does not deform host thermodynamics (Scenario #10 in `srnet bench` honestly scores `0.0%`).
* **Zero semantics by design**: SRNet tells you *when* and *where* physical normality broke; your EDR, SOAR, or AI agent identifies *what* caused it.
* **Tick-equivalent endurance**: the 864k-tick soak proves the full tick budget, not wall-clock calendar coverage.

## Documentation

* **Monograph (CC-BY-4.0)**: [`docs/SRNet_Before_Rules_Before_Training_v1.0.pdf`](docs/SRNet_Before_Rules_Before_Training_v1.0.pdf) — 40 pages, full theory + all benchmarks
* **Project site**: <https://selectess.github.io/SRNet/> — film, principles, verification, integration, research, contact
* **SHA-256 registry**: see `docs/` and the monograph artifact table — every frozen file is bit-pinned

## License

Code: **Apache-2.0** (`LICENSE`) · Monograph: **CC-BY-4.0** · Cite via [`CITATION.cff`](CITATION.cff)

## Cite

```bibtex
@software{srnet_v1_0,
  author  = {Wahbi, Mehdi},
  title   = {SRNet v1.0 — Before Rules, Before Training:
             Adaptive Instinct for Systems and Infrastructure},
  year    = {2026},
  version = {1.0.0},
  license = {Apache-2.0},
  url     = {https://github.com/selectess/SRNet},
  doi     = {10.5281/zenodo.24866964},
  note    = {Monograph CC-BY-4.0 · ORCID 0009-0007-0110-9437}
}
```

# Experiment — CartPole rescued by SRNet's reflex

SRNet v1.0 is used **unmodified, as a black box**. It never steers the cart: a fixed linear pilot balances the pole, SRNet only watches the measurements, and a fixed, visible wiring turns SRNet's published `REFLEX` state into one action — invert the pilot's command.

The frozen artifacts (`srnet.cpp`, `stpmc_core.hpp`) are compiled as they are; nothing in this folder edits them.

## Live demo

`web/` is a static page (Three.js 3D, mobile-first). The real SRNet C++ runs in the browser through WebAssembly (with a `wasm2js` fallback built from the same code). The page shows the number of live `SRNet::step` calls, a learning countdown, and breaks the physics automatically after 20 s.

## Wiring

| Piece | What it is |
| :--- | :--- |
| Input | `SRNetServer::step(x9)` each tick (50 Hz): cart position/speed, pole angle/angular speed, ×100 |
| Output read | SRNet's published state only: `LEARNING` / `HOMEOSTASIS` / `DOUBT` / `REFLEX` |
| Reflex arc | if `REFLEX` appears ≥ 6 times in the last 16 ticks → invert the pilot command, then 200-tick pause; armed after 600 calm ticks |
| Pilot | fixed `f = 2x + 3ẋ + 30θ + 8θ̇` (N, clipped ±10), never adapted |
| Disturbance | small random push each tick (±0.5 N), different start per cart |

## Results (30 random starts, motor reversed for 2,000 ticks)

| | Pilot alone | Pilot + SRNet reflex |
| :--- | :--- | :--- |
| Mean falls after the reversal | 120 | 13 |
| Runs rescued (≤ 3 falls) | 0 / 30 | 27 / 30 |
| Falls during the calm phase | 0 | 0 |

## Honest boundaries

- SRNet's outputs say **when** normality breaks, never **which way** to act. Driven by its outputs alone (no pilot), the pole falls within ~10 ticks.
- The reflex is armed only after 600 calm ticks (12 s); before that the two carts behave the same.
- Results depend on the reflex threshold. When falls repeat, SRNet learns them as the new normal (by design), so a missed reflex is not always caught later.
- Gravity changes the pilot can absorb (e.g. 9.8 → 15) raise `DOUBT`/`REFLEX` but need no action.

## Reproduce

```bash
bash experiments/cartpole-reflex/build.sh     # needs g++ and Emscripten (emcc)
./experiments/cartpole-reflex/bench 100 0 6 1 101   # SERVER mode; EDGE=1 for EDGE mode
python3 -m http.server -d experiments/cartpole-reflex/web 8000
```

`web/three.min.js` and `web/OrbitControls.js` are Three.js r128 (MIT License, © three.js authors), vendored so the page needs no CDN.

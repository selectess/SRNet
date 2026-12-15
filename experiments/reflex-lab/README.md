# SRNet reflex safety lab

SRNet used as a reflex layer beneath a fixed controller. SRNet reads first-order signals from three physical domains, learns how the machine normally behaves, and reports REFLEX when a physical law breaks. A fixed wire then triggers one fixed safe action. SRNet never steers and chooses nothing.

Live lab: https://selectess.github.io/SRNet/experiments.html (page source in `docs/experiments.html` and `docs/lab/`).

SRNet's own code (`srnet.cpp`, `stpmc_core.hpp`) is used unmodified, in SERVER mode, at 50 steps/s. The machines run in an emulator: their physics is computed step by step, in C++, compiled to WebAssembly for the browser.

## Protocol

Normal regime while SRNet learns for 30 s; the reflex is then armed and fires on 10 consecutive REFLEX steps; then a physical law breaks. Each run gets its own hashed seed. 100 runs per figure.

| Experiment | Break | Safe action | Measured over 100 runs |
|---|---|---|---|
| A · CartPole (`cartpole/`) | motor reversed at 40 s | invert the command | 96/100 rescued; mean falls 120.8 pilot alone, 5.7 with SRNet; first REFLEX 0.26 s; 0/100 false flips in 120 s of calm |
| B · drone (`drone/`) | gust front of 19 to 24 m/s at 40 s | controlled landing | 11/100 intact with SRNet, 0/100 pilot alone; gust front seen in 29/100, 0.58 s; 0/100 false landings in 120 s of normal wind |

## Reproduce

```sh
NATIVE_ONLY=1 ./build.sh        # native measurement programs in bin/
./bin/measure_cartpole          # about 4 min
./bin/measure_drone             # about 1 min
./build.sh                      # also rebuilds docs/lab/*.js and *.wasm (needs emcc)
```

Each program prints JSON lines. Native C++ and WebAssembly give identical numbers.

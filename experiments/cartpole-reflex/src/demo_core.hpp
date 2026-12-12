// SRNet x CartPole — "rescued by reflex" experiment.
// SRNet EDGE is used UNMODIFIED as a black box: SRNet::step(A, B) in, published state out.
#pragma once
#define main srnet_cli_main
#include "srnet.cpp"
#undef main
#include "cartpole.hpp"

struct Demo {
    CartPole env; SRNet net; SRNetServer srv; bool server = false;
    double SC = 100, OF = 0;                 // input scaling (no normalisation needed by SRNet)
    int reflex_window = 6, refractory = 200, warmup = 600;  // fixed reflex arc
    bool use_srnet = true;
    double motor = 1.0; double kick = 0.0; double noise = 0.0;  // random force disturbance amplitude (N), per tick   // one-tick external push (N)                      // +1 normal wiring, -1 reversed (the physics break)
    int sign = 1, run = 0, cool = 0; unsigned hist = 0;  // last 16 ticks of REFLEX (bit history)
    long ticks = 0, falls = 0, flips = 0;
    const char* st = "LEARNING";
    void init(bool with_srnet, uint32_t seed = 12345u) { env = CartPole{}; env.rng = seed; env.F = 0; env.reset(); net.init(3, 3, 42, 1); srv.init(42, 1); use_srnet = with_srnet; motor = 1; sign = 1; run = cool = 0; hist = 0; kick = 0; ticks = falls = flips = 0; }
    // fixed pilot: plain linear feedback, keeps the cart centred (no drift)
    double pilot() const { return std::max(-10.0, std::min(10.0, 2 * env.s[0] + 3 * env.s[1] + 30 * env.s[2] + 8 * env.s[3])); }
    bool tick() {
        double A[3] = {OF + SC * env.s[0], OF + SC * env.s[1], OF + SC * 10 * env.s[2]};
        double B[3] = {OF + SC * 10 * env.s[2], OF + SC * 10 * env.s[3], OF + SC * env.s[1]};
        if (server) {
            double X[9] = {OF + SC * env.s[0], OF + SC * env.s[1], OF + SC * 10 * env.s[2],
                           OF + SC * 10 * env.s[2], OF + SC * 10 * env.s[3], OF + SC * env.s[1],
                           OF + SC * 10 * env.s[3], OF + SC * env.s[0], OF + SC * 10 * env.s[2]};
            srv.step(X); st = srv.state_str();
        } else { net.step(A, B); st = net.state_str(); }
        // reflex arc (fixed wiring): REFLEX held for N ticks -> invert the command, then refractory pause
        if (use_srnet) {
            hist = ((hist << 1) | (!std::strcmp(st, "REFLEX") ? 1u : 0u)) & 0xFFFFu;
            run = __builtin_popcount(hist);                       // REFLEX ticks among the last 16
            if (cool > 0) cool--;
            else if (ticks > warmup && run >= reflex_window) { sign = -sign; flips++; cool = refractory; hist = 0; }
        }
        double f = motor * sign * pilot() + kick + noise * (env.rnd() - 0.5); kick = 0.0;
        ticks++;
        if (env.step(0, f)) { falls++; env.reset(); return true; }
        return false;
    }
};

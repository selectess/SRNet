// SRNet x CartPole — "rescued by reflex" experiment, FDE wiring.
// Reconstructed 2026-12-14 from the published WebAssembly engine (decompiled) after the original
// source was lost. SRNet (srnet.cpp, stpmc_core.hpp) is compiled as it is, never modified.
#pragma once
#define main srnet_cli_main
#include "srnet.cpp"
#undef main
#include "cartpole.hpp"

#ifndef ACT_DEFAULT
#define ACT_DEFAULT 1
#endif
#ifndef IN_FLUX
#define IN_FLUX 1   // 1: first-order signals (like SRNet's reference plugs); 0: derivative wiring used before 2026-12-14 21:00   // actuator inputs: 1 = strict FDE derivatives (engine published from 2026-12-14 17:xx); 0 = earlier engine
#endif
#ifndef RESET_FIX
#define RESET_FIX 0   // 1: a fall's reset also restarts the derivative memories (no stale-value spike)
#endif

struct Demo {
    CartPole env; SRNet net; SRNetServer srv; bool server = false;
    double SC = 100, OF = 0;                 // level-input scaling (legacy, non-FDE path)
    int reflex_window = 6, refractory = 200, warmup = 600;  // fixed reflex arc
    int debounce = 10, streak = 0;   // > 0: fire on that many consecutive REFLEX ticks (SRNet's --debounce rule); 0: reflex_window of 16
    int flux = IN_FLUX; double u_last = 0;
    bool use_srnet = true;
    double motor = 1.0;    // +1 normal wiring, -1 reversed (the physics break)
    double kick = 0.0;     // one-tick external push (N)
    double noise = 0.0;    // random force disturbance amplitude (N), per tick
    int sign = 1, run = 0, cool = 0; unsigned hist = 0;  // last 16 ticks of REFLEX (bit history)
    // relative threshold (experiment, off by default): 0 = fixed reflex_window; 1 = REFLEX count above the most
    // SRNet itself produced in any 16-tick window of its calm (ticks before arming); 2 = same with REFLEX or DOUBT
    int rel = 0, calm_max = 0; unsigned ahist = 0; int arun = 0;
    long ticks = 0, falls = 0, flips = 0;
    const char* st = "LEARNING";
    double X[9] = {0};     // last 9 inputs given to SRNetServer::step
    // FDE: instantaneous derivatives only. Domain 0 actuator, 1 cart, 2 pole.
    bool fde = true; double FS = 1.0;
    double f_last = 0, f_prev = 0, xd_prev = 0, thd_prev = 0, xacc_prev = 0, thacc_prev = 0;
    // actuator inputs: 0 = published (force, its change, power: two are levels);
    // 1 = strict FDE: per-step change of force, change of that change, change of power (all instantaneous derivatives × dt)
    int act = ACT_DEFAULT; double df_prev = 0, p_prev = 0;

    void init(bool with_srnet, uint32_t seed = 12345u) {
        env = CartPole{}; env.seed(seed); env.F = 0; env.reset();
        net.init(3, 3, 42, 1); srv.init(42, 1); use_srnet = with_srnet;
        motor = 1; sign = 1; run = cool = 0; streak = 0; u_last = 0; hist = 0; calm_max = 0; ahist = 0; arun = 0; kick = 0; ticks = falls = flips = 0;
        f_last = f_prev = xd_prev = thd_prev = xacc_prev = thacc_prev = 0; df_prev = p_prev = 0;
    }
    // fixed pilot: plain linear feedback, keeps the cart centred (no drift)
    double pilot() const { return std::max(-10.0, std::min(10.0, 2 * env.s[0] + 3 * env.s[1] + 30 * env.s[2] + 8 * env.s[3])); }
    // first-order signals: rates of stored quantities (momentum, position, angle, energy), never their differences.
    // Domain 0 actuator: pilot command, applied force, power F·v | 1 cart: cart velocity, centre-of-mass velocity, pole-tip
    // horizontal velocity | 2 pole: angular velocity, pole-tip vertical velocity, gravity power on the pole.
    void inputs_flux(double x[9]) {
        const double xd = env.s[1], th = env.s[2], thd = env.s[3], L2 = 2 * env.l, M = env.mc + env.mp;
        x[0] = u_last; x[1] = f_last; x[2] = f_last * xd;
        x[3] = xd; x[4] = (env.mc * xd + env.mp * (xd + env.l * std::cos(th) * thd)) / M; x[5] = xd + L2 * std::cos(th) * thd;
        x[6] = thd; x[7] = -L2 * std::sin(th) * thd; x[8] = env.mp * env.g * env.l * std::sin(th) * thd;
    }
    void inputs_fde(double x[9]) {
        const double dt = env.dt, xd = env.s[1], thd = env.s[3];
        const double xacc = (xd - xd_prev) / dt, thacc = (thd - thd_prev) / dt;
        if (act == 1) {
            const double df = f_last - f_prev, p = f_last * xd;
            x[0] = FS * df;                         // actuator: change of force per step (dF/dt · dt)
            x[1] = FS * (df - df_prev);             //           change of that change (d²F/dt² · dt²)
            x[2] = FS * (p - p_prev);               //           change of power per step (dP/dt · dt)
            df_prev = df; p_prev = p;
        } else {
        x[0] = FS * f_last;                         // actuator: applied force
        x[1] = FS * (f_last - f_prev);              //           its change per step
        x[2] = FS * f_last * xd;                    //           power F·v
        }
        x[3] = FS * 10 * xd;                        // cart: velocity
        x[4] = FS * xacc;                           //       acceleration
        x[5] = FS * 0.1 * (xacc - xacc_prev) / dt;  //       jerk
        x[6] = FS * 10 * thd;                       // pole: angular velocity
        x[7] = FS * thacc;                          //       angular acceleration
        x[8] = FS * 0.1 * (thacc - thacc_prev) / dt;//       angular jerk
        thacc_prev = thacc; xacc_prev = xacc; thd_prev = thd; xd_prev = xd; f_prev = f_last;
    }
    bool tick() {
        double A[3] = {OF + SC * env.s[0], OF + SC * env.s[1], OF + SC * 10 * env.s[2]};
        double B[3] = {OF + SC * 10 * env.s[2], OF + SC * 10 * env.s[3], OF + SC * env.s[1]};
        if (server) {
            if (flux) inputs_flux(X); else if (fde) inputs_fde(X);
            else { double L[9] = {OF + SC * env.s[0], OF + SC * env.s[1], OF + SC * 10 * env.s[2],
                                  OF + SC * 10 * env.s[2], OF + SC * 10 * env.s[3], OF + SC * env.s[1],
                                  OF + SC * 10 * env.s[3], OF + SC * env.s[0], OF + SC * 10 * env.s[2]};
                   for (int k = 0; k < 9; ++k) X[k] = L[k]; }
            srv.step(X); st = srv.state_str();
        } else { net.step(A, B); st = net.state_str(); }
        // reflex arc (fixed wiring): REFLEX on >= reflex_window of the last 16 ticks -> invert the command, then refractory pause
        if (use_srnet) {
            hist = ((hist << 1) | (!std::strcmp(st, "REFLEX") ? 1u : 0u)) & 0xFFFFu;
            run = __builtin_popcount(hist);
            ahist = ((ahist << 1) | ((!std::strcmp(st, "REFLEX") || !std::strcmp(st, "DOUBT")) ? 1u : 0u)) & 0xFFFFu;
            arun = __builtin_popcount(ahist);
            const int level = rel == 2 ? arun : run;
            if (rel && ticks <= warmup) { if (level > calm_max) calm_max = level; }   // SRNet's own calm baseline
            const int need = rel ? calm_max + 1 : reflex_window;
            if (cool > 0) cool--;
            streak = !std::strcmp(st, "REFLEX") ? streak + 1 : 0;
            const bool fire = debounce > 0 ? (ticks > warmup && streak >= debounce) : (ticks > warmup && level >= need);
            if (cool <= 0 && fire) { sign = -sign; flips++; cool = refractory; hist = 0; ahist = 0; streak = 0; }
        }
        u_last = sign * pilot();
        double f = motor * u_last + kick + noise * (env.rnd() - 0.5); kick = 0.0;
        f_last = f;
        ticks++;
        if (env.step(0, f)) {
            falls++; env.reset();
            xd_prev = env.s[1]; thd_prev = env.s[3];          // published engine: only these two restart
#if RESET_FIX
            xacc_prev = thacc_prev = 0; f_last = f_prev = 0;  // fix: every derivative memory restarts with the new episode
#endif
            return true;
        }
        return false;
    }
};

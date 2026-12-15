// SRNet x hovering quadrotor: "landed by reflex" experiment, FDE wiring (instantaneous derivatives only).
// SRNet (srnet.cpp, stpmc_core.hpp from selectess/SRNet) is compiled as it is, never modified.
#pragma once
#define main srnet_cli_main
#include "srnet.cpp"
#undef main
#include "drone.hpp"
#include <cstring>

struct DroneDemo {
    Drone d; SRNetServer srv;
    bool use_srnet = true;                  // false: pilot alone (SRNet still watches, its output wired to nothing)
    int reflex_window = 6, warmup = 1500;   // reflex armed at 30 s: SRNet's own REFLEX rate has settled to its calm level by ~16 s (measured)
    int sub = 10;                           // physics steps per SRNet tick (500 Hz physics, 50 Hz SRNet)
    unsigned hist = 0; int run = 0;
    long ticks = 0, reflex_tick = -1, break_tick = -1;
    const char* st = "LEARNING";
    double X[9] = {0};
    // wiring options (defaults = engine published on the page from 2026-12-14 21:xx):
    // in_mode 0: change of thrust command, its change, change of rotor speed | accelerations, jerk | change of body rates
    // in_mode 1: first-order fluxes in SI units, like the reference plugs (rates of cumulative quantities):
    //            thrust asked, thrust given, mean rotor speed | velocity x, y, z | body rates p, q, r
    // in_mode 5 (default from 2026-12-15): motors | velocity x, y, z | thrust differences between opposite rotors and between the two rotor pairs (N)
    int in_mode = 5;
    bool start_in_wind = true; 
    int debounce = 10;            // 0: REFLEX on >= reflex_window of the last 16 ticks; N > 0: N consecutive REFLEX ticks (SRNet's own --debounce rule)
    int streak = 0;   // true: the run starts with the normal wind already blowing (no dead-calm start)
    double S[9] = {1e3, 1e4, 1e2, 10, 1e2, 1, 1e2, 1e2, 1e4};   // unit scaling: nearest power of ten to 1/rms of each input in the normal phase (fixed once, before any result)
    double tc_prev = 0, dtc_prev = 0, rot_prev = 0, v_prev[3] = {0, 0, 0}, a_prev[3] = {0, 0, 0}, w_prev[3] = {0, 0, 0};
    // normal phase: mean wind changes every 5 s within what the motors absorb
    double calm_lo = 0, calm_hi = 7; long next_change = 0;
    double maxdist = 0, maxtilt_air = 0; bool lost = false, out_zone = false;
    double ZONE = 25, TILT_LOSS = 60 * M_PI / 180;
    void init(bool with_srnet, uint32_t seed) {
        d.reset(seed); srv.init(42, 1); use_srnet = with_srnet; hist = 0; run = 0; streak = 0; ticks = 0; reflex_tick = break_tick = -1;
        st = "LEARNING"; for (int i = 0; i < 9; ++i) X[i] = 0;
        tc_prev = dtc_prev = 0; rot_prev = 0; for (int i = 0; i < 3; ++i) { v_prev[i] = a_prev[i] = w_prev[i] = 0; }
        tc_prev = 4 * d.m * d.g / 4; rot_prev = d.hover_w(); next_change = 0;
        maxdist = maxtilt_air = 0; lost = out_zone = false;
    }
    void storm(double U) { d.Ut = U; d.ramp = 50.0; break_tick = ticks; }   // gust front: sustained wind above motor capacity, arrives in under half a second
    void inputs(double x[9]) {
        const double T = 0.002 * sub;
        double tc = d.demand, rot = 0; for (int i = 0; i < 4; ++i) rot += d.rot[i]; rot /= 4;
        const double dtc = tc - tc_prev;
        if (in_mode == 5) {   // as in_mode 1, but the attitude domain reads the thrust differences the motors apply (torque effort) instead of the body rates
            double tg = 0, c[4]; for (int i = 0; i < 4; ++i) { c[i] = d.kf * d.rot[i] * d.rot[i]; tg += c[i]; }
            x[0] = tc; x[1] = tg; x[2] = rot;
            for (int i = 0; i < 3; ++i) x[3 + i] = d.v[i];
            x[6] = c[0] - c[2]; x[7] = c[1] - c[3]; x[8] = (c[0] + c[2]) - (c[1] + c[3]);
            tc_prev = tc; rot_prev = rot; return;
        }
        if (in_mode == 1) {
            double tg = 0; for (int i = 0; i < 4; ++i) tg += d.kf * d.rot[i] * d.rot[i];
            x[0] = tc; x[1] = tg; x[2] = rot;
            for (int i = 0; i < 3; ++i) { x[3 + i] = d.v[i]; x[6 + i] = d.w_b[i]; }
            tc_prev = tc; rot_prev = rot; return;
        }
        double a[3], j2 = 0, ah;
        for (int i = 0; i < 3; ++i) { a[i] = (d.v[i] - v_prev[i]) / T; double jj = (a[i] - a_prev[i]) / T; j2 += jj * jj; }
        ah = std::hypot(a[0], a[1]);
        x[0] = S[0] * dtc;                     // motors: change of the pilot's total thrust command per tick
        x[1] = S[1] * (dtc - dtc_prev);        //         change of that change
        x[2] = S[2] * (rot - rot_prev);        //         change of mean rotor speed per tick
        x[3] = S[3] * ah;                      // body motion: horizontal acceleration
        x[4] = S[4] * a[2];                    //              vertical acceleration
        x[5] = S[5] * std::sqrt(j2);           //              jerk
        for (int i = 0; i < 3; ++i) x[6 + i] = S[6 + i] * (d.w_b[i] - w_prev[i]);   // attitude: change of body rates per tick
        tc_prev = tc; dtc_prev = dtc; rot_prev = rot;
        for (int i = 0; i < 3; ++i) { v_prev[i] = d.v[i]; a_prev[i] = a[i]; w_prev[i] = d.w_b[i]; }
    }
    // one SRNet tick (20 ms). Returns 1 at touchdown, 2 at the tick the run is lost (loss of control or leaving the zone), else 0.
    int tick() {
        if (d.ground) return 0;   // after a loss the emulator keeps running until the drone hits the ground (the crash is physics, not an animation)
        if (d.contact) { for (int k = 0; k < sub && !d.ground; ++k) d.step(); return 0; }   // touched: motors cut, the body settles; SRNet stops
        if (break_tick < 0 && ticks >= next_change) { d.Ut = calm_lo + (calm_hi - calm_lo) * d.rnd(); d.ramp = 0.5; if (ticks == 0 && start_in_wind) d.U = d.Ut; next_change = ticks + 250; }
        int r = 0;
        for (int k = 0; k < sub; ++k) if (d.step()) { r = 1; break; }
        if (!d.contact) {
            double dist = std::hypot(d.p[0], d.p[1]); maxdist = std::max(maxdist, dist);
            double tl = d.tilt(); maxtilt_air = std::max(maxtilt_air, tl);
            if (!lost && tl > TILT_LOSS) { lost = true; r = 2; }
            if (!lost && dist > ZONE) { lost = true; out_zone = true; r = 2; }
        }
        inputs(X); srv.step(X); st = srv.state_str();
        const bool rf = !std::strcmp(st, "REFLEX");
        if (ticks > warmup) { hist = ((hist << 1) | (rf ? 1u : 0u)) & 0xFFFFu; run = __builtin_popcount(hist); }   // the arc counts only REFLEX after arming
        streak = rf ? streak + 1 : 0;
        const bool fire = debounce > 0 ? (ticks > warmup && streak >= debounce) : (ticks > warmup && run >= reflex_window);
        if (use_srnet && !d.landing && fire) { d.landing = true; reflex_tick = ticks; }
        ticks++;
        return r;
    }
    // crash criterion at touchdown: vertical speed > 1.5 m/s, horizontal speed > 3 m/s or tilt > 30 deg
    bool hard_touch() const { return d.touch_vz > 1.5 || d.touch_vh > 3.0 || d.touch_tilt > 30 * M_PI / 180; }
};

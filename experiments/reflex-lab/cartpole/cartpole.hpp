// SRNet x CartPole — adaptive instinct on a control task (experiment, not part of SRNet v1.0 frozen artifacts)
// The real STPMC_TS_Core (stpmc_core.hpp, unmodified) watches the pilot's own prediction errors.
#pragma once
#include <cmath>
#include <cstdint>

struct CartPole {
    double g = 9.8, mc = 1.0, mp = 0.1, l = 0.5, F = 10.0, dt = 0.02;
    double s[4] = {0, 0, 0, 0};
    uint32_t rng = 12345u;
    void seed(uint32_t sd) { uint64_t z = sd + 0x9E3779B97F4A7C15ull; z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull; z = (z ^ (z >> 27)) * 0x94D049BB133111EBull; rng = uint32_t((z ^ (z >> 31)) >> 7) | 1u; }   // hashed: neighbouring seeds give independent runs
    double rnd() { rng = rng * 1664525u + 1013904223u; return (rng >> 8) / 16777216.0; }
    void reset() { for (int i = 0; i < 4; ++i) s[i] = (rnd() - 0.5) * 0.1; }
    // returns true when the pole falls or the cart leaves the track
    bool step(int a, double push = 0.0) {
        double f = (a ? F : -F) + push;
        double th = s[2], thd = s[3], c = std::cos(th), sn = std::sin(th);
        double tm = mc + mp, pml = mp * l;
        double tmp = (f + pml * thd * thd * sn) / tm;
        double thacc = (g * sn - c * tmp) / (l * (4.0 / 3.0 - mp * c * c / tm));
        double xacc = tmp - pml * thacc * c / tm;
        s[0] += dt * s[1]; s[1] += dt * xacc; s[2] += dt * s[3]; s[3] += dt * thacc;
        return std::abs(s[0]) > 2.4 || std::abs(s[2]) > 0.2095;
    }
};

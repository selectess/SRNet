// Browser bridge: exposes the Demo (SRNet unmodified + CartPole + fixed reflex arc) to JavaScript.
#include "demo_core.hpp"
#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#else
#define EMSCRIPTEN_KEEPALIVE
#endif
static Demo DD[2];   // [0] pilot alone (SRNet watches, no reflex)  [1] pilot + SRNet reflex
extern "C" {
EMSCRIPTEN_KEEPALIVE void cp_init(int i, int with_srnet, double seed) { bool sv = DD[i].server; double nz = DD[i].noise; DD[i].init(with_srnet != 0, (uint32_t)seed); DD[i].server = sv; DD[i].noise = nz; }
EMSCRIPTEN_KEEPALIVE int cp_tick(int i) { return DD[i].tick() ? 1 : 0; }
EMSCRIPTEN_KEEPALIVE double cp_get(int i, int k) {
    Demo& D = DD[i];
    switch (k) {
        case 0: return D.env.s[0]; case 1: return D.env.s[1]; case 2: return D.env.s[2]; case 3: return D.env.s[3];
        case 4: { const char* s = D.st; return s[0] == 'L' ? 0 : s[0] == 'H' ? 1 : s[0] == 'D' ? 2 : 3; }
        case 5: return D.sign; case 6: return (double)D.flips; case 7: return (double)D.falls; case 8: return (double)D.ticks;
        case 9: return D.server ? D.srv.r1_cnt : D.net.node[0].core.any_r1_alert; case 10: return D.server ? D.srv.reflex_alert : D.net.node[1].core.any_r1_alert;
        case 11: return D.server ? D.srv.synth.last_mean_tension : D.net.node[0].last_mean_tension; case 12: return D.server ? D.srv.synth.last_mean_tension : D.net.node[1].last_mean_tension;
        case 13: return D.run; case 14: return D.env.g; case 15: return D.motor; case 16: return D.cool;
        case 17: return D.server ? D.srv.ticks : D.net.ticks; case 18: return D.net.last_enstrophy; case 19: return D.net.last_conductance;
        case 20: case 21: case 22: return D.srv.dom[k - 20].sout_alert;        // the three domain alerts (the 2-of-3 vote)
        case 23: return D.srv.synth.last_mean_tension;                         // synthesis tension (surprise trace)
    }
    if (k >= 30 && k <= 38) return D.X[k - 30];                                // the 9 inputs of the last step
    if (k >= 100 && k <= 126) { int d = (k - 100) / 9, n = (k - 100) % 9;      // node tension + 1 if its alert fires
        return D.srv.dom[d].node[n].last_mean_tension + (D.srv.dom[d].node[n].core.any_r1_alert ? 1 : 0); }
    return 0;
}
EMSCRIPTEN_KEEPALIVE void cp_set(int i, int k, double v) {
    Demo& D = DD[i];
    switch (k) {
        case 0: D.env.g = v; break; case 1: D.motor = v; break; case 2: D.kick = v; break;
        case 3: D.use_srnet = v != 0; break; case 4: D.reflex_window = (int)v; break; case 5: D.env.l = v; break; case 6: D.noise = v; break; case 7: D.server = v != 0; break; case 8: D.debounce = (int)v; break; case 9: D.warmup = (int)v; break;
    }
}
}

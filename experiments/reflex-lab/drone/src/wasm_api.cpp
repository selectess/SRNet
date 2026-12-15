// Browser bridge for the drone lab: two drones, [0] pilot alone (SRNet watches, wired to nothing), [1] pilot + SRNet reflex.
#include "demo_core.hpp"
#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#else
#define EMSCRIPTEN_KEEPALIVE
#endif
static DroneDemo DR[2];
extern "C" {
EMSCRIPTEN_KEEPALIVE void dr_init(int i, int with_srnet, double seed) { DR[i].init(with_srnet != 0, (uint32_t)seed); }
EMSCRIPTEN_KEEPALIVE void dr_storm(int i, double U) { DR[i].storm(U); }
EMSCRIPTEN_KEEPALIVE int dr_tick(int i) { return DR[i].tick(); }
EMSCRIPTEN_KEEPALIVE double dr_get(int i, int k) {
    DroneDemo& D = DR[i]; Drone& d = D.d;
    switch (k) {
        case 0: case 1: case 2: return d.p[k];
        case 3: return d.ph; case 4: return d.th; case 5: return d.ps;
        case 6: { const char* s = D.st; return s[0] == 'L' ? 0 : s[0] == 'H' ? 1 : s[0] == 'D' ? 2 : 3; }
        case 7: return d.landing ? 1 : 0; case 8: return d.ground ? 1 : 0; case 9: return D.lost ? 1 : 0;
        case 10: return D.out_zone ? 1 : 0; case 11: return D.hard_touch() ? 1 : 0;
        case 12: return d.touch_vz; case 13: return d.touch_vh; case 14: return d.touch_tilt;
        case 15: return (double)D.ticks; case 16: return (double)D.reflex_tick; case 17: return (double)D.break_tick;
        case 18: return D.run; case 19: return d.U; case 20: return d.wdir; case 21: return d.tilt();
        case 22: return std::hypot(d.p[0], d.p[1]); case 23: return D.maxdist;
        case 24: case 25: case 26: case 27: return d.rot[k - 24] / d.hover_w();
        case 28: case 29: case 30: return D.srv.dom[k - 28].sout_alert;
        case 31: return D.srv.synth.last_mean_tension;
        case 32: return d.air[0]; case 33: return d.air[1];
        case 34: return d.rnd();
        case 35: return d.contact ? 1 : 0;
        case 36: case 37: case 38: case 39: return d.qa[k - 36];   // attitude quaternion w, x, y, z   // draws from this drone's own generator (storm strength)
    }
    if (k >= 40 && k <= 48) return D.X[k - 40];
    if (k >= 100 && k <= 126) { int dd = (k - 100) / 9, n = (k - 100) % 9;      // node tension + 1 if its alert fires
        return D.srv.dom[dd].node[n].last_mean_tension + (D.srv.dom[dd].node[n].core.any_r1_alert ? 1 : 0); }
    return 0;
}
}

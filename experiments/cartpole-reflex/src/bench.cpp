#include "demo_core.hpp"
#include <cstdio>
int main(int argc, char** argv) {
    double SC = argc > 1 ? atof(argv[1]) : 100, OF = argc > 2 ? atof(argv[2]) : 0; int W = argc > 3 ? atoi(argv[3]) : 3; double NZ = argc > 4 ? atof(argv[4]) : 0; uint32_t SEED = argc > 5 ? atoi(argv[5]) : 12345;
    struct Ev { int t; const char* what; double g, motor; } ev[] = {
        {0, "calm", 9.8, 1}, {2000, "gravity 15", 15, 1}, {4000, "motor reversed", 15, -1}, {6000, "back to normal", 9.8, 1}, {8000, "motor reversed", 9.8, -1}, {10000, "end", 9.8, -1}};
    for (int with = 1; with >= 0; --with) {
        Demo d; d.SC = SC; d.OF = OF; d.reflex_window = W; d.init(with, SEED + with); d.noise = NZ; d.server = getenv("EDGE") == nullptr;  // SERVER mode by default, as in the web demo
        std::printf("== %s\n", with ? "pilot + SRNet reflex" : "pilot alone");
        for (int e = 0; e < 5; ++e) {
            d.env.g = ev[e].g; d.motor = ev[e].motor;
            long f0 = d.falls; int firstR = -1, firstD = -1, nonCalm = 0, firstFall = -1;
            for (int t = ev[e].t; t < ev[e + 1].t; ++t) {
                bool fell = d.tick();
                if (fell && firstFall < 0) firstFall = t - ev[e].t;
                bool R = !strcmp(d.st, "REFLEX"), D = !strcmp(d.st, "DOUBT");
                if (R && firstR < 0) firstR = t - ev[e].t;
                if ((R || D) && firstD < 0) firstD = t - ev[e].t;
                if ((R || D) && t - ev[e].t > 300) nonCalm++;
            }
            std::printf("  %-15s falls=%3ld firstFall=%5d firstDOUBT/REFLEX=%5d firstREFLEX=%5d alertTicksAfter300=%4d flips=%ld\n",
                ev[e].what, d.falls - f0, firstFall, firstD, firstR, nonCalm, d.flips);
        }
    }
}

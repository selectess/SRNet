// ============================================================================
// SRNet v1.0 — Sub-Reflexive Network (Native UNIX Ports & Plugs)
// Powered by System Sub-0 STPMC v0.2 (stpmc_core.hpp, SHA 068902f7)
// Zero external dependencies · C++17 + POSIX · -O3 -Wall -Wextra -Werror
//
// CLI:
//   srnet verify
//   srnet bench
//   srnet status
//   srnet run --mode <edge|server> [--in stdin://|file://...|unix://...]
//             [--out stdout://|jsonl://...|unix://...] [--on-change]
//             [--debounce N] [--log path] [--profile P]
// ============================================================================
#include "stpmc_core.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

static constexpr double PI_D = 3.14159265358979323846;

struct MorphState { double u[4] = {0.0, 0.0, 0.0, 0.0}; };

static MorphState rotate_so4(const MorphState& v, double phi) {
    double c = std::cos(phi), s = std::sin(phi);
    return {{ c*v.u[0] - s*v.u[1], s*v.u[0] + c*v.u[1], c*v.u[2] - s*v.u[3], s*v.u[2] + c*v.u[3] }};
}

struct STPMCNode {
    STPMC_TS_Core core;
    double q_mem[STPMC_TS_Core::MAX_C]    = {};
    double fut_mem[STPMC_TS_Core::MAX_C]  = {};
    double dev_base[STPMC_TS_Core::MAX_C] = {};
    double tension[STPMC_TS_Core::MAX_C]  = {};
    double last_mean_tension = 0.0;
    uint64_t doubt_acts = 0, steps = 0;

    void reset(int C, int H = 5, int profile = 1) {
        core.reset(C, H);
        core.set_profile(profile);
        for (int i = 0; i < STPMC_TS_Core::MAX_C; ++i) {
            q_mem[i] = fut_mem[i] = tension[i] = 0.0;
            dev_base[i] = 0.5;
        }
        last_mean_tension = 0.0;
        doubt_acts = steps = 0;
    }

    MorphState step_and_express(const double* x_in, const double* crit_hi = nullptr) {
        core.step(x_in, crit_hi);
        steps++;
        MorphState s{};
        if (core.ticks < 3) return s;

        int h_last = std::max(0, core.H - 1);
        double max_tens = 0.0, mean_tens = 0.0;
        double sum_z = 0.0, sum_fut = 0.0, sum_g = 0.0, max_cus = 0.0;
        int sp_sum = 0;

        // Scale-shock recovery (T-IMP-6) + out-of-scale (>10x) post-shock baseline decontamination
        // Zero effect on nominal telemetry or bounded [-1, 1] internal states!
        for (int i = 0; i < core.C; ++i) {
            double s_floor = std::max(1e-3, 1e-4 * std::abs(core.l0[i]));
            if (core.sig_min[i] > 10.0 * s_floor)
                core.sig_min[i] = std::max(s_floor, 0.92 * core.sig_min[i]);
            if (core.r1_flag[i] || core.spikes[i] > 0) continue;
            double ref_mag = std::max({core.base_dev[i], core.sig_min[i], 1.0});
            if (std::abs(core.l0[i] - core.base_slow[i]) > 5.0 * ref_mag)
                core.base_slow[i] = 0.70 * core.base_slow[i] + 0.30 * core.l0[i];
        }

        for (int i = 0; i < core.C; ++i) {
            double sig  = std::max(core.sig_min[i], core.res_var[i]);
            double bdev = std::max({core.base_dev[i], sig, 1e-3});
            double q_now   = std::clamp((core.l0[i] - core.base_slow[i]) / bdev, -12.0, 12.0);
            double fut_now = std::clamp((core.pred[h_last][i] - core.l0[i]) / bdev, -12.0, 12.0);

            double dev_now = std::abs(q_now - q_mem[i]) + std::abs(fut_now - fut_mem[i]);
            if (core.ticks <= 25) dev_base[i] = 0.85 * dev_base[i] + 0.15 * std::clamp(dev_now, 0.25, 10.0);
            else if (core.spikes[i] <= 0 && !core.r1_flag[i])
                dev_base[i] = 0.98 * dev_base[i] + 0.02 * std::clamp(dev_now, 0.25, 10.0);

            double lr_m = (core.spikes[i] < 0) ? 0.04 : ((core.spikes[i] == 0) ? 0.015 : 0.005);
            q_mem[i]   = std::clamp((1.0 - lr_m) * q_mem[i]   + lr_m * std::clamp(q_now, -4.0, 4.0),   -4.0, 4.0);
            fut_mem[i] = std::clamp((1.0 - lr_m) * fut_mem[i] + lr_m * std::clamp(fut_now, -4.0, 4.0), -4.0, 4.0);

            double d = 0.0;
            if (core.ticks > 25 && !core.r1_flag[i] && core.spikes[i] >= 0) {
                double ratio = dev_now / std::max(0.25, dev_base[i]);
                if (ratio > 2.2) d = std::clamp((ratio - 2.2) / 2.5, 0.0, 1.0);
            }
            tension[i] = std::clamp(0.72 * tension[i] + 0.28 * d, 0.0, 1.0);
            max_tens = std::max(max_tens, tension[i]);
            mean_tens += tension[i];
            sum_z += q_now; sum_fut += fut_now;
            sum_g += double(core.g_mem[i][core.win_branch[i]]);
            max_cus = std::max({max_cus, core.cusum_pos[i], core.cusum_neg[i], 0.25 * core.drift_cusum[i]});
            sp_sum += int(core.spikes[i]);
        }
        mean_tens /= double(core.C);
        last_mean_tension = mean_tens;

        // Attenuated Doubt Loop (Phase 5-6 -> Phase 4 SAR -> Phase 3 TOR/RLS, rev_cur <= 0.35 < 1)
        if (core.ticks >= 25 && max_tens > 0.20) {
            doubt_acts++;
            double rev_cur = std::clamp(0.35 * max_tens, 0.0, 0.35);
            for (int i = 0; i < core.C; ++i) {
                if (tension[i] <= 0.15) continue;
                if (core.g_mem[i][2] < -0.25f)
                    core.g_mem[i][2] = float(std::clamp(double(core.g_mem[i][2]) * (1.0 - rev_cur), -1.0, 1.0));
                int wm = core.win_branch[i];
                if (wm != 2 && core.g_mem[i][wm] > 0.50f)
                    core.g_mem[i][wm] = float(std::clamp(double(core.g_mem[i][wm]) - 0.12 * rev_cur, -1.0, 1.0));
            }
            double Pz[STPMC_TS_Core::MAX_C] = {}, K[STPMC_TS_Core::MAX_C] = {}, denom = 0.985;
            for (int i = 0; i < core.C; ++i) {
                double acc = 0.0; for (int j = 0; j < core.C; ++j) acc += core.P[i][j] * core.prev_z[j];
                Pz[i] = acc; denom += core.prev_z[i] * acc;
            }
            double inv_d = 1.0 / std::max(1e-9, denom);
            for (int i = 0; i < core.C; ++i) K[i] = Pz[i] * inv_d;
            for (int i = 0; i < core.C; ++i) {
                if (tension[i] <= 0.15) continue;
                double sig = std::max(core.sig_min[i], core.res_var[i]);
                double rhat = 0.0; for (int j = 0; j < core.C; ++j) rhat += core.W[i][j] * core.prev_z[j];
                double innov = std::clamp((core.l0[i] - core.last_pred[i][1]) - rhat, -2.5 * sig, 2.5 * sig);
                for (int j = 0; j < core.C; ++j)
                    core.W[i][j] = std::clamp(core.W[i][j] + rev_cur * 0.40 * innov * K[j], -2.5 * sig, 2.5 * sig);
            }
        }

        s.u[0] = std::tanh((sum_z / double(core.C)) * 0.65);
        s.u[1] = std::tanh((sum_fut / double(core.C)) * 1.15);
        s.u[2] = std::clamp(sum_g / double(core.C), -1.0, 1.0);
        double sgn = (sp_sum > 0) ? 1.0 : ((sp_sum < 0) ? -1.0 : 0.25);
        s.u[3] = std::tanh(max_cus / 10.0 + 0.65 * mean_tens) * sgn;
        return s;
    }

    bool verify_invariants() const {
        for (int i = 0; i < core.C; ++i) {
            if (!std::isfinite(q_mem[i]) || std::abs(q_mem[i]) > 4.01) return false;
            if (!std::isfinite(fut_mem[i]) || std::abs(fut_mem[i]) > 4.01) return false;
            if (!std::isfinite(tension[i]) || tension[i] < -1e-9 || tension[i] > 1.0 + 1e-9) return false;
            for (int m = 0; m < STPMC_TS_Core::TOR_M; ++m)
                if (!std::isfinite(core.g_mem[i][m]) || std::abs(core.g_mem[i][m]) > 1.001f) return false;
        }
        return true;
    }
};

// ============================================================================
// SRNet-9 (EDGE): Exact qualified Mac Kit S_out dynamics (zero base_slow drift!)
// ============================================================================
struct SRNet {
    static constexpr int N = 9;
    STPMCNode node[N];
    MorphState U[N], U_prev[N];
    double theta[N] = {};
    bool adj[N][N] = {};
    double K_rad[N][N] = {}, Omega[N][N] = {};
    uint64_t ticks = 0;

    double last_enstrophy = 0.0, last_conductance = 1.0, last_symp_align = 0.0, last_fut_div = 0.0;
    double prev_pole_energy = 0.0;
    bool sout_alert = false, unified_alert = false;
    int corrupt_cd = 0;

    void init(int cA, int cB, uint32_t seed = 42, int profile = 1) {
        node[0].reset(cA, 5, profile);
        node[1].reset(cB, 5, profile);
        for (int i = 2; i < N; ++i) node[i].reset(4, 5, profile);
        for (int i = 0; i < N; ++i) {
            U[i] = {}; U_prev[i] = {};
            for (int j = 0; j < N; ++j) { adj[i][j] = false; K_rad[i][j] = 0.0; Omega[i][j] = 0.0; }
        }
        ticks = 0;
        last_enstrophy = 0.0; last_conductance = 1.0; last_symp_align = 0.0;
        last_fut_div = 0.0; prev_pole_energy = 0.0;
        sout_alert = unified_alert = false; corrupt_cd = 0;

        theta[0] = 0.0; theta[1] = PI_D;
        for (int k = 0; k < 6; ++k) theta[2+k] = (PI_D / 6.0) + k * (PI_D / 3.0);
        theta[8] = 0.0;

        adj[2][0] = adj[7][0] = true;
        adj[4][1] = adj[5][1] = true;
        for (int k = 0; k < 6; ++k) {
            int u = 2+k, nxt = 2+((k+1)%6), prv = 2+((k+5)%6), opp = 2+((k+3)%6);
            adj[u][nxt] = adj[u][prv] = adj[u][opp] = true;
        }
        adj[2][4] = adj[4][2] = adj[5][7] = adj[7][5] = true;
        for (int j = 2; j <= 7; ++j) adj[8][j] = true;

        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> u_rad(0.40, 0.60), u_om(0.25, 0.45);
        int deg[8] = {};
        for (int i = 0; i < 8; ++i)
            for (int j = 0; j < 8; ++j) if (adj[i][j] || adj[j][i]) deg[i]++;
        for (int i = 2; i <= 7; ++i) {
            double s = 0.0;
            for (int j = 0; j < 8; ++j) if (adj[i][j]) { K_rad[i][j] = u_rad(rng); s += K_rad[i][j]; }
            if (s > 1e-9) for (int j = 0; j < 8; ++j) K_rad[i][j] /= s;
        }
        for (int i = 0; i < 8; ++i) {
            for (int j = i + 1; j < 8; ++j) {
                if (adj[i][j] || adj[j][i]) {
                    double w = u_om(rng) / std::sqrt(double(std::max(5, deg[i]) * std::max(5, deg[j])));
                    double sgn = (std::sin(theta[j] - theta[i]) >= 0.0) ? 1.0 : -1.0;
                    Omega[i][j] =  sgn * w;
                    Omega[j][i] = -sgn * w;
                }
            }
        }
    }

    void step(const double* xA, const double* xB, const double* critA = nullptr, const double* critB = nullptr) {
        const double gamma_diff = 0.22, sig_g = 0.65, eta_plast = 0.005;
        bool has_corrupt = false;
        for (int k = 0; k < node[0].core.C; ++k) if (!std::isfinite(xA[k]) || std::abs(xA[k]) > 1e8) has_corrupt = true;
        for (int k = 0; k < node[1].core.C; ++k) if (!std::isfinite(xB[k]) || std::abs(xB[k]) > 1e8) has_corrupt = true;
        if (has_corrupt) corrupt_cd = 25;
        U[0] = node[0].step_and_express(xA, critA);
        U[1] = node[1].step_and_express(xB, critB);
        if (!has_corrupt && corrupt_cd > 0) {
            for (int p = 0; p < 2; ++p)
                for (int c = 0; c < node[p].core.C; ++c) {
                    node[p].core.drift_cusum[c] *= 0.72;
                    node[p].core.base_slow[c] = 0.75 * node[p].core.base_slow[c] + 0.25 * node[p].core.l0[c];
                }
        }

        double vort_abs = 0.0, cond_acc = 0.0, fut_div_acc = 0.0;
        int cond_cnt = 0;
        for (int i = 2; i <= 7; ++i) {
            double conv[4] = {}, diff_num[4] = {}, diff_den = 0.0;
            for (int j = 0; j < 8; ++j) {
                if (!adj[i][j]) continue;
                const MorphState& uj = (j < 2) ? U[j] : U_prev[j];
                MorphState du{}; double dist2 = 0.0;
                for (int f = 0; f < 4; ++f) { du.u[f] = uj.u[f] - U_prev[i].u[f]; dist2 += du.u[f]*du.u[f]; }
                fut_div_acc += std::abs(uj.u[1] - U_prev[i].u[1]);
                MorphState rot = rotate_so4(du, theta[j] - theta[i]);
                for (int f = 0; f < 4; ++f) conv[f] += K_rad[i][j] * uj.u[f] + Omega[i][j] * rot.u[f];
                double dot_rv = 0.0; for (int f = 0; f < 4; ++f) dot_rv += rot.u[f] * U_prev[i].u[f];
                vort_abs += std::abs(Omega[i][j] * dot_rv);
                double wij = std::exp(-dist2 / (2.0 * sig_g * sig_g));
                for (int f = 0; f < 4; ++f) diff_num[f] += wij * du.u[f];
                diff_den += wij; cond_acc += wij; cond_cnt++;
            }
            double in_i[4] = {};
            for (int f = 0; f < 4; ++f) {
                double lap = (diff_den > 1e-9) ? (diff_num[f] / diff_den) : 0.0;
                in_i[f] = std::clamp(conv[f] + gamma_diff * lap, -2.0, 2.0);
            }
            U[i] = node[i].step_and_express(in_i);
        }

        double peak_u0 = 0.0;
        for (int k = 2; k <= 7; ++k) if (std::abs(U[k].u[0]) > std::abs(peak_u0)) peak_u0 = U[k].u[0];
        double mean_cond = cond_acc / double(std::max(1, cond_cnt));
        double inst_enstrophy = vort_abs / double(std::max(1, cond_cnt));
        double fut_div = fut_div_acc / double(std::max(1, cond_cnt));
        double symp_align = 0.5 * (U[0].u[0]*U[1].u[0] + U[0].u[1]*U[1].u[1]);

        double in_sout[4] = { peak_u0, inst_enstrophy + 0.25 * fut_div, symp_align, 1.0 - mean_cond };
        node[8].core.sig_min[2] = std::max(node[8].core.sig_min[2], 0.025);
        U[8] = node[8].step_and_express(in_sout);
        if (!has_corrupt && corrupt_cd > 0) {
            for (int c = 0; c < 4; ++c) {
                node[8].core.drift_cusum[c] *= 0.72;
                node[8].core.base_slow[c] = 0.75 * node[8].core.base_slow[c] + 0.25 * node[8].core.l0[c];
            }
            corrupt_cd--;
        }

        sout_alert = node[8].core.any_r1_alert;
        double pole_energy = std::max(std::abs(U[0].u[0]), std::abs(U[1].u[0]));
        bool pole_r1 = (node[0].core.any_r1_alert || node[1].core.any_r1_alert);
        unified_alert = sout_alert || (pole_r1 && (pole_energy >= 0.85 * prev_pole_energy) && (pole_energy > 0.35));
        prev_pole_energy = 0.70 * prev_pole_energy + 0.30 * pole_energy;

        if (ticks >= 40) {
            double gain = eta_plast * std::min(1.0, double(ticks - 40) / 80.0);
            for (int i = 2; i <= 7; ++i) {
                int sp = 0; for (int f = 0; f < 4; ++f) sp += int(node[i].core.spikes[f]);
                if (sp == 0) continue;
                double mod = (sp < 0) ? 1.0 : -0.35, s_rad = 0.0;
                for (int j = 0; j < 8; ++j) if (adj[i][j]) {
                    double dot = 0.0; for (int f = 0; f < 4; ++f) dot += U[i].u[f] * U[j].u[f];
                    K_rad[i][j] = std::clamp(K_rad[i][j] + gain * mod * (0.30 * dot - K_rad[i][j]), 0.02, 1.0);
                    s_rad += K_rad[i][j];
                }
                if (s_rad > 1e-9) for (int j = 0; j < 8; ++j) if (adj[i][j]) K_rad[i][j] /= s_rad;
            }
        }
        last_enstrophy = inst_enstrophy; last_conductance = mean_cond;
        last_symp_align = symp_align; last_fut_div = fut_div;
        for (int i = 0; i < N; ++i) U_prev[i] = U[i];
        ticks++;
    }

    const char* state_str() const {
        if (ticks < 80) return "LEARNING";
        if (sout_alert) return "REFLEX";
        if (node[0].last_mean_tension > 0.20 || node[1].last_mean_tension > 0.20) return "DOUBT";
        return "HOMEOSTASIS";
    }

    int express_edge_json(char* out, size_t cap) const {
        int ttf_min = -1;
        for (int k = 0; k < 2; ++k)
            for (int i = 0; i < node[k].core.C; ++i)
                if (node[k].core.ttf_steps[i] > 0 && (ttf_min < 0 || node[k].core.ttf_steps[i] < ttf_min))
                    ttf_min = node[k].core.ttf_steps[i];
        return std::snprintf(out, cap,
            "{\"mode\":\"edge\",\"t\":%llu,\"state\":\"%s\",\"r1_sout\":%d,\"r1_uni\":%d,\"poles\":[%d,%d],\"doubt\":[%.3f,%.3f],\"ens\":%.4f,\"cond\":%.4f,\"symp\":%.3f,\"ttf\":%d}",
            (unsigned long long)ticks, state_str(), sout_alert ? 1 : 0, unified_alert ? 1 : 0,
            node[0].core.any_r1_alert ? 1 : 0, node[1].core.any_r1_alert ? 1 : 0,
            node[0].last_mean_tension, node[1].last_mean_tension,
            last_enstrophy, last_conductance, last_symp_align, ttf_min);
    }

    bool verify_zero_drift(double& max_l1_err, double& max_antisym_err) const {
        max_l1_err = 0.0; max_antisym_err = 0.0;
        for (int i = 0; i < N; ++i) if (!node[i].verify_invariants()) return false;
        for (int i = 2; i <= 7; ++i) {
            double s = 0.0;
            for (int j = 0; j < 8; ++j) if (adj[i][j]) s += K_rad[i][j];
            max_l1_err = std::max(max_l1_err, std::abs(s - 1.0));
            if (max_l1_err > 1e-9) return false;
        }
        for (int i = 0; i < 8; ++i)
            for (int j = 0; j < 8; ++j)
                max_antisym_err = std::max(max_antisym_err, std::abs(Omega[i][j] + Omega[j][i]));
        return max_antisym_err <= 1e-12;
    }
};

// ============================================================================
// SRNetServer: 3 x SRNet-9 Parallel (Compute, Memory, IO) -> 7 Structured Outputs
// ============================================================================
struct SRNetServer {
    SRNet dom[3];
    STPMCNode synth;
    uint64_t ticks = 0;
    int r1_7[7] = {};
    int r1_cnt = 0;
    bool reflex_alert = false;
    int corrupt_cooldown = 0;

    void init(uint32_t seed = 42, int profile = 1) {
        for (int d = 0; d < 3; ++d) dom[d].init(3, 3, seed + uint32_t(d * 17), profile);
        synth.reset(4, 5, profile);
        ticks = 0; r1_cnt = 0; reflex_alert = false; corrupt_cooldown = 0;
        for (int k = 0; k < 7; ++k) r1_7[k] = 0;
    }

    void step(const double x9[9]) {
        bool has_corrupt = false;
        for (int k = 0; k < 9; ++k) {
            if (!std::isfinite(x9[k]) || std::abs(x9[k]) > 1e8) { has_corrupt = true; break; }
        }
        if (has_corrupt) corrupt_cooldown = 25;
        const double* p0 = x9 + 0; const double* p1 = x9 + 3; const double* p2 = x9 + 6;
        double b0[3] = {p1[0], p2[0], p2[1]};
        double b1[3] = {p2[0], p2[1], p0[0]};
        double b2[3] = {p0[0], p0[2], p1[0]};

        for (int d = 0; d < 3; ++d) {
            dom[d].node[8].core.sig_min[0] = std::max(dom[d].node[8].core.sig_min[0], 0.04);
            dom[d].node[8].core.sig_min[2] = std::max(dom[d].node[8].core.sig_min[2], 0.03);
        }
        dom[0].step(p0, b0);
        dom[1].step(p1, b1);
        dom[2].step(p2, b2);
        if (!has_corrupt && corrupt_cooldown > 0) {
            for (int d = 0; d < 3; ++d) {
                for (int c = 0; c < 4; ++c) {
                    dom[d].node[8].core.drift_cusum[c] *= 0.75;
                    dom[d].node[8].core.base_slow[c] = 0.80 * dom[d].node[8].core.base_slow[c] + 0.20 * dom[d].node[8].core.l0[c];
                }
            }
            corrupt_cooldown--;
        }

        double in_s[4] = {
            std::sqrt((dom[0].U[8].u[0]*dom[0].U[8].u[0] + dom[1].U[8].u[0]*dom[1].U[8].u[0] + dom[2].U[8].u[0]*dom[2].U[8].u[0]) / 3.0),
            (dom[0].last_enstrophy + dom[1].last_enstrophy + dom[2].last_enstrophy) / 3.0,
            (dom[0].last_symp_align + dom[1].last_symp_align + dom[2].last_symp_align) / 3.0,
            1.0 - (dom[0].last_conductance + dom[1].last_conductance + dom[2].last_conductance) / 3.0
        };

        for (int c = 0; c < 4; ++c) synth.core.sig_min[c] = std::max(synth.core.sig_min[c], 0.04);
        synth.step_and_express(in_s);

        r1_7[0] = dom[0].sout_alert ? 1 : 0;
        r1_7[1] = dom[1].sout_alert ? 1 : 0;
        r1_7[2] = dom[2].sout_alert ? 1 : 0;
        r1_7[3] = (r1_7[0] && r1_7[1]) ? 1 : 0;
        r1_7[4] = (r1_7[1] && r1_7[2]) ? 1 : 0;
        r1_7[5] = (r1_7[2] && r1_7[0]) ? 1 : 0;
        r1_7[6] = synth.core.any_r1_alert ? 1 : 0;
        r1_cnt = r1_7[0] + r1_7[1] + r1_7[2] + r1_7[6];
        reflex_alert = ((r1_7[0] + r1_7[1] + r1_7[2]) >= 2);
        ticks++;
    }

    const char* state_str() const {
        if (ticks < 80) return "LEARNING";
        if (reflex_alert) return "REFLEX";
        int doubt_doms = 0;
        for (int d = 0; d < 3; ++d) {
            if (dom[d].node[0].last_mean_tension > 0.20 || dom[d].node[1].last_mean_tension > 0.20)
                doubt_doms++;
        }
        return (synth.last_mean_tension > 0.20 || doubt_doms >= 2) ? "DOUBT" : "HOMEOSTASIS";
    }

    int express_server_json(char* out, size_t cap) const {
        double md = synth.last_mean_tension;
        for (int d = 0; d < 3; ++d) md = std::max({md, dom[d].node[0].last_mean_tension, dom[d].node[1].last_mean_tension});
        return std::snprintf(out, cap,
            "{\"mode\":\"server\",\"t\":%llu,\"state\":\"%s\",\"r1_7\":[%d,%d,%d,%d,%d,%d,%d],\"r1_cnt\":%d,\"doubt\":%.3f,\"ens\":%.4f,\"cond\":%.4f}",
            (unsigned long long)ticks, state_str(),
            r1_7[0], r1_7[1], r1_7[2], r1_7[3], r1_7[4], r1_7[5], r1_7[6],
            r1_cnt, md,
            (dom[0].last_enstrophy + dom[1].last_enstrophy + dom[2].last_enstrophy) / 3.0,
            (dom[0].last_conductance + dom[1].last_conductance + dom[2].last_conductance) / 3.0);
    }

    bool verify_zero_drift(double& max_l1, double& max_as) const {
        max_l1 = 0.0; max_as = 0.0;
        if (!synth.verify_invariants()) return false;
        for (int d = 0; d < 3; ++d) {
            double l1=0, as=0;
            if (!dom[d].verify_zero_drift(l1, as)) return false;
            max_l1 = std::max(max_l1, l1);
            max_as = std::max(max_as, as);
        }
        return true;
    }
};

// ============================================================================
// NATIVE POSIX PORTS (stdin://, file://, unix:// | stdout://, jsonl://, unix://)
// ============================================================================
static bool starts_with(const std::string& s, const char* p) {
    return s.rfind(p, 0) == 0;
}

static int open_unix_server_accept(const std::string& path) {
    ::unlink(path.c_str());
    int srv = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (srv < 0) return -1;
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path.c_str());
    if (::bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 || ::listen(srv, 1) < 0) {
        ::close(srv); return -1;
    }
    int cli = ::accept(srv, nullptr, nullptr);
    ::close(srv);
    return cli;
}

static int open_unix_client(const std::string& path) {
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path.c_str());
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd); return -1;
    }
    return fd;
}

static int run_ports(const std::string& mode, const std::string& in_port, const std::string& out_port,
                     const std::string& log_path, bool on_change, int debounce, int profile) {
    FILE* fin = stdin;
    bool close_in = false;
    std::string unlink_in_sock;

    if (starts_with(in_port, "file://")) {
        fin = std::fopen(in_port.substr(7).c_str(), "r");
        if (!fin) { std::fprintf(stderr, "Error: cannot open %s\n", in_port.c_str()); return 1; }
        close_in = true;
    } else if (starts_with(in_port, "unix://")) {
        unlink_in_sock = in_port.substr(7);
        int fd = open_unix_server_accept(unlink_in_sock);
        if (fd < 0) { std::fprintf(stderr, "Error: unix input bind/accept failed on %s\n", unlink_in_sock.c_str()); return 1; }
        fin = ::fdopen(fd, "r");
        close_in = true;
    }

    FILE* fout = stdout;
    bool close_out = false;
    if (starts_with(out_port, "jsonl://")) {
        fout = std::fopen(out_port.substr(8).c_str(), "a");
        if (!fout) { std::fprintf(stderr, "Error: cannot open %s\n", out_port.c_str()); return 1; }
        close_out = true;
    } else if (starts_with(out_port, "unix://")) {
        int fd = open_unix_client(out_port.substr(7));
        if (fd < 0) { std::fprintf(stderr, "Error: unix output connect failed on %s\n", out_port.c_str()); return 1; }
        fout = ::fdopen(fd, "w");
        close_out = true;
    }

    FILE* flog = log_path.empty() ? nullptr : std::fopen(log_path.c_str(), "a");

    SRNet edge; SRNetServer srv;
    bool is_srv = (mode == "server");
    if (is_srv) srv.init(42, profile); else edge.init(3, 3, 42, profile);

    char buf[1024], out[512];
    std::string prev_emitted;
    int alert_streak = 0;

    while (std::fgets(buf, sizeof(buf), fin)) {
        double vals[16] = {}; int idx = 0;
        char* p = buf;
        while (*p && idx < 16) {
            while (*p == ' ' || *p == '\t') ++p;
            if (*p == '\n' || *p == '\r' || *p == '\0') break;
            char* endp = nullptr;
            vals[idx++] = std::strtod(p, &endp);
            if (endp == p) break;
            p = endp;
            if (*p == ',') ++p;
        }
        int need = is_srv ? 9 : 6;
        if (idx < need) continue;

        const char* st = nullptr;
        if (is_srv) {
            srv.step(vals);
            srv.express_server_json(out, sizeof(out));
            st = srv.state_str();
        } else {
            edge.step(vals, vals + 3);
            edge.express_edge_json(out, sizeof(out));
            st = edge.state_str();
        }

        if (flog) { std::fputs(out, flog); std::fputc('\n', flog); std::fflush(flog); }

        bool emit = true;
        if (on_change) {
            bool is_al = (std::strcmp(st, "DOUBT") == 0 || std::strcmp(st, "REFLEX") == 0);
            alert_streak = is_al ? (alert_streak + 1) : 0;
            if (prev_emitted == st) emit = false;
            else if (is_al && alert_streak < debounce) emit = false;
            else if (emit) prev_emitted = st;
        }
        if (emit) {
            std::fputs(out, fout); std::fputc('\n', fout); std::fflush(fout);
        }
    }

    if (flog) std::fclose(flog);
    if (close_out && fout) std::fclose(fout);
    if (close_in && fin) std::fclose(fin);
    if (!unlink_in_sock.empty()) ::unlink(unlink_in_sock.c_str());
    return 0;
}

// ============================================================================
// EMBEDDED REPRODUCIBLE BENCHMARK (10 modern cyberattack scenarios, Linux & Mac)
// ============================================================================
static void bench_gen_base(int t, std::mt19937& rng, double x[9]) {
    std::normal_distribution<double> N01(0.0, 1.0);
    double cyc = std::sin(2.0 * PI_D * t / 60.0), sub = std::sin(2.0 * PI_D * t / 17.0);
    x[0] = std::max(0.0, 22.0 + 4.0*cyc + 1.5*sub + 1.8*N01(rng));
    x[1] = std::max(0.0,  6.0 + 1.2*cyc + 0.6*N01(rng));
    x[2] = std::max(0.0, 1800.0 + 250.0*cyc + 120.0*N01(rng));
    x[3] = std::max(0.0, 4.0 + 1.5*std::max(0.0, cyc) + 0.8*std::abs(N01(rng)));
    x[4] = std::max(1.0, 2.0 + 0.5*cyc + 0.3*N01(rng));
    x[5] = 0.0 + 1.5*N01(rng);
    x[6] = std::max(0.0, 120.0 + 25.0*cyc + 18.0*N01(rng));
    x[7] = std::max(0.0, 40.0 + 10.0*cyc + 8.0*N01(rng));
    x[8] = std::max(0.0, 55.0 + 12.0*cyc + 9.0*N01(rng));
}

static void bench_inject(int aid, int dt, int L, double x[9]) {
    double p = double(dt + 1) / double(L);
    switch (aid) {
        case 0: x[1]+=18*p; x[2]+=3200*p; x[3]+=35*p; x[4]+=6*p; break;
        case 1: x[0]+=28*p; x[7]+=420*p*p; x[8]+=380*p*p; break;
        case 2: x[1]+=14; x[5]+=45*std::sin(PI_D*p); x[6]+=2400*(0.4+0.6*p); break;
        case 3: x[5]+=6+18*p; x[6]+=900*p*p; break;
        case 4: x[0]+=15; break;
        case 5: x[0]=std::max(1.0,x[0]-12); x[1]+=32*(0.3+0.7*p); x[2]+=4500*p; x[6]+=1500*p; break;
        case 6: if (dt % 6 < 2) { x[8]+=260; x[5]+=14; } break;
        case 7: { double w = 0.5+0.5*std::sin(2*PI_D*dt/8); x[0]+=45*p*(0.4+0.6*w); x[2]+=3800*p*w; x[4]+=8*p; } break;
        case 8: { double e = std::exp(3.2*p)-1; x[3]+=4*e; x[4]+=1.2*e; x[2]+=220*e; x[1]+=1.5*e; } break;
        case 9: x[1]+=0.25; break;
    }
}

static int run_bench() {
    const char* names[10] = {
        "1. AI Agent Tool-Storm", "2. Slow Ransomware", "3. Fileless LOTL",
        "4. Slow Mem-Leak OOM", "5. Stealth Cryptojack", "6. Container Escape",
        "7. Periodic Exfil", "8. AI Agent Loop", "9. Exp Fork-Bomb", "10. Passive Rootkit TRAP"
    };
    const int lens[10] = {45, 60, 40, 75, 50, 40, 60, 50, 30, 50};
    SRNet edge; SRNetServer srv;
    double sum_e = 0, sum_s = 0; int fp_e = 0, fp_s = 0, tot_c = 0;

    std::printf("=== SRNet v1.0 REPRODUCIBLE 10-ATTACK BENCHMARK (EDGE vs SERVER) ===\n");
    for (int a = 0; a < 10; ++a) {
        edge.init(3, 3, 42, 1); srv.init(42, 1);
        std::mt19937 rng(1000 + a * 37);
        int te = 0, ts = 0;
        const int W = 800, CALM = 200;
        for (int t = 0; t < W + CALM + lens[a]; ++t) {
            double x[9]; bench_gen_base(t, rng, x);
            if (t >= W + CALM) bench_inject(a, t - (W + CALM), lens[a], x);
            double eA[3] = {x[0]+x[1], x[2], x[3]+x[4]}, eB[3] = {x[5], x[6], x[7]};
            edge.step(eA, eB); srv.step(x);
            if (t >= W && t < W + CALM) { tot_c++; if (edge.sout_alert) fp_e++; if (srv.reflex_alert) fp_s++; }
            if (t >= W + CALM) { if (edge.sout_alert) te++; if (srv.reflex_alert) ts++; }
        }
        double pe = 100.0 * te / lens[a], ps = 100.0 * ts / lens[a];
        if (a < 9) { sum_e += pe; sum_s += ps; }
        std::printf("%-26s | EDGE TPR=%5.1f%% | SERVER TPR=%5.1f%%\n", names[a], pe, ps);
    }
    std::printf("SUMMARY: EDGE meanTPR=%.1f%% (calmFPR=%.2f%%) | SERVER meanTPR=%.1f%% (calmFPR=%.2f%%)\n",
                sum_e/9.0, 100.0*fp_e/tot_c, sum_s/9.0, 100.0*fp_s/tot_c);
    return 0;
}

static int run_verify() {
    SRNet edge; edge.init(3, 3, 42, 1);
    std::mt19937 rng(42); std::normal_distribution<double> N025(0.0, 0.25), N1(0.0, 1.0);
    auto t0 = std::chrono::steady_clock::now();
    int fp_e = 0;
    for (int t = 0; t < 100000; ++t) {
        double drv = std::sin(2.0 * PI_D * t / 32.0);
        double a[3] = {10+1.5*drv+N025(rng), 20+drv+N025(rng), 5+0.5*drv+N025(rng)};
        double b[3] = {50+1.5*drv+N025(rng), 30+drv+N025(rng), 15+0.5*drv+N025(rng)};
        if (t == 50000) a[0] = std::numeric_limits<double>::quiet_NaN();
        edge.step(a, b);
        if (t >= 1000 && t != 50000 && edge.sout_alert) fp_e++;
    }
    double ms_e = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    double l1=0, as=0; bool ok_e = edge.verify_zero_drift(l1, as);
    double fpr_e = 100.0 * fp_e / 98999.0;

    edge.init(3, 3, 42, 1);
    int first_calm = -1, calm_streak = 0;
    for (int i = 0; i < 600; ++i) {
        double a[3] = {double(10+i%7), double(20+i%5), double(5+i%3)}, b[3] = {30.0, 15.0, 8.0};
        if (i==200){a[0]=NAN;a[1]=INFINITY;a[2]=-INFINITY;b[0]=1e200;b[1]=0;b[2]=0;}
        else if (i==201){for(int k=0;k<3;++k)a[k]=b[k]=1e6;}
        else if (i==202){for(int k=0;k<3;++k)a[k]=b[k]=0;}
        else if (i==204){for(int k=0;k<3;++k)a[k]=b[k]=NAN;}
        edge.step(a, b);
        if (i > 204) {
            if (!edge.sout_alert) { calm_streak++; if (first_calm < 0 && calm_streak >= 5) first_calm = i - 4; }
            else calm_streak = 0;
        }
    }
    int rec_e = (first_calm > 204) ? (first_calm - 204) : 999;

    SRNetServer srv; srv.init(42, 1);
    auto ts0 = std::chrono::steady_clock::now();
    int fp_s = 0;
    for (int t = 0; t < 50000; ++t) {
        double drv = std::sin(2.0 * PI_D * t / 32.0);
        double x[9]; for (int k=0;k<9;++k) x[k] = 10.0*(k+1) + (1.0+0.2*k)*drv + N025(rng);
        if (t == 25000) x[0] = std::numeric_limits<double>::quiet_NaN();
        srv.step(x);
        if (t >= 1000 && t != 25000 && srv.reflex_alert) fp_s++;
    }
    double ms_s = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - ts0).count();
    double l1_s=0, as_s=0; bool ok_s = srv.verify_zero_drift(l1_s, as_s);
    double fpr_s = 100.0 * fp_s / 48999.0;

    srv.init(42, 1); int wn_s = 0;
    auto pnorm = [](uint64_t& st) -> double {
        auto u = [&]() -> double { st = st * 6364136223846793005ULL + 1442695040888963407ULL; return ((st >> 11) + 0.5) / double(1ULL << 53); };
        return std::sqrt(-2.0 * std::log(u())) * std::cos(2.0 * PI_D * u());
    };
    uint64_t wst = 42ULL;
    for (int t = 0; t < 2500; ++t) {
        double x[9]; for (int k=0;k<9;++k) x[k] = pnorm(wst);
        srv.step(x); if (t >= 500 && srv.reflex_alert) wn_s++;
    }
    double wn_fpr_s = 100.0 * wn_s / 2000.0;

    srv.init(42, 1); int first_calm_s = -1, calm_streak_s = 0;
    for (int i = 0; i < 600; ++i) {
        double x[9] = {double(10+i%7), double(20+i%5), double(5+i%3), 30.0, 15.0, 8.0, 12.0, 4.0, 25.0};
        if (i==200){x[0]=NAN;x[1]=INFINITY;x[2]=-INFINITY;x[3]=1e200;for(int k=4;k<9;++k)x[k]=0;}
        else if (i==201){for(int k=0;k<9;++k)x[k]=1e6;}
        else if (i==202){for(int k=0;k<9;++k)x[k]=0;}
        else if (i==204){for(int k=0;k<9;++k)x[k]=NAN;}
        srv.step(x);
        if (i > 204) {
            if (!srv.reflex_alert) { calm_streak_s++; if (first_calm_s < 0 && calm_streak_s >= 5) first_calm_s = i - 4; }
            else calm_streak_s = 0;
        }
    }
    int rec_s = (first_calm_s > 204) ? (first_calm_s - 204) : 999;

    bool pass_e = ok_e && rec_e < 50 && fpr_e < 6.0;
    bool pass_s = ok_s && rec_s < 50 && wn_fpr_s < 3.0;
    std::printf("=== SRNet v1.0 PORTS & PLUGS SELF-VERIFY ===\n");
    std::printf("EDGE   (1x SRNet-9, %.1f KB): %.0f t/s | Drift=%s (L1=%.1e, Om=%.1e) | FPR99k=%.2f%% | CorrRec=%d ticks -> %s\n",
                double(sizeof(SRNet))/1024.0, 1e8/ms_e, ok_e?"PASS":"FAIL", l1, as, fpr_e, rec_e, pass_e?"PASS":"FAIL");
    std::printf("SERVER (3x SRNet-9, %.1f KB): %.0f t/s | Drift=%s (L1=%.1e, Om=%.1e) | FPR49k=%.2f%% | WN_FPR=%.2f%% | CorrRec=%d ticks -> %s\n",
                double(sizeof(SRNetServer))/1024.0, 50000.0*1000.0/ms_s, ok_s?"PASS":"FAIL", l1_s, as_s, fpr_s, wn_fpr_s, rec_s, pass_s?"PASS":"FAIL");
    return (pass_e && pass_s) ? 0 : 1;
}

int main(int argc, char** argv) {
    if (argc < 2 || std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h") {
        std::printf("SRNet v1.0 — Sub-Reflexive Network (System Sub-0 STPMC 068902f7)\n"
                    "Usage:\n"
                    "  srnet verify\n"
                    "  srnet bench\n"
                    "  srnet status\n"
                    "  srnet run --mode <edge|server> [--in stdin://|file://...|unix://...]\n"
                    "            [--out stdout://|jsonl://...|unix://...] [--on-change] [--debounce N] [--log path]\n");
        return 0;
    }
    std::string cmd = argv[1];
    if (cmd == "verify") return run_verify();
    if (cmd == "bench")  return run_bench();
    if (cmd == "status") {
        std::printf("{\"version\":\"1.0.0\",\"stpmc_sha\":\"068902f7\",\"edge_bytes\":%zu,\"server_bytes\":%zu,\"ports\":[\"stdin://\",\"file://\",\"stdout://\",\"jsonl://\",\"unix://\"]}\n",
                    sizeof(SRNet), sizeof(SRNetServer));
        return 0;
    }
    if (cmd == "run") {
        std::string mode = "edge", in_p = "stdin://", out_p = "stdout://", log_p = "";
        bool on_change = false; int debounce = 1, prof = 1;
        for (int i = 2; i < argc; ++i) {
            std::string a = argv[i];
            if (a == "--mode" && i + 1 < argc) mode = argv[++i];
            else if (a == "--in" && i + 1 < argc) in_p = argv[++i];
            else if (a == "--out" && i + 1 < argc) out_p = argv[++i];
            else if (a == "--log" && i + 1 < argc) log_p = argv[++i];
            else if (a == "--on-change") on_change = true;
            else if (a == "--debounce" && i + 1 < argc) debounce = std::max(1, std::atoi(argv[++i]));
            else if (a == "--profile" && i + 1 < argc) prof = std::atoi(argv[++i]);
        }
        return run_ports(mode, in_p, out_p, log_p, on_change, debounce, prof);
    }
    std::fprintf(stderr, "Unknown command: %s (use --help)\n", cmd.c_str());
    return 1;
}

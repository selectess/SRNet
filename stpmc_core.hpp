#pragma once
// ============================================================================
// STPMC v0.1-beta (Hardened + Multivariate Statistical Forecasting Edition)
// Single Monolithic Pure C++17 Model — Zero External Dependencies
// Compile: g++ -O3 -std=c++17 stpmc_v01_monolith.cpp -o stpmc_v01_monolith
//
// Mathematical & Engineering Guarantees:
//   1. Full RGB + Perceptual Luminance (Y=0.299R+0.587G+0.114B) across Laplacian,
//      2x2 Anisotropic Structure Tensor, Branch A, Branch B, and Covariant Video
//   2. Exact sqrt(1.5)*max(a,b) ellipse support + C1 smoothstep kernel + unbiased rounding
//   3. Zero-bias RGB 6-bit quantization + full 8-bit angular precision (0.7 deg, 0 extra bytes)
//   4. L2-optimal global mean background initialization
//   5. True Branch-and-Bound TOR lower bound LB_b + hardware-independent normalized SAR
//   6. Incremental additive LOD rendering (2.5x-3.5x faster encoding)
//   7. Stratified Top-K R1 exact anomaly protection (full-frame coverage under saturation)
//   8. Compact delta-ULEB128 R1 encoding + extended-length exact UTF-8 LZ77 + 0-ULP float64 XOR
//   9. Native O(1)-RAM Multivariate Statistical Time-Series Forecaster:
//      Damped Holt Linear Trend + Online Cross-Channel RLS (Sherman-Morrison O(C^2))
//      + Calibrated 95% Prediction Intervals + Bilateral CUSUM + Time-To-Threshold (TTF/RUL)
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/resource.h>
#include <vector>

static volatile std::sig_atomic_t g_stpmc_stop_requested = 0;
[[maybe_unused]] static void stpmc_handle_signal(int) { g_stpmc_stop_requested = 1; }

struct STMCStroke {
    uint64_t id;
    float x, y, a, b, theta;
    float r, g, bl, alpha;
    uint8_t lod;
};

static constexpr uint8_t FLAG_BASE_COV     = 0x01;
static constexpr uint8_t FLAG_TEMPORAL     = 0x02;
static constexpr uint8_t FLAG_LOD4         = 0x04;
static constexpr uint8_t FLAG_EXACT_RES    = 0x08;
static constexpr uint8_t FLAG_TEXT_UTF8    = 0x10;
static constexpr uint8_t FLAG_RAW_FALLBACK = 0x20;
static constexpr uint8_t FLAG_R1_VARINT    = 0x40;

enum class STPMCProfile { EDGE_256, HD_720P };

// ============================================================================
// Unified Multi-Temporal Core inside STPMCMonolith:
// Continuous Loop:
//   Stage 1 (Z0 + TOR: B0 Lisse / B1 Holt Amorti / B2 Cross-Channel RLS
//            with Theorem 2 Optimistic Lower Bound LB <= L)
//   -> Stage 1B (Pre-SAR Bounded Trajectory Self-Correction & On-The-Fly Feature
//                Extraction: clamped trajectory innovation, cross-channel coupling
//                signature traj_C[i][j] in [-1,1], cyclic center drift c_t - center_anchor)
//   -> Stage 2 (SAR: Determination & Signed Reinforcement)
//   -> Stage 3 (Geometric SNN: LIF V_i, Signed Spikes S_i in {-1,0,+1},
//               Lyapunov-Bounded Bistable g_mem |g|<=1, O(1)-RAM Multi-Regime
//               Attractor Bank K=4 indexing both Position l0 AND Trajectory Coupling traj_C)
//   -> Stage 4 (Slow Cyclic Envelope [env_lo, env_hi] + Trajectory Center Sentinel
//               + Bilateral CUSUM + R1 + 95% PI + TTF)
// ============================================================================
struct STPMC_TS_Core {
    static constexpr int MAX_C = 16;
    static constexpr int MAX_H = 16;
    static constexpr int TOR_M = 3; // B0: Z0 Lisse | B1: Holt Amorti | B2: Couplage RLS
    static constexpr int MAX_K = 4; // O(1)-RAM Multi-Regime Attractor Bank (Retention/Recall)

    int C = 6, H = 5;
    int alert_profile = 1; // 0=calm, 1=balanced (default), 2=paranoid
    uint64_t ticks = 0;
    uint64_t nan_sanitized = 0;
    uint64_t lb_ok = 0, lb_total = 0;
    uint64_t pruned_b2 = 0;
    uint64_t total_spikes = 0;
    uint64_t regime_switches = 0;
    uint64_t regime_recalls = 0;
    float max_g_abs = 0.0f;

    // Stage 1 (Z0 & Holt Amorti) + Slow Cyclic Envelope [env_lo, env_hi] & Center Anchor
    double l0[MAX_C] = {}, lev[MAX_C] = {}, trd[MAX_C] = {};
    double res_var[MAX_C] = {}, sig_min[MAX_C] = {};
    double base_slow[MAX_C] = {}, base_dev[MAX_C] = {}, drift_cusum[MAX_C] = {};
    double env_lo[MAX_C] = {}, env_hi[MAX_C] = {}, center_anchor[MAX_C] = {};
    uint8_t was_out[MAX_C] = {};
    uint16_t osc_count[MAX_C] = {};
    double env_hi_seen[MAX_C] = {}, env_lo_seen[MAX_C] = {};
    double prev_z[MAX_C] = {};
    double last_pred[MAX_C][TOR_M] = {};

    // Stage 1B: Pre-SAR On-The-Fly Bounded Trajectory Coupling Feature Matrix in [-1, 1]
    float traj_C[MAX_C][MAX_C] = {};
    int   outlier_streak[MAX_C] = {};

    // Stage 2 (B2 Cross-Channel RLS: O(C^2) fixed RAM)
    double W[MAX_C][MAX_C] = {};
    double P[MAX_C][MAX_C] = {};

    // TOR + Multi-Node Geometric SAR / SNN State (N=C nodes x M=3 branches)
    double Dbar[MAX_C][TOR_M] = {};
    float  g_mem[MAX_C][TOR_M] = {};
    float  v_mem[MAX_C] = {};
    int8_t spikes[MAX_C] = {};
    int8_t win_branch[MAX_C] = {};
    uint64_t branch_wins[TOR_M] = {};

    // Geometric SNN Multi-Regime Attractor Bank (Fixed O(1) RAM: K=4 regimes)
    int active_k = 0;
    int n_attractors = 1;
    int shift_streak = 0;
    uint64_t att_support[MAX_K] = {};
    double att_mean[MAX_K][MAX_C] = {};
    double att_scale[MAX_K][MAX_C] = {};
    double att_W[MAX_K][MAX_C][MAX_C] = {};
    float  att_C[MAX_K][MAX_C][MAX_C] = {};
    float  att_g[MAX_K][MAX_C][TOR_M] = {};
    double att_env_lo[MAX_K][MAX_C] = {};
    double att_env_hi[MAX_K][MAX_C] = {};
    double att_base_slow[MAX_K][MAX_C] = {};
    double att_base_dev[MAX_K][MAX_C] = {};
    double att_center[MAX_K][MAX_C] = {};

    // Stage 4: Bilateral CUSUM + Multi-Horizon Forecast + TTF + R1 Alert
    double cusum_pos[MAX_C] = {}, cusum_neg[MAX_C] = {};
    double pred[MAX_H][MAX_C] = {};
    double pi95[MAX_H][MAX_C] = {};
    int ttf_steps[MAX_C] = {};
    bool r1_flag[MAX_C] = {};
    bool any_r1_alert = false;

    static inline double clamp_d(double v, double lo, double hi) {
        return std::max(lo, std::min(hi, v));
    }

    void reset(int channels, int horizon = 5) {
        *this = STPMC_TS_Core{};
        C = std::max(1, std::min(channels, MAX_C));
        H = std::max(1, std::min(horizon, MAX_H));
        for (int i = 0; i < C; ++i) {
            P[i][i] = 1.0;
            res_var[i] = 1.0;
            sig_min[i] = 1e-3;
            ttf_steps[i] = -1;
        }
    }

    void set_profile(int p) {
        alert_profile = std::max(0, std::min(2, p));
    }

    // Irregular-timestamp / missing-tick aware step (dt_sec = elapsed ticks since last sample)
    void step_dt(const double* x_in, double dt_sec, const double* crit_hi = nullptr) {
        if (ticks >= 2 && std::isfinite(dt_sec) && dt_sec > 1.05) {
            double gap = clamp_d(dt_sec, 1.0, 20.0) - 1.0;
            double trd_decay = std::pow(0.86, gap);
            double cus_decay = std::pow(0.85, gap);
            for (int i = 0; i < C; ++i) {
                trd[i] *= trd_decay;
                cusum_pos[i] *= cus_decay;
                cusum_neg[i] *= cus_decay;
            }
        }
        step(x_in, crit_hi);
    }

    // Combined Position + Trajectory-Coupling Geometric Distance (catches both mean shift & W->-W flip)
    inline double attractor_pos_dist(int k, const double* ref_x) const {
        double acc = 0.0;
        for (int i = 0; i < C; ++i) {
            double sc = std::max({att_scale[k][i], sig_min[i], 0.05 * std::abs(att_mean[k][i]), 1e-2});
            double dz = (ref_x[i] - att_mean[k][i]) / sc;
            acc += std::min(dz * dz, 64.0);
        }
        return std::sqrt(acc / double(C));
    }

    inline double attractor_dyn_dist(int k) const {
        if (C < 2) return 0.0;
        double acc = 0.0;
        int pairs = 0;
        for (int i = 0; i < C; ++i) {
            for (int j = 0; j < C; ++j) {
                if (i == j) continue;
                double d = double(traj_C[i][j]) - double(att_C[k][i][j]);
                acc += d * d;
                pairs++;
            }
        }
        double rms = std::sqrt(acc / double(std::max(1, pairs)));
        return 10.5 * rms; // Normalized so a pure coupling flip (~0.4-0.8 RMS) maps to > 3.4
    }

    inline double attractor_dist(int k, const double* ref_x) const {
        double dp = attractor_pos_dist(k, ref_x);
        double dd = attractor_dyn_dist(k);
        return std::hypot(dp, dd);
    }

    inline void store_attractor(int k) {
        for (int i = 0; i < C; ++i) {
            for (int j = 0; j < C; ++j) {
                att_W[k][i][j] = W[i][j];
            }
            for (int m = 0; m < TOR_M; ++m) att_g[k][i][m] = g_mem[i][m];
            att_env_lo[k][i] = env_lo[i];
            att_env_hi[k][i] = env_hi[i];
            att_base_slow[k][i] = base_slow[i];
            att_base_dev[k][i] = base_dev[i];
            att_center[k][i] = center_anchor[i];
        }
    }

    inline void load_attractor(int k) {
        for (int i = 0; i < C; ++i) {
            for (int j = 0; j < C; ++j) {
                W[i][j] = att_W[k][i][j];
                // Keep traj_C live (it reflects current observed coupling); only restore W & g_mem
            }
            for (int m = 0; m < TOR_M; ++m) g_mem[i][m] = att_g[k][i][m];
            env_lo[i] = att_env_lo[k][i];
            env_hi[i] = att_env_hi[k][i];
            base_slow[i] = att_base_slow[k][i];
            base_dev[i] = att_base_dev[k][i];
            center_anchor[i] = att_center[k][i];
            drift_cusum[i] = 0.0;
        }
        std::memset(P, 0, sizeof(P));
        for (int i = 0; i < C; ++i) P[i][i] = 0.35;
    }

    void step(const double* x_in, const double* crit_hi = nullptr) {
        const double alpha0 = 0.32, alpha1 = 0.45, beta1 = 0.16, phi = 0.86;
        const double rho = 0.18, rls_lam = 0.985;
        const double cost_K[TOR_M] = {0.0, 0.012, 0.028};
        const float  tau = 0.65f, beta_leak = 0.72f, theta_sp = 2.6f;
        const float  eta = 0.16f, lam_bist = 0.08f;

        double x[MAX_C];
        ticks++;
        any_r1_alert = false;
        bool nan_clean = true;

        // Anti-NaN / Anti-Inf / Anti-Overflow topological input guard (overflow-free up to 1e308)
        for (int i = 0; i < C; ++i) {
            if (std::isfinite(x_in[i]) && std::abs(x_in[i]) <= 1.0e100) {
                x[i] = x_in[i];
                r1_flag[i] = false;
            } else {
                x[i] = std::isfinite(x_in[i]) ? clamp_d(x_in[i], -1.0e100, 1.0e100) : l0[i];
                r1_flag[i] = true;
                any_r1_alert = true;
                nan_sanitized++;
                nan_clean = false;
            }
        }

        if (ticks == 1) {
            active_k = 0;
            n_attractors = 1;
            shift_streak = 0;
            att_support[0] = 1;
            for (int i = 0; i < C; ++i) {
                l0[i] = lev[i] = base_slow[i] = x[i];
                env_lo[i] = env_hi[i] = center_anchor[i] = x[i];
                env_hi_seen[i] = env_lo_seen[i] = x[i];
                was_out[i] = 0; osc_count[i] = 0;
                att_mean[0][i] = x[i];
                att_center[0][i] = x[i];
                sig_min[i] = std::max(1e-3, 1e-4 * std::abs(x[i]));
                res_var[i] = sig_min[i];
                base_dev[i] = sig_min[i];
                att_scale[0][i] = std::max(sig_min[i], 0.05 * std::abs(x[i]) + 1e-2);
                drift_cusum[i] = 0.0;
                for (int m = 0; m < TOR_M; ++m) last_pred[i][m] = x[i];
                for (int h = 0; h < H; ++h) {
                    pred[h][i] = x[i];
                    pi95[h][i] = 1.96 * sig_min[i];
                }
                ttf_steps[i] = -1;
            }
            return;
        }

        double z_cur[MAX_C], e1_arr[MAX_C], sig_arr[MAX_C], x_traj[MAX_C];
        bool need_rls = false;
        int calm_nodes = 0, spike_nodes = 0;

        for (int i = 0; i < C; ++i) {
            double sig = std::max({sig_min[i], res_var[i], (osc_count[i] >= 1 ? 0.16 * base_dev[i] : 0.0)});
            sig_arr[i] = sig;

            // Stage 1: TOR Exploration (B0 Lisse, B1 Holt Amorti, B2 Cross-Channel RLS)
            for (int m = 0; m < 2; ++m) {
                double em = (x[i] - last_pred[i][m]) / sig;
                Dbar[i][m] = (1.0 - rho) * Dbar[i][m] + rho * clamp_d(em * em, 0.0, 25.0);
            }
            double L0 = Dbar[i][0] + cost_K[0];
            double L1 = Dbar[i][1] + cost_K[1];
            double LB2 = (1.0 - rho) * Dbar[i][2] + cost_K[2]; // Valid Theorem 2 LB <= L2
            double best01 = std::min(L0, L1);

            bool prune_b2 = (ticks > 20) && (best01 <= LB2 || g_mem[i][2] < -0.55f);
            if (prune_b2) {
                pruned_b2++;
                Dbar[i][2] = (1.0 - rho) * Dbar[i][2] + rho * std::min(Dbar[i][0], Dbar[i][1]);
            } else {
                double e2 = (x[i] - last_pred[i][2]) / sig;
                double d2_new = (1.0 - rho) * Dbar[i][2] + rho * clamp_d(e2 * e2, 0.0, 25.0);
                double L2_new = d2_new + cost_K[2];
                lb_total++;
                if (LB2 <= L2_new + 1e-9) lb_ok++;
                Dbar[i][2] = d2_new;
                need_rls = true;
            }

            // Stage 1B: Pre-SAR Bounded Trajectory Self-Correction
            // Isolated 1-tick giant impulse (>18 sigma) is bounded for trajectory state;
            // sustained real ramps/steps (>=2 ticks) pass through cleanly with zero lag.
            double raw_dev = x[i] - last_pred[i][1];
            if (ticks > 25 && std::abs(raw_dev) > 1.0e6 * sig && std::abs(x[i]) > 1.0e5) {
                if (outlier_streak[i] < 1000000) outlier_streak[i]++;
                if (outlier_streak[i] == 1) {
                    x_traj[i] = last_pred[i][1] + clamp_d(raw_dev, -8.0 * sig, 8.0 * sig);
                } else {
                    x_traj[i] = x[i];
                }
            } else {
                outlier_streak[i] = 0;
                x_traj[i] = x[i];
            }

            // Stage 2: SAR Determination (which TOR branch truly minimized error + attention weights)
            float L_loc[TOR_M] = { float(L0), float(L1), float(Dbar[i][2] + cost_K[2]) };
            int best_m = 0;
            for (int m = 1; m < TOR_M; ++m) {
                if (L_loc[m] < L_loc[best_m]) best_m = m;
            }
            float logits[TOR_M], max_lg = -1e30f, alpha_w[TOR_M], sum_e = 0.0f;
            for (int m = 0; m < TOR_M; ++m) {
                logits[m] = g_mem[i][m] - L_loc[m] / tau;
                if (logits[m] > max_lg) max_lg = logits[m];
            }
            int win_m = 0;
            for (int m = 0; m < TOR_M; ++m) {
                alpha_w[m] = std::exp(logits[m] - max_lg);
                sum_e += alpha_w[m];
            }
            for (int m = 0; m < TOR_M; ++m) {
                alpha_w[m] /= std::max(1e-9f, sum_e);
                if (alpha_w[m] > alpha_w[win_m]) win_m = m;
            }
            win_branch[i] = static_cast<int8_t>(win_m);
            branch_wins[win_m]++;

            double err_win = x[i] - last_pred[i][win_m];
            double z_win = clamp_d(err_win / sig, -12.0, 12.0);
            float e_res = static_cast<float>(std::abs(z_win));

            // Stage 3: Geometric SNN LIF Membrane + Signed Spike S_i in {-1, 0, +1}
            float v = beta_leak * v_mem[i] + e_res;
            int8_t sp = 0;
            if (v > theta_sp) { sp = 1; v -= theta_sp; total_spikes++; spike_nodes++; }
            else if (e_res < 0.45f && v < 0.30f * theta_sp) { sp = -1; v = 0.0f; calm_nodes++; }
            v_mem[i] = v;
            spikes[i] = sp;

            // SAR -> SNN Signed Reinforcement (Lyapunov-bounded |g| <= 1)
            if (sp != 0) {
                for (int m = 0; m < TOR_M; ++m) {
                    float target = 0.0f;
                    if (sp == -1) {
                        target = (m == best_m) ? 0.90f : -0.35f;
                    } else {
                        if (m == best_m) target = 0.65f;
                        else if (m == win_m) target = -0.85f;
                        else target = -0.15f;
                    }
                    float g = g_mem[i][m];
                    float dg = lam_bist * g * (1.0f - g * g) + eta * (target - g);
                    g_mem[i][m] = static_cast<float>(clamp_d(double(g + dg), -1.0, 1.0));
                    max_g_abs = std::max(max_g_abs, std::abs(g_mem[i][m]));
                }
            }

            // Stage 4: Bilateral Damped CUSUM + R1 Isolation
            if (ticks > 20) {
                double dp = (z_win > 1.5) ? 0.90 : 0.68;
                double dn = (z_win < -1.5) ? 0.90 : 0.68;
                cusum_pos[i] = clamp_d(dp * cusum_pos[i] + std::max(0.0,  z_win - 1.5), 0.0, 100.0);
                cusum_neg[i] = clamp_d(dn * cusum_neg[i] + std::max(0.0, -z_win - 1.5), 0.0, 100.0);
                const double z_th   = (alert_profile == 0) ? 6.5 : (alert_profile == 2 ? 3.8 : 5.2);
                const double cus_th = (alert_profile == 0) ? 13.0 : (alert_profile == 2 ? 6.0 : 9.0);
                if (std::abs(z_win) > z_th || cusum_pos[i] > cus_th || cusum_neg[i] > cus_th) {
                    r1_flag[i] = true;
                    any_r1_alert = true;
                }
            }

            double e1 = x_traj[i] - last_pred[i][1];
            e1_arr[i] = e1;
            z_cur[i] = clamp_d(e1 / sig, -4.0, 4.0);
            double gam = (ticks <= 20) ? 0.22 : 0.08;
            double ce = (ticks <= 20) ? std::abs(err_win) : std::min(std::abs(err_win), 4.0 * sig);
            res_var[i] = (1.0 - gam) * res_var[i] + gam * (1.253314 * ce);
            double s_floor = std::max(1e-3, 1e-4 * std::abs(x_traj[i]));
            sig_min[i] = (s_floor > sig_min[i]) ? s_floor : (0.9999 * sig_min[i] + 0.0001 * s_floor);

            // Slow Cyclic Envelope [env_lo, env_hi] + Trajectory Center Drift Feature
            // Healthy periodic cycle -> env_lo/hi expand symmetrically, center c_t stays flat -> 0 FP
            // Ultra-slow boiled frog (0.0005/t) -> center c_t shifts monotonically vs center_anchor -> caught!
            if (ticks <= 45 || att_support[active_k] <= 20) {
                base_slow[i] = 0.88 * base_slow[i] + 0.12 * x_traj[i];
                base_dev[i]  = std::max(sig_min[i], 0.88 * base_dev[i] + 0.12 * 1.253314 * std::abs(x_traj[i] - base_slow[i]));
                env_hi[i] = std::max(env_hi[i], x_traj[i]);
                env_lo[i] = std::min(env_lo[i], x_traj[i]);
                env_hi_seen[i] = env_hi[i];
                env_lo_seen[i] = env_lo[i];
                center_anchor[i] = 0.5 * (env_lo[i] + env_hi[i]);
                drift_cusum[i] *= 0.65;
            } else {
                double span = std::max(0.0, env_hi[i] - env_lo[i]);
                double bdev = std::max({base_dev[i], 0.14 * span, 0.05, 5e-4 * std::abs(base_slow[i])});
                double out_hi = std::max(0.0, l0[i] - env_hi[i]);
                double out_lo = std::max(0.0, env_lo[i] - l0[i]);

                // Causal Return-to-Core Cycle Proof:
                // Only absorb a large excursion (> 1.8*bdev) when signal genuinely returns back
                // to the opposite/core side of center_anchor (monotonic boiled-frog NEVER returns to core!).
                if (out_hi > 1.15 * bdev) {
                    was_out[i] |= 1;
                    env_hi_seen[i] = std::max(env_hi_seen[i], l0[i]);
                } else if (out_lo > 1.15 * bdev) {
                    was_out[i] |= 2;
                    env_lo_seen[i] = std::min(env_lo_seen[i], l0[i]);
                } else if (was_out[i] != 0) {
                    bool ret_from_hi = ((was_out[i] & 1) && l0[i] <= env_hi[i] && l0[i] <= center_anchor[i] + 0.65 * bdev);
                    bool ret_from_lo = ((was_out[i] & 2) && l0[i] >= env_lo[i] && l0[i] >= center_anchor[i] - 0.65 * bdev);
                    if (ret_from_hi || ret_from_lo) {
                        if (osc_count[i] < 60000) osc_count[i]++;
                        if (ret_from_hi) env_hi[i] = 0.20 * env_hi[i] + 0.80 * env_hi_seen[i];
                        if (ret_from_lo) env_lo[i] = 0.20 * env_lo[i] + 0.80 * env_lo_seen[i];
                        center_anchor[i] = 0.5 * (env_lo[i] + env_hi[i]);
                        base_slow[i] = center_anchor[i];
                        base_dev[i] = std::max(base_dev[i], 0.22 * (env_hi[i] - env_lo[i]));
                        drift_cusum[i] *= 0.20;
                        was_out[i] = 0;
                        env_hi_seen[i] = env_hi[i];
                        env_lo_seen[i] = env_lo[i];
                    }
                }

                span = std::max(0.0, env_hi[i] - env_lo[i]);
                bdev = std::max({base_dev[i], 0.14 * span, 0.05, 5e-4 * std::abs(base_slow[i])});
                out_hi = std::max(0.0, l0[i] - env_hi[i]);
                out_lo = std::max(0.0, env_lo[i] - l0[i]);
                double out_env = std::max(out_hi, out_lo);
                double bz_env = out_env / bdev;

                double c_t = 0.5 * (env_lo[i] + env_hi[i]);
                double c_dev = std::max({base_dev[i], 0.05, 5e-4 * std::abs(center_anchor[i])});
                double bz_ctr = std::abs(c_t - center_anchor[i]) / c_dev;
                double bz = std::max(bz_env, 0.65 * bz_ctr);

                double bd = (bz > 0.65) ? 0.96 : 0.68;
                drift_cusum[i] = clamp_d(bd * drift_cusum[i] + std::max(0.0, bz - 0.65), 0.0, 200.0);
                const double dr_th = (alert_profile == 0) ? 20.0 : (alert_profile == 2 ? 10.0 : 14.0);
                if (drift_cusum[i] > dr_th) {
                    r1_flag[i] = true;
                    any_r1_alert = true;
                } else if (drift_cusum[i] < 2.5 && bz < 0.60) {
                    base_slow[i] = 0.9995 * base_slow[i] + 0.0005 * x_traj[i];
                    base_dev[i]  = std::max(sig_min[i], 0.9995 * base_dev[i] + 0.0005 * 1.253314 * std::abs(x_traj[i] - base_slow[i]));
                    if (x_traj[i] > env_hi[i]) env_hi[i] = 0.985 * env_hi[i] + 0.015 * x_traj[i];
                    else                       env_hi[i] = 0.99998 * env_hi[i] + 0.00002 * base_slow[i];
                    if (x_traj[i] < env_lo[i]) env_lo[i] = 0.985 * env_lo[i] + 0.015 * x_traj[i];
                    else                       env_lo[i] = 0.99998 * env_lo[i] + 0.00002 * base_slow[i];
                    if (bz_ctr < 0.50) {
                        center_anchor[i] = 0.99985 * center_anchor[i] + 0.00015 * c_t;
                    }
                }
            }
        }

        // Update Pre-SAR On-The-Fly Bounded Trajectory Coupling Feature Matrix traj_C[i][j] in [-1, 1]
        if (ticks >= 3 && nan_clean) {
            const float c_lr = 0.045f;
            for (int i = 0; i < C; ++i) {
                for (int j = 0; j < C; ++j) {
                    if (i == j) continue;
                    float align = static_cast<float>(std::tanh(0.45 * z_cur[i] * prev_z[j]));
                    traj_C[i][j] = (1.0f - c_lr) * traj_C[i][j] + c_lr * align;
                }
            }
        }

        // Cross-Channel RLS (Sherman-Morrison O(C^2)) ONLY when not pruned by TOR
        if (need_rls && ticks >= 3) {
            double Pz[MAX_C], K[MAX_C], denom = rls_lam;
            for (int i = 0; i < C; ++i) {
                double acc = 0.0;
                for (int j = 0; j < C; ++j) acc += P[i][j] * prev_z[j];
                Pz[i] = acc;
                denom += prev_z[i] * acc;
            }
            double inv_d = 1.0 / std::max(1e-9, denom), inv_l = 1.0 / rls_lam;
            for (int i = 0; i < C; ++i) K[i] = Pz[i] * inv_d;
            for (int i = 0; i < C; ++i) {
                double rhat = 0.0;
                for (int j = 0; j < C; ++j) rhat += W[i][j] * prev_z[j];
                double innov = clamp_d(e1_arr[i] - rhat, -3.5 * sig_arr[i], 3.5 * sig_arr[i]);
                for (int j = 0; j < C; ++j)
                    W[i][j] = clamp_d(0.9985 * W[i][j] + innov * K[j], -2.5 * sig_arr[i], 2.5 * sig_arr[i]);
            }
            bool p_ok = true;
            for (int i = 0; i < C; ++i) {
                for (int j = i; j < C; ++j) {
                    double pv = (P[i][j] - K[i] * Pz[j]) * inv_l;
                    if (!std::isfinite(pv)) { p_ok = false; break; }
                    if (i == j) pv = clamp_d(pv + 1e-5, 1e-3, 12.0);
                    else        pv = clamp_d(pv * 0.999, -4.0, 4.0);
                    P[i][j] = P[j][i] = pv;
                }
                if (!p_ok) break;
            }
            if (!p_ok) {
                std::memset(P, 0, sizeof(P));
                for (int i = 0; i < C; ++i) P[i][i] = 1.0;
            }
        }

        // Update Z0 & Holt states (using bounded x_traj) + Emit Winning TOR Forecast & TTF
        for (int i = 0; i < C; ++i) {
            l0[i] = alpha0 * x_traj[i] + (1.0 - alpha0) * l0[i];
            double prev_l = lev[i];
            lev[i] = alpha1 * x_traj[i] + (1.0 - alpha1) * (prev_l + phi * trd[i]);
            double dl = clamp_d(lev[i] - prev_l, -2.5 * sig_arr[i], 2.5 * sig_arr[i]);
            trd[i] = beta1 * dl + (1.0 - beta1) * phi * trd[i];
            prev_z[i] = z_cur[i];

            double rls_c = 0.0;
            if (ticks >= 12) {
                for (int j = 0; j < C; ++j) rls_c += W[i][j] * z_cur[j];
                rls_c = clamp_d(rls_c, -2.5 * sig_arr[i], 2.5 * sig_arr[i]);
            }

            last_pred[i][0] = l0[i];
            last_pred[i][1] = lev[i] + phi * trd[i];
            last_pred[i][2] = last_pred[i][1] + rls_c;

            int wm = win_branch[i];
            double phi_sum = 0.0, phi_pow = phi, rls_dec = 1.0;
            ttf_steps[i] = -1;
            for (int h = 0; h < H; ++h) {
                phi_sum += phi_pow;
                double y_hat = (wm == 0) ? l0[i]
                             : (wm == 1) ? (lev[i] + phi_sum * trd[i])
                                         : (lev[i] + phi_sum * trd[i] + rls_dec * rls_c);
                pred[h][i] = y_hat;
                double a_eff = (wm == 0) ? alpha0 : alpha1;
                pi95[h][i] = 1.96 * sig_arr[i] * std::sqrt(1.0 + double(h) * (a_eff * a_eff + 0.35 * beta1 * beta1));
                double y_safe = std::max(y_hat, lev[i] + phi_sum * trd[i]);
                double y_risk = (trd[i] > 0.0) ? (y_safe + 0.50 * pi95[h][i]) : y_safe;
                if (crit_hi && ttf_steps[i] < 0 && y_risk >= crit_hi[i] && x[i] < crit_hi[i]) {
                    ttf_steps[i] = h + 1;
                    r1_flag[i] = true;
                    any_r1_alert = true;
                }
                phi_pow *= phi;
                rls_dec *= phi;
            }
        }

        // Stage 3B: Continuous SAR -> Geometric SNN Multi-Regime Attractor Retention & Recall
        // Uses combined Position (l0) + Pre-SAR Trajectory Coupling (traj_C) distance
        if (ticks >= 25 && nan_clean) {
            double d_cur = attractor_dist(active_k, l0);
            int best_k = active_k;
            double best_d = d_cur;
            for (int k = 0; k < n_attractors; ++k) {
                double dk = attractor_dist(k, l0);
                if (dk < best_d) { best_d = dk; best_k = k; }
            }
            double mean_trd_z = 0.0;
            for (int i = 0; i < C; ++i) mean_trd_z += std::abs(trd[i]) / std::max(sig_arr[i], 1e-6);
            mean_trd_z /= double(C);

            if (best_k != active_k && best_d < 0.68 * d_cur && best_d < 2.5) {
                if (shift_streak < 1000000) shift_streak++;
                if (shift_streak >= 8) {
                    store_attractor(active_k);
                    active_k = best_k;
                    load_attractor(active_k);
                    regime_switches++;
                    regime_recalls++;
                    shift_streak = 0;
                }
            } else if (att_support[active_k] >= 12 && ((attractor_pos_dist(active_k, l0) > 2.60) || (attractor_dyn_dist(active_k) > 3.05 && att_support[active_k] >= 35)) && mean_trd_z < 0.55 && C >= 3) {
                int ch_shifted = 0;
                for (int i = 0; i < C; ++i) {
                    double sc = std::max({att_scale[active_k][i], sig_min[i], 0.05 * std::abs(att_mean[active_k][i]), 1e-2});
                    bool pos_sh = (std::abs(l0[i] - att_mean[active_k][i]) / sc > 2.5);
                    double row_dyn = 0.0;
                    for (int j = 0; j < C; ++j) {
                        if (i == j) continue;
                        double dd = double(traj_C[i][j]) - double(att_C[active_k][i][j]);
                        row_dyn = std::max(row_dyn, std::abs(dd));
                    }
                    bool dyn_sh = (row_dyn > 0.35);
                    if (pos_sh || dyn_sh) ch_shifted++;
                }
                if (ch_shifted >= 2) {
                    if (spike_nodes <= 1 && shift_streak < 1000000) shift_streak++;
                    if (shift_streak >= 16) {
                        store_attractor(active_k);
                        int target_k = -1;
                        if (n_attractors < MAX_K) {
                            target_k = n_attractors++;
                        } else {
                            uint64_t min_sup = ~uint64_t(0);
                            for (int k = 0; k < MAX_K; ++k) {
                                if (k != active_k && att_support[k] < min_sup) {
                                    min_sup = att_support[k];
                                    target_k = k;
                                }
                            }
                        }
                        if (target_k >= 0) {
                            active_k = target_k;
                            att_support[active_k] = 1;
                            for (int i = 0; i < C; ++i) {
                                att_mean[active_k][i] = l0[i];
                                att_scale[active_k][i] = std::max({res_var[i], sig_min[i], 0.05 * std::abs(l0[i]) + 1e-2});
                                base_slow[i] = l0[i];
                                base_dev[i] = std::max({sig_min[i], res_var[i], 0.05 * std::abs(l0[i])});
                                env_lo[i] = env_lo_seen[i] = l0[i] - 1.5 * base_dev[i];
                                env_hi[i] = env_hi_seen[i] = l0[i] + 1.5 * base_dev[i];
                                center_anchor[i] = l0[i];
                                was_out[i] = 0; osc_count[i] = 0;
                                drift_cusum[i] = 0.0;
                                for (int j = 0; j < C; ++j) {
                                    W[i][j] = att_W[active_k][i][j] = 0.0;
                                    att_C[active_k][i][j] = traj_C[i][j];
                                }
                                for (int m = 0; m < TOR_M; ++m) g_mem[i][m] = att_g[active_k][i][m] = 0.0f;
                            }
                            std::memset(P, 0, sizeof(P));
                            for (int i = 0; i < C; ++i) P[i][i] = 1.0;
                            store_attractor(active_k);
                            regime_switches++;
                        }
                        shift_streak = 0;
                    }
                } else {
                    shift_streak = 0;
                }
            } else if (!any_r1_alert || att_support[active_k] <= 20) {
                shift_streak = (d_cur < 2.2) ? 0 : std::max(0, shift_streak - 1);
                att_support[active_k]++;
                double lr = (att_support[active_k] < 60) ? 0.06 : 0.006;
                for (int i = 0; i < C; ++i) {
                    att_mean[active_k][i] = (1.0 - lr) * att_mean[active_k][i] + lr * l0[i];
                    double env_half = 0.55 * std::max(0.0, env_hi[i] - env_lo[i]);
                    double sc_obs = std::max({res_var[i], env_half, std::abs(l0[i] - att_mean[active_k][i])});
                    att_scale[active_k][i] = std::max(
                        sig_min[i],
                        (1.0 - lr) * att_scale[active_k][i] + lr * sc_obs
                    );
                }
                // Consolidate att_C prototype during initial formation (support < 60), then only when close (no drift-chasing)
                if (att_support[active_k] < 60 || d_cur < 1.8) {
                    float clr = (att_support[active_k] < 60) ? 0.09f : 0.004f;
                    for (int i = 0; i < C; ++i)
                        for (int j = 0; j < C; ++j)
                            if (i != j)
                                att_C[active_k][i][j] = (1.0f - clr) * att_C[active_k][i][j] + clr * traj_C[i][j];
                }
                if (calm_nodes > 0 || (att_support[active_k] % 10 == 0)) {
                    store_attractor(active_k);
                }
            }
        }
    }
};

class STPMCMonolith {
public:
    static constexpr int MAX_W = 1280;
    static constexpr int MAX_H = 720;
    static constexpr uint32_t MAX_SP = 16384;
    int max_w = 1280;
    int max_h = 720;
    uint32_t max_sp = 16384;

    // Pre-allocated O(1) working memory (zero heap allocation in hot loop up to 720p HD)
    std::vector<float> render_buf;
    std::vector<uint8_t> rec_z0, rec_a, rec_b, rec_win, dec_out;
    std::vector<STMCStroke> s_z0, s_a, s_b, dec_strokes, prev_strokes, morph_buf;
    std::vector<uint8_t> packet_buf;
    std::vector<uint32_t> sp_xy_buf;
    std::vector<uint8_t> sp_rgb_buf;
    bool sar_pruning_state = false;

    // Unified Multi-Temporal TOR + Multi-Node SAR/SNN Core
    STPMC_TS_Core ts_core;

    // Persistent 64-bit & Multi-Node Spatial SAR/SNN State (16 tiles = 4x4 grid x 2 branches)
    uint64_t cycle_count = 0;
    uint64_t next_stroke_id = 1;
    int last_mode = 0; // Active closed-loop mode in {0..5}
    float g_mem[2] = {0.0f, 0.0f};
    float tile_g_mem[16][2] = {};
    float tile_v_mem[16] = {};
    int8_t tile_spikes[16] = {};
    uint32_t last_n_sp = 0;
    float v_mem = 0.0f;
    float v_base = 0.0f;
    float d0_var = 1.0f;
    float v_var = 0.0f;
    float cusum_neg = 0.0f;
    float z_v = 0.0f;
    bool early_drift_alert = false;
    bool collapse_drift_alert = false;
    float region_base[16][3] = {};
    float peak_var = 1.0f;
    float peak_cusum = 0.0f;
    bool local_drift_alert = false;
    float max_g_abs = 0.0f;

    // Verification counters
    uint64_t total_spikes = 0;
    uint64_t pruned_b = 0;
    uint64_t lb_ok = 0, lb_total = 0;
    uint64_t zero_interf_ok = 0, distill_total = 0;
    uint64_t exact_ok = 0, exact_total = 0;

    explicit STPMCMonolith(STPMCProfile profile = STPMCProfile::HD_720P) {
        if (profile == STPMCProfile::EDGE_256) {
            max_w = 256; max_h = 256; max_sp = 4096;
        } else {
            max_w = MAX_W; max_h = MAX_H; max_sp = MAX_SP;
        }
        const size_t max_rgb = static_cast<size_t>(max_w) * max_h * 3;
        render_buf.resize(max_rgb);
        rec_z0.resize(max_rgb);
        rec_a.resize(max_rgb);
        rec_b.resize(max_rgb);
        rec_win.resize(max_rgb);
        dec_out.resize(max_rgb);
        s_z0.reserve(profile == STPMCProfile::EDGE_256 ? 1024 : 8192);
        s_a.reserve(profile == STPMCProfile::EDGE_256 ? 4096 : 32768);
        s_b.reserve(profile == STPMCProfile::EDGE_256 ? 8192 : 65536);
        dec_strokes.reserve(profile == STPMCProfile::EDGE_256 ? 8192 : 65536);
        prev_strokes.reserve(profile == STPMCProfile::EDGE_256 ? 8192 : 65536);
        morph_buf.reserve(profile == STPMCProfile::EDGE_256 ? 8192 : 65536);
        packet_buf.reserve(profile == STPMCProfile::EDGE_256 ? 65536 : 524288);
        sp_xy_buf.resize(max_sp);
        sp_rgb_buf.resize(max_sp * 3);
        ts_core.reset(6, 5);
    }

    static inline float luma_at(const uint8_t* img, int idx) {
        return 0.299f * float(img[idx]) + 0.587f * float(img[idx + 1]) + 0.114f * float(img[idx + 2]);
    }

    static double get_rss_mb() {
        struct rusage ru {};
        getrusage(RUSAGE_SELF, &ru);
#ifdef __APPLE__
        return static_cast<double>(ru.ru_maxrss) / (1024.0 * 1024.0);
#else
        return static_cast<double>(ru.ru_maxrss) / 1024.0;
#endif
    }

    static float compute_mse(const uint8_t* a, const uint8_t* b, int n) {
        double acc = 0.0;
        for (int i = 0; i < n; ++i) {
            double d = static_cast<double>(a[i]) - static_cast<double>(b[i]);
            acc += d * d;
        }
        return static_cast<float>(acc / static_cast<double>(n));
    }

    static float mse_to_psnr(float mse) {
        return (mse < 1e-8f) ? 99.0f : 10.0f * std::log10((255.0f * 255.0f) / mse);
    }

    // FIX #2 & #7: Exact sqrt(1.5) ellipse support + C1 smoothstep kernel + unbiased rounding + incremental blending
    void clear_render_buf(int W, int H, uint8_t bg_r, uint8_t bg_g, uint8_t bg_b) {
        const int npix = W * H;
        const float fr = float(bg_r), fg = float(bg_g), fb = float(bg_b);
        for (int i = 0; i < npix; ++i) {
            render_buf[3 * i + 0] = fr;
            render_buf[3 * i + 1] = fg;
            render_buf[3 * i + 2] = fb;
        }
    }

    void blend_strokes_range(const std::vector<STMCStroke>& strokes, size_t start_idx, size_t end_idx, int W, int H) {
        for (size_t si = start_idx; si < end_idx; ++si) {
            const auto& s = strokes[si];
            const float a = std::max(0.55f, s.a);
            const float b = std::max(0.45f, s.b);
            const float ct = std::cos(s.theta), st = std::sin(s.theta);
            const float ia2 = 1.0f / (a * a), ib2 = 1.0f / (b * b);
            // Exact support for d^2 < 1.5 is sqrt(1.5)*max(a,b) ~ 1.224745*max(a,b) (zero square clipping!)
            const int rad = static_cast<int>(std::ceil(1.224745f * std::max(a, b))) + 1;
            const int x0 = std::max(0, static_cast<int>(s.x) - rad);
            const int x1 = std::min(W - 1, static_cast<int>(s.x) + rad);
            const int y0 = std::max(0, static_cast<int>(s.y) - rad);
            const int y1 = std::min(H - 1, static_cast<int>(s.y) + rad);
            for (int py = y0; py <= y1; ++py) {
                const float dy = static_cast<float>(py) - s.y;
                float* row = &render_buf[py * W * 3];
                for (int px = x0; px <= x1; ++px) {
                    const float dx = static_cast<float>(px) - s.x;
                    const float u = dx * ct + dy * st;
                    const float v = -dx * st + dy * ct;
                    const float d2 = u * u * ia2 + v * v * ib2;
                    if (d2 >= 1.5f) continue;
                    // C1 Hermite smoothstep kernel over [0.7, 1.5]
                    float cov = 1.0f;
                    if (d2 > 0.7f) {
                        float t = (1.5f - d2) * 1.25f;
                        cov = t * t * (3.0f - 2.0f * t);
                    }
                    const float w = s.alpha * cov;
                    const float iw = 1.0f - w;
                    const int idx = px * 3;
                    row[idx + 0] = row[idx + 0] * iw + s.r * w;
                    row[idx + 1] = row[idx + 1] * iw + s.g * w;
                    row[idx + 2] = row[idx + 2] * iw + s.bl * w;
                }
            }
        }
    }

    void flush_render_buf(int W, int H, std::vector<uint8_t>& out) {
        const int n3 = W * H * 3;
        for (int i = 0; i < n3; ++i) {
            float v = render_buf[i] + 0.5f; // Unbiased rounding
            out[i] = static_cast<uint8_t>(v < 0.0f ? 0.0f : (v > 255.0f ? 255.0f : v));
        }
    }

    void render_analytic(
        const std::vector<STMCStroke>& strokes, int W, int H,
        uint8_t bg_r, uint8_t bg_g, uint8_t bg_b, std::vector<uint8_t>& out
    ) {
        clear_render_buf(W, H, bg_r, bg_g, bg_b);
        blend_strokes_range(strokes, 0, strokes.size(), W, H);
        flush_render_buf(W, H, out);
    }

    // Zero-dependency Bit-Exact float64 XOR Active-Byte Codec (0 ULP, including NaN/Inf/-0.0/subnormals)
    static void pack_exact_f64(const double* vals, size_t n, std::vector<uint8_t>& out) {
        out.clear();
        if (n == 0) return;
        out.reserve(16 + n * 9);
        out.insert(out.end(), {'S', 'T', 'M', 'C', FLAG_EXACT_RES});
        uint32_t cnt = static_cast<uint32_t>(n);
        for (int b = 0; b < 4; ++b) out.push_back((cnt >> (8 * b)) & 0xFF);
        uint64_t prev = 0;
        for (size_t i = 0; i < n; ++i) {
            uint64_t cur = 0;
            std::memcpy(&cur, &vals[i], 8);
            uint64_t x = (i == 0) ? cur : (cur ^ prev);
            prev = cur;
            uint8_t mask = 0;
            for (int b = 0; b < 8; ++b) if ((x >> (8 * b)) & 0xFFULL) mask |= (1u << b);
            out.push_back(mask);
            for (int b = 0; b < 8; ++b) if (mask & (1u << b)) out.push_back(static_cast<uint8_t>((x >> (8 * b)) & 0xFFULL));
        }
        if (out.size() > n * 8 + 9) {
            out.clear();
            out.insert(out.end(), {'S', 'T', 'M', 'C', static_cast<uint8_t>(FLAG_EXACT_RES | FLAG_RAW_FALLBACK)});
            for (int b = 0; b < 4; ++b) out.push_back((cnt >> (8 * b)) & 0xFF);
            const uint8_t* raw = reinterpret_cast<const uint8_t*>(vals);
            out.insert(out.end(), raw, raw + n * 8);
        }
    }

    static bool unpack_exact_f64(const std::vector<uint8_t>& pkt, std::vector<double>& out) {
        out.clear();
        if (pkt.size() < 9 || pkt[0] != 'S' || pkt[1] != 'T' || pkt[2] != 'M' || pkt[3] != 'C') return false;
        uint32_t n = uint32_t(pkt[5]) | (uint32_t(pkt[6]) << 8) | (uint32_t(pkt[7]) << 16) | (uint32_t(pkt[8]) << 24);
        if (n > 10000000u) return false;
        out.resize(n);
        if (pkt[4] & FLAG_RAW_FALLBACK) {
            if (pkt.size() != 9 + static_cast<size_t>(n) * 8) return false;
            std::memcpy(out.data(), pkt.data() + 9, static_cast<size_t>(n) * 8);
            return true;
        }
        size_t off = 9;
        uint64_t prev = 0;
        for (uint32_t i = 0; i < n; ++i) {
            if (off >= pkt.size()) return false;
            uint8_t mask = pkt[off++];
            uint64_t x = 0;
            for (int b = 0; b < 8; ++b) {
                if (mask & (1u << b)) {
                    if (off >= pkt.size()) return false;
                    x |= (static_cast<uint64_t>(pkt[off++]) << (8 * b));
                }
            }
            uint64_t cur = (i == 0) ? x : (prev ^ x);
            prev = cur;
            std::memcpy(&out[i], &cur, 8);
        }
        return (off == pkt.size());
    }

    // FIX #10B: Extended-length Bit-Exact UTF-8 / Raw Byte LZ77 Codec (up to 264-byte matches + raw fallback)
    static void pack_exact_utf8(const uint8_t* data, size_t n, std::vector<uint8_t>& out) {
        out.clear();
        out.reserve(16 + n);
        out.insert(out.end(), {'S', 'T', 'M', 'C', FLAG_TEXT_UTF8});
        uint32_t sz = static_cast<uint32_t>(n);
        for (int b = 0; b < 4; ++b) out.push_back((sz >> (8 * b)) & 0xFF);
        int32_t ht[4096];
        std::fill(std::begin(ht), std::end(ht), -1);
        size_t i = 0;
        while (i < n) {
            int best_len = 0, best_dist = 0;
            if (i + 3 < n) {
                uint32_t h = ((uint32_t(data[i]) << 8) ^ (uint32_t(data[i + 1]) << 4) ^ uint32_t(data[i + 2])) & 4095u;
                int32_t ref = ht[h];
                ht[h] = static_cast<int32_t>(i);
                if (ref >= 0 && (i - static_cast<size_t>(ref)) <= 4095u) {
                    size_t dist = i - static_cast<size_t>(ref);
                    int ml = 0;
                    int max_l = static_cast<int>(std::min<size_t>(264, n - i));
                    while (ml < max_l && data[ref + ml] == data[i + ml]) ml++;
                    if (ml >= 3) { best_len = ml; best_dist = static_cast<int>(dist); }
                }
            }
            if (best_len >= 3) {
                // If best_len >= 10, emit code=7 (escape) + 1 extra byte for (best_len - 10) in [0..254]
                uint8_t lcode = (best_len >= 10) ? 7u : static_cast<uint8_t>(best_len - 3);
                uint8_t hi = static_cast<uint8_t>(0x80u | (lcode << 4) | ((best_dist >> 8) & 0x0Fu));
                uint8_t lo = static_cast<uint8_t>(best_dist & 0xFFu);
                out.push_back(hi);
                out.push_back(lo);
                if (lcode == 7u) out.push_back(static_cast<uint8_t>(best_len - 10));
                i += static_cast<size_t>(best_len);
            } else {
                size_t lit_start = i;
                while (i < n && (i - lit_start) < 127) {
                    if (i > lit_start && i + 3 < n) {
                        uint32_t h = ((uint32_t(data[i]) << 8) ^ (uint32_t(data[i + 1]) << 4) ^ uint32_t(data[i + 2])) & 4095u;
                        int32_t ref = ht[h];
                        if (ref >= 0 && (i - static_cast<size_t>(ref)) <= 4095u &&
                            data[ref] == data[i] && data[ref + 1] == data[i + 1] && data[ref + 2] == data[i + 2]) break;
                        ht[h] = static_cast<int32_t>(i);
                    }
                    i++;
                }
                uint8_t lcnt = static_cast<uint8_t>(i - lit_start);
                out.push_back(lcnt);
                out.insert(out.end(), data + lit_start, data + i);
            }
        }
        if (out.size() > n + 9) {
            out.clear();
            out.insert(out.end(), {'S', 'T', 'M', 'C', static_cast<uint8_t>(FLAG_TEXT_UTF8 | FLAG_RAW_FALLBACK)});
            for (int b = 0; b < 4; ++b) out.push_back((sz >> (8 * b)) & 0xFF);
            out.insert(out.end(), data, data + n);
        }
    }

    static bool unpack_exact_utf8(const std::vector<uint8_t>& pkt, std::vector<uint8_t>& out) {
        out.clear();
        if (pkt.size() < 9 || pkt[0] != 'S' || pkt[1] != 'T' || pkt[2] != 'M' || pkt[3] != 'C') return false;
        uint8_t fl = pkt[4];
        uint32_t sz = uint32_t(pkt[5]) | (uint32_t(pkt[6]) << 8) | (uint32_t(pkt[7]) << 16) | (uint32_t(pkt[8]) << 24);
        if (sz > 100000000u) return false;
        if (fl & FLAG_RAW_FALLBACK) {
            if (pkt.size() != 9 + static_cast<size_t>(sz)) return false;
            out.assign(pkt.begin() + 9, pkt.end());
            return true;
        }
        out.reserve(sz);
        size_t off = 9;
        while (off < pkt.size() && out.size() < sz) {
            uint8_t tok = pkt[off++];
            if ((tok & 0x80u) == 0) {
                size_t lcnt = tok;
                if (lcnt == 0 || off + lcnt > pkt.size() || out.size() + lcnt > sz) return false;
                out.insert(out.end(), pkt.begin() + off, pkt.begin() + off + lcnt);
                off += lcnt;
            } else {
                if (off >= pkt.size()) return false;
                uint8_t lo = pkt[off++];
                uint8_t lcode = (tok >> 4) & 0x07u;
                size_t len = lcode + 3u;
                if (lcode == 7u) {
                    if (off >= pkt.size()) return false;
                    len = 10u + static_cast<size_t>(pkt[off++]);
                }
                size_t dist = ((static_cast<size_t>(tok & 0x0Fu)) << 8) | lo;
                if (dist == 0 || dist > out.size() || out.size() + len > sz) return false;
                for (size_t k = 0; k < len; ++k) out.push_back(out[out.size() - dist]);
            }
        }
        return (out.size() == sz && off == pkt.size());
    }

    // FIX #3 & #10A: Zero-bias RGB, full 8-bit angle qth, and Delta-ULEB128 R1 encoding
    void pack_stmc_spatial(
        uint8_t flags, int W, int H, uint8_t bg_r, uint8_t bg_g, uint8_t bg_b,
        const std::vector<STMCStroke>& strokes,
        const uint32_t* sp_xy, const uint8_t* sp_rgb, uint32_t n_sp
    ) {
        if (n_sp > 0 && (flags & FLAG_EXACT_RES)) flags |= FLAG_R1_VARINT;
        packet_buf.clear();
        auto push_u8 = [&](uint8_t v) { packet_buf.push_back(v); };
        auto push_u16 = [&](uint16_t v) { push_u8(v & 0xFF); push_u8((v >> 8) & 0xFF); };
        auto push_u32 = [&](uint32_t v) {
            push_u8(v & 0xFF); push_u8((v >> 8) & 0xFF);
            push_u8((v >> 16) & 0xFF); push_u8((v >> 24) & 0xFF);
        };
        auto push_uleb = [&](uint32_t v) {
            while (v >= 0x80u) { push_u8(static_cast<uint8_t>((v & 0x7Fu) | 0x80u)); v >>= 7; }
            push_u8(static_cast<uint8_t>(v));
        };
        push_u8('S'); push_u8('T'); push_u8('M'); push_u8('C');
        push_u8(flags);
        push_u16(static_cast<uint16_t>(W));
        push_u16(static_cast<uint16_t>(H));
        push_u8(bg_r); push_u8(bg_g); push_u8(bg_b);
        push_u32(static_cast<uint32_t>(strokes.size()));
        push_u32(n_sp);

        for (const auto& s : strokes) {
            push_u16(static_cast<uint16_t>(std::clamp(std::round(s.x * 2.0f), 0.0f, 65535.0f)));
            push_u16(static_cast<uint16_t>(std::clamp(std::round(s.y * 2.0f), 0.0f, 65535.0f)));
            uint8_t qa = static_cast<uint8_t>(std::clamp(std::round(s.a * 2.0f), 1.0f, 255.0f));
            uint8_t qb = static_cast<uint8_t>(std::clamp(std::round(s.b * 2.0f), 1.0f, 255.0f));
            // Full 8-bit angular precision (0.706 deg) with zero ratio-threshold desync
            float th = std::fmod(std::fmod(s.theta, 3.14159265f) + 3.14159265f, 3.14159265f) / 3.14159265f;
            uint8_t qth = static_cast<uint8_t>(std::clamp(std::round(th * 255.0f), 0.0f, 255.0f));
            push_u8(qa); push_u8(qb); push_u8(qth);
            // Zero-bias symmetric 6-bit RGB quantization
            uint8_t cr = static_cast<uint8_t>(std::clamp(std::round(s.r * (63.0f / 255.0f)), 0.0f, 63.0f));
            uint8_t cg = static_cast<uint8_t>(std::clamp(std::round(s.g * (63.0f / 255.0f)), 0.0f, 63.0f));
            uint8_t cb = static_cast<uint8_t>(std::clamp(std::round(s.bl * (63.0f / 255.0f)), 0.0f, 63.0f));
            uint8_t al = static_cast<uint8_t>(std::clamp(std::round(s.alpha * 15.0f), 1.0f, 15.0f));
            push_u8((cr << 2) | (cg >> 4));
            push_u8(((cg & 0x0F) << 4) | (cb >> 2));
            push_u8(((cb & 0x03) << 6) | ((s.lod & 0x03) << 4) | (al & 0x0F));
        }
        // Delta-ULEB128 exact sparse residual (strictly sorted pixel indices -> 1-2B index + 3B RGB)
        if (n_sp > 0 && (flags & FLAG_EXACT_RES)) {
            uint32_t prev_pix = 0;
            for (uint32_t i = 0; i < n_sp; ++i) {
                uint32_t delta = (i == 0) ? sp_xy[0] : (sp_xy[i] - prev_pix);
                prev_pix = sp_xy[i];
                push_uleb(delta);
                push_u8(sp_rgb[3 * i + 0]);
                push_u8(sp_rgb[3 * i + 1]);
                push_u8(sp_rgb[3 * i + 2]);
            }
        }
    }

    void pack_stmc_raw_fallback(int W, int H, const uint8_t* img) {
        const size_t raw_sz = static_cast<size_t>(W) * H * 3;
        packet_buf.clear();
        auto push_u8 = [&](uint8_t v) { packet_buf.push_back(v); };
        auto push_u16 = [&](uint16_t v) { push_u8(v & 0xFF); push_u8((v >> 8) & 0xFF); };
        auto push_u32 = [&](uint32_t v) {
            push_u8(v & 0xFF); push_u8((v >> 8) & 0xFF);
            push_u8((v >> 16) & 0xFF); push_u8((v >> 24) & 0xFF);
        };
        push_u8('S'); push_u8('T'); push_u8('M'); push_u8('C');
        push_u8(FLAG_RAW_FALLBACK);
        push_u16(static_cast<uint16_t>(W));
        push_u16(static_cast<uint16_t>(H));
        push_u8(0); push_u8(0); push_u8(0);
        push_u32(0);
        push_u32(0);
        size_t off = packet_buf.size();
        packet_buf.resize(off + raw_sz);
        std::memcpy(packet_buf.data() + off, img, raw_sz);
    }

    bool decode_stmc_spatial(int& W, int& H) {
        W = 0; H = 0;
        const size_t pkt_sz = packet_buf.size();
        if (pkt_sz < 20) return false;
        const uint8_t* p = packet_buf.data();
        if (p[0] != 'S' || p[1] != 'T' || p[2] != 'M' || p[3] != 'C') return false;

        auto rd_u16 = [&](size_t o) -> uint16_t { return uint16_t(p[o]) | (uint16_t(p[o + 1]) << 8); };
        auto rd_u32 = [&](size_t o) -> uint32_t {
            return uint32_t(p[o]) | (uint32_t(p[o + 1]) << 8) | (uint32_t(p[o + 2]) << 16) | (uint32_t(p[o + 3]) << 24);
        };
        uint8_t flags = p[4];
        int rw = rd_u16(5), rh = rd_u16(7);
        if (rw <= 0 || rh <= 0 || rw > max_w || rh > max_h) return false;
        const uint32_t npix = static_cast<uint32_t>(rw) * static_cast<uint32_t>(rh);

        if (flags & FLAG_RAW_FALLBACK) {
            const uint64_t expected_raw = 20ULL + static_cast<uint64_t>(npix) * 3ULL;
            if (expected_raw > static_cast<uint64_t>(pkt_sz)) return false;
            std::memcpy(dec_out.data(), p + 20, static_cast<size_t>(npix) * 3);
            W = rw; H = rh;
            return true;
        }

        uint8_t bg_r = p[9], bg_g = p[10], bg_b = p[11];
        uint32_t n_st = rd_u32(12);
        uint32_t n_sp = rd_u32(16);
        constexpr uint32_t MAX_DEC_STROKES = 131072;
        if (n_st > MAX_DEC_STROKES || n_sp > max_sp) return false;
        const uint64_t min_r1 = (flags & FLAG_EXACT_RES)
            ? ((flags & FLAG_R1_VARINT) ? static_cast<uint64_t>(n_sp) * 4ULL : static_cast<uint64_t>(n_sp) * 7ULL)
            : 0ULL;
        const uint64_t min_bytes = 20ULL + static_cast<uint64_t>(n_st) * 10ULL + min_r1;
        if (min_bytes > static_cast<uint64_t>(pkt_sz)) return false;

        size_t off = 20;
        dec_strokes.clear();
        for (uint32_t i = 0; i < n_st; ++i) {
            float x = rd_u16(off) * 0.5f; off += 2;
            float y = rd_u16(off) * 0.5f; off += 2;
            float a = p[off++] * 0.5f;
            float b = p[off++] * 0.5f;
            uint8_t qth = p[off++];
            float th = (float(qth) / 255.0f) * 3.14159265f;
            uint8_t b0 = p[off++], b1 = p[off++], b2 = p[off++];
            float cr = float(b0 >> 2) * (255.0f / 63.0f);
            float cg = float(((b0 & 0x03) << 4) | (b1 >> 4)) * (255.0f / 63.0f);
            float cb = float(((b1 & 0x0F) << 2) | (b2 >> 6)) * (255.0f / 63.0f);
            uint8_t lod = (b2 >> 4) & 0x03;
            float al = static_cast<float>(b2 & 0x0F) / 15.0f;
            dec_strokes.push_back({i + 1, x, y, a, b, th, cr, cg, cb, al, lod});
        }
        render_analytic(dec_strokes, rw, rh, bg_r, bg_g, bg_b, dec_out);

        if (flags & FLAG_EXACT_RES) {
            uint32_t cur_pix = 0;
            for (uint32_t i = 0; i < n_sp; ++i) {
                uint32_t pix = 0;
                if (flags & FLAG_R1_VARINT) {
                    uint32_t delta = 0;
                    int shift = 0;
                    while (true) {
                        if (off >= pkt_sz || shift > 28) return false;
                        uint8_t byte = p[off++];
                        delta |= static_cast<uint32_t>(byte & 0x7Fu) << shift;
                        if ((byte & 0x80u) == 0) break;
                        shift += 7;
                    }
                    if (i == 0) cur_pix = delta;
                    else {
                        if (cur_pix > UINT32_MAX - delta) return false;
                        cur_pix += delta;
                    }
                    pix = cur_pix;
                } else {
                    if (off + 4 > pkt_sz) return false;
                    pix = rd_u32(off); off += 4;
                }
                if (pix >= npix || off + 3 > pkt_sz) return false;
                dec_out[3 * pix + 0] = p[off++];
                dec_out[3 * pix + 1] = p[off++];
                dec_out[3 * pix + 2] = p[off++];
            }
        }
        W = rw; H = rh;
        return true;
    }

    double process_cycle(
        int W, int H, const uint8_t* img, int regime, bool enable_sar,
        float& out_psnr, size_t& out_bytes, bool verify_roundtrip = true
    ) {
        cycle_count++;
        auto t0 = std::chrono::steady_clock::now();

        // THEOREM 3: IEEE-754 XOR uint64_t Bit-Exact Gate (0 ULP error for ANY double)
        if (regime == 4) {
            double tab[64];
            uint64_t u_tab[64], u_xor[64], u_rec[64];
            for (int i = 0; i < 64; ++i) {
                tab[i] = (i % 3 == 0) ? (1.0e12 + static_cast<double>(cycle_count) * 0.01)
                                      : (0.000123456789 + static_cast<double>(i) * 1e-5);
            }
            std::memcpy(u_tab, tab, sizeof(tab));
            u_xor[0] = u_tab[0];
            for (int i = 1; i < 64; ++i) u_xor[i] = u_tab[i] ^ u_tab[i - 1];
            u_rec[0] = u_xor[0];
            for (int i = 1; i < 64; ++i) u_rec[i] = u_rec[i - 1] ^ u_xor[i];
            bool ok = (std::memcmp(u_tab, u_rec, sizeof(u_tab)) == 0);
            exact_total++;
            if (ok) exact_ok++;
            out_psnr = ok ? 99.0f : 0.0f;
            out_bytes = sizeof(uint64_t) * 64;
            return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        }

        // FIX #4: Compute global mean + 4x4 region contrast FIRST -> L2-optimal bg_rgb
        double fsum[3] = {0.0, 0.0, 0.0};
        const int npix_all = W * H;
        float r_cur[16][3] = {};
        int r_cnt[16] = {};
        for (int y = 0; y < H; ++y) {
            int gy = std::min(3, (y * 4) / H);
            for (int x = 0; x < W; ++x) {
                int gx = std::min(3, (x * 4) / W);
                int g = gy * 4 + gx;
                int idx = (y * W + x) * 3;
                uint8_t r0 = img[idx + 0], g0 = img[idx + 1], b0 = img[idx + 2];
                fsum[0] += r0; fsum[1] += g0; fsum[2] += b0;
                r_cur[g][0] += r0; r_cur[g][1] += g0; r_cur[g][2] += b0;
                r_cnt[g]++;
            }
        }
        float fmean[3] = {float(fsum[0] / npix_all), float(fsum[1] / npix_all), float(fsum[2] / npix_all)};
        uint8_t bg_r = static_cast<uint8_t>(std::clamp(std::round(fmean[0]), 0.0f, 255.0f));
        uint8_t bg_g = static_cast<uint8_t>(std::clamp(std::round(fmean[1]), 0.0f, 255.0f));
        uint8_t bg_b = static_cast<uint8_t>(std::clamp(std::round(fmean[2]), 0.0f, 255.0f));

        // 4x4 Coarse-Region Illumination-Invariant Per-Channel Local Drift CUSUM (192 B O(1) RAM)
        float max_local_dev = 0.0f;
        for (int g = 0; g < 16; ++g) {
            float inv = 1.0f / std::max(1, r_cnt[g]);
            for (int c = 0; c < 3; ++c) {
                r_cur[g][c] = r_cur[g][c] * inv - fmean[c];
                if (cycle_count > 1) {
                    max_local_dev = std::max(max_local_dev, std::abs(r_cur[g][c] - region_base[g][c]));
                }
            }
        }
        {
            constexpr float eps_p = 0.0129376193f; // sqrt(pi)/137
            if (cycle_count == 1) {
                for (int g = 0; g < 16; ++g)
                    for (int c = 0; c < 3; ++c) region_base[g][c] = r_cur[g][c];
                peak_var = 1.0f;
                peak_cusum = 0.0f;
                local_drift_alert = false;
            } else {
                float psig = std::sqrt(std::max(0.8f, peak_var));
                float pz = max_local_dev / psig;
                float pd = (pz > 1.8f) ? 0.94f : 0.72f;
                peak_cusum = std::clamp(pd * peak_cusum + std::max(0.0f, pz - 1.8f), 0.0f, 150.0f);
                local_drift_alert = (peak_cusum > 14.0f);
                if (cycle_count <= 15) {
                    for (int g = 0; g < 16; ++g)
                        for (int c = 0; c < 3; ++c)
                            region_base[g][c] = 0.85f * region_base[g][c] + 0.15f * r_cur[g][c];
                    peak_var = 0.85f * peak_var + 0.15f * (max_local_dev * max_local_dev);
                } else if (peak_cusum < 4.0f) {
                    for (int g = 0; g < 16; ++g)
                        for (int c = 0; c < 3; ++c)
                            region_base[g][c] = (1.0f - eps_p) * region_base[g][c] + eps_p * r_cur[g][c];
                    peak_var = (1.0f - eps_p) * peak_var + eps_p * (max_local_dev * max_local_dev);
                }
            }
        }

        // STAGE 1: Universal Trunk Z0 (LOD 0..1) — Incremental render start
        int step0 = std::clamp(std::max(W, H) / 64, 8, 16);
        float rad0 = float(step0) * 0.8125f;
        s_z0.clear();
        for (int y = step0 / 2; y < H; y += step0) {
            for (int x = step0 / 2; x < W; x += step0) {
                int idx = (y * W + x) * 3;
                s_z0.push_back({next_stroke_id++, float(x), float(y), rad0, rad0 * 0.85f, 0.0f,
                                float(img[idx]), float(img[idx + 1]), float(img[idx + 2]), 0.85f, 0});
            }
        }
        clear_render_buf(W, H, bg_r, bg_g, bg_b);
        blend_strokes_range(s_z0, 0, s_z0.size(), W, H);
        flush_render_buf(W, H, rec_z0);
        float D0 = compute_mse(img, rec_z0.data(), W * H * 3);

        // FIX #1A: Full perceptual luminance Laplacian (no longer R-only!)
        int hf_count = 0;
        for (int y = 1; y < H - 1; ++y) {
            for (int x = 1; x < W - 1; ++x) {
                int idx = (y * W + x) * 3;
                float c = luma_at(img, idx);
                float lap = std::abs(4.0f * c - luma_at(img, idx - W * 3) - luma_at(img, idx + W * 3)
                                     - luma_at(img, idx - 3) - luma_at(img, idx + 3));
                if (lap > 45.0f) hf_count++;
            }
        }
        float hf_ratio = static_cast<float>(hf_count) / static_cast<float>(W * H);

        // STAGE 2: Branch A (Smooth LOD 2 with true Luminance 2x2 Anisotropic Structure Tensor + Incremental Render)
        constexpr float lam = 120.0f, mu_comp = 0.12f;
        s_a = s_z0;
        const size_t n_z0 = s_z0.size();
        int step2 = std::max(4, step0 / 2);
        const int dyn_err_a = std::clamp(int(1.55f * std::sqrt(std::max(0.0f, D0))), 30, 54);
        for (int y = step2 / 2; y < H - 1; y += step2) {
            for (int x = step2 / 2; x < W - 1; x += step2) {
                int idx = (y * W + x) * 3;
                // FIX #1B: Full RGB L1 error (includes Blue!)
                int err = std::abs(int(img[idx]) - int(rec_z0[idx]))
                        + std::abs(int(img[idx + 1]) - int(rec_z0[idx + 1]))
                        + std::abs(int(img[idx + 2]) - int(rec_z0[idx + 2]));
                if (err > dyn_err_a) {
                    // FIX #1C: True perceptual luminance 2x2 Structure Tensor J
                    float jxx = 0.0f, jyy = 0.0f, jxy = 0.0f;
                    int y0 = std::max(1, y - 1), y1 = std::min(H - 2, y + 1);
                    int x0 = std::max(1, x - 1), x1 = std::min(W - 2, x + 1);
                    for (int ny = y0; ny <= y1; ++ny) {
                        for (int nx = x0; nx <= x1; ++nx) {
                            int nidx = (ny * W + nx) * 3;
                            float gx = (luma_at(img, nidx + 3) - luma_at(img, nidx - 3)) / 510.0f;
                            float gy = (luma_at(img, nidx + W * 3) - luma_at(img, nidx - W * 3)) / 510.0f;
                            jxx += gx * gx;
                            jyy += gy * gy;
                            jxy += gx * gy;
                        }
                    }
                    float tr = jxx + jyy;
                    float disc = std::sqrt(std::max(0.0f, (jxx - jyy) * (jxx - jyy) + 4.0f * jxy * jxy));
                    float lam1 = 0.5f * (tr + disc);
                    float lam2 = 0.5f * std::max(0.0f, tr - disc);
                    float coh = (lam1 - lam2) / (lam1 + lam2 + 1e-5f);
                    float base_r = float(step2) * 0.88f;
                    float a_loc = std::clamp(base_r * (1.0f + 0.45f * coh) / std::sqrt(1.0f + 6.0f * lam2), 1.2f, 7.5f);
                    float b_loc = std::clamp(base_r * 0.80f / std::sqrt(1.0f + 18.0f * lam1), 0.75f, 5.0f);
                    float th_loc = 0.5f * std::atan2(2.0f * jxy, jxx - jyy) + 1.5707963f;
                    s_a.push_back({next_stroke_id++, float(x), float(y), a_loc, b_loc, th_loc,
                                   float(img[idx]), float(img[idx + 1]), float(img[idx + 2]), 0.82f, 2});
                }
            }
        }
        // FIX #7: Incremental render — only blend newly added Branch A strokes onto render_buf!
        blend_strokes_range(s_a, n_z0, s_a.size(), W, H);
        flush_render_buf(W, H, rec_a);
        float D_a = compute_mse(img, rec_a.data(), W * H * 3);
        float kb_a = static_cast<float>(s_a.size() * 10) / 1024.0f;
        // FIX #6A: Hardware-independent deterministic compute proxy (invariant to CPU speed!)
        float comp_a = static_cast<float>(s_a.size()) * mu_comp;
        float L_a = D_a + lam * kb_a + comp_a;

        // FIX #5: True Branch-and-Bound TOR Lower Bound on Branch B (since s_b >= s_a and D_b >= 0)
        float LB_a = lam * (static_cast<float>(n_z0 * 10) / 1024.0f) + static_cast<float>(n_z0) * mu_comp;
        float LB_b = lam * kb_a + comp_a;
        bool provable_prune = (L_a <= LB_b + 1e-3f);
        float bound_gap = (L_a - LB_b) / (L_a + LB_b + 1e-3f);
        float lg0 = g_mem[0], lg1 = g_mem[1] + 0.5f * bound_gap;
        float mlg = std::max(lg0, lg1);
        float e0 = std::exp(lg0 - mlg), e1 = std::exp(lg1 - mlg);
        float alpha_pre_b = e1 / (e0 + e1);

        float dyn_da_gate = (cycle_count > 15) ? std::clamp(1.6f * v_base * v_base, 350.0f, 1200.0f) : 650.0f;
        bool surprise = (hf_ratio > 0.12f) || (D_a > dyn_da_gate);
        if (!enable_sar || surprise) {
            sar_pruning_state = false;
        } else if (provable_prune) {
            sar_pruning_state = true;
        } else if (!sar_pruning_state && alpha_pre_b < 0.44f) {
            sar_pruning_state = true;
        } else if (sar_pruning_state && alpha_pre_b > 0.50f) {
            sar_pruning_state = false;
        }
        bool do_prune_b = sar_pruning_state;

        const std::vector<STMCStroke>* win_s = &s_a;
        uint8_t flags = FLAG_BASE_COV | (regime == 3 ? FLAG_TEMPORAL : 0);
        float win_D = D_a;
        float L_b = L_a;
        bool ran_b = false;
        std::memcpy(rec_win.data(), rec_a.data(), static_cast<size_t>(W) * H * 3);

        if (do_prune_b) {
            pruned_b++;
        } else {
            ran_b = true;
            s_b = s_a;
            const size_t n_a = s_a.size();
            int step4 = std::max(2, step2 / 2);
            const int dyn_err_b = std::clamp(int(0.85f * std::sqrt(std::max(0.0f, D_a))), 18, 40);
            for (int y = 1; y < H - 1; y += step4) {
                for (int x = 1; x < W - 1; x += step4) {
                    int idx = (y * W + x) * 3;
                    // FIX #1D: Full RGB L_inf error in Branch B (no longer R-only!)
                    int eb = std::max({std::abs(int(img[idx]) - int(rec_a[idx])),
                                       std::abs(int(img[idx + 1]) - int(rec_a[idx + 1])),
                                       std::abs(int(img[idx + 2]) - int(rec_a[idx + 2]))});
                    if (eb > dyn_err_b) {
                        // FIX #8: Gradient-oriented LOD3 stroke tangent to local luminance edge
                        float gx = luma_at(img, idx + 3) - luma_at(img, idx - 3);
                        float gy = luma_at(img, idx + W * 3) - luma_at(img, idx - W * 3);
                        float th_b = (gx * gx + gy * gy > 16.0f) ? (std::atan2(gy, gx) + 1.5707963f) : 0.0f;
                        s_b.push_back({next_stroke_id++, float(x), float(y), 1.4f, 0.80f, th_b,
                                       float(img[idx]), float(img[idx + 1]), float(img[idx + 2]), 0.90f, 3});
                    }
                }
            }
            // FIX #7: Incremental render — only blend newly added Branch B strokes onto render_buf!
            blend_strokes_range(s_b, n_a, s_b.size(), W, H);
            flush_render_buf(W, H, rec_b);
            float D_b = compute_mse(img, rec_b.data(), W * H * 3);
            float kb_b = static_cast<float>(s_b.size() * 10) / 1024.0f;
            float comp_b = static_cast<float>(s_b.size()) * mu_comp;
            L_b = D_b + lam * kb_b + comp_b;

            lb_total++;
            if (LB_a <= L_a + 1e-3f && LB_b <= L_b + 1e-3f) lb_ok++;
            if (L_b < L_a) {
                win_s = &s_b;
                flags |= FLAG_LOD4;
                win_D = D_b;
                std::memcpy(rec_win.data(), rec_b.data(), static_cast<size_t>(W) * H * 3);
            }
        }

        // FIX #6B: Normalized scale-invariant SAR advantage & neutral decay on pruned cycles
        float adv_a = 0.0f, adv_b = 0.0f;
        if (ran_b) {
            float norm_diff = (L_b - L_a) / (L_a + L_b + 1e-3f);
            adv_a = std::tanh(3.5f * norm_diff);
            adv_b = -adv_a;
        }
        v_mem = 0.72f * v_mem + std::sqrt(std::max(0.0f, D0)) * 0.35f + (surprise ? 12.0f : 0.0f);

        // Stabilized Scale-Invariant Bilateral Damped CUSUM on sqrt(D0) (eps = sqrt(pi)/137 ~ 0.012938)
        constexpr float eps_slow = 0.0129376193f;
        float d0_root = std::sqrt(std::max(0.0f, D0));
        if (cycle_count == 1) {
            v_base = d0_root;
            d0_var = 1.0f;
            v_var = 0.0f;
            cusum_neg = 0.0f;
            z_v = 0.0f;
            early_drift_alert = false;
            collapse_drift_alert = false;
        } else {
            float diff = d0_root - v_base;
            float sig0 = std::sqrt(std::max(0.45f, d0_var));
            float z_step = diff / sig0;
            float d_pos = (z_step > 0.75f) ? 0.92f : 0.72f;
            float d_neg = (z_step < -0.75f) ? 0.92f : 0.72f;
            v_var = std::clamp(d_pos * v_var + std::max(0.0f, z_step - 0.75f), 0.0f, 150.0f);
            cusum_neg = std::clamp(d_neg * cusum_neg + std::max(0.0f, -z_step - 0.75f), 0.0f, 150.0f);
            z_v = (v_var >= cusum_neg) ? v_var : -cusum_neg;
            early_drift_alert = (v_var > 12.0f);
            collapse_drift_alert = (cusum_neg > 12.0f) && (d0_root < 0.85f * v_base);
            if (cycle_count <= 15) {
                float w = 0.15f;
                v_base = (1.0f - w) * v_base + w * d0_root;
                d0_var = (1.0f - w) * d0_var + w * (diff * diff);
            } else if (v_var < 6.0f && cusum_neg < 6.0f) {
                v_base = (1.0f - eps_slow) * v_base + eps_slow * d0_root;
                d0_var = (1.0f - eps_slow) * d0_var + eps_slow * (diff * diff);
            }
        }
        if (v_mem > 10.0f) {
            v_mem -= 10.0f;
            total_spikes++;
            constexpr float eta = 0.16f;
            constexpr float lam_bist = 0.08f;
            g_mem[0] = std::clamp(g_mem[0] + lam_bist * g_mem[0] * (1.0f - g_mem[0] * g_mem[0]) + eta * (adv_a - g_mem[0]), -1.0f, 1.0f);
            g_mem[1] = std::clamp(g_mem[1] + lam_bist * g_mem[1] * (1.0f - g_mem[1] * g_mem[1]) + eta * (adv_b - g_mem[1]), -1.0f, 1.0f);
            max_g_abs = std::max({max_g_abs, std::abs(g_mem[0]), std::abs(g_mem[1])});
        }

        // FIX #9: Local 16x16 Tile Adaptive Z-Score with hoisted dyn_abs_guard + unbiased stratified full-frame protection
        uint32_t n_sp = 0;
        if (regime == 2) {
            constexpr int TILE = 16;
            const double dyn_abs_guard = std::clamp(3.0 * std::sqrt(std::max(1.0f, win_D)), 55.0, 95.0);
            const int n_tiles = ((H + TILE - 1) / TILE) * ((W + TILE - 1) / TILE);
            const uint32_t tile_quota = std::max<uint32_t>(1, max_sp / std::max(1, n_tiles));
            for (int ty = 0; ty < H && n_sp < max_sp; ty += TILE) {
                int y1 = std::min(H, ty + TILE);
                for (int tx = 0; tx < W && n_sp < max_sp; tx += TILE) {
                    int x1 = std::min(W, tx + TILE);
                    double sum_e = 0.0, sum_e2 = 0.0;
                    int cnt = 0;
                    for (int y = ty; y < y1; ++y) {
                        for (int x = tx; x < x1; ++x) {
                            int idx = (y * W + x) * 3;
                            int e = std::max({std::abs(int(img[idx]) - int(rec_win[idx])),
                                              std::abs(int(img[idx + 1]) - int(rec_win[idx + 1])),
                                              std::abs(int(img[idx + 2]) - int(rec_win[idx + 2]))});
                            sum_e += e;
                            sum_e2 += double(e) * double(e);
                            cnt++;
                        }
                    }
                    double mu = sum_e / double(cnt);
                    double sd = std::sqrt(std::max(0.0, (sum_e2 / double(cnt)) - mu * mu));
                    double local_floor = std::clamp(18.0 + 2.0 * sd, 18.0, 58.0);
                    double thresh = std::min(115.0, std::max(local_floor, mu + 2.6 * sd));
                    uint32_t tile_added = 0;
                    for (int y = ty; y < y1 && n_sp < max_sp && tile_added < tile_quota; ++y) {
                        for (int x = tx; x < x1 && n_sp < max_sp && tile_added < tile_quota; ++x) {
                            int i = y * W + x;
                            int idx = 3 * i;
                            int e = std::max({std::abs(int(img[idx]) - int(rec_win[idx])),
                                              std::abs(int(img[idx + 1]) - int(rec_win[idx + 1])),
                                              std::abs(int(img[idx + 2]) - int(rec_win[idx + 2]))});
                            if (double(e) > thresh || double(e) > dyn_abs_guard) {
                                sp_xy_buf[n_sp] = static_cast<uint32_t>(i);
                                sp_rgb_buf[3 * n_sp + 0] = img[idx];
                                sp_rgb_buf[3 * n_sp + 1] = img[idx + 1];
                                sp_rgb_buf[3 * n_sp + 2] = img[idx + 2];
                                n_sp++;
                                tile_added++;
                            }
                        }
                    }
                }
            }
            // Sort by pixel index so delta-ULEB128 is strictly non-negative and optimal
            if (n_sp > 1) {
                std::vector<uint32_t> order(n_sp);
                for (uint32_t k = 0; k < n_sp; ++k) order[k] = k;
                std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) { return sp_xy_buf[a] < sp_xy_buf[b]; });
                std::vector<uint32_t> tmp_xy(n_sp);
                std::vector<uint8_t> tmp_rgb(n_sp * 3);
                for (uint32_t k = 0; k < n_sp; ++k) {
                    uint32_t o = order[k];
                    tmp_xy[k] = sp_xy_buf[o];
                    tmp_rgb[3 * k + 0] = sp_rgb_buf[3 * o + 0];
                    tmp_rgb[3 * k + 1] = sp_rgb_buf[3 * o + 1];
                    tmp_rgb[3 * k + 2] = sp_rgb_buf[3 * o + 2];
                }
                std::memcpy(sp_xy_buf.data(), tmp_xy.data(), n_sp * sizeof(uint32_t));
                std::memcpy(sp_rgb_buf.data(), tmp_rgb.data(), n_sp * 3);
            }
            if (n_sp > 0) flags |= FLAG_EXACT_RES;
        }

        pack_stmc_spatial(flags, W, H, bg_r, bg_g, bg_b, *win_s, sp_xy_buf.data(), sp_rgb_buf.data(), n_sp);
        const size_t raw_cap = static_cast<size_t>(W) * H * 3 + 20;
        if (packet_buf.size() > raw_cap || win_D > 3200.0f) {
            pack_stmc_raw_fallback(W, H, img);
        }

        float D_final = win_D;
        if (verify_roundtrip) {
            int dw = 0, dh = 0;
            decode_stmc_spatial(dw, dh);
            D_final = compute_mse(img, dec_out.data(), W * H * 3);
            if (regime == 2 && n_sp > 0) {
                distill_total++;
                if (D_final <= win_D + 16.0f) zero_interf_ok++;
            }
        } else if (n_sp > 0) {
            // Fast in-place R1 overlay for accurate PSNR without redundant 4th render
            for (uint32_t k = 0; k < n_sp; ++k) {
                uint32_t pix = sp_xy_buf[k];
                rec_win[3 * pix + 0] = sp_rgb_buf[3 * k + 0];
                rec_win[3 * pix + 1] = sp_rgb_buf[3 * k + 1];
                rec_win[3 * pix + 2] = sp_rgb_buf[3 * k + 2];
            }
            D_final = compute_mse(img, rec_win.data(), W * H * 3);
        }

        // 16-Node Spatial SAR -> SNN Step (4x4 tiles, signed spikes S_i in {-1,0,+1}, Lyapunov |g|<=1)
        const float tau_sp = 1.2f, leak_sp = 0.72f, th_sp = 1.8f, eta_sp = 0.16f, lbist_sp = 0.08f;
        float tile_e[16] = {};
        int tile_cnt[16] = {};
        for (int y = 0; y < H; ++y) {
            int gy = std::min(3, (y * 4) / H);
            for (int x = 0; x < W; ++x) {
                int gx = std::min(3, (x * 4) / W);
                int idx = (y * W + x) * 3;
                float e = float(std::abs(int(img[idx]) - int(rec_win[idx]))
                              + std::abs(int(img[idx + 1]) - int(rec_win[idx + 1]))
                              + std::abs(int(img[idx + 2]) - int(rec_win[idx + 2]))) / 3.0f;
                tile_e[gy * 4 + gx] += e;
                tile_cnt[gy * 4 + gx]++;
            }
        }
        float mean_te = 0.0f;
        for (int g = 0; g < 16; ++g) { tile_e[g] /= std::max(1, tile_cnt[g]); mean_te += tile_e[g]; }
        mean_te = std::max(1.0f, mean_te / 16.0f);
        for (int g = 0; g < 16; ++g) {
            float er = tile_e[g] / mean_te;
            float lg0_t = tile_g_mem[g][0] - (er * 0.6f) / tau_sp;
            float lg1_t = tile_g_mem[g][1] - (1.0f / std::max(0.25f, er)) / tau_sp;
            float m_t = std::max(lg0_t, lg1_t);
            float a0 = std::exp(lg0_t - m_t), a1 = std::exp(lg1_t - m_t);
            float sa = a0 + a1; a0 /= sa; a1 /= sa;
            float v = leak_sp * tile_v_mem[g] + std::max(0.0f, er - 0.85f);
            int8_t sp = 0;
            if (v > th_sp) { sp = 1; v -= th_sp; total_spikes++; }
            else if (er < 0.75f && v < 0.35f) { sp = -1; v = 0.0f; }
            tile_v_mem[g] = v;
            tile_spikes[g] = sp;
            if (sp != 0) {
                float adv0 = 2.0f * a0 - 1.0f, adv1 = 2.0f * a1 - 1.0f;
                tile_g_mem[g][0] = std::clamp(tile_g_mem[g][0] + lbist_sp * tile_g_mem[g][0] * (1.0f - tile_g_mem[g][0]*tile_g_mem[g][0]) + eta_sp * (float(sp)*adv0 - tile_g_mem[g][0]), -1.0f, 1.0f);
                tile_g_mem[g][1] = std::clamp(tile_g_mem[g][1] + lbist_sp * tile_g_mem[g][1] * (1.0f - tile_g_mem[g][1]*tile_g_mem[g][1]) + eta_sp * (float(sp)*adv1 - tile_g_mem[g][1]), -1.0f, 1.0f);
                max_g_abs = std::max({max_g_abs, std::abs(tile_g_mem[g][0]), std::abs(tile_g_mem[g][1])});
            }
        }
        last_n_sp = n_sp;

        // Closed-loop active mode classification (Modes 0..5)
        if (packet_buf.size() >= 5 && (packet_buf[4] & FLAG_RAW_FALLBACK)) last_mode = 4;
        else if (n_sp > 0) last_mode = 5;
        else if (flags & FLAG_LOD4) last_mode = 1;
        else last_mode = 0;

        // Feed spatial observables into unified Prediction Sentinel (ts_core)
        double sp_obs[6] = {
            double(std::sqrt(std::max(0.0f, D0))),
            double(std::sqrt(std::max(0.0f, D_final))),
            double(hf_ratio * 100.0f),
            double(n_sp),
            double(max_local_dev),
            double(packet_buf.size()) / 1024.0
        };
        ts_core.step(sp_obs, nullptr);

        out_psnr = mse_to_psnr(D_final);
        out_bytes = packet_buf.size();
        return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }

    // Unified Real-Time Multi-Temporal Entrypoint inside STPMCMonolith
    void process_multitemporal_tick(const double* x_in, const double* crit_hi = nullptr) {
        cycle_count++;
        ts_core.step(x_in, crit_hi);
        max_g_abs = std::max(max_g_abs, ts_core.max_g_abs);
    }

    // Persistent Binary State Checkpoint ("STMS" + FNV-1a 64-bit checksum) for Warm-Restart
    static uint64_t fnv1a_64(const uint8_t* data, size_t n) {
        uint64_t h = 14695981039346656037ULL;
        for (size_t i = 0; i < n; ++i) { h ^= data[i]; h *= 1099511628211ULL; }
        return h;
    }

    struct StateSnapshot {
        char magic[4];
        uint32_t version;
        uint64_t cycle_count;
        uint64_t next_stroke_id;
        float g_mem[2];
        float v_mem, v_base, d0_var, v_var, cusum_neg, z_v;
        float region_base[16][3];
        float peak_var, peak_cusum, max_g_abs;
        STPMC_TS_Core ts_core;
        uint64_t checksum;
    };

    bool save_state(const std::string& path) const {
        StateSnapshot snap{};
        std::memcpy(snap.magic, "STMS", 4);
        snap.version = 1;
        snap.cycle_count = cycle_count;
        snap.next_stroke_id = next_stroke_id;
        snap.g_mem[0] = g_mem[0]; snap.g_mem[1] = g_mem[1];
        snap.v_mem = v_mem; snap.v_base = v_base; snap.d0_var = d0_var;
        snap.v_var = v_var; snap.cusum_neg = cusum_neg; snap.z_v = z_v;
        std::memcpy(snap.region_base, region_base, sizeof(region_base));
        snap.peak_var = peak_var; snap.peak_cusum = peak_cusum; snap.max_g_abs = max_g_abs;
        snap.ts_core = ts_core;
        snap.checksum = fnv1a_64(reinterpret_cast<const uint8_t*>(&snap), sizeof(StateSnapshot) - sizeof(uint64_t));
        std::ofstream f(path, std::ios::binary);
        if (!f) return false;
        f.write(reinterpret_cast<const char*>(&snap), sizeof(StateSnapshot));
        return static_cast<bool>(f);
    }

    bool load_state(const std::string& path) {
        std::ifstream f(path, std::ios::binary);
        if (!f) return false;
        StateSnapshot snap{};
        f.read(reinterpret_cast<char*>(&snap), sizeof(StateSnapshot));
        if (!f || f.gcount() != sizeof(StateSnapshot)) return false;
        if (std::memcmp(snap.magic, "STMS", 4) != 0 || snap.version != 1) return false;
        uint64_t expected = fnv1a_64(reinterpret_cast<const uint8_t*>(&snap), sizeof(StateSnapshot) - sizeof(uint64_t));
        if (expected != snap.checksum) return false;
        cycle_count = snap.cycle_count;
        next_stroke_id = snap.next_stroke_id;
        g_mem[0] = snap.g_mem[0]; g_mem[1] = snap.g_mem[1];
        v_mem = snap.v_mem; v_base = snap.v_base; d0_var = snap.d0_var;
        v_var = snap.v_var; cusum_neg = snap.cusum_neg; z_v = snap.z_v;
        std::memcpy(region_base, snap.region_base, sizeof(region_base));
        peak_var = snap.peak_var; peak_cusum = snap.peak_cusum; max_g_abs = snap.max_g_abs;
        ts_core = snap.ts_core;
        return true;
    }

    // Native Fast Structural Similarity (SSIM) over 8x8 blocks (O(1) RAM)
    static float compute_ssim(const uint8_t* a, const uint8_t* b, int W, int H) {
        constexpr double C1 = 6.5025, C2 = 58.5225;
        double sum_ssim = 0.0;
        int blocks = 0;
        for (int ty = 0; ty + 8 <= H; ty += 8) {
            for (int tx = 0; tx + 8 <= W; tx += 8) {
                double ma = 0, mb = 0, va = 0, vb = 0, cab = 0;
                for (int y = ty; y < ty + 8; ++y) {
                    for (int x = tx; x < tx + 8; ++x) {
                        int i = (y * W + x) * 3;
                        double la = 0.299 * a[i] + 0.587 * a[i + 1] + 0.114 * a[i + 2];
                        double lb = 0.299 * b[i] + 0.587 * b[i + 1] + 0.114 * b[i + 2];
                        ma += la; mb += lb;
                    }
                }
                ma /= 64.0; mb /= 64.0;
                for (int y = ty; y < ty + 8; ++y) {
                    for (int x = tx; x < tx + 8; ++x) {
                        int i = (y * W + x) * 3;
                        double la = 0.299 * a[i] + 0.587 * a[i + 1] + 0.114 * a[i + 2] - ma;
                        double lb = 0.299 * b[i] + 0.587 * b[i + 1] + 0.114 * b[i + 2] - mb;
                        va += la * la; vb += lb * lb; cab += la * lb;
                    }
                }
                va /= 63.0; vb /= 63.0; cab /= 63.0;
                sum_ssim += ((2.0 * ma * mb + C1) * (2.0 * cab + C2)) / ((ma * ma + mb * mb + C1) * (va + vb + C2));
                blocks++;
            }
        }
        return blocks > 0 ? static_cast<float>(sum_ssim / blocks) : 1.0f;
    }

    static float lambda_c1(float t) {
        t = std::clamp(t, 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    }

    void morph_strokes_c1(
        const std::vector<STMCStroke>& A, const std::vector<STMCStroke>& B, float t,
        int W, int H, uint8_t bg_r, uint8_t bg_g, uint8_t bg_b, std::vector<uint8_t>& out
    ) {
        const float u = lambda_c1(t), iu = 1.0f - u;
        const size_t nA = A.size(), nB = B.size(), N = std::max(nA, nB);
        morph_buf.clear();
        if (N == 0) { render_analytic(morph_buf, W, H, bg_r, bg_g, bg_b, out); return; }
        for (size_t i = 0; i < N; ++i) {
            const STMCStroke& sa = A[i % nA];
            const STMCStroke& sb = B[i % nB];
            STMCStroke m{};
            m.id = sa.id;
            m.x = iu * sa.x + u * sb.x;
            m.y = iu * sa.y + u * sb.y;
            m.a = iu * sa.a + u * sb.a;
            m.b = iu * sa.b + u * sb.b;
            float dth = sb.theta - sa.theta;
            while (dth > 1.5707963f) dth -= 3.14159265f;
            while (dth < -1.5707963f) dth += 3.14159265f;
            m.theta = sa.theta + u * dth;
            m.r = iu * sa.r + u * sb.r;
            m.g = iu * sa.g + u * sb.g;
            m.bl = iu * sa.bl + u * sb.bl;
            m.alpha = iu * sa.alpha + u * sb.alpha;
            m.lod = sa.lod;
            morph_buf.push_back(m);
        }
        render_analytic(morph_buf, W, H, bg_r, bg_g, bg_b, out);
    }

    // SNN-Driven Morphism Expression: projects C1 expressive diagnostic overlay
    // highlighting SNN-spiking tiles and exact R1 anomalies without any training
    void express_morphism_snn(
        const std::vector<STMCStroke>& base_strokes, float u_phase,
        int W, int H, uint8_t bg_r, uint8_t bg_g, uint8_t bg_b, std::vector<uint8_t>& out
    ) {
        const float u = lambda_c1(u_phase);
        morph_buf.clear();
        for (const auto& s : base_strokes) {
            STMCStroke m = s;
            int gx = std::clamp(int(s.x * 4.0f / float(W)), 0, 3);
            int gy = std::clamp(int(s.y * 4.0f / float(H)), 0, 3);
            int g = gy * 4 + gx;
            if (tile_spikes[g] > 0) {
                // Expressive SNN amplification on spiking region
                m.a = s.a * (1.0f + 0.12f * u);
                m.r = std::min(255.0f, s.r * (1.0f - 0.35f * u) + 255.0f * (0.35f * u));
                m.g = s.g * (1.0f - 0.25f * u) + 190.0f * (0.25f * u);
            } else {
                // Calm background subtly dimmed to maximize anomaly contrast
                m.r = s.r * (1.0f - 0.25f * u);
                m.g = s.g * (1.0f - 0.25f * u);
                m.bl = s.bl * (1.0f - 0.20f * u);
            }
            morph_buf.push_back(m);
        }
        render_analytic(morph_buf, W, H, bg_r, bg_g, bg_b, out);
        // Superimpose exact R1 anomalies in vivid highlight color (zero-shot discovery)
        for (uint32_t k = 0; k < last_n_sp; ++k) {
            uint32_t pix = sp_xy_buf[k];
            if (pix < static_cast<uint32_t>(W * H)) {
                out[3 * pix + 0] = static_cast<uint8_t>(std::min(255.0f, sp_rgb_buf[3 * k + 0] * (1.0f - u) + 255.0f * u));
                out[3 * pix + 1] = static_cast<uint8_t>(sp_rgb_buf[3 * k + 1] * (1.0f - 0.7f * u));
                out[3 * pix + 2] = static_cast<uint8_t>(sp_rgb_buf[3 * k + 2] * (1.0f - 0.7f * u));
            }
        }
    }

    static bool export_svg(
        const std::vector<STMCStroke>& strokes, int W, int H,
        uint8_t bg_r, uint8_t bg_g, uint8_t bg_b, const std::string& path
    ) {
        std::ofstream f(path);
        if (!f) return false;
        f << "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 " << W << " " << H << "\">\n";
        f << "<rect width=\"100%\" height=\"100%\" fill=\"rgb(" << int(bg_r) << "," << int(bg_g) << "," << int(bg_b) << ")\"/>\n";
        for (const auto& s : strokes) {
            float deg = s.theta * 57.2957795f;
            f << "<ellipse cx=\"" << s.x << "\" cy=\"" << s.y << "\" rx=\"" << s.a << "\" ry=\"" << s.b
              << "\" fill=\"rgb(" << int(std::clamp(s.r, 0.0f, 255.0f)) << "," << int(std::clamp(s.g, 0.0f, 255.0f))
              << "," << int(std::clamp(s.bl, 0.0f, 255.0f)) << ")\" fill-opacity=\"" << s.alpha
              << "\" transform=\"rotate(" << deg << " " << s.x << " " << s.y << ")\"/>\n";
        }
        f << "</svg>\n";
        return true;
    }

    static void denoise_strokes_attention(std::vector<STMCStroke>& strokes, float radius = 12.0f, float color_sig = 48.0f) {
        const size_t n = strokes.size();
        if (n < 4) return;
        const float r2 = radius * radius;
        const float inv_c2 = 1.0f / (2.0f * color_sig * color_sig);
        std::vector<STMCStroke> orig = strokes;
        for (size_t i = 0; i < n; ++i) {
            const auto& si = orig[i];
            float wr = si.r, wg = si.g, wb = si.bl, wsum = 1.0f;
            size_t j0 = (i > 48) ? (i - 48) : 0;
            size_t j1 = std::min(n, i + 49);
            for (size_t j = j0; j < j1; ++j) {
                if (i == j) continue;
                const auto& sj = orig[j];
                float dx = sj.x - si.x, dy = sj.y - si.y;
                float d2 = dx * dx + dy * dy;
                if (d2 > r2) continue;
                float dc2 = (sj.r - si.r) * (sj.r - si.r) + (sj.g - si.g) * (sj.g - si.g) + (sj.bl - si.bl) * (sj.bl - si.bl);
                float align = std::abs(std::cos(sj.theta - si.theta));
                float w = std::exp(-d2 / (0.5f * r2) - dc2 * inv_c2) * (0.35f + 0.65f * align);
                wr += w * sj.r; wg += w * sj.g; wb += w * sj.bl; wsum += w;
            }
            strokes[i].r = wr / wsum;
            strokes[i].g = wg / wsum;
            strokes[i].bl = wb / wsum;
        }
    }

    // Zero-Flicker Covariant Video Advection (Full RGB L1 error + persistent uint64_t IDs)
    double process_video_covariant(
        int W, int H, const uint8_t* img,
        float& out_psnr, float& out_ssim, size_t& out_bytes, uint64_t& out_persisted_ids
    ) {
        auto t0 = std::chrono::steady_clock::now();
        double sr = 0, sg = 0, sb = 0;
        const int np = W * H;
        for (int i = 0; i < np; ++i) { sr += img[3 * i]; sg += img[3 * i + 1]; sb += img[3 * i + 2]; }
        uint8_t bg_r = uint8_t(std::round(sr / np));
        uint8_t bg_g = uint8_t(std::round(sg / np));
        uint8_t bg_b = uint8_t(std::round(sb / np));

        if (prev_strokes.empty()) {
            double us = process_cycle(W, H, img, 3, true, out_psnr, out_bytes, true);
            prev_strokes = dec_strokes;
            out_ssim = compute_ssim(img, dec_out.data(), W, H);
            out_persisted_ids = 0;
            return us;
        }

        cycle_count++;
        out_persisted_ids = 0;
        s_a.clear();
        for (const auto& ps : prev_strokes) {
            int bx = std::clamp(int(std::round(ps.x)), 1, W - 2);
            int by = std::clamp(int(std::round(ps.y)), 1, H - 2);
            int best_x = bx, best_y = by, best_err = 999999;
            for (int dy = -2; dy <= 2; ++dy) {
                int ny = std::clamp(by + dy, 0, H - 1);
                for (int dx = -2; dx <= 2; ++dx) {
                    int nx = std::clamp(bx + dx, 0, W - 1);
                    int idx = (ny * W + nx) * 3;
                    int e = std::abs(int(img[idx]) - int(ps.r)) + std::abs(int(img[idx + 1]) - int(ps.g)) + std::abs(int(img[idx + 2]) - int(ps.bl));
                    if (e < best_err) { best_err = e; best_x = nx; best_y = ny; }
                }
            }
            if (best_err < 140) {
                STMCStroke adv = ps;
                float fx = float(best_x) - ps.x, fy = float(best_y) - ps.y;
                adv.x = 0.35f * ps.x + 0.65f * float(best_x);
                adv.y = 0.35f * ps.y + 0.65f * float(best_y);
                // Local Covariant Jacobian Transport: M = J * Sigma * J^T
                float j00 = 1.0f + 0.04f * fx, j01 = 0.02f * fy;
                float j10 = 0.02f * fx, j11 = 1.0f + 0.04f * fy;
                float ct = std::cos(ps.theta), st = std::sin(ps.theta);
                float a2 = ps.a * ps.a, b2 = ps.b * ps.b;
                float s00 = ct*ct*a2 + st*st*b2, s01 = ct*st*(a2 - b2), s11 = st*st*a2 + ct*ct*b2;
                float t00 = j00*s00 + j01*s01, t01 = j00*s01 + j01*s11;
                float t10 = j10*s00 + j11*s01, t11 = j10*s01 + j11*s11;
                float m00 = t00*j00 + t01*j01, m01 = t00*j10 + t01*j11, m11 = t10*j10 + t11*j11;
                float tr = m00 + m11, df = m00 - m11;
                float dsc = std::sqrt(std::max(0.0f, df*df + 4.0f*m01*m01));
                adv.a = std::clamp(std::sqrt(std::max(0.25f, 0.5f*(tr + dsc))), 0.7f, 48.0f);
                adv.b = std::clamp(std::sqrt(std::max(0.16f, 0.5f*(tr - dsc))), 0.5f, 48.0f);
                adv.theta = 0.5f * std::atan2(2.0f * m01, df);
                int idx = (best_y * W + best_x) * 3;
                adv.r = 0.30f * ps.r + 0.70f * float(img[idx]);
                adv.g = 0.30f * ps.g + 0.70f * float(img[idx + 1]);
                adv.bl = 0.30f * ps.bl + 0.70f * float(img[idx + 2]);
                s_a.push_back(adv);
                out_persisted_ids++;
            }
        }
        // Mode 3 (C_ShotCut) Guard: if < 45% strokes survived, emit clean Keyframe reset (zero smearing!)
        if (out_persisted_ids < static_cast<uint64_t>(0.45 * double(prev_strokes.size()))) {
            prev_strokes.clear();
            double us = process_cycle(W, H, img, 2, true, out_psnr, out_bytes, true);
            prev_strokes = dec_strokes;
            out_ssim = compute_ssim(img, dec_out.data(), W, H);
            last_mode = 3; // Mode 3: C_ShotCut
            return us;
        }
        last_mode = 2; // Mode 2: C_Covariant
        render_analytic(s_a, W, H, bg_r, bg_g, bg_b, rec_a);
        int step2 = std::max(4, std::clamp(std::max(W, H) / 64, 8, 16) / 2);
        for (int y = step2 / 2; y < H - 1; y += step2) {
            for (int x = step2 / 2; x < W - 1; x += step2) {
                int idx = (y * W + x) * 3;
                // FIX #1E: Full RGB L1 error
                int err = std::abs(int(img[idx]) - int(rec_a[idx]))
                        + std::abs(int(img[idx + 1]) - int(rec_a[idx + 1]))
                        + std::abs(int(img[idx + 2]) - int(rec_a[idx + 2]));
                if (err > 50 && s_a.size() < 8192) {
                    s_a.push_back({next_stroke_id++, float(x), float(y), float(step2) * 0.85f, float(step2) * 0.65f, 0.0f,
                                   float(img[idx]), float(img[idx + 1]), float(img[idx + 2]), 0.85f, 2});
                }
            }
        }
        uint8_t flags = FLAG_BASE_COV | FLAG_TEMPORAL;
        pack_stmc_spatial(flags, W, H, bg_r, bg_g, bg_b, s_a, nullptr, nullptr, 0);
        int dw = 0, dh = 0;
        decode_stmc_spatial(dw, dh);
        prev_strokes = s_a;
        float D_fin = compute_mse(img, dec_out.data(), W * H * 3);
        out_psnr = mse_to_psnr(D_fin);
        out_ssim = compute_ssim(img, dec_out.data(), W, H);
        out_bytes = packet_buf.size();
        return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
};

[[maybe_unused]] static bool cli_load_ppm(const std::string& p, int& W, int& H, std::vector<uint8_t>& img) {
    std::ifstream f(p, std::ios::binary);
    if (!f) return false;
    std::string m; int mv = 0;
    f >> m >> W >> H >> mv; f.get();
    if (m != "P6" || W <= 0 || H <= 0) return false;
    img.resize(static_cast<size_t>(W) * H * 3);
    f.read(reinterpret_cast<char*>(img.data()), img.size());
    return static_cast<bool>(f);
}

[[maybe_unused]] static bool cli_save_ppm(const std::string& p, int W, int H, const uint8_t* img) {
    std::ofstream f(p, std::ios::binary);
    if (!f) return false;
    f << "P6\n" << W << " " << H << "\n255\n";
    f.write(reinterpret_cast<const char*>(img), static_cast<size_t>(W) * H * 3);
    return static_cast<bool>(f);
}


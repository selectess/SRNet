// Quadrotor emulator: 3D rigid body, 4 motors (X layout) with thrust limit and first-order lag,
// quadratic air drag relative to the wind, log-law wind profile with height, OU turbulence.
// Fixed cascaded PID pilot (position -> attitude -> rate). Experiment code, SRNet not involved here.
#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>

struct Drone {
    // airframe
    double m = 1.0, g = 9.81, arm = 0.18, Ix = 0.010, Iy = 0.010, Iz = 0.018;
    double Tmax = 4.5;          // N per motor (thrust/weight 1.83)
    double kf = 1.6e-5;         // thrust = kf w^2  (w in rad/s)
    double km = 0.016;          // yaw torque per newton of thrust (m)
    double tau_m = 0.04;        // motor lag (s)
    double cdh = 0.05, cdv = 0.08;   // quadratic drag N/(m/s)^2, horizontal / vertical
    double dt = 0.002;          // physics step (s)
    // state (world frame z up; body rates p,q,r; Euler roll ph, pitch th, yaw ps)
    double p[3] = {0, 0, 2}, v[3] = {0, 0, 0};
    double qa[4] = {1, 0, 0, 0};           // attitude quaternion (w, x, y, z), body to world; no singularity when the drone tumbles
    double ph = 0, th = 0, ps = 0, w_b[3] = {0, 0, 0};   // Euler roll / pitch / yaw (ZYX), derived from the quaternion
    double rot[4] = {0, 0, 0, 0};        // rotor speeds (rad/s)
    double cmd[4] = {0, 0, 0, 0};        // thrust commands after the mixer, limited to what the motors give (N)
    double demand = 0;                   // total thrust the pilot asks for, before the motor limit (N)
    // wind
    double U = 0, Ut = 0, ramp = 0.5;    // mean wind at 2 m (m/s), its target, ramp rate (m/s per s)
    double wdir = 0;                     // wind heading (rad)
    double gst[3] = {0, 0, 0}, ti = 0.15, tgust = 1.0;   // OU gusts: intensity fraction, time constant
    double air[3] = {0, 0, 0};           // air velocity at the drone
    double z0 = 0.05;                    // surface roughness (m)
    // pilot
    double ref[3] = {0, 0, 2}, ih[2] = {0, 0}, tilt_max = 55 * M_PI / 180;   // as far as the motors can still hold altitude (cos 55 = mg / 0.95 x max thrust)
    bool landing = false;                // fixed controlled landing: brake ground speed within the tilt limit, fixed slow descent
    double vland = 0.5;                  // descent rate (m/s)
    // ground contact: the frame touches through 4 motor pods, 4 prop hubs and 4 landing feet (body frame, m). Penalty contact with friction.
    double gear = 0.05, kc = 3000, cc = 40, mu = 0.6;
    bool contact = false;                // first touch happened: motors are cut (disarmed), the body settles under physics
    bool ground = false, airborne = true;   // ground: settled at rest after the touch
    double settle_t = 0, since_touch = 0;
    double touch_vz = 0, touch_vh = 0, touch_tilt = 0;
    uint32_t rng = 1u;
    double rnd() { rng = rng * 1664525u + 1013904223u; return (rng >> 8) / 16777216.0; }
    double gauss() { double a = rnd() + 1e-12, b = rnd(); return std::sqrt(-2 * std::log(a)) * std::cos(2 * M_PI * b); }
    double tilt() const { return std::acos(std::max(-1.0, std::min(1.0, 1 - 2 * (qa[1] * qa[1] + qa[2] * qa[2])))); }
    void euler() {
        const double w = qa[0], x = qa[1], y = qa[2], z = qa[3];
        ph = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
        th = std::asin(std::max(-1.0, std::min(1.0, 2 * (w * y - z * x))));
        ps = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    }
    double hover_w() const { return std::sqrt(m * g / 4 / kf); }
    void reset(uint32_t seed) {
        { uint64_t z = seed + 0x9E3779B97F4A7C15ull; z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull; z = (z ^ (z >> 27)) * 0x94D049BB133111EBull; rng = uint32_t((z ^ (z >> 31)) >> 7) | 1u; }   // seeds hashed: neighbouring seeds give independent runs
        p[0] = p[1] = 0; p[2] = 2; for (int i = 0; i < 3; ++i) { v[i] = 0; w_b[i] = 0; gst[i] = 0; air[i] = 0; }
        contact = false; settle_t = since_touch = 0; ph = th = ps = 0; qa[0] = 1; qa[1] = qa[2] = qa[3] = 0; ih[0] = ih[1] = 0; landing = false; ground = false; airborne = true;
        for (int i = 0; i < 4; ++i) { rot[i] = hover_w(); cmd[i] = m * g / 4; }
        U = Ut = 0; wdir = 2 * M_PI * rnd();
    }
    // pilot, run every physics step (500 Hz)
    void pilot() {
        double F[3];
        if (!landing) {
            const double kp = 1.2, kd = 1.8, ki = 0.4, kpz = 3.0, kdz = 3.0;
            for (int i = 0; i < 2; ++i) {
                ih[i] += (ref[i] - p[i]) * dt; ih[i] = std::max(-3.0, std::min(3.0, ih[i]));   // anti-windup
                F[i] = m * (kp * (ref[i] - p[i]) - kd * v[i] + ki * ih[i]);
            }
            F[2] = m * (g + kpz * (ref[2] - p[2]) - kdz * v[2]);
        } else {
            F[0] = -m * 1.8 * v[0]; F[1] = -m * 1.8 * v[1];           // no position hold: only brakes ground speed (tilt limit kept)
            F[2] = m * (g + 3.0 * (-vland - v[2]));                    // fixed descent rate
        }
        F[2] = std::max(0.2 * m * g, F[2]);
        double fh = std::hypot(F[0], F[1]), lim = F[2] * std::tan(tilt_max);
        if (fh > lim) { F[0] *= lim / fh; F[1] *= lim / fh; }
        double T = std::min(std::sqrt(F[0] * F[0] + F[1] * F[1] + F[2] * F[2]), 4 * Tmax);
        // desired attitude (yaw held at 0)
        const double cy = std::cos(ps), sy = std::sin(ps);
        double fx = cy * F[0] + sy * F[1], fy = -sy * F[0] + cy * F[1];
        double thd = std::atan2(fx, F[2]), phd = std::atan2(-fy, std::hypot(fx, F[2]));
        // attitude -> rate -> torque
        double pr = 6.0 * (phd - ph), qr = 6.0 * (thd - th), rr = 2.0 * (0 - ps);
        double tx = Ix * 25.0 * (pr - w_b[0]), ty = Iy * 25.0 * (qr - w_b[1]), tz = Iz * 10.0 * (rr - w_b[2]);
        // X mixer, motors 0 front-right(ccw) 1 rear-left(ccw) 2 front-left(cw) 3 rear-right(cw)
        const double L = arm / std::sqrt(2.0);
        double a = T / 4, bx = tx / (4 * L), by = ty / (4 * L), bz = tz / (4 * km);
        cmd[0] = a - bx + by + bz; cmd[1] = a + bx - by + bz; cmd[2] = a + bx + by - bz; cmd[3] = a - bx - by - bz;
        demand = std::sqrt(F[0] * F[0] + F[1] * F[1] + F[2] * F[2]);
        for (int i = 0; i < 4; ++i) cmd[i] = std::max(0.0, std::min(Tmax, cmd[i]));   // saturation
    }
    // one physics step; returns true at touchdown
    bool step() {
        if (ground) return false;
        // wind: mean ramps toward target, log profile with height, OU gusts
        if (U < Ut) U = std::min(Ut, U + ramp * dt); else if (U > Ut) U = std::max(Ut, U - ramp * dt);
        const double h = std::max(p[2], z0 * 1.5), prof = std::log(h / z0) / std::log(2.0 / z0);
        const double a = dt / tgust, sg = ti * std::max(U, 0.5) * std::sqrt(2 * a);
        for (int i = 0; i < 3; ++i) gst[i] += -a * gst[i] + sg * gauss() * (i == 2 ? 0.5 : 1.0);
        air[0] = U * prof * std::cos(wdir) + gst[0]; air[1] = U * prof * std::sin(wdir) + gst[1]; air[2] = gst[2];
        if (!contact) pilot(); else for (int i = 0; i < 4; ++i) cmd[i] = 0;   // disarmed after the touch
        double T[4], Tsum = 0;
        for (int i = 0; i < 4; ++i) {
            const double wc = std::sqrt(cmd[i] / kf);
            rot[i] += (wc - rot[i]) * dt / tau_m;
            T[i] = kf * rot[i] * rot[i]; Tsum += T[i];
        }
        const double L = arm / std::sqrt(2.0);
        double mx = L * (-T[0] + T[1] + T[2] - T[3]), my = L * (T[0] - T[1] + T[2] - T[3]);
        double mz = km * (T[0] + T[1] - T[2] - T[3]);
        // body z axis in world, from the quaternion
        const double qw = qa[0], qx = qa[1], qy = qa[2], qz = qa[3];
        double zb[3] = {2 * (qx * qz + qw * qy), 2 * (qy * qz - qw * qx), 1 - 2 * (qx * qx + qy * qy)};
        // rotation matrix body -> world
        double Rm[3][3] = {{1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy)},
                           {2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx)},
                           {2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy)}};
        double Fc[3] = {0, 0, 0}, Mc[3] = {0, 0, 0}; bool touching = false;
        {   const double Lp = arm / std::sqrt(2.0), f = 0.06;
            const double pts[12][3] = {{-Lp, -Lp, 0}, {Lp, Lp, 0}, {-Lp, Lp, 0}, {Lp, -Lp, 0}, {-Lp, -Lp, .03}, {Lp, Lp, .03}, {-Lp, Lp, .03}, {Lp, -Lp, .03},   // motor pods and prop hubs
                                       {f, f, -gear}, {f, -f, -gear}, {-f, f, -gear}, {-f, -f, -gear}};   // landing feet
            double ww[3]; for (int i = 0; i < 3; ++i) ww[i] = Rm[i][0] * w_b[0] + Rm[i][1] * w_b[1] + Rm[i][2] * w_b[2];
            for (auto& b : pts) {
                double rw[3]; for (int i = 0; i < 3; ++i) rw[i] = Rm[i][0] * b[0] + Rm[i][1] * b[1] + Rm[i][2] * b[2];
                const double pz = p[2] + rw[2]; if (pz >= 0) continue;
                touching = true;
                double vp[3] = {v[0] + ww[1] * rw[2] - ww[2] * rw[1], v[1] + ww[2] * rw[0] - ww[0] * rw[2], v[2] + ww[0] * rw[1] - ww[1] * rw[0]};
                const double fn = std::max(0.0, kc * (-pz) - cc * vp[2]);
                const double vh = std::hypot(vp[0], vp[1]), ft = vh > 1e-4 ? std::min(mu * fn, 40.0 * vh) / vh : 0;
                const double F[3] = {-ft * vp[0], -ft * vp[1], fn};
                for (int i = 0; i < 3; ++i) Fc[i] += F[i];
                Mc[0] += rw[1] * F[2] - rw[2] * F[1]; Mc[1] += rw[2] * F[0] - rw[0] * F[2]; Mc[2] += rw[0] * F[1] - rw[1] * F[0];
            } }
        // contact torque in the body frame
        double Mb[3]; for (int i = 0; i < 3; ++i) Mb[i] = Rm[0][i] * Mc[0] + Rm[1][i] * Mc[1] + Rm[2][i] * Mc[2];
        double rel[3] = {air[0] - v[0], air[1] - v[1], air[2] - v[2]};
        double rh = std::hypot(rel[0], rel[1]);
        double acc[3];
        acc[0] = (Tsum * zb[0] + cdh * rel[0] * rh + Fc[0]) / m;
        acc[1] = (Tsum * zb[1] + cdh * rel[1] * rh + Fc[1]) / m;
        acc[2] = (Tsum * zb[2] + cdv * rel[2] * std::abs(rel[2]) + Fc[2]) / m - g;
        // aerodynamic moment from horizontal gusts (rotor flapping / body asymmetry): scales with relative air speed
        // (horizontal gust expressed in the body frame, so the moment axes follow the drone's attitude)
        const double gb0 = Rm[0][0] * gst[0] + Rm[1][0] * gst[1], gb1 = Rm[0][1] * gst[0] + Rm[1][1] * gst[1];
        double dmx = 0.004 * rh * gb1, dmy = -0.004 * rh * gb0;
        double wb_dot[3] = {(mx + dmx + Mb[0] - (Iz - Iy) * w_b[1] * w_b[2]) / Ix,
                            (my + dmy + Mb[1] - (Ix - Iz) * w_b[0] * w_b[2]) / Iy,
                            (mz + Mb[2] - (Iy - Ix) * w_b[0] * w_b[1]) / Iz};
        double v_before[3] = {v[0], v[1], v[2]};
        for (int i = 0; i < 3; ++i) { v[i] += acc[i] * dt; p[i] += v[i] * dt; w_b[i] += wb_dot[i] * dt; }
        // attitude: q' = q (x) (0, w_body) / 2, then renormalise
        const double hx = .5 * w_b[0] * dt, hy = .5 * w_b[1] * dt, hz = .5 * w_b[2] * dt;
        double nq[4] = {qw - qx * hx - qy * hy - qz * hz, qx + qw * hx + qy * hz - qz * hy, qy + qw * hy + qz * hx - qx * hz, qz + qw * hz + qx * hy - qy * hx};
        const double nn = std::sqrt(nq[0] * nq[0] + nq[1] * nq[1] + nq[2] * nq[2] + nq[3] * nq[3]);
        for (int i = 0; i < 4; ++i) qa[i] = nq[i] / nn;
        euler();
        if (contact) {   // settled when nearly still for 0.5 s, or 4 s after the touch
            since_touch += dt;
            const double sp = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]), sw = std::sqrt(w_b[0] * w_b[0] + w_b[1] * w_b[1] + w_b[2] * w_b[2]);
            settle_t = (sp < 0.03 && sw < 0.1) ? settle_t + dt : 0;
            if (settle_t > 0.5 || since_touch > 4.0) ground = true;
            return false;
        }
        if (touching) {   // first touch: the outcome is judged on these values (before the contact force acts on them)
            touch_vz = -v_before[2]; touch_vh = std::hypot(v_before[0], v_before[1]); touch_tilt = tilt();
            contact = true; airborne = false;
            return true;
        }
        return false;
    }
};

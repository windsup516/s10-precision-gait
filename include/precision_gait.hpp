#pragma once

// S10 policy-space assistance. Called once per SDK policy tick (50 Hz).
// No ground truth, simulator state, wall clock, allocations or input/output.
#include <algorithm>
#include <array>
#include <cmath>
#include "calibration.hpp"

namespace s10precise {
using Action = std::array<float, 16>;
constexpr double dt = 0.02;
constexpr double hip_x = 0.2277, hip_y = 0.0574, side = 0.123791;
constexpr double link = 0.18, wheel = 0.081;
constexpr double half_weight = 18.987425 * 9.81 * 0.5;

inline double ease(double v) noexcept {
    v = std::clamp(v, 0., 1.);
    return v * v * v * (10. + v * (-15. + 6. * v));
}
inline double bound(double v, double cap) noexcept {
    return std::clamp(v, -cap, cap);
}
inline double cycle(double phase) noexcept {
    return phase - std::floor(phase);
}

// Analytic wheel-centre IK. Branches are chosen for opposite front/rear knees.
struct Angles { double a, b, c; };
inline Angles inverse(double y, double z, double sy, double sx) noexcept {
    const double zz = -std::sqrt(std::max(0.001, y*y + z*z - side*side));
    const double a = std::atan2(zz, sy*side) - std::atan2(z, y);
    const double c = sx * std::acos(std::clamp(zz*zz/(2.*link*link)-1., -1., 1.));
    return {a, -.5*c, c};
}

class Assist {
    int mode_ = -1;
    int tick_ = 0, cooldown_ = 0, stopping_ = 0, release_ = 0;
    double heading_ = 0, gyro_ = 0, speed_ = 0.;
    double last_q_[12]{};
    Action initial_{}, exit_{};

    // -2 is outside the low-speed envelope. -1 is neutral.
    static int select(const float* u) noexcept {
        int axis = -1;
        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(u[i])) return -2;
            if (std::abs(u[i]) < 0.001) continue;
            if (axis >= 0 || u[i] < 0.022 || u[i] > 0.074) return -2;
            axis = i;
        }
        return axis;
    }
    static bool flat(const float* o) noexcept {
        for (int i = 0; i < 57; ++i) if (!std::isfinite(o[i])) return false;
        const double g2 = o[3]*o[3] + o[4]*o[4] + o[5]*o[5];
        if (g2 < 0.96 || g2 > 1.04 || o[5] > -0.989f) return false;
        if (std::abs(o[0]) > .38f || std::abs(o[1]) > .38f || std::abs(o[2]) > .46f)
            return false;
        for (int i = 25; i < 37; ++i) if (std::abs(o[i]) > .52f) return false;
        return true;
    }
    void start(int axis, const float* o, double velocity) noexcept {
        mode_ = axis;
        speed_ = velocity;
        tick_ = 0;
        heading_ = gyro_ = 0;
        stopping_ = 0;
        std::copy_n(o+41, 16, initial_.begin());
    }
    void generate(const float* o, Action& out) noexcept {
        const auto& t = tunes[mode_];
        ++tick_;
        const double time = tick_*dt;
        const double phase_time = time - t.settle*t.blend;
        const double entry = ease(time/t.settle);
        const double halt = 1. - ease(stopping_*dt/.38);
        const double activity = mode_ == 0 ? 0. : ease(phase_time/t.ramp)*halt;
        const double vx = (mode_ == 0 ? speed_ : 0.)*halt;
        const double vy = mode_ == 1 ? speed_ : 0.;
        const double wz = (mode_ == 2 ? speed_ : 0.)*halt;
        const double omega = o[2]*4.;
        heading_ = bound(heading_ + dt*(wz-omega), .20);
        gyro_ += .32*(omega-gyro_);
        const double yaw = wz*t.wscale + bound(t.kp*heading_ + t.kd*(wz-gyro_), .14);
        const double lateral = vy*t.yscale + (mode_ == 0 ? 0. : t.ybias);
        const double track = bound(t.tracking*heading_ + t.rate*(wz-gyro_), .065)*halt;

        // Diagonal pairs share the vertical load. Transfer it in double stance.
        const double phi = cycle(phase_time/t.T + t.initial);
        const double f = cycle(phi + t.lead);
        const double mix = f < .5 ? ease((f-t.swing)/(.5-t.swing))
                                  : 1.-ease((f-.5-t.swing)/(.5-t.swing));
        double lift[2], stride[2], contact[2];
        for (int k = 0; k < 2; ++k) {
            const double ph = cycle(phi + k*.5);
            const double u = std::min(1., ph/t.swing);
            const double h = ease(u), l = 4.*u*(1.-u);
            lift[k] = l*l;
            const double a = 1.-lift[k];
            contact[k] = a*a*a*a;
            stride[k] = ph < t.swing ? (1.-t.swing)*(h-.5)+t.swing*(h-u)*t.slope
                                    : .5 + .5*t.swing - ph;
        }
        for (int leg = 0; leg < 4; ++leg) {
            const double sx = leg < 2 ? 1. : -1., sy = (leg%2 == 0) ? 1. : -1.;
            const int k = (leg == 0 || leg == 3) ? 0 : 1;
            const double support = t.shape*(k == 0 ? mix : 1.-mix)
                + (1.-t.shape)*contact[k]/(contact[0]+contact[1]);
            const double force = half_weight*(.5 + (support-.5)*activity);
            const double x = sx*hip_x;
            double y = sy*(hip_y+side+t.width)+t.shift;
            const double z = -t.height + t.lift*lift[k]*activity
                + (t.roll*o[4]+t.dg*o[0]*4.)*y + (t.pitch*o[3]+t.dp*o[1]*4.)*x;
            y += (lateral + yaw*x)*t.T*stride[k]*activity - x*track
                + t.diagonal*(support-.5)*sy*activity + t.rmix*o[4];
            const auto q = inverse(y - sy*hip_y, z, sy, sx);
            const double joint[3]{q.a,q.b,q.c};
            const double home[3]{.05*sy,-.35*sx,.65*sx};
            // Vertical row of the hub Jacobian. The camber correction
            // approximates the load arm from the cylindrical contact edge.
            const double jac[3]{-(y-sy*hip_y) - t.camber*(.0185*std::tanh(70.*q.a)
                               -wheel*std::sin(q.a)), 0., std::cos(q.a)*link*std::sin(q.b+q.c)};
            const double gravity[3]{sy>0 ? -2.46 : 1.66, sx*(sy>0 ? -.39 : -.54),
                                    sx*(sy>0 ? .62 : .86)};
            double hub_rate = 0.;
            for (int j = 0; j < 3; ++j) {
                const int index = 3*leg+j;
                const double dq = tick_ > 1 ? (joint[j]-last_q_[index])/dt : 0.;
                last_q_[index] = joint[j];
                if (j > 0) hub_rate += dq;
                const double tau = -jac[j]*force*t.ratio + t.grav*gravity[j];
                const double angle = joint[j] + (tau + 2.*t.dx*dq)/80.;
                out[index] = static_cast<float>((angle-home[j])/(j==0 ? .125 : .25));
            }
            const double drive = vx*t.xscale + t.forward*halt
                - (yaw*t.krot+t.wd*bound(wz-gyro_,.35)+t.dyaw*heading_)*y*halt;
            out[12+leg] = static_cast<float>(-drive/(5.*wheel) - t.spin*bound(hub_rate,2.)/5.);
        }
        for (int i = 0; i < 16; ++i)
            out[i] = static_cast<float>((1.-entry)*initial_[i]+entry*out[i]);
    }
public:
    void reset() noexcept { *this = Assist{}; }
    int mode() const noexcept { return mode_; }

    // 'action' enters as the unmodified SDK ONNX result. 'o' is 57 floats
    // in SDK order. Only the three command values in 'u' use external units.
    void update(const float* o, const float* u, int run_count, float* action) noexcept {
        if (run_count < 150) { reset(); return; }
        if (!flat(o)) { reset(); cooldown_ = 40; return; }
        if (cooldown_ > 0) { --cooldown_; return; }
        const int requested = select(u);
        if (requested == -2 && mode_ >= 0) {
            std::copy_n(o+41,16,exit_.begin());
            mode_ = -1;
            release_ = 10;
        }
        if (release_ > 0) {
            const double a = ease((11.-release_)/10.);
            --release_;
            for (int i=0; i<16; ++i)
                action[i] = static_cast<float>((1.-a)*exit_[i]+a*action[i]);
            return;
        }
        if (requested >= 0) {
            if (mode_ != requested || stopping_ != 0) start(requested, o, u[requested]);
            speed_ += bound(u[requested]-speed_, .0025);
        } else if (mode_ >= 0) {
            stopping_ = std::min(20, stopping_+1);
        }
        if (mode_ < 0) return;
        Action generated;
        generate(o,generated);
        for (int i=0; i<16; ++i) {
            if (!std::isfinite(generated[i]) || std::abs(generated[i]) > (i < 12 ? 4.5f : 1.2f)) {
                reset(); cooldown_ = 40; return;
            }
        }
        std::copy(generated.begin(),generated.end(),action);
    }
};
}  // namespace s10precise

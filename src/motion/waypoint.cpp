#include "sim/motion/waypoint.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace sim {

namespace {

double effectiveSpeed(const Waypoint& w, const WaypointConfig& cfg) {
    return std::max(0.1, (w.speed > 0.0) ? w.speed : cfg.default_speed);
}

double effectiveAccel(const Waypoint& w, const WaypointConfig& cfg) {
    return std::max(0.1, (w.accel > 0.0) ? w.accel : cfg.default_accel);
}

double effectiveSpin(const Waypoint& w, const WaypointConfig& cfg) {
    return w.has_spin_rate ? w.spin_rate : cfg.default_spin;
}

std::string constraintName(SegmentConstraint c) {
    switch (c) {
        case SegmentConstraint::Auto: return "auto";
        case SegmentConstraint::ConstVel: return "const_vel";
        case SegmentConstraint::ConstAccel: return "const_accel";
        case SegmentConstraint::BurstStop: return "burst_stop";
    }
    return "auto";
}

std::string fmtNum(double v, int prec = 2) {
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return std::string(buf);
}

Control makeHold(double duration, double spin_rate) {
    Control c;
    c.omni = true;
    c.stop_velocity = true;
    c.spin_rate = spin_rate;
    c.duration = duration;
    return c;
}

bool hasAnyLimit(const WaypointConfig& cfg) {
    return cfg.max_speed > 0.0 || cfg.max_accel > 0.0 || cfg.max_jerk > 0.0;
}

double segmentViolation(const WaypointConfig& cfg, double v_peak, double a_peak, double j_peak) {
    double viol = 0.0;
    if (cfg.max_speed > 0.0 && v_peak > cfg.max_speed + 1e-3) {
        viol += (v_peak - cfg.max_speed) / std::max(0.5, cfg.max_speed);
    }
    if (cfg.max_accel > 0.0 && std::abs(a_peak) > cfg.max_accel + 1e-3) {
        viol += (std::abs(a_peak) - cfg.max_accel) / std::max(0.5, cfg.max_accel);
    }
    if (cfg.max_jerk > 0.0 && j_peak > cfg.max_jerk + 1e-3) {
        viol += (j_peak - cfg.max_jerk) / std::max(1.0, cfg.max_jerk);
    }
    return viol;
}

void stampPlanLimits(const WaypointConfig& cfg, WaypointPlan& plan) {
    plan.resolved_points.clear();
    plan.resolved_points.reserve(cfg.points.size());
    for (const auto& pt : cfg.points) {
        plan.resolved_points.push_back(pt.pos);
    }
    plan.peak_speed = 0.0;
    plan.peak_accel = 0.0;
    plan.peak_jerk = 0.0;
    double total_viol = 0.0;
    for (auto& seg : plan.segments) {
        plan.peak_speed = std::max(plan.peak_speed, seg.v_peak);
        plan.peak_accel = std::max(plan.peak_accel, std::abs(seg.a_fitted));
        plan.peak_jerk = std::max(plan.peak_jerk, seg.j_fitted);
        const double v = segmentViolation(cfg, seg.v_peak, seg.a_fitted, seg.j_fitted);
        seg.limit_violated = (v > 1e-6);
        total_viol += v;
    }
    plan.limits_satisfied = (total_viol <= 1e-6);
}

std::vector<Waypoint> buildSequence(const WaypointConfig& cfg, std::vector<int>* out_orig_idx = nullptr) {
    std::vector<Waypoint> seq = cfg.points;
    if (out_orig_idx) {
        out_orig_idx->clear();
        for (std::size_t i = 0; i < cfg.points.size(); ++i) {
            out_orig_idx->push_back(static_cast<int>(i));
        }
    }
    if (cfg.loop_mode == WaypointLoopMode::PingPong) {
        const std::size_t m = cfg.points.size();
        for (std::size_t i = m - 1; i-- > 1;) {
            seq.push_back(cfg.points[i]);
            if (out_orig_idx) out_orig_idx->push_back(static_cast<int>(i));
        }
    }
    return seq;
}

struct SegDesc {
    int from_orig = 0;
    int to_orig = 0;
    bool is_return = false;
    Vec3 p0 = Vec3::Zero();
    Vec3 p1 = Vec3::Zero();
    Vec3 u = Vec3::UnitX();
    double L = 0.0;
    double dwell = 0.0;
    double spin_rate = 0.0;
    double speed_hint = -1.0;
    double accel_hint = -1.0;
    SegmentConstraint seg_type = SegmentConstraint::Auto;
    double target_speed = -1.0;
    double target_accel = 0.0;
    bool has_target_accel = false;
};

void emitTrapezoidControls(const Vec3& u, double L, double v_max, double a_max, double spin,
                           std::vector<Control>& controls, double& out_dur, double& out_v_peak) {
    const double d_tri = (v_max * v_max) / a_max;
    if (L >= d_tri) {
        const double t_acc = v_max / a_max;
        const double t_cruise = (L - d_tri) / v_max;

        Control c1;
        c1.omni = true;
        c1.world_accel = a_max * u;
        c1.spin_rate = spin;
        c1.duration = t_acc;
        controls.push_back(c1);

        if (t_cruise > 1e-6) {
            Control c2;
            c2.omni = true;
            c2.world_accel = Vec3::Zero();
            c2.spin_rate = spin;
            c2.duration = t_cruise;
            controls.push_back(c2);
        }

        Control c3;
        c3.omni = true;
        c3.world_accel = -a_max * u;
        c3.spin_rate = spin;
        c3.duration = t_acc;
        controls.push_back(c3);

        out_dur = 2.0 * t_acc + std::max(0.0, t_cruise);
        out_v_peak = v_max;
    } else {
        const double t_acc = std::sqrt(L / a_max);

        Control c1;
        c1.omni = true;
        c1.world_accel = a_max * u;
        c1.spin_rate = spin;
        c1.duration = t_acc;
        controls.push_back(c1);

        Control c2;
        c2.omni = true;
        c2.world_accel = -a_max * u;
        c2.spin_rate = spin;
        c2.duration = t_acc;
        controls.push_back(c2);

        out_dur = 2.0 * t_acc;
        out_v_peak = a_max * t_acc;
    }
}

WaypointPlan buildProfilePlan(const WaypointConfig& cfg) {
    const std::size_t M = cfg.points.size();
    const bool closed = (cfg.loop_mode != WaypointLoopMode::Once);

    std::vector<SegDesc> segs;
    if (cfg.loop_mode == WaypointLoopMode::PingPong) {
        segs.reserve(2 * (M - 1));
        for (std::size_t k = 0; k + 1 < M; ++k) {
            const Waypoint& a = cfg.points[k];
            const Waypoint& b = cfg.points[k + 1];
            SegDesc s;
            s.from_orig = static_cast<int>(k);
            s.to_orig = static_cast<int>(k + 1);
            s.is_return = false;
            s.p0 = a.pos;
            s.p1 = b.pos;
            s.dwell = a.dwell;
            s.spin_rate = effectiveSpin(a, cfg);
            s.speed_hint = a.speed;
            s.accel_hint = a.accel;
            s.seg_type = a.seg_type;
            s.target_speed = a.target_speed;
            s.target_accel = a.target_accel;
            s.has_target_accel = a.has_target_accel;
            segs.push_back(s);
        }
        for (std::size_t j = 0; j + 1 < M; ++j) {
            const std::size_t r = (M - 2) - j;
            const Waypoint& fwd_src = cfg.points[r];
            const Waypoint& dep = cfg.points[r + 1];
            const Waypoint& dst = cfg.points[r];
            SegDesc s;
            s.from_orig = static_cast<int>(r + 1);
            s.to_orig = static_cast<int>(r);
            s.is_return = true;
            s.p0 = dep.pos;
            s.p1 = dst.pos;
            s.dwell = dep.dwell;
            s.spin_rate = effectiveSpin(dep, cfg);
            s.speed_hint = fwd_src.speed;
            s.accel_hint = fwd_src.accel;
            s.seg_type = fwd_src.seg_type;
            s.target_speed = fwd_src.target_speed;
            s.has_target_accel = fwd_src.has_target_accel;
            s.target_accel = fwd_src.has_target_accel ? -fwd_src.target_accel : 0.0;
            segs.push_back(s);
        }
    } else {
        const std::size_t S = closed ? M : (M - 1);
        segs.reserve(S);
        for (std::size_t k = 0; k < S; ++k) {
            const std::size_t nxt = (k + 1) % M;
            const Waypoint& a = cfg.points[k];
            const Waypoint& b = cfg.points[nxt];
            SegDesc s;
            s.from_orig = static_cast<int>(k);
            s.to_orig = static_cast<int>(nxt);
            s.is_return = false;
            s.p0 = a.pos;
            s.p1 = b.pos;
            s.dwell = a.dwell;
            s.spin_rate = effectiveSpin(a, cfg);
            s.speed_hint = a.speed;
            s.accel_hint = a.accel;
            s.seg_type = a.seg_type;
            s.target_speed = a.target_speed;
            s.target_accel = a.target_accel;
            s.has_target_accel = a.has_target_accel;
            segs.push_back(s);
        }
    }

    const std::size_t S = segs.size();
    const std::size_t N = closed ? S : (S + 1);
    for (auto& s : segs) {
        const Vec3 d = s.p1 - s.p0;
        s.L = d.norm();
        if (s.L >= 1e-6) s.u = d / s.L;
    }

    std::vector<double> node_dwell(N, 0.0);
    for (std::size_t k = 0; k < S; ++k) node_dwell[k] = segs[k].dwell;
    if (!closed) node_dwell[N - 1] = cfg.points.back().dwell;

    std::vector<bool> pinned(N, false);
    std::vector<bool> preferred(N, false);
    std::vector<double> v_node(N, -1.0);

    for (std::size_t k = 0; k < N; ++k) {
        if (node_dwell[k] > 1e-6) pinned[k] = true;
        if (!closed && (k == 0 || k == N - 1)) pinned[k] = true;
        if (cfg.loop_mode == WaypointLoopMode::PingPong && (k == 0 || k == M - 1)) pinned[k] = true;

        const bool has_out = (closed || k < S);
        const bool has_in = (closed || k > 0);
        const std::size_t out_s = k;
        const std::size_t in_s = (k + S - 1) % S;

        if (has_out && (segs[out_s].seg_type == SegmentConstraint::BurstStop || segs[out_s].L < 1e-6)) {
            pinned[k] = true;
        }
        if (has_in && (segs[in_s].seg_type == SegmentConstraint::BurstStop || segs[in_s].L < 1e-6)) {
            pinned[k] = true;
        }
        if (has_in && has_out && segs[in_s].L >= 1e-6 && segs[out_s].L >= 1e-6) {
            const double dot = segs[in_s].u.dot(segs[out_s].u);
            if (dot < -0.99) {
                pinned[k] = true;
            } else if (segs[in_s].seg_type != SegmentConstraint::Auto &&
                       segs[out_s].seg_type != SegmentConstraint::Auto &&
                       dot < 0.9999) {
                pinned[k] = true;
            }
        }
        if (pinned[k]) v_node[k] = 0.0;
    }

    auto const_vel_target = [&](const SegDesc& s) {
        const double cand = (s.target_speed > 0.0) ? s.target_speed
                                                   : (s.speed_hint > 0.0 ? s.speed_hint : cfg.default_speed);
        return std::max(0.1, cand);
    };

    for (std::size_t k = 0; k < S; ++k) {
        if (segs[k].seg_type != SegmentConstraint::ConstVel || segs[k].L < 1e-6) continue;
        const double vc = const_vel_target(segs[k]);
        const std::size_t ns = k;
        const std::size_t ne = (k + 1) % N;
        if (!pinned[ns]) {
            v_node[ns] = vc;
            preferred[ns] = true;
        }
        if (!pinned[ne]) {
            v_node[ne] = vc;
            preferred[ne] = true;
        }
    }

    auto propagate_const_accel = [&]() {
        for (int iter = 0; iter < 3; ++iter) {
            for (std::size_t k = 0; k < S; ++k) {
                if (segs[k].seg_type != SegmentConstraint::ConstAccel || segs[k].L < 1e-6) continue;
                const double ac = segs[k].has_target_accel ? segs[k].target_accel : cfg.default_accel;
                const std::size_t ns = k;
                const std::size_t ne = (k + 1) % N;
                if (v_node[ns] >= 0.0 && !pinned[ne] && !preferred[ne]) {
                    const double v2 = v_node[ns] * v_node[ns] + 2.0 * ac * segs[k].L;
                    if (v2 >= 0.0) v_node[ne] = std::sqrt(v2);
                }
            }
            for (std::size_t k = S; k-- > 0;) {
                if (segs[k].seg_type != SegmentConstraint::ConstAccel || segs[k].L < 1e-6) continue;
                const double ac = segs[k].has_target_accel ? segs[k].target_accel : cfg.default_accel;
                const std::size_t ns = k;
                const std::size_t ne = (k + 1) % N;
                if (v_node[ne] >= 0.0 && !pinned[ns] && !preferred[ns]) {
                    const double v2 = v_node[ne] * v_node[ne] - 2.0 * ac * segs[k].L;
                    if (v2 >= 0.0) v_node[ns] = std::sqrt(v2);
                }
            }
        }
    };

    // 正反向传播 ConstAccel 约束
    propagate_const_accel();

    // 为闭环/无锚点 ConstAccel 段赋初/末速并继续传播
    for (std::size_t k = 0; k < S; ++k) {
        if (segs[k].seg_type != SegmentConstraint::ConstAccel || segs[k].L < 1e-6) continue;
        const std::size_t ns = k;
        const std::size_t ne = (k + 1) % N;
        if (v_node[ns] < 0.0 && v_node[ne] < 0.0) {
            const double ac = segs[k].has_target_accel ? segs[k].target_accel : cfg.default_accel;
            const double v_ref = std::max(0.2, segs[k].speed_hint > 0.0 ? segs[k].speed_hint : cfg.default_speed);
            constexpr double min_v2 = 0.16;
            if (ac >= 0.0) {
                if (!pinned[ns]) v_node[ns] = std::sqrt(std::max(min_v2, v_ref * v_ref - ac * segs[k].L));
            } else {
                if (!pinned[ne]) v_node[ne] = std::sqrt(std::max(min_v2, v_ref * v_ref + ac * segs[k].L));
            }
            propagate_const_accel();
        }
    }

    for (std::size_t k = 0; k < N; ++k) {
        if (v_node[k] >= 0.0) continue;
        double sum = 0.0;
        int cnt = 0;
        if (closed || k > 0) {
            const std::size_t prev_n = (k + N - 1) % N;
            if (v_node[prev_n] > 0.0) { sum += v_node[prev_n]; ++cnt; }
        }
        if (closed || k + 1 < N) {
            const std::size_t next_n = (k + 1) % N;
            if (v_node[next_n] > 0.0) { sum += v_node[next_n]; ++cnt; }
        }
        const double def_v = (cfg.max_speed > 0.0) ? std::min(cfg.default_speed, cfg.max_speed) : cfg.default_speed;
        v_node[k] = (cnt > 0) ? (sum / cnt) : std::max(0.2, def_v);
    }

    // 构造精确 3D 节点切向速度矢量 V[k]
    std::vector<Vec3> V(N, Vec3::Zero());
    for (std::size_t k = 0; k < N; ++k) {
        if (v_node[k] < 1e-6) {
            V[k] = Vec3::Zero();
            continue;
        }
        const bool has_out = (closed || k < S);
        const bool has_in = (closed || k > 0);
        const std::size_t out_s = k;
        const std::size_t in_s = (k + S - 1) % S;

        if (has_out && segs[out_s].seg_type != SegmentConstraint::Auto && segs[out_s].L >= 1e-6) {
            V[k] = v_node[k] * segs[out_s].u;
        } else if (has_in && segs[in_s].seg_type != SegmentConstraint::Auto && segs[in_s].L >= 1e-6) {
            V[k] = v_node[k] * segs[in_s].u;
        } else if (has_in && has_out && segs[in_s].L >= 1e-6 && segs[out_s].L >= 1e-6) {
            if (segs[in_s].u.dot(segs[out_s].u) > 0.999) {
                V[k] = v_node[k] * segs[out_s].u;
            } else {
                const Vec3 chord = segs[out_s].p1 - segs[in_s].p0;
                V[k] = (chord.norm() > 1e-6) ? Vec3(v_node[k] * chord.normalized()) : Vec3::Zero();
            }
        } else if (has_out && segs[out_s].L >= 1e-6) {
            V[k] = v_node[k] * segs[out_s].u;
        } else if (has_in && segs[in_s].L >= 1e-6) {
            V[k] = v_node[k] * segs[in_s].u;
        }
    }

    WaypointPlan out;
    out.initial_pos = segs.front().p0;
    out.initial_vel = V.front();
    out.loop = closed;

    for (std::size_t k = 0; k < S; ++k) {
        const SegDesc& s = segs[k];
        if (s.dwell > 1e-6) {
            Control h = makeHold(s.dwell, s.spin_rate);
            out.controls.push_back(h);
            out.cycle_duration += h.duration;
        }

        FittedSegmentInfo info;
        info.segment_index = static_cast<int>(k);
        info.from_point = s.from_orig;
        info.to_point = s.to_orig;
        info.is_return = s.is_return;
        info.constraint = constraintName(s.seg_type);
        info.length = s.L;

        if (s.L < 1e-6) {
            info.note = "零长度段（跳过）";
            out.segments.push_back(info);
            continue;
        }

        const Vec3& V0 = V[k];
        const Vec3& V1 = V[(k + 1) % N];
        const double v0 = V0.dot(s.u);
        const double v1 = V1.dot(s.u);
        info.v_start = V0.norm();
        info.v_end = V1.norm();

        const double def_v = std::max(0.1, s.speed_hint > 0.0 ? s.speed_hint : cfg.default_speed);
        const double def_a = std::max(0.1, s.accel_hint > 0.0 ? s.accel_hint : cfg.default_accel);

        if (s.seg_type == SegmentConstraint::BurstStop) {
            const double vm = std::max(0.1, s.target_speed > 0.0 ? s.target_speed : def_v);
            const double am = std::max(0.1, (s.has_target_accel && std::abs(s.target_accel) > 1e-6)
                                                ? std::abs(s.target_accel)
                                                : def_a);
            double dur = 0.0, vp = 0.0;
            emitTrapezoidControls(s.u, s.L, vm, am, s.spin_rate, out.controls, dur, vp);
            out.cycle_duration += dur;
            info.duration = dur;
            info.v_peak = vp;
            info.a_fitted = am;
            info.adjusted = (vp < vm - 1e-3);
            info.note = info.adjusted
                            ? ("距离受限，峰值降至 " + fmtNum(vp) + " m/s")
                            : ("急启急停 (" + fmtNum(am, 1) + " m/s², 峰值 " + fmtNum(vp) + " m/s)");
        } else if (s.seg_type == SegmentConstraint::ConstVel) {
            const double vc = const_vel_target(s);
            const double a_lim = std::max(0.1, (s.has_target_accel && std::abs(s.target_accel) > 1e-6)
                                                   ? std::abs(s.target_accel)
                                                   : def_a);
            if (std::abs(v0 - vc) < 1e-4 && std::abs(v1 - vc) < 1e-4) {
                const double dur = s.L / vc;
                Control c;
                c.omni = true;
                c.world_accel = Vec3::Zero();
                c.spin_rate = s.spin_rate;
                c.duration = dur;
                out.controls.push_back(c);
                out.cycle_duration += dur;
                info.duration = dur;
                info.v_peak = vc;
                info.a_fitted = 0.0;
                info.note = "精确匀速 " + fmtNum(vc) + " m/s";
            } else {
                const double d_in = std::abs(vc * vc - v0 * v0) / (2.0 * a_lim);
                const double d_out = std::abs(v1 * v1 - vc * vc) / (2.0 * a_lim);
                if (d_in + d_out <= s.L + 1e-9) {
                    const double d_cruise = std::max(0.0, s.L - d_in - d_out);
                    double dur = 0.0;
                    if (d_in > 1e-6) {
                        const double t_in = std::abs(vc - v0) / a_lim;
                        Control ci;
                        ci.omni = true;
                        ci.world_accel = ((vc >= v0) ? a_lim : -a_lim) * s.u;
                        ci.spin_rate = s.spin_rate;
                        ci.duration = t_in;
                        out.controls.push_back(ci);
                        dur += t_in;
                    }
                    if (d_cruise > 1e-6) {
                        const double t_cr = d_cruise / vc;
                        Control cc;
                        cc.omni = true;
                        cc.world_accel = Vec3::Zero();
                        cc.spin_rate = s.spin_rate;
                        cc.duration = t_cr;
                        out.controls.push_back(cc);
                        dur += t_cr;
                    }
                    if (d_out > 1e-6) {
                        const double t_out = std::abs(v1 - vc) / a_lim;
                        Control co;
                        co.omni = true;
                        co.world_accel = ((v1 >= vc) ? a_lim : -a_lim) * s.u;
                        co.spin_rate = s.spin_rate;
                        co.duration = t_out;
                        out.controls.push_back(co);
                        dur += t_out;
                    }
                    out.cycle_duration += dur;
                    info.duration = dur;
                    info.v_peak = std::max({v0, vc, v1});
                    info.a_fitted = (d_in > 1e-6 || d_out > 1e-6) ? a_lim : 0.0;
                    info.note = "定速 " + fmtNum(vc) + " m/s（含起止加减速过渡）";
                } else if (std::abs(v1 * v1 - v0 * v0) <= 2.0 * a_lim * s.L + 1e-9) {
                    const double v_mid_sq = (vc >= std::min(v0, v1))
                                                ? (0.5 * (v0 * v0 + v1 * v1) + a_lim * s.L)
                                                : (0.5 * (v0 * v0 + v1 * v1) - a_lim * s.L);
                    if (v_mid_sq >= 0.0) {
                        const double v_mid = std::sqrt(v_mid_sq);
                        const double t1 = std::abs(v_mid - v0) / a_lim;
                        const double t2 = std::abs(v1 - v_mid) / a_lim;
                        double dur = 0.0;
                        if (t1 > 1e-6) {
                            Control c1;
                            c1.omni = true;
                            c1.world_accel = ((v_mid >= v0) ? a_lim : -a_lim) * s.u;
                            c1.spin_rate = s.spin_rate;
                            c1.duration = t1;
                            out.controls.push_back(c1);
                            dur += t1;
                        }
                        if (t2 > 1e-6) {
                            Control c2;
                            c2.omni = true;
                            c2.world_accel = ((v1 >= v_mid) ? a_lim : -a_lim) * s.u;
                            c2.spin_rate = s.spin_rate;
                            c2.duration = t2;
                            out.controls.push_back(c2);
                            dur += t2;
                        }
                        out.cycle_duration += dur;
                        info.duration = dur;
                        info.v_peak = std::max({v0, v_mid, v1});
                        info.a_fitted = a_lim;
                        info.adjusted = true;
                        info.note = "距离不足以达 " + fmtNum(vc) + "，三角过渡峰值 " + fmtNum(v_mid);
                    } else {
                        const double a_eff = (v1 * v1 - v0 * v0) / (2.0 * s.L);
                        const double dur = (2.0 * s.L) / std::max(1e-4, v0 + v1);
                        Control c;
                        c.omni = true;
                        c.world_accel = a_eff * s.u;
                        c.spin_rate = s.spin_rate;
                        c.duration = dur;
                        out.controls.push_back(c);
                        out.cycle_duration += dur;
                        info.duration = dur;
                        info.v_peak = std::max(v0, v1);
                        info.a_fitted = a_eff;
                        info.adjusted = true;
                        info.note = "单段匀变速过渡 a=" + fmtNum(a_eff);
                    }
                } else {
                    const double a_eff = (v1 * v1 - v0 * v0) / (2.0 * s.L);
                    const double dur = (2.0 * s.L) / std::max(1e-4, v0 + v1);
                    Control c;
                    c.omni = true;
                    c.world_accel = a_eff * s.u;
                    c.spin_rate = s.spin_rate;
                    c.duration = dur;
                    out.controls.push_back(c);
                    out.cycle_duration += dur;
                    info.duration = dur;
                    info.v_peak = std::max(v0, v1);
                    info.a_fitted = a_eff;
                    info.adjusted = true;
                    info.note = "首尾速差大，自动调整为 a=" + fmtNum(a_eff) + " m/s²";
                }
            }
        } else if (s.seg_type == SegmentConstraint::ConstAccel) {
            const double ac = s.has_target_accel ? s.target_accel : def_a;
            if (v0 < 1e-6 && v1 < 1e-6) {
                const double am = std::max(0.1, std::abs(ac));
                const double t_acc = std::sqrt(s.L / am);
                Control c1;
                c1.omni = true;
                c1.world_accel = am * s.u;
                c1.spin_rate = s.spin_rate;
                c1.duration = t_acc;
                out.controls.push_back(c1);

                Control c2;
                c2.omni = true;
                c2.world_accel = -am * s.u;
                c2.spin_rate = s.spin_rate;
                c2.duration = t_acc;
                out.controls.push_back(c2);

                const double dur = 2.0 * t_acc;
                out.cycle_duration += dur;
                info.duration = dur;
                info.v_peak = am * t_acc;
                info.a_fitted = am;
                info.adjusted = true;
                info.note = "两端0速，自动拟合对称加减速 ±" + fmtNum(am) + " m/s²";
            } else {
                const double a_eff = (v1 * v1 - v0 * v0) / (2.0 * s.L);
                const double dur = (2.0 * s.L) / std::max(1e-4, v0 + v1);
                Control c;
                c.omni = true;
                c.world_accel = a_eff * s.u;
                c.spin_rate = s.spin_rate;
                c.duration = dur;
                out.controls.push_back(c);
                out.cycle_duration += dur;
                info.duration = dur;
                info.v_peak = std::max(v0, v1);
                info.a_fitted = a_eff;
                info.adjusted = (std::abs(a_eff - ac) > 0.05);
                info.note = info.adjusted
                                ? ("端速约束冲突，加速度调整为 " + fmtNum(a_eff) + " m/s²")
                                : ("匀变速 a=" + fmtNum(a_eff) + " m/s² (" + fmtNum(v0) + "→" + fmtNum(v1) + ")");
            }
        } else {
            const bool collinear = ((V0 - v0 * s.u).norm() < 1e-5) &&
                                   ((V1 - v1 * s.u).norm() < 1e-5) &&
                                   (v0 >= -1e-6) && (v1 >= -1e-6);
            if (V0.norm() < 1e-6 && V1.norm() < 1e-6) {
                double dur = 0.0, vp = 0.0;
                emitTrapezoidControls(s.u, s.L, def_v, def_a, s.spin_rate, out.controls, dur, vp);
                out.cycle_duration += dur;
                info.duration = dur;
                info.v_peak = vp;
                info.a_fitted = def_a;
                info.note = "自动拟合梯形加减速 (" + fmtNum(vp) + " m/s)";
            } else if (collinear) {
                const double a_fit = (v1 * v1 - v0 * v0) / (2.0 * s.L);
                const double dur = (2.0 * s.L) / std::max(1e-4, v0 + v1);
                Control c;
                c.omni = true;
                c.world_accel = a_fit * s.u;
                c.spin_rate = s.spin_rate;
                c.duration = dur;
                out.controls.push_back(c);
                out.cycle_duration += dur;
                info.duration = dur;
                info.v_peak = std::max(v0, v1);
                info.a_fitted = a_fit;
                info.adjusted = (std::abs(a_fit) > 1.05 * def_a);
                if (std::abs(a_fit) < 0.05) {
                    info.note = "自动拟合匀速 " + fmtNum(0.5 * (v0 + v1)) + " m/s";
                } else {
                    info.note = (info.adjusted ? "自动拟合高G变加速 a=" : "自动拟合匀变速 a=") +
                                fmtNum(a_fit) + " m/s²";
                }
            } else {
                const double v_avg = 0.5 * (V0.norm() + V1.norm());
                double T_base = std::max(0.2, s.L / std::max(0.3, v_avg > 0.2 ? v_avg : def_v));
                if (V0.norm() < 1e-6 || V1.norm() < 1e-6) T_base *= 1.2;

                const Vec3 dp = s.p1 - s.p0;
                double T = T_base;
                Vec3 a0 = Vec3::Zero();
                Vec3 j = Vec3::Zero();
                double vp = 0.0;
                double ap = 0.0;
                double jp = 0.0;

                auto eval_hermite = [&](double cand_T, Vec3& out_a0, Vec3& out_j, double& out_vp, double& out_ap) {
                    out_a0 = 6.0 * dp / (cand_T * cand_T) - 2.0 * (2.0 * V0 + V1) / cand_T;
                    out_j = -12.0 * dp / (cand_T * cand_T * cand_T) + 6.0 * (V0 + V1) / (cand_T * cand_T);
                    out_vp = std::max(V0.norm(), V1.norm());
                    out_ap = std::max(out_a0.norm(), (out_a0 + out_j * cand_T).norm());
                    for (int q = 1; q < 16; ++q) {
                        const double tau = cand_T * (static_cast<double>(q) / 16.0);
                        const Vec3 vt = V0 + out_a0 * tau + 0.5 * out_j * tau * tau;
                        const Vec3 at = out_a0 + out_j * tau;
                        out_vp = std::max(out_vp, vt.norm());
                        out_ap = std::max(out_ap, at.norm());
                    }
                };

                if (hasAnyLimit(cfg)) {
                    double best_viol = 1e18;
                    double best_pen = 1e18;
                    for (double scale : {1.0, 1.12, 1.25, 1.38, 1.50, 0.90}) {
                        const double cand_T = std::max(0.15, T_base * scale);
                        Vec3 ca0, cj;
                        double cvp = 0.0, cap = 0.0;
                        eval_hermite(cand_T, ca0, cj, cvp, cap);
                        const double cjp = cj.norm();
                        const double viol = segmentViolation(cfg, cvp, cap, cjp);
                        const double pen = std::abs(scale - 1.0);
                        if (viol + 1e-9 < best_viol || (std::abs(viol - best_viol) <= 1e-9 && pen < best_pen)) {
                            best_viol = viol;
                            best_pen = pen;
                            T = cand_T;
                            a0 = ca0;
                            j = cj;
                            vp = cvp;
                            ap = cap;
                            jp = cjp;
                        }
                    }
                } else {
                    eval_hermite(T, a0, j, vp, ap);
                    jp = j.norm();
                }

                Control c;
                c.omni = true;
                c.world_accel = a0;
                c.world_jerk = j;
                c.spin_rate = s.spin_rate;
                c.duration = T;
                out.controls.push_back(c);
                out.cycle_duration += T;

                info.duration = T;
                info.v_peak = vp;
                info.a_fitted = ap;
                info.j_fitted = jp;
                info.adjusted = (ap > 1.25 * def_a);
                info.note = "自动拟合平滑转弯 (峰值 a=" + fmtNum(ap) + " m/s²)";
            }
        }
        out.segments.push_back(info);
    }

    if (!closed) {
        const Waypoint& last = cfg.points.back();
        const double spin = effectiveSpin(last, cfg);
        if (last.dwell > 1e-6) {
            Control h = makeHold(last.dwell, spin);
            out.controls.push_back(h);
            out.cycle_duration += h.duration;
        }
        out.controls.push_back(makeHold(1e6, spin));
    }

    return out;
}

WaypointPlan buildWaypointPlanRaw(const WaypointConfig& cfg) {
    if (cfg.points.size() < 2) {
        throw std::runtime_error("[waypoint] 至少需要 2 个航点");
    }

    if (cfg.mode == WaypointMode::Profile) {
        WaypointPlan out = buildProfilePlan(cfg);
        stampPlanLimits(cfg, out);
        return out;
    }

    const std::size_t orig_m = cfg.points.size();
    std::vector<int> orig_idx;
    const std::vector<Waypoint> seq = buildSequence(cfg, &orig_idx);
    const std::size_t n = seq.size();
    const bool closed = (cfg.loop_mode != WaypointLoopMode::Once);
    const std::size_t seg_count = closed ? n : (n - 1);

    WaypointPlan out;
    out.initial_pos = seq.front().pos;
    out.initial_vel = Vec3::Zero();
    out.loop = closed;

    if (cfg.mode == WaypointMode::Trapezoid) {
        for (std::size_t k = 0; k < seg_count; ++k) {
            const Waypoint& a = seq[k];
            const Waypoint& b = seq[(k + 1) % n];
            const double spin = effectiveSpin(a, cfg);

            if (a.dwell > 1e-6) {
                Control h = makeHold(a.dwell, spin);
                out.controls.push_back(h);
                out.cycle_duration += h.duration;
            }

            const Vec3 d = b.pos - a.pos;
            const double L = d.norm();
            double dur = 0.0, vp = 0.0;
            const double v_max = effectiveSpeed(a, cfg);
            const double a_max = effectiveAccel(a, cfg);
            if (L >= 1e-6) {
                const Vec3 u = d / L;
                emitTrapezoidControls(u, L, v_max, a_max, spin, out.controls, dur, vp);
                out.cycle_duration += dur;
            }

            FittedSegmentInfo info;
            info.segment_index = static_cast<int>(k);
            info.from_point = orig_idx[k];
            info.to_point = orig_idx[(k + 1) % n];
            info.is_return = (cfg.loop_mode == WaypointLoopMode::PingPong && k + 1 >= orig_m);
            info.constraint = "trapezoid";
            info.length = L;
            info.duration = dur;
            info.v_peak = vp;
            info.a_fitted = (L >= 1e-6) ? a_max : 0.0;
            out.segments.push_back(info);
        }

        if (!closed) {
            const Waypoint& last = seq.back();
            const double spin = effectiveSpin(last, cfg);
            if (last.dwell > 1e-6) {
                Control h = makeHold(last.dwell, spin);
                out.controls.push_back(h);
                out.cycle_duration += h.duration;
            }
            out.controls.push_back(makeHold(1e6, spin));
        }
        stampPlanLimits(cfg, out);
        return out;
    }

    // ---- Spline 模式（精确三次 Hermite / Catmull-Rom） ----
    std::vector<double> T_nom(seg_count, 0.0);
    std::vector<double> L_seg(seg_count, 0.0);
    for (std::size_t k = 0; k < seg_count; ++k) {
        const Waypoint& a = seq[k];
        const Waypoint& b = seq[(k + 1) % n];
        const double L = (b.pos - a.pos).norm();
        L_seg[k] = L;
        if (L >= 1e-6) {
            const double v_seg = std::max(0.2, effectiveSpeed(a, cfg));
            T_nom[k] = std::max(0.15, L / v_seg);
        }
    }

    std::vector<Vec3> V(n, Vec3::Zero());
    for (std::size_t k = 0; k < n; ++k) {
        if (seq[k].dwell > 1e-6) continue;
        if (!closed && (k == 0 || k == n - 1)) continue;
        if (cfg.loop_mode == WaypointLoopMode::PingPong && (k == 0 || k == orig_m - 1)) continue;

        const std::size_t prev_node = (k + n - 1) % n;
        const std::size_t next_node = (k + 1) % n;
        const std::size_t prev_seg = (k + seg_count - 1) % seg_count;
        const std::size_t next_seg = k % seg_count;
        if (L_seg[prev_seg] < 1e-6 || L_seg[next_seg] < 1e-6) continue;

        const double dt_span = std::max(0.1, T_nom[prev_seg] + T_nom[next_seg]);
        Vec3 tang = (seq[next_node].pos - seq[prev_node].pos) / dt_span;
        const double v_node = std::max(0.2, effectiveSpeed(seq[k], cfg));
        const double v_cap = 1.35 * v_node;
        const double v_norm = tang.norm();
        if (v_norm > v_cap) tang *= (v_cap / v_norm);
        V[k] = tang;
    }

    out.initial_vel = V.front();

    for (std::size_t k = 0; k < seg_count; ++k) {
        const Waypoint& a = seq[k];
        const Waypoint& b = seq[(k + 1) % n];
        const double spin = effectiveSpin(a, cfg);

        if (a.dwell > 1e-6) {
            Control h = makeHold(a.dwell, spin);
            out.controls.push_back(h);
            out.cycle_duration += h.duration;
        }

        FittedSegmentInfo info;
        info.segment_index = static_cast<int>(k);
        info.from_point = orig_idx[k];
        info.to_point = orig_idx[(k + 1) % n];
        info.is_return = (cfg.loop_mode == WaypointLoopMode::PingPong && k + 1 >= orig_m);
        info.constraint = "spline";
        info.length = L_seg[k];

        if (L_seg[k] < 1e-6) {
            out.segments.push_back(info);
            continue;
        }

        const Vec3& p0 = a.pos;
        const Vec3& p1 = b.pos;
        const Vec3& v0 = V[k];
        const Vec3& v1 = V[(k + 1) % n];

        double T = T_nom[k];
        if (v0.norm() < 1e-6 || v1.norm() < 1e-6) {
            T *= 1.2;
        }

        const Vec3 dp = p1 - p0;
        const Vec3 a0 = 6.0 * dp / (T * T) - 2.0 * (2.0 * v0 + v1) / T;
        const Vec3 j = -12.0 * dp / (T * T * T) + 6.0 * (v0 + v1) / (T * T);

        Control c;
        c.omni = true;
        c.world_accel = a0;
        c.world_jerk = j;
        c.spin_rate = spin;
        c.duration = T;
        out.controls.push_back(c);
        out.cycle_duration += T;

        double vp = std::max(v0.norm(), v1.norm());
        double ap = std::max(a0.norm(), (a0 + j * T).norm());
        for (int q = 1; q < 16; ++q) {
            const double tau = T * (static_cast<double>(q) / 16.0);
            vp = std::max(vp, (v0 + a0 * tau + 0.5 * j * tau * tau).norm());
            ap = std::max(ap, (a0 + j * tau).norm());
        }
        info.duration = T;
        info.v_start = v0.norm();
        info.v_end = v1.norm();
        info.v_peak = vp;
        info.a_fitted = ap;
        info.j_fitted = j.norm();
        out.segments.push_back(info);
    }

    if (!closed) {
        const Waypoint& last = seq.back();
        const double spin = effectiveSpin(last, cfg);
        if (last.dwell > 1e-6) {
            Control h = makeHold(last.dwell, spin);
            out.controls.push_back(h);
            out.cycle_duration += h.duration;
        }
        out.controls.push_back(makeHold(1e6, spin));
    }

    stampPlanLimits(cfg, out);
    return out;
}

}  // namespace

bool constrainWaypointPositions(WaypointConfig& cfg, double* out_max_shift) {
    if (out_max_shift) *out_max_shift = 0.0;
    const std::size_t M = cfg.points.size();
    if (!hasAnyLimit(cfg) || M < 2) {
        return true;
    }

    std::vector<Vec3> orig_pts;
    orig_pts.reserve(M);
    for (const auto& pt : cfg.points) orig_pts.push_back(pt.pos);

    auto eval_total_viol = [&](const WaypointConfig& c, WaypointPlan& out_plan) {
        out_plan = buildWaypointPlanRaw(c);
        double viol = 0.0;
        for (const auto& s : out_plan.segments) {
            viol += segmentViolation(c, s.v_peak, s.a_fitted, s.j_fitted);
            if (s.length < 0.05) viol += (0.05 - s.length) * 10.0;
        }
        return viol;
    };

    WaypointPlan cur;
    double cur_viol = eval_total_viol(cfg, cur);

    for (int iter = 0; iter < 40 && cur_viol > 1e-6; ++iter) {
        std::vector<Vec3> disp(M, Vec3::Zero());
        std::vector<bool> active_v(M, false);

        for (const auto& s : cur.segments) {
            if (s.is_return || !s.limit_violated) continue;
            const std::size_t i = static_cast<std::size_t>(s.from_point);
            const std::size_t j = static_cast<std::size_t>(s.to_point);
            if (i >= M || j >= M) continue;
            active_v[i] = true;
            active_v[j] = true;

            Vec3 d = cfg.points[j].pos - cfg.points[i].pos;
            d.z() = 0.0;
            const double L = d.norm();
            const Vec3 u = (L > 1e-6) ? Vec3(d / L) : Vec3::UnitX();

            const double a_over = (cfg.max_accel > 0.0) ? std::max(0.0, std::abs(s.a_fitted) - cfg.max_accel - 1e-3) : 0.0;
            const double j_over = (cfg.max_jerk > 0.0) ? std::max(0.0, s.j_fitted - cfg.max_jerk - 1e-3) : 0.0;
            const double v_over = (cfg.max_speed > 0.0) ? std::max(0.0, s.v_peak - cfg.max_speed - 1e-3) : 0.0;

            if (s.constraint == "const_accel" && v_over > 0.0) {
                const double ac = std::max(0.1, std::abs(s.a_fitted));
                const double v_lim2 = cfg.max_speed * cfg.max_speed;
                const double L_target = (s.a_fitted >= 0.0)
                                            ? std::max(0.1, (v_lim2 - s.v_start * s.v_start) / (2.0 * ac)) * 0.992
                                            : std::max(0.1, (v_lim2 - s.v_end * s.v_end) / (2.0 * ac)) * 0.992;
                if (L > L_target) {
                    const double delta = 0.75 * (L - L_target);
                    const double wi = (i == 0 && cfg.loop_mode != WaypointLoopMode::Loop) ? 0.15 : 0.5;
                    const double wj = 1.0 - wi;
                    disp[i] += wi * delta * u;
                    disp[j] -= wj * delta * u;
                }
            } else if (a_over > 0.0 || j_over > 0.0) {
                double L_need = L;
                if (s.j_fitted > 1e-3) {
                    const double sa = (cfg.max_accel > 0.0 && std::abs(s.a_fitted) > cfg.max_accel)
                                          ? (std::abs(s.a_fitted) / cfg.max_accel)
                                          : 1.0;
                    const double sj = (cfg.max_jerk > 0.0 && s.j_fitted > cfg.max_jerk)
                                          ? std::sqrt(s.j_fitted / cfg.max_jerk)
                                          : 1.0;
                    L_need = L * std::min(1.35, std::max(sa, sj) * 1.03);
                } else {
                    const double a_lim = std::max(0.1, cfg.max_accel > 0.0 ? cfg.max_accel : cfg.default_accel);
                    L_need = std::abs(s.v_end * s.v_end - s.v_start * s.v_start) / (2.0 * a_lim) * 1.015;
                    if (L_need <= L + 1e-3) L_need = L * 1.15;
                }
                const double delta = std::min(0.8, std::max(0.02, 0.75 * (L_need - L)));
                disp[i] -= 0.5 * delta * u;
                disp[j] += 0.5 * delta * u;
            } else if ((s.constraint == "auto" || s.constraint == "spline") && v_over > 0.0) {
                const double delta = std::min(0.6, 0.4 * L * (s.v_peak / cfg.max_speed - 1.0));
                disp[i] -= 0.5 * delta * u;
                disp[j] += 0.5 * delta * u;
            }
        }

        bool accepted = false;
        for (double alpha : {1.0, 0.5, 0.25}) {
            WaypointConfig cand = cfg;
            for (std::size_t k = 0; k < M; ++k) {
                cand.points[k].pos += alpha * disp[k];
            }
            WaypointPlan cand_plan;
            const double cand_viol = eval_total_viol(cand, cand_plan);
            if (cand_viol + 1e-9 < cur_viol) {
                cfg = std::move(cand);
                cur = std::move(cand_plan);
                cur_viol = cand_viol;
                accepted = true;
                break;
            }
        }

        if (!accepted) {
            bool coord_improved = false;
            static constexpr double kDx[8] = {1, -1, 0, 0, 0.7071, 0.7071, -0.7071, -0.7071};
            static constexpr double kDy[8] = {0, 0, 1, -1, 0.7071, -0.7071, 0.7071, -0.7071};
            for (double step : {0.35, 0.12, 0.04}) {
                for (std::size_t v = 0; v < M; ++v) {
                    if (!active_v[v]) continue;
                    double best_v = cur_viol;
                    Vec3 best_p = cfg.points[v].pos;
                    for (int dir = 0; dir < 8; ++dir) {
                        WaypointConfig cand = cfg;
                        cand.points[v].pos.x() += step * kDx[dir];
                        cand.points[v].pos.y() += step * kDy[dir];
                        WaypointPlan cp;
                        const double cv = eval_total_viol(cand, cp);
                        if (cv + 1e-9 < best_v) {
                            best_v = cv;
                            best_p = cand.points[v].pos;
                        }
                    }
                    if (best_v + 1e-9 < cur_viol) {
                        cfg.points[v].pos = best_p;
                        cur_viol = eval_total_viol(cfg, cur);
                        coord_improved = true;
                    }
                }
            }
            if (!coord_improved) break;
        }
    }

    if (out_max_shift) {
        double ms = 0.0;
        for (std::size_t k = 0; k < M; ++k) {
            ms = std::max(ms, (cfg.points[k].pos - orig_pts[k]).norm());
        }
        *out_max_shift = ms;
    }

    return buildWaypointPlanRaw(cfg).limits_satisfied;
}

WaypointPlan buildWaypointPlan(const WaypointConfig& cfg) {
    if (cfg.points.size() < 2) {
        throw std::runtime_error("[waypoint] 至少需要 2 个航点");
    }
    if (cfg.constrain_positions && hasAnyLimit(cfg)) {
        WaypointConfig adj = cfg;
        double shift = 0.0;
        constrainWaypointPositions(adj, &shift);
        WaypointPlan wp = buildWaypointPlanRaw(adj);
        wp.max_position_shift = shift;
        return wp;
    }
    return buildWaypointPlanRaw(cfg);
}

}  // namespace sim

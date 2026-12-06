#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include "sim/config.hpp"
#include "sim/core/paths.hpp"
#include "sim/sensing/sensor.hpp"
#include "sim/simulator.hpp"
#include "tasks/auto_aim/imm_filter.hpp"
#include "tools/extended_kalman_filter.hpp"
#include "tools/math_tools.hpp"

namespace {

struct Params {
    std::string sim_path;
    std::string scenario = "cruise_burst";
    std::string sensor_mode = "auto";  // auto | pnp | gaussian
    double duration = -1.0;
    double eval_start = -1.0;
    double pixel_sigma = -1.0;
    int colored_noise = -1;  // -1: YAML, 0: off, 1: on
    int optimize_yaw = -1;   // -1: YAML, 0: off, 1: on
    int seed = -1;

    double r_yaw = 5.0e-5;
    double r_dist_base = 4.0e-2;
    double r_angle_base = 2.0e-2;
    double r_lik_yaw = 1.0e-4;
    double r_lik_dist = 4.0e-4;
    double q_cv_base = 15.0;
    double q_yaw = 120.0;
    double q_cv = 1.2;
    double q_jerk = 150.0;
    double q_yaw_ca = 120.0;
    double q_xyz_high = -1.0;
    double ca_tau = 0.50;
    double ca_tau_pred = 0.28;
    double pi_cv = 0.98;
    double pi_ca = 0.96;
    double mu_cv = 0.6;
    double p0_accel = 25.0;
    double huber_k = 2.8;
    double accel_retention = 0.0;
    double lead_ms = 120.0;
    bool use_lik_r = false;
};

struct TruthPoint {
    double t = 0.0;
    Eigen::Vector3d c_true = Eigen::Vector3d::Zero();
    Eigen::Vector3d v_true = Eigen::Vector3d::Zero();
    Eigen::Vector3d a_true = Eigen::Vector3d::Zero();
};

struct ObsFrame {
    double t = 0.0;
    Eigen::Vector3d c_true = Eigen::Vector3d::Zero();
    Eigen::Vector3d v_true = Eigen::Vector3d::Zero();
    Eigen::Vector3d a_true = Eigen::Vector3d::Zero();
    int plate_id = 0;
    Eigen::Vector3d obs_xyz = Eigen::Vector3d::Zero();
    double obs_yaw = 0.0;
};

struct EvalFrame {
    double t = 0.0;
    Eigen::Vector3d c_true = Eigen::Vector3d::Zero();
    Eigen::Vector3d c_true_lead = Eigen::Vector3d::Zero();
    Eigen::Vector3d v_true = Eigen::Vector3d::Zero();
    Eigen::Vector3d a_true = Eigen::Vector3d::Zero();
    Eigen::Vector3d obs_xyz = Eigen::Vector3d::Zero();
    Eigen::Vector3d c_cv = Eigen::Vector3d::Zero();
    Eigen::Vector3d c_imm = Eigen::Vector3d::Zero();
    Eigen::Vector3d c_p_cv = Eigen::Vector3d::Zero();
    Eigen::Vector3d c_p_imm = Eigen::Vector3d::Zero();
    Eigen::Vector3d v_cv = Eigen::Vector3d::Zero();
    Eigen::Vector3d v_imm = Eigen::Vector3d::Zero();
    Eigen::Vector3d a_imm = Eigen::Vector3d::Zero();
    Eigen::Vector3d a_ca = Eigen::Vector3d::Zero();
    double mu_cv = 0.0;
    double mu_ca = 0.0;
    double mu_agile = 0.0;
    double err3d_cv = 0.0;
    double err3d_imm = 0.0;
};

inline double finiteOrZero(double v) { return std::isfinite(v) ? v : 0.0; }

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        if (c == '"' || c == '\\') out.push_back('\\');
        else if (c == '\n') { out += "\\n"; continue; }
        else if (c == '\r') continue;
        else if (c == '\t') { out += "\\t"; continue; }
        out.push_back(c);
    }
    return out;
}

std::string resolveScenarioPath(const Params& p) {
    if (!p.sim_path.empty()) return sim::resolvePath(p.sim_path);
    const std::string& sc = p.scenario;
    if (sc == "cruise_burst" || sc == "limit_4ms2" || sc == "limit_spin" ||
        sc == "short_burst" || sc == "fold") {
        return sim::resolvePath("configs/sim/rm_omni_" + sc + ".yaml");
    }
    const std::string cand = sim::resolvePath("configs/sim/" + sc + ".yaml");
    if (std::filesystem::exists(cand)) return cand;
    return sim::resolvePath(sc);
}

Eigen::Vector3d interpolateLeadTruth(const std::vector<TruthPoint>& truth, double target_t) {
    if (truth.empty()) return Eigen::Vector3d::Zero();
    if (target_t <= truth.front().t) return truth.front().c_true;
    if (target_t >= truth.back().t) return truth.back().c_true;

    auto it = std::lower_bound(
        truth.begin(), truth.end(), target_t,
        [](const TruthPoint& a, double t) { return a.t < t; });
    if (it == truth.begin()) return it->c_true;
    const TruthPoint& b = *it;
    const TruthPoint& a = *(it - 1);
    const double dt = b.t - a.t;
    if (dt <= 1e-12) return b.c_true;
    const double alpha = std::clamp((target_t - a.t) / dt, 0.0, 1.0);
    return a.c_true + alpha * (b.c_true - a.c_true);
}

Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd& x, int id, int armor_num) {
    const double angle = tools::limit_rad(x[6] + id * 2.0 * M_PI / armor_num);
    const bool use_lh = (armor_num == 4) && (id == 1 || id == 3);
    const double r = use_lh ? (x[8] + x[9]) : x[8];
    const double az = use_lh ? (x[4] + x[10]) : x[4];
    return {x[0] - r * std::cos(angle), x[2] - r * std::sin(angle), az};
}

Eigen::MatrixXd h_jacobian(const Eigen::VectorXd& x, int id, int armor_num) {
    const double angle = tools::limit_rad(x[6] + id * 2.0 * M_PI / armor_num);
    const bool use_lh = (armor_num == 4) && (id == 1 || id == 3);
    const double r = use_lh ? (x[8] + x[9]) : x[8];
    const double dx_da = r * std::sin(angle), dy_da = -r * std::cos(angle);
    const double dx_dr = -std::cos(angle), dy_dr = -std::sin(angle);
    const double dx_dl = use_lh ? -std::cos(angle) : 0.0;
    const double dy_dl = use_lh ? -std::sin(angle) : 0.0;
    const double dz_dh = use_lh ? 1.0 : 0.0;
    Eigen::MatrixXd H_xyza = Eigen::MatrixXd::Zero(4, 11);
    H_xyza << 1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, dx_dl, 0,
              0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, dy_dl, 0,
              0, 0, 0, 0, 1, 0,     0, 0,     0,     0, dz_dh,
              0, 0, 0, 0, 0, 0,     1, 0,     0,     0, 0;
    Eigen::MatrixXd H_ypd = tools::xyz2ypd_jacobian(h_armor_xyz(x, id, armor_num));
    Eigen::MatrixXd H_ypda = Eigen::MatrixXd::Zero(4, 4);
    H_ypda.topLeftCorner<3, 3>() = H_ypd;
    H_ypda(3, 3) = 1.0;
    return H_ypda * H_xyza;
}

// 与 auto_aim_ target.cpp 一致的装甲板匹配代价（横向物理误差 + 背面剔除）
int match_armor_id(const Eigen::VectorXd& x, const Eigen::Vector3d& obs_xyz, double obs_yaw, int armor_num) {
    const Eigen::Vector3d obs_ypd = tools::xyz2ypd(obs_xyz);
    std::vector<std::pair<double, int>> dists;
    dists.reserve(static_cast<std::size_t>(armor_num));
    for (int i = 0; i < armor_num; ++i) {
        dists.push_back({h_armor_xyz(x, i, armor_num).norm(), i});
    }
    std::sort(dists.begin(), dists.end());

    const double center_azim = std::atan2(x[2], x[0]);
    int best_id = 0;
    double min_cost = 1e10;
    bool found_front = false;
    const int n_cand = std::min(3, armor_num);
    for (int k = 0; k < n_cand; ++k) {
        const int id = dists[static_cast<std::size_t>(k)].second;
        const double pyaw = tools::limit_rad(x[6] + id * 2.0 * M_PI / armor_num);
        if (k >= 2 && std::abs(tools::limit_rad(pyaw - center_azim)) > 1.75) continue;
        const Eigen::Vector3d ypd = tools::xyz2ypd(h_armor_xyz(x, id, armor_num));
        const double d_bearing = std::hypot(
            tools::limit_rad(obs_ypd[0] - ypd[0]),
            tools::limit_rad(obs_ypd[1] - ypd[1]));
        const double lat_err = ypd[2] * d_bearing;
        const double yaw_err = std::abs(tools::limit_rad(obs_yaw - pyaw));
        const double cost = lat_err / 0.08 + 0.35 * yaw_err;
        if (!found_front || cost < min_cost) {
            min_cost = cost;
            best_id = id;
            found_front = true;
        }
    }
    return best_id;
}

bool parseBoolFlag(const std::string& v) {
    return (v == "1" || v == "true" || v == "True" || v == "TRUE");
}

void printUsage() {
    std::cout << "Usage: imm_sim_runner [--sim <yaml> | --scenario <name>] [options]\n"
              << "  --sim <path>          Sim YAML path (default via --scenario)\n"
              << "  --scenario <name>     cruise_burst | limit_4ms2 | limit_spin | short_burst | fold | <yaml stem>\n"
              << "  --sensor_mode <mode>  auto | pnp | gaussian (default auto)\n"
              << "  --duration <sec>      Simulation duration override\n"
              << "  --eval_start <sec>    Evaluation window start override\n"
              << "  --lead_ms <ms>        Lead prediction time (default 120)\n"
              << "  --pixel_sigma <px>    PnP corner noise std override\n"
              << "  --colored_noise <0|1> Colored noise override\n"
              << "  --optimize_yaw <0|1>  PnP yaw grid refinement override\n"
              << "  --q_xyz_high <val>    >0 enables 3-model CV_agile branch (default -1)\n";
}

void printJsonArr(const char* name, const std::vector<double>& a, bool comma = true) {
    std::printf("\"%s\":[", name);
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (i) std::putchar(',');
        std::printf("%.4f", finiteOrZero(a[i]));
    }
    std::printf("]%s", comma ? "," : "");
}

}  // namespace

int main(int argc, char** argv) {
    Params p;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        if (k == "--help" || k == "-h") {
            printUsage();
            return 0;
        }
        if (i + 1 >= argc) break;
        std::string v = argv[++i];
        if (k == "--sim") p.sim_path = v;
        else if (k == "--scenario") p.scenario = v;
        else if (k == "--sensor_mode") p.sensor_mode = v;
        else if (k == "--duration") p.duration = std::stod(v);
        else if (k == "--eval_start") p.eval_start = std::stod(v);
        else if (k == "--pixel_sigma") p.pixel_sigma = std::stod(v);
        else if (k == "--colored_noise") p.colored_noise = parseBoolFlag(v) ? 1 : 0;
        else if (k == "--optimize_yaw") p.optimize_yaw = parseBoolFlag(v) ? 1 : 0;
        else if (k == "--seed") p.seed = std::stoi(v);
        else if (k == "--r_yaw") p.r_yaw = std::stod(v);
        else if (k == "--r_dist_base") p.r_dist_base = std::stod(v);
        else if (k == "--r_angle_base") p.r_angle_base = std::stod(v);
        else if (k == "--r_lik_yaw") p.r_lik_yaw = std::stod(v);
        else if (k == "--r_lik_dist") p.r_lik_dist = std::stod(v);
        else if (k == "--q_cv_base") p.q_cv_base = std::stod(v);
        else if (k == "--q_yaw") p.q_yaw = std::stod(v);
        else if (k == "--q_cv") p.q_cv = std::stod(v);
        else if (k == "--q_jerk") p.q_jerk = std::stod(v);
        else if (k == "--q_yaw_ca") p.q_yaw_ca = std::stod(v);
        else if (k == "--q_xyz_high") p.q_xyz_high = std::stod(v);
        else if (k == "--ca_tau") p.ca_tau = std::stod(v);
        else if (k == "--ca_tau_pred") p.ca_tau_pred = std::stod(v);
        else if (k == "--pi_cv") p.pi_cv = std::stod(v);
        else if (k == "--pi_ca") p.pi_ca = std::stod(v);
        else if (k == "--mu_cv") p.mu_cv = std::stod(v);
        else if (k == "--p0_accel") p.p0_accel = std::stod(v);
        else if (k == "--huber_k") p.huber_k = std::stod(v);
        else if (k == "--accel_retention") p.accel_retention = std::stod(v);
        else if (k == "--lead_ms") p.lead_ms = std::stod(v);
        else if (k == "--use_lik_r") p.use_lik_r = parseBoolFlag(v);
    }

    try {
        const std::string sim_yaml = resolveScenarioPath(p);
        auto setup = sim::loadSimSetup(sim_yaml);

        const double duration = (p.duration > 0.0)
                                    ? p.duration
                                    : (setup.duration > 0.0 ? setup.duration : 12.0);
        const double eval_start = (p.eval_start >= 0.0)
                                      ? p.eval_start
                                      : (setup.eval_start > 0.0 ? setup.eval_start : std::min(2.0, 0.25 * duration));
        const double lt = std::max(0.0, p.lead_ms / 1000.0);

        setup.sensor.camera.output_in_camera_frame = false;
        if (p.seed >= 0) setup.sensor.seed = static_cast<std::uint64_t>(p.seed);
        if (p.sensor_mode == "pnp") {
            setup.sensor.pnp.enabled = true;
            if (!setup.sensor.camera.enabled) {
                setup.sensor.camera.enabled = true;
                setup.sensor.camera.position = Eigen::Vector3d::Zero();
                setup.sensor.camera.target = setup.initial.p;
                setup.sensor.camera.fov_half_deg = 65.0;
            }
        } else if (p.sensor_mode == "gaussian") {
            setup.sensor.pnp.enabled = false;
        }
        if (p.pixel_sigma >= 0.0) setup.sensor.pnp.pixel_sigma = p.pixel_sigma;
        if (p.colored_noise >= 0) setup.sensor.colored.enabled = (p.colored_noise == 1);
        if (p.optimize_yaw >= 0) setup.sensor.pnp.optimize_yaw = (p.optimize_yaw == 1);

        const Eigen::Vector3d cam_origin =
            setup.sensor.camera.enabled ? setup.sensor.camera.position : Eigen::Vector3d::Zero();

        const double min_interval = [&] {
            if (!setup.sensor.intervals.empty()) {
                return *std::min_element(setup.sensor.intervals.begin(), setup.sensor.intervals.end());
            }
            return std::max(1e-3, setup.sensor.interval - setup.sensor.jitter);
        }();
        const double sim_end = duration + lt + 0.15;
        const std::size_t frame_count = static_cast<std::size_t>(sim_end / min_interval) + 16;
        const std::vector<double> times = sim::makeObservationTimes(setup.sensor, frame_count);

        sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);
        const sim::GaussianSensor sensor(setup.sensor);

        std::vector<TruthPoint> truth_traj;
        truth_traj.reserve(times.size());
        std::vector<ObsFrame> frames;
        frames.reserve(times.size());
        int total_obs_ticks = 0;

        for (std::size_t k = 0; k < times.size(); ++k) {
            const double t = times[k];
            if (t > sim_end + 1e-9) break;
            const sim::RobotTruth tr = sim.advanceTo(t);
            const Eigen::Vector3d c_rel = tr.chassis.p - cam_origin;
            truth_traj.push_back({t, c_rel, tr.chassis.v, tr.chassis.a});

            if (t <= duration + 1e-9) {
                ++total_obs_ticks;
                sim::ObservationTruth anno;
                const sim::Observation obs = sensor.observeAt(tr, t, k, &anno);
                if (obs.valid) {
                    const Eigen::Vector3d obs_rel = obs.p - cam_origin;
                    const double obs_yaw = std::atan2(-obs.n.y(), -obs.n.x());
                    frames.push_back({t, c_rel, tr.chassis.v, tr.chassis.a, anno.armor_index, obs_rel, obs_yaw});
                }
            }
        }

        if (frames.size() < 3) {
            std::printf("{\"error\":\"有效观测帧过少 (%zu)\"}\n", frames.size());
            return 1;
        }

        const int armor_num = std::clamp(setup.geometry.armor_count, 1, 4);
        const int id_offset = frames[0].plate_id;
        const double r0 = 0.20;
        const double y0 = frames[0].obs_yaw;
        Eigen::VectorXd x0(11);
        x0 << frames[0].obs_xyz.x() + r0 * std::cos(y0), 0.0,
              frames[0].obs_xyz.y() + r0 * std::sin(y0), 0.0,
              frames[0].obs_xyz.z(), 0.0, y0, 0.0, r0, 0.0, 0.0;
        Eigen::VectorXd p0(11);
        p0 << 0.25, 16.0, 0.25, 16.0, 0.25, 16.0, 0.4, 200.0, 1.0e-5, 0.04, 0.04;

        auto x_add = [](const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
            Eigen::VectorXd c = a + b;
            c[6] = tools::limit_rad(c[6]);
            return c;
        };
        auto z_sub = [](const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
            Eigen::VectorXd c = a - b;
            c[0] = tools::limit_rad(c[0]);
            c[1] = tools::limit_rad(c[1]);
            c[3] = tools::limit_rad(c[3]);
            return c;
        };

        tools::ExtendedKalmanFilter cv_base(x0, p0.asDiagonal(), x_add);
        auto_aim::CvCaImm imm;
        imm.init(
            x0, p0, p.p0_accel, p.pi_cv, p.pi_ca, p.mu_cv,
            p.ca_tau, p.huber_k, p.accel_retention,
            p.q_xyz_high, p.ca_tau_pred);

        Eigen::VectorXd R_lik_dig(4);
        R_lik_dig << p.r_lik_yaw, p.r_lik_yaw, p.r_lik_dist, 1.0e-4;
        Eigen::MatrixXd R_lik = R_lik_dig.asDiagonal();

        std::vector<EvalFrame> evals;
        evals.reserve(frames.size());
        int mm_cv = 0, mm_imm = 0;

        for (std::size_t i = 1; i < frames.size(); ++i) {
            const double dt = std::max(1e-6, frames[i].t - frames[i - 1].t);
            const auto F = auto_aim::CvCaImm::cv_F(dt);
            cv_base.predict(F, auto_aim::CvCaImm::cv_Q(dt, p.q_cv_base, p.q_yaw), [&](const Eigen::VectorXd& x) {
                Eigen::VectorXd y = F * x;
                y[6] = tools::limit_rad(y[6]);
                return y;
            });
            imm.predict(dt, p.q_cv, p.q_yaw, p.q_jerk, p.q_yaw_ca);

            const int id_cv = match_armor_id(cv_base.x, frames[i].obs_xyz, frames[i].obs_yaw, armor_num);
            const int id_imm = match_armor_id(imm.x(), frames[i].obs_xyz, frames[i].obs_yaw, armor_num);

            const Eigen::Vector3d ypd = tools::xyz2ypd(frames[i].obs_xyz);
            Eigen::VectorXd z(4);
            z << ypd[0], ypd[1], ypd[2], frames[i].obs_yaw;

            // 与 auto_aim_ target.cpp 一致的物理量级 R 公式
            const double center_yaw = std::atan2(frames[i].obs_xyz.y(), frames[i].obs_xyz.x());
            const double delta_angle = tools::limit_rad(frames[i].obs_yaw - center_yaw);
            const double dist = std::max(0.5, ypd[2]);
            const double oblique = std::log(std::abs(delta_angle) + 1.0) + 1.0;
            const double dist_scale = std::max(1.0, (dist / 4.0) * (dist / 4.0));
            const double r_dist = p.r_dist_base * dist_scale * oblique;
            const double r_angle = (p.r_angle_base + std::log(dist + 1.0) / 200.0) * oblique;

            Eigen::VectorXd R_dig(4);
            R_dig << p.r_yaw, p.r_yaw, r_dist, r_angle;
            Eigen::MatrixXd R = R_dig.asDiagonal();

            auto h_cv = [id_cv, armor_num](const Eigen::VectorXd& x) -> Eigen::Vector4d {
                const Eigen::Vector3d xyz = h_armor_xyz(x, id_cv, armor_num);
                const Eigen::Vector3d y = tools::xyz2ypd(xyz);
                return {y[0], y[1], y[2], tools::limit_rad(x[6] + id_cv * 2.0 * M_PI / armor_num)};
            };
            cv_base.update(z, h_jacobian(cv_base.x, id_cv, armor_num), R, h_cv, z_sub);

            auto h_imm = [id_imm, armor_num](const Eigen::VectorXd& x) -> Eigen::Vector4d {
                const Eigen::Vector3d xyz = h_armor_xyz(x, id_imm, armor_num);
                const Eigen::Vector3d y = tools::xyz2ypd(xyz);
                return {y[0], y[1], y[2], tools::limit_rad(x[6] + id_imm * 2.0 * M_PI / armor_num)};
            };
            auto H_imm = [id_imm, armor_num](const Eigen::VectorXd& x) {
                Eigen::MatrixXd Hj = h_jacobian(x, id_imm, armor_num);
                if (Hj.cols() == x.size()) return Hj;
                Eigen::MatrixXd wide = Eigen::MatrixXd::Zero(Hj.rows(), x.size());
                wide.leftCols(Hj.cols()) = Hj;
                return wide;
            };
            imm.update(z, R, H_imm, h_imm, z_sub, p.use_lik_r ? &R_lik : nullptr);

            if (frames[i].t < eval_start) continue;

            if (((id_cv + id_offset) % armor_num) != frames[i].plate_id) mm_cv++;
            if (((id_imm + id_offset) % armor_num) != frames[i].plate_id) mm_imm++;

            const Eigen::Vector3d c_lead_true = interpolateLeadTruth(truth_traj, frames[i].t + lt);

            Eigen::VectorXd px_cv = cv_base.x;
            auto_aim::CvCaImm::extrapolate(px_cv, lt, false, 0.0);
            const Eigen::Vector3d c_cv_lead(px_cv[0], px_cv[2], px_cv[4]);

            const Eigen::VectorXd px_imm = imm.state_at(lt);
            const Eigen::Vector3d c_imm_lead(px_imm[0], px_imm[2], px_imm[4]);

            EvalFrame ev;
            ev.t = frames[i].t;
            ev.c_true = frames[i].c_true;
            ev.c_true_lead = c_lead_true;
            ev.v_true = frames[i].v_true;
            ev.a_true = frames[i].a_true;
            ev.obs_xyz = frames[i].obs_xyz;
            ev.c_cv = {cv_base.x[0], cv_base.x[2], cv_base.x[4]};
            ev.c_imm = {imm.x()[0], imm.x()[2], imm.x()[4]};
            ev.c_p_cv = c_cv_lead;
            ev.c_p_imm = c_imm_lead;
            ev.v_cv = {cv_base.x[1], cv_base.x[3], cv_base.x[5]};
            ev.v_imm = {imm.x()[1], imm.x()[3], imm.x()[5]};
            ev.a_imm = {imm.x()[11], imm.x()[12], imm.x()[13]};
            ev.a_ca = {imm.ca().x[11], imm.ca().x[12], imm.ca().x[13]};
            const auto& diag = imm.diagnostics();
            ev.mu_cv = diag.mu_cv;
            ev.mu_ca = diag.mu_ca;
            ev.mu_agile = diag.mu_agile;
            ev.err3d_cv = (c_cv_lead - c_lead_true).norm() * 100.0;
            ev.err3d_imm = (c_imm_lead - c_lead_true).norm() * 100.0;
            evals.push_back(ev);
        }

        if (evals.empty()) {
            std::printf("{\"error\":\"评估时间窗内无有效帧 (duration=%.2f, eval_start=%.2f)\"}\n",
                        duration, eval_start);
            return 1;
        }

        // 自动检测主运动轴（x 或 y）以及是否属于 2D 平面机动
        double mean_x = 0.0, mean_y = 0.0;
        for (const auto& e : evals) {
            mean_x += e.c_true.x();
            mean_y += e.c_true.y();
        }
        mean_x /= static_cast<double>(evals.size());
        mean_y /= static_cast<double>(evals.size());
        double var_x = 0.0, var_y = 0.0;
        for (const auto& e : evals) {
            var_x += std::pow(e.c_true.x() - mean_x, 2);
            var_y += std::pow(e.c_true.y() - mean_y, 2);
        }
        var_x /= static_cast<double>(evals.size());
        var_y /= static_cast<double>(evals.size());
        const bool primary_y = (var_y >= var_x);
        const char* primary_axis = primary_y ? "y" : "x";
        const int p_idx = primary_y ? 1 : 0;
        const bool is_2d = (std::min(var_x, var_y) > 0.1 * std::max(var_x, var_y)) &&
                           (std::min(var_x, var_y) > 0.05);

        std::vector<double> vt, xtrue, xobs, xcv, ximm, xtrlead, xpcv, xpimm;
        std::vector<double> vtrue, atrue, vcv, vimm, aimm, acaraw, mucv, muca, muag;
        std::vector<double> ecv, eimm, e3cv, e3imm;
        std::vector<double> cx_true, cy_true, cx_obs, cy_obs, cx_cv, cy_cv, cx_imm, cy_imm;
        std::vector<double> cx_trlead, cy_trlead, cx_pcv, cy_pcv, cx_pimm, cy_pimm;
        std::vector<double> vx_true, vy_true, vx_cv, vy_cv, vx_imm, vy_imm;
        std::vector<double> ax_true, ay_true, ax_imm, ay_imm, ax_ca, ay_ca;

        const std::size_t n = evals.size();
        vt.reserve(n); xtrue.reserve(n); xobs.reserve(n); xcv.reserve(n); ximm.reserve(n);
        xtrlead.reserve(n); xpcv.reserve(n); xpimm.reserve(n);
        vtrue.reserve(n); atrue.reserve(n); vcv.reserve(n); vimm.reserve(n);
        aimm.reserve(n); acaraw.reserve(n); mucv.reserve(n); muca.reserve(n); muag.reserve(n);
        ecv.reserve(n); eimm.reserve(n); e3cv.reserve(n); e3imm.reserve(n);
        cx_true.reserve(n); cy_true.reserve(n); cx_obs.reserve(n); cy_obs.reserve(n);
        cx_cv.reserve(n); cy_cv.reserve(n); cx_imm.reserve(n); cy_imm.reserve(n);
        cx_trlead.reserve(n); cy_trlead.reserve(n); cx_pcv.reserve(n); cy_pcv.reserve(n);
        cx_pimm.reserve(n); cy_pimm.reserve(n);
        vx_true.reserve(n); vy_true.reserve(n); vx_cv.reserve(n); vy_cv.reserve(n);
        vx_imm.reserve(n); vy_imm.reserve(n);
        ax_true.reserve(n); ay_true.reserve(n); ax_imm.reserve(n); ay_imm.reserve(n);
        ax_ca.reserve(n); ay_ca.reserve(n);

        double se_v_cv = 0.0, se_v_imm = 0.0, se_lat_cv = 0.0, se_lat_imm = 0.0;
        double se_3d_cv = 0.0, se_3d_imm = 0.0, se_st_cv = 0.0, se_st_imm = 0.0;
        double se_all_3d_cv = 0.0, se_all_3d_imm = 0.0;
        int n_burst = 0, n_static = 0;

        for (const auto& ev : evals) {
            const double err_prim_cv = std::abs(ev.c_p_cv[p_idx] - ev.c_true_lead[p_idx]) * 100.0;
            const double err_prim_imm = std::abs(ev.c_p_imm[p_idx] - ev.c_true_lead[p_idx]) * 100.0;

            vt.push_back(ev.t);
            xtrue.push_back(ev.c_true[p_idx]);
            xobs.push_back(ev.obs_xyz[p_idx]);
            xcv.push_back(ev.c_cv[p_idx]);
            ximm.push_back(ev.c_imm[p_idx]);
            xtrlead.push_back(ev.c_true_lead[p_idx]);
            xpcv.push_back(ev.c_p_cv[p_idx]);
            xpimm.push_back(ev.c_p_imm[p_idx]);
            vtrue.push_back(ev.v_true[p_idx]);
            atrue.push_back(ev.a_true[p_idx]);
            vcv.push_back(ev.v_cv[p_idx]);
            vimm.push_back(ev.v_imm[p_idx]);
            aimm.push_back(ev.a_imm[p_idx]);
            acaraw.push_back(ev.a_ca[p_idx]);
            mucv.push_back(ev.mu_cv);
            muca.push_back(ev.mu_ca);
            muag.push_back(ev.mu_agile);
            ecv.push_back(err_prim_cv);
            eimm.push_back(err_prim_imm);
            e3cv.push_back(ev.err3d_cv);
            e3imm.push_back(ev.err3d_imm);

            cx_true.push_back(ev.c_true.x());
            cy_true.push_back(ev.c_true.y());
            cx_obs.push_back(ev.obs_xyz.x());
            cy_obs.push_back(ev.obs_xyz.y());
            cx_cv.push_back(ev.c_cv.x());
            cy_cv.push_back(ev.c_cv.y());
            cx_imm.push_back(ev.c_imm.x());
            cy_imm.push_back(ev.c_imm.y());
            cx_trlead.push_back(ev.c_true_lead.x());
            cy_trlead.push_back(ev.c_true_lead.y());
            cx_pcv.push_back(ev.c_p_cv.x());
            cy_pcv.push_back(ev.c_p_cv.y());
            cx_pimm.push_back(ev.c_p_imm.x());
            cy_pimm.push_back(ev.c_p_imm.y());
            vx_true.push_back(ev.v_true.x());
            vy_true.push_back(ev.v_true.y());
            vx_cv.push_back(ev.v_cv.x());
            vy_cv.push_back(ev.v_cv.y());
            vx_imm.push_back(ev.v_imm.x());
            vy_imm.push_back(ev.v_imm.y());
            ax_true.push_back(ev.a_true.x());
            ay_true.push_back(ev.a_true.y());
            ax_imm.push_back(ev.a_imm.x());
            ay_imm.push_back(ev.a_imm.y());
            ax_ca.push_back(ev.a_ca.x());
            ay_ca.push_back(ev.a_ca.y());

            se_all_3d_cv += ev.err3d_cv * ev.err3d_cv;
            se_all_3d_imm += ev.err3d_imm * ev.err3d_imm;

            if (std::hypot(ev.a_true.x(), ev.a_true.y()) > 1.0) {
                se_v_cv += std::pow(ev.v_cv[p_idx] - ev.v_true[p_idx], 2);
                se_v_imm += std::pow(ev.v_imm[p_idx] - ev.v_true[p_idx], 2);
                se_lat_cv += err_prim_cv * err_prim_cv;
                se_lat_imm += err_prim_imm * err_prim_imm;
                se_3d_cv += ev.err3d_cv * ev.err3d_cv;
                se_3d_imm += ev.err3d_imm * ev.err3d_imm;
                n_burst++;
            } else {
                se_st_cv += err_prim_cv * err_prim_cv;
                se_st_imm += err_prim_imm * err_prim_imm;
                n_static++;
            }
        }

        const double rmse_v_cv = n_burst ? std::sqrt(se_v_cv / n_burst) : 0.0;
        const double rmse_v_imm = n_burst ? std::sqrt(se_v_imm / n_burst) : 0.0;
        const double rmse_e_cv = n_burst ? std::sqrt(se_lat_cv / n_burst) : 0.0;
        const double rmse_e_imm = n_burst ? std::sqrt(se_lat_imm / n_burst) : 0.0;
        const double rmse_3d_cv = n_burst ? std::sqrt(se_3d_cv / n_burst) : 0.0;
        const double rmse_3d_imm = n_burst ? std::sqrt(se_3d_imm / n_burst) : 0.0;
        const double rmse_st_cv = n_static ? std::sqrt(se_st_cv / n_static) : 0.0;
        const double rmse_st_imm = n_static ? std::sqrt(se_st_imm / n_static) : 0.0;
        const double rmse_all_3d_cv = std::sqrt(se_all_3d_cv / static_cast<double>(n));
        const double rmse_all_3d_imm = std::sqrt(se_all_3d_imm / static_cast<double>(n));

        std::printf("{");
        std::printf(
            "\"meta\":{\"sim_path\":\"%s\",\"description\":\"%s\",\"primary_axis\":\"%s\","
            "\"is_2d\":%s,\"pnp_enabled\":%s,\"colored_noise\":%s,\"has_agile\":%s,"
            "\"valid_frames\":%zu,\"total_frames\":%d,\"duration\":%.3f,\"eval_start\":%.3f,"
            "\"limits_satisfied\":%s,\"max_position_shift\":%.4f},",
            jsonEscape(sim_yaml).c_str(),
            jsonEscape(setup.description).c_str(),
            primary_axis,
            is_2d ? "true" : "false",
            setup.sensor.pnp.enabled ? "true" : "false",
            setup.sensor.colored.enabled ? "true" : "false",
            (p.q_xyz_high > 0.0) ? "true" : "false",
            frames.size(), total_obs_ticks, duration, eval_start,
            setup.limits_satisfied ? "true" : "false",
            finiteOrZero(setup.max_position_shift));

        std::printf(
            "\"metrics\":{\"rmse_v_cv\":%.3f,\"rmse_v_imm\":%.3f,\"rmse_e_cv\":%.2f,\"rmse_e_imm\":%.2f,"
            "\"rmse_3d_cv\":%.2f,\"rmse_3d_imm\":%.2f,\"rmse_st_cv\":%.2f,\"rmse_st_imm\":%.2f,"
            "\"rmse_all_3d_cv\":%.2f,\"rmse_all_3d_imm\":%.2f,\"mm_cv\":%d,\"mm_imm\":%d,"
            "\"n_burst\":%d,\"n_static\":%d},",
            finiteOrZero(rmse_v_cv), finiteOrZero(rmse_v_imm),
            finiteOrZero(rmse_e_cv), finiteOrZero(rmse_e_imm),
            finiteOrZero(rmse_3d_cv), finiteOrZero(rmse_3d_imm),
            finiteOrZero(rmse_st_cv), finiteOrZero(rmse_st_imm),
            finiteOrZero(rmse_all_3d_cv), finiteOrZero(rmse_all_3d_imm),
            mm_cv, mm_imm, n_burst, n_static);

        std::printf("\"resolved_waypoints\":[");
        for (std::size_t wi = 0; wi < setup.resolved_waypoints.size(); ++wi) {
            const auto& rw = setup.resolved_waypoints[wi];
            if (wi) std::putchar(',');
            std::printf("[%.4f,%.4f,%.4f]", finiteOrZero(rw.x()), finiteOrZero(rw.y()), finiteOrZero(rw.z()));
        }
        std::printf("],");

        std::printf("\"fitted_segments\":[");
        for (std::size_t si = 0; si < setup.fitted_segments.size(); ++si) {
            const auto& fs = setup.fitted_segments[si];
            if (si) std::putchar(',');
            std::printf(
                "{\"segment_index\":%d,\"from_point\":%d,\"to_point\":%d,\"is_return\":%s,"
                "\"constraint\":\"%s\",\"length\":%.4f,\"duration\":%.4f,"
                "\"v_start\":%.4f,\"v_end\":%.4f,\"v_peak\":%.4f,\"a_fitted\":%.4f,"
                "\"j_fitted\":%.4f,\"adjusted\":%s,\"limit_violated\":%s,\"note\":\"%s\"}",
                fs.segment_index, fs.from_point, fs.to_point, fs.is_return ? "true" : "false",
                jsonEscape(fs.constraint).c_str(), finiteOrZero(fs.length), finiteOrZero(fs.duration),
                finiteOrZero(fs.v_start), finiteOrZero(fs.v_end), finiteOrZero(fs.v_peak),
                finiteOrZero(fs.a_fitted), finiteOrZero(fs.j_fitted),
                fs.adjusted ? "true" : "false", fs.limit_violated ? "true" : "false",
                jsonEscape(fs.note).c_str());
        }
        std::printf("],");

        printJsonArr("t", vt);
        printJsonArr("x_true", xtrue);
        printJsonArr("x_obs", xobs);
        printJsonArr("x_cv", xcv);
        printJsonArr("x_imm", ximm);
        printJsonArr("x_tr_lead", xtrlead);
        printJsonArr("x_p_cv", xpcv);
        printJsonArr("x_p_imm", xpimm);
        printJsonArr("v_true", vtrue);
        printJsonArr("a_true", atrue);
        printJsonArr("v_cv", vcv);
        printJsonArr("v_imm", vimm);
        printJsonArr("a_imm", aimm);
        printJsonArr("a_ca_raw", acaraw);
        printJsonArr("mu_cv", mucv);
        printJsonArr("mu_ca", muca);
        printJsonArr("mu_agile", muag);
        printJsonArr("err_cv", ecv);
        printJsonArr("err_imm", eimm);
        printJsonArr("err3d_cv", e3cv);
        printJsonArr("err3d_imm", e3imm);
        printJsonArr("cx_true", cx_true);
        printJsonArr("cy_true", cy_true);
        printJsonArr("cx_obs", cx_obs);
        printJsonArr("cy_obs", cy_obs);
        printJsonArr("cx_cv", cx_cv);
        printJsonArr("cy_cv", cy_cv);
        printJsonArr("cx_imm", cx_imm);
        printJsonArr("cy_imm", cy_imm);
        printJsonArr("cx_tr_lead", cx_trlead);
        printJsonArr("cy_tr_lead", cy_trlead);
        printJsonArr("cx_p_cv", cx_pcv);
        printJsonArr("cy_p_cv", cy_pcv);
        printJsonArr("cx_p_imm", cx_pimm);
        printJsonArr("cy_p_imm", cy_pimm);
        printJsonArr("vx_true", vx_true);
        printJsonArr("vy_true", vy_true);
        printJsonArr("vx_cv", vx_cv);
        printJsonArr("vy_cv", vy_cv);
        printJsonArr("vx_imm", vx_imm);
        printJsonArr("vy_imm", vy_imm);
        printJsonArr("ax_true", ax_true);
        printJsonArr("ay_true", ay_true);
        printJsonArr("ax_imm", ax_imm);
        printJsonArr("ay_imm", ay_imm);
        printJsonArr("ax_ca", ax_ca);
        printJsonArr("ay_ca", ay_ca, false);
        std::printf("}\n");
        return 0;
    } catch (const std::exception& e) {
        std::printf("{\"error\":\"%s\"}\n", jsonEscape(e.what()).c_str());
        return 1;
    }
}

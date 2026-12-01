#include <yaml-cpp/yaml.h>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "kf/imm.hpp"
#include "kf/models/ca_ypd.hpp"
#include "kf/models/cv_ypd.hpp"
#include "sim/config.hpp"
#include "sim/core/paths.hpp"
#include "sim/sensing/sensor.hpp"
#include "sim/simulator.hpp"

namespace {
struct Sample {
    double t = 0.0;
    Eigen::Vector3d truth = Eigen::Vector3d::Zero();
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    double yaw_in = 0.0;
    Eigen::Vector4d z = Eigen::Vector4d::Zero();
    Eigen::Matrix4d R = Eigen::Matrix4d::Identity();
    bool has_R = false;
    bool has_alt = false;
    Eigen::Vector4d z_alt = Eigen::Vector4d::Zero();
    Eigen::Matrix4d R_alt = Eigen::Matrix4d::Identity();
    double rms = 0.0;
    double rms_alt = 0.0;
};

enum class CovMode { Formula, Raw, Split, Mix, Predict };

double wrapPi(double a) { return std::atan2(std::sin(a), std::cos(a)); }

Eigen::Matrix4d clampSpd(Eigen::Matrix4d R) {
    R = 0.5 * (R + R.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> es(R);
    if (es.info() != Eigen::Success) return Eigen::Vector4d(1e-4, 1e-4, 1.0, 0.05).asDiagonal();
    Eigen::Vector4d ev = es.eigenvalues();
    for (int i = 0; i < 4; ++i) ev[i] = std::clamp(ev[i], 1e-8, 100.0);
    return es.eigenvectors() * ev.asDiagonal() * es.eigenvectors().transpose();
}

bool costsClose(double rms, double rms_alt) {
    return rms_alt <= std::max(rms * 1.5, rms + 0.75);
}

Eigen::Matrix4d schemeSplit(const Eigen::Matrix4d& Rp, const Eigen::Vector4d& z) {
    Eigen::Matrix4d R = Eigen::Matrix4d::Zero();
    R.topLeftCorner<3, 3>() = Rp.topLeftCorner<3, 3>();
    R(2, 2) += 3.0 * std::max(0.0, Rp(2, 2));
    R(3, 3) = std::log(std::abs(z[2]) + 1.0) / 200.0 + 1.5e-2;
    return clampSpd(R);
}

Eigen::Matrix4d schemeMix(const Sample& s) {
    if (!s.has_alt || !costsClose(s.rms, s.rms_alt)) return s.R;
    const double dyaw = wrapPi(s.z_alt[3] - s.z[3]);
    if (std::abs(dyaw) < 10.0 * M_PI / 180.0) return s.R;
    Eigen::Matrix4d R = s.R;
    R.row(3).setZero();
    R.col(3).setZero();
    R(3, 3) = std::max(s.R(3, 3), dyaw * dyaw);
    return clampSpd(R);
}

class ImmAdapter final : public kf::IFilter {
public:
    ImmAdapter(kf::Imm&& imm, int id) : imm_(std::move(imm)), id_(id) {}
    void predict(double dt) override { imm_.predict(dt); }
    void update(const Eigen::VectorXd& z) override { imm_.update(z); }
    void setMeasurementNoise(const Eigen::MatrixXd& R) override {
        for (int i = 0; i < imm_.modelCount(); ++i) {
            imm_.model(i).filter->setMeasurementNoise(R);
        }
    }
    [[nodiscard]] Eigen::Vector3d position() const override {
        const Eigen::VectorXd& x = imm_.state();
        const double ang = x[6] + id_ * 2.0 * M_PI / 4.0;
        const bool lh = (id_ == 1 || id_ == 3);
        const double r = x[8] + (lh ? x[9] : 0.0);
        return Eigen::Vector3d(x[0] - r * std::cos(ang), x[2] - r * std::sin(ang),
                               x[4] + (lh ? x[10] : 0.0));
    }
    [[nodiscard]] int stateDim() const override { return 11; }
    [[nodiscard]] int measDim() const override { return 4; }
    [[nodiscard]] Eigen::VectorXd state() const override { return imm_.state(); }
    [[nodiscard]] Eigen::MatrixXd covariance() const override { return imm_.covariance(); }
    [[nodiscard]] Eigen::VectorXd innovation() const override { return imm_.model(0).filter->innovation(); }
    [[nodiscard]] Eigen::MatrixXd innovationCov() const override {
        return imm_.model(0).filter->innovationCov();
    }
    [[nodiscard]] double nis() const override { return imm_.model(0).filter->nis(); }
    [[nodiscard]] double logLikelihood() const override { return imm_.model(0).filter->logLikelihood(); }
    void setState(const Eigen::VectorXd&, const Eigen::MatrixXd&) override {}

    // predict 之后各模型已经走到下一帧，组合状态要等 update 才写回。选支用这一步的预测航向。
    [[nodiscard]] double predictedArmorYaw() const {
        const Eigen::VectorXd& mu = imm_.probabilities();
        double s = 0.0;
        double c = 0.0;
        for (int i = 0; i < imm_.modelCount(); ++i) {
            const Eigen::VectorXd xs = imm_.model(i).filter->state();
            if (xs.size() < 7) continue;
            const double w = std::max(0.0, mu[i]);
            s += w * std::sin(xs[6]);
            c += w * std::cos(xs[6]);
        }
        const double veh = (s * s + c * c) > 0.0 ? std::atan2(s, c) : imm_.state()[6];
        return std::atan2(std::sin(veh + id_ * 2.0 * M_PI / 4.0),
                          std::cos(veh + id_ * 2.0 * M_PI / 4.0));
    }

private:
    kf::Imm imm_;
    int id_;
};

int g_id = 0;

double filterArmorYaw(const kf::IFilter& f) {
    if (const auto* imm = dynamic_cast<const ImmAdapter*>(&f)) return imm->predictedArmorYaw();
    const Eigen::VectorXd x = f.state();
    return wrapPi(x[6] + g_id * 2.0 * M_PI / 4.0);
}

// 水平视场 20°。fx = (W/2) / tan(FOV/2)。窄视场畸变按 0。
void applyWorkLens(sim::SensorConfig& s, double range, int width, int height) {
    constexpr double kFov = 20.0 * M_PI / 180.0;
    const double fx = (static_cast<double>(width) / 2.0) / std::tan(kFov / 2.0);
    s.pnp.fx = s.pnp.fy = fx;
    s.pnp.cx = width / 2.0;
    s.pnp.cy = height / 2.0;
    s.pnp.k1 = s.pnp.k2 = s.pnp.p1 = s.pnp.p2 = s.pnp.k3 = 0.0;
    s.pnp.image_width = width;
    s.pnp.image_height = height;
    s.camera.position = Eigen::Vector3d(1.0, -range, 0.35);
    s.camera.target = Eigen::Vector3d(1.0, 0.0, 0.2);
    s.camera.fov_half_deg = 11.0;
    s.max_range = 8.5;
    s.dropout = 0.0;
}

std::unique_ptr<kf::IFilter> makeFilter(const std::string& kind, const Sample& s, double radius,
                                        bool match_sensor) {
    auto cv = [&](double q) {
        kf::CvYpdParams p;
        p.q_xyz = q;
        p.q_yaw = 75;
        p.armor_radius = radius;
        p.armor_id = g_id;
        p.match_sensor = match_sensor;
        auto f = std::make_unique<kf::CvYpdKalman>(p);
        f->init(s.p, s.yaw_in);
        return f;
    };
    if (kind == "cv") return cv(100.0);
    kf::CvYpdParams cp;
    cp.q_xyz = 100.0;
    cp.q_yaw = 75;
    cp.armor_radius = radius;
    cp.armor_id = g_id;
    cp.match_sensor = match_sensor;
    auto a = std::make_unique<kf::CvYpdKalman>(cp);
    a->init(s.p, s.yaw_in);
    kf::CaYpdParams cap;
    cap.q_jerk = 16;
    cap.q_yaw = 75;
    cap.armor_radius = radius;
    cap.armor_id = g_id;
    cap.match_sensor = match_sensor;
    auto b = std::make_unique<kf::CaYpdKalman>(cap);
    b->init(s.p, s.yaw_in);
    std::vector<kf::Imm::Model> ms;
    ms.push_back({"cv", std::move(a)});
    ms.push_back({"ca", std::move(b)});
    Eigen::Matrix2d Pi;
    Pi << 0.95, 0.05, 0.08, 0.92;
    return std::make_unique<ImmAdapter>(
        kf::Imm(std::move(ms), Pi, Eigen::Vector2d(0.6, 0.4), std::vector<int>{6}), g_id);
}

struct Score {
    double se = 0.0;
    double nis = 0.0;
    int n = 0;
    int alt_used = 0;
};

struct TrackPoint {
    double t = 0.0;
    double tx = 0.0;
    double ty = 0.0;
    double ox = 0.0;
    double oy = 0.0;
    double x = 0.0;
    double y = 0.0;
};

Score runOne(const std::string& kind, const std::vector<Sample>& ss, double radius, CovMode mode,
             int warmup, std::vector<TrackPoint>* track) {
    auto f = makeFilter(kind, ss[1], radius, false);
    double last = ss[1].t;
    Score s;
    for (std::size_t i = 2; i < ss.size(); ++i) {
        f->predict(std::max(1e-6, ss[i].t - last));
        last = ss[i].t;
        Eigen::Vector4d z = ss[i].z;
        Eigen::Matrix4d R = ss[i].R;
        if (mode == CovMode::Predict && ss[i].has_alt) {
            const double yhat = filterArmorYaw(*f);
            const double e0 = std::abs(wrapPi(ss[i].z[3] - yhat));
            const double e1 = std::abs(wrapPi(ss[i].z_alt[3] - yhat));
            if (e1 + 1e-9 < e0) {
                z = ss[i].z_alt;
                R = ss[i].R_alt;
                ++s.alt_used;
            }
        }
        if (mode == CovMode::Raw) {
            f->setMeasurementNoise(ss[i].R);
        } else if (mode == CovMode::Split) {
            f->setMeasurementNoise(schemeSplit(ss[i].R, z));
        } else if (mode == CovMode::Mix) {
            f->setMeasurementNoise(schemeMix(ss[i]));
        } else if (mode == CovMode::Predict) {
            f->setMeasurementNoise(R);
        }
        f->update(z);
        if (static_cast<int>(i) < warmup + 2) continue;
        const Eigen::Vector3d est = f->position();
        s.se += (est - ss[i].truth).squaredNorm();
        s.nis += f->nis();
        ++s.n;
        if (track) {
            TrackPoint p;
            p.t = ss[i].t;
            p.tx = ss[i].truth.x();
            p.ty = ss[i].truth.y();
            p.ox = ss[i].p.x();
            p.oy = ss[i].p.y();
            p.x = est.x();
            p.y = est.y();
            track->push_back(p);
        }
    }
    return s;
}
}  // namespace

int main() {
    try {
        const YAML::Node cfg = YAML::LoadFile(sim::resolvePath("configs/kf/ypd.yaml"));
        const int warmup = cfg["warmup"] ? cfg["warmup"].as<int>() : 25;

        auto setup0 = sim::loadSimSetup(sim::resolvePath("configs/sim/rm_shuttle.yaml"));
        setup0.sensor.pnp.enabled = true;
        setup0.sensor.pnp.pixel_sigma = 0.0;
        applyWorkLens(setup0.sensor, 5.0, 1920, 1080);
        setup0.sensor.camera.position = Eigen::Vector3d(0.0, -5.0, 0.35);
        setup0.sensor.camera.target = Eigen::Vector3d(0.0, 0.0, 0.2);
        sim::Simulator sim0(setup0.geometry, setup0.initial, std::move(setup0.controller), setup0.min_dt);
        sim::GaussianSensor sensor0(setup0.sensor);
        const int id0 = std::max(0, sensor0.pickArmor(sim0.truth()));
        const auto o0 = sensor0.observeArmorAt(sim0.truth(), 0.0, 0, id0, nullptr);
        const auto& arm0 = sim0.truth().armors[static_cast<std::size_t>(id0)];
        const double zerr = o0.valid ? (o0.p - arm0.p).norm() : 1e9;
        const double yaw_t = std::atan2(-arm0.n.y(), -arm0.n.x());
        const double yaw_o = std::atan2(-o0.n.y(), -o0.n.x());
        const double yaw_e = std::atan2(std::sin(yaw_o - yaw_t), std::cos(yaw_o - yaw_t));
        std::cout << "zero-noise pnp err_mm " << zerr * 1000.0 << " yaw_err_deg " << yaw_e * 180.0 / M_PI
                  << " valid " << o0.valid << "\n";
        if (std::abs(yaw_e) > 1e-2) {
            std::cerr << "PnP 零噪声航向没有回到真值\n";
            return 1;
        }
        if (!o0.valid || zerr > 0.005) {
            std::cerr << "PnP 零噪声没有回到真值，先不跑对比\n";
            return 1;
        }
        std::cout << "1920x1080，水平视场 20°，1px，距离 5m。"
                     " 列是 rmse_cm/mean_nis。formula 固定 R，raw 原协方差，"
                     "split 方位距离，mix 双解，pred 预测选支。\n";
        std::cout << "scenario n obs_cm yaw_deg close_pct "
                     "cv_formula cv_raw cv_split cv_mix cv_pred "
                     "imm_formula imm_raw imm_split imm_mix imm_pred\n";

        constexpr double pixel_sigma = 1.0;
        for (double range : {5.0}) {
        for (const auto& sc : cfg["scenarios"]) {
            const std::string name = sc["name"].as<std::string>();
            const double duration = sc["duration"] ? sc["duration"].as<double>() : 8.0;
            auto setup = sim::loadSimSetup(sim::resolvePath(sc["path"].as<std::string>()));
            setup.sensor.pnp.enabled = true;
            setup.sensor.pnp.pixel_sigma = pixel_sigma;
            applyWorkLens(setup.sensor, range, 1920, 1080);
            sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);
            sim::GaussianSensor sensor(setup.sensor);
            int locked = sensor.pickArmor(sim.truth());
            if (locked < 0) locked = 0;
            g_id = locked;

            const double dt_min = [&] {
                if (!setup.sensor.intervals.empty())
                    return *std::min_element(setup.sensor.intervals.begin(), setup.sensor.intervals.end());
                return std::max(1e-3, setup.sensor.interval - setup.sensor.jitter);
            }();
            const auto times = sim::makeObservationTimes(
                setup.sensor, static_cast<std::size_t>(duration / dt_min) + 16);

            std::vector<Sample> ss;
            double obs_se = 0.0;
            double yaw_se = 0.0;
            const Eigen::Vector3d eye = setup.sensor.camera.position;
            for (std::size_t k = 0; k < times.size() && times[k] <= duration; ++k) {
                sim.advanceTo(times[k]);
                const auto o = sensor.observeArmorAt(sim.truth(), times[k], k, locked, nullptr);
                if (!o.valid || !o.has_ypd_cov) continue;
                const auto& arm = sim.truth().armors[static_cast<std::size_t>(locked)];
                const double facing = arm.n.dot((eye - arm.p).normalized());
                if (facing < 0.2 || (eye - arm.p).norm() > 8.0) continue;
                const double err = (o.p - arm.p).norm();
                const double yaw_true = std::atan2(-arm.n.y(), -arm.n.x());
                const double yaw_obs = std::atan2(-o.n.y(), -o.n.x());
                const double dyaw = std::atan2(std::sin(yaw_obs - yaw_true), std::cos(yaw_obs - yaw_true));
                obs_se += err * err;
                yaw_se += dyaw * dyaw;
                Sample s;
                s.t = times[k];
                s.truth = arm.p;
                s.p = o.p;
                s.yaw_in = std::atan2(-o.n.y(), -o.n.x());
                const double horiz = std::hypot(o.p.x(), o.p.y());
                s.z[0] = std::atan2(o.p.y(), o.p.x());
                s.z[1] = std::atan2(o.p.z(), horiz);
                s.z[2] = o.p.norm();
                s.z[3] = s.yaw_in;
                s.R = o.R_ypd;
                s.has_R = true;
                s.rms = o.reproj_rms;
                s.has_alt = o.has_alt_pose;
                s.z_alt = o.z_alt;
                s.R_alt = o.R_ypd_alt;
                s.rms_alt = o.reproj_rms_alt;
                ss.push_back(s);
            }
            if (ss.size() < static_cast<std::size_t>(warmup + 5)) {
                std::cout << name << " " << range << " too_few " << ss.size() << "\n";
                continue;
            }
            const double nobs = static_cast<double>(ss.size());
            const double obs_cm = 100.0 * std::sqrt(obs_se / nobs);
            const double yaw_deg = std::sqrt(yaw_se / nobs) * 180.0 / M_PI;
            int n_close = 0;
            for (const auto& s : ss) {
                if (s.has_alt && costsClose(s.rms, s.rms_alt)) ++n_close;
            }
            const auto show = [](const Score& s) {
                if (s.n <= 0) return std::string("nan");
                char buf[64];
                std::snprintf(buf, sizeof(buf), "%.2f/%.2f",
                              100.0 * std::sqrt(s.se / s.n), s.nis / s.n);
                return std::string(buf);
            };
            const double radius = setup.geometry.armor_radius;
            std::vector<TrackPoint> cv_f_tr, cv_s_tr, cv_m_tr, cv_p_tr;
            const bool dump = name == "ellipse_spin";
            const Score cv_f = runOne("cv", ss, radius, CovMode::Formula, warmup, dump ? &cv_f_tr : nullptr);
            const Score cv_r = runOne("cv", ss, radius, CovMode::Raw, warmup, nullptr);
            const Score cv_s = runOne("cv", ss, radius, CovMode::Split, warmup, dump ? &cv_s_tr : nullptr);
            const Score cv_m = runOne("cv", ss, radius, CovMode::Mix, warmup, dump ? &cv_m_tr : nullptr);
            const Score cv_p = runOne("cv", ss, radius, CovMode::Predict, warmup, dump ? &cv_p_tr : nullptr);
            std::vector<TrackPoint> tr_f, tr_s, tr_m, tr_p;
            const Score im_f = runOne("imm", ss, radius, CovMode::Formula, warmup, dump ? &tr_f : nullptr);
            const Score im_r = runOne("imm", ss, radius, CovMode::Raw, warmup, nullptr);
            const Score im_s = runOne("imm", ss, radius, CovMode::Split, warmup, dump ? &tr_s : nullptr);
            const Score im_m = runOne("imm", ss, radius, CovMode::Mix, warmup, dump ? &tr_m : nullptr);
            const Score im_p = runOne("imm", ss, radius, CovMode::Predict, warmup, dump ? &tr_p : nullptr);
            std::cout << name << " " << ss.size() << " " << obs_cm << " " << yaw_deg << " "
                      << (100.0 * n_close / nobs) << " " << show(cv_f) << " " << show(cv_r) << " "
                      << show(cv_s) << " " << show(cv_m) << " " << show(cv_p) << " " << show(im_f)
                      << " " << show(im_r) << " " << show(im_s) << " " << show(im_m) << " "
                      << show(im_p) << "\n";
            std::cout << "  pred_alt cv " << cv_p.alt_used << " imm " << im_p.alt_used << "\n";
            if (dump && !tr_p.empty() && !cv_p_tr.empty()) {
                const std::size_t n = std::min(tr_f.size(), std::min(tr_s.size(), std::min(tr_m.size(), tr_p.size())));
                std::cout << "TRACK_BEGIN " << n << "\n";
                for (std::size_t i = 0; i < n; ++i) {
                    std::cout << tr_p[i].t << " " << tr_p[i].tx << " " << tr_p[i].ty << " " << tr_p[i].ox
                              << " " << tr_p[i].oy << " " << tr_f[i].x << " " << tr_f[i].y << " " << tr_s[i].x
                              << " " << tr_s[i].y << " " << tr_m[i].x << " " << tr_m[i].y << " " << tr_p[i].x
                              << " " << tr_p[i].y << " " << cv_f_tr[i].x << " " << cv_f_tr[i].y << " "
                              << cv_s_tr[i].x << " " << cv_s_tr[i].y << " " << cv_m_tr[i].x << " "
                              << cv_m_tr[i].y << " " << cv_p_tr[i].x << " " << cv_p_tr[i].y << "\n";
                }
                std::cout << "TRACK_END\n";
            }
        }
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}

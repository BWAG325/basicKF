#include "sim/sensing/sensor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>
#include <opencv2/calib3d.hpp>

namespace sim {

namespace {
constexpr std::uint64_t kChPos = 1;
constexpr std::uint64_t kChNormal = 2;
constexpr std::uint64_t kChDrop = 3;
constexpr std::uint64_t kChInterval = 4;
constexpr std::uint64_t kChPnp = 5;

constexpr std::uint64_t kChColoredPosBase = 100;     // 100..102: 3D LOS 位置（白 + 快 AR1 + 慢 AR1）
constexpr std::uint64_t kChColoredNormalBase = 110;  // 110..112: 2D 法向角（白 + 快 AR1 + 慢 AR1）
constexpr std::uint64_t kChColoredOutlier = 120;     // 偶发离群脉冲触发
constexpr std::uint64_t kChPnpIndBase = 130;         // 130..132: 4 角点独立像素有色噪声（8 维）
constexpr std::uint64_t kChPnpShiftBase = 140;       // 140..142: 4 角点整体平移共模有色漂移（2 维）
constexpr std::uint64_t kChPnpScaleBase = 150;       // 150..152: 灯条宽/高尺度共模膨胀漂移（2 维）
constexpr std::uint64_t kChPnpOutlier = 160;         // 单灯条重尾离群跳变

double wrapToPi(double a) { return std::atan2(std::sin(a), std::cos(a)); }

double nominalDt(const SensorConfig& cfg) {
    if (!cfg.intervals.empty()) {
        double sum = 0.0;
        for (double d : cfg.intervals) sum += std::max(d, 1e-6);
        return sum / static_cast<double>(cfg.intervals.size());
    }
    return std::max(cfg.interval, 1e-6);
}

Mat3 makeLosBasis(const Vec3& ray_dir, const Mat3& R_world_cam) {
    const Vec3 u_r = ray_dir.normalized();
    Vec3 h = R_world_cam.col(1).cross(u_r);
    if (h.norm() < 1e-6) h = R_world_cam.col(0).cross(u_r);
    if (h.norm() < 1e-6) h = Vec3::UnitZ().cross(u_r);
    if (h.norm() < 1e-6) h = Vec3::UnitX().cross(u_r);
    const Vec3 u_h = h.normalized();
    const Vec3 u_v = u_r.cross(u_h);
    Mat3 U;
    U.col(0) = u_h;
    U.col(1) = u_v;
    U.col(2) = u_r;
    return U;
}

struct PoseReading {
    Eigen::Vector4d z = Eigen::Vector4d::Zero();
    Vec3 p = Vec3::Zero();
    Vec3 n = Vec3::UnitX();
};

PoseReading readingFromPose(const Mat3& R_world_cam, const Vec3& eye, const cv::Vec3d& rvec,
                            const cv::Vec3d& tvec) {
    cv::Mat rmat;
    cv::Rodrigues(rvec, rmat);
    Mat3 R_ac;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) R_ac(r, c) = rmat.at<double>(r, c);
    }
    // 仿真相机 y 朝上、z 朝前。OpenCV 是 x 朝右、y 朝下、z 朝前，且必须是右手系，
    // 所以同时翻转 x、y：p_cv = (-x, -y, z)。
    R_ac.row(0) *= -1.0;
    R_ac.row(1) *= -1.0;
    const Mat3 R_aw = R_world_cam * R_ac;
    const Vec3 n = R_aw.col(0).normalized();
    const Vec3 t(tvec[0], tvec[1], tvec[2]);
    const Vec3 p = eye + R_world_cam * Vec3(-t.x(), -t.y(), t.z());
    PoseReading o;
    o.p = p;
    o.n = n;
    const double horiz = std::hypot(p.x(), p.y());
    o.z[0] = std::atan2(p.y(), p.x());
    o.z[1] = std::atan2(p.z(), horiz);
    o.z[2] = p.norm();
    o.z[3] = std::atan2(-n.y(), -n.x());
    return o;
}

double reprojRms(const std::vector<cv::Point3f>& obj, const std::vector<cv::Point2f>& pixels,
                 const cv::Vec3d& rvec, const cv::Vec3d& tvec, const cv::Mat& K, const cv::Mat& dist) {
    std::vector<cv::Point2f> proj;
    cv::projectPoints(obj, rvec, tvec, K, dist, proj);
    if (proj.size() != pixels.size() || proj.empty()) return 1e9;
    double se = 0.0;
    for (std::size_t i = 0; i < proj.size(); ++i) {
        const double dx = static_cast<double>(proj[i].x - pixels[i].x);
        const double dy = static_cast<double>(proj[i].y - pixels[i].y);
        se += dx * dx + dy * dy;
    }
    return std::sqrt(se / static_cast<double>(proj.size()));
}

Eigen::Matrix4d poseToYpdCov(const std::vector<cv::Point3f>& obj, const cv::Vec3d& rvec,
                             const cv::Vec3d& tvec, const cv::Mat& K, const cv::Mat& dist,
                             const Mat3& R_world_cam, const Vec3& eye, const PoseReading& solved,
                             double pix_var) {
    cv::Mat jac;
    std::vector<cv::Point2f> projected;
    cv::projectPoints(obj, rvec, tvec, K, dist, projected, jac);
    cv::Mat jac64;
    jac.convertTo(jac64, CV_64F);
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(8, 6);
    if (jac64.rows >= 8 && jac64.cols >= 6) {
        for (int r = 0; r < 8; ++r) {
            for (int c = 0; c < 6; ++c) J(r, c) = jac64.at<double>(r, c);
        }
    }
    Eigen::Matrix<double, 6, 6> JtJ = J.transpose() * J;
    JtJ.diagonal().array() += 1e-9;
    const Eigen::Matrix<double, 6, 6> Sigma =
        pix_var * JtJ.ldlt().solve(Eigen::Matrix<double, 6, 6>::Identity());

    Eigen::Matrix<double, 4, 6> G;
    const double er = 1e-6;
    const double et = 1e-5;
    for (int k = 0; k < 3; ++k) {
        cv::Vec3d rp = rvec;
        rp[k] += er;
        const Eigen::Vector4d dz = readingFromPose(R_world_cam, eye, rp, tvec).z - solved.z;
        Eigen::Vector4d d = dz;
        d[0] = wrapToPi(dz[0]);
        d[1] = wrapToPi(dz[1]);
        d[3] = wrapToPi(dz[3]);
        G.col(k) = d / er;
        cv::Vec3d tp = tvec;
        tp[k] += et;
        const Eigen::Vector4d dzt = readingFromPose(R_world_cam, eye, rvec, tp).z - solved.z;
        Eigen::Vector4d dtv = dzt;
        dtv[0] = wrapToPi(dzt[0]);
        dtv[1] = wrapToPi(dzt[1]);
        dtv[3] = wrapToPi(dzt[3]);
        G.col(3 + k) = dtv / et;
    }
    Eigen::Matrix4d R = G * Sigma * G.transpose();
    R = 0.5 * (R + R.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> es(R);
    if (es.info() == Eigen::Success) {
        Eigen::Vector4d ev = es.eigenvalues();
        for (int i = 0; i < 4; ++i) ev[i] = std::clamp(ev[i], 1e-12, 100.0);
        R = es.eigenvectors() * ev.asDiagonal() * es.eigenvectors().transpose();
    } else {
        R = Eigen::Vector4d(1e-4, 1e-4, 1e-2, 1e-3).asDiagonal();
    }
    return R;
}

double optimizeArmorYaw(const Vec3& p_world, const std::vector<cv::Point2f>& pixels,
                        const Mat3& R_wc, const Vec3& eye, const std::vector<cv::Point3f>& obj,
                        const PnpConfig& pnp, const cv::Mat& K, const cv::Mat& dist,
                        double init_inward_yaw) {
    const Vec3 ps = R_wc.transpose() * (p_world - eye);
    const Vec3 t_cv(-ps.x(), -ps.y(), ps.z());
    if (t_cv.z() < 0.05) return init_inward_yaw;

    const double los_yaw = std::atan2(p_world.y() - eye.y(), p_world.x() - eye.x());
    const double pitch_rad = pnp.armor_pitch_deg * kPi / 180.0;
    const Mat3 R_pitch = Eigen::AngleAxisd(-pitch_rad, Vec3::UnitY()).toRotationMatrix();
    const bool no_dist = (std::abs(pnp.k1) < 1e-12 && std::abs(pnp.k2) < 1e-12 &&
                          std::abs(pnp.p1) < 1e-12 && std::abs(pnp.p2) < 1e-12 &&
                          std::abs(pnp.k3) < 1e-12);

    std::array<Vec3, 4> obj_eig;
    for (int k = 0; k < 4; ++k) {
        obj_eig[static_cast<std::size_t>(k)] = Vec3(obj[static_cast<std::size_t>(k)].x,
                                                    obj[static_cast<std::size_t>(k)].y,
                                                    obj[static_cast<std::size_t>(k)].z);
    }

    double min_err = 1e18;
    double best_yaw = init_inward_yaw;
    constexpr int kHalfRangeDeg = 70;
    const cv::Vec3d tvec(t_cv.x(), t_cv.y(), t_cv.z());
    std::vector<cv::Point2f> proj_cv;

    for (int deg = -kHalfRangeDeg; deg <= kHalfRangeDeg; ++deg) {
        const double y_in = wrapToPi(los_yaw + static_cast<double>(deg) * kPi / 180.0);
        const double y_out = wrapToPi(y_in + kPi);
        const Mat3 R_aw = Eigen::AngleAxisd(y_out, Vec3::UnitZ()).toRotationMatrix() * R_pitch;
        Mat3 R_ac = R_wc.transpose() * R_aw;
        R_ac.row(0) *= -1.0;
        R_ac.row(1) *= -1.0;

        double err = 0.0;
        if (no_dist) {
            for (int k = 0; k < 4; ++k) {
                const Vec3 pc = R_ac * obj_eig[static_cast<std::size_t>(k)] + t_cv;
                const double inv_z = 1.0 / std::max(1e-3, pc.z());
                const double u = pnp.fx * pc.x() * inv_z + pnp.cx;
                const double v = pnp.fy * pc.y() * inv_z + pnp.cy;
                err += std::hypot(static_cast<double>(pixels[static_cast<std::size_t>(k)].x) - u,
                                  static_cast<double>(pixels[static_cast<std::size_t>(k)].y) - v);
            }
        } else {
            cv::Mat Rcv(3, 3, CV_64F);
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) Rcv.at<double>(r, c) = R_ac(r, c);
            }
            cv::Vec3d rvec;
            cv::Rodrigues(Rcv, rvec);
            cv::projectPoints(obj, rvec, tvec, K, dist, proj_cv);
            for (int k = 0; k < 4; ++k) {
                const auto ks = static_cast<std::size_t>(k);
                err += std::hypot(static_cast<double>(pixels[ks].x - proj_cv[ks].x),
                                  static_cast<double>(pixels[ks].y - proj_cv[ks].y));
            }
        }
        if (err < min_err) {
            min_err = err;
            best_yaw = y_in;
        }
    }
    return best_yaw;
}
}  // namespace

Mat3 lookAtRotation(const Vec3& eye, const Vec3& target) {
    Vec3 z = target - eye;
    if (z.norm() < 1e-9) {
        z = Vec3(0.0, 0.0, -1.0);
    } else {
        z.normalize();
    }

    Vec3 up(0.0, 0.0, 1.0);
    if (up.cross(z).norm() < 1e-6) up = Vec3(0.0, 1.0, 0.0);

    const Vec3 x = up.cross(z).normalized();
    const Vec3 y = z.cross(x);

    Mat3 R;
    R.col(0) = x;
    R.col(1) = y;
    R.col(2) = z;
    return R;
}

std::vector<double> makeObservationTimes(const SensorConfig& cfg, std::size_t count) {
    std::vector<double> times;
    times.reserve(count);

    double t = cfg.t0;
    for (std::size_t k = 0; k < count; ++k) {
        times.push_back(t);

        double step = cfg.interval;
        if (!cfg.intervals.empty()) {
            step = cfg.intervals[k % cfg.intervals.size()];
        } else {
            Rng rng(mixKey(cfg.seed, k, kChInterval));
            step += cfg.jitter * (2.0 * rng.uniform() - 1.0);
        }
        t += std::max(step, 1e-6);
    }
    return times;
}

GaussianSensor::GaussianSensor(SensorConfig cfg) : cfg_(std::move(cfg)) {
    if (cfg_.camera.enabled) {
        cfg_.camera.R_world_cam = lookAtRotation(cfg_.camera.position, cfg_.camera.target);
    }
}

bool GaussianSensor::inFov(const Vec3& p_world) const {
    if (!cfg_.camera.enabled) return true;
    const Vec3 pc = cfg_.camera.R_world_cam.transpose() * (p_world - cfg_.camera.position);
    if (pc.z() <= 1e-6) return false;
    const double ang = std::atan2(std::hypot(pc.x(), pc.y()), pc.z());
    return ang <= cfg_.camera.fov_half_deg * kPi / 180.0;
}

int GaussianSensor::pickArmor(const RobotTruth& truth) const {
    if (!cfg_.camera.enabled) return truth.armor_count > 0 ? 0 : -1;

    const int count = std::clamp(truth.armor_count, 0, kMaxArmors);
    int best = -1;
    double best_facing = -2.0;

    for (int i = 0; i < count; ++i) {
        const ArmorTruth& a = truth.armors[static_cast<std::size_t>(i)];
        const Vec3 d = cfg_.camera.position - a.p;
        const double range = d.norm();
        if (range > cfg_.max_range) continue;
        if (!inFov(a.p)) continue;

        const double facing = a.n.dot(d / range);
        if (facing < cfg_.facing_min_cos) continue;
        if (facing > best_facing) {
            best_facing = facing;
            best = i;
        }
    }
    return best;
}

Observation GaussianSensor::observeAt(const RobotTruth& truth, double t, std::uint64_t frame_index,
                                      ObservationTruth* anno) const {
    return observeArmorAt(truth, t, frame_index, -1, anno);
}

Observation GaussianSensor::observeArmorAt(const RobotTruth& truth, double t,
                                           std::uint64_t frame_index, int armor_index,
                                           ObservationTruth* anno) const {
    Observation obs;
    obs.t = t;
    obs.in_camera_frame = cfg_.camera.enabled && cfg_.camera.output_in_camera_frame;

    Rng drop_rng(mixKey(cfg_.seed, frame_index, kChDrop));
    if (cfg_.dropout > 0.0 && drop_rng.uniform() < cfg_.dropout) {
        obs.reason = InvalidReason::Dropped;
        return obs;
    }

    const int count = std::clamp(truth.armor_count, 0, kMaxArmors);

    int best = -1;
    double best_facing = 0.0;
    double best_range = 0.0;
    bool any_in_fov = false;
    bool any_in_range = false;

    if (armor_index >= 0) {
        // 锁定模式：只检查距离/FOV，不要求板面朝向相机
        if (armor_index >= count) {
            obs.reason = InvalidReason::NoVisibleArmor;
            return obs;
        }
        best = armor_index;
        const ArmorTruth& a = truth.armors[static_cast<std::size_t>(best)];
        const Vec3 d = cfg_.camera.position - a.p;
        best_range = d.norm();
        if (cfg_.camera.enabled) {
            if (best_range > cfg_.max_range) {
                obs.reason = InvalidReason::OutOfRange;
                return obs;
            }
            any_in_range = true;
            if (!inFov(a.p)) {
                obs.reason = InvalidReason::OutOfFov;
                return obs;
            }
            any_in_fov = true;
            best_facing = a.n.dot(d / best_range);
        }
    } else {
        for (int i = 0; i < count; ++i) {
            const ArmorTruth& a = truth.armors[static_cast<std::size_t>(i)];

            if (!cfg_.camera.enabled) {
                best = 0;
                best_facing = 0.0;
                best_range = 0.0;
                break;
            }

            const Vec3 d = cfg_.camera.position - a.p;
            const double range = d.norm();
            if (range > cfg_.max_range) continue;
            any_in_range = true;

            if (!inFov(a.p)) continue;
            any_in_fov = true;

            const double facing = a.n.dot(d / range);
            if (facing < cfg_.facing_min_cos) continue;

            if (facing > best_facing) {
                best_facing = facing;
                best = i;
                best_range = range;
            }
        }
    }

    if (best < 0) {
        if (!any_in_range) {
            obs.reason = InvalidReason::OutOfRange;
        } else if (!any_in_fov) {
            obs.reason = InvalidReason::OutOfFov;
        } else {
            obs.reason = InvalidReason::NoVisibleArmor;
        }
        return obs;
    }

    const ArmorTruth& a = truth.armors[static_cast<std::size_t>(best)];

    if (cfg_.pnp.enabled) {
        return observePnp(a, t, frame_index, best, best_facing, best_range,
                          any_in_fov || !cfg_.camera.enabled, anno);
    }

    if (cfg_.colored.enabled) {
        const ColoredNoiseConfig& cn = cfg_.colored;
        const double dt_nom = nominalDt(cfg_);

        const auto eta_pos = coloredMixVector<3>(cfg_.seed, frame_index, kChColoredPosBase, dt_nom,
                                                 cn.colored_ratio, cn.corr_time, cn.slow_ratio,
                                                 cn.slow_corr_time, cn.student_t_dof);
        const auto eta_ang = coloredMixVector<2>(cfg_.seed, frame_index, kChColoredNormalBase, dt_nom,
                                                 cn.colored_ratio, cn.corr_time, cn.slow_ratio,
                                                 cn.slow_corr_time, cn.student_t_dof);

        Mat3 U_world = Mat3::Identity();
        double sigma_h = cfg_.position_sigma.x();
        double sigma_v = cfg_.position_sigma.y();
        double sigma_r = cfg_.position_sigma.z();
        double s_d = 1.0;
        double s_theta = 1.0;
        double side = 0.0;

        if (cfg_.camera.enabled && best_range > 1e-6) {
            const Vec3 ray = a.p - cfg_.camera.position;
            U_world = makeLosBasis(ray, cfg_.camera.R_world_cam);

            const double ref_d = (cn.ref_range > 0.0)
                                     ? cn.ref_range
                                     : std::max(1.0, (cfg_.camera.target - cfg_.camera.position).norm());
            const double lo = std::max(1e-3, cn.range_scale_min);
            const double hi = std::max(lo, cn.range_scale_max);
            s_d = std::clamp(best_range / ref_d, lo, hi);

            const double min_cos = std::clamp(cn.min_facing_cos, 0.05, 1.0);
            const double cos_eff = std::clamp(std::abs(best_facing), min_cos, 1.0);
            s_theta = std::pow(cos_eff, -std::max(0.0, cn.oblique_power));

            const double sigma0 = std::sqrt(cfg_.position_sigma.squaredNorm() / 3.0);
            const double k_d = std::max(1.0, cn.depth_ratio);
            const double aniso_norm = std::sqrt((k_d * k_d + 2.0) / 3.0);
            const double lat0 = sigma0 / aniso_norm;
            const double depth0 = k_d * lat0;

            sigma_h = lat0 * s_d;
            sigma_v = lat0 * s_d;
            sigma_r = depth0 * s_d * s_d * s_theta;

            // 装甲板相对视线的左右侧倾角，决定深度-偏航误差耦合的符号
            side = U_world.col(0).dot(a.n);
        }

        double eh = eta_pos[0];
        double ev = eta_pos[1];
        double er = eta_pos[2];

        const double rho_ry =
            std::clamp(cn.depth_yaw_corr, -0.95, 0.95) * std::tanh(3.0 * side);
        double e_yaw = rho_ry * er + std::sqrt(std::max(0.0, 1.0 - rho_ry * rho_ry)) * eta_ang[0];
        double e_pitch = eta_ang[1];

        // 偶发离群脉冲（重尾异常帧：深度与法向受角点误检/歧义影响最剧烈）
        Rng out_rng(mixKey(cfg_.seed, frame_index, kChColoredOutlier));
        if (cn.outlier_prob > 0.0 && cn.outlier_scale > 1.0 && out_rng.uniform() < cn.outlier_prob) {
            const double lat_mul = 1.0 + 0.35 * (cn.outlier_scale - 1.0);
            eh *= lat_mul;
            ev *= lat_mul;
            er *= cn.outlier_scale;
            e_yaw *= cn.outlier_scale;
            e_pitch *= lat_mul;
        }

        const Vec3 noise_world = U_world * Vec3(eh * sigma_h, ev * sigma_v, er * sigma_r);
        const double sigma_n =
            cfg_.normal_sigma * s_d * (1.0 + std::max(0.0, cn.normal_oblique_gain) * (s_theta - 1.0));

        const Vec3 up_axis = a.up.norm() > 1e-6 ? a.up.normalized() : Vec3::UnitZ();
        Vec3 side_axis = up_axis.cross(a.n);
        if (side_axis.norm() < 1e-6) side_axis = Vec3::UnitX().cross(a.n);
        side_axis.normalize();

        const Quat q_pert = Quat(Eigen::AngleAxisd(e_yaw * sigma_n, up_axis)) *
                            Quat(Eigen::AngleAxisd(e_pitch * sigma_n * 0.7, side_axis));
        obs.n = (q_pert * a.n).normalized();
        obs.R_n = sigma_n * sigma_n;

        const Mat3 D = Vec3(sigma_h * sigma_h, sigma_v * sigma_v, sigma_r * sigma_r).asDiagonal();
        if (obs.in_camera_frame) {
            const Mat3 R_cw = cfg_.camera.R_world_cam.transpose();
            obs.p = R_cw * (a.p - cfg_.camera.position + noise_world);
            obs.n = (R_cw * obs.n).normalized();
            const Mat3 U_cam = R_cw * U_world;
            obs.R_pos = U_cam * D * U_cam.transpose();
        } else {
            obs.p = a.p + noise_world;
            obs.R_pos = U_world * D * U_world.transpose();
        }
        obs.R_pos = 0.5 * (obs.R_pos + obs.R_pos.transpose());
    } else {
        Rng pos_rng(mixKey(cfg_.seed, frame_index, kChPos));
        const Vec3 noise(pos_rng.gauss() * cfg_.position_sigma.x(),
                         pos_rng.gauss() * cfg_.position_sigma.y(),
                         pos_rng.gauss() * cfg_.position_sigma.z());

        Rng n_rng(mixKey(cfg_.seed, frame_index, kChNormal));
        const Vec3 delta(n_rng.gauss() * cfg_.normal_sigma,
                         n_rng.gauss() * cfg_.normal_sigma,
                         n_rng.gauss() * cfg_.normal_sigma);
        obs.n = (a.n + delta.cross(a.n)).normalized();
        obs.R_n = cfg_.normal_sigma * cfg_.normal_sigma;

        obs.R_pos = Mat3::Zero();
        obs.R_pos.diagonal() = cfg_.position_sigma.cwiseProduct(cfg_.position_sigma);

        if (obs.in_camera_frame) {
            const Mat3 R_cw = cfg_.camera.R_world_cam.transpose();
            obs.p = R_cw * (a.p - cfg_.camera.position) + noise;
            obs.n = (R_cw * obs.n).normalized();
        } else {
            obs.p = a.p + noise;
        }
    }

    obs.valid = true;
    obs.reason = InvalidReason::None;

    if (anno) {
        anno->armor_index = best;
        anno->facing_cos = best_facing;
        anno->range = best_range;
        anno->in_fov = any_in_fov || !cfg_.camera.enabled;
    }
    return obs;
}

Observation GaussianSensor::observePnp(const ArmorTruth& armor, double t, std::uint64_t frame_index,
                                       int armor_index, double facing, double range, bool in_fov,
                                       ObservationTruth* anno) const {
    Observation obs;
    obs.t = t;
    if (!cfg_.camera.enabled) {
        obs.reason = InvalidReason::OutOfFov;
        return obs;
    }

    const PnpConfig& pnp = cfg_.pnp;
    const double w = pnp.armor_width;
    const double h = pnp.armor_height;
    const std::vector<cv::Point3f> obj{
        {0.f, static_cast<float>(w / 2), static_cast<float>(h / 2)},
        {0.f, static_cast<float>(-w / 2), static_cast<float>(h / 2)},
        {0.f, static_cast<float>(-w / 2), static_cast<float>(-h / 2)},
        {0.f, static_cast<float>(w / 2), static_cast<float>(-h / 2)},
    };

    const Mat3 R_wc = cfg_.camera.R_world_cam;
    const Vec3 eye = cfg_.camera.position;
    const double pitch_rad = pnp.armor_pitch_deg * kPi / 180.0;
    const Mat3 R_aw = (std::abs(pitch_rad) > 1e-9)
                          ? (armor.q.toRotationMatrix() *
                             Eigen::AngleAxisd(-pitch_rad, Vec3::UnitY()).toRotationMatrix())
                          : armor.q.toRotationMatrix();
    Mat3 R_ac = R_wc.transpose() * R_aw;
    R_ac.row(0) *= -1.0;
    R_ac.row(1) *= -1.0;
    const Vec3 t_cv = [&] {
        const Vec3 ps = R_wc.transpose() * (armor.p - eye);
        return Vec3(-ps.x(), -ps.y(), ps.z());
    }();
    if (t_cv.z() < 0.05) {
        obs.reason = InvalidReason::OutOfFov;
        return obs;
    }

    cv::Mat Rcv(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) Rcv.at<double>(r, c) = R_ac(r, c);
    }
    cv::Vec3d rvec_true;
    cv::Rodrigues(Rcv, rvec_true);
    const cv::Vec3d tvec_true(t_cv.x(), t_cv.y(), t_cv.z());
    const cv::Mat K = (cv::Mat_<double>(3, 3) << pnp.fx, 0.0, pnp.cx, 0.0, pnp.fy, pnp.cy, 0.0, 0.0, 1.0);
    const cv::Mat dist = (cv::Mat_<double>(1, 5) << pnp.k1, pnp.k2, pnp.p1, pnp.p2, pnp.k3);

    std::vector<cv::Point2f> pixels;
    cv::projectPoints(obj, rvec_true, tvec_true, K, dist, pixels);
    if (pnp.pixel_sigma > 0.0) {
        if (cfg_.colored.enabled && pixels.size() == 4) {
            const ColoredNoiseConfig& cn = cfg_.colored;
            const double dt_nom = nominalDt(cfg_);

            // 投影装甲板在像平面上的宽/高主轴方向（用于灯条光晕膨胀/收缩共模漂移）
            const auto norm2 = [](double x, double y, double fx, double fy) -> std::pair<double, double> {
                const double n = std::hypot(x, y);
                return (n > 1e-6) ? std::pair<double, double>{x / n, y / n}
                                  : std::pair<double, double>{fx, fy};
            };
            const auto [ew_x, ew_y] = norm2(
                static_cast<double>(pixels[0].x - pixels[1].x + pixels[3].x - pixels[2].x),
                static_cast<double>(pixels[0].y - pixels[1].y + pixels[3].y - pixels[2].y), 1.0, 0.0);
            const auto [eh_x, eh_y] = norm2(
                static_cast<double>(pixels[0].x - pixels[3].x + pixels[1].x - pixels[2].x),
                static_cast<double>(pixels[0].y - pixels[3].y + pixels[1].y - pixels[2].y), 0.0, 1.0);

            double w_shift = std::clamp(cn.pnp_shift_ratio, 0.0, 0.95);
            double w_scale = std::clamp(cn.pnp_scale_ratio, 0.0, 0.95);
            const double common_sq = w_shift * w_shift + w_scale * w_scale;
            if (common_sq > 0.95) {
                const double s = std::sqrt(0.95 / common_sq);
                w_shift *= s;
                w_scale *= s;
            }
            const double w_ind = std::sqrt(std::max(0.0, 1.0 - w_shift * w_shift - w_scale * w_scale));

            const auto ind = coloredMixVector<8>(cfg_.seed, frame_index, kChPnpIndBase, dt_nom,
                                                 cn.colored_ratio, cn.corr_time, cn.slow_ratio,
                                                 cn.slow_corr_time, cn.student_t_dof);
            const auto shift = coloredMixVector<2>(cfg_.seed, frame_index, kChPnpShiftBase, dt_nom,
                                                   cn.colored_ratio, cn.corr_time, cn.slow_ratio,
                                                   cn.slow_corr_time, cn.student_t_dof);
            const auto scale = coloredMixVector<2>(cfg_.seed, frame_index, kChPnpScaleBase, dt_nom,
                                                   cn.colored_ratio, cn.corr_time, cn.slow_ratio,
                                                   cn.slow_corr_time, cn.student_t_dof);

            constexpr std::array<double, 4> kSignW = {1.0, -1.0, -1.0, 1.0};
            constexpr std::array<double, 4> kSignH = {1.0, 1.0, -1.0, -1.0};
            for (std::size_t i = 0; i < 4; ++i) {
                const double du = w_ind * ind[2 * i] + w_shift * shift[0] +
                                  w_scale * (kSignW[i] * scale[0] * ew_x + kSignH[i] * scale[1] * eh_x);
                const double dv = w_ind * ind[2 * i + 1] + w_shift * shift[1] +
                                  w_scale * (kSignW[i] * scale[0] * ew_y + kSignH[i] * scale[1] * eh_y);
                pixels[i].x += static_cast<float>(du * pnp.pixel_sigma);
                pixels[i].y += static_cast<float>(dv * pnp.pixel_sigma);
            }

            // 单灯条重尾离群跳变（模拟反光/局部遮挡/灯条断裂导致的角点异常与 IPPE 歧义）
            Rng out_rng(mixKey(cfg_.seed, frame_index, kChPnpOutlier));
            if (cn.outlier_prob > 0.0 && cn.outlier_scale > 1.0 && out_rng.uniform() < cn.outlier_prob) {
                const bool left_bar = out_rng.uniform() < 0.5;
                const std::array<std::size_t, 2> bar_idx =
                    left_bar ? std::array<std::size_t, 2>{1, 2} : std::array<std::size_t, 2>{0, 3};
                const double extra = (cn.outlier_scale - 1.0) * pnp.pixel_sigma;
                const double bar_du = out_rng.gauss() * extra;
                const double bar_dv = out_rng.gauss() * extra;
                for (std::size_t idx : bar_idx) {
                    pixels[idx].x += static_cast<float>(bar_du + 0.35 * out_rng.gauss() * extra);
                    pixels[idx].y += static_cast<float>(bar_dv + 0.35 * out_rng.gauss() * extra);
                }
            }
        } else {
            Rng rng(mixKey(cfg_.seed, frame_index, kChPnp));
            for (auto& px : pixels) {
                px.x += static_cast<float>(rng.gauss() * pnp.pixel_sigma);
                px.y += static_cast<float>(rng.gauss() * pnp.pixel_sigma);
            }
        }
    }
    if (pnp.image_width > 0 && pnp.image_height > 0) {
        for (const auto& px : pixels) {
            if (px.x < 0.f || px.y < 0.f || px.x >= static_cast<float>(pnp.image_width) ||
                px.y >= static_cast<float>(pnp.image_height)) {
                obs.reason = InvalidReason::OutOfFov;
                return obs;
            }
        }
    }

    std::vector<cv::Mat> rvecs, tvecs;
    const int nsol = cv::solvePnPGeneric(obj, pixels, K, dist, rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
    struct Cand {
        PoseReading reading;
        double facing = -2.0;
        double rms = 1e9;
        Eigen::Matrix4d R = Eigen::Matrix4d::Identity();
    };
    const double pix_var = pnp.pixel_sigma * pnp.pixel_sigma;
    std::vector<Cand> cands;
    for (int i = 0; i < nsol; ++i) {
        cv::Vec3d ri, ti;
        if (rvecs[static_cast<std::size_t>(i)].rows == 3) {
            ri = cv::Vec3d(rvecs[static_cast<std::size_t>(i)].at<double>(0),
                           rvecs[static_cast<std::size_t>(i)].at<double>(1),
                           rvecs[static_cast<std::size_t>(i)].at<double>(2));
            ti = cv::Vec3d(tvecs[static_cast<std::size_t>(i)].at<double>(0),
                           tvecs[static_cast<std::size_t>(i)].at<double>(1),
                           tvecs[static_cast<std::size_t>(i)].at<double>(2));
        } else {
            continue;
        }
        if (ti[2] < 0.05) continue;
        Cand c;
        c.reading = readingFromPose(R_wc, eye, ri, ti);
        const Vec3 view = eye - c.reading.p;
        c.facing = view.norm() > 1e-9 ? c.reading.n.dot(view.normalized()) : -1.0;
        c.rms = reprojRms(obj, pixels, ri, ti, K, dist);
        c.R = poseToYpdCov(obj, ri, ti, K, dist, R_wc, eye, c.reading, pix_var);
        cands.push_back(std::move(c));
    }
    if (cands.empty()) {
        obs.reason = InvalidReason::NoVisibleArmor;
        return obs;
    }
    int best = 0;
    for (int i = 1; i < static_cast<int>(cands.size()); ++i) {
        if (cands[static_cast<std::size_t>(i)].facing > cands[static_cast<std::size_t>(best)].facing) best = i;
    }
    const Cand& chosen = cands[static_cast<std::size_t>(best)];
    obs.p = chosen.reading.p;
    obs.n = chosen.reading.n;
    if (pnp.optimize_yaw) {
        const double opt_yaw =
            optimizeArmorYaw(obs.p, pixels, R_wc, eye, obj, pnp, K, dist, chosen.reading.z[3]);
        const double pitch_rad_opt = pnp.armor_pitch_deg * kPi / 180.0;
        obs.n = Vec3(-std::cos(opt_yaw) * std::cos(pitch_rad_opt),
                     -std::sin(opt_yaw) * std::cos(pitch_rad_opt), std::sin(pitch_rad_opt))
                    .normalized();
    }
    obs.valid = true;
    obs.reason = InvalidReason::None;
    obs.R_n = 0.0;
    obs.R_pos.setZero();
    obs.R_ypd = chosen.R;
    obs.has_ypd_cov = true;
    obs.reproj_rms = chosen.rms;
    int alt = -1;
    for (int i = 0; i < static_cast<int>(cands.size()); ++i) {
        if (i == best) continue;
        if (alt < 0 || cands[static_cast<std::size_t>(i)].facing > cands[static_cast<std::size_t>(alt)].facing) {
            alt = i;
        }
    }
    if (alt >= 0) {
        const Cand& other = cands[static_cast<std::size_t>(alt)];
        obs.has_alt_pose = true;
        obs.z_alt = other.reading.z;
        obs.R_ypd_alt = other.R;
        obs.reproj_rms_alt = other.rms;
    }

    if (anno) {
        anno->armor_index = armor_index;
        anno->facing_cos = facing;
        anno->range = range;
        anno->in_fov = in_fov;
    }
    return obs;
}

}  // namespace sim

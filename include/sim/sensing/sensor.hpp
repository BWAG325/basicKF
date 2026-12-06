#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Geometry>

#include "sim/core/random.hpp"
#include "sim/core/types.hpp"

namespace sim {

/// 相机配置。R_world_cam 的列向量是相机三轴在世界系下的方向（列 2 = 光轴）。
struct CameraConfig {
    bool enabled = false;
    Vec3 position = Vec3(3.0, 0.0, 1.5);
    Vec3 target = Vec3(0.0, 0.0, 0.2);
    double fov_half_deg = 35.0;
    bool output_in_camera_frame = false;
    Mat3 R_world_cam = Mat3::Identity();
};

/// 由位置和目标点构造 look-at 旋转（相机 z 轴朝目标）。
Mat3 lookAtRotation(const Vec3& eye, const Vec3& target);

/// auto_aim Solver 的小装甲物点与哨兵相机内参。enabled 为 false 时观测仍是中心高斯。
struct PnpConfig {
    bool enabled = false;
    double pixel_sigma = 1.0;  ///< 每个角点像素的独立标准差
    double fx = 1818.3669452465165;
    double fy = 1822.494494078506;
    double cx = 751.062265747035;
    double cy = 530.4367155611213;
    double k1 = -0.077944626599568856;
    double k2 = 0.15447826031486889;
    double p1 = -0.0025714394278524674;
    double p2 = 0.00083016311301273629;
    double k3 = 0.0;
    double armor_width = 0.135;   ///< 与 SMALL_ARMOR_WIDTH 一致
    double armor_height = 0.056;  ///< 与 LIGHTBAR_LENGTH 一致
    double armor_pitch_deg = 0.0; ///< 装甲板仰角 [deg]（标准 RM 装甲板 15°，默认 0 兼容旧配置）
    bool optimize_yaw = false;    ///< true 时用 1° 网格最小化 4 角点重投影误差优化 armor yaw
    int image_width = 0;          ///< >0 时，任一角点出画幅就判这帧不可见
    int image_height = 0;
};

/// 实际 PnP 工况下的有色、各向异性、重尾噪声配置。
/// - enabled = false（默认）：退回原始逐轴独立白高斯噪声，兼容既有单测。
/// - enabled = true：
///   1) 常规观测模式（pnp.enabled = false）：
///      在相机视线系（LOS：横向 u_h、纵向 u_v、深度 u_r）生成时间相关（白噪 + 快/慢双时间尺度 AR(1)/OU）、
///      空间各向异性（深度误差 >> 横向误差，随距离 d^2 / d 及斜视角 1/|cos θ|^γ 放大）、
///      深度-法向偏航耦合、以及重尾（Student-t + 偶发离群脉冲）的 PnP 误差分布，
///      并输出对齐相机视线的完整 3x3 位置协方差 obs.R_pos。
///   2) 显式 PnP 投影模式（pnp.enabled = true）：
///      在 4 个装甲板角点像素上叠加时间相关的有色抖动、整体平移共模漂移、
///      灯条宽/高尺度共模膨胀漂移（零重投影误差但产生强有色深度漂移）以及单灯条重尾离群跳变。
struct ColoredNoiseConfig {
    bool enabled = false;

    // ---- 时间相关性（白噪基底 + 快/慢双时间尺度 AR(1)/OU）----
    double colored_ratio = 0.82;   ///< 有色分量振幅占比 α ∈ [0,1]（方差占比 α²）
    double corr_time = 0.20;       ///< 主有色相关时间常数 τ_fast [s]
    double slow_ratio = 0.35;      ///< 有色分量中慢漂移振幅占比 β ∈ [0,1]
    double slow_corr_time = 1.50;  ///< 慢漂移相关时间常数 τ_slow [s]

    // ---- 重尾与离群特性 ----
    double student_t_dof = 5.0;    ///< Student-t 自由度 ν（<=2 退化为纯高斯；5~6 接近实际 PnP 重尾）
    double outlier_prob = 0.02;    ///< 单帧偶发离群/误检/歧义跳变概率 ∈ [0,1]
    double outlier_scale = 3.5;    ///< 离群帧幅值放大倍数（>=1）

    // ---- PnP 视线几何误差结构（pnp.enabled = false 时生效）----
    double depth_ratio = 5.0;         ///< 名义距离正对时：深度 std / 横向 std（总 3D 能量对齐 position_sigma）
    double ref_range = 0.0;           ///< 距离缩放参考值 d_ref [m]；<=0 时自动取相机到 target 的名义距离
    double range_scale_min = 0.5;     ///< 距离倍率 d/d_ref 下限钳位
    double range_scale_max = 2.5;     ///< 距离倍率 d/d_ref 上限钳位
    double oblique_power = 0.75;      ///< 斜视角放大指数：(1 / |cos θ|)^oblique_power
    double min_facing_cos = 0.25;     ///< |cos θ| 下限钳位
    double depth_yaw_corr = 0.45;     ///< 深度误差与装甲板法向偏航误差的相关系数 ∈ [-0.95, 0.95]
    double normal_oblique_gain = 1.5; ///< 法向角误差在斜视角区的额外放大系数

    // ---- 显式像素 PnP 空间共模相关（pnp.enabled = true 时生效）----
    double pnp_shift_ratio = 0.45; ///< 4 角点整体平移共模振幅占比（云台微振/同步抖动）
    double pnp_scale_ratio = 0.55; ///< 4 角点宽/高尺度共模振幅占比（灯条光晕膨胀 → 强有色深度漂移）
};

struct SensorConfig {
    std::uint64_t seed = 42;
    Vec3 position_sigma = Vec3::Constant(0.01);  ///< 位置噪声 std（输出坐标系逐轴；有色模式下作名义 3D 尺度）
    double normal_sigma = 0.01;                  ///< 法向角噪声 std [rad]
    double dropout = 0.0;
    PnpConfig pnp{};
    ColoredNoiseConfig colored{};
    double max_range = 20.0;
    double facing_min_cos = 0.2;
    CameraConfig camera{};

    // ---- 观测时刻表（与仿真器 min_dt 完全独立）----
    double t0 = 0.0;
    double interval = 0.04;
    double jitter = 0.0;
    std::vector<double> intervals;
};

/// 生成非均匀的观测时刻表：times[k] = t0 + Σ interval_i。
std::vector<double> makeObservationTimes(const SensorConfig& cfg, std::size_t count);

/// 观测模型：位置高斯 + 法向小角度旋转噪声 + 可见性门限 + 独立丢帧。
/// 噪声/丢帧的钥匙是**第几帧**，不是时间，所以帧间隔可以任意不均匀。
class GaussianSensor {
public:
    explicit GaussianSensor(SensorConfig cfg = {});

    [[nodiscard]] const SensorConfig& config() const noexcept { return cfg_; }

    [[nodiscard]] Observation observeAt(const RobotTruth& truth,
                                        double t,
                                        std::uint64_t frame_index,
                                        ObservationTruth* anno = nullptr) const;

    /// 强制观测指定装甲板（用于“锁定一块板”的滤波对比）：
    /// 跳过朝向门限，但仍检查距离/FOV/丢帧。
    [[nodiscard]] Observation observeArmorAt(const RobotTruth& truth,
                                             double t,
                                             std::uint64_t frame_index,
                                             int armor_index,
                                             ObservationTruth* anno = nullptr) const;

    /// 当前帧最适合观测的装甲板下标（没有则 -1）。
    [[nodiscard]] int pickArmor(const RobotTruth& truth) const;

    [[nodiscard]] bool inFov(const Vec3& p_world) const;

private:
    SensorConfig cfg_;

    [[nodiscard]] Observation observePnp(const ArmorTruth& armor, double t,
                                         std::uint64_t frame_index, int armor_index,
                                         double facing, double range, bool in_fov,
                                         ObservationTruth* anno) const;
};

}  // namespace sim

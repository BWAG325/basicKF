#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace sim {

/// splitmix64：无状态哈希，用来把 (seed, sample_index, channel) 变成一条独立随机流。
inline std::uint64_t splitmix64(std::uint64_t x) noexcept {
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

inline std::uint64_t mixKey(std::uint64_t seed, std::uint64_t index, std::uint64_t channel) noexcept {
    return splitmix64(seed ^ splitmix64(index * 0x100000001B3ull + channel));
}

/// 由 key 派生的确定性随机流。
/// 关键点：没有「全局状态」——同一 key 无论何时、以何种顺序被求值，结果都一致。
class Rng {
public:
    explicit Rng(std::uint64_t seed) noexcept : s_(seed) {}

    [[nodiscard]] std::uint64_t next() noexcept {
        s_ += 0x9E3779B97F4A7C15ull;
        return splitmix64(s_);
    }

    /// [0, 1)
    [[nodiscard]] double uniform() noexcept {
        return static_cast<double>(next() >> 11) * 0x1.0p-53;
    }

    /// 标准正态（Box–Muller）
    [[nodiscard]] double gauss() noexcept {
        const double u1 = 1.0 - uniform();  // (0, 1]，避开 log(0)
        const double u2 = uniform();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(6.283185307179586476925 * u2);
    }

    /// Gamma(alpha, scale = 1)，Marsaglia–Tsang 方法（alpha > 0）。
    [[nodiscard]] double gamma(double alpha) noexcept {
        if (!(alpha > 0.0)) return 0.0;
        if (alpha < 1.0) {
            const double u = std::max(1.0 - uniform(), 1e-300);
            return gamma(alpha + 1.0) * std::pow(u, 1.0 / alpha);
        }
        const double d = alpha - 1.0 / 3.0;
        const double c = 1.0 / std::sqrt(9.0 * d);
        for (int iter = 0; iter < 64; ++iter) {
            double x = 0.0;
            double v = 0.0;
            do {
                x = gauss();
                v = 1.0 + c * x;
            } while (v <= 0.0);
            v = v * v * v;
            const double u = uniform();
            if (u < 1.0 - 0.0331 * (x * x) * (x * x)) return d * v;
            if (std::log(std::max(u, 1e-300)) < 0.5 * x * x + d * (1.0 - v + std::log(v))) {
                return d * v;
            }
        }
        return d;
    }

    /// 单位方差 Student-t（自由度 dof > 2）；dof <= 2 时退化为标准正态。
    [[nodiscard]] double studentT(double dof) noexcept {
        if (!(dof > 2.0)) return gauss();
        const double z = gauss();
        const double chi2 = 2.0 * gamma(0.5 * dof);
        return z * std::sqrt((dof - 2.0) / std::max(chi2, 1e-12));
    }

private:
    std::uint64_t s_;
};

/// 无状态平稳一阶高斯-马尔可夫（AR(1) / OU）有色随机向量生成器：
/// - 每一维独立、零均值、精确单位方差（Var = 1）；
/// - 仅依赖 (seed, frame_index, channel)，与求值顺序完全无关；
/// - 当 corr_time / dt 较大时自动按节点步长降采样并做方差归一化插值，保持 O(1) 有界开销；
/// - student_t_dof > 2 时用单位方差 Student-t 驱动，产生重尾（尖峰厚尾）创新。
template <std::size_t N>
[[nodiscard]] std::array<double, N> ar1UnitVector(std::uint64_t seed,
                                                  std::uint64_t frame_index,
                                                  std::uint64_t channel,
                                                  double dt,
                                                  double corr_time,
                                                  double student_t_dof = 0.0) noexcept {
    constexpr std::uint64_t kPastBase = 1ull << 32;
    std::array<double, N> out{};

    if (!(corr_time > 0.0) || !(dt > 0.0)) {
        Rng rng(mixKey(seed, kPastBase + frame_index, channel));
        for (std::size_t d = 0; d < N; ++d) out[d] = rng.studentT(student_t_dof);
        return out;
    }

    const double tau_frames = corr_time / dt;
    if (tau_frames <= 1e-6) {
        Rng rng(mixKey(seed, kPastBase + frame_index, channel));
        for (std::size_t d = 0; d < N; ++d) out[d] = rng.studentT(student_t_dof);
        return out;
    }

    const std::uint64_t stride =
        (tau_frames <= 18.0) ? 1ull : std::max<std::uint64_t>(1ull, static_cast<std::uint64_t>(std::floor(tau_frames / 15.0)));
    const double rho = std::exp(-static_cast<double>(stride) / tau_frames);
    if (rho < 1e-9) {
        Rng rng(mixKey(seed, kPastBase + frame_index, channel));
        for (std::size_t d = 0; d < N; ++d) out[d] = rng.studentT(student_t_dof);
        return out;
    }

    const double neg_ln_rho = -std::log(rho);
    const std::size_t M = std::clamp(
        static_cast<std::size_t>(std::ceil(6.907755278982137 / std::max(neg_ln_rho, 1e-9))),
        std::size_t{1}, std::size_t{256});

    const double rho2 = rho * rho;
    const double rho2m = std::pow(rho2, static_cast<double>(M));
    const double var_sum = (1.0 - rho2 > 1e-12) ? ((1.0 - rho2m) / (1.0 - rho2)) : static_cast<double>(M);
    const double inv_z = 1.0 / std::sqrt(std::max(var_sum, 1e-12));

    const std::uint64_t knot = frame_index / stride;
    const double frac =
        (stride == 1ull) ? 0.0 : static_cast<double>(frame_index % stride) / static_cast<double>(stride);

    std::array<double, N> s0{};
    std::array<double, N> w_last{};
    double weight = 1.0;
    for (std::size_t j = 0; j < M; ++j) {
        Rng rng(mixKey(seed, kPastBase + knot - static_cast<std::uint64_t>(j), channel));
        for (std::size_t d = 0; d < N; ++d) {
            const double w = rng.studentT(student_t_dof);
            s0[d] += weight * w;
            if (j + 1 == M) w_last[d] = w;
        }
        weight *= rho;
    }

    if (frac <= 0.0) {
        for (std::size_t d = 0; d < N; ++d) out[d] = s0[d] * inv_z;
        return out;
    }

    Rng rng_next(mixKey(seed, kPastBase + knot + 1ull, channel));
    const double rho2m_prev = (M > 1) ? std::pow(rho2, static_cast<double>(M - 1)) : 1.0;
    const double rho_eff =
        (M > 1) ? (rho * (1.0 - rho2m_prev) / std::max(1.0 - rho2m, 1e-12)) : 0.0;
    const double a = 1.0 - frac;
    const double b = frac;
    const double inv_interp = 1.0 / std::sqrt(std::max(1e-12, a * a + b * b + 2.0 * a * b * rho_eff));

    for (std::size_t d = 0; d < N; ++d) {
        const double w_next = rng_next.studentT(student_t_dof);
        const double y0 = s0[d] * inv_z;
        const double s1 = w_next + rho * s0[d] - weight * w_last[d];
        const double y1 = s1 * inv_z;
        out[d] = (a * y0 + b * y1) * inv_interp;
    }
    return out;
}

/// 混合「白噪基底 + 快有色 AR(1) + 慢漂移 AR(1)」的单位方差有色随机向量。
/// 使用 3 个连续 channel：[channel_base, channel_base + 1, channel_base + 2]。
template <std::size_t N>
[[nodiscard]] std::array<double, N> coloredMixVector(std::uint64_t seed,
                                                     std::uint64_t frame_index,
                                                     std::uint64_t channel_base,
                                                     double dt,
                                                     double colored_ratio,
                                                     double corr_time,
                                                     double slow_ratio,
                                                     double slow_corr_time,
                                                     double student_t_dof) noexcept {
    const double alpha = std::clamp(colored_ratio, 0.0, 1.0);
    const bool has_fast = corr_time > 0.0;
    const bool has_slow = slow_corr_time > 0.0 && slow_ratio > 0.0;

    if (alpha <= 0.0 || (!has_fast && !has_slow)) {
        return ar1UnitVector<N>(seed, frame_index, channel_base, dt, 0.0, student_t_dof);
    }

    const double beta = has_slow ? (has_fast ? std::clamp(slow_ratio, 0.0, 1.0) : 1.0) : 0.0;
    const double w_white = std::sqrt(std::max(0.0, 1.0 - alpha * alpha));
    const double w_fast = alpha * std::sqrt(std::max(0.0, 1.0 - beta * beta));
    const double w_slow = alpha * beta;

    std::array<double, N> out{};
    if (w_white > 0.0) {
        const auto w = ar1UnitVector<N>(seed, frame_index, channel_base, dt, 0.0, student_t_dof);
        for (std::size_t d = 0; d < N; ++d) out[d] += w_white * w[d];
    }
    if (w_fast > 0.0) {
        const auto cf = ar1UnitVector<N>(seed, frame_index, channel_base + 1ull, dt, corr_time, student_t_dof);
        for (std::size_t d = 0; d < N; ++d) out[d] += w_fast * cf[d];
    }
    if (w_slow > 0.0) {
        // 慢漂移由高斯驱动（平滑光照/曝光/外参慢变），重尾留给白噪与快相关通道
        const auto cs = ar1UnitVector<N>(seed, frame_index, channel_base + 2ull, dt, slow_corr_time, 0.0);
        for (std::size_t d = 0; d < N; ++d) out[d] += w_slow * cs[d];
    }
    return out;
}

}  // namespace sim

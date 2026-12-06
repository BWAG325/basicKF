#pragma once

#include <string>
#include <vector>

#include "sim/core/types.hpp"

namespace sim {

enum class WaypointMode { Trapezoid, Spline, Profile };
enum class WaypointLoopMode { Once, PingPong, Loop };
enum class SegmentConstraint { Auto, ConstVel, ConstAccel, BurstStop };

struct Waypoint {
    Vec3 pos = Vec3(4.5, 0.0, 0.2);
    double speed = -1.0;        ///< <=0 使用 default_speed [m/s]
    double accel = -1.0;        ///< <=0 使用 default_accel [m/s²]
    double dwell = 0.0;         ///< 在该航点停留/刹停时长 [s]
    double spin_rate = 0.0;     ///< 离开该航点时的自转角速度 [rad/s]
    bool has_spin_rate = false; ///< false 时沿用 default_spin

    // Profile 模式下的段约束（作用在从当前航点出发的轨迹段上）
    SegmentConstraint seg_type = SegmentConstraint::Auto;
    double target_speed = -1.0;    ///< const_vel / burst_stop 目标速度 [m/s] (<=0 用 default_speed)
    double target_accel = 0.0;     ///< const_accel 有符号切向加速度 / burst_stop 最大加速度 [m/s²]
    bool has_target_accel = false; ///< false 时用 default_accel
};

struct WaypointConfig {
    WaypointMode mode = WaypointMode::Trapezoid;
    WaypointLoopMode loop_mode = WaypointLoopMode::PingPong;
    double default_speed = 2.5;
    double default_accel = 4.0;
    double default_spin = 0.0;
    double max_speed = -1.0;          ///< 物理最高速度约束 [m/s] (<=0 不限制)
    double max_accel = -1.0;          ///< 物理最高加速度约束 [m/s²] (<=0 不限制)
    double max_jerk = -1.0;           ///< 物理最高加加速度约束 [m/s³] (<=0 不限制)
    bool constrain_positions = false; ///< 是否自动调整航点位置以满足物理约束
    std::vector<Waypoint> points;
};

struct FittedSegmentInfo {
    int segment_index = 0;   ///< 段编号（含往返段时顺序编号）
    int from_point = 0;      ///< 起点在原始 points 中的下标
    int to_point = 0;        ///< 终点在原始 points 中的下标
    bool is_return = false;  ///< pingpong 返回段标记
    std::string constraint;  ///< "auto" | "const_vel" | "const_accel" | "burst_stop"
    double length = 0.0;     ///< 段长 [m]
    double duration = 0.0;   ///< 拟合运动时长（不含 dwell）[s]
    double v_start = 0.0;    ///< 拟合段首速度 [m/s]
    double v_end = 0.0;      ///< 拟合段尾速度 [m/s]
    double v_peak = 0.0;     ///< 段内峰值速度 [m/s]
    double a_fitted = 0.0;   ///< 拟合切向加速度（复合/曲线段取峰值）[m/s²]
    double j_fitted = 0.0;        ///< 拟合加加速度峰值 [m/s³]
    bool adjusted = false;        ///< 约束冲突/超限时自动修正标记
    bool limit_violated = false;  ///< 是否超出物理约束上限
    std::string note;        ///< 拟合说明
};

struct WaypointPlan {
    std::vector<Control> controls;
    Vec3 initial_pos = Vec3::Zero();
    Vec3 initial_vel = Vec3::Zero();
    bool loop = false;
    double cycle_duration = 0.0;
    std::vector<FittedSegmentInfo> segments;
    std::vector<Vec3> resolved_points; ///< 最终航点位置（启用点位约束时为修正后坐标）
    double peak_speed = 0.0;           ///< 全轨迹峰值速度 [m/s]
    double peak_accel = 0.0;           ///< 全轨迹峰值加速度 [m/s²]
    double peak_jerk = 0.0;            ///< 全轨迹峰值加加速度 [m/s³]
    double max_position_shift = 0.0;   ///< 航点最大位移修正量 [m]
    bool limits_satisfied = true;      ///< 是否满足所有启用的物理约束
};

/// 按物理约束 (max_speed / max_accel / max_jerk) 迭代修正 cfg.points 位置，返回是否全部满足约束。
bool constrainWaypointPositions(WaypointConfig& cfg, double* out_max_shift = nullptr);

/// 将航点列表编译为可直接输入 PlanController 的全向控制段序列。
/// 失败（如航点数 < 2 或参数非法）抛出 std::runtime_error。
WaypointPlan buildWaypointPlan(const WaypointConfig& cfg);

}  // namespace sim

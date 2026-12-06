// 3D 仿真器契约测试：四元数姿态、三维积分、控制段切换、非均匀观测。

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "sim/config.hpp"
#include "sim/core/paths.hpp"
#include "sim/motion/controller.hpp"
#include "sim/motion/integrator.hpp"
#include "sim/motion/preset.hpp"
#include "sim/motion/waypoint.hpp"
#include "sim/sensing/sensor.hpp"
#include "sim/simulator.hpp"

namespace {

int g_fail = 0;

void check(bool ok, const std::string& what) {
    if (!ok) {
        std::cerr << "[FAIL] " << what << "\n";
        ++g_fail;
    }
}

void checkNear(double got, double want, double tol, const std::string& what) {
    if (!(std::abs(got - want) <= tol)) {
        std::cerr << "[FAIL] " << what << ": got " << got << " want " << want << " (tol " << tol << ")\n";
        ++g_fail;
    }
}

sim::RobotGeometry makeGeom() {
    sim::RobotGeometry g;
    g.armor_count = 4;
    return g;
}

sim::RobotState makeState(double speed = 0.0) {
    sim::RobotState s;
    s.p = sim::Vec3(0.0, 0.0, 0.18);
    s.speed = speed;
    s.v = sim::Vec3(speed, 0.0, 0.0);
    return s;
}

sim::Simulator makeSim(std::unique_ptr<sim::IController> c = nullptr, double min_dt = 0.001) {
    return sim::Simulator(makeGeom(), makeState(), std::move(c), min_dt);
}

sim::Simulator makeSim(const sim::RobotState& init, std::unique_ptr<sim::IController> c = nullptr,
                       double min_dt = 0.001) {
    return sim::Simulator(makeGeom(), init, std::move(c), min_dt);
}

// ---------------------------------------------------------------------------
// 积分
// ---------------------------------------------------------------------------

void testStraightAccel() {
    sim::Control c;
    c.accel = 2.0;

    sim::Simulator sim = makeSim();
    sim.step(1.0, c);

    checkNear(sim.state().speed, 2.0, 1e-12, "匀加速: v = at");
    checkNear(sim.state().p.x(), 1.0, 1e-12, "匀加速: p = ½at²");
    checkNear(sim.state().a.x(), 2.0, 1e-12, "匀加速: a = accel");
}

void testJerk() {
    sim::Control c;
    c.jerk = 2.0;

    sim::Simulator sim = makeSim();
    sim.step(1.0, c);

    checkNear(sim.state().speed, 1.0, 1e-12, "jerk: v = ½jt²");
    checkNear(sim.state().p.x(), 1.0 / 3.0, 1e-12, "jerk: p = jt³/6");
    checkNear(sim.state().accel, 2.0, 1e-12, "jerk: a = jt");
}

void testStop() {
    sim::Simulator sim = makeSim(makeState(2.0));
    sim::Control c;
    c.jerk = -4.0;

    sim.step(1.0, c);
    checkNear(sim.state().p.x(), 4.0 / 3.0, 1e-12, "jerk 刹停: 位移 = ∫(2-2τ²)");
    checkNear(sim.state().speed, 0.0, 1e-12, "jerk 刹停: v = 0");

    c.jerk = -4.0;
    sim.step(1.0, c);
    checkNear(sim.state().p.x(), 4.0 / 3.0, 1e-12, "停住后不再移动");
}

void testCircle() {
    sim::Control c;
    c.angular_rate = sim::Vec3(0.0, 0.0, 1.0);

    sim::Simulator sim = makeSim(makeState(2.0));
    sim.step(1.0, c);

    const sim::Vec3 want(2.0 * std::sin(1.0), 2.0 * (1.0 - std::cos(1.0)), 0.18);
    checkNear((sim.state().p - want).norm(), 0.0, 1e-9, "圆周: 位置闭式解");
    checkNear(sim.state().a.norm(), 2.0, 1e-9, "圆周: |a| = s·ω");
}

void testPitch() {
    sim::Control c;
    c.angular_rate = sim::Vec3(0.0, sim::kPi / 2.0, 0.0);  // 绕 body y 转 90°

    sim::Simulator sim = makeSim(makeState(1.0));
    sim.step(1.0, c);

    checkNear(sim.state().v.z(), -1.0, 1e-9, "pitch: 车头转 90° 后速度朝 -z");
    checkNear(sim.state().p.x(), 2.0 / sim::kPi, 1e-9, "pitch: x 位移 = 2/π");
    checkNear(sim.state().p.z() - 0.18, -2.0 / sim::kPi, 1e-9, "pitch: z 位移 = -2/π");
    checkNear(sim.state().q.norm(), 1.0, 1e-12, "姿态四元数保持单位长度");
}

void testQuatStaysUnit() {
    sim::Simulator sim = makeSim(makeState(1.5));
    sim::Control c;
    c.angular_rate = sim::Vec3(0.7, -0.4, 1.3);

    for (int i = 0; i < 1000; ++i) sim.step(0.01, c);
    checkNear(sim.state().q.norm(), 1.0, 1e-12, "长时间积分后四元数仍为单位长度");
}

// ---------------------------------------------------------------------------
// 增量推进 / 时间分辨率
// ---------------------------------------------------------------------------

void testSplitEquivalence() {
    sim::Control c;
    c.accel = 2.0;
    c.angular_rate = sim::Vec3(0.0, 0.0, 0.7);
    c.spin_rate = 3.0;

    sim::Simulator a = makeSim(makeState(1.0));
    a.step(0.5, c);

    sim::Simulator b = makeSim(makeState(1.0));
    for (int i = 0; i < 50; ++i) b.step(0.01, c);

    checkNear((a.state().p - b.state().p).norm(), 0.0, 1e-9, "一大步 = 50 小步（位置）");
    checkNear((a.state().v - b.state().v).norm(), 0.0, 1e-9, "一大步 = 50 小步（速度）");
    checkNear((a.state().q.coeffs() - b.state().q.coeffs()).norm(), 0.0, 1e-9, "一大步 = 50 小步（姿态）");
}

void testMinDtConvergence() {
    sim::Control c;
    c.accel = 1.0;
    c.angular_rate = sim::Vec3(0.0, 0.2, 0.9);

    sim::Simulator coarse = makeSim(makeState(1.0), nullptr, 1e-3);
    sim::Simulator fine = makeSim(makeState(1.0), nullptr, 1e-4);

    for (int i = 0; i < 200; ++i) {
        coarse.step(0.01, c);
        fine.step(0.01, c);
    }
    checkNear((coarse.state().p - fine.state().p).norm(), 0.0, 1e-8, "min_dt 越小结果越收敛");
}

void testPlanDuration() {
    auto mkplan = [] {
        std::vector<sim::Control> p(2);
        p[0].accel = 2.0;
        p[0].duration = 0.3;
        p[1].angular_rate = sim::Vec3(0.0, 0.0, 1.0);
        p[1].duration = 0.2;
        return p;
    };

    sim::Simulator a = makeSim(makeState(1.0), std::make_unique<sim::PlanController>(mkplan()));
    a.step(0.5);

    sim::Simulator b = makeSim(makeState(1.0), std::make_unique<sim::PlanController>(mkplan()));
    b.step(0.3);
    b.step(0.2);

    sim::Simulator c = makeSim(makeState(1.0), std::make_unique<sim::PlanController>(mkplan()));
    for (int i = 0; i < 10; ++i) c.step(0.05);

    checkNear((a.state().p - b.state().p).norm(), 0.0, 1e-9, "跨段一步 = 两段两步");
    checkNear((a.state().p - c.state().p).norm(), 0.0, 1e-9, "跨段一步 = 十小步");
}

void testExplicitControl() {
    std::vector<sim::Control> plan(2);
    plan[0].accel = 1.0;
    plan[0].duration = 0.2;
    plan[1].accel = 0.0;
    plan[1].duration = 0.2;

    auto pc = std::make_unique<sim::PlanController>(plan);
    auto* raw = pc.get();
    sim::Simulator sim = makeSim(makeState(), std::move(pc));

    sim.step(0.1);
    check(raw->remaining() == 1, "默认推进应取走第一段控制");

    sim.step(0.1, sim::Control{});
    check(raw->remaining() == 1, "显式控制不应消耗计划队列");

    const double v_before = sim.state().speed;
    sim.step(0.1);
    check(sim.state().speed > v_before, "之后回到计划继续加速");
}

void testPlanLoop() {
    std::vector<sim::Control> plan(1);
    plan[0].angular_rate = sim::Vec3(0.0, 0.0, 1.0);
    plan[0].duration = 0.5;

    // 循环 = 每圈结束重置回初值重放：t = k·0.5 + r 的状态应等于非循环仿真 t = r 的状态
    sim::Simulator loopSim(makeGeom(), makeState(2.0),
                           std::make_unique<sim::PlanController>(plan, true), 0.001);
    sim::Simulator ref(makeGeom(), makeState(2.0),
                       std::make_unique<sim::PlanController>(plan, false), 0.001);

    loopSim.advanceTo(2.25);  // 4 圈 + 0.25
    ref.advanceTo(0.25);

    checkNear((loopSim.state().p - ref.state().p).norm(), 0.0, 1e-9, "循环每圈重置回初值（位置）");
    checkNear((loopSim.state().v - ref.state().v).norm(), 0.0, 1e-9, "循环每圈重置回初值（速度）");
    checkNear(loopSim.time(), 2.25, 1e-12, "仿真时钟不回退");
}

void testPlanSeam() {
    sim::RobotGeometry g;
    g.armor_count = 4;
    const sim::RobotState init = makeState();

    std::vector<sim::Control> accel_only(1);
    accel_only[0].accel = 2.0;
    accel_only[0].duration = 1.0;
    const auto bad = sim::checkPlanSeam(g, init, accel_only, 1e-3);
    check(bad.warn, "只加速、不回初速 → 接缝应告警");
    checkNear(bad.dv, 2.0, 1e-6, "接缝速度差应等于末速度");

    std::vector<sim::Control> closed(2);
    closed[0].accel = 2.0;
    closed[0].duration = 1.0;
    closed[1].accel = -2.0;
    closed[1].duration = 1.0;
    const auto good = sim::checkPlanSeam(g, init, closed, 1e-3);
    check(!good.warn, "加速后等减速回 0 → 接缝闭合");
    checkNear(good.dv, 0.0, 1e-9, "闭合时速度差为 0");
}

void testRandomDeterminism() {
    sim::RandomController::Config cfg;
    cfg.seed = 5;
    cfg.min_pitch_rate = -0.3;
    cfg.max_pitch_rate = 0.3;

    sim::Simulator a = makeSim(makeState(), std::make_unique<sim::RandomController>(cfg));
    sim::Simulator b = makeSim(makeState(), std::make_unique<sim::RandomController>(cfg));

    for (int i = 0; i < 200; ++i) {
        a.step(0.02);
        b.step(0.02);
    }
    checkNear((a.state().p - b.state().p).norm(), 0.0, 1e-12, "同 seed 随机运动应完全一致");
    checkNear((a.state().q.coeffs() - b.state().q.coeffs()).norm(), 0.0, 1e-12, "同 seed 姿态一致");
}

// ---------------------------------------------------------------------------
// 几何 / 观测时刻表 / 观测
// ---------------------------------------------------------------------------

void testArmorGeometry() {
    sim::RobotGeometry g;
    g.armor_count = 4;
    g.armor_radius = 0.22;
    g.armor_dz = 0.05;

    const sim::Vec3 c(1.0, 2.0, 0.18);
    const sim::Quat body = sim::Quat(Eigen::AngleAxisd(0.3, sim::Vec3::UnitY()));

    const auto armors = sim::makeArmors(g, c, body, 0.7);
    const double expect_r = std::hypot(g.armor_radius, g.armor_dz);

    for (int i = 0; i < 4; ++i) {
        const auto& a = armors[static_cast<std::size_t>(i)];
        checkNear(a.n.norm(), 1.0, 1e-12, "法向必须是单位向量");
        checkNear((a.p - c).norm(), expect_r, 1e-12, "板中心到车体中心的距离固定");
        checkNear(a.up.norm(), 1.0, 1e-12, "up 必须是单位向量");
        checkNear(a.n.dot(a.up), 0.0, 1e-12, "法向与 up 正交");
    }

    check(std::abs(armors[0].n.y()) > 1e-3 || std::abs(armors[0].n.z()) > 1e-3,
          "车体姿态变化应传导到装甲板法向");
}

void testObservationSchedule() {
    sim::SensorConfig cfg;
    cfg.t0 = 0.1;
    cfg.interval = 0.04;
    cfg.jitter = 0.01;
    cfg.seed = 3;

    const auto a = sim::makeObservationTimes(cfg, 500);
    const auto b = sim::makeObservationTimes(cfg, 500);
    check(a == b, "观测时刻表应由 seed 唯一决定");
    checkNear(a[0], cfg.t0, 1e-12, "第一帧时刻应为 t0");

    bool nonuniform = false;
    for (std::size_t k = 1; k < a.size(); ++k) {
        const double d = a[k] - a[k - 1];
        check(d > 0.0, "帧间隔必须为正");
        check(d >= cfg.interval - cfg.jitter - 1e-12 && d <= cfg.interval + cfg.jitter + 1e-12,
              "帧间隔应落在 [interval-jitter, interval+jitter]");
        if (std::abs(d - cfg.interval) > 1e-9) nonuniform = true;
    }
    check(nonuniform, "jitter > 0 时帧间隔应非均匀");

    cfg.intervals = {0.05, 0.02, 0.08};
    const auto c = sim::makeObservationTimes(cfg, 7);
    checkNear(c[1] - c[0], 0.05, 1e-12, "显式间隔 1");
    checkNear(c[2] - c[1], 0.02, 1e-12, "显式间隔 2");
    checkNear(c[3] - c[2], 0.08, 1e-12, "显式间隔 3");
    checkNear(c[4] - c[3], 0.05, 1e-12, "显式间隔循环使用");
}

sim::SensorConfig frontCameraSensor() {
    sim::SensorConfig cfg;
    cfg.seed = 7;
    cfg.interval = 0.04;
    cfg.jitter = 0.01;
    cfg.position_sigma = sim::Vec3(0.01, 0.02, 0.03);
    cfg.normal_sigma = 0.02;
    cfg.dropout = 0.0;
    cfg.camera.enabled = true;
    cfg.camera.position = sim::Vec3(3.0, 0.0, 1.0);
    cfg.camera.target = sim::Vec3(0.0, 0.0, 0.18);
    return cfg;
}

void testSensorStats() {
    const sim::Simulator sim = makeSim();
    const sim::RobotTruth truth = sim.truth();

    const sim::SensorConfig cfg = frontCameraSensor();
    const sim::GaussianSensor sensor(cfg);

    const int N = 20000;
    const auto times = sim::makeObservationTimes(cfg, N);

    sim::Observation last;
    sim::Vec3 sum = sim::Vec3::Zero();
    sim::Vec3 sum2 = sim::Vec3::Zero();
    double nx = 0.0, nx2 = 0.0, ny = 0.0, ny2 = 0.0;
    int valid = 0;

    for (int i = 0; i < N; ++i) {
        sim::ObservationTruth anno;
        const sim::Observation obs =
            sensor.observeAt(truth, times[static_cast<std::size_t>(i)], static_cast<std::uint64_t>(i), &anno);
        if (!obs.valid) continue;
        ++valid;
        last = obs;

        const sim::ArmorTruth& a = truth.armors[static_cast<std::size_t>(anno.armor_index)];
        const sim::Vec3 r = obs.p - a.p;
        sum += r;
        sum2 += r.cwiseProduct(r);

        const sim::Vec3 e = obs.n - a.n;
        const sim::Vec3 t1 = a.up.cross(a.n).normalized();
        const sim::Vec3 t2 = a.n.cross(t1);
        nx += e.dot(t1);
        nx2 += e.dot(t1) * e.dot(t1);
        ny += e.dot(t2);
        ny2 += e.dot(t2) * e.dot(t2);
    }

    check(valid == N, "静态正对相机时应每帧都有效");
    const sim::Vec3 mean = sum / static_cast<double>(N);
    const sim::Vec3 var = sum2 / static_cast<double>(N) - mean.cwiseProduct(mean);
    for (int k = 0; k < 3; ++k) {
        const double sigma = cfg.position_sigma[k];
        checkNear(mean[k], 0.0, 5.0 * sigma / std::sqrt(static_cast<double>(N)), "位置噪声均值应为 0");
        checkNear(std::sqrt(var[k]), sigma, 0.05 * sigma, "位置噪声标准差应与配置一致");
    }

    const double s1 = std::sqrt(nx2 / N - (nx / N) * (nx / N));
    const double s2 = std::sqrt(ny2 / N - (ny / N) * (ny / N));
    checkNear(std::sqrt(0.5 * (s1 * s1 + s2 * s2)), cfg.normal_sigma, 0.12 * cfg.normal_sigma,
              "法向角噪声应与配置一致");
    checkNear(last.n.norm(), 1.0, 1e-9, "观测法向应是单位向量");
}

void testNoiseKeyedByFrame() {
    const sim::Simulator sim = makeSim();
    const sim::RobotTruth truth = sim.truth();
    const sim::GaussianSensor sensor(frontCameraSensor());

    const sim::Observation a = sensor.observeAt(truth, 1.0, 5);
    const sim::Observation b = sensor.observeAt(truth, 99.0, 5);
    checkNear((a.p - b.p).norm(), 0.0, 1e-15, "噪声只由帧号决定，与时间戳无关");
    checkNear((a.n - b.n).norm(), 0.0, 1e-15, "法向噪声只由帧号决定");

    const sim::Observation c = sensor.observeAt(truth, 1.0, 6);
    check((a.p - c.p).norm() > 1e-9, "不同帧号的噪声应不同");
}

void testSensorDeterminism() {
    const sim::Simulator sim = makeSim();
    const sim::RobotTruth truth = sim.truth();

    sim::SensorConfig cfg = frontCameraSensor();
    cfg.dropout = 0.3;
    const sim::GaussianSensor sensor(cfg);

    const auto times = sim::makeObservationTimes(cfg, 300);
    std::vector<sim::Observation> forward;
    forward.reserve(times.size());
    for (std::size_t k = 0; k < times.size(); ++k) {
        forward.push_back(sensor.observeAt(truth, times[k], static_cast<std::uint64_t>(k)));
    }

    std::vector<std::size_t> order(times.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::mt19937_64 rng(5);
    std::shuffle(order.begin(), order.end(), rng);

    bool same = true;
    for (std::size_t idx : order) {
        const sim::Observation got = sensor.observeAt(truth, times[idx], static_cast<std::uint64_t>(idx));
        if (got.valid != forward[idx].valid) same = false;
        if (got.valid && forward[idx].valid && (got.p != forward[idx].p || got.n != forward[idx].n)) same = false;
    }
    check(same, "观测必须与求值顺序无关（无状态随机数）");
}

void testCameraFrame() {
    const sim::Simulator sim = makeSim();
    const sim::RobotTruth truth = sim.truth();

    sim::SensorConfig cfg = frontCameraSensor();
    cfg.position_sigma = sim::Vec3(0.001, 0.001, 0.001);
    cfg.camera.position = sim::Vec3(2.0, -1.0, 1.5);
    cfg.camera.output_in_camera_frame = true;

    const sim::GaussianSensor sensor(cfg);
    sim::ObservationTruth anno;
    const sim::Observation obs = sensor.observeAt(truth, 0.0, 0, &anno);

    check(obs.valid, "相机系输出时观测应有效");
    check(obs.in_camera_frame, "in_camera_frame 标志应置位");

    const sim::Vec3 ref = truth.armors[static_cast<std::size_t>(anno.armor_index)].p;
    const double expect_range = (ref - cfg.camera.position).norm();
    checkNear(obs.p.norm(), expect_range, 1e-2, "相机系下 |p| 应等于到相机的距离");
    check(obs.p.z() > 0.0, "相机系下 z 应大于 0（在相机前方）");
    checkNear(obs.n.norm(), 1.0, 1e-9, "相机系法向仍是单位向量");
}

// ---------------------------------------------------------------------------
// 预设 / 配置
// ---------------------------------------------------------------------------

void testPresetCircle() {
    sim::PresetParams p;
    p.speed = 2.0;
    p.radius = 1.0;
    p.accel = 2.0;
    p.duration = 5.0;

    const auto plan = sim::makePresetControls("circle", p);
    check(plan.size() == 2, "circle 预设应为两段（加速 + 绕圈）");

    sim::Simulator sim = makeSim(makeState(), std::make_unique<sim::PlanController>(plan), 0.001);
    sim.advanceTo(2.0);
    checkNear(sim.state().speed, 2.0, 1e-9, "circle: 加速结束速度 = 2 m/s");
    checkNear(sim.state().a.norm(), 4.0, 1e-6, "circle: 向心加速度 = v²/R");

    sim.advanceTo(2.5);
    const sim::Vec3 A = sim.state().p;
    sim.advanceTo(3.0);
    const sim::Vec3 B = sim.state().p;
    sim.advanceTo(3.5);
    const sim::Vec3 C = sim.state().p;
    const double ab = (B - A).norm();
    const double bc = (C - B).norm();
    const double ca = (A - C).norm();
    const double R = (ab * bc * ca) / (2.0 * (B - A).cross(C - A).norm());
    checkNear(R, 1.0, 1e-6, "circle: 轨迹半径 = radius");
}

void testPresetForever() {
    sim::PresetParams p;
    p.speed = 2.0;
    p.radius = 1.0;
    p.accel = 2.0;
    p.duration = 5.0;
    p.forever = true;

    const auto plan = sim::makePresetControls("circle", p);
    check(plan.size() == 2, "circle forever 仍为两段");
    check(std::isinf(plan.back().duration), "forever: 最后一段时长应为无穷");

    sim::Simulator sim = makeSim(makeState(), std::make_unique<sim::PlanController>(plan), 0.001);
    sim.advanceTo(30.0);
    checkNear(sim.state().speed, 2.0, 1e-9, "forever: 30s 后仍保持 2 m/s");
    checkNear(sim.state().a.norm(), 4.0, 1e-6, "forever: 向心加速度保持");

    sim.advanceTo(30.5);
    const sim::Vec3 A = sim.state().p;
    sim.advanceTo(31.0);
    const sim::Vec3 B = sim.state().p;
    sim.advanceTo(31.5);
    const sim::Vec3 C = sim.state().p;
    const double R = ((B - A).norm() * (C - B).norm() * (A - C).norm()) /
                     (2.0 * (B - A).cross(C - A).norm());
    checkNear(R, 1.0, 1e-6, "forever: 半径始终保持不变");

    // 有限模式仍然会结束
    p.forever = false;
    const auto finite = sim::makePresetControls("circle", p);
    check(!std::isinf(finite.back().duration), "forever=false 时最后一段应有限");
}

void testPresetNames() {
    const auto names = sim::presetNames();
    check(std::find(names.begin(), names.end(), "circle") != names.end(), "预设列表应包含 circle");
    check(std::find(names.begin(), names.end(), "straight") != names.end(), "预设列表应包含 straight");
    check(sim::makePresetControls("no_such_preset", {}).empty(), "未知预设应返回空序列");

    const auto idle = sim::makePresetControls("idle", {});
    check(idle.size() == 1 && idle[0].accel == 0.0 && idle[0].angular_rate.norm() == 0.0,
          "idle 应为一段零控制");
}

void testConfigFiles() {
    const std::string dir = sim::resolvePath("configs/sim/");
    for (const std::string name : {"rm_straight_spin.yaml", "rm_random.yaml", "rm_circle.yaml", "rm_weave.yaml", "rm_loop.yaml"}) {
        auto setup = sim::loadSimSetup(dir + name);
        sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);
        const sim::GaussianSensor sensor(setup.sensor);

        const auto times = sim::makeObservationTimes(setup.sensor, 120);
        int valid = 0;
        for (std::size_t k = 0; k < times.size(); ++k) {
            const sim::RobotTruth tr = sim.advanceTo(times[k]);
            sim::ObservationTruth anno;
            const sim::Observation obs =
                sensor.observeAt(tr, times[k], static_cast<std::uint64_t>(k), &anno);
            if (obs.valid) ++valid;
            check(tr.chassis.p.allFinite(), name + ": 真值必须有限");
            check(obs.p.allFinite(), name + ": 观测必须有限");
            checkNear(tr.chassis.t, times[k], 1e-9, name + ": 推进后时间应与观测时刻一致");
        }
        check(valid > 60, name + ": 大部分帧应有有效观测");
    }
}

void testEllipseController() {
    const std::string dir = sim::resolvePath("configs/sim/");
    auto setup = sim::loadSimSetup(dir + "rm_ellipse_spin.yaml");
    sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);

    const double a = 2.0, b = 1.2;
    double max_err = 0.0;
    for (int k = 0; k <= 500; ++k) {
        sim.advanceTo(k * 0.02);
        const sim::Vec3 p = sim.truth().chassis.p;
        const double e = std::abs(p.x() * p.x() / (a * a) + p.y() * p.y() / (b * b) - 1.0);
        max_err = std::max(max_err, e);
    }
    check(max_err < 0.03, "ellipse: 轨迹应落在 x²/a² + y²/b² = 1 上（max_err=" +
                              std::to_string(max_err) + "）");

    // 变速版：轨迹仍在椭圆上，且速度确实有起伏
    auto setup2 = sim::loadSimSetup(dir + "rm_ellipse_var_spin.yaml");
    sim::Simulator sim2(setup2.geometry, setup2.initial, std::move(setup2.controller), setup2.min_dt);
    double max_err2 = 0.0;
    double vmin = 1e9, vmax = -1e9;
    for (int k = 0; k <= 800; ++k) {
        sim2.advanceTo(k * 0.02);
        const sim::RobotTruth tr = sim2.truth();
        const sim::Vec3 p = tr.chassis.p;
        max_err2 = std::max(max_err2, std::abs(p.x() * p.x() / (a * a) + p.y() * p.y() / (b * b) - 1.0));
        const double v = tr.chassis.v.norm();
        vmin = std::min(vmin, v);
        vmax = std::max(vmax, v);
    }
    check(max_err2 < 0.04, "ellipse(var): 变速时轨迹仍应在椭圆上（max_err=" +
                               std::to_string(max_err2) + "）");
    check(vmax / std::max(1e-6, vmin) > 1.3, "ellipse(var): 速度应有明显起伏");
}

void testArmorRingShape() {
    const std::string dir = sim::resolvePath("configs/sim/");
    auto setup = sim::loadSimSetup(dir + "rm_ellipse_ring_spin.yaml");
    sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);
    const sim::RobotTruth tr = sim.truth();

    double dmin = 1e9, dmax = 0.0;
    for (int i = 0; i < tr.armor_count; ++i) {
        const double d = (tr.armors[static_cast<std::size_t>(i)].p - tr.chassis.p).norm();
        dmin = std::min(dmin, d);
        dmax = std::max(dmax, d);
    }
    check(dmax > 0.40 && dmin < 0.12, "椭圆装甲环：到车体中心的距离应随角度变化");
}

void testAllSimConfigs() {
    const std::filesystem::path dir = sim::resolvePath("configs/sim/");
    int count = 0;
    for (const auto& e : std::filesystem::directory_iterator(dir)) {
        if (e.path().extension() != ".yaml") continue;
        ++count;
        const std::string name = e.path().filename().string();

        auto setup = sim::loadSimSetup(e.path().string());
        sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);
        for (int k = 0; k <= 100; ++k) sim.advanceTo(k * 0.02);

        const sim::RobotTruth tr = sim.truth();
        check(std::isfinite(tr.chassis.p.norm()) && std::isfinite(tr.chassis.v.norm()) &&
                  std::isfinite(tr.chassis.q.norm()),
              name + ": 2 s 后状态应有限");
        check(tr.armor_count > 0, name + ": 应有装甲板");

        const sim::GaussianSensor sensor(setup.sensor);
        int valid = 0;
        for (int k = 0; k < 40; ++k) {
            const double t = 2.0 + k * 0.04;
            sim.advanceTo(t);
            const sim::Observation obs = sensor.observeAt(sim.truth(), t, static_cast<std::uint64_t>(k));
            valid += obs.valid ? 1 : 0;
        }
        check(valid > 0, name + ": 2 s 后应至少有一次有效观测");
    }
    check(count >= 14, "configs/sim 应覆盖全部工况（当前 " + std::to_string(count) + " 个）");
}

void testArmorRingOffset() {
    const std::string dir = sim::resolvePath("configs/sim/");
    auto setup = sim::loadSimSetup(dir + "rm_offset_circle_spin.yaml");
    sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);
    const sim::RobotTruth tr = sim.truth();

    double dmin = 1e9, dmax = 0.0;
    for (int i = 0; i < tr.armor_count; ++i) {
        const double d = (tr.armors[static_cast<std::size_t>(i)].p - tr.chassis.p).norm();
        dmin = std::min(dmin, d);
        dmax = std::max(dmax, d);
    }
    check(dmax > 0.33 && dmin < 0.12, "偏心圆环：到车体中心的距离应有明显变化");
}

void testColoredNoiseTemporalAndOrder() {
    const sim::Simulator sim = makeSim();
    const sim::RobotTruth truth = sim.truth();

    sim::SensorConfig cfg = frontCameraSensor();
    cfg.interval = 0.0125;
    cfg.jitter = 0.0;
    cfg.position_sigma = sim::Vec3::Constant(0.02);
    cfg.normal_sigma = 0.015;
    cfg.colored.enabled = true;
    cfg.colored.colored_ratio = 0.85;
    cfg.colored.corr_time = 0.20;
    cfg.colored.slow_ratio = 0.35;
    cfg.colored.slow_corr_time = 1.50;
    cfg.colored.student_t_dof = 5.0;
    cfg.colored.outlier_prob = 0.02;
    cfg.colored.outlier_scale = 3.5;

    const sim::GaussianSensor sensor(cfg);
    const sim::ArmorTruth& ref = truth.armors[0];
    const sim::Vec3 u_r = (ref.p - cfg.camera.position).normalized();

    const int N = 4000;
    std::vector<double> er;
    er.reserve(static_cast<std::size_t>(N));
    std::vector<sim::Observation> forward;
    forward.reserve(static_cast<std::size_t>(N));

    for (int k = 0; k < N; ++k) {
        const double t = k * cfg.interval;
        const sim::Observation obs = sensor.observeArmorAt(truth, t, static_cast<std::uint64_t>(k), 0);
        check(obs.valid && obs.p.allFinite() && obs.n.allFinite(), "有色噪声观测必须有效且有限");
        er.push_back((obs.p - ref.p).dot(u_r));
        forward.push_back(obs);
    }

    // 帧号唯一决定噪声、且与求值顺序无关
    const sim::Observation same_a = sensor.observeArmorAt(truth, 1.0, 42, 0);
    const sim::Observation same_b = sensor.observeArmorAt(truth, 99.0, 42, 0);
    checkNear((same_a.p - same_b.p).norm(), 0.0, 1e-15, "有色噪声应只由帧号决定");
    checkNear((same_a.n - same_b.n).norm(), 0.0, 1e-15, "有色法向噪声应只由帧号决定");

    std::vector<std::size_t> order(200);
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::mt19937_64 shuf(19);
    std::shuffle(order.begin(), order.end(), shuf);
    bool order_ok = true;
    for (std::size_t idx : order) {
        const sim::Observation got =
            sensor.observeArmorAt(truth, static_cast<double>(idx) * cfg.interval, idx, 0);
        if (got.p != forward[idx].p || got.n != forward[idx].n) order_ok = false;
    }
    check(order_ok, "有色噪声必须与求值顺序无关（无状态确定性）");

    // 验证时间自相关（显著正相关且随滞后衰减）及重尾峰度（kurtosis > 0）
    double mean = 0.0;
    for (double x : er) mean += x;
    mean /= static_cast<double>(N);
    double m2 = 0.0, m4 = 0.0, c1 = 0.0, c8 = 0.0;
    for (int k = 0; k < N; ++k) {
        const double d = er[static_cast<std::size_t>(k)] - mean;
        m2 += d * d;
        m4 += d * d * d * d;
        if (k >= 1) c1 += d * (er[static_cast<std::size_t>(k - 1)] - mean);
        if (k >= 8) c8 += d * (er[static_cast<std::size_t>(k - 8)] - mean);
    }
    const double var = m2 / static_cast<double>(N);
    const double acf1 = (c1 / static_cast<double>(N - 1)) / std::max(var, 1e-12);
    const double acf8 = (c8 / static_cast<double>(N - 8)) / std::max(var, 1e-12);
    const double excess_kurtosis = (m4 / static_cast<double>(N)) / std::max(var * var, 1e-24) - 3.0;

    check(acf1 > 0.45 && acf1 < 0.90, "有色噪声 lag-1 自相关应显著为正（got=" + std::to_string(acf1) + "）");
    check(acf8 > 0.20 && acf8 < acf1, "有色噪声 lag-8 自相关应为正且小于 lag-1");
    check(excess_kurtosis > 0.5,
          "PnP 有色重尾噪声超额峰度应 > 0.5（got=" + std::to_string(excess_kurtosis) + "）");
}

void testColoredNoisePnpGeometry() {
    // 旋转车体 45° 使 0 号装甲板呈斜视角，验证视线深度各向异性、深度-偏航耦合与距离缩放
    sim::RobotState oblique_state = makeState();
    oblique_state.q = sim::Quat(Eigen::AngleAxisd(sim::kPi / 4.0, sim::Vec3::UnitZ()));
    const sim::Simulator sim_oblique = makeSim(oblique_state);
    const sim::RobotTruth truth = sim_oblique.truth();

    sim::SensorConfig cfg = frontCameraSensor();
    cfg.interval = 0.0125;
    cfg.position_sigma = sim::Vec3::Constant(0.02);
    cfg.normal_sigma = 0.02;
    cfg.colored.enabled = true;
    cfg.colored.depth_ratio = 5.0;
    cfg.colored.student_t_dof = 0.0;  // 纯高斯有色以便稳定检验二阶矩与协方差
    cfg.colored.outlier_prob = 0.0;
    cfg.colored.depth_yaw_corr = 0.55;

    const sim::GaussianSensor sensor(cfg);
    const sim::ArmorTruth& a = truth.armors[0];
    const sim::Vec3 u_r = (a.p - cfg.camera.position).normalized();
    const sim::Vec3 u_h = sim::Vec3::UnitZ().cross(u_r).normalized();
    const double true_yaw = std::atan2(a.n.y(), a.n.x());

    const int N = 4000;
    double sr2 = 0.0, sh2 = 0.0, sy2 = 0.0, sry = 0.0;
    sim::Mat3 last_R = sim::Mat3::Zero();
    for (int k = 0; k < N; ++k) {
        const sim::Observation obs = sensor.observeArmorAt(truth, k * cfg.interval, static_cast<std::uint64_t>(k), 0);
        const sim::Vec3 dp = obs.p - a.p;
        const double dr = dp.dot(u_r);
        const double dh = dp.dot(u_h);
        const double obs_yaw = std::atan2(obs.n.y(), obs.n.x());
        const double dy = sim::wrapPi(obs_yaw - true_yaw);
        sr2 += dr * dr;
        sh2 += dh * dh;
        sy2 += dy * dy;
        sry += dr * dy;
        last_R = obs.R_pos;
    }
    const double std_r = std::sqrt(sr2 / N);
    const double std_h = std::sqrt(sh2 / N);
    const double corr_ry = (sry / N) / std::sqrt(std::max(1e-18, (sr2 / N) * (sy2 / N)));

    check(std_r > 4.0 * std_h, "斜视角下视线深度误差应远大于横向误差（ratio=" +
                                   std::to_string(std_r / std::max(std_h, 1e-9)) + "）");
    check(std::abs(corr_ry) > 0.25,
          "斜视角下深度误差与法向偏航误差应显著相关（corr=" + std::to_string(corr_ry) + "）");
    checkNear((last_R - last_R.transpose()).norm(), 0.0, 1e-12, "obs.R_pos 必须对称");
    check(u_r.dot(last_R * u_r) > 15.0 * u_h.dot(last_R * u_h),
          "obs.R_pos 的主方差方向应对齐相机视线");

    // 远距离缩放：距离翻倍时深度方差增长应显著快于横向方差
    sim::SensorConfig far_cfg = cfg;
    far_cfg.colored.ref_range = 3.0;
    far_cfg.camera.position = sim::Vec3(6.0, 0.0, 1.0);
    const sim::GaussianSensor far_sensor(far_cfg);
    const sim::Observation obs_far = far_sensor.observeArmorAt(truth, 0.0, 0, 0);
    const sim::Vec3 u_r_far = (a.p - far_cfg.camera.position).normalized();
    const double var_r_near = u_r.dot(last_R * u_r);
    const double var_r_far = u_r_far.dot(obs_far.R_pos * u_r_far);
    check(var_r_far > 8.0 * var_r_near, "距离约翻倍时 PnP 深度方差应近似按 d^4 增长");
}

void testColoredPnpPixelMode() {
    const sim::Simulator sim = makeSim();
    const sim::RobotTruth truth = sim.truth();

    sim::SensorConfig cfg = frontCameraSensor();
    cfg.interval = 0.0125;
    cfg.camera.position = sim::Vec3(4.0, 0.0, 0.35);
    cfg.camera.target = sim::Vec3(0.0, 0.0, 0.18);
    cfg.pnp.enabled = true;
    cfg.pnp.pixel_sigma = 0.0;
    cfg.colored.enabled = true;

    // pixel_sigma = 0 时即便启用 colored_noise 也必须精确回到真值
    {
        const sim::GaussianSensor sensor0(cfg);
        const sim::Observation o0 = sensor0.observeArmorAt(truth, 0.0, 0, 0);
        check(o0.valid, "零像素噪声 PnP 应有效");
        checkNear((o0.p - truth.armors[0].p).norm(), 0.0, 5e-3, "零像素噪声 PnP 位置应回到真值");
    }

    // pixel_sigma = 1.0 时 PnP 求解深度误差应具有显著帧间时间相关性，且顺序无关
    cfg.pnp.pixel_sigma = 1.0;
    const sim::GaussianSensor sensor(cfg);
    const sim::ArmorTruth& a = truth.armors[0];
    const sim::Vec3 u_r = (a.p - cfg.camera.position).normalized();

    const int N = 600;
    std::vector<double> dr;
    dr.reserve(static_cast<std::size_t>(N));
    std::vector<sim::Observation> seq;
    seq.reserve(static_cast<std::size_t>(N));
    for (int k = 0; k < N; ++k) {
        const sim::Observation o = sensor.observeArmorAt(truth, k * cfg.interval, static_cast<std::uint64_t>(k), 0);
        check(o.valid && o.has_ypd_cov, "有色像素 PnP 观测应有效并输出 R_ypd");
        dr.push_back((o.p - a.p).dot(u_r));
        seq.push_back(o);
    }

    const sim::Observation o_rev = sensor.observeArmorAt(truth, 5.0, 123, 0);
    checkNear((o_rev.p - seq[123].p).norm(), 0.0, 1e-12, "有色像素 PnP 必须与求值顺序无关");

    double mean = 0.0;
    for (double x : dr) mean += x;
    mean /= static_cast<double>(N);
    double v = 0.0, c1 = 0.0;
    for (int k = 0; k < N; ++k) {
        const double d = dr[static_cast<std::size_t>(k)] - mean;
        v += d * d;
        if (k >= 1) c1 += d * (dr[static_cast<std::size_t>(k - 1)] - mean);
    }
    const double acf1 = (c1 / static_cast<double>(N - 1)) / std::max(v / static_cast<double>(N), 1e-12);
    check(acf1 > 0.35, "有色像素 PnP 测距误差应有显著正自相关（acf1=" + std::to_string(acf1) + "）");
}

void testOmniMotion() {
    std::vector<sim::Control> plan;
    {
        sim::Control c;
        c.omni = true;
        c.world_accel = sim::Vec3(0.0, 4.0, 0.0);
        c.spin_rate = 5.0;
        c.duration = 0.5;
        plan.push_back(c);
    }
    {
        sim::Control c;
        c.omni = true;
        c.world_accel = sim::Vec3(0.0, -4.0, 0.0);
        c.spin_rate = 5.0;
        c.duration = 1.0;  // 0.5s 刹停，后 0.5s 反向加速到 -2.0 m/s
        plan.push_back(c);
    }
    {
        sim::Control c;
        c.omni = true;
        c.stop_velocity = true;
        c.spin_rate = 5.0;
        c.duration = 0.25;
        plan.push_back(c);
    }

    sim::Simulator sim(makeGeom(), makeState(), std::make_unique<sim::PlanController>(plan), 0.001);
    sim.advanceTo(0.5);
    checkNear(sim.state().v.y(), 2.0, 1e-9, "omni 正向加速: vy = 2.0");
    checkNear(sim.state().p.y(), 0.5, 1e-9, "omni 正向加速: py = 0.5");
    checkNear(sim.state().a.y(), 4.0, 1e-9, "omni 正向加速: ay = 4.0");
    checkNear(sim.state().spin_phase, 2.5, 1e-9, "omni 小陀螺: phase = 2.5");

    sim.advanceTo(1.5);
    checkNear(sim.state().v.y(), -2.0, 1e-9, "omni 过零反向加速: vy = -2.0");
    checkNear(sim.state().p.y(), 0.5, 1e-9, "omni 过零反向加速: 对称回到 py = 0.5");
    checkNear(sim.state().a.y(), -4.0, 1e-9, "omni 过零反向加速: ay = -4.0");

    sim.advanceTo(1.75);
    checkNear(sim.state().v.norm(), 0.0, 1e-9, "omni stop_velocity: v = 0");
    checkNear(sim.state().a.norm(), 0.0, 1e-9, "omni stop_velocity: a = 0");
    checkNear(sim.state().p.y(), 0.5, 1e-9, "omni stop_velocity: 位置保持 0.5");
    checkNear(sim.state().spin_phase, 8.75, 1e-9, "omni stop_velocity: 小陀螺仍持续自转");
}

void testPnpPitchAndOptimizeYaw() {
    sim::RobotState init;
    init.p = sim::Vec3(4.5, 0.0, 0.2);
    init.q = sim::Quat(Eigen::AngleAxisd(0.35, sim::Vec3::UnitZ()));

    sim::Simulator sim(makeGeom(), init, nullptr, 0.001);
    const sim::RobotTruth truth = sim.truth();

    sim::SensorConfig cfg;
    cfg.camera.enabled = true;
    cfg.camera.position = sim::Vec3::Zero();
    cfg.camera.target = sim::Vec3(4.5, 0.0, 0.2);
    cfg.camera.fov_half_deg = 65.0;
    cfg.pnp.enabled = true;
    cfg.pnp.pixel_sigma = 0.0;
    cfg.pnp.fx = 2366.5332865;
    cfg.pnp.fy = 2363.3474547;
    cfg.pnp.cx = 745.1877159;
    cfg.pnp.cy = 550.4481598;
    cfg.pnp.k1 = 0.0;
    cfg.pnp.k2 = 0.0;
    cfg.pnp.p1 = 0.0;
    cfg.pnp.p2 = 0.0;
    cfg.pnp.k3 = 0.0;
    cfg.pnp.armor_width = 0.135;
    cfg.pnp.armor_height = 0.055;
    cfg.pnp.armor_pitch_deg = 15.0;
    cfg.pnp.optimize_yaw = true;

    const sim::GaussianSensor sensor(cfg);
    sim::ObservationTruth anno;
    const sim::Observation obs = sensor.observeAt(truth, 0.0, 0, &anno);
    check(obs.valid && obs.has_ypd_cov, "15度装甲板 PnP + optimize_yaw 应有效");
    const auto& armor = truth.armors[static_cast<std::size_t>(anno.armor_index)];
    checkNear((obs.p - armor.p).norm(), 0.0, 1e-4, "无噪 PnP 位置误差应 < 1e-4 m");
    const double obs_in_yaw = std::atan2(-obs.n.y(), -obs.n.x());
    const double true_in_yaw = std::atan2(-armor.n.y(), -armor.n.x());
    const double dyaw = std::abs(sim::wrapPi(obs_in_yaw - true_in_yaw));
    check(dyaw < 1.1 * sim::kPi / 180.0, "optimize_yaw 朝向角误差应 < 1.1 deg");
}

void testWaypointTrapezoid() {
    sim::WaypointConfig cfg;
    cfg.mode = sim::WaypointMode::Trapezoid;
    cfg.loop_mode = sim::WaypointLoopMode::PingPong;
    cfg.default_speed = 2.0;
    cfg.default_accel = 4.0;
    cfg.default_spin = 3.0;
    cfg.points = {
        {sim::Vec3(4.0, -2.0, 0.2), -1.0, -1.0, 0.2, 0.0, false},
        {sim::Vec3(4.0,  2.0, 0.2), -1.0, -1.0, 0.3, 0.0, false},
    };
    const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
    // Seg0 (4m, v=2, a=4): dwell 0.2 + acc 0.5 + cruise 1.5 + dec 0.5 = 2.7s
    // Seg1 (4m): dwell 0.3 + acc 0.5 + cruise 1.5 + dec 0.5 = 2.8s -> total 5.5s
    checkNear(wp.cycle_duration, 5.5, 1e-9, "trapezoid pingpong 单圈时长");

    sim::RobotState init = makeState();
    init.p = wp.initial_pos;
    init.v = wp.initial_vel;
    init.speed = wp.initial_vel.norm();
    sim::Simulator sim(makeGeom(), init, std::make_unique<sim::PlanController>(wp.controls, wp.loop, false), 0.001);

    sim.advanceTo(0.2);
    checkNear((sim.state().p - sim::Vec3(4.0, -2.0, 0.2)).norm(), 0.0, 1e-9, "trapezoid dwell 位置不变");
    checkNear(sim.state().v.norm(), 0.0, 1e-9, "trapezoid dwell 速度为 0");

    sim.advanceTo(2.7);
    checkNear((sim.state().p - sim::Vec3(4.0, 2.0, 0.2)).norm(), 0.0, 1e-9, "trapezoid 精确到达 P1");
    checkNear(sim.state().v.norm(), 0.0, 1e-9, "trapezoid 到达 P1 刹停");

    sim.advanceTo(5.5);
    checkNear((sim.state().p - sim::Vec3(4.0, -2.0, 0.2)).norm(), 0.0, 1e-9, "trapezoid pingpong 回到 P0");
    checkNear(sim.state().spin_phase, 5.5 * 3.0, 1e-9, "trapezoid spin_phase 连续不重置");
}

void testWaypointSpline() {
    sim::WaypointConfig cfg;
    cfg.mode = sim::WaypointMode::Spline;
    cfg.loop_mode = sim::WaypointLoopMode::Loop;
    cfg.default_speed = 2.0;
    cfg.default_accel = 4.0;
    cfg.points = {
        {sim::Vec3(4.0, -1.0, 0.2), -1.0, -1.0, 0.0, 0.0, false},
        {sim::Vec3(5.0,  0.0, 0.2), -1.0, -1.0, 0.0, 0.0, false},
        {sim::Vec3(4.0,  1.0, 0.2), -1.0, -1.0, 0.0, 0.0, false},
        {sim::Vec3(3.0,  0.0, 0.2), -1.0, -1.0, 0.0, 0.0, false},
    };
    const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
    sim::RobotState init = makeState();
    init.p = wp.initial_pos;
    init.v = wp.initial_vel;
    init.speed = wp.initial_vel.norm();
    sim::Simulator sim(makeGeom(), init, std::make_unique<sim::PlanController>(wp.controls, wp.loop, false), 0.001);

    double t_acc = 0.0;
    for (std::size_t k = 0; k < wp.controls.size(); ++k) {
        t_acc += wp.controls[k].duration;
        sim.advanceTo(t_acc);
        const auto& target_p = cfg.points[(k + 1) % cfg.points.size()].pos;
        checkNear((sim.state().p - target_p).norm(), 0.0, 1e-8, "spline 精确经过航点 " + std::to_string(k + 1));
    }
    // 再跑一圈（过 Loop 接缝），验证 C1 速度连续性与回到原点
    const sim::Vec3 v_seam = sim.state().v;
    checkNear((v_seam - wp.initial_vel).norm(), 0.0, 1e-8, "spline Loop 接缝 C1 速度连续");
    sim.advanceTo(2.0 * wp.cycle_duration);
    checkNear((sim.state().p - wp.initial_pos).norm(), 0.0, 1e-8, "spline Loop 两圈回到起点");
}

void testWaypointYamlRoundTrip() {
    const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "rm_kf_sim_wp_test.yaml";
    {
        std::ofstream ofs(tmp);
        ofs << "sim:\n  min_dt: 0.001\n  duration: 4.0\n"
            << "waypoints:\n  mode: spline\n  loop_mode: pingpong\n"
            << "  default_speed: 2.5\n  default_accel: 4.0\n"
            << "  points:\n"
            << "    - {pos: [4.5, -1.5, 0.2], dwell: 0.2}\n"
            << "    - {pos: [5.5,  0.0, 0.2]}\n"
            << "    - {pos: [4.5,  1.5, 0.2], dwell: 0.2}\n"
            << "sensor:\n  schedule: {interval: 0.02}\n";
    }
    auto setup = sim::loadSimSetup(tmp.string());
    std::filesystem::remove(tmp);

    sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);
    sim.advanceTo(4.0);
    check(std::isfinite(sim.state().p.norm()) && std::isfinite(sim.state().v.norm()),
          "waypoints YAML 装载与仿真状态应有限");
}

void testWaypointProfileAutoFit() {
    // Case A: const_accel +4.0 -> auto -> const_accel -4.0 (pingpong)
    {
        sim::WaypointConfig cfg;
        cfg.mode = sim::WaypointMode::Profile;
        cfg.loop_mode = sim::WaypointLoopMode::PingPong;
        cfg.default_speed = 2.5;
        cfg.default_accel = 4.0;
        sim::Waypoint p0; p0.pos = sim::Vec3(4.5, -2.4, 0.2); p0.dwell = 0.2;
        p0.seg_type = sim::SegmentConstraint::ConstAccel; p0.target_accel = 4.0; p0.has_target_accel = true;
        sim::Waypoint p1; p1.pos = sim::Vec3(4.5, -1.2, 0.2);
        p1.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p2; p2.pos = sim::Vec3(4.5,  1.2, 0.2);
        p2.seg_type = sim::SegmentConstraint::ConstAccel; p2.target_accel = -4.0; p2.has_target_accel = true;
        sim::Waypoint p3; p3.pos = sim::Vec3(4.5,  2.4, 0.2); p3.dwell = 0.2;
        cfg.points = {p0, p1, p2, p3};

        const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
        check(wp.segments.size() == 6, "profile pingpong 应生成 6 段 fitted_segments");
        const double v_exp = std::sqrt(2.0 * 4.0 * 1.2);
        checkNear(wp.segments[1].v_start, v_exp, 1e-9, "profile Case A 自动拟合中段初速");
        checkNear(wp.segments[1].v_end, v_exp, 1e-9, "profile Case A 自动拟合中段末速");
        checkNear(wp.segments[1].a_fitted, 0.0, 1e-9, "profile Case A 中段自动拟合为匀速");
        check(!wp.segments[1].adjusted, "profile Case A 中段无冲突");

        sim::RobotState init = makeState();
        init.p = wp.initial_pos;
        init.v = wp.initial_vel;
        init.speed = wp.initial_vel.norm();
        sim::Simulator sim(makeGeom(), init, std::make_unique<sim::PlanController>(wp.controls, wp.loop, false), 0.001);

        double t_acc = 0.2;
        t_acc += wp.segments[0].duration;
        sim.advanceTo(t_acc);
        checkNear((sim.state().p - p1.pos).norm(), 0.0, 1e-8, "profile Case A 到达 P1");
        checkNear(sim.state().v.y(), v_exp, 1e-8, "profile Case A P1 速度");

        t_acc += wp.segments[1].duration;
        sim.advanceTo(t_acc);
        checkNear((sim.state().p - p2.pos).norm(), 0.0, 1e-8, "profile Case A 到达 P2");

        t_acc += wp.segments[2].duration;
        sim.advanceTo(t_acc);
        checkNear((sim.state().p - p3.pos).norm(), 0.0, 1e-8, "profile Case A 到达 P3");
        checkNear(sim.state().v.norm(), 0.0, 1e-8, "profile Case A P3 刹停");

        sim.advanceTo(wp.cycle_duration);
        checkNear((sim.state().p - p0.pos).norm(), 0.0, 1e-8, "profile Case A pingpong 精确回到 P0");
        checkNear(sim.state().v.norm(), 0.0, 1e-8, "profile Case A 返回 P0 刹停");
    }

    // Case B: auto -> const_vel 3.0 -> auto (once)
    {
        sim::WaypointConfig cfg;
        cfg.mode = sim::WaypointMode::Profile;
        cfg.loop_mode = sim::WaypointLoopMode::Once;
        cfg.default_speed = 2.5;
        cfg.default_accel = 4.0;
        sim::Waypoint p0; p0.pos = sim::Vec3(4.5, -2.5, 0.2); p0.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p1; p1.pos = sim::Vec3(4.5, -1.0, 0.2);
        p1.seg_type = sim::SegmentConstraint::ConstVel; p1.target_speed = 3.0;
        sim::Waypoint p2; p2.pos = sim::Vec3(4.5,  1.0, 0.2); p2.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p3; p3.pos = sim::Vec3(4.5,  2.5, 0.2);
        cfg.points = {p0, p1, p2, p3};

        const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
        check(wp.segments.size() == 3, "profile Case B 应有 3 段");
        checkNear(wp.segments[0].a_fitted, 3.0, 1e-9, "profile Case B 首段自动拟合 a = 9/(2*1.5) = 3.0");
        checkNear(wp.segments[1].v_start, 3.0, 1e-9, "profile Case B 中段保持 3.0");
        checkNear(wp.segments[2].a_fitted, -3.0, 1e-9, "profile Case B 末段自动刹车 a = -3.0");

        sim::RobotState init = makeState();
        init.p = wp.initial_pos;
        sim::Simulator sim(makeGeom(), init, std::make_unique<sim::PlanController>(wp.controls, wp.loop, false), 0.001);
        sim.advanceTo(wp.segments[0].duration);
        checkNear((sim.state().p - p1.pos).norm(), 0.0, 1e-8, "profile Case B 到达 P1");
        checkNear(sim.state().v.y(), 3.0, 1e-8, "profile Case B P1 速度 3.0");
        sim.advanceTo(wp.segments[0].duration + wp.segments[1].duration);
        checkNear((sim.state().p - p2.pos).norm(), 0.0, 1e-8, "profile Case B 到达 P2");
        sim.advanceTo(wp.cycle_duration);
        checkNear((sim.state().p - p3.pos).norm(), 0.0, 1e-8, "profile Case B 到达 P3");
        checkNear(sim.state().v.norm(), 0.0, 1e-8, "profile Case B P3 刹停");
    }

    // Case C: 2D 90-degree bend (auto -> const_vel 2.5 -> auto)
    {
        sim::WaypointConfig cfg;
        cfg.mode = sim::WaypointMode::Profile;
        cfg.loop_mode = sim::WaypointLoopMode::Once;
        cfg.default_speed = 2.5;
        cfg.default_accel = 4.0;
        sim::Waypoint p0; p0.pos = sim::Vec3(5.5, -2.0, 0.2); p0.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p1; p1.pos = sim::Vec3(3.5, -2.0, 0.2);
        p1.seg_type = sim::SegmentConstraint::ConstVel; p1.target_speed = 2.5;
        sim::Waypoint p2; p2.pos = sim::Vec3(3.5,  2.0, 0.2); p2.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p3; p3.pos = sim::Vec3(5.5,  2.0, 0.2);
        cfg.points = {p0, p1, p2, p3};

        const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
        sim::RobotState init = makeState();
        init.p = wp.initial_pos;
        sim::Simulator sim(makeGeom(), init, std::make_unique<sim::PlanController>(wp.controls, wp.loop, false), 0.001);
        sim.advanceTo(wp.segments[0].duration);
        checkNear((sim.state().p - p1.pos).norm(), 0.0, 1e-8, "profile Case C 2D转弯精确到达 P1");
        checkNear(sim.state().v.x(), 0.0, 1e-8, "profile Case C P1 vx=0 衔接 const_vel");
        checkNear(sim.state().v.y(), 2.5, 1e-8, "profile Case C P1 vy=2.5 衔接 const_vel");
        sim.advanceTo(wp.segments[0].duration + wp.segments[1].duration);
        checkNear((sim.state().p - p2.pos).norm(), 0.0, 1e-8, "profile Case C 精确到达 P2");
        sim.advanceTo(wp.cycle_duration);
        checkNear((sim.state().p - p3.pos).norm(), 0.0, 1e-8, "profile Case C 2D转弯精确到达 P3");
    }

    // Case D: YAML round-trip
    {
        const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "rm_kf_sim_profile_test.yaml";
        {
            std::ofstream ofs(tmp);
            ofs << "sim:\n  min_dt: 0.001\n  duration: 6.0\n"
                << "waypoints:\n  mode: profile\n  loop_mode: pingpong\n"
                << "  default_speed: 2.5\n  default_accel: 4.0\n"
                << "  points:\n"
                << "    - {pos: [4.5, -2.4, 0.2], dwell: 0.2, seg_type: const_accel, target_accel: 4.0}\n"
                << "    - {pos: [4.5, -1.2, 0.2], seg_type: auto}\n"
                << "    - {pos: [4.5,  1.2, 0.2], seg_type: const_accel, target_accel: -4.0}\n"
                << "    - {pos: [4.5,  2.4, 0.2], dwell: 0.2}\n"
                << "sensor:\n  schedule: {interval: 0.02}\n";
        }
        auto setup = sim::loadSimSetup(tmp.string());
        std::filesystem::remove(tmp);
        check(setup.fitted_segments.size() == 6, "profile YAML 装载应生成 fitted_segments");
        sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);
        sim.advanceTo(6.0);
        check(std::isfinite(sim.state().p.norm()) && std::isfinite(sim.state().v.norm()),
              "profile YAML 仿真状态应有限");
    }

    // Case E: Closed-Loop (WaypointLoopMode::Loop) Profile
    {
        // E1: 4-point rectangle mixed const_vel + auto
        sim::WaypointConfig cfg;
        cfg.mode = sim::WaypointMode::Profile;
        cfg.loop_mode = sim::WaypointLoopMode::Loop;
        cfg.default_speed = 2.6;
        cfg.default_accel = 4.0;
        sim::Waypoint p0; p0.pos = sim::Vec3(3.5, -2.0, 0.2);
        p0.seg_type = sim::SegmentConstraint::ConstVel; p0.target_speed = 3.0;
        sim::Waypoint p1; p1.pos = sim::Vec3(3.5,  2.0, 0.2);
        p1.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p2; p2.pos = sim::Vec3(6.0,  2.0, 0.2);
        p2.seg_type = sim::SegmentConstraint::ConstVel; p2.target_speed = 2.0;
        sim::Waypoint p3; p3.pos = sim::Vec3(6.0, -2.0, 0.2);
        p3.seg_type = sim::SegmentConstraint::Auto;
        cfg.points = {p0, p1, p2, p3};

        const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
        check(wp.segments.size() == 4, "profile Case E1 闭环应有 4 段");
        check(wp.segments[3].from_point == 3 && wp.segments[3].to_point == 0 && !wp.segments[3].is_return,
              "profile Case E1 第4段应为 P3->P0 闭合段");

        sim::RobotState init = makeState();
        init.p = wp.initial_pos;
        init.v = wp.initial_vel;
        init.speed = wp.initial_vel.norm();
        sim::Simulator sim(makeGeom(), init, std::make_unique<sim::PlanController>(wp.controls, wp.loop, false), 0.001);

        double t_acc = wp.segments[0].duration;
        sim.advanceTo(t_acc);
        checkNear((sim.state().p - p1.pos).norm(), 0.0, 1e-8, "profile Case E1 到达 P1");

        t_acc += wp.segments[1].duration;
        sim.advanceTo(t_acc);
        checkNear((sim.state().p - p2.pos).norm(), 0.0, 1e-8, "profile Case E1 到达 P2");

        t_acc += wp.segments[2].duration;
        sim.advanceTo(t_acc);
        checkNear((sim.state().p - p3.pos).norm(), 0.0, 1e-8, "profile Case E1 到达 P3");

        sim.advanceTo(wp.cycle_duration);
        checkNear((sim.state().p - p0.pos).norm(), 0.0, 1e-8, "profile Case E1 闭环回到 P0");
        checkNear((sim.state().v - wp.initial_vel).norm(), 0.0, 1e-8, "profile Case E1 闭环 P0 C1 速度连续");

        sim.advanceTo(2.0 * wp.cycle_duration);
        checkNear((sim.state().p - p0.pos).norm(), 0.0, 1e-8, "profile Case E1 两圈精确回到 P0");
    }
    {
        // E2: Closed loop with unseeded const_accel + auto
        sim::WaypointConfig cfg;
        cfg.mode = sim::WaypointMode::Profile;
        cfg.loop_mode = sim::WaypointLoopMode::Loop;
        cfg.default_speed = 2.6;
        cfg.default_accel = 4.0;
        sim::Waypoint p0; p0.pos = sim::Vec3(3.5, -1.5, 0.2);
        p0.seg_type = sim::SegmentConstraint::ConstAccel; p0.target_accel = 4.0; p0.has_target_accel = true;
        sim::Waypoint p1; p1.pos = sim::Vec3(3.5,  1.5, 0.2);
        p1.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p2; p2.pos = sim::Vec3(5.5,  1.5, 0.2);
        p2.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p3; p3.pos = sim::Vec3(5.5, -1.5, 0.2);
        p3.seg_type = sim::SegmentConstraint::Auto;
        cfg.points = {p0, p1, p2, p3};

        const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
        check(wp.segments.size() == 4, "profile Case E2 闭环应有 4 段");
        checkNear(wp.segments[0].a_fitted, 4.0, 1e-9, "profile Case E2 无锚定 ConstAccel 拟合加速度=4.0");
        check(!wp.segments[0].adjusted, "profile Case E2 ConstAccel 应无冲突");

        sim::RobotState init = makeState();
        init.p = wp.initial_pos;
        init.v = wp.initial_vel;
        init.speed = wp.initial_vel.norm();
        sim::Simulator sim(makeGeom(), init, std::make_unique<sim::PlanController>(wp.controls, wp.loop, false), 0.001);

        sim.advanceTo(wp.cycle_duration);
        checkNear((sim.state().p - p0.pos).norm(), 0.0, 1e-8, "profile Case E2 闭环回到 P0");
        checkNear((sim.state().v - wp.initial_vel).norm(), 0.0, 1e-8, "profile Case E2 闭环 P0 C1 速度连续");

        sim.advanceTo(2.0 * wp.cycle_duration);
        checkNear((sim.state().p - p0.pos).norm(), 0.0, 1e-8, "profile Case E2 两圈回到 P0");
    }
    {
        // E3: 2-point closed loop (hairpin reversal pinned at both endpoints)
        sim::WaypointConfig cfg;
        cfg.mode = sim::WaypointMode::Profile;
        cfg.loop_mode = sim::WaypointLoopMode::Loop;
        cfg.default_speed = 2.5;
        cfg.default_accel = 4.0;
        sim::Waypoint p0; p0.pos = sim::Vec3(4.5, -2.0, 0.2);
        p0.seg_type = sim::SegmentConstraint::ConstVel; p0.target_speed = 2.5;
        sim::Waypoint p1; p1.pos = sim::Vec3(4.5,  2.0, 0.2);
        p1.seg_type = sim::SegmentConstraint::Auto;
        cfg.points = {p0, p1};

        const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
        check(wp.segments.size() == 2, "profile Case E3 2点闭环应有 2 段");
        checkNear(wp.segments[0].v_start, 0.0, 1e-9, "profile Case E3 180度折返点 P0 钉零");
        checkNear(wp.segments[0].v_end, 0.0, 1e-9, "profile Case E3 180度折返点 P1 钉零");
        checkNear(wp.segments[1].v_start, 0.0, 1e-9, "profile Case E3 闭合段首速为 0");
        checkNear(wp.segments[1].v_end, 0.0, 1e-9, "profile Case E3 闭合段末速为 0");

        sim::RobotState init = makeState();
        init.p = wp.initial_pos;
        init.v = wp.initial_vel;
        init.speed = wp.initial_vel.norm();
        sim::Simulator sim(makeGeom(), init, std::make_unique<sim::PlanController>(wp.controls, wp.loop, false), 0.001);
        sim.advanceTo(wp.cycle_duration);
        check(std::isfinite(sim.state().p.norm()) && std::isfinite(sim.state().v.norm()),
              "profile Case E3 2点闭环状态有限");
        checkNear((sim.state().p - p0.pos).norm(), 0.0, 1e-8, "profile Case E3 2点闭环精确回到 P0");
    }
}

void testWaypointPhysicalPositionConstraints() {
    // 1. Accel-limit minimum distance expansion (a_max = 4.0): 0.5m ramp to 3.0 m/s requires >= 1.125m
    {
        sim::WaypointConfig cfg;
        cfg.mode = sim::WaypointMode::Profile;
        cfg.loop_mode = sim::WaypointLoopMode::Once;
        cfg.default_speed = 2.5;
        cfg.default_accel = 4.0;
        cfg.max_accel = 4.0;
        cfg.max_speed = 3.5;
        cfg.constrain_positions = true;

        sim::Waypoint p0; p0.pos = sim::Vec3(4.5, -1.0, 0.2); p0.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p1; p1.pos = sim::Vec3(4.5, -0.5, 0.2);
        p1.seg_type = sim::SegmentConstraint::ConstVel; p1.target_speed = 3.0;
        sim::Waypoint p2; p2.pos = sim::Vec3(4.5,  1.5, 0.2); p2.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p3; p3.pos = sim::Vec3(4.5,  2.0, 0.2);
        cfg.points = {p0, p1, p2, p3};

        const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
        check(wp.limits_satisfied, "物理点位约束 Case 1 应满足加速度与速度上限");
        check(wp.peak_accel <= 4.0 + 1e-2, "物理点位约束 Case 1 峰值加速度 <= 4.0");
        check(wp.max_position_shift > 0.3, "物理点位约束 Case 1 应产生显著点位拉伸修正");
        check((wp.resolved_points[1] - wp.resolved_points[0]).norm() >= 1.12,
              "物理点位约束 Case 1 首段长度应被拉伸至 >= 1.12m");
    }

    // 2. Speed-limit const_accel shortening (v_max = 3.2): 3.0m at +4.0 m/s^2 gives v=4.90 > 3.2 -> L <= 1.28m
    {
        sim::WaypointConfig cfg;
        cfg.mode = sim::WaypointMode::Profile;
        cfg.loop_mode = sim::WaypointLoopMode::Once;
        cfg.default_speed = 2.5;
        cfg.default_accel = 4.0;
        cfg.max_speed = 3.2;
        cfg.max_accel = 4.5;
        cfg.constrain_positions = true;

        sim::Waypoint p0; p0.pos = sim::Vec3(4.5, -2.4, 0.2);
        p0.seg_type = sim::SegmentConstraint::ConstAccel; p0.target_accel = 4.0; p0.has_target_accel = true;
        sim::Waypoint p1; p1.pos = sim::Vec3(4.5,  0.6, 0.2); p1.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p2; p2.pos = sim::Vec3(4.5,  2.4, 0.2);
        cfg.points = {p0, p1, p2};

        const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
        check(wp.limits_satisfied, "物理点位约束 Case 2 应满足速度上限");
        check(wp.peak_speed <= 3.2 + 1e-2, "物理点位约束 Case 2 峰值速度 <= 3.2");
        check((wp.resolved_points[1] - wp.resolved_points[0]).norm() <= 1.29,
              "物理点位约束 Case 2 定加段应收缩至 <= 1.29m");
    }

    // 3. Narrow closed-loop 2D U-turn expansion (width 0.8m -> expanded so a <= 4.0, v <= 3.5)
    {
        sim::WaypointConfig cfg;
        cfg.mode = sim::WaypointMode::Profile;
        cfg.loop_mode = sim::WaypointLoopMode::Loop;
        cfg.default_speed = 2.6;
        cfg.default_accel = 4.0;
        cfg.max_accel = 4.0;
        cfg.max_speed = 3.5;
        cfg.constrain_positions = true;

        sim::Waypoint p0; p0.pos = sim::Vec3(4.0, -2.0, 0.2);
        p0.seg_type = sim::SegmentConstraint::ConstVel; p0.target_speed = 3.0;
        sim::Waypoint p1; p1.pos = sim::Vec3(4.0,  2.0, 0.2); p1.seg_type = sim::SegmentConstraint::Auto;
        sim::Waypoint p2; p2.pos = sim::Vec3(4.8,  2.0, 0.2);
        p2.seg_type = sim::SegmentConstraint::ConstVel; p2.target_speed = 2.0;
        sim::Waypoint p3; p3.pos = sim::Vec3(4.8, -2.0, 0.2); p3.seg_type = sim::SegmentConstraint::Auto;
        cfg.points = {p0, p1, p2, p3};

        const sim::WaypointPlan wp = sim::buildWaypointPlan(cfg);
        check(wp.limits_satisfied, "物理点位约束 Case 3 窄闭环拓展后应满足物理约束");
        check(wp.peak_accel <= 4.0 + 1e-2, "物理点位约束 Case 3 峰值加速度 <= 4.0");
        check(wp.peak_speed <= 3.5 + 1e-2, "物理点位约束 Case 3 峰值速度 <= 3.5");

        sim::RobotState init = makeState();
        init.p = wp.initial_pos;
        init.v = wp.initial_vel;
        init.speed = wp.initial_vel.norm();
        sim::Simulator sim(makeGeom(), init, std::make_unique<sim::PlanController>(wp.controls, wp.loop, false), 0.001);
        sim.advanceTo(wp.cycle_duration);
        checkNear((sim.state().v - wp.initial_vel).norm(), 0.0, 1e-8, "物理点位约束 Case 3 C1 速度连续");
        sim.advanceTo(2.0 * wp.cycle_duration);
        checkNear((sim.state().p - wp.initial_pos).norm(), 0.0, 1e-8, "物理点位约束 Case 3 两圈回到原点");
    }

    // 4. YAML round-trip with max_speed / max_accel / max_jerk / constrain_positions
    {
        const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "rm_kf_sim_phys_limit_test.yaml";
        {
            std::ofstream ofs(tmp);
            ofs << "sim:\n  min_dt: 0.001\n  duration: 5.0\n"
                << "waypoints:\n  mode: profile\n  loop_mode: once\n"
                << "  default_speed: 2.5\n  default_accel: 4.0\n"
                << "  max_speed: 3.5\n  max_accel: 4.0\n  max_jerk: 40.0\n  constrain_positions: true\n"
                << "  points:\n"
                << "    - {pos: [4.5, -1.0, 0.2], seg_type: auto}\n"
                << "    - {pos: [4.5, -0.5, 0.2], seg_type: const_vel, target_speed: 3.0}\n"
                << "    - {pos: [4.5,  1.5, 0.2], seg_type: auto}\n"
                << "    - {pos: [4.5,  2.0, 0.2]}\n"
                << "sensor:\n  schedule: {interval: 0.02}\n";
        }
        auto setup = sim::loadSimSetup(tmp.string());
        std::filesystem::remove(tmp);
        check(setup.limits_satisfied, "物理点位约束 Case 4 YAML 装载应满足物理约束");
        check(setup.resolved_waypoints.size() == 4, "物理点位约束 Case 4 应导出 4 个修正航点");
        sim::Simulator sim(setup.geometry, setup.initial, std::move(setup.controller), setup.min_dt);
        sim.advanceTo(5.0);
        check(std::isfinite(sim.state().p.norm()) && std::isfinite(sim.state().v.norm()),
              "物理点位约束 Case 4 仿真状态有限");
    }
}

}  // namespace

int main() {
    testStraightAccel();
    testJerk();
    testStop();
    testCircle();
    testPitch();
    testQuatStaysUnit();
    testSplitEquivalence();
    testMinDtConvergence();
    testPlanDuration();
    testPlanLoop();
    testPlanSeam();
    testExplicitControl();
    testRandomDeterminism();
    testArmorGeometry();
    testObservationSchedule();
    testSensorStats();
    testNoiseKeyedByFrame();
    testSensorDeterminism();
    testCameraFrame();
    testPresetCircle();
    testPresetForever();
    testPresetNames();
    testConfigFiles();
    testEllipseController();
    testArmorRingShape();
    testArmorRingOffset();
    testColoredNoiseTemporalAndOrder();
    testColoredNoisePnpGeometry();
    testColoredPnpPixelMode();
    testOmniMotion();
    testPnpPitchAndOptimizeYaw();
    testWaypointTrapezoid();
    testWaypointSpline();
    testWaypointYamlRoundTrip();
    testWaypointProfileAutoFit();
    testWaypointPhysicalPositionConstraints();
    testAllSimConfigs();

    if (g_fail == 0) {
        std::cout << "all sim contract tests passed\n";
        return 0;
    }
    std::cerr << g_fail << " check(s) failed\n";
    return 1;
}

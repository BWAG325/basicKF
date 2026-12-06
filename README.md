# rm_kf_sim —— RM 机器人 3D 运动仿真器 + 滤波器评估与可视化平台

面向 RoboMaster 自瞄算法的 **3D 运动仿真器、滤波器测试平台与交互式调参可视化系统**。
整体按「仿真器内核（Simulator & Filters）」与「可视化平台（Visualization）」清晰分层：

- **仿真器 & 滤波内核**：`include/sim/`、`src/`、`include/kf/`、`apps/`、`configs/`、`tests/`
- **可视化平台**：`viz/`（Web 实时调参实验室 + 离线对比绘图脚本）与一键启动脚本 `run_viz.sh`

---

## 目录结构

```text
rm_kf_sim/
├── include/sim/        # 3D 运动仿真器核心（全向/非全向动力学、PnP 投影、有色重尾噪声、YAML 配置）
├── src/                # 仿真器实现（sim_core 静态库）
├── include/kf/         # 离线对比用滤波器（CV / CA / YPD / IMM / Fusion）
├── apps/
│   ├── imm_sim_runner.cpp  # 统一仿真-滤波评估运行器（输出时序指标 JSON，对接 Web 可视化）
│   ├── kf_compare.cpp      # 多模型离线对比（输出 CSV + meta JSON）
│   ├── sim_demo.cpp        # 仿真轨迹单步/CSV 导出示例
│   └── ...                 # 鲁棒性/提前量/RTS 评估工具
├── configs/
│   ├── sim/            # 29 个 3D & 全向急启急停仿真工况 YAML（含 rm_omni_*.yaml）
│   └── kf/             # 滤波器对比配置 YAML
├── viz/
│   ├── server.py       # Python HTTP 服务（自动按需编译 imm_sim_runner 并提供 API）
│   ├── static/         # 前端交互实验室（index.html / style.css / app.js）
│   └── plots/          # 离线静态/交互式绘图脚本（compare.py 等）
├── tests/              # 仿真器契约测试（sim_contract_test）
├── run_viz.sh          # 一键启动交互式调参可视化界面
└── CMakeLists.txt
```

---

## 快速开始

### 1. 构建与契约测试

依赖：C++20、CMake ≥ 3.22、Eigen3、yaml-cpp、OpenCV（以及用于 `imm_sim_runner` 的同级目录 `../auto_aim_`）。

```bash
cmake -S . -B build && cmake --build build -j4
ctest --test-dir build --output-on-failure
```

### 2. 启动 Web 实时调参可视化实验室（推荐）

```bash
./run_viz.sh
# 可选参数：--port 8765 --no-browser
```

启动后访问 `http://127.0.0.1:8765`：
- 支持直接切换 `configs/sim/` 下的 **RM 全向极限急启急停工况**、**3D 仿真工况** 以及 **自定义在线编辑工况**；
- 内置 **✏️ 在线自定义轨迹编辑器**：支持画布点击添加/拖拽/右键删点、急启急停梯形(`trapezoid`)、三次样条(`spline`)与**分段约束自动拟合(`profile`)**切换（指定部分段速度/加速度/急启停，其余段自动拟合）、快速模板、叠加滤波轨迹以及保存/加载 `rm_custom_*.yaml`；
- 内置 2 模型（`CV + Singer-CA`）与 3 模型（`+ CV_agile`）切换、参数预设及实时滑块调参；
- 自动同步生成可直接粘贴到 `auto_aim_/configs/*.yaml` 的 `ekf` / `imm` YAML 配置；
- 提供 **2D 平面轨迹鸟瞰图、位置/超前预测、速度转折拟合、超前误差、加速度响应与模式概率** 5 组联动图表（支持滚轮缩放、拖拽平移与悬停读数）。

### 3. 命令行仿真与离线对比绘图

```bash
# 直接运行统一仿真-滤波评估器（输出 JSON）
./build/imm_sim_runner --scenario cruise_burst --lead_ms 120
./build/imm_sim_runner --sim configs/sim/rm_shuttle_spin.yaml --sensor_mode pnp

# 运行离线多模型对比并生成对比图
./build/kf_compare -c=configs/kf/shuttle_spin.yaml
python3 viz/plots/compare.py configs/kf/shuttle_spin.yaml
python3 viz/plots/compare_all.py
```

---

## 仿真器特性

- **双底盘动力学**：支持车体系非全向运动（`accel` / `jerk` / `angular_rate`）与全向底盘世界系急启急停（`omni` / `world_accel` / `world_jerk` / `stop_velocity`），同时叠加 `spin_rate` 小陀螺自转。
- **航点轨迹引擎（`waypoints`）**：原生支持 `trapezoid`（梯形/三角急启急停）、`spline`（C¹ 三次 Hermite / Catmull-Rom 样条）与 `profile`（分段速度/加速度约束自动拟合），支持 `once` / `pingpong` / `loop` 无缝循环。
- **高保真传感器**：支持独立观测时刻表（含抖动与丢帧）、3D 高斯观测、以及标准 RM 装甲板 15° 倾角 4 角点 `SOLVEPNP_IPPE` 投影 + `1°` 网格 yaw 精修（`optimize_yaw`）。
- **有色重尾噪声**：支持双时间尺度 AR(1)/OU 时间相关噪声、Student-t 重尾、灯条光晕共模膨胀漂移与偶发单灯条离群跳变。

#!/usr/bin/env python3
"""rm_kf_sim 交互式仿真调参 & 可视化服务器。"""

import argparse
import http.server
import json
import math
import mimetypes
import os
import pathlib
import re
import socketserver
import subprocess
import tempfile
import urllib.parse
import webbrowser
import yaml

VIZ_DIR = pathlib.Path(__file__).resolve().parent
ROOT_DIR = VIZ_DIR.parent
AUTO_AIM_DIR = ROOT_DIR.parent / "auto_aim_"
BUILD_DIR = ROOT_DIR / "build"
RUNNER_BIN = BUILD_DIR / "imm_sim_runner"
STATIC_DIR = VIZ_DIR / "static"
SIM_CONFIG_DIR = ROOT_DIR / "configs" / "sim"

ALLOWED_PARAMS = [
    "sim", "scenario", "sensor_mode", "duration", "eval_start",
    "r_yaw", "r_dist_base", "r_angle_base", "r_lik_yaw", "r_lik_dist",
    "q_cv_base", "q_yaw", "q_cv", "q_jerk", "q_yaw_ca", "q_xyz_high",
    "ca_tau", "ca_tau_pred", "pi_cv", "pi_ca", "mu_cv", "p0_accel",
    "huber_k", "accel_retention", "pixel_sigma", "lead_ms",
    "use_lik_r", "optimize_yaw", "colored_noise", "seed",
]

OMNI_LABELS = {
    "rm_omni_cruise_burst.yaml": "匀速巡航 + 极限急启急停 (0.8s匀速 + 4.0m/s²×0.8s)",
    "rm_omni_limit_4ms2.yaml": "极限急启急停 (4.0 m/s², 0.8s 脉冲, 峰值 3.2 m/s)",
    "rm_omni_limit_spin.yaml": "小陀螺(5 rad/s) + 极限急启急停 (4.0 m/s², 0.8s)",
    "rm_omni_short_burst.yaml": "短距急启急停 (4.0 m/s², 0.45s 短脉冲)",
    "rm_omni_fold.yaml": "常规折返机动 (2.5 m/s², 0.8s 加减速)",
}


def latest_mtime(paths):
    newest = 0.0
    for p in paths:
        if p.is_file():
            newest = max(newest, p.stat().st_mtime)
        elif p.is_dir():
            for f in p.rglob("*"):
                if f.is_file() and f.suffix in (".cpp", ".hpp", ".h", ".txt"):
                    newest = max(newest, f.stat().st_mtime)
    return newest


def ensure_built():
    deps = [
        ROOT_DIR / "CMakeLists.txt",
        ROOT_DIR / "apps" / "imm_sim_runner.cpp",
        ROOT_DIR / "src",
        ROOT_DIR / "include" / "sim",
        AUTO_AIM_DIR / "tasks" / "auto_aim" / "imm_filter.hpp",
        AUTO_AIM_DIR / "tools" / "extended_kalman_filter.hpp",
        AUTO_AIM_DIR / "tools" / "extended_kalman_filter.cpp",
        AUTO_AIM_DIR / "tools" / "math_tools.hpp",
        AUTO_AIM_DIR / "tools" / "math_tools.cpp",
    ]
    need_build = not RUNNER_BIN.exists()
    if not need_build:
        bin_mtime = RUNNER_BIN.stat().st_mtime
        if latest_mtime(deps) > bin_mtime:
            need_build = True

    if need_build:
        print("[rm_kf_sim viz] 正在编译 C++ 仿真与滤波器内核 (imm_sim_runner)...")
        if not (BUILD_DIR / "CMakeCache.txt").exists():
            subprocess.run(["cmake", "-S", str(ROOT_DIR), "-B", str(BUILD_DIR)], check=True)
        subprocess.run(
            ["cmake", "--build", str(BUILD_DIR), "--target", "imm_sim_runner", "-j4"],
            check=True,
        )
        print("[rm_kf_sim viz] 编译完成!")


def extract_yaml_description(path: pathlib.Path) -> str:
    if path.name in OMNI_LABELS:
        return OMNI_LABELS[path.name]
    try:
        with path.open("r", encoding="utf-8") as f:
            lines = [f.readline() for _ in range(12)]
        for ln in lines:
            stripped = ln.strip()
            if stripped.startswith("description:"):
                val = stripped.split(":", 1)[1].strip().strip('"').strip("'")
                if val:
                    return val
        for ln in lines:
            stripped = ln.strip()
            if stripped.startswith("#"):
                comment = stripped.lstrip("#").strip()
                if comment:
                    return comment
    except OSError:
        pass
    return path.stem


def list_scenarios():
    custom = []
    omni = []
    sim3d = []
    if SIM_CONFIG_DIR.is_dir():
        for p in sorted(SIM_CONFIG_DIR.glob("*.yaml")):
            rel = f"configs/sim/{p.name}"
            desc = extract_yaml_description(p)
            if p.name.startswith("rm_custom_"):
                short = p.stem[len("rm_custom_"):]
                custom.append({
                    "id": rel,
                    "name": p.stem,
                    "label": f"{short} · {desc}",
                    "description": desc,
                    "custom": True,
                })
            elif p.name.startswith("rm_omni_"):
                omni.append({
                    "id": rel,
                    "name": p.stem,
                    "label": f"{p.stem.replace('rm_omni_', '')} · {desc}",
                    "description": desc,
                })
            else:
                sim3d.append({
                    "id": rel,
                    "name": p.stem,
                    "label": f"{p.stem.replace('rm_', '')} · {desc}",
                    "description": desc,
                })
    groups = []
    if custom:
        groups.append({"label": "自定义在线编辑工况 (rm_custom)", "items": custom})
    groups.append({"label": "RM 全向极限急启急停 (IMM 核心调参)", "items": omni})
    groups.append({"label": "3D 仿真工况 (configs/sim)", "items": sim3d})
    return {"groups": groups}


def _finite_float(val, default=0.0, lo=None, hi=None):
    try:
        v = float(val)
    except (TypeError, ValueError):
        v = float(default)
    if not math.isfinite(v):
        raise ValueError("数值必须为有限实数")
    if lo is not None:
        v = max(lo, v)
    if hi is not None:
        v = min(hi, v)
    return v


def build_custom_sim_yaml(payload: dict) -> str:
    traj = payload.get("trajectory") or payload
    mode = str(traj.get("mode", "trapezoid")).strip().lower()
    if mode not in ("trapezoid", "spline", "profile"):
        raise ValueError(f"不支持的轨迹模式: {mode}")
    loop_mode = str(traj.get("loop_mode", "pingpong")).strip().lower()
    if loop_mode not in ("once", "pingpong", "loop"):
        raise ValueError(f"不支持的循环模式: {loop_mode}")

    wps = traj.get("waypoints")
    if not isinstance(wps, list) or len(wps) < 2 or len(wps) > 100:
        raise ValueError("航点数量必须在 2 ~ 100 之间")

    default_speed = _finite_float(traj.get("default_speed", 2.5), 2.5, 0.1, 15.0)
    default_accel = _finite_float(traj.get("default_accel", 4.0), 4.0, 0.1, 20.0)
    default_spin = _finite_float(traj.get("default_spin", 0.0), 0.0, -30.0, 30.0)
    duration = _finite_float(traj.get("duration", 12.0), 12.0, 1.0, 120.0)
    eval_start = _finite_float(traj.get("eval_start", 2.0), 2.0, 0.0, max(0.0, duration - 0.5))
    desc = str(payload.get("description") or traj.get("description") or f"在线编辑轨迹 ({mode}/{loop_mode})").replace('"', "'")

    def _opt_pos_float(val, lo, hi):
        if val is None or str(val).strip() == "":
            return None
        v = float(val)
        if not math.isfinite(v) or v <= 0:
            return None
        return round(max(lo, min(hi, v)), 4)

    max_speed = _opt_pos_float(traj.get("max_speed", None), 0.2, 20.0)
    max_accel = _opt_pos_float(traj.get("max_accel", None), 0.2, 30.0)
    max_jerk = _opt_pos_float(traj.get("max_jerk", None), 0.5, 200.0)
    constrain_positions = bool(traj.get("constrain_positions", False))

    sensor_cfg = payload.get("sensor") or {}
    pixel_sigma = _finite_float(sensor_cfg.get("pixel_sigma", 1.5), 1.5, 0.0, 10.0)
    colored_noise = bool(sensor_cfg.get("colored_noise", True))
    optimize_yaw = bool(sensor_cfg.get("optimize_yaw", True))
    seed = int(_finite_float(sensor_cfg.get("seed", 42), 42, 0, 2**31 - 1))

    parsed_wps = []
    for i, w in enumerate(wps):
        if not isinstance(w, dict):
            raise ValueError(f"航点 {i} 格式非法")
        x = _finite_float(w.get("x", 4.5), 4.5, 0.5, 30.0)
        y = _finite_float(w.get("y", 0.0), 0.0, -20.0, 20.0)
        z = _finite_float(w.get("z", 0.2), 0.2, -2.0, 5.0)
        speed = _finite_float(w.get("speed", -1.0), -1.0, -1.0, 15.0)
        accel = _finite_float(w.get("accel", -1.0), -1.0, -1.0, 20.0)
        dwell = _finite_float(w.get("dwell", 0.0), 0.0, 0.0, 10.0)
        spin_val = w.get("spin_rate", None)
        has_spin = spin_val is not None and str(spin_val).strip() != ""
        spin_rate = _finite_float(spin_val, 0.0, -30.0, 30.0) if has_spin else None

        seg_type = str(w.get("seg_type", "auto") or "auto").strip().lower()
        if seg_type not in ("auto", "const_vel", "const_accel", "burst_stop"):
            raise ValueError(f"不支持的段约束类型: {seg_type}")
        ts_val = w.get("target_speed", None)
        has_ts = ts_val is not None and str(ts_val).strip() != "" and float(ts_val) > 0
        target_speed = _finite_float(ts_val, -1.0, 0.1, 15.0) if has_ts else None
        ta_val = w.get("target_accel", None)
        has_ta = ta_val is not None and str(ta_val).strip() != ""
        target_accel = _finite_float(ta_val, 0.0, -25.0, 25.0) if has_ta else None

        parsed_wps.append({
            "pos": [round(x, 4), round(y, 4), round(z, 4)],
            "speed": round(speed, 4),
            "accel": round(accel, 4),
            "dwell": round(dwell, 4),
            "spin_rate": round(spin_rate, 4) if spin_rate is not None else None,
            "seg_type": seg_type,
            "target_speed": round(target_speed, 4) if target_speed is not None else None,
            "target_accel": round(target_accel, 4) if target_accel is not None else None,
        })

    doc = {
        "sim": {
            "min_dt": 0.001,
            "duration": round(duration, 3),
            "eval_start": round(eval_start, 3),
            "description": desc,
        },
        "robot": {
            "armors": 4,
            "armor_radius": 0.22,
            "armor_dz": 0.0,
            "armor_width": 0.135,
            "armor_height": 0.055,
            "body_radius": 0.30,
        },
        "initial": {
            "position": parsed_wps[0]["pos"],
            "velocity": [0.0, 0.0, 0.0],
            "yaw": 0.0,
            "pitch": 0.0,
            "roll": 0.0,
            "spin_phase": 0.0,
        },
        "waypoints": {
            "mode": mode,
            "loop_mode": loop_mode,
            "default_speed": round(default_speed, 4),
            "default_accel": round(default_accel, 4),
            "default_spin": round(default_spin, 4),
            **({"max_speed": max_speed} if max_speed is not None else {}),
            **({"max_accel": max_accel} if max_accel is not None else {}),
            **({"max_jerk": max_jerk} if max_jerk is not None else {}),
            **({"constrain_positions": True} if constrain_positions else {}),
            "points": [],
        },
        "sensor": {
            "schedule": {"t0": 0.0, "interval": 0.0125, "jitter": 0.0},
            "seed": seed,
            "dropout": 0.0,
            "max_range": 40.0,
            "facing_min_cos": 0.2,
            "camera": {
                "enabled": True,
                "position": [0.0, 0.0, 0.0],
                "target": [4.5, 0.0, 0.2],
                "fov_half_deg": 75.0,
                "output_in_camera_frame": False,
            },
            "pnp": {
                "enabled": True,
                "pixel_sigma": round(pixel_sigma, 4),
                "fx": 2366.5332865,
                "fy": 2363.3474547,
                "cx": 745.1877159,
                "cy": 550.4481598,
                "k1": 0.0,
                "k2": 0.0,
                "p1": 0.0,
                "p2": 0.0,
                "k3": 0.0,
                "armor_width": 0.135,
                "armor_height": 0.055,
                "armor_pitch_deg": 15.0,
                "optimize_yaw": optimize_yaw,
            },
            "colored_noise": {
                "enabled": colored_noise,
                "colored_ratio": 0.82,
                "corr_time": 0.20,
                "slow_ratio": 0.35,
                "slow_corr_time": 1.50,
                "student_t_dof": 5.0,
                "outlier_prob": 0.02,
                "outlier_scale": 3.5,
                "pnp_shift_ratio": 0.45,
                "pnp_scale_ratio": 0.55,
            },
        },
    }

    for wp in parsed_wps:
        pt = {"pos": wp["pos"]}
        if wp["speed"] > 0:
            pt["speed"] = wp["speed"]
        if wp["accel"] > 0:
            pt["accel"] = wp["accel"]
        if wp["dwell"] > 0:
            pt["dwell"] = wp["dwell"]
        if wp["spin_rate"] is not None:
            pt["spin_rate"] = wp["spin_rate"]
        if wp["seg_type"] != "auto":
            pt["seg_type"] = wp["seg_type"]
        if wp["target_speed"] is not None:
            pt["target_speed"] = wp["target_speed"]
        if wp["target_accel"] is not None:
            pt["target_accel"] = wp["target_accel"]
        doc["waypoints"]["points"].append(pt)

    header = "# 在线可视化编辑器生成的自定义轨迹工况\n"
    return header + yaml.safe_dump(doc, allow_unicode=True, sort_keys=False, default_flow_style=None)


class VizHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def _send_bytes(self, code: int, content_type: str, body: bytes):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, code: int, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self._send_bytes(code, "application/json; charset=utf-8", body)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path == "/":
            index_file = STATIC_DIR / "index.html"
            if not index_file.is_file():
                self._send_bytes(404, "text/plain", b"index.html not found")
                return
            self._send_bytes(200, "text/html; charset=utf-8", index_file.read_bytes())
            return

        if parsed.path.startswith("/static/"):
            rel = parsed.path[len("/static/"):]
            if not rel or "/" in rel or "\\" in rel or rel in (".", ".."):
                self._send_bytes(404, "text/plain", b"Not found")
                return
            target = (STATIC_DIR / rel).resolve()
            if target.parent != STATIC_DIR.resolve() or not target.is_file():
                self._send_bytes(404, "text/plain", b"Not found")
                return
            ctype, _ = mimetypes.guess_type(str(target))
            self._send_bytes(200, f"{ctype or 'application/octet-stream'}; charset=utf-8", target.read_bytes())
            return

        if parsed.path == "/api/scenarios":
            self._send_json(200, list_scenarios())
            return

        if parsed.path == "/api/scenario_data":
            q = urllib.parse.parse_qs(parsed.query)
            sim_rel = (q.get("sim") or [""])[0]
            target = (ROOT_DIR / sim_rel).resolve()
            sim_root = SIM_CONFIG_DIR.resolve()
            if not sim_rel or (target.parent != sim_root) or not target.is_file():
                self._send_json(404, {"error": "未找到指定的工况 YAML"})
                return
            try:
                data = yaml.safe_load(target.read_text(encoding="utf-8")) or {}
            except Exception as e:
                self._send_json(500, {"error": f"解析 YAML 失败: {e}"})
                return
            sim_sec = data.get("sim") or {}
            wp_sec = data.get("waypoints")
            short_name = target.stem[len("rm_custom_"):] if target.name.startswith("rm_custom_") else target.stem
            self._send_json(200, {
                "ok": True,
                "id": f"configs/sim/{target.name}",
                "name": short_name,
                "editable": isinstance(wp_sec, dict),
                "description": sim_sec.get("description", extract_yaml_description(target)),
                "sim": sim_sec,
                "waypoints": wp_sec,
            })
            return

        if parsed.path == "/api/run":
            q = urllib.parse.parse_qs(parsed.query)
            cmd = [str(RUNNER_BIN)]
            for k in ALLOWED_PARAMS:
                if k in q and q[k]:
                    cmd.extend([f"--{k}", q[k][0]])
            self._run_runner(cmd)
            return

        self._send_bytes(404, "text/plain", b"Not found")

    def _read_json_body(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            raise ValueError("非法的 Content-Length")
        if length <= 0 or length > 262144:
            raise ValueError("请求体大小超出限制 (1B ~ 256KB)")
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def _run_runner(self, cmd):
        try:
            out = subprocess.check_output(cmd, cwd=str(ROOT_DIR), stderr=subprocess.STDOUT)
            self._send_bytes(200, "application/json; charset=utf-8", out)
        except subprocess.CalledProcessError as e:
            msg = e.output.decode("utf-8", "ignore")
            try:
                json.loads(msg)
                self._send_bytes(500, "application/json; charset=utf-8", msg.encode("utf-8"))
            except json.JSONDecodeError:
                self._send_json(500, {"error": msg})

    def do_POST(self):
        parsed = urllib.parse.urlparse(self.path)
        try:
            body = self._read_json_body()
        except Exception as e:
            self._send_json(400, {"error": str(e)})
            return

        if parsed.path == "/api/run_custom":
            try:
                yaml_text = build_custom_sim_yaml(body)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
                return

            tmp_path = None
            try:
                with tempfile.NamedTemporaryFile(
                    mode="w", suffix=".yaml", prefix="rm_custom_", delete=False, encoding="utf-8"
                ) as tf:
                    tf.write(yaml_text)
                    tmp_path = tf.name
                cmd = [str(RUNNER_BIN), "--sim", tmp_path]
                params = body.get("params") or {}
                for k in ALLOWED_PARAMS:
                    if k in ("sim", "scenario"):
                        continue
                    if k in params and params[k] is not None and str(params[k]) != "":
                        cmd.extend([f"--{k}", str(params[k])])
                self._run_runner(cmd)
            finally:
                if tmp_path and os.path.exists(tmp_path):
                    os.unlink(tmp_path)
            return

        if parsed.path == "/api/save_scenario":
            raw_name = str(body.get("name", "")).strip()
            if not re.fullmatch(r"[a-zA-Z0-9_-]{1,40}", raw_name):
                self._send_json(400, {"error": "场景名只允许 1~40 位字母、数字、下划线或短横线"})
                return
            try:
                yaml_text = build_custom_sim_yaml(body)
            except Exception as e:
                self._send_json(400, {"error": str(e)})
                return
            out_file = SIM_CONFIG_DIR / f"rm_custom_{raw_name}.yaml"
            out_file.write_text(yaml_text, encoding="utf-8")
            self._send_json(200, {
                "ok": True,
                "id": f"configs/sim/{out_file.name}",
                "scenarios": list_scenarios(),
            })
            return

        if parsed.path == "/api/delete_scenario":
            sim_id = str(body.get("id", "")).strip()
            if not re.fullmatch(r"configs/sim/rm_custom_[a-zA-Z0-9_-]+\.yaml", sim_id):
                self._send_json(400, {"error": "仅允许删除自定义工况 (rm_custom_*.yaml)"})
                return
            target = (ROOT_DIR / sim_id).resolve()
            if target.parent == SIM_CONFIG_DIR.resolve() and target.is_file():
                target.unlink()
            self._send_json(200, {"ok": True, "scenarios": list_scenarios()})
            return

        self._send_bytes(404, "text/plain", b"Not found")


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    allow_reuse_address = True


def main():
    parser = argparse.ArgumentParser(description="rm_kf_sim 实时调参可视化服务器")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=int(os.environ.get("IMM_VIZ_PORT", "8765")))
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    ensure_built()
    url = f"http://{args.host}:{args.port}"
    print(f"[rm_kf_sim viz] 实时调参可视化界面已启动: {url}")
    print("[rm_kf_sim viz] 按 Ctrl+C 退出。")
    if not args.no_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass

    srv = ThreadingHTTPServer((args.host, args.port), VizHandler)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n[rm_kf_sim viz] 已退出。")


if __name__ == "__main__":
    main()

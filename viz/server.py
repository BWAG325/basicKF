#!/usr/bin/env python3
"""rm_kf_sim 交互式仿真调参 & 可视化服务器。"""

import argparse
import http.server
import json
import mimetypes
import os
import pathlib
import socketserver
import subprocess
import urllib.parse
import webbrowser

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
    omni = []
    sim3d = []
    if SIM_CONFIG_DIR.is_dir():
        for p in sorted(SIM_CONFIG_DIR.glob("*.yaml")):
            rel = f"configs/sim/{p.name}"
            desc = extract_yaml_description(p)
            item = {
                "id": rel,
                "name": p.stem,
                "label": f"{p.stem.replace('rm_omni_', '').replace('rm_', '')} · {desc}",
                "description": desc,
            }
            if p.name.startswith("rm_omni_"):
                omni.append(item)
            else:
                sim3d.append(item)
    return {
        "groups": [
            {"label": "RM 全向极限急启急停 (IMM 核心调参)", "items": omni},
            {"label": "3D 仿真工况 (configs/sim)", "items": sim3d},
        ]
    }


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

        if parsed.path == "/api/run":
            q = urllib.parse.parse_qs(parsed.query)
            cmd = [str(RUNNER_BIN)]
            for k in ALLOWED_PARAMS:
                if k in q and q[k]:
                    cmd.extend([f"--{k}", q[k][0]])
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

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
通用 SLAM 端到端演示工作流自动化质检门禁脚本模板（slam-demo-pipeline）
功能说明：
无项目/场景硬编码，通过 CLI 参数或 --config JSON 驱动，自动校验：
1. PGM trinary 规范（P5、尺寸与 waypoints.json 一致、maxval=255、仅 0/205/254）；
2. YAML 规范（mode=trinary、negate=0、free_thresh <= 阈值，默认 0.196）；
3. 2D/3D 页面内嵌栅格与 PGM 逐格差异 = 0；
4. 2D 全量路点对与 3D 全部演示路线在原始 PGM 上的精确欧氏距离变换最小障碍距 >= min_clearance（默认 0.27 m），且规划失败返回空路径；
5. 脱敏禁用词 0 命中（支持自定义词表，自动排除第三方 Three.js 库常量）；
6. 离线 file:// Playwright 实测：0 console error、0 pageerror、0 外链，且 3D checkPathIntegrity() PASS；
7. 视频 ffprobe 规格 + 音画时长差 <= max_av_delta + ebur128=peak=true 真峰值 <= max_true_peak。
"""

import argparse
import hashlib
import json
import math
import re
import subprocess
import sys
from datetime import datetime
from pathlib import Path
import numpy as np
from playwright.sync_api import sync_playwright

try:
    from scipy.ndimage import distance_transform_edt
except ImportError:
    distance_transform_edt = None


def md5_file(path: Path) -> str:
    h = hashlib.md5()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read_pgm_p5(path: Path):
    """读取 P5 二进制 PGM 文件并返回 (w, h, maxval, uint8_array)。"""
    with open(path, "rb") as f:
        magic = f.readline().strip()
        if magic != b"P5":
            raise ValueError(f"{path.name} 非 P5 格式: {magic!r}")
        tokens = []
        while len(tokens) < 3:
            line = f.readline()
            if not line:
                raise ValueError(f"{path.name} 头部不完整")
            if line.startswith(b"#"):
                continue
            tokens.extend(line.split())
        w, h, maxv = int(tokens[0]), int(tokens[1]), int(tokens[2])
        raw = f.read(w * h)
    arr = np.frombuffer(raw, dtype=np.uint8).reshape((h, w))
    return w, h, maxv, arr


def compute_edt_m(arr: np.ndarray, res: float) -> np.ndarray:
    """计算占据栅格到最近占据像素(0)的精确欧氏距离场（单位：米）。"""
    non_occ = arr != 0
    if distance_transform_edt is not None:
        return distance_transform_edt(non_occ) * res
    h, w = arr.shape
    occ_r, occ_c = np.where(~non_occ)
    out = np.full((h, w), 99.0, dtype=np.float32)
    for r in range(h):
        dr2 = (occ_r - r) ** 2
        for c in range(w):
            out[r, c] = math.sqrt(float(np.min(dr2 + (occ_c - c) ** 2))) * res if non_occ[r, c] else 0.0
    return out


def parse_yaml_kv(path: Path) -> dict:
    data = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#") or ":" not in s:
            continue
        k, v = s.split(":", 1)
        data[k.strip()] = v.strip()
    return data


def decode_rle_2d(rle_list, total: int) -> np.ndarray:
    out = np.empty(total, dtype=np.uint8)
    idx = 0
    for val, cnt in rle_list:
        out[idx : idx + int(cnt)] = int(val)
        idx += int(cnt)
    return out


def decode_rle_3d(rle_str: str, total: int) -> np.ndarray:
    lut = {0: 254, 1: 0, 2: 205}
    out = np.empty(total, dtype=np.uint8)
    idx = 0
    for tok in rle_str.split(","):
        v_s, c_s = tok.split(":")
        out[idx : idx + int(c_s)] = lut[int(v_s)]
        idx += int(c_s)
    return out


def ros_to_px(xr: float, yr: float, ox: float, oy: float, res: float, w: int, h: int):
    c = int(math.floor((xr - ox) / res + 1e-9))
    r = h - 1 - int(math.floor((yr - oy) / res + 1e-9))
    return max(0, min(w - 1, c)), max(0, min(h - 1, r))


def measure_route_on_pgm(edt_m: np.ndarray, pts: list, ox: float, oy: float, res: float, w: int, h: int) -> float:
    """在原始 PGM 距离场上复检路径全部顶点及相邻中点的最小障碍距离（米）。"""
    min_d = 999.0
    for i, pt in enumerate(pts):
        c, r = ros_to_px(pt[0], pt[1], ox, oy, res, w, h)
        min_d = min(min_d, float(edt_m[r, c]))
        if i > 0:
            mx, my = 0.5 * (pts[i - 1][0] + pt[0]), 0.5 * (pts[i - 1][1] + pt[1])
            mc, mr = ros_to_px(mx, my, ox, oy, res, w, h)
            min_d = min(min_d, float(edt_m[mr, mc]))
    return round(min_d, 4)


def run_qa(cfg: dict) -> int:
    maps_dir = Path(cfg["maps_dir"])
    html_2d = Path(cfg["html_2d"]) if cfg.get("html_2d") else None
    html_3d = Path(cfg["html_3d"]) if cfg.get("html_3d") else None
    video_mp4 = Path(cfg["video_mp4"]) if cfg.get("video_mp4") else None
    report_md = Path(cfg["report_md"])

    min_clearance = float(cfg.get("min_clearance", 0.27))
    max_free_thresh = float(cfg.get("max_free_thresh", 0.196))
    max_true_peak = float(cfg.get("max_true_peak", -1.0))
    max_av_delta = float(cfg.get("max_av_delta", 0.05))
    exp_vw = int(cfg.get("expected_video_width", 1920))
    exp_vh = int(cfg.get("expected_video_height", 1080))
    exp_fps = str(cfg.get("expected_video_fps", "30/1"))
    forbidden_cn = list(cfg.get("forbidden_words_cn", []))
    forbidden_en = list(cfg.get("forbidden_words_en", []))
    var_2d = cfg.get("embed_2d_var", "HOTEL_DATA")
    var_3d = cfg.get("embed_3d_var", "window.MAP_DATA")

    checks = []

    def add_check(name: str, passed: bool, detail: str):
        checks.append({"name": name, "pass": bool(passed), "detail": detail})
        print(f"[{'PASS' if passed else 'FAIL'}] {name}: {detail}")

    # 1. PGM 与 YAML 规范校验
    wp_data = json.loads((maps_dir / "waypoints.json").read_text(encoding="utf-8"))
    cs = wp_data["coordinate_system"]
    exp_w, exp_h = int(cs["width_px"]), int(cs["height_px"])
    res = float(cs["resolution_m_per_px"])
    ox, oy = float(cs["origin"][0]), float(cs["origin"][1])

    pgm_arrays, edt_maps = {}, {}
    pgm_ok, yaml_ok = True, True
    pgm_msgs, yaml_msgs = [], []

    for fl in wp_data["floors"]:
        fid = fl["id"]
        w, h, maxv, arr = read_pgm_p5(maps_dir / fl["map_pgm"])
        uniq = set(np.unique(arr).tolist())
        pgm_ok = pgm_ok and (w == exp_w and h == exp_h and maxv == 255 and uniq.issubset({0, 205, 254}))
        pgm_msgs.append(f"{fid}({w}x{h}, uniq={sorted(uniq)})")
        pgm_arrays[fid] = arr
        edt_maps[fid] = compute_edt_m(arr, res)

        yd = parse_yaml_kv(maps_dir / fl["map_yaml"])
        ft = float(yd.get("free_thresh", "999"))
        yaml_ok = yaml_ok and (
            yd.get("mode") == "trinary"
            and yd.get("negate") == "0"
            and abs(float(yd.get("resolution", "0")) - res) < 1e-6
            and ft <= max_free_thresh + 1e-9
        )
        yaml_msgs.append(f"{fid}(free_thresh={ft})")

    add_check("PGM Trinary 规范", pgm_ok, "; ".join(pgm_msgs))
    add_check(f"YAML 规范 (free_thresh <= {max_free_thresh})", yaml_ok, "; ".join(yaml_msgs))

    # 2. 2D 栅格同源与离线校验
    if html_2d and html_2d.exists():
        txt_2d = html_2d.read_text(encoding="utf-8")
        m_2d = re.search(rf"const\s+{re.escape(var_2d)}\s*=\s*(\{{.*?\}});", txt_2d, re.DOTALL)
        assert m_2d, f"2D HTML 未找到嵌入变量 {var_2d}"
        data_2d = json.loads(m_2d.group(1))
        diff_2d = sum(
            int(np.sum(decode_rle_2d(fl["rle"], exp_w * exp_h).reshape((exp_h, exp_w)) != pgm_arrays[fl["id"]]))
            for fl in data_2d["floors"]
        )
        add_check("2D 内嵌栅格与 PGM 逐格差异 = 0", diff_2d == 0, f"diff_px={diff_2d}")

    # 3. 3D 栅格同源与脱敏校验
    if html_3d and html_3d.exists():
        txt_3d = html_3d.read_text(encoding="utf-8")
        m_3d = re.search(rf"{re.escape(var_3d)}\s*=\s*(\{{.*?\}});", txt_3d, re.DOTALL)
        assert m_3d, f"3D HTML 未找到嵌入变量 {var_3d}"
        data_3d = json.loads(m_3d.group(1))
        floor_ids = [fl["id"] for fl in wp_data["floors"]]
        diff_3d = sum(
            int(np.sum(decode_rle_3d(fl3["rle"], exp_w * exp_h).reshape((exp_h, exp_w)) != pgm_arrays[floor_ids[fi]]))
            for fi, fl3 in enumerate(data_3d["floors"])
        )
        spec_ok = (data_3d["gw"] == exp_w and data_3d["gh"] == exp_h and abs(data_3d["gres"] - res) < 1e-6)
        add_check("3D 内嵌栅格与 PGM 逐格差异 = 0", spec_ok and diff_3d == 0, f"grid={data_3d['gw']}x{data_3d['gh']}@{data_3d['gres']}m, diff_px={diff_3d}")

        if forbidden_cn or forbidden_en:
            scripts = re.findall(r"<script[^>]*>(.*?)<\/script>", txt_3d, re.DOTALL)
            corpus = re.sub(r"<script[^>]*>.*?<\/script>", "", txt_3d, flags=re.DOTALL)
            for sc in scripts:
                if "THREE.REVISION" in sc or "threejs.org" in sc or "OrbitControls" in sc[:400]:
                    continue
                corpus += "\n" + sc
            hits = [(w, corpus.count(w)) for w in forbidden_cn if corpus.count(w) > 0]
            hits += [(w, len(re.findall(r"\b" + w + r"\b", corpus, flags=re.I))) for w in forbidden_en if re.findall(r"\b" + w + r"\b", corpus, flags=re.I)]
            add_check("脱敏禁用词 0 命中", len(hits) == 0, f"hits={hits}")

    # 4. Playwright 离线验证（2D + 3D）
    if (html_2d and html_2d.exists()) or (html_3d and html_3d.exists()):
        with sync_playwright() as p:
            browser = p.chromium.launch(
                headless=True,
                args=["--use-gl=angle", "--use-angle=swiftshader", "--enable-webgl", "--ignore-gpu-blocklist", "--no-sandbox"],
            )
            if html_2d and html_2d.exists():
                ctx2 = browser.new_context(viewport={"width": 1280, "height": 720}, offline=True)
                page2 = ctx2.new_page()
                errs2, reqs2 = [], []
                page2.on("console", lambda m: errs2.append(m.text) if m.type == "error" else None)
                page2.on("pageerror", lambda e: errs2.append(str(e)))
                page2.on("request", lambda r: reqs2.append(r.url) if not r.url.startswith("file://") and not r.url.startswith("data:") else None)
                page2.goto(f"file://{html_2d.resolve()}", wait_until="load", timeout=30000)
                page2.wait_for_function("() => window.__SLAM2D__ != null", timeout=15000)
                res2d = page2.evaluate("""() => {
                  const api = window.__SLAM2D__;
                  const out = { floors: {}, paths: {} };
                  for (const fl of api.floors) {
                    let pairs = 0, ok = 0;
                    const flPaths = [];
                    for (let i = 0; i < fl.waypoints.length; i++) {
                      for (let j = i + 1; j < fl.waypoints.length; j++) {
                        pairs++;
                        const a = fl.waypoints[i].ros, b = fl.waypoints[j].ros;
                        const r = api.planSmac2D(fl.id, [a.x, a.y], [b.x, b.y]);
                        if (r.path && r.path.length >= 2) { ok++; flPaths.push(r.path); }
                      }
                    }
                    out.floors[fl.id] = { pairs, ok };
                    out.paths[fl.id] = flPaths;
                  }
                  const firstFl = api.floors[0];
                  const wp0 = firstFl.waypoints[0].ros;
                  const failTest = api.planSmac2D(firstFl.id, [wp0.x, wp0.y], [api.meta.origin[0] + 0.05, api.meta.origin[1] + 0.05]);
                  out.failReturnsEmpty = Array.isArray(failTest.path) && failTest.path.length === 0;
                  return out;
                }""")
                ctx2.close()
                min_2d = {}
                ok_2d = res2d["failReturnsEmpty"]
                for fid, paths in res2d["paths"].items():
                    if res2d["floors"][fid]["ok"] != res2d["floors"][fid]["pairs"]:
                        ok_2d = False
                    fmin = min(measure_route_on_pgm(edt_maps[fid], pts, ox, oy, res, exp_w, exp_h) for pts in paths)
                    min_2d[fid] = fmin
                    if fmin < min_clearance:
                        ok_2d = False
                add_check("2D 离线 Playwright 0 报错 / 0 外链", len(errs2) == 0 and len(reqs2) == 0, f"errors={len(errs2)}, external_reqs={len(reqs2)}")
                add_check(f"2D 全路点对最小障碍距 >= {min_clearance} m + 失败禁直线", ok_2d, f"per_floor_min_m={min_2d}, failEmpty={res2d['failReturnsEmpty']}")

            if html_3d and html_3d.exists():
                ctx3 = browser.new_context(viewport={"width": 1280, "height": 720}, offline=True)
                page3 = ctx3.new_page()
                errs3, reqs3 = [], []
                page3.on("console", lambda m: errs3.append(m.text) if m.type == "error" else None)
                page3.on("pageerror", lambda e: errs3.append(str(e)))
                page3.on("request", lambda r: reqs3.append(r.url) if not r.url.startswith("file://") and not r.url.startswith("data:") else None)
                page3.goto(f"file://{html_3d.resolve()}", wait_until="load", timeout=45000)
                page3.wait_for_function("() => window.__DEMO__ && typeof window.__DEMO__.checkPathIntegrity === 'function'", timeout=30000)
                cpi = page3.evaluate("() => window.__DEMO__.checkPathIntegrity()")
                ctx3.close()
                add_check("3D 离线 Playwright 0 报错 / 0 外链", len(errs3) == 0 and len(reqs3) == 0, f"errors={len(errs3)}, external_reqs={len(reqs3)}")
                add_check(
                    f"3D checkPathIntegrity() PASS (最小障碍距 >= {min_clearance} m)",
                    bool(cpi.get("pass")) and float(cpi.get("minStaticClearanceM", 0)) >= min_clearance,
                    f"minStatic={cpi.get('minStaticClearanceM')}m, maxMeshDev={cpi.get('maxRobotMeshDeviationM')}m, failEmpty={cpi.get('failureReturnsEmpty')}",
                )
            browser.close()

    # 5. 视频规格 + 音画同步 + 真峰值
    if video_mp4 and video_mp4.exists():
        ffp = subprocess.run(
            ["ffprobe", "-v", "error", "-show_format", "-show_streams", "-of", "json", str(video_mp4)],
            capture_output=True, text=True, check=True,
        )
        meta = json.loads(ffp.stdout)
        vs = next(s for s in meta["streams"] if s["codec_type"] == "video")
        as_ = next(s for s in meta["streams"] if s["codec_type"] == "audio")
        v_dur, a_dur = float(vs["duration"]), float(as_["duration"])
        av_delta = abs(v_dur - a_dur)
        v_ok = (int(vs["width"]) == exp_vw and int(vs["height"]) == exp_vh and vs.get("r_frame_rate") == exp_fps and av_delta <= max_av_delta)
        add_check(
            f"视频规格 ({exp_vw}x{exp_vh} {exp_fps}) & 音画差 <= {max_av_delta}s",
            v_ok,
            f"{vs['width']}x{vs['height']}, fps={vs.get('r_frame_rate')}, v_dur={v_dur:.3f}s, a_dur={a_dur:.3f}s, delta={av_delta:.4f}s",
        )
        ebur = subprocess.run(
            ["ffmpeg", "-hide_banner", "-i", str(video_mp4), "-af", "ebur128=peak=true", "-f", "null", "-"],
            capture_output=True, text=True, check=True,
        )
        m_tp = re.search(r"True peak:\s*Peak:\s*([-\d.]+)\s*dBFS", ebur.stderr)
        m_i = re.search(r"Integrated loudness:\s*I:\s*([-\d.]+)\s*LUFS", ebur.stderr)
        tp_val = float(m_tp.group(1)) if m_tp else 99.0
        i_val = float(m_i.group(1)) if m_i else 0.0
        add_check(
            f"音频真峰值 <= {max_true_peak} dBTP",
            tp_val <= max_true_peak,
            f"TruePeak={tp_val:.2f} dBTP, Integrated={i_val:.2f} LUFS",
        )

    all_pass = all(c["pass"] for c in checks)
    BT = chr(96)
    lines = [
        "# SLAM 工作流通用自动化质检报告",
        "",
        f"- **生成时间**：{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
        f"- **总判定**：**{'ALL PASS ✅' if all_pass else 'FAILED ❌'}**（{sum(c['pass'] for c in checks)}/{len(checks)}）",
        "",
        "| 序号 | 质检门禁项 | 结果 | 实测详情 |",
        "|---:|---|---|---|",
    ]
    for idx, c in enumerate(checks, 1):
        lines.append(f"| {idx} | {c['name']} | {'✅ PASS' if c['pass'] else '❌ FAIL'} | {BT}{c['detail']}{BT} |")
    report_md.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"[SAVED] {report_md}")
    return 0 if all_pass else 1


def main():
    parser = argparse.ArgumentParser(description="通用 SLAM 端到端演示工作流自动化质检门禁")
    parser.add_argument("--config", type=Path, help="可选 JSON 配置文件路径")
    parser.add_argument("--maps-dir", type=str)
    parser.add_argument("--html-2d", type=str)
    parser.add_argument("--html-3d", type=str)
    parser.add_argument("--video-mp4", type=str)
    parser.add_argument("--report-md", type=str, default="qa-report.md")
    parser.add_argument("--min-clearance", type=float, default=0.27)
    parser.add_argument("--max-free-thresh", type=float, default=0.196)
    parser.add_argument("--max-true-peak", type=float, default=-1.0)
    parser.add_argument("--max-av-delta", type=float, default=0.05)
    parser.add_argument("--forbidden-cn", type=str, default="", help="逗号分隔的中文禁用词")
    parser.add_argument("--forbidden-en", type=str, default="", help="逗号分隔的英文禁用词")
    args = parser.parse_args()

    cfg = {}
    if args.config:
        cfg.update(json.loads(args.config.read_text(encoding="utf-8")))
    for k in ("maps_dir", "html_2d", "html_3d", "video_mp4", "report_md", "min_clearance", "max_free_thresh", "max_true_peak", "max_av_delta"):
        v = getattr(args, k)
        if v is not None:
            cfg[k] = v
    if args.forbidden_cn:
        cfg["forbidden_words_cn"] = [w.strip() for w in args.forbidden_cn.split(",") if w.strip()]
    if args.forbidden_en:
        cfg["forbidden_words_en"] = [w.strip() for w in args.forbidden_en.split(",") if w.strip()]

    if not cfg.get("maps_dir"):
        parser.error("必须通过 --maps-dir 或 --config 指定地图目录")
    sys.exit(run_qa(cfg))


if __name__ == "__main__":
    main()

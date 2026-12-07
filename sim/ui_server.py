"""Web UI for the UWB TDOA downlink simulator.

    python ui_server.py                 # start the server and open a browser
    python ui_server.py --port 9000     # pick another port
    python ui_server.py --no-browser    # do not open a browser

The page is served from ui_page.html; everything else is a small JSON API on
top of the very same simulator engine that run.py uses, so the UI can never
drift away from the command line behaviour:

    GET  /                    the page
    GET  /api/scenarios       the scenario list with their default length
    POST /api/start           {"scenario": "...", "duration": 8000}
    GET  /api/step?id=&chunk= advance one session by <chunk> ms of sim time
    GET  /api/report?id=      the full report of a finished session
    POST /api/run             {"scenario": "...", "duration": 8000} -> report
"""

import argparse
import inspect
import json
import os
import sys
import threading
import traceback
import uuid
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)

import decompose          # noqa: E402
import scenarios          # noqa: E402

PAGE = os.path.join(_HERE, "ui_page.html")

DESCRIPTIONS = {
    "nominal": "5 个基站不同高度 —— 目标部署场景（3D 解算）",
    "nominal8": "8 个基站不同高度 —— 冗余组网",
    "flat4": "4 个共面基站 —— 求解器被迫退化到 2-D（记录该极限）",
    "four_mixed": "4 个基站高度各不相同 —— R7-M 的主场景（3D 解算）",
    "drift": "各设备晶振 ppm 偏差不同 —— 时钟漂移",
    "noisy": "传播路径叠加 20 cm 高斯噪声（多径/绕射）",
    "txjitter": "TX 流水线延迟剧烈漂移（±600 DTU，约 28 cm，病理级）",
    "txjitter_mid": "TX 流水线延迟中等漂移（±60 DTU，约 3 cm）",
    "one_down": "一个基站掉线 —— 标签仍应可定位",
    "two_down": "两个基站掉线 —— 降级但仍可解算",
    "net_not_ready": "只剩两个基站 —— 无法组网，标签上报 NET_NOT_READY",
    "unidirectional": "R=488 听不到参考基站 —— 拿不到栅格原点",
    "no_twr_corr": "参考基站停止广播 DS-TWR 校正 —— 槽位补偿失效",
    "wrong_coords": "配置坐标与实际位置不符 —— 求解器被喂了错误坐标",
    "tag_out_of_reach": "标签只能听到两个基站",
    "nlos_bias": "NLOS 遮挡：多径是固定有偏时延，把位置推离被挡基站",
    "moving_tag": "标签以 1.06 m/s 走动 —— TDOA 窗口滞后 + 3σ 门限锁死",
    "moving_fast2": "标签以 2.00 m/s 快走（奔跑）—— 最常用的快速移动档",
    "moving_fast": "标签以 2.57 m/s 冲刺 —— 最严苛的一档，解算跟不上运动",
}


def default_duration(name):
    fn = scenarios.SCENARIOS[name]
    try:
        return int(inspect.signature(fn).parameters["duration_ms"].default)
    except Exception:
        return 6000


# --------------------------------------------------------------------------- #
#  session handling
# --------------------------------------------------------------------------- #
class Session(object):
    """One running simulation, advanced in chunks so the UI can animate it."""

    def __init__(self, name, duration_ms):
        # every scenario function builds the sim, starts it and runs it.
        # duration_ms=0 arms the event queue without processing a single event,
        # which is exactly what we want: the UI drives the clock.
        sim, _rep = scenarios.SCENARIOS[name](duration_ms=0)
        self.id = uuid.uuid4().hex[:12]
        self.name = name
        self.sim = sim
        self.duration_ms = int(duration_ms)
        self.t_ms = 0.0
        self.done = False
        self.solved = 0
        self.degraded = 0
        self.err_sum = 0.0
        self.err_max = 0.0
        self.last = {}          # tag name -> (t_ms, pos, err, reason, n_valid)
        self.cursor = {}        # tag name -> index of the first unread solution
        # R7-M3: 高度的来源统计（测到 / 保持 / 参考 / 不可信）、
        # 帧间 z 跳变的最大值、发布的模式翻转次数 —— 这是 R7-M3 迟滞
        # 与 z 保持是否生效的直接证据，UI 上直接可见。
        self.z_prov = {"measured": 0, "held": 0, "reference": 0,
                       "uncertain": 0}
        self.z_prev = {}
        self.z_jump_max = 0.0
        self.mode_prev = {}
        self.mode_flips = 0
        self.history = []       # (t_ms, err_cm) for the error chart
        self.lock = threading.Lock()

    # ------------------------------------------------------------------ #
    def step(self, chunk_ms):
        with self.lock:
            if self.done:
                return self.snapshot()
            budget = min(chunk_ms, self.duration_ms - self.t_ms)
            if budget > 0:
                self.sim.run(budget)
                self.t_ms += budget
            if self.t_ms >= self.duration_ms - 1e-9:
                self.done = True
            self._collect()
            return self.snapshot()

    def _collect(self):
        for name, recs in self.sim.solutions.items():
            i = self.cursor.get(name, 0)
            for rec in recs[i:]:
                if rec.get("pos") is not None:
                    self.solved += 1
                    self.err_sum += rec["err_cm"]
                    self.err_max = max(self.err_max, rec["err_cm"])
                    self.history.append((round(self.t_ms, 1), rec["err_cm"]))
                info = rec.get("info") or {}
                if info.get("used_2d"):
                    self.degraded += 1
                if rec.get("pos") is not None:
                    z = rec["pos"]["z_cm"]
                    prev = self.z_prev.get(name)
                    if prev is not None:
                        jump = abs(z - prev)
                        if jump > self.z_jump_max:
                            self.z_jump_max = jump
                    self.z_prev[name] = z
                    if info.get("z_valid"):
                        self.z_prov["measured"] += 1
                    elif info.get("z_held"):
                        self.z_prov["held"] += 1
                    elif info.get("z_reference"):
                        self.z_prov["reference"] += 1
                    elif info.get("z_uncertain"):
                        self.z_prov["uncertain"] += 1
                    m = info.get("mode")
                    if name in self.mode_prev and self.mode_prev[name] != m:
                        self.mode_flips += 1
                    self.mode_prev[name] = m
                pos = rec.get("pos")
                self.last[name] = {
                    "t_ms": rec["t_ms"],
                    "pos": None if pos is None else
                           [pos["x_cm"], pos["y_cm"], pos["z_cm"]],
                    "err": rec.get("err_cm"),
                    "reason": info.get("reason"),
                    "n_valid": info.get("n_valid"),
                    "used_2d": bool(info.get("used_2d")),
                }
            self.cursor[name] = len(recs)

    # ------------------------------------------------------------------ #
    def snapshot(self):
        sim = self.sim
        anchors = []
        for rank, a in sorted(sim.anchors.items()):
            on_grid = (a.grid_base != 0) if a.is_ref else a.ref.have_ref
            anchors.append({
                "rank": rank,
                "role": "REF" if a.is_ref else "MEM",
                "slot": a.my_slot_idx,
                "phys": list(a.phys_cm),
                "cfg": list(a.cfg_cm),
                "tx": a.tx_count,
                "rx": a.rx_count,
                "on_grid": bool(on_grid),
                "twr_corr": bool(getattr(a, "twr_corr_valid", False)),
                "twr_stale": bool(getattr(a, "twr_corr_stale", False)),
                "tx_delay_dtu": round(a.tx_delay_dtu, 1),
                "tx_delay_valid": bool(a.tx_delay_valid),
                "net": a.net_state,
            })
        tags = []
        for name, t in sim.tags.items():
            info = self.last.get(name, {})
            tags.append({
                "name": name,
                "true": list(t.phys_cm),
                "last": info,
            })
        # R7-M4 / P0-M4: the TDOA window's 3-sigma gate -- how many
        # samples it threw away, and the longest run of rejections that
        # is going on right now.  A run that reaches
        # DL_TDOA_REJ_STREAK_MAX is the gate GIVING UP (the sample is
        # forced into the window); before the fix that never happened
        # and the window stayed frozen on an old series, so the reported
        # position was the place where the tag was seconds ago.
        win_rej = 0
        win_streak = 0
        for _t in sim.tags.values():
            for _tr in getattr(_t, "trackers", {}).values():
                _w = getattr(_tr, "tdoa_win", None)
                if _w is None:
                    continue
                win_rej += _w.rej
                if _w.rej_streak > win_streak:
                    win_streak = _w.rej_streak

        return {
            "id": self.id,
            "scenario": self.name,
            "t_ms": round(self.t_ms, 1),
            "duration_ms": self.duration_ms,
            "done": self.done,
            "anchors": anchors,
            "tags": tags,
            "stats": {
                "solves": sum(len(r) for r in sim.solutions.values()),
                "solved": self.solved,
                "degraded": self.degraded,
                "err_mean": (self.err_sum / self.solved) if self.solved else None,
                "err_max": self.err_max if self.solved else None,
                "z_prov": dict(self.z_prov),
                "z_jump_max": self.z_jump_max,
                "mode_flips": self.mode_flips,
                "win_rej": win_rej,
                "win_rej_streak": win_streak,
            },
            "history": self.history[-400:],
        }

    def report(self):
        rep = scenarios._report(self.sim)
        dec = rep.get("decomp")
        text = ""
        if dec and not dec.get("error"):
            text = decompose.format_report(dec)
        return {"report": rep, "decompose_text": text}


SESSIONS = {}
SESSIONS_LOCK = threading.Lock()


def get_session(sid):
    with SESSIONS_LOCK:
        return SESSIONS.get(sid)


def drop_session(sid):
    with SESSIONS_LOCK:
        SESSIONS.pop(sid, None)


# --------------------------------------------------------------------------- #
#  HTTP
# --------------------------------------------------------------------------- #
class Handler(BaseHTTPRequestHandler):
    server_version = "UWBSimUI/1.0"

    # -- helpers -- #
    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionAbortedError):
            pass

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj, default=str), )

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        try:
            return json.loads(self.rfile.read(n).decode("utf-8"))
        except Exception:
            return {}

    def log_message(self, fmt, *args):
        pass

    # -- routes -- #
    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        try:
            if u.path in ("/", "/index.html"):
                with open(PAGE, "rb") as fh:
                    self._send(200, fh.read(), "text/html; charset=utf-8")
            elif u.path == "/api/scenarios":
                out = []
                for name in scenarios.SCENARIOS:
                    out.append({
                        "name": name,
                        "duration": default_duration(name),
                        "desc": DESCRIPTIONS.get(name, ""),
                    })
                self._json(out)
            elif u.path == "/api/step":
                sid = (q.get("id") or [""])[0]
                chunk = int((q.get("chunk") or ["50"])[0])
                s = get_session(sid)
                if s is None:
                    self._json({"error": "no such session"}, 404)
                    return
                self._json(s.step(max(1, min(chunk, 2000))))
            elif u.path == "/api/report":
                sid = (q.get("id") or [""])[0]
                s = get_session(sid)
                if s is None:
                    self._json({"error": "no such session"}, 404)
                    return
                self._json(s.report())
            else:
                self._json({"error": "not found"}, 404)
        except Exception as exc:
            traceback.print_exc()
            self._json({"error": str(exc)}, 500)

    def do_POST(self):
        u = urlparse(self.path)
        try:
            body = self._body()
            if u.path == "/api/start":
                name = body.get("scenario") or "nominal"
                if name not in scenarios.SCENARIOS:
                    self._json({"error": "unknown scenario"}, 400)
                    return
                dur = int(body.get("duration") or default_duration(name))
                s = Session(name, dur)
                with SESSIONS_LOCK:
                    SESSIONS[s.id] = s
                self._json({"id": s.id, "scenario": name, "duration": dur})
            elif u.path == "/api/run":
                name = body.get("scenario") or "nominal"
                if name not in scenarios.SCENARIOS:
                    self._json({"error": "unknown scenario"}, 400)
                    return
                dur = int(body.get("duration") or default_duration(name))
                sim, rep = scenarios.SCENARIOS[name](duration_ms=dur)
                dec = rep.get("decomp")
                text = decompose.format_report(dec) if dec and not dec.get("error") else ""
                self._json({"report": rep, "decompose_text": text})
            elif u.path == "/api/compare":
                # 一次跑多个场景，把每个场景的误差曲线一起返回，
                # 这样 UI 上能把"改动前 / 改动后"或者"不同场景"叠在一张图里比。
                names = body.get("scenarios") or []
                if isinstance(names, str):
                    names = [names]
                dur = int(body.get("duration") or 6000)
                out = {"series": {}, "stats": {}, "duration": dur}
                for name in names:
                    if name not in scenarios.SCENARIOS:
                        continue
                    sim, rep = scenarios.SCENARIOS[name](duration_ms=dur)
                    tag = None
                    for k in sim.solutions:
                        if tag is None or len(sim.solutions[k]) > len(sim.solutions[tag]):
                            tag = k
                    series = []
                    if tag:
                        for r in sim.solutions[tag]:
                            if r.get("pos") is not None:
                                series.append([round(r["t_ms"], 1),
                                               round(r["err_cm"], 2)])
                    out["series"][name] = series
                    st = {"desc": DESCRIPTIONS.get(name, ""), "tag": tag}
                    if tag and isinstance(rep, dict) and tag in rep:
                        t = rep[tag]
                        for key in ("solves", "solved", "err_mean_cm",
                                    "err_max_cm", "err_rmse_cm",
                                    "err_mean_3d_cm", "degraded_pct",
                                    "err_win_mean_cm"):
                            st[key] = t.get(key)
                    out["stats"][name] = st
                self._json(out)
            else:
                self._json({"error": "not found"}, 404)
        except Exception as exc:
            traceback.print_exc()
            self._json({"error": str(exc)}, 500)


def main():
    ap = argparse.ArgumentParser(description="Web UI for the UWB simulator")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    url = "http://%s:%d/" % (args.host, args.port)
    print("UWB simulator UI: %s" % url)
    print("Ctrl-C to stop.")
    if not args.no_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nbye")
    finally:
        srv.server_close()


if __name__ == "__main__":
    main()

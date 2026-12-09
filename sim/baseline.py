"""回归基线：把每个场景的实测指标存档，改动前后自动对比。

用法
----
    python run.py --baseline            # 跑一遍全部场景，写 sim/baseline.json
    python run.py --regress             # 再跑一遍，和 baseline.json 对比
    python run.py --regress --tol 3     # 把容差收紧到 3%（默认 5%）
    python run.py --regress --scenario nominal

为什么需要它
------------
固件改动往往只动几行 C，但那几个百分点的影响很难从 17 个场景的输出里
靠肉眼分出来。基线文件把"改动前"的数字固化下来，之后每次改动跑一遍
--regress，变好 / 没变 / 变差的场景一眼就能分出来——变差的场景会让
命令返回非零退出码，可以直接挂到 CI 上。

判定规则
--------
* 误差类指标（err_*、degraded_pct）变小 = 变好，越大 = 变差；
* 解算类指标（solved）变大 = 变好；
* 变化幅度在容差之内 = 没变（模拟里 0.1 cm 级别的抖动不算回归）；
* 基线里没有的场景 = 新增（不算回归）；
* 基线里有、这次却没跑出来 = 消失（算回归）。

基线文件格式（sim/baseline.json）::

    {
      "meta": {"created": "...", "duration_ms": 8000, "git": "abc1234",
               "python": "3.11.9", "scenarios": 17},
      "scenarios": {
        "nominal": {"solved": 142, "err_mean_cm": 12.7}
      }
    }
"""

import json
import os
import subprocess
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, ".."))
sys.path.insert(0, _HERE)

import scenarios          # noqa: E402

BASELINE_PATH = os.path.join(_HERE, "baseline.json")

# (指标名, 越大越好吗)
# 误差类的越小越好；解算类的越大越好。
METRICS = (
    ("solved",         True),
    ("err_mean_cm",    False),
    ("err_rmse_cm",    False),
    ("err_max_cm",     False),
    ("err_mean_3d_cm", False),
    ("err_win_mean_cm", False),
    ("degraded_pct",   False),
    # P0-1: the same, but for the position the OPERATOR sees (the host's
    # smoothed one).  Without these the baseline only ever talked about
    # the solver -- and the host used to add 117 ms of lag on top.
    ("err_host_mean_cm", False),
    ("err_host_rmse_cm", False),
    ("err_host_max_cm",  False),
    ("host_dropped",     False),
)

# 报告里的中文名字（UI 和命令行都用它）
LABELS = {
    "solved":          "成功解算次数",
    "err_mean_cm":     "平均误差",
    "err_rmse_cm":     "均方根误差",
    "err_max_cm":      "最大误差",
    "err_mean_3d_cm":  "纯 3D 解平均误差",
    "err_win_mean_cm": "扣滞后后的误差",
    "degraded_pct":    "2D 降级比例",
    "err_host_mean_cm": "上位机看到的平均误差",
    "err_host_rmse_cm": "上位机看到的均方根误差",
    "err_host_max_cm":  "上位机看到的最大误差",
    "host_dropped":     "上位机丢帧数",
}

UNITS = {
    "solved":          "",
    "err_mean_cm":     " cm",
    "err_rmse_cm":     " cm",
    "err_max_cm":      " cm",
    "err_mean_3d_cm":  " cm",
    "err_win_mean_cm": " cm",
    "degraded_pct":    " %",
    "err_host_mean_cm": " cm",
    "err_host_rmse_cm": " cm",
    "err_host_max_cm":  " cm",
    "host_dropped":     "",
}


# --------------------------------------------------------------------------- #
#  采集
# --------------------------------------------------------------------------- #
def _primary(rep):
    """挑一个"主"标签的报告：一个场景里可能有多个标签，取解算次数最多的。"""
    best = None
    for key, val in (rep or {}).items():
        if key in ("scenario", "anchors", "decomp", "motion"):
            continue
        if not isinstance(val, dict) or "solves" not in val:
            continue
        if best is None or val["solves"] > best["solves"]:
            best = val
    return best or {}


def metrics_of(rep):
    """把一份场景报告压成一行可比对的标量指标。"""
    p = _primary(rep)
    out = {}
    for key, _higher_better in METRICS:
        val = p.get(key)
        if isinstance(val, bool):
            val = int(val)
        if isinstance(val, (int, float)):
            out[key] = round(float(val), 4)
    return out


def collect(names=None, duration_ms=None):
    """跑一遍场景，返回 {场景名: 指标}。"""
    if names is None:
        names = list(scenarios.SCENARIOS.keys())
    out = {}
    for name in names:
        fn = scenarios.SCENARIOS[name]
        if duration_ms is not None:
            _sim, rep = fn(duration_ms=duration_ms)
        else:
            _sim, rep = fn()
        out[name] = metrics_of(rep)
    return out


# --------------------------------------------------------------------------- #
#  存 / 取
# --------------------------------------------------------------------------- #
def git_head():
    """当前固件的 git commit —— 用来给基线打标签。取不到就留空。"""
    try:
        out = subprocess.check_output(
            ["git", "-C", _ROOT, "rev-parse", "--short", "HEAD"],
            stderr=subprocess.DEVNULL, timeout=5)
        return out.decode("ascii", "replace").strip()
    except Exception:
        return ""


def save(path, data, duration_ms=None, extra=None):
    meta = {
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "duration_ms": duration_ms,
        "git": git_head(),
        "python": "%d.%d.%d" % sys.version_info[:3],
        "scenarios": len(data),
    }
    if extra:
        meta.update(extra)
    payload = {"meta": meta, "scenarios": data}
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2, ensure_ascii=False, sort_keys=True)
    os.replace(tmp, path)
    return meta


def load(path):
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


# --------------------------------------------------------------------------- #
#  对比
# --------------------------------------------------------------------------- #
def compare(base, cur, tol_pct=5.0):
    """对比两份指标，返回一行行的结论。

    base / cur 都是 {场景名: {指标: 值}}。
    返回的每一行是 dict：scenario / metric / base / cur / delta / status。
    """
    rows = []
    for name in sorted(set(base) | set(cur)):
        b = base.get(name)
        c = cur.get(name)
        if b is None:
            rows.append({"scenario": name, "metric": "-", "base": None,
                         "cur": None, "delta": None, "status": "NEW"})
            continue
        if c is None:
            rows.append({"scenario": name, "metric": "-", "base": None,
                         "cur": None, "delta": None, "status": "MISSING"})
            continue
        for key, higher_better in METRICS:
            bv = b.get(key)
            cv = c.get(key)
            if bv is None and cv is None:
                continue
            if bv is None or cv is None:
                rows.append({"scenario": name, "metric": key, "base": bv,
                             "cur": cv, "delta": None, "status": "CHANGED"})
                continue
            if bv == 0:
                delta = 0.0 if cv == 0 else 100.0
            else:
                delta = (cv - bv) / abs(bv) * 100.0
            if abs(delta) <= tol_pct:
                status = "SAME"
            elif (delta > 0) == higher_better:
                status = "BETTER"
            else:
                status = "WORSE"
            rows.append({"scenario": name, "metric": key, "base": bv,
                         "cur": cv, "delta": delta, "status": status})
    return rows


def regressions(rows):
    """把"变差"和"消失"的行挑出来。"""
    return [r for r in rows if r["status"] in ("WORSE", "MISSING")]


def format_rows(rows, only_interesting=False):
    """把对比结果排成一张表。"""
    out = []
    width = max([len(r["scenario"]) for r in rows] + [9])
    head = ("%-*s  %-16s %10s %10s %9s  %s"
            % (width, "scenario", "metric", "baseline", "current", "delta", ""))
    out.append(head)
    out.append("-" * len(head))
    last = None
    for r in rows:
        if only_interesting and r["status"] in ("SAME",):
            continue
        if r["metric"] == "-":
            out.append("%-*s  %-16s %10s %10s %9s  %s"
                       % (width, r["scenario"], "(场景)", "-", "-", "-",
                          r["status"]))
            continue
        if last is not None and r["scenario"] != last:
            out.append("")
        last = r["scenario"]
        if r["delta"] is None:
            delta = "-"
        else:
            delta = "%+.1f%%" % r["delta"]
        base = ("%.1f" % r["base"]) if r["base"] is not None else "-"
        cur = ("%.1f" % r["cur"]) if r["cur"] is not None else "-"
        out.append("%-*s  %-16s %10s %10s %9s  %s"
                   % (width, r["scenario"], r["metric"], base, cur, delta,
                      r["status"]))
    return "\n".join(out)


def summary(rows):
    """统计变好 / 没变 / 变差 / 新增 / 消失。"""
    counts = {"BETTER": 0, "SAME": 0, "WORSE": 0,
              "NEW": 0, "MISSING": 0, "CHANGED": 0}
    for r in rows:
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    return counts

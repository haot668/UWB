"""部署场景库：UWB TDOA 下行定位系统。

每个场景函数做三件事：

  1. 用 :func:`_build` 按场景参数搭出一套网络（基站 / 标签 / 链路）；
  2. 启动并跑一遍离散事件仿真（:class:`engine.Sim`）；
  3. 返回 ``(sim, report)``——report 里是判断这套系统好坏的那些数：

     * 每个基站有没有成功加入 TDMA 栅格？（``on_grid``）
     * 标签手里攒够几个**槽位有效**的基站？（``slot_published``）
     * 每个基站的 TDOA 误差多大？（计算值 vs 几何真值）
     * 最终定位误差多大？（``err_mean_cm`` / ``err_max_cm``）

几何前提（非常重要）
------------------
实际部署把基站吊在**不同高度**，且至少 5 个。这一点直接决定算法表现：

  * R7-M 之前，``shared/downlink/tdoa_solver.c`` 里写死了
    ``if (n < 5) use_2d = 1``，参与解算的基站少于 5 个就**强制降级成 2-D**
    （z 直接钉在基站形心上）——哪怕基站的高度明明各不相同，z 是可以观测的；
  * 所有基站共面时，z 方向本来就不可观测，解出来必然是错的。

R7-M 之后：**默认走 3-D**，只有几何本身不允许时才退到 2-D：

  * 共面（高度差 < 10 cm）→ z 被**约束**在基站平面上（是约束，不是失败）；
  * 参与解算的不同位置基站少于 4 个 → 2-D 是几何上唯一的选择；
  * 法方程病态 → 3-D 被**拒绝**，回退到 2-D（这一档要在现场能看出来）。

``flat4`` 场景保留"4 个共面基站"这套老布局，用来验证共面判据；
``four_mixed`` 是同样 4 个基站但高度各不相同 —— 旧规则下它只能出 2-D，
新规则下它出 3-D，这正是 R7-M 要买的东西。
"""

import math

import decompose
from engine import DTU_PER_CM, Sim, dist_cm

# 房间尺寸：4 m x 3 m（单位 cm）。坐标系：x 向右、y 向里、z 向上
ROOM = (400.0, 300.0)

# 标签移动速度的**上限**：2.6 m/s（= 260 cm/s）。
#
# 这是现实约束，不是随便取的数：人冲刺 / 骑车上行的极限大概就在
# 2.5 m/s 上下，超过这个速度的"标签跑得比人快"不是粮库/仓库里的
# 典型工况。所有场景的速度都必须 <= 这个值（_moving_sim() 会做硬校验，
# selftest 也会逐个场景核对），否则仿真出来的误差结论会比现实更悲观，
# 优化方向也会被带偏。
#
# 移动场景一共三档，**走位方向刻意完全一致**（250:60 这个方向），
# 所以三档之间的误差差异**只来自速度本身**，横向对比才有意义：
#
#   moving_tag   —— 1.06 m/s（100:35），正常步速
#   moving_fast2 —— 2.00 m/s，奔跑；**最常用的"快速移动"档**
#   moving_fast  —— 2.57 m/s（250:60），冲刺极限；最严苛的一档
MAX_TAG_SPEED_CM_S = 260.0

# 基站表：rank、实际物理位置(cm)、TDMA 槽位号
# rank 号沿用现场固件的短 ID，UI 和报告里都用它标识基站
LAYOUT_5 = [
    (209, (0.0, 0.0, 200.0), 0),
    (488, (400.0, 0.0, 220.0), 1),
    (512, (400.0, 300.0, 180.0), 2),
    (633, (0.0, 300.0, 240.0), 3),
    (321, (200.0, 150.0, 260.0), 4),
]

LAYOUT_8 = [
    (209, (0.0, 0.0, 200.0), 0),
    (488, (400.0, 0.0, 220.0), 1),
    (512, (400.0, 300.0, 180.0), 2),
    (633, (0.0, 300.0, 240.0), 3),
    (321, (200.0, 0.0, 250.0), 4),
    (654, (400.0, 150.0, 210.0), 5),
    (777, (200.0, 300.0, 190.0), 6),
    (901, (0.0, 150.0, 230.0), 7),
]

# 历史上的"4 个共面基站"布局 —— 用来逼出求解器的 2-D 退化分支
LAYOUT_4_FLAT = [
    (209, (0.0, 0.0, 200.0), 0),
    (488, (400.0, 0.0, 200.0), 1),
    (512, (400.0, 300.0, 200.0), 2),
    (633, (0.0, 300.0, 200.0), 3),
]

# R7-M：同样 4 个基站，但高度各不相同 —— 旧规则下只能出 2-D，
# 新规则下应当走 3-D。这是本次改造要买的那一档。
LAYOUT_4_MIXED = [
    (209, (0.0, 0.0, 200.0), 0),
    (488, (400.0, 0.0, 220.0), 1),
    (512, (400.0, 300.0, 180.0), 2),
    (633, (0.0, 300.0, 240.0), 3),
]

# 标签真值位置（cm）。不在基站平面上，所以 z 方向有真实的可观测性
TAG_POS = (130.0, 80.0, 60.0)


# 搭一套网络：
#   layout      = [(rank, 物理位置cm, 槽位), ...]
#   cfg_override= 各基站在**配置帧里播报**的坐标（可与物理位置故意不一致）
#   ppm         = 各基站的晶振偏差；tag_ppm = 标签的晶振偏差
#   tx_delay    = TX 流水线延迟真值（固件只能测到它的平均值）
#   tx_jitter   = TX 流水线延迟的漂移步长
#   prop_sigma  = 传播时延的高斯噪声 1σ
def _build(layout, tag_pos=TAG_POS, cfg_override=None, ppm=None,
           tx_delay=200.0, tx_jitter=2.0, prop_sigma=0.0, boot_ms=0.0,
           tag_ppm=0.0, name="sim", seed=20240501, occlusion=None):
    sim = Sim(name=name, seed=seed)
    sim.slot_owners = [a[0] for a in layout] + [0] * (8 - len(layout))
    sim.zone_ref_rank = layout[0][0]

    for idx, (rank, phys, slot) in enumerate(layout):
        cfg = phys if cfg_override is None else cfg_override[rank]
        sim.add_anchor(rank, phys, cfg_cm=cfg, slot=slot,
                       is_ref=(idx == 0),
                       ppm=0.0 if ppm is None else ppm[rank],
                       tx_delay_dtu=tx_delay, tx_delay_jitter=tx_jitter,
                       boot_ms=boot_ms)
    sim.add_tag("tag0", tag_pos, ppm=tag_ppm, boot_ms=boot_ms)
    sim.prop_sigma_cm = prop_sigma
    # occlusion: NLOS 附加时延（cm）。key 形如 (rankA, rankB) 或 ("T:tag0", rank)
    if occlusion:
        for key, extra in occlusion.items():
            sim.occlusion_cm[key] = float(extra)
    return sim


# 把仿真状态整理成一份可读的报告（命令行和 Web UI 共用这一份）
def _report(sim):
    rep = {"scenario": sim.name}
    rep["anchors"] = []
    for rank, a in sorted(sim.anchors.items()):
        rep["anchors"].append({
            "rank": rank,
            "role": "REF" if a.is_ref else "MEM",
            "slot": a.my_slot_idx,
            "tx": a.tx_count,
            "rx": a.rx_count,
            "on_grid": (a.grid_base != 0) or (a.ref.have_ref if not a.is_ref else False),
            "tx_delay_dtu": round(a.tx_delay_dtu, 1),
            "tx_delay_valid": a.tx_delay_valid,
            "twr_corr": getattr(a, "twr_corr_valid", None),
            "slot_published": a.my_slot_idx if a.is_ref else
                              (a.my_slot_idx if a.twr_corr_valid and not a.twr_corr_stale else 255),
        })
    if sim.tag_motion:
        rep["motion"] = {}
        for tname, m in sim.tag_motion.items():
            v = m["v"]
            rep["motion"][tname] = {
                "v_cm_s": [round(x, 1) for x in v],
                "speed_cm_s": round(math.sqrt(sum(x * x for x in v)), 1),
                "window_age_ms": round(sim.tdoa_window_age_ms(), 1),
            }
    for name, recs in sim.solutions.items():
        ok = [r for r in recs if r.get("pos") is not None]
        errs = [r["err_cm"] for r in ok]
        werrs = [r["err_win_cm"] for r in ok if "err_win_cm" in r]
        # 3-D 解与 2-D 降级解要分开看：降级解的 z 被钉在基站形心上，
        # 误差动辄 160 cm，会把整体均值拉得很难看。
        ok3d = [r for r in ok if not (r.get("info") or {}).get("used_2d")]
        errs3d = [r["err_cm"] for r in ok3d]
        n2d = len(ok) - len(ok3d)
        # R7-M: the RMSE of the 3-D error and how the solves were made.
        rmse = (math.sqrt(sum(e * e for e in errs) / len(errs))
                if errs else None)
        modes = {}
        for r in ok:
            m = (r.get("info") or {}).get("mode", 0)
            modes[m] = modes.get(m, 0) + 1
        last = recs[-1] if recs else None
        # P0-1: the HOST's errors — what the operator actually sees.  The
        # host smooths the position stream, and that filter has a lag of
        # (1-α)/α frames; without these numbers the report would only ever
        # talk about the SOLVER's accuracy.
        herrs = [r["host_err_cm"] for r in ok if "host_err_cm" in r]
        hrmse = (math.sqrt(sum(e * e for e in herrs) / len(herrs))
                 if herrs else None)
        # P0-1: the HOST's own lag — how far the smoothed position trails
        # the stream the tag reported (NOT the truth: that would mix in
        # the solver's lag).  Negative = the host is behind.
        hlag = None
        _mot = sim.tag_motion.get(name)
        if _mot is not None:
            _v = _mot["v"]
            _sp = math.sqrt(_v[0] ** 2 + _v[1] ** 2)
            if _sp > 1e-6:
                _ux = _v[0] / _sp
                _uy = _v[1] / _sp
                _rows = [r for r in ok if "host_x_cm" in r]
                # the filter needs a few frames to reach its steady state
                _rows = _rows[len(_rows) // 2:]
                if _rows:
                    _lags = [((r["host_x_cm"] - r["pos"]["x_cm"]) * _ux +
                              (r["host_y_cm"] - r["pos"]["y_cm"]) * _uy)
                             / _sp * 1000.0 for r in _rows]
                    hlag = round(sum(_lags) / len(_lags), 1)
        rep[name] = {
            "solves": len(recs),
            "solved": len(ok),
            "err_mean_cm": round(sum(errs) / len(errs), 1) if errs else None,
            "err_max_cm": round(max(errs), 1) if errs else None,
            "err_rmse_cm": round(rmse, 1) if rmse is not None else None,
            "err_host_mean_cm": (round(sum(herrs) / len(herrs), 1)
                                 if herrs else None),
            "err_host_max_cm": round(max(herrs), 1) if herrs else None,
            "err_host_rmse_cm": round(hrmse, 1) if hrmse is not None else None,
            "host_lag_ms": hlag,
            "host_dropped": len([r for r in recs
                                 if not r.get("host_accepted", True)]),
            "modes": modes,
            "err_win_mean_cm": (round(sum(werrs) / len(werrs), 1)
                                if werrs else None),
            "err_mean_3d_cm": (round(sum(errs3d) / len(errs3d), 1)
                               if errs3d else None),
            "degraded_2d": n2d,
            "degraded_pct": (round(100.0 * n2d / len(ok), 1) if ok else None),
            "last_pos": (None if last is None or last.get("pos") is None else
                         (round(last["pos"]["x_cm"], 1),
                          round(last["pos"]["y_cm"], 1),
                          round(last["pos"]["z_cm"], 1))),
            "last_info": None if last is None else last["info"].get("reason"),
            "n_valid": None if last is None else last["info"].get("n_valid"),
            "z_valid": None if last is None else last["info"].get("z_valid"),
            "tdoa": (None if last is None else
                     [(d["rank"], round(d["err_cm"], 1), d["n"])
                      for d in last.get("tdoa", [])]),
        }
    try:
        rep["decomp"] = decompose.analyze(sim)
    except Exception as exc:                      # pragma: no cover
        rep["decomp"] = {"error": str(exc)}
    return rep


# 搭网络 -> 启动 -> 跑 -> 出报告，所有普通场景的统一入口
def _run(layout, name, duration_ms=6000, **kw):
    sim = _build(layout, name=name, **kw)
    sim.start()
    sim.run(duration_ms)
    return sim, _report(sim)


# ---------------------------------------------------------------- nominal -- #
def sc_nominal(duration_ms=6000):
    """5 个基站，高度各不相同 —— 这是**目标部署场景**，走完整 3-D 解算。

    基站高度 z = 200/220/180/240/260 cm，标签在 z = 60 cm，
    因此 z 方向有真实可观测性，5 基站也满足求解器的 3-D 门限。
    这个场景是所有其它场景的基准线。"""
    return _run(LAYOUT_5, "nominal", duration_ms)


def sc_nominal8(duration_ms=6000):
    """8 个基站，高度各不相同 —— 冗余组网场景。

    多出来的 3 个基站给解算器提供更多约束，
    用来观察"锚更多是否一定更好"（多余锚点会引入自己的 TDOA 误差）。"""
    return _run(LAYOUT_8, "nominal8", duration_ms)


def sc_flat4(duration_ms=6000):
    """4 个**共面**基站 —— z 方向本来就观测不到，高度只能是约束。

    R7-M 之后不再是"n < 5 就强制 2-D"，而是"共面 → z 被约束在基站平面上"。
    两种说法的结论一样（z 不是测出来的），但只有后者说得清**为什么**。

    报告会显示 z 被钉在基站形心上，误差相应变大。"""
    return _run(LAYOUT_4_FLAT, "flat4", duration_ms)


def sc_four_mixed(duration_ms=6000):
    """4 个基站，**高度各不相同** —— R7-M 的主场景。

    旧规则（n < 5 → 2-D）下这个网络只能解出平面坐标，z 被钉在基站平面上
    （约 210 cm），而标签真值在 60 cm —— 光高度就差 150 cm。
    新规则下它是 3-D 解：4 个基站给 3 个独立 TDOA，正好定解。

    和 flat4 对照着看，两个场景的差别只有"高度有没有差异"。"""
    return _run(LAYOUT_4_MIXED, "four_mixed", duration_ms)


# ------------------------------------------------------------ impairments -- #
# 损伤类场景：时钟漂移 / 传播噪声 / TX 流水线延迟抖动
def sc_drift(duration_ms=8000):
    """各设备晶振 ppm 偏差不同 —— 时钟漂移场景。

    真实晶振不可能完全一致：这里给每个基站不同的 ppm（25 / -18 / 12 / -7），
    标签给 35 ppm。
    考验点：锚间时钟同步算法能不能把各自的速率误差吃掉。"""
    ppm = {209: 0.0, 488: 25.0, 512: -18.0, 633: 12.0, 321: -7.0}
    return _run(LAYOUT_5, "drift", duration_ms, ppm=ppm, tag_ppm=35.0)


def sc_noisy(duration_ms=8000):
    """传播路径叠加 20 cm 高斯噪声 —— 多径 / 绕射场景。

    每条链路独立加 1σ = 20 cm 的随机时延。
    这是真实室内环境最不可控的一项，也是"为什么需要定位质量分"的原因。"""
    return _run(LAYOUT_5, "noisy", duration_ms, prop_sigma=20.0)


def sc_txjitter(duration_ms=8000):
    """TX 流水线延迟剧烈漂移 -> 标定跟不上 -> TDOA 出错。

    固件只能看到 TX 流水线延迟的**平均值**（tx_delay_note），
    所以一旦延迟本身在漂，标定残差就直接进到 TDOA 里。

    单位说明：``tx_jitter`` 是**步长**不是 sigma，
    发生器是 ``((u % 11) - 5) * step``，实际摆动范围是 [-5*step, +5*step] DTU：

        step = 2   -> +-10 DTU   (~0.5 cm)   真实水平
        step = 12  -> +-60 DTU   (~3 cm)     苛刻但还能扛
        step = 120 -> +-600 DTU  (~28 cm)    病态（就是本场景）
    """
    return _run(LAYOUT_5, "txjitter", duration_ms, tx_jitter=120.0)


def sc_txjitter_mid(duration_ms=8000):
    """TX 流水线延迟中等漂移：±60 DTU（约 3 cm）—— 真实但苛刻的水平。"""
    return _run(LAYOUT_5, "txjitter_mid", duration_ms, tx_jitter=12.0)


# ------------------------------------------------------------ link losses -- #
# 链路失效类场景：掉线、单向、组网失败、TWR 校正缺失
def sc_one_down(duration_ms=8000):
    """一个基站掉线 —— 标签仍应能定位。

    掉的是 R=512（槽位 2）。剩下 4 个基站，高度仍然各不相同：
    R7-M 之前这里会走 2-D 分支（z 被钉在平面上），现在走 3-D。
    所以这个场景专门看"少一个基站时还剩多少精度"。"""
    sim = _build(LAYOUT_5, name="one_down")
    sim.set_tag_link("tag0", 512, False)
    sim.start()
    sim.run(duration_ms)
    return sim, _report(sim)


def sc_two_down(duration_ms=8000):
    """两个基站掉线（R=512、R=633）—— 只剩 3 个，降级但仍可解算。

    这时连 2-D 分支都够呛（n < 4 直接无解），
    用来确认固件的"解不出来要老实报 NET_NOT_READY"而不是硬编一个点。"""
    sim = _build(LAYOUT_5, name="two_down")
    sim.set_tag_link("tag0", 512, False)
    sim.set_tag_link("tag0", 633, False)
    sim.start()
    sim.run(duration_ms)
    return sim, _report(sim)


def sc_net_not_ready(duration_ms=8000):
    """只剩两个基站 —— 标签根本无法定位（上报 NET_NOT_READY）。

    这是**下限边界测试**：系统必须明确失败，而不是输出一个假坐标。"""
    sim = _build(LAYOUT_5, name="net_not_ready")
    sim.set_tag_link("tag0", 512, False)
    sim.set_tag_link("tag0", 633, False)
    sim.set_tag_link("tag0", 321, False)
    sim.start()
    sim.run(duration_ms)
    return sim, _report(sim)


def sc_unidirectional(duration_ms=8000):
    """单向链路：R=488 听不到参考站 R=209 -> 永远拿不到栅格原点。

    表现为 R=488 的 tx 在涨（它在自己发），但 rx 不涨、也拿不到 slot。
    考验点：单向链路下会不会拖垮整张网。"""
    sim = _build(LAYOUT_5, name="unidirectional")
    sim.set_link(488, 209, False)
    sim.start()
    sim.run(duration_ms)
    return sim, _report(sim)


def sc_no_twr_corr(duration_ms=8000):
    """参考基站停止广播 DS-TWR 校正 —— 槽位补偿失效。

    成员基站在收不到校正时只能发布 slot=255（无效），
    标签于是退回**未经槽位补偿**的原始 TDOA 通路。
    误差会明显放大，可用来量化"槽位补偿到底值多少精度"。"""
    sim = _build(LAYOUT_5, name="no_twr_corr")
    sim.enable_twr_corr = False
    sim.start()
    sim.run(duration_ms)
    return sim, _report(sim)


def sc_wrong_coords(duration_ms=8000):
    """配置坐标与实际摆放位置不符 —— 求解器被喂了错误坐标。

    这就是现场"标签永远报基站形心"那个症状的成因：
    解算器拿到的坐标本身就是错的，跟算法无关。
    注意 anchor 的物理位置不变（射频是对的），只是 cfg_cm 写错了。"""
    wrong = {209: (200.0, 150.0, 200.0), 488: (200.0, 150.0, 200.0),
             512: (200.0, 150.0, 200.0), 633: (200.0, 150.0, 200.0),
             321: (200.0, 150.0, 200.0)}
    return _run(LAYOUT_5, "wrong_coords", duration_ms, cfg_override=wrong)


def sc_tag_out_of_reach(duration_ms=8000):
    """标签只能听到两个基站 —— 覆盖不足。"""
    sim = _build(LAYOUT_5, name="tag_out_of_reach")
    sim.set_tag_link("tag0", 633, False)
    sim.set_tag_link("tag0", 321, False)
    sim.start()
    sim.run(duration_ms)
    return sim, _report(sim)


# ------------------------------------------------------------- NLOS 遮挡 -- #
def sc_nlos_bias(duration_ms=8000):
    """NLOS（非视距）：多径是**有偏**的，不是零均值的。

    现实里被墙/隔断挡住的链路，信号只能绕行，多出来的是一段**固定**的路程。
    本场景假设房间中间有一道隔断，标签与两个基站之间只能绕行：

      * tag0 -> R=321（正上方）绕行 +45 cm
      * tag0 -> R=633（左后角）绕行 +30 cm

    与 `noisy` 场景的对比很关键：
      * 高斯噪声是**随机**的，正负抵消，只抬高方差；
      * NLOS 是**同向叠加**的固定时延，会把解算位置系统性地推离被遮挡的基站。

    所以真实 NLOS 比同量级的随机噪声更伤 —— 它造成的是无法靠多次平均消除的偏差。
    """
    occ = {("T:tag0", 321): 45.0, ("T:tag0", 633): 30.0}
    return _run(LAYOUT_5, "nlos_bias", duration_ms, occlusion=occ)


# ------------------------------------------------------------- 移动的标签 -- #
def _moving_sim(name, v_cm_s, duration_ms):
    """搭一个标签在走动的场景。

    标签沿直线走，撞到房间边界反弹（x: 40..360 cm, y: 40..260 cm）。
    报告里的两个误差含义不同：
      * err_mean_cm      —— 相对"此刻"真值，用户在 App 上看到的就是它；
      * err_win_mean_cm  —— 相对 TDOA 窗口中点的真值，即扣掉滞后后的几何误差。
    """
    speed = math.sqrt(sum(x * x for x in v_cm_s))
    if speed > MAX_TAG_SPEED_CM_S + 1e-6:
        raise ValueError(
            "场景 %s 的标签速度 %.1f cm/s 超过上限 %.1f cm/s（%.2f m/s）"
            % (name, speed, MAX_TAG_SPEED_CM_S, MAX_TAG_SPEED_CM_S / 100.0))
    sim = _build(LAYOUT_5, name=name)
    sim.set_tag_motion("tag0", v_cm_s=v_cm_s,
                       bounds=((40.0, 360.0), (40.0, 260.0), None))
    sim.start()
    sim.run(duration_ms)
    return sim, _report(sim)


def _speed_along(heading, speed_cm_s):
    """按「走位方向 + 速度大小」构造速度向量。

    同一方向的几档速度（1 m/s / 2 m/s / 2.57 m/s）用同一个 heading，
    误差差异就**只来自速度本身**，而不是走位方向变了 —— 横向对比才有意义。
    返回的长度**精确**等于 speed_cm_s。
    """
    n = math.hypot(heading[0], heading[1])
    return (speed_cm_s * heading[0] / n, speed_cm_s * heading[1] / n, 0.0)


def sc_moving_tag(duration_ms=8000):
    """标签在走动 —— 1.0 m/s（正常步速）。

    固件的 TDOA 窗口是 8 个样本 x 50 ms（约 350 ms 跨度）的滑动平均，
    也就是说解出来的坐标对应的是**约 175 ms 之前**的位置。
    光这一项滞后，100 cm/s 就是约 17 cm。

    而且窗口里每个样本采到的位置还不一样，等效于给 TDOA 加了一个
    随时间漂移的扰动 —— 走得越快，误差越大，且窗口的野值门限
    （3 sigma）会开始误杀样本。
    """
    return _moving_sim("moving_tag", (100.0, 35.0, 0.0), duration_ms)


def sc_moving_fast2(duration_ms=8000):
    """标签奔跑 —— **2.00 m/s**（精确 2 m/s）。

    这是"标签快速移动"**最常用的一档**：粮库里快步巡检 / 骑车的标签
    就在这个量级。

    走位方向与 `moving_fast`（2.57 m/s）**完全一致**（250:60 这个方向），
    所以两档之间的误差差异**只来自速度本身**，不是走位方向变了。

    现实含义：这套系统对**移动目标**天生弱势，上位机必须自己外推，
    不能直接用标签上报的坐标。
    """
    return _moving_sim("moving_fast2",
                       _speed_along((250.0, 60.0), 200.0), duration_ms)


def sc_moving_fast(duration_ms=8000):
    """标签冲刺 —— **2.57 m/s**（250:60，`MAX_TAG_SPEED_CM_S` 上限附近）。

    最严苛的一档，专门用来暴露"解算跟不上运动"的问题。
    与 `moving_fast2` 对照：速度 ×1.29，滞后误差也应大致 ×1.29；
    与 `moving_tag` 对照：速度 ×2.4。

    现实含义：这套系统对**移动目标**天生弱势，上位机必须自己外推，
    不能直接用标签上报的坐标。"""
    return _moving_sim("moving_fast", (250.0, 60.0, 0.0), duration_ms)

def sc_host_lag(duration_ms=4000):
    """上位机这一层的滞后（匀速直线，**不反弹**）—— P0-1。

    其它移动场景里标签是**撞墙反弹**的，走位方向会变，所以"上位机比
    标签慢了多久"在那几个场景里量不出来（方向一变，投影就互相抵消）。

    这个场景让标签沿一条直线走到底（x: 60 → 360 cm），专门量**上位机
    平滑层自己**的滞后：上位机的输出相对标签**上报的**坐标落后多少。

    为什么不跟真值比：相对真值的滞后里混着解算器自己的滞后（TDOA 窗口
    的 175 ms + 补偿的残差），那是另一件事，混在一起就说不清是谁的锅。

    判据：上位机的滞后必须 < 1 帧（50 ms）。α = 0.3 的纯指数平滑是
    (1−α)/α = 2.33 帧（117 ms）—— 正好把固件在 P0-M1 里补回来的滞后
    又吃掉，所以这一条不修，P0-M1 的收益在上位机上是看不到的。
    """
    sim = _build(LAYOUT_5, tag_pos=(60.0, 150.0, 60.0), name="host_lag")
    sim.set_tag_motion("tag0", v_cm_s=(100.0, 0.0, 0.0), bounds=None)
    sim.start()
    sim.run(duration_ms)
    return sim, _report(sim)


SCENARIOS = {
    "nominal": sc_nominal,
    "nominal8": sc_nominal8,
    "flat4": sc_flat4,
    "four_mixed": sc_four_mixed,
    "drift": sc_drift,
    "noisy": sc_noisy,
    "txjitter": sc_txjitter,
    "txjitter_mid": sc_txjitter_mid,
    "one_down": sc_one_down,
    "two_down": sc_two_down,
    "net_not_ready": sc_net_not_ready,
    "unidirectional": sc_unidirectional,
    "no_twr_corr": sc_no_twr_corr,
    "wrong_coords": sc_wrong_coords,
    "tag_out_of_reach": sc_tag_out_of_reach,
    "nlos_bias": sc_nlos_bias,
    "moving_tag": sc_moving_tag,
    "moving_fast2": sc_moving_fast2,
    "moving_fast": sc_moving_fast,
    "host_lag": sc_host_lag,
}
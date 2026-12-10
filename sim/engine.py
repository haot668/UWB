"""Discrete-event simulator for the UWB TDOA downlink system.

The engine reproduces the *radio* side that the firmware cannot see:

  * per-device timebases (independent ppm error, independent power-on epoch),
  * the TDMA grid the anchors lock to (reference anchor + member slots),
  * the real TX pipeline delay of every anchor (the firmware only ever sees
    the *average* of it, through tx_delay_note()),
  * propagation delay, link loss, per-link occlusion and noise,
  * the round trip of every frame (pack -> wire -> unpack).

Everything above the radio is the *firmware model* that already exists in
sysmodel.py / tagmodel.py / clkmodel.py / solver.py: those modules are used
unmodified, so the simulator answers "what would the real firmware compute
on this radio?" and not "what would a different algorithm compute?".

Mirrors (firmware side):
  shared/fusion_anchor/fusion_anchor.c   grid, slots, tx_err, DS-TWR
  shared/shared_data/clock_sync.c        neighbour clock model
  shared/fusion_tag/fusion_tag.c         TDOA pairing, rate, solving
"""

import heapq
import math
import random

from proto import (Beacon, CM_PER_DTU_F, DL_TIMESYNC_LEN, DL_ZONE_ID_NONE,
                   FUNC_TWR_CORR, DL_ZONE_ROLE_REF,
                   DTU_PER_CM_MILLI, UUS_TO_DWT_TIME, DL_TS_FLAG_TX_ERR_VALID)
from sysmodel import (DeviceClock, DL_REF_STALE_MS, GRID_PERIOD_DTU, MASK40,
                       SLOT_DTU, SimAnchor, TX_PROGRAM_LEAD_DTU, TdoaWindow,
                       dx_time_programmed, dx_time_trunc_err)
from tagmodel import SimTag
import host_smoothing

DTU_PER_US = float(UUS_TO_DWT_TIME)
DTU_PER_MS = 1000.0 * DTU_PER_US
DTU_PER_CM = DTU_PER_CM_MILLI / 1000.0          # 2.132 DTU / cm


def dist_cm(a, b):
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 +
                     (a[2] - b[2]) ** 2)


class Sim(object):
    """One simulated deployment: anchors + tags + a radio channel."""

    def __init__(self, name="sim", seed=20240501, verbose=False):
        self.name = name
        self.verbose = verbose
        self.rng = random.Random(seed)

        self.now = 0.0            # true time, DTU (float)
        self._seq = 0
        self._ev = []

        self.anchors = {}         # rank -> SimAnchor
        self.anchor_by_rank = self.anchors
        self.tags = {}            # name -> SimTag

        # radio channel
        self.link_ok = {}         # (rankA, rankB) -> bool
        self.tag_link_ok = {}     # (tag_name, rank) -> bool
        self.prop_sigma_cm = 0.0  # per link gaussian noise (1 sigma)
        self.occlusion_cm = {}    # (rankA, rankB) -> extra delay in cm
        self.tag_motion = {}      # tag name -> motion spec (see set_tag_motion)

        # configuration
        self.tick_us = 200        # anchor scheduling tick
        self.solve_ms = 50        # tag solve period
        self.net_start_ms = 300   # "组网" command from the gateway
        self.zone_id = 1
        self.zone_ref_rank = None
        self.slot_owners = [0] * 8

        # statistics
        self.tx_count = 0
        self.rx_count = 0
        self.solutions = {}       # tag name -> list of records
        self.anchor_tx = {}       # rank -> count
        self.enable_twr_corr = True # reference broadcasts DS-TWR corrections
        self.events = []
        self.last_departure = {}
        self.dep_hist = {}   # rank -> (cycle, local DTU, true DTU)
        self.dep_by_true = {} # rank -> {departure_true -> frame record}
        self.ref_frame = {}   # (tag, cycle) -> record of the reference frame
        self.last_txerr = {}       # rank -> published tx_err
        self.decomp = []            # per-frame departure-error decomposition
        # P0-1: the HOST's position layer (uwb_host.py's smoothing).  The
        # operator sees the smoothed position, not the solver's -- so the
        # simulator has to model it, or every error number here is the
        # solver's and not the user's.
        self.host_smoothers = {}    # tag name -> HostSmoother
        self.host_feed_forward = True  # P0-1: the fix (see host_smoothing)
        self.host_vel_reuse_s = host_smoothing.VEL_REUSE_S
        self.host_zone = {}        # tag name -> the last zone it was seen in

    # ------------------------------------------------------------------ #
    # construction
    # ------------------------------------------------------------------ #
    def add_anchor(self, rank, phys_cm, cfg_cm=None, slot=0, is_ref=False,
                   ppm=0.0, tx_delay_dtu=0.0, tx_delay_jitter=0.0,
                   boot_ms=0.0, zone_id=None):
        clock = DeviceClock(boot_true=boot_ms * DTU_PER_MS, ppm=ppm)
        a = SimAnchor(rank, clock, phys_cm, cfg_cm=cfg_cm, slot_idx=slot,
                      is_ref=is_ref,
                      zone_id=self.zone_id if zone_id is None else zone_id,
                      slot_owners=list(self.slot_owners),
                      tx_delay_dtu=tx_delay_dtu,
                      tx_delay_jitter=tx_delay_jitter)
        a._sim = self
        a.armed_cycle = None
        a.tx_delay_bias = 0.0
        a.boot_ms = boot_ms
        self.anchors[rank] = a
        self.anchor_tx[rank] = 0
        return a

    def add_tag(self, name, phys_cm, ppm=0.0, boot_ms=0.0):
        clock = DeviceClock(boot_true=boot_ms * DTU_PER_MS, ppm=ppm)
        t = SimTag(clock)
        t.name = name
        t.phys_cm = tuple(phys_cm)
        self.tags[name] = t
        self.solutions[name] = []
        return t

    def set_link(self, rank_a, rank_b, ok=True):
        self.link_ok[(rank_a, rank_b)] = ok
        self.link_ok[(rank_b, rank_a)] = ok

    def set_tag_link(self, tag_name, rank, ok=True):
        self.tag_link_ok[(tag_name, rank)] = ok

    # ------------------------------------------------------------------ #
    # tag motion (the tag is never really standing still)
    # ------------------------------------------------------------------ #
    def set_tag_motion(self, tag_name, v_cm_s=(0.0, 0.0, 0.0),
                       bounds=None, start_cm=None):
        """让标签沿直线匀速运动（撞墙反弹）。

        参数
        ----
        v_cm_s   : 速度矢量 (vx, vy, vz)，单位 **cm/s**
        bounds   : 每轴的 (lo, hi) 边界，例如 ``((40, 360), (40, 260), None)``；
                    ``None`` 表示该轴不反弹。越界后按镜像反射（三角波），
                    这样标签可以一直在房间里走，不会飞出房间。
        start_cm : 运动起点，缺省用标签当前的位置

        为什么需要它
        ------------
        固件的 TDOA 窗口是 8 个样本 x 50 ms 的滑动平均（约 350 ms 跨度），
        所以解出来的坐标对应的是**约 175 ms 之前**的位置。
        标签一动，这份滞后就直接变成定位误差，而且每个样本采到的
        还不还同一个位置，等效于给 TDOA 加了一个随时间漂移的扰动。
        """
        tag = self.tags[tag_name]
        p0 = tuple(float(x) for x in (start_cm if start_cm is not None
                                      else tag.phys_cm))
        self.tag_motion[tag_name] = {
            "v": tuple(float(x) for x in v_cm_s),
            "p0": p0,
            "t0_ms": self.now_ms,
            "bounds": bounds,
        }
        tag.phys_cm = p0
        return tag

    def tag_pos_at(self, tag_name, t_ms):
        """标签在真实时刻 ``t_ms`` 的位置（cm）。"""
        m = self.tag_motion.get(tag_name)
        if m is None:
            return tuple(self.tags[tag_name].phys_cm)
        dt = (t_ms - m["t0_ms"]) / 1000.0
        p0, v, b = m["p0"], m["v"], m["bounds"]
        out = []
        for i in range(3):
            x = p0[i] + v[i] * dt
            if b is not None and b[i] is not None:
                lo, hi = float(b[i][0]), float(b[i][1])
                if hi > lo:
                    span = hi - lo
                    y = (x - lo) % (2.0 * span)
                    if y > span:
                        y = 2.0 * span - y
                    x = lo + y
            out.append(x)
        return tuple(out)

    def _sync_tags(self):
        """把运动中的标签位置更新到"当前时刻"（每次派发事件前调用）。"""
        for name in self.tag_motion:
            self.tags[name].phys_cm = self.tag_pos_at(name, self.now_ms)

    def tdoa_window_age_ms(self):
        """TDOA 窗口中点相对于"现在"的年龄（ms）。

        窗口 = N 个样本，每样本一个 TDMA 轮（50 ms），
        因此跨度 = (N-1) x 50 ms，中点在跨度的一半处。
        """
        cycle_ms = GRID_PERIOD_DTU / DTU_PER_MS
        return (TdoaWindow.N - 1) * cycle_ms / 2.0

    # ------------------------------------------------------------------ #
    # event queue
    # ------------------------------------------------------------------ #
    def _at(self, t, kind, payload):
        self._seq += 1
        heapq.heappush(self._ev, (t, self._seq, kind, payload))

    @property
    def now_ms(self):
        return self.now / DTU_PER_MS

    def start(self):
        """Arm the whole network (this is what '组网' does on the gateway)."""
        for rank, a in self.anchors.items():
            self._at(self.now + self.tick_us * DTU_PER_US, "tick", a)
        for name, t in self.tags.items():
            self._at(self.now + self.solve_ms * DTU_PER_MS, "solve", t)
        self._at(self.now + self.net_start_ms * DTU_PER_MS, "net", None)

    def run(self, duration_ms):
        end = self.now + duration_ms * DTU_PER_MS
        while self._ev:
            t, _s, kind, payload = heapq.heappop(self._ev)
            if t > end:
                self._ev.append((t, _s, kind, payload))
                heapq.heapify(self._ev)
                break
            self.now = t
            self._sync_tags()
            self._dispatch(kind, payload)
        self.now = end
        self._sync_tags()
        return self

    def _dispatch(self, kind, payload):
        if kind == "tick":
            self._on_tick(payload)
        elif kind == "tx":
            self._on_tx(*payload)
        elif kind == "rx":
            self._on_rx(*payload)
        elif kind == "twr_corr":
            self._on_twr_corr(payload)
        elif kind == "solve":
            self._on_solve(payload)
        elif kind == "net":
            self._on_net()

    # ------------------------------------------------------------------ #
    # anchor behaviour
    # ------------------------------------------------------------------ #
    def _on_net(self):
        """The gateway's '组网' command: every anchor joins the zone."""
        for rank, a in self.anchors.items():
            a.net_state = "RUNNING"
            if not a.is_ref and self.zone_ref_rank is not None:
                a.zone_ref_rank = self.zone_ref_rank
        self.events.append(("net_start", self.now_ms))

    def _on_tick(self, a):
        self._anchor_logic(a)
        self._at(self.now + self.tick_us * DTU_PER_US, "tick", a)

    def _anchor_logic(self, a):
        if a.net_state != "RUNNING":
            return
        now_local = a.local_now
        if a.is_ref and a.grid_base == 0:
            # bootstrap frame: OFFGRID, not precise.  Its *actual* antenna
            # instant becomes the grid origin (fusion_anchor.c).
            self._emit(a, 0, 0)
            return
        res = a.tdma_may_tx(now_local, self.now_ms)
        if res is None:
            return
        tgt, cyc = res
        if a.armed_cycle is not None and cyc <= a.armed_cycle:
            return
        if now_local + TX_PROGRAM_LEAD_DTU <= tgt:
            a.armed_cycle = cyc
            self._emit(a, tgt, cyc)

    def _emit(self, a, scheduled, cycle):
        """Build the frame and schedule the antenna departure."""
        now_local = a.local_now
        b = a.build_timesync(scheduled, cycle, now_local)
        frame = b.pack()
        # round-trip the frame through the wire format, exactly like the
        # receiver will see it
        frame = bytes(frame)
        Beacon.unpack(frame)

        delta_true = a.true_tx_delay() + a.tx_delay_bias
        if scheduled:
            prog = dx_time_programmed(int(scheduled))
            departure_local = int(round(prog + delta_true))
        else:
            departure_local = int(round(now_local + delta_true))
        departure_true = a.clock.to_true(departure_local)

        a.seq = (a.seq + 1) & 0xFF
        a.last_tx_target = scheduled
        self._at(departure_true, "tx",
                 (a, frame, departure_local, scheduled, cycle, delta_true))

    def _on_tx(self, a, frame, ts_raw, scheduled, cycle, delta_true):
        ts_raw = int(round(ts_raw))
        self.tx_count += 1
        self.anchor_tx[a.rank] = self.anchor_tx.get(a.rank, 0) + 1
        a.tx_count += 1
        self.last_departure[a.rank] = (cycle, ts_raw, self.clock_of(a).to_true(ts_raw))
        self.last_txerr[a.rank] = getattr(a, 'last_tx_err_published', None)
        _b = Beacon.unpack(frame)
        dep_true = self.clock_of(a).to_true(ts_raw)
        rec = {
            "cycle": cycle, "ts_local": ts_raw,
            "true": dep_true,
            "tx_err": (_b.tx_err if (_b.flags & DL_TS_FLAG_TX_ERR_VALID) else None),
            "scheduled": scheduled, "slot": _b.slot,
            "delta_true": delta_true, "delta_est": a.tx_delay_dtu,
            "prog": dx_time_programmed(int(scheduled)) if scheduled else 0,
            "prog_true": (self.clock_of(a).to_true(dx_time_programmed(int(scheduled)))
                          if scheduled else None),
        }
        self.dep_hist.setdefault(a.rank, []).append(rec)
        self.dep_by_true.setdefault(a.rank, {})[int(round(dep_true))] = rec

        if scheduled:
            prog = dx_time_programmed(int(scheduled))
            # the firmware measures its own TX pipeline delay here
            a.tx_delay_note(ts_raw - prog)

        if a.is_ref:
            a.note_ref_tx(cycle, ts_raw)
            if a.grid_base == 0:
                a.grid_base = ts_raw
            # the reference broadcasts its DS-TWR corrections once per cycle
            self._at(self.now + 1000.0 * DTU_PER_US, "twr_corr", a)

        self._propagate(a, frame, self.clock_of(a).to_true(ts_raw))

    def clock_of(self, a):
        return a.clock

    def _on_twr_corr(self, a):
        if not self.enable_twr_corr:
            return
        pkt = a.build_twr_corr(a.local_now)
        self._propagate(a, pkt, self.now)

    # ------------------------------------------------------------------ #
    # radio channel
    # ------------------------------------------------------------------ #
    def _propagate(self, sender, frame, departure_true):
        srank = sender.rank
        for rank, a in self.anchors.items():
            if rank == srank:
                continue
            if not self.link_ok.get((srank, rank), True):
                continue
            d = dist_cm(sender.phys_cm, a.phys_cm)
            arr = departure_true + self._prop_delay(d, (srank, rank))
            self._at(arr, "rx", (a, sender, frame, arr, departure_true))
        for name, t in self.tags.items():
            if not self.tag_link_ok.get((name, srank), True):
                continue
            d = dist_cm(sender.phys_cm, t.phys_cm)
            arr = departure_true + self._prop_delay(d, ("T:" + name, srank))
            self._at(arr, "rx", (t, sender, frame, arr, departure_true))

    def _prop_delay(self, d_cm, key):
        extra = self.occlusion_cm.get(key, 0.0)
        if self.prop_sigma_cm > 0.0:
            extra += self.rng.gauss(0.0, self.prop_sigma_cm)
        return (d_cm + extra) * DTU_PER_CM

    def _on_rx(self, rx, sender, frame, arrival_true, departure_true):
        self.rx_count += 1
        rx_local = int(round(rx.clock.to_local(arrival_true)))
        func = frame[9] if len(frame) > 9 else 0
        if func == FUNC_TWR_CORR:
            if isinstance(rx, SimAnchor):
                rx.handle_twr_corr(frame)
            return
        if isinstance(rx, SimAnchor):
            rx.handle_timesync(frame, rx_local, self.now_ms)
        else:
            rx.handle_timesync(frame, rx_local, self.now_ms, sender)
            self._record_decomp(rx, sender, frame, rx_local, arrival_true,
                                departure_true)

    def _record_decomp(self, rx, sender, frame, rx_local, arrival_true,
                       departure_true):
        """Log, per received frame, everything the Tag's TDOA is made of.

        The Tag builds its observable as (fusion_tag.c)

            toa_eq = rx_local - slot * slot_eff - tx_err
            TDOA(m,r) = toa_eq(m) - toa_eq(r)

        with rx_local the arrival stamp in the Tag's own timebase.  Written
        out in the *Tag* timebase and split against the true propagation
        difference, the TDOA error is exactly

            meas = A + B
              A = rate*(D_m - D_r) - slot_m*slot_eff_m + slot_r*slot_eff_r
              B = tx_err_r - tx_err_m

        where D is the true departure instant (global true time).  A is the
        grid/slot alignment error, B the published truncation difference.
        decompose.py splits A further into a phase part and a TX-delay part.
        """
        b = Beacon.unpack(frame)
        tr = rx.trackers.get(b.src_rank)
        if tr is None:
            return
        prop_true = arrival_true - departure_true
        prop_tag = prop_true * rx.clock.rate
        dep_true_local = rx.clock.to_local(departure_true)
        z = rx.zones.get(b.zone_id)
        rec = {
            "tag": rx.name,
            "rank": b.src_rank,
            "cycle": b.cycle_id,
            "is_ref": (b.role == DL_ZONE_ROLE_REF),
            "rx_local": rx_local,
            "toa_eq": tr.last_toa_eq,
            "slot": tr.slot,
            "slot_eff": tr.last_slot_eff,
            "tx_err": (int(tr.tx_err) if tr.tx_err_valid else None),
            "arrival_true": arrival_true,
            "departure_true": departure_true,
            "prop_true": prop_true,
            "prop_tag": prop_tag,
            "dep_true_local": dep_true_local,
            "rate": rx.clock.rate,
            "tdoa": None,
            "ref": None,
        }
        # the TDOA the Tag computed for THIS frame (None if it had none)
        if tr.last_tdoa is not None and tr.last_tdoa[0] == b.cycle_id:
            rec["tdoa"] = tr.last_tdoa[1]
            rec["slot_eff_used"] = tr.last_tdoa[2]
        # sender side facts of this very frame
        srec = self.dep_by_true.get(sender.rank, {}).get(int(round(departure_true)))
        if srec is not None:
            rec["delta_true"] = srec["delta_true"]
            rec["delta_est"] = srec["delta_est"]
            rec["prog_true"] = srec["prog_true"]
            rec["scheduled"] = srec["scheduled"]
            rec["sender_rate"] = sender.clock.rate
        if rec["is_ref"]:
            # remember it: the members of this cycle are compared against it
            self.ref_frame[(rx.name, b.cycle_id)] = rec
        elif z is not None and z.ref_rank is not None:
            rrec = self.ref_frame.get((rx.name, b.cycle_id))
            if rrec is not None:
                rec["ref"] = {
                    "rank": z.ref_rank,
                    "rx_local": rrec["rx_local"],
                    "toa_eq": rrec["toa_eq"],
                    "slot": rrec["slot"],
                    "slot_eff": rrec["slot_eff"],
                    "tx_err": rrec["tx_err"],
                    "departure_true": rrec["departure_true"],
                    "prop_tag": rrec["prop_tag"],
                    "prop_true": rrec["prop_true"],
                    "delta_true": rrec.get("delta_true"),
                    "delta_est": rrec.get("delta_est"),
                    "prog_true": rrec.get("prog_true"),
                    "sender_rate": rrec.get("sender_rate"),
                }
        self.decomp.append(rec)

    # ------------------------------------------------------------------ #
    # tag solving
    # ------------------------------------------------------------------ #
    def _on_solve(self, tag):
        res, info = tag.solve_all(self.now_ms)
        # lift the winning zone's counters to the top level, so the report
        # can show n_valid / n_inlier of the solution that was used
        zinfo = None
        for _zid, _r, zi in info.get("zones", []):
            if _r is not None and (zinfo is None or
                                   zi.get("n_valid", 0) > zinfo.get("n_valid", 0)):
                zinfo = zi
        if zinfo:
            for k in ("n_valid", "n_inlier", "rms_cm", "ref_rank",
                      "used_2d", "n_distinct", "quality", "mode",
                      "dz_spread", "sigma_z", "z_valid",
                      "raw_mode", "z_held", "z_reference", "z_uncertain",
                      "grace",
                      # P2-4: the MOTION of the tag (the flags the tag
                      # publishes, and the numbers behind them).
                      "extrap", "speed_capped", "vx_cm_s", "vy_cm_s",
                      "motion_age_ms", "vel_valid", "reject", "speed_cm_s"):
                if k in zinfo:
                    info[k] = zinfo[k]
        rec = {"t_ms": self.now_ms, "pos": res, "info": info}
        # --- P0-1: the HOST's position layer ---------------------------- #
        # The operator sees the SMOOTHED position, not the solver's.  The
        # smoothing is an exponential filter with a lag of (1-α)/α frames
        # (117 ms at α = 0.3 and 50 ms frames) -- which would undo the
        # extrapolation the tag does (P0-M1).  So the frame is pushed
        # through the host's layer here, and the error the OPERATOR sees
        # is recorded next to the solver's.
        hs = self.host_smoothers.get(tag.name)
        if hs is None:
            hs = host_smoothing.HostSmoother(feed_forward=self.host_feed_forward,
                                          vel_reuse_s=self.host_vel_reuse_s)
            self.host_smoothers[tag.name] = hs
        _zone = info.get("zone")
        _prev_zone = self.host_zone.get(tag.name)
        _zone_switched = (_prev_zone is not None and _zone is not None
                          and int(_prev_zone) != 255 and int(_zone) != 255
                          and int(_prev_zone) != int(_zone))
        self.host_zone[tag.name] = _zone
        _extrap = bool(info.get("extrap"))
        _vel_valid = bool(info.get("vel_valid", _extrap))
        _hres = hs.apply(t_s=self.now_ms / 1000.0,
                         x_m=(res["x_cm"] / 100.0) if res is not None else 0.0,
                         y_m=(res["y_cm"] / 100.0) if res is not None else 0.0,
                         q=(info.get("quality") if info.get("quality") is not None
                            else 1000),
                         no_fix=(res is None),
                         extrap=_extrap, vel_valid=_vel_valid,
                         vx_cm_s=(info.get("vx_cm_s") or 0.0),
                         vy_cm_s=(info.get("vy_cm_s") or 0.0),
                         # P2-9: the age of the measurement the fix was
                         # solved from -- the guard needs it, because an
                         # extrapolated frame describes the position at
                         # its measurement epoch, not at "now".
                         age_ms=(info.get("motion_age_ms") or 0.0),
                         zone_switched=_zone_switched)
        rec["host_accepted"] = _hres["accepted"]
        rec["host_reason"] = _hres["reason"]
        if res is not None:
            gt = tag.phys_cm
            rec["err_cm"] = math.sqrt((res["x_cm"] - gt[0]) ** 2 +
                                      (res["y_cm"] - gt[1]) ** 2 +
                                      (res["z_cm"] - gt[2]) ** 2)
            rec["err_xy_cm"] = math.hypot(res["x_cm"] - gt[0],
                                          res["y_cm"] - gt[1])
            rec["rms_cm"] = res["rms"]
            # The error the OPERATOR sees: the host's smoothed x/y and the
            # raw height (the host does not smooth z).
            if _hres["accepted"] and _hres["x"] is not None:
                hx = _hres["x"] * 100.0
                hy = _hres["y"] * 100.0
                rec["host_x_cm"] = hx
                rec["host_y_cm"] = hy
                rec["host_err_cm"] = math.sqrt((hx - gt[0]) ** 2 +
                                               (hy - gt[1]) ** 2 +
                                               (res["z_cm"] - gt[2]) ** 2)
                rec["host_err_xy_cm"] = math.hypot(hx - gt[0], hy - gt[1])
            if tag.name in self.tag_motion:
                # 标签在动时，"此刻的真值"不是解对应的真值：
                #   err_cm     = 相对此刻（用户实际看到的误差，含滞后）
                #   err_win_cm = 相对 TDOA 窗口中点（纯几何/噪声误差）
                # P0-M1: 补偿之后的坐标对应的是"此刻"，所以"扣滞后"的
                # 误差必须拿**解算器给的**那个坐标（补偿之前）来比，否则
                # 量出来的就是补偿量本身。
                gw = self.tag_pos_at(tag.name,
                                     self.now_ms - self.tdoa_window_age_ms())
                sx = res.get("x_cm_solve", res["x_cm"])
                sy = res.get("y_cm_solve", res["y_cm"])
                sz = res.get("z_cm_solve", res["z_cm"])
                rec["gt_cm"] = (round(gt[0], 1), round(gt[1], 1),
                                round(gt[2], 1))
                rec["gt_win_cm"] = (round(gw[0], 1), round(gw[1], 1),
                                    round(gw[2], 1))
                rec["err_win_cm"] = math.sqrt(
                    (sx - gw[0]) ** 2 +
                    (sy - gw[1]) ** 2 +
                    (sz - gw[2]) ** 2)
                rec["err_xy_win_cm"] = math.hypot(sx - gw[0], sy - gw[1])
        rec["tdoa"] = self.tag_tdoa_diag(tag)
        self.solutions[tag.name].append(rec)
        self._at(self.now + self.solve_ms * DTU_PER_MS, "solve", tag)

    def tag_tdoa_diag(self, tag):
        """Per-anchor computed TDOA vs the geometric truth."""
        z = None
        for zid in sorted(tag.zones.keys()):
            z = tag.zones[zid]
            if z.seen:
                break
        if z is None or z.ref_rank is None:
            return []
        ref = tag.trackers.get(z.ref_rank)
        if ref is None:
            return []
        d_ref = dist_cm(tag.phys_cm, ref.coord)
        out = []
        for rank, tr in sorted(tag.trackers.items()):
            if rank == z.ref_rank:
                continue
            if not tr.tdoa_win.n:
                continue
            ideal = (dist_cm(tag.phys_cm, tr.coord) - d_ref) * DTU_PER_CM
            got = float(tr.tdoa_win.mean)
            out.append({"rank": rank, "n": tr.tdoa_win.n,
                        "got_dtu": got, "ideal_dtu": ideal,
                        "err_cm": (got - ideal) * CM_PER_DTU_F,
                        "sigma_cm": tr.tdoa_win.sigma_cm})
        return out

    # ------------------------------------------------------------------ #
    # reporting
    # ------------------------------------------------------------------ #
    def summary(self):
        out = {"name": self.name, "tx": self.tx_count, "rx": self.rx_count}
        for name, recs in self.solutions.items():
            ok = [r for r in recs if r.get("pos") is not None]
            errs = [r["err_cm"] for r in ok]
            degraded = len([r for r in ok
                            if r["info"].get("used_2d")])
            # The RMSE of the 3D error — the number the shadow comparison
            # (run.py --shadow) compares the two solver policies with.
            rmse = (math.sqrt(sum(e * e for e in errs) / len(errs))
                    if errs else None)
            # How the solves were made: 3D / coplanar / too few / fallback.
            modes = {}
            for r in ok:
                m = r["info"].get("mode", 0)
                modes[m] = modes.get(m, 0) + 1
            # R7-M2 / P1-A: the uncertainty of the height of every 3D solve.
            szs = sorted(r["info"]["sigma_z"] for r in ok
                         if r["info"].get("sigma_z") is not None
                         and r["info"].get("mode", 0) == 0)
            # P0-1: the host-level errors (the position the operator sees).
            herr = [r["host_err_cm"] for r in ok if "host_err_cm" in r]
            hrmse = (math.sqrt(sum(e * e for e in herr) / len(herr))
                     if herr else None)
            hdrop = len([r for r in recs if not r.get("host_accepted", True)])
            out[name] = {
                "solves": len(recs),
                "solved": len(ok),
                "err_mean_cm": (sum(errs) / len(errs)) if errs else None,
                "err_max_cm": max(errs) if errs else None,
                "err_rmse_cm": rmse,
                # P0-1: the same, but for the position the OPERATOR sees
                # (the host's smoothed one).
                "err_host_mean_cm": ((sum(herr) / len(herr)) if herr else None),
                "err_host_max_cm": (max(herr) if herr else None),
                "err_host_rmse_cm": hrmse,
                "host_dropped": hdrop,
                "degraded_2d": degraded,
                "modes": modes,
                "sigma_z_min": (szs[0] if szs else None),
                "sigma_z_med": (szs[len(szs) // 2] if szs else None),
                "sigma_z_max": (szs[-1] if szs else None),
                "last": recs[-1] if recs else None,
            }
        return out










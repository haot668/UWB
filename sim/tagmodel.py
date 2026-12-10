"""Tag-side model: receive the beacons, pair the TDOA, solve the position.

Faithful port of
   shared/fusion_tag/fusion_tag.c
     - tag_rx_timesync()      (frame acceptance, tracker update)
     - tag_zone_rate_update() (P1-4 zone clock ratio estimation)
     - tag_solve_zone()       (P1-2 slot compensated TDOA + P2-3 raw fallback)
   shared/shared_data/tdoa_window.h
"""

import math
import copy

from proto import (Beacon, CM_PER_DTU_F, DL_MAX_ANCHORS, DL_POS_RMS_ZERO_CM,
                   DL_POS2_EXTRAP_MIN_CM,
                   DL_SLOT_DTU_US, DL_TIMESYNC_MIN_LEN,
                   DL_TS_FLAG_ROLE_V2, DL_TS_FLAG_TX_ERR_VALID,
                   DL_TS_FLAG_TX_OFFGRID, DL_TS_FLAG_TX_TS_PRECISE,
                   DL_ZONE_ROLE_REF)
from clkmodel import AnchorClockSync
import motion
from solver import Anchor as SolverAnchor
from solver import Track as SolveTrack, tdoa_solve_tracked
import solver
from sysmodel import GRID_PERIOD_DTU, MASK40, SLOT_DTU, TdoaWindow

# --- constants mirrored from fusion_tag.c ------------------------------
TAG_RATE_WINDOW = 16          # TAG_RATE_WINDOW
TAG_RATE_SAMPLES = 5          # TAG_RATE_SAMPLES
TAG_RATE_MIN_ROUNDS = 8       # TAG_RATE_MIN_ROUNDS
TAG_RATE_MAX_ROUNDS = 1024    # TAG_RATE_MAX_ROUNDS
TAG_NET_READY_ANCHORS = 3     # n_active < 3 -> no solve at all
TAG_TRACKER_FRESH_MS = 250    # TAG_TRACKER_FRESH_MS
TAG_ROOT_TIMEOUT_MS = 2000    # TAG_ROOT_TIMEOUT_MS
TDOA_MAX_PATH_M = 150         # TDOA_MAX_DTU backstop
DTU_PER_CM_MILLI = 2132
DTU_PER_SLOT = SLOT_DTU

# --- the quality scale (R6/H7) -----------------------------------------
# Mirrored from fusion_tag.c (they are not in a shared header).  The
# residual that zeroes the fit factor comes from downlink_protocol.h and
# is therefore read from there.
TAG_SIGMA_GOOD_CM = 5.0
TAG_SIGMA_BAD_CM = 40.0
DL_TDOA_SIGMA_MIN_SAMPLES = 3


def _win_weight(sigma_cm):
    """Port of dl_tdoa_win_weight() — 1/sigma^2, clamped."""
    if not (sigma_cm > 0.0):
        return 1.0
    s = sigma_cm
    if s < 3.0:      # DL_TDOA_SIGMA_FLOOR_CM
        s = 3.0
    if s > 100.0:    # DL_TDOA_SIGMA_MAX_CM
        s = 100.0
    return 1.0 / (s * s)


def compute_quality(rms_cm, n_valid, n_inlier, sig_pairs, use_avg):
    """The four-factor quality score — port of the block in fusion_tag.c.

    rms_cm    : the residual of the fit (cm)
    n_valid   : the anchors in the solve (the reference included)
    n_inlier  : the measurements that survived the 3-sigma gate
    sig_pairs : [(sigma_cm, n)] of every MEASUREMENT (the reference is not
                one — it produces no TDOA)
    use_avg   : True on the averaged (slot compensated) path

    q = q_residual * q_inliers * q_redundancy * q_noise / 1e9

    The score is 0..1000; 1000 is the best possible fix.
    """
    n_meas = int(n_valid) - 1

    q_r = 1000.0 * (1.0 - rms_cm / float(DL_POS_RMS_ZERO_CM))
    if q_r < 0.0:
        q_r = 0.0
    if q_r > 1000.0:
        q_r = 1000.0

    if n_meas > 0:
        q_n = 1000.0 * float(n_inlier) / float(n_meas)
    else:
        q_n = 0.0
    if q_n > 1000.0:
        q_n = 1000.0

    # REDUNDANCY: two measurements = 500, three = 750, four or more = 1000.
    q_red = 1000.0
    if n_meas <= 2:
        q_red = 500.0
    elif n_meas == 3:
        q_red = 750.0

    # NOISE: the 1/sigma^2-weighted RMS of the anchors' noise, brought down
    # by the averaging.  A measurement whose noise is unknown (the
    # single-shot fallbacks) does not enter the factor at all.
    q_noise = 1000.0
    if use_avg and sig_pairs:
        w_sum = 0.0
        w2_sum = 0.0
        n_sum = 0.0
        n_noise = 0
        for (sg, ns) in sig_pairs:
            if not (sg > 0.0) or ns < DL_TDOA_SIGMA_MIN_SAMPLES:
                continue
            w = _win_weight(sg)
            w_sum += w
            w2_sum += w * sg * sg
            n_sum += ns
            n_noise += 1
        if n_noise > 0 and w_sum > 0.0:
            sigma_eff = math.sqrt(w2_sum / w_sum)
            n_eff = n_sum / n_noise
            n_red = (n_eff / 2.0) if n_eff > 2.0 else 1.0
            sigma_avg = sigma_eff / math.sqrt(n_red)
            span = TAG_SIGMA_BAD_CM - TAG_SIGMA_GOOD_CM
            qn = TAG_SIGMA_BAD_CM - sigma_avg
            if qn < 0.0:
                qn = 0.0
            if qn > span:
                qn = span
            q_noise = 1000.0 * qn / span

    q = q_r * q_n * q_red * q_noise / 1000000000.0
    if q < 0.0:
        q = 0.0
    if q > 1000.0:
        q = 1000.0
    return q


def _s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def tdoa_cap_from_anchors(positions):
    """Port of tdoa_cap_from_anchors() — returns (limit_dtu, worst_cm)."""
    worst = 0.0
    n = len(positions)
    for i in range(n):
        for j in range(i + 1, n):
            dx = positions[i][0] - positions[j][0]
            dy = positions[i][1] - positions[j][1]
            dz = positions[i][2] - positions[j][2]
            d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if d > worst:
                worst = d
    limit = int((worst + 500.0) * DTU_PER_CM_MILLI / 1000.0)
    return limit, worst


class TagTracker(object):
    """One tracked anchor (TagAnchorTracker in fusion_tag.c)."""

    def __init__(self, rank):
        self.rank = rank
        self.is_active = True
        self.slot = 255
        self.coord = (0.0, 0.0, 0.0)
        self.coord_valid = False
        self.cycle_id = 0
        self.zone_id = 0xFF
        self.tx_err = 0
        self.tx_err_valid = False
        self.last_rx_ts = 0.0
        self.last_rx_ms = -100000
        self.last_seen_ms = -100000
        self.tdoa_win = TdoaWindow()
        self.tdoa_log = []
        self.last_toa_eq = None      # departure estimate the Tag derives
        self.last_slot_eff = 0
        self.last_tdoa = None        # (cycle, tdoa, slot_eff) of the last frame
        self.tdoa_valid = False
        self.desynced = False
        self.sync = AnchorClockSync()
        self.quality = 1.0


class TagZone(object):
    """One zone (TagZoneBucket in fusion_tag.c)."""

    def __init__(self, zone_id):
        self.zone_id = zone_id
        self.seen = False
        self.ref_seen = False
        self.ref_rank = None
        self.ref_rx_ms = -100000
        self.ref_toa_eq = 0.0
        self.ref_cycle = 0
        self.ref_toa_valid = False

        # zone clock ratio (P1-4)
        self.rate = 1.0
        self.rate_valid = False
        self.rate_buf = [0.0] * TAG_RATE_SAMPLES
        self.rate_n = 0
        self.rate_idx = 0
        self.rate_win_inst = [0] * TAG_RATE_WINDOW
        self.rate_win_cyc = [0] * TAG_RATE_WINDOW
        self.rate_win_head = 0
        self.rate_win_n = 0

        # R7-M3 / P0-M3: the state of the height of THIS zone.  The height
        # is a number with a memory: the frame in which the 3D fit is
        # refused used to publish the plane of the anchors and the next
        # frame published the measured height again -- a jump of up to
        # 1.4 m at 20 Hz on a tag that did not move.  One state per zone,
        # next to the seed: the height belongs to the network.
        self.solve_track = SolveTrack()

    # -- P1-4: zone clock ratio on the reference's grid -------------------
    def rate_update(self, cyc, inst, tx_err_valid, sync_factor,
                    sync_update_count):
        if tx_err_valid:
            last = (self.rate_win_head + TAG_RATE_WINDOW - 1) % TAG_RATE_WINDOW
            dup = (self.rate_win_n > 0 and
                   ((cyc - self.rate_win_cyc[last]) & 0xFFFF) == 0)
            if not dup:
                if self.rate_win_n > 0:
                    oldest = (self.rate_win_head + TAG_RATE_WINDOW -
                              self.rate_win_n) % TAG_RATE_WINDOW
                    dcyc = (cyc - self.rate_win_cyc[oldest]) & 0xFFFF
                    if TAG_RATE_MIN_ROUNDS <= dcyc <= TAG_RATE_MAX_ROUNDS:
                        span = dcyc * GRID_PERIOD_DTU
                        d_rx = int(inst) - int(self.rate_win_inst[oldest])
                        if 0 < d_rx < (1 << 40):
                            r = float(d_rx) / float(span)
                            if 0.99 < r < 1.01:
                                self.rate_buf[self.rate_idx] = r
                                self.rate_idx = (self.rate_idx + 1) % TAG_RATE_SAMPLES
                                if self.rate_n < TAG_RATE_SAMPLES:
                                    self.rate_n += 1
                            else:
                                # broken baseline: drop only the oldest one
                                self.rate_win_n -= 1
                    elif dcyc > TAG_RATE_MAX_ROUNDS:
                        # the reference restarted: the window belongs to a
                        # grid that no longer exists
                        self.rate_win_n = 0
                self.rate_win_inst[self.rate_win_head] = int(inst)
                self.rate_win_cyc[self.rate_win_head] = cyc & 0xFFFF
                self.rate_win_head = (self.rate_win_head + 1) % TAG_RATE_WINDOW
                if self.rate_win_n < TAG_RATE_WINDOW:
                    self.rate_win_n += 1

        if self.rate_n >= 3:
            tmp = sorted(self.rate_buf[:self.rate_n])
            self.rate = tmp[self.rate_n // 2]
            self.rate_valid = True
        elif self.rate_n > 0:
            self.rate = self.rate_buf[0]
            self.rate_valid = True
        else:
            self.rate = sync_factor
            self.rate_valid = sync_update_count >= 8

    def reset_rate(self):
        """The zone reference changed: the old history is meaningless."""
        self.rate_win_n = 0
        self.rate_win_head = 0
        self.rate_n = 0
        self.rate_idx = 0
        self.rate_valid = False
        self.ref_toa_valid = False


class SimTag(object):
    def __init__(self, clock):
        self.clock = clock
        self.trackers = {}
        self.zones = {}
        self.solve_seed = {"x_cm": 0.0, "y_cm": 0.0, "z_cm": 0.0, "valid": False}
        self.last_pos = None
        self.last_quality = 0.0
        self.rx_ok = 0
        self.rx_drop = 0
        self.solve_count = 0
        self.solve_ok = 0

    def tracker(self, rank):
        t = self.trackers.get(rank)
        if t is None:
            t = TagTracker(rank)
            self.trackers[rank] = t
        return t

    def zone(self, zone_id):
        z = self.zones.get(zone_id)
        if z is None:
            z = TagZone(zone_id)
            self.zones[zone_id] = z
        return z

    # -- RX --------------------------------------------------------------
    def handle_timesync(self, frame_bytes, rx_local, now_ms, peer):
        """Port of tag_rx_timesync()."""
        if len(frame_bytes) < DL_TIMESYNC_MIN_LEN:
            self.rx_drop += 1
            return None
        b = Beacon.unpack(frame_bytes)
        if not (b.flags & DL_TS_FLAG_TX_TS_PRECISE):
            self.rx_drop += 1
            return None
        if b.flags & DL_TS_FLAG_TX_OFFGRID:
            self.rx_drop += 1
            return None
        if not (b.flags & DL_TS_FLAG_ROLE_V2):
            self.rx_drop += 1
            return None

        tx_err = 0
        tx_err_valid = False
        if len(frame_bytes) >= 67 and (b.flags & DL_TS_FLAG_TX_ERR_VALID):
            tx_err = b.tx_err
            tx_err_valid = True

        tr = self.tracker(b.src_rank)
        if tr.zone_id != b.zone_id:
            tr.tdoa_win.clear()
            tr.tdoa_valid = False
            tr.zone_id = b.zone_id

        tr.slot = b.slot
        tr.cycle_id = b.cycle_id
        tr.last_rx_ts = rx_local
        tr.last_rx_ms = now_ms
        tr.last_seen_ms = now_ms
        tr.is_active = True
        tr.tx_err = tx_err
        tr.tx_err_valid = tx_err_valid
        if b.coord_valid:
            tr.coord_valid = True
            tr.coord = tuple(float(_s16(v)) for v in b.coord)
        else:
            tr.coord_valid = False

        cfo = int(round((self.clock.rate / peer.clock.rate - 1.0) * 67108864.0))
        tr.sync.update(cfo, rx_local, b.tx_ts, now_ms)

        z = self.zone(b.zone_id)
        z.seen = True
        z.last_rx_ms = now_ms
        self.rx_ok += 1

        is_ref = (b.role == DL_ZONE_ROLE_REF)

        # ── P1-4: zone clock ratio, measured on the reference's frames ────
        if is_ref:
            if z.ref_seen and z.ref_rank != b.src_rank:
                z.reset_rate()
                for tr2 in self.trackers.values():
                    if tr2.zone_id == z.zone_id:
                        tr2.tdoa_win.clear()
                        tr2.tdoa_valid = False
            z.ref_rank = b.src_rank
            z.ref_seen = True
            z.ref_rx_ms = now_ms

            inst = int(rx_local) - int(tx_err)
            z.rate_update(b.cycle_id, inst, tx_err_valid,
                          tr.sync.factor, tr.sync.update_count)

        # ── P1-2: TDOA against the zone reference ────────────────────────
        if z.seen and tr.slot != 255 and z.rate_valid:
            slot_eff = int(DTU_PER_SLOT * z.rate)
            toa_eq = int(rx_local) - tr.slot * slot_eff
            if tr.tx_err_valid:
                toa_eq -= int(tr.tx_err)
            tr.last_toa_eq = toa_eq
            tr.last_slot_eff = slot_eff
            if is_ref:
                z.ref_toa_eq = toa_eq
                z.ref_cycle = tr.cycle_id
                z.ref_toa_valid = True
            elif z.ref_toa_valid and z.ref_cycle == tr.cycle_id:
                tdoa = toa_eq - z.ref_toa_eq
                tr.tdoa_log.append((tr.cycle_id, tdoa, slot_eff, z.rate, z.rate_valid))
                tr.last_tdoa = (tr.cycle_id, tdoa, slot_eff)
                _ep = self._epoch_ms(now_ms, tr, z)
                if tr.tdoa_win.push(tdoa, _ep):
                    tr.tdoa_valid = True
        return b

    # -- housekeeping ----------------------------------------------------
    @staticmethod
    def _epoch_ms(now_ms, tr, z):
        """The grid instant of the round a sample belongs to (P1-3).

        The slot was taken off the arrival instant (that is what `toa_eq`
        is), so what is left is the instant of the round on the grid --
        the same instant for every anchor of that round, which is what
        makes the epochs of two anchors comparable.

        Without it the window cannot tell a drift of ten DTU per round
        from a drift of ten DTU per sample: a missed round or a rejected
        sample makes the window span more rounds than it has samples,
        and the velocity that moves the reported position forward is
        fitted from exactly that number.
        """
        e = (float(now_ms)
             - (DL_SLOT_DTU_US / 1000.0) * float(z.rate) * float(tr.slot))
        return int(e + 0.5) if e > 0.0 else 0

    def evict_stale(self, now_ms):
        for tr in self.trackers.values():
            if not tr.is_active:
                continue
            if (now_ms - tr.last_seen_ms) <= TAG_ROOT_TIMEOUT_MS:
                continue
            tr.is_active = False
            tr.tdoa_win.clear()
            tr.tdoa_valid = False
            tr.quality = 0.0
            tr.zone_id = 0xFF
            tr.coord_valid = False
            tr.slot = 255
            tr.last_rx_ts = 0
            tr.cycle_id = 0

    # -- SOLVE ------------------------------------------------------------
    def solve_all(self, now_ms):
        """Port of the tag's solve loop."""
        self.evict_stale(now_ms)
        self.solve_count += 1

        active = []
        for tr in self.trackers.values():
            if not tr.is_active:
                continue
            if tr.desynced:
                continue
            if (now_ms - tr.last_seen_ms) > TAG_TRACKER_FRESH_MS:
                continue
            active.append(tr)

        info = {"n_active": len(active), "zones": []}
        if len(active) < TAG_NET_READY_ANCHORS:
            info["reason"] = "NET_NOT_READY"
            return None, info

        best = None
        for zid in sorted(self.zones.keys()):
            z = self.zones[zid]
            zset = [t for t in active if t.zone_id == zid]
            if len(zset) < TAG_NET_READY_ANCHORS:
                continue
            res, zinfo = self.solve_zone(z, zset, now_ms)
            info["zones"].append((zid, res, zinfo))
            if res is not None:
                if best is None or zinfo["n_valid"] > best[2]["n_valid"]:
                    best = (zid, res, zinfo)

        if best is None:
            info["reason"] = "NO_ZONE_SOLVED"
            return None, info
        self.solve_seed = best[1]["seed"]
        self.solve_ok += 1
        info["reason"] = "OK"
        info["zone"] = best[0]
        return best[1], info

    def solve_zone(self, z, zset, now_ms):
        """Port of tag_solve_zone()."""
        info = {"reason": "", "n_sel": 0, "n_valid": 0, "n_geo": 0}
        # The quality model needs the noise of every MEASUREMENT (R6/H7).
        # The raw fallback has no window at all, so it keeps the neutral
        # values: nothing to punish and nothing to boast about.
        sig_pairs = []
        use_avg = False
        sel = [t for t in zset if t.slot != 255 and t.coord_valid]
        n_sel = len(sel)
        info["n_sel"] = n_sel

        # ── the zone reference defines the round origin ──────────────────
        ref_idx = None
        for t in sel:
            if z.ref_rank is not None and t.rank == z.ref_rank:
                ref_idx = t
                break

        if n_sel >= 3:
            # slot compensated path
            limit_dtu, _worst = self._cap(sel)
            slot_rate = z.rate
            if not (0.5 < slot_rate < 2.0):
                slot_rate = 1.0
            slot_eff = int(DTU_PER_SLOT * slot_rate)

            if ref_idx is None:
                # lowest slot, or the quietest when the noise is known
                ref_idx = sel[0]
                for t in sel[1:]:
                    if t.slot < ref_idx.slot:
                        ref_idx = t
                quiet = None
                quiet_sigma = 0.0
                for t in sel:
                    if t.tdoa_win.n < 3:
                        continue
                    sg = t.tdoa_win.sigma_cm
                    if not (sg > 0.0):
                        continue
                    if quiet is None or sg < quiet_sigma:
                        quiet = t
                        quiet_sigma = sg
                if quiet is not None:
                    ref_idx = quiet

            ref_is_zoneref = (z.ref_rank is not None and
                              ref_idx.rank == z.ref_rank)

            anchors = [SolverAnchor(ref_idx.rank, ref_idx.coord[0],
                                     ref_idx.coord[1], ref_idx.coord[2])]
            toa_dtu = [0.0]
            prior_w = [1.0]
            # P0-M1: the tracker behind every anchor, so that the drift of
            # its TDOA window can be read after the solve.
            anch_trk = [ref_idx]

            if ref_is_zoneref:
                # every value is a difference against the zone reference
                use_avg = True
                for t in sel:
                    if t is ref_idx:
                        continue
                    if not t.tdoa_valid:
                        continue
                    d = float(t.tdoa_win.mean)
                    if d > limit_dtu or d < -limit_dtu:
                        continue
                    anchors.append(SolverAnchor(t.rank, t.coord[0], t.coord[1],
                                                t.coord[2]))
                    anch_trk.append(t)
                    toa_dtu.append(d)
                    prior_w.append(t.tdoa_win.weight())
                    sig_pairs.append((t.tdoa_win.sigma_cm, t.tdoa_win.n))
            else:
                # absolute TOA path: no averaging possible
                ref_toa = int(ref_idx.last_rx_ts) - ref_idx.slot * slot_eff
                if ref_idx.tx_err_valid:
                    ref_toa -= int(ref_idx.tx_err)
                toa_dtu[0] = float(ref_toa)
                for t in sel:
                    if t is ref_idx:
                        continue
                    toa_equiv = int(t.last_rx_ts) - t.slot * slot_eff
                    if t.tx_err_valid:
                        toa_equiv -= int(t.tx_err)
                    d = toa_equiv - ref_toa
                    if d > limit_dtu or d < -limit_dtu:
                        continue
                    anchors.append(SolverAnchor(t.rank, t.coord[0], t.coord[1],
                                                t.coord[2]))
                    anch_trk.append(t)
                    toa_dtu.append(float(toa_equiv))
                    prior_w.append(1.0)
        else:
            # ── P2-3 raw fallback (no slot information) ───────────────────
            by_cycle = {}
            for t in zset:
                by_cycle.setdefault(t.cycle_id, []).append(t)
            if not by_cycle:
                info["reason"] = "CYCLE_WAIT"
                return None, info
            best_cycle = max(by_cycle.keys(),
                             key=lambda c: len(by_cycle[c]))
            group = by_cycle[best_cycle]
            geo = [t for t in group if t.coord_valid and t.slot == 255]
            if len(geo) < 2:
                info["reason"] = "CYCLE_WAIT_RAW"
                return None, info
            if any((not t.coord_valid) for t in group if t.slot == 255):
                info["reason"] = "NO_COORD_RAW"
                return None, info
            limit_dtu, _worst = self._cap(geo)
            ref_idx = None
            for t in group:
                if t.slot == 255:
                    ref_idx = t
                    break
            if ref_idx is None:
                info["reason"] = "CYCLE_WAIT_RAW2"
                return None, info
            if not ref_idx.coord_valid:
                info["reason"] = "NO_COORD_RAW_REF"
                return None, info
            base = float(ref_idx.last_rx_ts)
            anchors = [SolverAnchor(ref_idx.rank, ref_idx.coord[0],
                                     ref_idx.coord[1], ref_idx.coord[2])]
            toa_dtu = [base]
            prior_w = [1.0]
            anch_trk = [ref_idx]
            for t in group:
                if t is ref_idx:
                    continue
                if t.slot != 255 or not t.coord_valid:
                    continue
                d = float(t.last_rx_ts) - base
                if d > limit_dtu or d < -limit_dtu:
                    continue
                anchors.append(SolverAnchor(t.rank, t.coord[0], t.coord[1],
                                            t.coord[2]))
                anch_trk.append(t)
                toa_dtu.append(float(t.last_rx_ts))
                prior_w.append(1.0)

        n_valid = len(anchors)
        info["n_valid"] = n_valid
        info["n_geo"] = n_valid
        if n_valid < 3:
            info["reason"] = "TOO_FEW_VALID"
            return None, info

        # ── P1-4: one epoch for the whole frame ──────────────────────────
        #
        # The anchors of one frame do NOT all measure the same instant:
        # one window may hold the rounds of the last 50 ms while another
        # holds the rounds of 200 ms ago (a missed round, a sample the
        # 3-sigma gate rejected, an anchor that came online late).  Their
        # TDOAs therefore describe DIFFERENT positions of the tag -- 100 ms
        # of mismatch is 25 cm of equivalent TDOA error at 2.5 m/s, as big
        # as the noise.
        #
        # Every anchor's TDOA is therefore brought to the COMMON EPOCH --
        # the epoch of the freshest full window -- with the anchor's OWN
        # drift:
        #
        #     TDOA_k(t_common) = mean_k + drift_k · (t_common − t_k)
        #
        # The drift of a TDOA series is exactly the rate at which that TDOA
        # changes, so neither a direction vector nor a fitted velocity is
        # needed: the drift IS the velocity, as that anchor sees it.  An
        # anchor whose window is too short to have a drift is left as it is.
        epoch_common_ms = 0.0
        if use_avg:
            n_best = 0
            for k in range(1, len(anch_trk)):
                w = anch_trk[k].tdoa_win
                if w.n < 1:
                    continue
                if w.n > n_best:
                    n_best = w.n
                    epoch_common_ms = w.epoch_ms
                elif w.n == n_best and w.epoch_ms > epoch_common_ms:
                    epoch_common_ms = w.epoch_ms
        info["epoch_common_ms"] = epoch_common_ms

        # The first solve is done with the RAW TDOAs: it gives the position
        # (the epoch mismatch still in it) from which the directions are
        # taken, and the velocity that says how far each anchor's TDOA has
        # to be moved.  The velocity fit is GATED (significance, residual,
        # geometry): when it says the model does not describe the data,
        # nothing is moved -- a stale position is better than a confidently
        # wrong one.
        mv = None
        if (use_avg and epoch_common_ms > 0.0 and
                len(anch_trk) >= motion.MIN_EQUATIONS + 1):
            # The first solve runs on a COPY of the seed and of the height
            # state: its result is thrown away, and the real state must not
            # see this frame twice.
            res1, st1 = tdoa_solve_tracked(
                anchors, toa_dtu, n_valid, seed=dict(self.solve_seed),
                prior_weight=prior_w, track=copy.copy(z.solve_track))
            if res1 is not None:
                mv = motion.estimate([a.x_cm for a in anchors],
                                     [a.y_cm for a in anchors],
                                     [a.z_cm for a in anchors],
                                     [t.tdoa_win.drift_cms for t in anch_trk],
                                     [t.tdoa_win.drift_sig_cms for t in anch_trk],
                                     [t.tdoa_win.n for t in anch_trk],
                                     res1["x_cm"], res1["y_cm"], res1["z_cm"],
                                     use_3d=1 if res1.get("z_valid", 0) else 0)
                if mv is not None:
                    ux = mv["ux"]
                    uy = mv["uy"]
                    for k in range(1, len(anch_trk)):
                        w = anch_trk[k].tdoa_win
                        toa_dtu[k] = float(int(round(motion.align_dtu(
                            toa_dtu[k], ux[k], uy[k], ux[0], uy[0],
                            mv["vx_cm_s"], mv["vy_cm_s"],
                            w.epoch_ms, epoch_common_ms))))
        info["motion_pre_vx"] = mv["vx_cm_s"] if mv else 0.0
        info["motion_pre_vy"] = mv["vy_cm_s"] if mv else 0.0

        res, status = tdoa_solve_tracked(anchors, toa_dtu, n_valid,
                                         seed=self.solve_seed,
                                         prior_weight=prior_w,
                                         track=z.solve_track)
        if res is None:
            info["reason"] = "SOLVE_FAIL_%d" % status
            return None, info
        info["reason"] = "OK"
        # ── P0-M1: motion compensation ──────────────────────────────────
        #
        # The TDOA the solver was given is the MEAN of a window of eight
        # rounds, so it describes the tag as it was 175 ms ago.  A tag on a
        # robot at 250 cm/s is therefore reported 44 cm behind where it
        # really is -- a systematic lag that grows with the speed.
        #
        # The window carries the drift of each TDOA series as a RATE in
        # cm/s (P1-3: the samples are not one per round -- a round can be
        # missed and a sample can be rejected -- so the drift is divided by
        # the time that really passed), and the drift of a difference of
        # paths is a linear equation in the velocity of the tag:
        #
        #     d(TDOA_k)/dt = (û_k − û_ref) · v
        #
        # so with three anchors besides the reference the velocity is
        # fitted (motion.py) and the position is moved forward:
        #
        #     p_report = p_solve + v · age
        #
        # The age is the REAL distance between the epoch of the measurement
        # and now -- so it also contains the time between the newest sample
        # and the report (P1-5).
        #
        # The HEIGHT is not moved: the vertical velocity is not observable
        # from a network whose anchors hang at similar heights, and a wrong
        # z is worse than a stale one.  Only the windowed path has this
        # lag, so only that path is compensated.  When the velocity cannot
        # be fitted, nothing is moved.
        info["vx_cm_s"] = 0.0
        info["vy_cm_s"] = 0.0
        info["motion_age_ms"] = 0.0
        # P2-8: the MAGNITUDE the velocity fit claimed -- published even
        # when the fit was refused (the firmware puts it into the vx field
        # when VEL_VALID is not set).
        info["speed_cm_s"] = 0.0
        # P2-4: the flags the tag publishes about the motion.
        #   extrap       the position was CARRIED FORWARD to the present
        #   speed_capped a velocity fit hit the speed ceiling and was
        #                REFUSED (the position was NOT moved)
        info["extrap"] = 0
        info["speed_capped"] = 0
        # P1-2: the velocity is a REAL fit -- said independently of how far
        # the position was moved (the two flags are NOT the same thing).
        info["vel_valid"] = 0
        # P3-12: WHY the fit was refused (0 = not refused).
        info["reject"] = 0
        # The position as the SOLVER returned it (the epoch of the window's
        # middle) -- kept so that the report can still say how good the
        # geometry was, separately from the compensation.
        res["x_cm_solve"] = res["x_cm"]
        res["y_cm_solve"] = res["y_cm"]
        res["z_cm_solve"] = res["z_cm"]
        # The reference anchor carries no equation, so a fit needs three
        # equations ON TOP of it: four anchors in all.
        if use_avg and len(anch_trk) >= motion.MIN_EQUATIONS + 1:
            # P2-4: the fit is asked for even when it is going to be
            # refused -- a refusal is worth REPORTING (the C asks for the
            # fit the same way and reads the diagnostics out of it).
            diag = {}
            mv = motion.estimate([a.x_cm for a in anchors],
                                 [a.y_cm for a in anchors],
                                 [a.z_cm for a in anchors],
                                 [t.tdoa_win.drift_cms for t in anch_trk],
                                 [t.tdoa_win.drift_sig_cms for t in anch_trk],
                                 [t.tdoa_win.n for t in anch_trk],
                                 res["x_cm"], res["y_cm"], res["z_cm"],
                                 out=diag,
                                 use_3d=1 if res.get("z_valid", 0) else 0)
            if diag.get("overflow"):
                info["speed_capped"] = 1
            # P3-12: WHY the fit was refused (0 = it was not refused).
            info["reject"] = int(diag.get("reject", 0))
            # P2-8: the MAGNITUDE the fit claimed, whether it was used or
            # refused -- the same number the firmware publishes (in the vx
            # field, when VEL_VALID is not set).
            info["speed_cm_s"] = diag.get("speed_cm_s", 0.0)
            # P2-7: the age is the age of the MEASUREMENT, and it does not
            # depend on the velocity fit.  It used to be computed inside the
            # "the fit was accepted" branch, so a frame whose fit was
            # refused reported age = 0 -- and that frame's position is just
            # as old as ever (it was solved from the same window, it was
            # simply not carried forward).  A consumer that read age = 0 as
            # "this position is fresh" was told the opposite of the truth.
            #
            # The age is therefore measured first, on its own; the fit only
            # decides whether the position is CARRIED FORWARD by it.
            #
            # The age is ONE value (P1-4/P1-5): the epoch of the window with
            # the MOST samples; among equally long windows, the FRESHEST one
            # -- the common epoch every anchor's TDOA is brought to (P1-4),
            # so it is the one the compensation is measured from.  It is the
            # SAME epoch the TDOAs were brought to above.
            ep_use = epoch_common_ms
            age_n = 0
            for k in range(1, len(anch_trk)):
                if anch_trk[k].tdoa_win.n < 1:
                    continue
                age_n += 1
            age = 0.0
            if age_n > 0:
                age = motion.age_since(ep_use, now_ms)
                info["motion_age_ms"] = age
            if mv is not None:
                if age_n > 0:
                    res["x_cm"] += mv["vx_cm_s"] * age / 1000.0
                    res["y_cm"] += mv["vy_cm_s"] * age / 1000.0
                    info["vx_cm_s"] = mv["vx_cm_s"]
                    info["vy_cm_s"] = mv["vy_cm_s"]
                    info["motion_resid_cm_s"] = mv["resid_cm_s"]
                    info["motion_n_used"] = mv["n_used"]
                    # P1-2: the velocity is a REAL fit -- say so, and say
                    # it independently of how far the position was moved.
                    info["vel_valid"] = 1
                    # ... and the position was CARRIED FORWARD -- but only
                    # say so when the displacement is worth saying (the
                    # same rule as the firmware: DL_POS2_EXTRAP_MIN_CM).
                    carry_cm = (math.sqrt(mv["vx_cm_s"] ** 2
                                          + mv["vy_cm_s"] ** 2)
                                * age / 1000.0)
                    if carry_cm > DL_POS2_EXTRAP_MIN_CM:
                        info["extrap"] = 1

        info["rms_cm"] = res["rms"]
        info["n_inlier"] = res["n_inlier"]
        info["ref_rank"] = ref_idx.rank
        info["used_2d"] = res.get("used_2d", 0)
        info["n_distinct"] = res.get("n_distinct", 0)
        # R7-M: which branch of the solver produced the answer, and how
        # much the anchors differ in height.
        info["mode"] = res.get("mode", 0)
        # R7-M2 / P1-A: the uncertainty of the height at the published
        # position (cm) and whether the height was too uncertain to be
        # published.
        info["sigma_z"] = res.get("sigma_z", 0.0)
        info["z_valid"] = res.get("z_valid", 0)
        # R7-M3 / P0-M3: the provenance of the published height -- measured
        # in this frame, HELD from an earlier one, the (uncertain) height of
        # the 3D fit, or the plane of the anchors -- and whether this frame
        # is inside the grace period of the hysteresis.
        info["z_held"] = res.get("z_held", 0)
        info["z_reference"] = res.get("z_reference", 0)
        info["z_uncertain"] = res.get("z_uncertain", 0)
        info["grace"] = res.get("grace", 0)
        info["raw_mode"] = res.get("raw_mode", res.get("mode", 0))
        info["dz_spread"] = res.get("dz_spread", 0.0)
        # The quality score the tag would report (R6/H7) — the same four
        # factors as the firmware.
        info["quality"] = compute_quality(res["rms"], n_valid,
                                          res["n_inlier"], sig_pairs,
                                          use_avg)
        return res, info

    def _cap(self, trackers):
        """Returns (limit_dtu, worst_cm) — the geometric TDOA bound."""
        positions = [t.coord for t in trackers]
        limit, worst = tdoa_cap_from_anchors(positions)
        max_dtu = int(TDOA_MAX_PATH_M * 100.0 * DTU_PER_CM_MILLI / 1000.0)
        if limit > max_dtu:
            limit = max_dtu
        if limit < 0:
            limit = 0
        return limit, worst

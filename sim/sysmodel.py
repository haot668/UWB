"""Device + anchor model of the UWB TDOA downlink system.

This is a *behavioural* port of the firmware, not a cycle-accurate one:
the code paths that decide "does this anchor go on the grid", "what does
the Tag believe the TDOA is" and "is the position good enough to publish"
are reproduced one-for-one, while the DW3000 internals (SPI latency, IRQ
latency, the real CFO estimator, the RF chain) are modelled with simple
closed-form approximations.

Mirrors:
  shared/fusion_anchor/fusion_anchor.c   (grid, slot, tx_err, DS-TWR)
  shared/shared_data/tdoa_window.h       (noise window)
  shared/shared_data/clock_sync.h        (clock model)
"""

import math

from proto import (Beacon, CM_PER_DTU_F, DL_MAX_ANCHORS, DL_TIMESYNC_LEN,
                   DL_TS_FLAG_COORD_VALID, DL_TS_FLAG_ROLE_V2,
                   DL_TS_FLAG_TX_ERR_VALID, DL_TS_FLAG_TX_OFFGRID,
                   DL_TS_FLAG_TX_TS_PRECISE, DL_TS_FLAG_ZONE_REF_VALID,
                   DL_ZONE_ID_NONE, DL_ZONE_ROLE_MEMBER, DL_ZONE_ROLE_REF,
                   DL_TWR_CORR_MIN_DTU, DL_TWR_CORR_MAX_DTU,
                   FUNC_DOWNLINK_BEACON, FUNC_TWR_CORR, UUS_TO_DWT_TIME)
from clkmodel import AnchorClockSync

TWR_CORR_MIN_DTU = DL_TWR_CORR_MIN_DTU
TWR_CORR_MAX_DTU = DL_TWR_CORR_MAX_DTU

MASK40 = 0xFFFFFFFFFF

# ── timing constants (mirrored from fusion_anchor.c / downlink_protocol.h) ─
DTU_PER_US = UUS_TO_DWT_TIME
GRID_PERIOD_DTU = 50000 * UUS_TO_DWT_TIME      # 50 ms TDMA round
SLOT_DTU = 6250 * UUS_TO_DWT_TIME              # 6.25 ms slot
TX_PROGRAM_LEAD_DTU = 300 * UUS_TO_DWT_TIME    # ANCHOR_TX_PROGRAM_DTU
DX_GRANULARITY = 256                           # DX_TIME holds bits [39:8]
DL_REF_STALE_MS = 3000
TX_DELAY_SAMPLES = 16
TX_DELAY_MIN = 4
TX_DELAY_MAX_DTU = 200000
ZONE_REF_TX_HIST = 8
TWR_CORR_MAX_AGE_CYCLES = 2
TWR_CORR_HDR_LEN = 12
TWR_CORR_MAX_ENTRIES = 8


def dx_time_programmed(scheduled):
    return scheduled & ~0xFF


def dx_time_trunc_err(scheduled):
    return -(scheduled & 0xFF)


class DeviceClock(object):
    """A device's local timebase.

    local = (true - boot_true) * rate,  rate = 1 + ppm*1e-6
    """

    def __init__(self, boot_true=0.0, ppm=0.0):
        self.boot_true = float(boot_true)
        self.rate = 1.0 + ppm * 1e-6
        self.ppm = ppm

    def to_local(self, true_dtu):
        return (true_dtu - self.boot_true) * self.rate

    def to_true(self, local_dtu):
        return self.boot_true + local_dtu / self.rate


class TdoaWindow(object):
    """Port of shared/shared_data/tdoa_window.h.

    P1-3: every sample carries the instant it was measured at, so that the
    drift can be a RATE (cm/s) and the window can say how old its mean is.
    The mirror has to carry the timestamps as well -- a mirror without them
    cannot show the problems of a window without them (P2-6).
    """

    N = 8
    SIGMA_FLOOR_CM = 3.0
    SIGMA_MAX_CM = 100.0
    REJ_K = 3.0
    SIGMA_MIN_SAMPLES = 3
    # R7-M4 / P0-M4: the gate must be able to give up.  A sample that misses
    # the prediction is normally a mis-paired frame, but when the tag changes
    # its motion the window's drift estimate goes stale, the prediction goes
    # wrong, and then EVERY following sample misses it too: the gate locks
    # itself out, the window freezes on an old series and the position is
    # stuck where the tag was seconds ago.  Two guards prevent that:
    #   - the drift estimate FOLLOWS the rejected sample (a fraction
    #     INC_ADAPT_K of the error), so a change of motion is picked up;
    #   - after REJ_STREAK_MAX rejections in a row the sample goes into the
    #     window ANYWAY: a stale window is worse than one noisy sample.
    REJ_STREAK_MAX = 2
    INC_ADAPT_K = 0.25

    def __init__(self):
        self.hist = [0] * self.N
        self.ts = [0] * self.N     # the instant of each sample (ms)
        self.n = 0
        self.head = 0
        self.sum = 0
        self.mean = 0
        self.inc = 0               # the drift per sample interval (the gate)
        self.drift_cms = 0.0       # the drift, cm/s (the REAL time)
        self.drift_sig_cms = 0.0   # the noise of that drift, cm/s
        self.epoch_ms = 0.0        # the instant the window's MEAN is from
        self.sigma_cm = 0.0
        self.rej = 0
        self.rej_streak = 0        # rejections in a row (the gate's lock-out counter)

    def clear(self):
        self.__init__()

    def _update(self):
        n = self.n
        if n == 0:
            self.mean = 0
            self.inc = 0
            self.drift_cms = 0.0
            self.drift_sig_cms = 0.0
            self.epoch_ms = 0.0
            self.sigma_cm = 0.0
            return
        if self.sum >= 0:
            self.mean = (self.sum + n // 2) // n
        else:
            self.mean = (self.sum - n // 2) // n
        start = (self.head + self.N - n) % self.N
        # the epoch of the mean: the mean of the epochs of the samples
        self.epoch_ms = sum(self.ts[(start + i) % self.N]
                            for i in range(n)) / float(n)
        # the drift between the ends of the window, normalised by the time
        # that really passed (P1-3: the samples are not one per round).
        # Three samples are needed: with two of them there is nothing to
        # tell a drift from a jump.
        dt_s = 0.0
        if n >= 3:
            dt_ms = self.ts[(start + n - 1) % self.N] - self.ts[start]
            if dt_ms > 0:
                dt_s = dt_ms / 1000.0
                self.drift_cms = ((self.hist[(start + n - 1) % self.N]
                                   - self.hist[start]) * CM_PER_DTU_F) / dt_s
            else:
                self.drift_cms = 0.0
        else:
            self.drift_cms = 0.0
        if n < 3:
            self.inc = 0
            self.sigma_cm = 0.0
            self.drift_sig_cms = 0.0
            return
        d = []
        prev = self.hist[start]
        for i in range(1, n):
            cur = self.hist[(start + i) % self.N]
            d.append(cur - prev)
            prev = cur
        dmean = sum(d) / float(n - 1)
        dvar = sum((x - dmean) ** 2 for x in d) / float(n - 2)
        # the drift the GATE predicts with: the average change from one
        # sample to the next.  The gate predicts the NEXT SAMPLE, and the
        # next sample arrives one INTERVAL later -- so the average change
        # per interval is what it needs.  (The rate that the VELOCITY fit
        # needs is a different quantity and lives in `drift_cms` above: the
        # two differ exactly when the samples are not evenly spaced, and
        # confusing the two is what the review's P1-3 is about.)
        self.inc = int(dmean)
        self.sigma_cm = math.sqrt(dvar / 2.0) * CM_PER_DTU_F
        # the noise of the drift: the rate is measured between the two ends
        # of the window, so it carries the noise of two samples over the
        # span the two of them are apart
        self.drift_sig_cms = (math.sqrt(2.0) * self.sigma_cm / dt_s
                              if dt_s > 0.0 else 0.0)

    def push(self, x, t_ms):
        x = int(x)
        t_ms = int(t_ms)
        if x > 1073741824 or x < -1073741824:
            self.rej += 1
            self.rej_streak = 0
            return 0
        if self.n >= self.SIGMA_MIN_SAMPLES:
            sigma_dtu = self.sigma_cm / CM_PER_DTU_F
            floor = self.SIGMA_FLOOR_CM / CM_PER_DTU_F
            if sigma_dtu < floor:
                sigma_dtu = floor
            pred = self.hist[(self.head + self.N - 1) % self.N] + self.inc
            if abs(x - pred) > self.REJ_K * sigma_dtu:
                self.rej += 1
                self.rej_streak += 1
                # the drift estimate is most probably stale (the tag changed
                # its motion): the prediction is pulled towards the sample
                self.inc += int((x - pred) * self.INC_ADAPT_K)
                if self.rej_streak < self.REJ_STREAK_MAX:
                    return 0
                # the gate has locked itself out -- the sample goes in anyway
                self.rej_streak = 0
            else:
                self.rej_streak = 0
        else:
            self.rej_streak = 0
        if self.n >= self.N:
            self.sum -= self.hist[self.head]
        else:
            self.n += 1
        self.hist[self.head] = x
        self.ts[self.head] = t_ms
        self.head = (self.head + 1) % self.N
        self.sum += x
        self._update()
        return 1

    def weight(self):
        if not (self.sigma_cm > 0.0):
            return 1.0
        s = self.sigma_cm
        if s < self.SIGMA_FLOOR_CM:
            s = self.SIGMA_FLOOR_CM
        if s > self.SIGMA_MAX_CM:
            s = self.SIGMA_MAX_CM
        return 1.0 / (s * s)


class ZoneRefState(object):
    """The reference frame of the zone, as seen by one member."""

    def __init__(self):
        self.have_ref = False
        self.base_origin = 0.0
        self.base_local_time = 0.0
        self.ref_cycle_id = 0
        self.ref_rx_ms = -1
        self.ref_tx_ts = 0
        self.ref_local_ts = 0
        self.factor = 1.0
        self.factor_updates = 0      # ns.update_count of the ref->member link


class SimAnchor(object):
    """Behavioural model of one anchor (fusion_anchor.c)."""

    def __init__(self, rank, clock, phys_cm, cfg_cm=None, slot_idx=255,
                 is_ref=False, zone_id=DL_ZONE_ID_NONE, roster=None,
                 slot_owners=None, tx_delay_dtu=0.0, tx_delay_jitter=0.0):
        self.rank = rank
        self.seq = 0
        self.clock = clock
        self.phys_cm = tuple(phys_cm)
        self.cfg_cm = tuple(cfg_cm if cfg_cm is not None else phys_cm)
        self.coord_valid = True
        self.is_ref = bool(is_ref)
        self.zone_id = zone_id
        self.roster = list(roster) if roster else []
        self.slot_owners = list(slot_owners) if slot_owners else [0] * 8
        self.my_slot_idx = slot_idx

        # net state
        self.net_state = "IDLE"
        self.tx_count = 0
        self.rx_count = 0

        # grid state
        self.grid_base = 0.0            # s_zone_grid_base (local ext DTU)
        self.grid_period = GRID_PERIOD_DTU
        self.last_tx_target = 0.0
        self.ref = ZoneRefState()

        # device TX delay calibration
        self.tx_delay_buf = []
        # tx_delay_true  : the PHYSICAL pipeline delay of this device (constant)
        # tx_delay_dtu   : the anchor's own ESTIMATE of it (16-sample average,
        #                  exactly like tx_delay_note() in fusion_anchor.c)
        # The two MUST stay independent: if the "true" value were derived from
        # the estimate the model would feed back on itself and the published
        # compensation would never match the real departure instant.
        self.tx_delay_true = float(tx_delay_dtu)
        self.tx_delay_dtu = float(tx_delay_dtu)
        self.tx_delay_bias = 0.0
        self.tx_delay_valid = False
        self.tx_delay_jitter = float(tx_delay_jitter)
        self._tx_jitter_state = 0
        # Every device has its OWN pipeline-delay wander.  A shared sequence
        # would make the (delta_true - delta_est) residual identical on every
        # anchor, i.e. a pure common-mode term that cancels in the TDOA and
        # hides the error the real hardware would show.
        self._jitter_seed = (rank * 1103515245 + 12345) & 0x7FFFFFFF

        # DS-TWR correction (member side)
        self.twr_corr_dtu = 0.0
        self.twr_corr_valid = False
        self.twr_corr_stale = False
        self.twr_corr_cycle = 0
        self.twr_entries = {}           # rank -> corr dtu (reference side)

        # neighbours
        self.neighbors = {}             # rank -> AnchorClockSync

        # reference TX history (reference side)
        self.ref_tx_hist = {}           # cycle -> (ts_raw, exact)
        self.ref_tx_order = []

        # per-peer last measured edge (reference side)
        self.twr_links = {}             # rank -> dict(rx_ts, ref_cycle, ...)

        # last reference frame we received (member side)
        self.ref_rx_ts = 0
        self.ref_cycle = 0
        self.zone_ref_ts = 0
        self.zone_ref_ts_valid = False

        self.last_tx_ms = -100000

        # rank of the zone reference designated by the gateway; frames from
        # anybody else must not update the member's grid origin.
        self.zone_ref_rank = None

    # -- helpers ---------------------------------------------------------
    @property
    def local_now(self):
        return self.clock.to_local(self._sim.now)

    def cfo_from(self, other):
        """cfo_raw = round((rho_local / rho_remote - 1) * 2**26)."""
        ratio = self.clock.rate / other.clock.rate
        return int(round((ratio - 1.0) * 67108864.0))

    def neighbor_sync(self, rank):
        ns = self.neighbors.get(rank)
        if ns is None:
            ns = AnchorClockSync()
            self.neighbors[rank] = ns
        return ns

    # -- TX delay calibration ------------------------------------------
    def tx_delay_note(self, delta_dtu):
        self.tx_delay_buf.append(float(delta_dtu))
        if len(self.tx_delay_buf) > TX_DELAY_SAMPLES:
            self.tx_delay_buf.pop(0)
        self.tx_delay_dtu = sum(self.tx_delay_buf) / len(self.tx_delay_buf)
        if len(self.tx_delay_buf) >= TX_DELAY_MIN:
            self.tx_delay_valid = True

    def true_tx_delay(self):
        """The device's real TX pipeline delay for this frame (DTU, local).

        A physical constant plus a small per-frame jitter.  It does NOT
        depend on the estimate: the estimate converges to the mean of the
        samples, the jitter is what the estimate cannot remove.
        """
        if self.tx_delay_jitter <= 0.0:
            return self.tx_delay_true
        # deterministic pseudo-noise, unique per device
        self._jitter_seed = (self._jitter_seed * 1103515245 + 12345) & 0x7FFFFFFF
        u = (self._jitter_seed >> 8) & 0xFFFF
        jitter = ((u % 11) - 5) * self.tx_delay_jitter
        return self.tx_delay_true + jitter

    # -- grid ------------------------------------------------------------
    def tdma_grid_target(self, now_local):
        """Port of tdma_grid_target() — returns (target, cycle) or None."""
        if self.is_ref:
            if self.grid_base == 0:
                return None
            period = GRID_PERIOD_DTU
            k = int((now_local - self.grid_base) // period)
            tgt = self.grid_base + k * period
            cyc = k & 0xFFFF
            if tgt <= now_local:
                tgt += period
                cyc += 1
            self.grid_period = period
            return tgt, cyc

        if not self.ref.have_ref or self.my_slot_idx == 255:
            return None
        # fusion_anchor.c: the member only trusts its link factor once the
        # neighbour clock model has >= 3 real updates (non-precise frames do
        # NOT count as updates).
        factor = 1.0
        if self.ref.factor_updates >= 3:
            factor = self.ref.factor
        if not (factor > 0.5 and factor < 2.0):
            factor = 1.0
        period = GRID_PERIOD_DTU * factor
        slot_off = self.my_slot_idx * SLOT_DTU * factor
        k = int((now_local - self.ref.base_local_time) // period)
        tgt = self.ref.base_origin + k * period + slot_off
        cyc = (self.ref.ref_cycle_id + k) & 0xFFFF
        if tgt <= now_local:
            tgt += period
            cyc += 1
        self.grid_period = period
        return tgt, cyc

    def tdma_may_tx(self, now_local, now_ms):
        """Port of tdma_may_tx()."""
        if self.net_state != "RUNNING":
            return None
        if not self.is_ref:
            if not self.ref.have_ref:
                return None
            if now_ms - self.ref.ref_rx_ms > DL_REF_STALE_MS:
                return None
        res = self.tdma_grid_target(now_local)
        if res is None:
            return None
        tgt, cyc = res
        if self.last_tx_target and tgt <= self.last_tx_target + self.grid_period / 2.0:
            return None
        return tgt, cyc

    # -- frame building --------------------------------------------------
    def build_timesync(self, scheduled_tx, cycle_id, now_local):
        b = Beacon()
        b.seq = self.seq
        b.src_rank = self.rank
        b.cycle_id = cycle_id
        b.zone_id = self.zone_id
        b.zone_role = DL_ZONE_ROLE_REF if self.is_ref else DL_ZONE_ROLE_MEMBER
        b.role = b.zone_role
        b.flags = DL_TS_FLAG_ROLE_V2
        b.slot_table = list(self.slot_owners)
        b.coord = tuple(int(v) & 0xFFFF for v in self.cfg_cm)
        if self.coord_valid:
            b.flags |= DL_TS_FLAG_COORD_VALID
        b.present = 1
        b.link_quality = 100
        b.rx_ref_ts = self.ref_rx_ts & MASK40
        b.rx_ref_cycle = self.ref_cycle
        if self.zone_ref_ts_valid:
            b.zone_ref_ts = self.zone_ref_ts & MASK40
            b.flags |= DL_TS_FLAG_ZONE_REF_VALID

        if scheduled_tx != 0:
            prog = dx_time_programmed(int(scheduled_tx))
            if self.tx_delay_valid:
                b.tx_ts = (prog + int(self.tx_delay_dtu)) & MASK40
                b.flags |= DL_TS_FLAG_TX_TS_PRECISE
            else:
                b.tx_ts = prog & MASK40
            if self.tx_delay_valid:
                tx_err = dx_time_trunc_err(int(scheduled_tx))
                if self.is_ref:
                    tx_err += int(self.tx_delay_dtu)
                if -32768 <= tx_err <= 32767:
                    b.tx_err = tx_err
                    b.flags |= DL_TS_FLAG_TX_ERR_VALID
        else:
            b.tx_ts = int(now_local) & MASK40
            b.flags |= DL_TS_FLAG_TX_OFFGRID

        # slot advertisement
        tx_slot = self.my_slot_idx
        if not self.is_ref and not (self.twr_corr_valid and not self.twr_corr_stale):
            tx_slot = 255
        b.slot = tx_slot
        return b

    def build_twr_corr(self, now_local):
        """FUNC_TWR_CORR broadcast (reference side)."""
        pkt = bytearray(TWR_CORR_HDR_LEN + 4 * TWR_CORR_MAX_ENTRIES)
        pkt[0] = 0x41; pkt[1] = 0x88
        pkt[2] = self.seq & 0xFF
        pkt[3] = 0xCA; pkt[4] = 0xDE
        pkt[5] = 0xFF; pkt[6] = 0xFF
        pkt[7] = self.rank & 0xFF
        pkt[8] = (self.rank >> 8) & 0xFF
        pkt[9] = FUNC_TWR_CORR
        items = sorted(self.twr_entries.items())
        count = min(len(items), TWR_CORR_MAX_ENTRIES)
        pkt[10] = count
        pkt[11] = TWR_CORR_MAX_AGE_CYCLES
        for i in range(count):
            rank, corr = items[i]
            off = TWR_CORR_HDR_LEN + 4 * i
            pkt[off] = rank & 0xFF
            pkt[off + 1] = (rank >> 8) & 0xFF
            c = int(corr) & 0xFFFF
            pkt[off + 2] = c & 0xFF
            pkt[off + 3] = (c >> 8) & 0xFF
        return bytes(pkt[:TWR_CORR_HDR_LEN + 4 * count])

    # -- RX --------------------------------------------------------------
    def handle_timesync(self, frame_bytes, rx_local, now_ms):
        """Port of the anchor's receive path for a timesync beacon."""
        b = Beacon.unpack(frame_bytes)
        if not (b.flags & DL_TS_FLAG_ROLE_V2):
            return None
        tx_remote = b.tx_ts
        cfo = self.cfo_from_peer(b.src_rank)

        # clock model update (only for precise stamps)
        ns = self.neighbor_sync(b.src_rank)
        if b.tx_precise:
            ns.update(cfo, rx_local, tx_remote, now_ms)
        # a non-precise frame does not feed the clock model and does not
        # increment update_count (fusion_anchor.c anchor_rx_timesync).

        self.rx_count += 1

        if self.is_ref:
            self._ref_rx_member(b, tx_remote, rx_local, now_ms)
        else:
            self._member_rx_ref(b, tx_remote, rx_local, now_ms)
        return b

    def cfo_from_peer(self, rank):
        peer = self._sim.anchor_by_rank.get(rank)
        if peer is None:
            return 0
        return int(round((self.clock.rate / peer.clock.rate - 1.0) * 67108864.0))

    def _member_rx_ref(self, b, tx_remote, rx_local, now_ms):
        """A member receives the zone reference's beacon."""
        # only the designated zone reference may move the grid origin, and
        # only a precise frame carries a usable timestamp (the bootstrap
        # frame is OFFGRID and must not update the origin).
        if self.zone_ref_rank is not None and b.src_rank != self.zone_ref_rank:
            return
        if self.zone_id != DL_ZONE_ID_NONE and b.zone_id != self.zone_id:
            return
        if not b.tx_precise:
            return
        self.ref_rx_ts = rx_local
        self.ref_cycle = b.cycle_id
        self.ref.have_ref = True
        self.ref.ref_rx_ms = now_ms
        self.ref.ref_tx_ts = tx_remote
        self.ref.ref_local_ts = rx_local
        self.ref.ref_cycle_id = b.cycle_id

        ns = self.neighbor_sync(b.src_rank)
        self.ref.factor = ns.factor
        self.ref.factor_updates = ns.update_count

        # TWR_CORR freshness: if the correction is older than
        # DL_TWR_CORR_MAX_AGE_CYCLES grid cycles it is dropped and the member
        # leaves the grid (fusion_anchor.c).
        if self.twr_corr_valid:
            age = (b.cycle_id - self.twr_corr_cycle) & 0xFFFF
            if age > TWR_CORR_MAX_AGE_CYCLES:
                self.twr_corr_valid = False
                self.twr_corr_stale = True

        # base origin: the reference's programmed instant, in our clock
        origin = rx_local
        if self.twr_corr_valid and not self.twr_corr_stale:
            corr = int(self.twr_corr_dtu)
            if corr < origin:
                origin -= corr
        if b.tx_err_valid:
            origin -= int(b.tx_err)
            if origin < 0:
                origin = 0.0
        if self.tx_delay_valid:
            dtx = int(self.tx_delay_dtu)
            if dtx < origin:
                origin -= dtx
        self.ref.base_origin = origin
        self.ref.base_local_time = origin

        # record our own last reference edge (for the DS-TWR round trip)
        self.twr_links[b.src_rank] = {
            "rx_ts": rx_local,
            "ref_cycle": b.cycle_id,
            "cycle": b.cycle_id,
        }

    def _ref_rx_member(self, b, tx_remote, rx_local, now_ms):
        """The reference receives a member's beacon: close the DS-TWR."""
        if b.rx_ref_cycle == 0 and b.rx_ref_ts == 0:
            return
        r1 = b.rx_ref_ts
        t2 = tx_remote & MASK40
        refc = b.rx_ref_cycle
        if self.grid_base == 0:
            return
        period = GRID_PERIOD_DTU
        cur_k = int((rx_local - self.grid_base) // period)
        delta = (cur_k - refc) & 0xFFFF
        if delta > 3:
            return
        entry = self.ref_tx_hist.get(refc)
        if entry is None:
            return
        t1, t1_exact = entry
        if not t1_exact:
            return
        turn = (t2 - r1) & MASK40
        ns = self.neighbors.get(b.src_rank)
        f_root = ns.factor if ns is not None else 1.0
        if not (0.5 < f_root < 2.0):
            return
        if rx_local <= t1:
            return
        if turn > (1 << 39):
            return
        rt = (rx_local - t1) - f_root * turn
        p_root = rt * 0.5
        if not (TWR_CORR_MIN_DTU < p_root < TWR_CORR_MAX_DTU):
            return
        p_child = p_root / f_root
        old = self.twr_entries.get(b.src_rank)
        new = p_child if old is None else (old * 3.0 + p_child) / 4.0
        self.twr_entries[b.src_rank] = new
        self.last_twr = getattr(self, "last_twr", {})
        self.last_twr[b.src_rank] = {"p_root": p_root, "p_child": p_child}

    def handle_twr_corr(self, pkt):
        """A member receives the reference's TWR_CORR broadcast."""
        if len(pkt) < TWR_CORR_HDR_LEN:
            return
        count = pkt[10]
        for i in range(count):
            off = TWR_CORR_HDR_LEN + 4 * i
            if off + 4 > len(pkt):
                break
            rank = pkt[off] | (pkt[off + 1] << 8)
            corr = pkt[off + 2] | (pkt[off + 3] << 8)
            if rank != self.rank:
                continue
            self.twr_corr_dtu = ((self.twr_corr_dtu * 3.0 + corr) / 4.0
                                 if self.twr_corr_valid else float(corr))
            self.twr_corr_valid = True
            self.twr_corr_stale = False
            self.twr_corr_cycle = self.ref_cycle

    def note_ref_tx(self, cycle_id, ts_raw):
        self.ref_tx_hist[cycle_id] = (ts_raw, True)
        self.ref_tx_order.append(cycle_id)
        if len(self.ref_tx_order) > ZONE_REF_TX_HIST:
            old = self.ref_tx_order.pop(0)
            self.ref_tx_hist.pop(old, None)
        self.zone_ref_ts = ts_raw & MASK40
        self.zone_ref_ts_valid = True





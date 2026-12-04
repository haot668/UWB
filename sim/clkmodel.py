"""Python port of shared/shared_data/clock_sync.c  (AnchorClockSync).

Line-by-line faithful port of the firmware's per-anchor clock model:

    local(remote) = factor * remote + offset_dtu
    offset_dtu    = ref_rx - factor * ref_tx          (reference form)

and of the update pipeline:
    1) sample sanity gate (median/MAD of the interval rates)
    2) rate measurement  (CFO  |  timestamp-pair sliding window)
    3) predict            (process noise scaled by the elapsed time)
    4) innovation / outlier / Kalman update with clamp
    5) RC offset maintained relative to a reference sample
    6) bookkeeping + quality metric

Mirrors:
  shared/shared_data/clock_sync.h
  shared/shared_data/clock_sync.c
"""

import math

# --- constants (from clock_sync.h) -----------------------------------------
CS_DEFAULT_FACTOR_PROC_VAR = 1e-13
CS_DEFAULT_FACTOR_MEAS_VAR = 4e-12
CS_DEFAULT_FACTOR_MEAS_VAR_TS = 1e-13
CS_DEFAULT_RC_ALPHA = 0.30
CS_RATE_WINDOW_SAMPLES = 16
CS_RATE_MIN_SAMPLES = 8
CS_FACTOR_OUTLIER_CFO = 5e-6
CS_FACTOR_OUTLIER_TS = 1e-6
CS_FACTOR_CLAMP = 2e-6
CS_FACTOR_CLAMP_WARMUP = 50e-6
CS_WARMUP_UPDATES = 8
CS_FACTOR_REANCHOR = 1e-9
CS_REF_MAX_AGE_DTU = 3.0e10
CS_SAMPLE_MIN_DTU = 20000
CS_GATE_MIN_INTERVALS = 3
CS_GATE_MAX_REJECT = 8
CS_CFO_TO_FACTOR_DIVISOR = 67108864.0

MASK40 = 0xFFFFFFFFFF


def _median(v):
    """cs_median() — insertion sort, then the middle (average of the two
    middles for an even count).  Sorts a copy."""
    if not v:
        return 0.0
    s = sorted(v)
    n = len(s)
    if n & 1:
        return s[n // 2]
    return 0.5 * (s[n // 2 - 1] + s[n // 2])


def _mad(v, med):
    """cs_mad() — median absolute deviation around `med`."""
    if not v:
        return 0.0
    return _median([abs(x - med) for x in v])


class AnchorClockSync(object):
    """Port of the AnchorClockSync struct + clock_sync_init/_update."""

    def __init__(self, init_factor=1.0, init_offset_dtu=0.0,
                 rc_alpha=None, factor_proc_var=None, factor_meas_var=None):
        self.factor = init_factor if init_factor > 0.0 else 1.0
        self.factor_var = 1e-6
        self.factor_proc_var = (factor_proc_var if (factor_proc_var or 0.0) > 0.0
                                else CS_DEFAULT_FACTOR_PROC_VAR)
        self.factor_meas_var = (factor_meas_var if (factor_meas_var or 0.0) > 0.0
                                else CS_DEFAULT_FACTOR_MEAS_VAR)
        self.factor_meas_var_ts = CS_DEFAULT_FACTOR_MEAS_VAR_TS
        self.offset_dtu = init_offset_dtu
        self.rc_alpha = (rc_alpha if (rc_alpha is not None and 0.0 < rc_alpha <= 1.0)
                         else CS_DEFAULT_RC_ALPHA)

        self.last_remote_tx_ts = 0
        self.last_local_rx_ts = 0
        self.last_update_ms = 0
        self.update_count = 0
        self.outlier_count = 0
        self.quality = 0.0
        self.initialized = True
        self.neighbor_rank = 0

        self.ref_tx = 0
        self.ref_rx = 0

        self.rate_tx = [0] * CS_RATE_WINDOW_SAMPLES
        self.rate_rx = [0] * CS_RATE_WINDOW_SAMPLES
        self.rate_head = 0
        self.rate_samples = 0

        self.innov_abs_avg = 0.0
        self.innov_step_count = 0
        self.innov_step_sign = 0
        self.stable_count = 0
        self.gate_reject_count = 0

        self.outlier_hist = 0
        self.last_cfo_raw = 0

        self.rx_total = 0
        self.rx_ok = 0
        self.freeze_count = 0
        self.dly_fail_count = 0

    # -- rate window ------------------------------------------------------
    def _rate_measure(self, tx_remote, rx_local):
        """cs_rate_measure(): quotient of the two window endpoints."""
        n = self.rate_samples
        if n < CS_RATE_MIN_SAMPLES:
            return 0.0
        if n > CS_RATE_WINDOW_SAMPLES - 1:
            n = CS_RATE_WINDOW_SAMPLES - 1
        oldest = (self.rate_head + CS_RATE_WINDOW_SAMPLES - n) % CS_RATE_WINDOW_SAMPLES
        d_tx = (tx_remote - self.rate_tx[oldest]) & MASK40
        if d_tx == 0:
            return 0.0
        d_rx = rx_local - self.rate_rx[oldest]
        if d_rx <= 0:
            return 0.0
        if d_rx > d_tx * 4:
            return 0.0
        return float(d_rx) / float(d_tx)

    def _rate_push(self, tx_remote, rx_local):
        self.rate_tx[self.rate_head] = tx_remote
        self.rate_rx[self.rate_head] = rx_local
        self.rate_head = (self.rate_head + 1) % CS_RATE_WINDOW_SAMPLES
        if self.rate_samples < CS_RATE_WINDOW_SAMPLES:
            self.rate_samples += 1

    def _gate_check(self, tx_remote, rx_local):
        """cs_gate_check(): candidate interval rate vs. median of the window."""
        n = self.rate_samples
        if n < CS_GATE_MIN_INTERVALS:
            return False
        oldest = (self.rate_head + CS_RATE_WINDOW_SAMPLES - n) % CS_RATE_WINDOW_SAMPLES

        ir = []
        for k in range(0, n - 1):
            i0 = (oldest + k) % CS_RATE_WINDOW_SAMPLES
            i1 = (i0 + 1) % CS_RATE_WINDOW_SAMPLES
            d_tx = (self.rate_tx[i1] - self.rate_tx[i0]) & MASK40
            d_rx = self.rate_rx[i1] - self.rate_rx[i0]
            if d_tx == 0 or d_rx <= 0:
                continue
            if d_rx > d_tx * 4:
                continue
            ir.append(float(d_rx) / float(d_tx))
        if len(ir) < 2:
            return False

        last = (self.rate_head + CS_RATE_WINDOW_SAMPLES - 1) % CS_RATE_WINDOW_SAMPLES
        d_tx = (tx_remote - self.rate_tx[last]) & MASK40
        d_rx = rx_local - self.rate_rx[last]
        if d_tx == 0 or d_rx <= 0:
            return True
        if d_rx > d_tx * 4:
            return True

        med = _median(ir)
        sigma = 1.4826 * _mad(ir, med)
        if sigma < 1e-9:
            sigma = 1e-9

        dev = float(d_rx) - med * float(d_tx)
        tol = 4.0 * sigma * float(d_tx) + float(CS_SAMPLE_MIN_DTU)
        return abs(dev) > tol

    # -- the update --------------------------------------------------------
    def update(self, cfo_raw, rx_local, tx_remote, now_ms, dt_ms_default=50):
        """clock_sync_update().  Returns True when the sample was applied."""
        if not self.initialized:
            return False

        self.rx_total += 1

        dt_ms = dt_ms_default
        if self.last_update_ms != 0 and now_ms >= self.last_update_ms:
            dt_ms = now_ms - self.last_update_ms
        if dt_ms == 0:
            dt_ms = 1

        # 1) sample sanity gate
        gate_fail = self._gate_check(tx_remote, rx_local)
        if gate_fail:
            if self.gate_reject_count < 255:
                self.gate_reject_count += 1
        else:
            self.gate_reject_count = 0

        gate_relaxed = self.gate_reject_count >= CS_GATE_MAX_REJECT
        if gate_relaxed:
            self.rate_head = 0
            self.rate_samples = 0
            self.gate_reject_count = 0
        sample_ok = (not gate_fail) or gate_relaxed

        # 2) rate measurement
        factor_cfo = 1.0 + float(cfo_raw) / CS_CFO_TO_FACTOR_DIVISOR
        factor_ts = 0.0 if gate_fail else self._rate_measure(tx_remote, rx_local)

        from_ts = factor_ts > 0.0
        factor_meas = factor_ts if from_ts else factor_cfo
        meas_var = self.factor_meas_var_ts if from_ts else self.factor_meas_var
        out_thr = CS_FACTOR_OUTLIER_TS if from_ts else CS_FACTOR_OUTLIER_CFO

        # 3) predict
        self.factor_var += self.factor_proc_var * (float(dt_ms) / 1000.0)

        # 4) innovation / outlier / Kalman
        innovation = factor_meas - self.factor
        thr = out_thr
        sigma = 1.2533 * self.innov_abs_avg
        if 4.0 * sigma > thr:
            thr = 4.0 * sigma

        warmup = self.update_count < CS_WARMUP_UPDATES

        big = abs(innovation) > thr
        step_ok = False
        if big:
            sign = 1 if innovation > 0.0 else -1
            if sign == self.innov_step_sign:
                self.innov_step_count += 1
                step_ok = self.innov_step_count >= 2
            else:
                self.innov_step_sign = sign
                self.innov_step_count = 1
        else:
            self.innov_step_count = 0

        outlier = (not sample_ok) or ((not warmup) and (not step_ok) and big)

        if outlier:
            self.outlier_hist = ((self.outlier_hist << 1) | 1) & 0xFFFFFFFF
            self.outlier_count = bin(self.outlier_hist).count("1")
            return False

        clamp = CS_FACTOR_CLAMP_WARMUP if (warmup or step_ok) else CS_FACTOR_CLAMP
        applied = innovation
        if applied > clamp:
            applied = clamp
        if applied < -clamp:
            applied = -clamp

        K = self.factor_var / (self.factor_var + meas_var)
        if K > 1.0:
            K = 1.0
        self.factor += K * applied
        self.factor_var *= (1.0 - K)

        self.innov_abs_avg = 0.9 * self.innov_abs_avg + 0.1 * abs(innovation)

        if not big:
            if self.stable_count < 255:
                self.stable_count += 1
        else:
            self.stable_count = 0

        # 5) RC offset in reference form
        if self.update_count == 0:
            self.ref_tx = tx_remote
            self.ref_rx = rx_local
        d_tx_ref = float((tx_remote - self.ref_tx) & MASK40)
        pred = float(self.ref_rx) + self.factor * d_tx_ref
        # ref_rx is uint64_t in C -> the assignment truncates toward zero.
        self.ref_rx = int(self.ref_rx + self.rc_alpha * (float(rx_local) - pred))
        if d_tx_ref > CS_REF_MAX_AGE_DTU:
            self.ref_rx = int(self.ref_rx + self.factor * d_tx_ref)
            self.ref_tx = tx_remote
        self.offset_dtu = float(self.ref_rx) - self.factor * float(self.ref_tx)

        # 6) bookkeeping
        self.last_remote_tx_ts = tx_remote
        self.last_local_rx_ts = rx_local
        self.last_update_ms = now_ms
        self.update_count += 1
        self.last_cfo_raw = cfo_raw

        if (not gate_fail) or gate_relaxed:
            self._rate_push(tx_remote, rx_local)

        self.outlier_hist = (self.outlier_hist << 1) & 0xFFFFFFFF
        self.outlier_count = bin(self.outlier_hist).count("1")
        self.rx_ok += 1

        # 7) quality
        sigma_ppm = math.sqrt(self.factor_var) * 1.0e6
        q1 = 1.0 - sigma_ppm / 5.0
        q1 = min(max(q1, 0.0), 1.0)
        q2 = max(0.0, 1.0 - (self.outlier_count / 16.0))
        q3 = (self.update_count / 10.0) if self.update_count < 10 else 1.0
        self.quality = q1 * q2 * q3
        return True

    def note_tx_event(self, freeze=0, dly_fail=0):
        if freeze:
            self.freeze_count += 1
        if dly_fail:
            self.dly_fail_count += 1

    def to_global(self, local_dt):
        """clock_sync_to_global() — diagnostic only."""
        if not self.initialized:
            return local_dt
        g = self.factor * float(local_dt) + self.offset_dtu
        if g < 0.0:
            g = 0.0
        return int(g)

    def map_remote_to_local(self, remote_dt):
        """The model the firmware actually uses:
            local(remote) = ref_rx + factor * (remote - ref_tx)
        (identical to to_global(remote) but without the absolute-timestamp
        blow-up, because it is expressed relative to the reference)."""
        d = float((remote_dt - self.ref_tx) & MASK40)
        return self.ref_rx + self.factor * d

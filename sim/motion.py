"""Port of shared/shared_data/tdoa_motion.h (R7-M2 / P0-M1).

The velocity of the tag, fitted from the drift of the TDOA series, and the
lag it makes: the solver is given the MEAN of a window of eight rounds, so
it describes the tag as it was 175 ms ago.  The position is moved forward
to the present with the velocity.

Kept in step with the C header by sim/parity.py (the constants) and
sim/algo_rules.py (the behaviour).
"""
import math

from solver import CM_PER_DTU_F   # cm per DTU, from shared_defines.h

# How many measurements a velocity is fitted from.  The reference carries
# no equation of its own, so three other anchors are the minimum.
MIN_ANCHORS = 4
# The window needs this many samples before its drift says anything.
MIN_SAMPLES = 4
# The ceiling on the speed (cm/s).
MAX_SPEED_CMS = 1000.0
# The residual of the least-squares fit (cm/s) that still means "the model
# describes the data".
MAX_RESID_CMS = 60.0
# The geometry has to separate the two components of the velocity.
MIN_DET_FRAC = 0.05
# The drift is an integer number of DTU, so its quantisation alone is
# 0.29 DTU (0.7 cm) per round -- 5.8 cm/s.  The floor of the noise of
# every drift, even of a perfectly quiet anchor.
DRIFT_QUANT_CMS = 3.0
# The velocity has to be SIGNIFICANT: this many times the speed that the
# noise alone would produce.
SIG_K = 4.0
# One TDMA round (ms) -- DL_TIMESYNC_PERIOD_MS.
ROUND_MS = 50


def age_rounds(n):
    """How old the middle of a window of n samples is, in rounds."""
    if n <= 1:
        return 0.0
    return float(n - 1) * 0.5


def age_ms(n):
    """The same age in milliseconds."""
    return age_rounds(n) * float(ROUND_MS)


def estimate(ax, ay, az, inc_dtu, sig_cm, win_n, px, py, pz):
    """The velocity of the tag, or None.

    ax, ay, az   the coordinates of the anchors in cm; index 0 is the
                 REFERENCE of the TDOA (it carries no equation).
    inc_dtu      the drift of each anchor's TDOA series, in DTU per round.
    sig_cm       the noise of each anchor's TDOA series, in cm.
    win_n        how many samples are in each window.
    px, py, pz   where the tag is.
    """
    n = len(ax)
    if n < MIN_ANCHORS:
        return None

    ux = [0.0] * n
    uy = [0.0] * n
    for k in range(n):
        dx = px - ax[k]
        dy = py - ay[k]
        dz = pz - az[k]
        ln = math.sqrt(dx * dx + dy * dy + dz * dz)
        if ln > 1.0:
            ux[k] = dx / ln
            uy[k] = dy / ln

    saa = sab = sbb = sag = sbg = 0.0
    used = 0
    round_s = ROUND_MS / 1000.0
    for k in range(1, n):
        if win_n[k] < MIN_SAMPLES:
            continue
        a = ux[k] - ux[0]
        b = uy[k] - uy[0]
        g = inc_dtu[k] * CM_PER_DTU_F / round_s
        # the noise of the drift: the mean of (n-1) differences of the
        # series, whose noise is sqrt(2) times the noise of the series
        sd = math.sqrt(2.0) * sig_cm[k] / (win_n[k] - 1)     # cm/round
        q = DRIFT_QUANT_CMS * round_s                          # cm/round
        sg = math.sqrt(sd * sd + q * q) / round_s              # cm/s
        w = 1.0 / (sg * sg)
        saa += w * a * a
        sab += w * a * b
        sbb += w * b * b
        sag += w * a * g
        sbg += w * b * g
        used += 1
    if used < 3:
        return None

    det = saa * sbb - sab * sab
    if not det > 0.0:
        return None
    if det < MIN_DET_FRAC * saa * sbb:
        return None

    vx = (sag * sbb - sab * sbg) / det
    vy = (saa * sbg - sab * sag) / det

    rsum = 0.0
    for k in range(1, n):
        if win_n[k] < MIN_SAMPLES:
            continue
        a = ux[k] - ux[0]
        b = uy[k] - uy[0]
        g = inc_dtu[k] * CM_PER_DTU_F / round_s
        e = a * vx + b * vy - g
        rsum += e * e
    resid = math.sqrt(rsum / float(used))
    if resid > MAX_RESID_CMS:
        return None

    speed = math.sqrt(vx * vx + vy * vy)

    # The velocity has to be SIGNIFICANT: under the hypothesis that the
    # tag does not move, the fit still returns a velocity whose squared
    # length has the expectation tr(S^-1) = (saa+sbb)/det.
    sigma_spd = math.sqrt((saa + sbb) / det)
    if speed < SIG_K * sigma_spd:
        return None

    if speed > MAX_SPEED_CMS:
        sc = MAX_SPEED_CMS / speed
        vx *= sc
        vy *= sc
        speed = MAX_SPEED_CMS

    return {"vx_cm_s": vx, "vy_cm_s": vy, "speed_cm_s": speed,
            "resid_cm_s": resid, "sigma_spd_cm_s": sigma_spd, "n_used": used}

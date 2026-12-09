"""Port of shared/shared_data/tdoa_motion.h (R7-M2 / P0-M1).

The velocity of the tag, fitted from the drift of the TDOA series, and the
lag it makes: the solver is given the MEAN of a window of eight rounds, so
it describes the tag as it was a while ago.  The position is moved forward
to the present with the velocity.

P1-3: the drift is a RATE in cm/s, measured over the time that really
passed between the samples of the window -- the samples are not one per
round (a round can be missed, a sample can be rejected) -- and the age of a
measurement is the distance between its epoch and now.

Kept in step with the C header by sim/parity.py (the constants) and
sim/algo_rules.py (the behaviour).
"""
import math

from solver import CM_PER_DTU_F   # cm per DTU, from shared_defines.h

# How many EQUATIONS a velocity is fitted from.  The reference carries no
# equation of its own, so every other anchor gives one; two would leave
# the fit with no redundancy at all.
MIN_EQUATIONS = 3
# The window needs this many samples before its drift says anything.
MIN_SAMPLES = 4
# The ceiling on the speed (cm/s).  A fit ABOVE it is refused, not scaled
# down: scaling it down would still drag the position by 175 cm.
MAX_SPEED_CMS = 1000.0
# The residual of the least-squares fit (cm/s) that still means "the model
# describes the data".  It is a WEIGHTED residual -- a plain one would let
# one noisy anchor veto a fit that the quiet anchors agree on.
MAX_RESID_CMS = 60.0
# The geometry has to separate the two components of the velocity.
MIN_DET_FRAC = 0.05
# The floor of the noise of every drift, even of a perfectly quiet anchor.
# The drift is a float rate now, so the quantisation of the measurement
# itself is worth about 1.3 cm/s over a 350 ms window; this floor is
# deliberately a little above it.
DRIFT_QUANT_CMS = 3.0
# The velocity has to be SIGNIFICANT: this many times the speed that the
# noise alone would produce.
SIG_K = 4.0
# One TDMA round (ms) -- DL_TIMESYNC_PERIOD_MS.
ROUND_MS = 50


def age_since(epoch_ms, now_ms):
    """How old a measurement of a given epoch is, in milliseconds."""
    age = float(now_ms) - float(epoch_ms)
    if not age > 0.0:
        return 0.0
    return age


def estimate(ax, ay, az, drift_cms, drift_sig_cms, win_n, px, py, pz,
             out=None):
    """The velocity of the tag, or None.

    ax, ay, az   the coordinates of the anchors in cm; index 0 is the
                 REFERENCE of the TDOA (it carries no equation).
    drift_cms    the drift of each anchor's TDOA series, in cm/s.
    drift_sig_cms the noise of that drift, in cm/s.
    win_n        how many samples are in each window.
    px, py, pz   where the tag is.
    out          an optional dict that receives the DIAGNOSTICS of the fit
                 even when the fit is refused: n_used, resid, sigma and
                 the overflow flag -- so that the caller can see WHY it was
                 refused (the same as the C `dl_motion_t`).

    The refusals are the point of this function: a velocity that the
    measurements do not support must not move the position.
    """
    n = len(ax)
    if out is None:
        out = {}
    out.update({"vx_cm_s": 0.0, "vy_cm_s": 0.0, "speed_cm_s": 0.0,
                "resid_cm_s": 0.0, "sigma_spd_cm_s": 0.0, "n_used": 0,
                "overflow": False})

    if n < 2:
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
    wv = [0.0] * n
    used = 0
    for k in range(1, n):
        if win_n[k] < MIN_SAMPLES:
            continue
        a = ux[k] - ux[0]
        b = uy[k] - uy[0]
        g = drift_cms[k]
        # the noise of the drift, and the floor that stands for the
        # quantisation of the measurement itself
        sd = drift_sig_cms[k]
        q = DRIFT_QUANT_CMS
        sg = math.sqrt(sd * sd + q * q)
        w = 1.0 / (sg * sg)
        wv[k] = w
        saa += w * a * a
        sab += w * a * b
        sbb += w * b * b
        sag += w * a * g
        sbg += w * b * g
        used += 1
    if used < MIN_EQUATIONS:
        return None
    # how many equations the fit had -- reported also when the fit is
    # refused, because the caller wants to know why
    out["n_used"] = used

    det = saa * sbb - sab * sab
    if not det > 0.0:
        return None
    if det < MIN_DET_FRAC * saa * sbb:
        return None

    vx = (sag * sbb - sab * sbg) / det
    vy = (saa * sbg - sab * sag) / det
    speed = math.sqrt(vx * vx + vy * vy)

    # A speed that no robot on a warehouse floor reaches means that the
    # FIT is wrong, not that the tag is fast: the flag is raised where the
    # speed is known, and the fit is refused at the end.
    if speed > MAX_SPEED_CMS:
        out["overflow"] = True
        out["speed_cm_s"] = speed

    # The residual is WEIGHTED, with the same weights as the fit: a plain
    # sum of squares would let one noisy anchor veto a fit that the quiet
    # anchors agree on.
    rsum = 0.0
    wsum = 0.0
    for k in range(1, n):
        if win_n[k] < MIN_SAMPLES:
            continue
        a = ux[k] - ux[0]
        b = uy[k] - uy[0]
        g = drift_cms[k]
        e = a * vx + b * vy - g
        rsum += wv[k] * e * e
        wsum += wv[k]
    resid = math.sqrt(rsum / wsum) if wsum > 0.0 else 0.0
    out["resid_cm_s"] = resid
    if resid > MAX_RESID_CMS:
        return None

    # The velocity has to be SIGNIFICANT: under the hypothesis that the
    # tag does not move, the fit still returns a velocity whose squared
    # length has the expectation tr(S^-1) = (saa+sbb)/det.
    sigma_spd = math.sqrt((saa + sbb) / det)
    out["sigma_spd_cm_s"] = sigma_spd
    if speed < SIG_K * sigma_spd:
        return None

    # A speed above the ceiling is refused, whatever the rest of the fit
    # says: scaling it down to the ceiling would still drag the position
    # by (ceiling x the lag) = 175 cm, towards a place the tag never was.
    if out["overflow"]:
        return None

    out.update({"vx_cm_s": vx, "vy_cm_s": vy, "speed_cm_s": speed})
    return out

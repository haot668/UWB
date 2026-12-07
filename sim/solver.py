"""Python port of shared/downlink/tdoa_solver.c.

The port is line-by-line faithful: same guards, same thresholds, same
multi-start, same outlier handling.  It is the ONLY part of the simulator
that must be bit-comparable with the firmware, because it is the part that
decides whether a position is published at all.

Mirrors:
  shared/downlink/tdoa_solver.c
"""

import math

from proto import CM_PER_DTU_F, DL_MAX_ANCHORS

# --- constants copied from tdoa_solver.c ------------------------------------
# R7-M2 / P0-A: the iteration budget.  12 was enough for a WARM start (the
# previous solution is a few centimetres away) and far too few for a COLD
# one: the iteration starts at the centroid of the anchors and converges
# LINEARLY, so it needs roughly 20 iterations to cross a room.  The budget
# only matters when the iteration does NOT settle.
MAX_ITER = 24
CONV_THRESH = 0.10
CONV_DIFF_THRESH = 0.02
SING_THRESH = 1e-6
DAMP_FACTOR = 0.3
DAMP_DIVERGING = 0.15
OUTLIER_THRESH = 3.0
MIN_WEIGHT_KEEP = 0.1
COINCIDENT_CM = 10.0
COND_MIN_RATIO = 0.010
Z_INFO_MIN = 0.02

# --- constants copied from downlink_protocol.h (R7-M) ------------------------
COPLANAR_DZ_CM = 10.0      # DL_TDOA_COPLANAR_DZ_CM
COND_MAX = 1000.0          # DL_TDOA_COND_MAX
STEP_MAX_CM = 30.0         # DL_TDOA_STEP_MAX_CM
BACKTRACKS = 6             # DL_TDOA_BACKTRACKS
# R7-M2 / P0-A: the CEILING of the trust region.  STEP_MAX_CM alone makes a
# cold start physically impossible (30 cm x 12 iterations = 3.6 m of
# travel), so the region grows with the step that was actually taken.
TRUST_MAX_CM = 1000.0      # DL_TDOA_TRUST_MAX_CM
GAIN_SQ = 0.6              # DL_TDOA_3D_GAIN_SQ
# R7-M2 / P1-A: the height's uncertainty.  SIGMA_TDOA_CM is the nominal
# noise of one TDOA measurement -- the yardstick the CRLB needs; the
# threshold SIGMA_Z_MAX_CM is the largest height uncertainty that is
# still worth publishing.
SIGMA_TDOA_CM = 5.0        # DL_TDOA_SIGMA_TDOA_CM
SIGMA_Z_MAX_CM = 40.0      # DL_TDOA_SIGMA_Z_MAX_CM (measured, see the docs)

# R7-M3 / P0-M3: the hysteresis of the height.  The height is a number with
# a state, not a number that is measured every frame: a single frame in
# which the 3D fit is refused used to publish the plane of the anchors and
# the next frame published the measured height again -- a jump of up to
# 1.4 m at 20 Hz on a tag that did not move.
Z_ENTER_FRAMES = 2         # DL_TDOA_Z_ENTER_FRAMES
Z_EXIT_FRAMES = 6          # DL_TDOA_Z_EXIT_FRAMES

# R7-M2 / P0-B: the ABSOLUTE RESIDUAL GATE and the CONVERGENCE FLAG.
#
# The residual of a fit was only bounded from above by the spread of the
# anchors -- the largest distance between two of them, which is metres.  A
# 3D candidate that stood a metre away from the truth and had a residual of
# 142 cm therefore passed every gate there was, and only the gain test
# caught it -- by luck, not by design.
#
# So the residual now has an absolute bound as well:
#     rms <= max(RMS_ABS_MAX_CM, RMS_ABS_SIGMA_K * sigma_model)
# where sigma_model is the noise the MEASUREMENTS carry (the effective
# sigma of the set of noise weights the caller handed in).  The floor of
# 30 cm is six times the nominal noise of one TDOA (5 cm); the 3-sigma
# term lets a genuinely noisy network have the bound it needs.
#
# The gate is applied to the CANDIDATE and BEFORE the gain test.
#
# CONV_STEP_CM is the step under which the iteration counts as having
# stopped: an iteration that runs out of its budget while it is still
# moving has not converged, and that verdict is REPORTED (the NO_CONVERGE
# diagnostic) but it does not refuse the candidate -- see below.
RMS_ABS_MAX_CM = 30.0      # DL_TDOA_RMS_ABS_MAX_CM
RMS_ABS_SIGMA_K = 3.0      # DL_TDOA_RMS_ABS_SIGMA_K
CONV_STEP_CM = 1.0         # DL_TDOA_CONV_STEP_CM

# Why a candidate was refused (DL_TDOA_REJ_*).
REJ_NONE = 0
REJ_RMS = 1
REJ_NOCONV = 2

# The gate belongs to the firmware that has it.  The policies below emulate
# OLDER firmwares for the shadow comparison, and the older ones had
# neither the absolute residual gate nor the convergence flag.
POLICY_ABS_GATE = {
    "legacy": False,
    "r7m":    False,
    "r7m2":   True,
}

# The states of the height (DL_TDOA_ZSTATE_*).
ZSTATE_NONE = 0            # no height has ever been measured
ZSTATE_MEASURED = 1        # the height is measured, frame after frame
ZSTATE_DEGRADED = 2        # it cannot be measured right now: the last
                            # measured one is kept

# What happens when the height is not determined well enough:
#   "flag"      the 3D position AND the 3D height are kept -- the 3D fit is
#               still the better fit -- but the height is NOT published as a
#               measurement (z_valid = 0).  THIS IS WHAT THE FIRMWARE DOES.
#   "reject"    the 3D attempt is refused and the horizontal one takes over
#               (this is what the old cond3 gate did) -- an experiment, not
#               the firmware
#   "invalidate" the 3D position is kept -- x and y are still the best fit
#               -- and the height is pinned to the reference height -- also
#               an experiment only
SIGMA_Z_ACTION = "flag"

# Which gate refuses the 3-D attempt.  It is a property of the POLICY:
#   "none"     the firmware before R7-M -- no gate at all
#   "cond3"    R7-M, the firmware before R7-M2: the ratio between the
#              pivots of the Cholesky factorisation of the 3x3 normal
#              matrix, compared against DL_TDOA_COND_MAX (1000).  It is
#              kept here as the REGRESSION BASELINE of the new criterion.
#   "sigma_z"  R7-M2 / P1-A: the Cramer-Rao bound of the height.  This one
#              is what the firmware does now.
POLICY_GATE = {
    "legacy": "none",
    "r7m":    "cond3",
    "r7m2":   "sigma_z",
}

# The policy that mirrors the firmware AS IT STANDS.  The simulator has
# to default to this one: a simulator that quietly predicts a firmware
# that does not exist yet is worse than no simulator at all.
FIRMWARE_POLICY = "r7m2"

# The solve modes (R7-M) — the same numbers as DL_SOLVE_MODE_*.
SOLVE_MODE_3D = 0
SOLVE_MODE_2D_COPLANAR = 1
SOLVE_MODE_2D_FEW = 2
SOLVE_MODE_2D_FALLBACK = 3

CM_PER_DTU = CM_PER_DTU_F

# --- the solver policy (R7-M) ----------------------------------------------
#
# "r7m"   the current firmware: 3D by default, the horizontal plane only
#          when the geometry does not allow a 3D fit.
# "legacy" the rule the firmware used before R7-M: fewer than five anchors
#          and the height was pinned to the anchor plane, whatever the
#          anchors' heights were.
#
# The policy is a SWITCH so that the two can be run over the same fixed
# scenarios and compared -- the shadow comparison (run.py --shadow).
POLICY = "r7m2"


def set_policy(policy):
    """Select the solver policy.

    "legacy"  the firmware before R7-M (fewer than five anchors -> 2-D)
    "r7m"     the firmware between R7-M and R7-M2: the cond3 gate
    "r7m2"    the firmware as it stands (R7-M2 / P1-A): the sigma_z
              criterion in place of the cond3 gate -- the simulator default
    """
    global POLICY
    if policy not in POLICY_GATE:
        raise ValueError("unknown solver policy: %r" % (policy,))
    POLICY = policy


def policy():
    return POLICY


def gate():
    """Which gate the current policy uses to refuse the 3-D attempt."""
    return POLICY_GATE.get(POLICY, POLICY_GATE[FIRMWARE_POLICY])


class Anchor(object):
    __slots__ = ("id", "x_cm", "y_cm", "z_cm")

    def __init__(self, ident, x_cm, y_cm, z_cm):
        self.id = ident
        self.x_cm = x_cm
        self.y_cm = y_cm
        self.z_cm = z_cm


def _solve_3x3(H, g):
    """Cramer's rule, exactly like solve_3x3() in the C file."""
    a, b, c = H[0]
    d, e, f = H[1]
    gh, i = H[2][0], H[2][1]
    h22 = H[2][2]

    det = a * (e * h22 - f * i) - b * (d * h22 - f * gh) + c * (d * i - e * gh)
    if abs(det) < SING_THRESH:
        return None

    inv = 1.0 / det
    x0 = (g[0] * (e * h22 - f * i)
          + b * (f * g[2] - g[1] * h22)
          + c * (g[1] * i - e * g[2])) * inv
    x1 = (a * (g[1] * h22 - f * g[2])
          + g[0] * (f * gh - d * h22)
          + c * (d * g[2] - g[1] * gh)) * inv
    x2 = (a * (e * g[2] - g[1] * i)
          + b * (g[1] * gh - d * g[2])
          + g[0] * (d * i - e * gh)) * inv
    return [x0, x1, x2]


def _solve_2x2(H, g):
    det = H[0][0] * H[1][1] - H[0][1] * H[1][0]
    if abs(det) < SING_THRESH:
        return None
    inv = 1.0 / det
    return [((g[0] * H[1][1] - H[0][1] * g[1]) * inv,
             (H[0][0] * g[1] - g[0] * H[1][0]) * inv)]


def _cond3_of(H):
    """The spread between the pivots of the Cholesky factorisation of the 3x3
    normal matrix (R7-M).  Mirrors cond3_of() in the C file."""
    d1 = H[0][0]
    if not (d1 > 0.0):
        return 1e30
    l21 = H[1][0] / d1
    l31 = H[2][0] / d1
    d2 = H[1][1] - l21 * l21 * d1
    if not (d2 > 0.0):
        return 1e30
    l32 = (H[2][1] - l31 * l21 * d1) / d2
    d3 = H[2][2] - l31 * l31 * d1 - l32 * l32 * d2
    if not (d3 > 0.0):
        return 1e30
    mx = max(d1, d2, d3)
    mn = min(d1, d2, d3)
    return mx / mn


def _hinv33(Hobs):
    """(H^-1)[3][3] of a 3x3 matrix: the top-left 2x2 minor over the
    determinant.  It is the factor by which the noise of the height is
    amplified: sigma_z = sigma_tdoa * sqrt(this)."""
    a, b, c = Hobs[0]
    d, e, f = Hobs[1]
    gh, i = Hobs[2][0], Hobs[2][1]
    h22 = Hobs[2][2]
    det = a * (e * h22 - f * i) - b * (d * h22 - f * gh) + c * (d * i - e * gh)
    minor = a * e - b * d
    if det <= 0.0 or minor <= 0.0:
        return None
    return minor / det


def _sigma_z_of(Hobs, sumsq, used_count):
    """The uncertainty of the HEIGHT at the published position (R7-M2 /
    P1-A).

    It is the Cramer-Rao bound of the height: sigma_z = sigma * sqrt((H^-1)33)
    where H is the unit-weight observability matrix (the pure geometry) and
    sigma is the noise of one TDOA measurement.

    The noise scale is taken from the residuals of the fit when the system
    has a degree of freedom to spare (three unknowns, so a fit of four or
    more measurements has one), and from the nominal noise of the system
    otherwise -- with exactly three measurements the fit is exactly
    determined and its residual is zero whatever the noise is.
    """
    h33 = _hinv33(Hobs)
    if h33 is None:
        return float("inf")
    sigma = SIGMA_TDOA_CM
    if used_count > 3 and sumsq > 0.0:
        sigma_resid = math.sqrt(sumsq / float(used_count - 3))
        if sigma_resid > sigma:
            sigma = sigma_resid
    return sigma * math.sqrt(h33)


def _gn_eval(anchors, tdoa_cm, n, prior_w, weight, x, y, z):
    """One evaluation of the fit at the position (x, y, z).

    Returns the normal matrix, the gradient, the residuals and the two
    residual scales (plain and weighted).  Mirrors the accumulation block of
    gn_solve() in the C file -- it is a function of its own there so that
    the verdict can be taken at the FINAL position of the iteration and not
    at the position of the last step.
    """
    H = [[0.0] * 3 for _ in range(3)]
    Hobs = [[0.0] * 3 for _ in range(3)]
    g = [0.0, 0.0, 0.0]
    res = [0.0] * DL_MAX_ANCHORS
    rms = 0.0
    weighted_rms = 0.0
    used_count = 0

    r = [0.0] * DL_MAX_ANCHORS
    for k in range(n):
        dx = x - anchors[k].x_cm
        dy = y - anchors[k].y_cm
        dz = z - anchors[k].z_cm
        rk = math.sqrt(dx * dx + dy * dy + dz * dz)
        if rk < 1.0:
            rk = 1.0
        r[k] = rk

    for k in range(1, n):
        if weight[k] < 0.5:
            continue
        pred = r[k] - r[0]
        res[k] = pred - tdoa_cm[k]
        pw = prior_w[k] if prior_w is not None else 1.0
        if not (pw > 0.0):
            pw = 0.0
        if pw <= 0.0:
            weight[k] = 0.0
            continue
        w = weight[k]
        we = w * pw
        rms += res[k] * res[k]
        weighted_rms += (res[k] * res[k]) * w
        used_count += 1

        dx0 = (x - anchors[0].x_cm) / r[0]
        dy0 = (y - anchors[0].y_cm) / r[0]
        dz0 = (z - anchors[0].z_cm) / r[0]
        dxk = (x - anchors[k].x_cm) / r[k]
        dyk = (y - anchors[k].y_cm) / r[k]
        dzk = (z - anchors[k].z_cm) / r[k]

        J0 = dxk - dx0
        J1 = dyk - dy0
        J2 = dzk - dz0

        H[0][0] += J0 * J0 * we
        H[0][1] += J0 * J1 * we
        H[0][2] += J0 * J2 * we
        H[1][1] += J1 * J1 * we
        H[1][2] += J1 * J2 * we
        H[2][2] += J2 * J2 * we
        # The OBSERVABILITY matrix (R7-M2 / P1-A): the same Jacobian rows,
        # but with the OUTLIER weight only -- no noise weight.  It is the
        # pure geometry, so its inverse says how many centimetres of height
        # one centimetre of TDOA noise costs.
        Hobs[0][0] += J0 * J0 * w
        Hobs[0][1] += J0 * J1 * w
        Hobs[0][2] += J0 * J2 * w
        Hobs[1][1] += J1 * J1 * w
        Hobs[1][2] += J1 * J2 * w
        Hobs[2][2] += J2 * J2 * w
        g[0] -= J0 * res[k] * we
        g[1] -= J1 * res[k] * we
        g[2] -= J2 * res[k] * we

    H[1][0] = H[0][1]
    H[2][0] = H[0][2]
    H[2][1] = H[1][2]
    Hobs[1][0] = Hobs[0][1]
    Hobs[2][0] = Hobs[0][2]
    Hobs[2][1] = Hobs[1][2]

    denom = float(used_count - 1) if used_count > 0 else 1.0
    return {
        "H": H, "g": g, "res": res, "Hobs": Hobs,
        "rms": math.sqrt(rms / denom),
        "w_rms": math.sqrt(weighted_rms / denom),
        "used": used_count,
        "sumsq": rms,
    }


def _cap_step(delta, dim, trust):
    """The TRUST REGION: a step may not be longer than its radius.

    R7-M2 / P1-B: the cap is applied to the HORIZONTAL branch as well.
    The horizontal step has no weak vertical direction to blame, but a COLD
    START is a long way from the tag, and the first Gauss-Newton step out
    of the centroid of the anchors can be metres long.
    """
    ln = math.sqrt(sum(d * d for d in delta[:dim]))
    if ln > trust and ln > 0.0:
        sc = trust / ln
        delta = [d * sc for d in delta]
    return delta


def _trust_grow(trust, used):
    """The trust region follows the step that was taken.

    R7-M2 / P0-A: a FIXED radius of 30 cm makes a cold start physically
    impossible -- the iteration begins at the centroid of the anchors, which
    can be 20 m away, and 30 cm x 12 iterations is 3.6 m of travel.  So the
    region grows with the step that was actually taken; near the solution
    the steps are short and the region shrinks back on its own.  The line
    search is what keeps the growing region honest.
    """
    if used * 2.0 > trust:
        trust = used * 2.0
    if trust > TRUST_MAX_CM:
        trust = TRUST_MAX_CM
    return trust


def gn_solve(anchors, tdoa_cm, num_anchors, use_2d, x0, y0, z0, prior_w=None):
    """One Gauss-Newton run.  Returns None on a singular/ill-conditioned fit.

    R7-M: the 3D branch got a TRUST REGION and a BACKTRACKING LINE SEARCH.
    The vertical direction of a TDOA system is weak whenever the anchors
    hang at similar heights -- and a weak direction turns the Gauss-Newton
    step into a wild excursion: the measured iteration jumped from z = 62 cm
    (the right answer) to z = 341, then to -61, then to 1486 cm, and the
    fit got worse at every step.  The step is now capped, and a step that
    does not improve the residual is halved and tried again; a step that
    cannot improve it at all ends the iteration.  The fit therefore never
    gets worse than the seed it started from.
    """
    n = num_anchors
    x, y, z = x0, y0, z0
    weight = [1.0] * DL_MAX_ANCHORS
    prev_rms = 1e9
    diverge_count = 0
    last_step_singular = False
    # R7-M2 / P0-B: the length of the last position update, and whether
    # the iteration stopped because it had nothing left to do.
    last_step = 0.0
    settled = False
    # R7-M2 / P0-A: the radius of the trust region.  It starts at
    # STEP_MAX_CM and grows with the step that was actually taken, so that
    # a cold start can cross the room; near the solution the steps are
    # short and it shrinks back on its own.
    trust = STEP_MAX_CM

    for it in range(MAX_ITER):
        ev = _gn_eval(anchors, tdoa_cm, n, prior_w, weight, x, y, z)
        H = ev["H"]
        g = ev["g"]
        res = ev["res"]
        rms = ev["rms"]
        w_rms = ev["w_rms"]
        used_count = ev["used"]

        # outlier rejection
        if it > 0 and used_count >= 3:
            for k in range(1, n):
                if weight[k] < 0.5:
                    continue
                thresh = OUTLIER_THRESH * w_rms
                if thresh < 1.0:
                    thresh = 1.0
                if abs(res[k]) > thresh:
                    weight[k] *= 0.5
                    if weight[k] < MIN_WEIGHT_KEEP:
                        weight[k] = 0.0

        damp = DAMP_FACTOR
        if rms > prev_rms and it > 0:
            diverge_count += 1
            if diverge_count >= 2:
                damp = DAMP_DIVERGING
        else:
            diverge_count = 0

        if it > 0 and abs(prev_rms - w_rms) < CONV_DIFF_THRESH:
            # the fit stopped moving: the iteration has settled
            settled = True
            break

        if use_2d:
            H2 = [[0.0] * 3 for _ in range(3)]
            for r1 in range(2):
                for c1 in range(2):
                    H2[r1][c1] = H[r1][c1]
            g2 = [g[0], g[1], 0.0]
            det = H2[0][0] * H2[1][1] - H2[0][1] * H2[1][0]
            if abs(det) < SING_THRESH:
                last_step_singular = True
                H2[0][0] += 1e-3
                H2[1][1] += 1e-3
                det = H2[0][0] * H2[1][1] - H2[0][1] * H2[1][0]
            else:
                last_step_singular = False
            inv = 1.0 / det
            dx = (g2[0] * H2[1][1] - H2[0][1] * g2[1]) * inv
            dy = (H2[0][0] * g2[1] - g2[0] * H2[1][0]) * inv
            dx *= damp
            dy *= damp

            # R7-M2 / P1-B: the horizontal branch gets the SAME trust region
            # as the 3D one.  Until now only the 3D branch had it, so a cold
            # start in the horizontal plane could take a step that was metres
            # long -- and the far corner of a grid was hundreds of
            # centimetres off because of it.
            #
            # The line search (the shared helper) is applied ONLY when the
            # cap actually shortened the step: that is, when the iteration
            # is far away and the model wants a big move.  A short step (the
            # iteration is near the minimum) is taken as it is -- the line
            # search would only slow the convergence down, and the measured
            # cost of doing so was a worse tail in the scenarios with
            # inconsistent data (the clock-drift scenario lost 4 % of its
            # RMS error and 14 % of its worst error that way).
            raw_len = math.sqrt(dx * dx + dy * dy)
            delta = _cap_step([dx, dy, 0.0], 2, trust)
            truncated = raw_len > trust

            if not last_step_singular and truncated:
                # backtracking: the step is only taken if it improves the fit
                step_ok = False
                for _bt in range(BACKTRACKS):
                    trial = _gn_eval(anchors, tdoa_cm, n, prior_w, weight,
                                     x + delta[0], y + delta[1], z + delta[2])
                    if trial["w_rms"] <= w_rms:
                        step_ok = True
                        break
                    delta = [d * 0.5 for d in delta]
                if not step_ok:
                    # no step improves the fit -- the iteration is at a local
                    # minimum and must not wander off it
                    settled = True
                    break

            x += delta[0]
            y += delta[1]
            last_step = math.sqrt(delta[0] ** 2 + delta[1] ** 2)
            trust = _trust_grow(trust, last_step)
            if last_step < CONV_THRESH:
                settled = True
                break
        else:
            delta = _solve_3x3([row[:] for row in H], g[:])
            if delta is None:
                return None
            delta = [d * damp for d in delta]

            # trust region: a step may not carry the tag further than the
            # radius of the region (which grows with the step that was
            # actually taken -- R7-M2 / P0-A)
            delta = _cap_step(delta, 3, trust)

            # backtracking: the step is only taken if it improves the fit
            step_ok = False
            for _bt in range(BACKTRACKS):
                trial = _gn_eval(anchors, tdoa_cm, n, prior_w, weight,
                                 x + delta[0], y + delta[1], z + delta[2])
                if trial["w_rms"] <= w_rms:
                    step_ok = True
                    break
                delta = [d * 0.5 for d in delta]
            if not step_ok:
                # no step improves the fit -- the iteration is at a local
                # minimum and must not wander off it
                settled = True
                break

            x += delta[0]
            y += delta[1]
            z += delta[2]
            last_step = math.sqrt(delta[0] ** 2 + delta[1] ** 2 + delta[2] ** 2)
            trust = _trust_grow(trust, last_step)
            if last_step < CONV_THRESH:
                settled = True
                break

        prev_rms = w_rms

    # ── The verdict on the geometry, taken at the FINAL position ──────────
    #
    # The old code judged the matrix of the LAST STEP, which is the matrix
    # of the position BEFORE that step.  A 3D iteration that took a wild
    # step therefore published a position that no verdict had ever been
    # taken on.  The evaluation is repeated here, at the position that is
    # actually published.
    ev = _gn_eval(anchors, tdoa_cm, n, prior_w, weight, x, y, z)
    Hlast = ev["H"]
    tr = Hlast[0][0] + Hlast[1][1] + Hlast[2][2]
    last_z_info = (Hlast[2][2] / tr) if tr > 0.0 else 0.0

    tr2 = Hlast[0][0] + Hlast[1][1]
    det = Hlast[0][0] * Hlast[1][1] - Hlast[0][1] * Hlast[1][0]
    disc = tr2 * tr2 - 4.0 * det
    if disc < 0.0:
        disc = 0.0
    lmin = 0.5 * (tr2 - math.sqrt(disc))
    cond_ratio = (lmin / tr2) if tr2 > 1e-12 else 0.0

    if last_step_singular:
        return None
    if cond_ratio < COND_MIN_RATIO:
        return None
    # R7-M: the 3D attempt is refused when the whole matrix is badly
    # conditioned.  The horizontal attempt takes over.
    cond3 = _cond3_of(Hlast)
    # R7-M2 / P1-A: the height is judged by its OWN uncertainty.  cond3 is
    # the ratio between the pivots of the Cholesky factorisation, which
    # says nothing about the height: it is the product of the horizontal
    # information and the VERTICAL IGNORANCE, so it is LARGEST exactly
    # where the horizontal geometry is best -- the room centre -- and
    # smallest at the edges.  The gate therefore refused the best
    # positions and accepted the worst ones.
    #
    # The Cramer-Rao bound of the height is the physical quantity:
    #   sigma_z = sigma_tdoa * sqrt((H^-1)33)
    # It is the same for every topology and it means what it says: the
    # height is published only when it is known to better than
    # SIGMA_Z_MAX_CM.
    sigma_z = 0.0
    z_too_uncertain = False
    if not use_2d:
        sigma_z = _sigma_z_of(ev["Hobs"], ev["sumsq"], ev["used"])
        if sigma_z == float("inf"):
            # The vertical direction is not determined at all: the 3D
            # attempt is DEGENERATE and the horizontal one takes over.
            # This is the only case in which the sigma_z criterion ends
            # the attempt (mirrors sigma_z_of() >= 1e29 in the C file).
            return None
        z_too_uncertain = (sigma_z > SIGMA_Z_MAX_CM)
    if not use_2d:
        g = gate()
        if g == "cond3":
            if cond3 > COND_MAX:
                return None
        elif g == "sigma_z":
            # The criterion does NOT refuse the 3D attempt: an uncertain
            # height does not make the fit worse.  It decides whether the
            # HEIGHT may be published (see tdoa_solve_seeded_w below).
            # "reject" is an experiment, not the firmware.
            if z_too_uncertain and SIGMA_Z_ACTION == "reject":
                return None

    clean = 0
    for k in range(1, n):
        if weight[k] >= 0.999:
            clean += 1

    return {
        "x": x, "y": y, "z": z, "rms": ev["w_rms"],
        "n_used": clean, "z_info": last_z_info, "cond3": cond3,
        "sigma_z": sigma_z, "z_too_uncertain": z_too_uncertain,
        # R7-M2 / P0-B: the CONVERGENCE verdict.  The iteration converged
        # when it stopped because it had nothing left to do (the step became
        # negligible, the residual stopped moving, or it stood on a local
        # minimum); it did NOT converge when it ran out of its twelve
        # iterations while it was still moving.
        "converged": bool(settled or last_step < CONV_STEP_CM),
    }


def _z_result_usable(try_2d, z_info):
    if try_2d:
        return True
    return z_info >= Z_INFO_MIN


PRIOR_W_MIN = 0.05
PRIOR_W_MAX = 20.0


def _normalise_prior(prior_weight, n):
    prior_n = [1.0] * DL_MAX_ANCHORS
    if prior_weight is None:
        return prior_n
    total = 0.0
    cnt = 0
    for k in range(1, n):
        w = prior_weight[k]
        if not (w > 0.0):
            w = 0.0
        prior_n[k] = w
        if w > 0.0:
            total += w
            cnt += 1
    if cnt > 0 and total > 0.0:
        mean = total / cnt
        for k in range(1, n):
            if prior_n[k] <= 0.0:
                continue
            w = prior_n[k] / mean
            if w < PRIOR_W_MIN:
                w = PRIOR_W_MIN
            if w > PRIOR_W_MAX:
                w = PRIOR_W_MAX
            prior_n[k] = w
    else:
        for k in range(1, n):
            prior_n[k] = 0.0
    return prior_n


def tdoa_solve_seeded(anchors, toa_dtu, num_anchors, seed=None):
    """Unweighted entry point (mirrors tdoa_solve_seeded() in C)."""
    return tdoa_solve_seeded_w(anchors, toa_dtu, num_anchors, seed, None)


def tdoa_solve_seeded_w(anchors, toa_dtu, num_anchors, seed=None, prior_weight=None):
    """Returns (result_dict, status) where status is 1 (3D), 0 (2D), -1, -2.

    `seed` is a dict {"x_cm","y_cm","z_cm","valid"} — the caller's seed.
    """
    n = num_anchors
    tdoa_cm = [0.0] * DL_MAX_ANCHORS
    prior_n = _normalise_prior(prior_weight, n)

    seed_x = seed_y = seed_z = 0.0
    seed_valid = False
    if seed:
        seed_x = seed["x_cm"]
        seed_y = seed["y_cm"]
        seed_z = seed["z_cm"]
        seed_valid = bool(seed.get("valid", False))

    if n < 3:
        return None, -2

    ref = toa_dtu[0]
    for k in range(1, n):
        diff = toa_dtu[k] - ref
        tdoa_cm[k] = float(diff) * CM_PER_DTU

    sx = sy = sz = 0.0
    for k in range(n):
        sx += anchors[k].x_cm
        sy += anchors[k].y_cm
        sz += anchors[k].z_cm
    cx, cy, cz = sx / n, sy / n, sz / n

    # distinct positions
    n_distinct = 0
    for k in range(n):
        dup = False
        for j in range(k):
            dx = anchors[k].x_cm - anchors[j].x_cm
            dy = anchors[k].y_cm - anchors[j].y_cm
            dz = anchors[k].z_cm - anchors[j].z_cm
            if dx * dx + dy * dy + dz * dz < COINCIDENT_CM * COINCIDENT_CM:
                dup = True
                break
        if not dup:
            n_distinct += 1
    if n_distinct < 3:
        return None, -1
    use_2d = 1 if n_distinct < 4 else 0
    few_anchors = use_2d

    spread = 0.0
    for k in range(n):
        for j in range(k + 1, n):
            dx = anchors[k].x_cm - anchors[j].x_cm
            dy = anchors[k].y_cm - anchors[j].y_cm
            dz = anchors[k].z_cm - anchors[j].z_cm
            d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if d > spread:
                spread = d

    # R7-M: 3D by default.  The rule the firmware used before ("fewer than
    # five anchors -> the horizontal plane") threw the height away in every
    # network of four anchors, and the deployment hangs the anchors at
    # DIFFERENT heights -- so the height is real information there.
    #
    # What is left of the old rule is the geometric necessity (a 3D fit
    # needs four distinct anchors, see above) and the coplanarity: anchors
    # that all stand at the same height cannot observe the height at all,
    # so there the height is CONSTRAINED to their plane.
    coplanar = False
    dz_spread = 0.0
    zmin = zmax = anchors[0].z_cm
    for k in range(1, n):
        az = anchors[k].z_cm
        if az < zmin:
            zmin = az
        if az > zmax:
            zmax = az
    dz_spread = zmax - zmin
    coplanar = dz_spread < COPLANAR_DZ_CM
    if POLICY == "legacy":
        if n < 5:
            use_2d = 1
    elif coplanar:
        use_2d = 1

    # ── The multi-start ──────────────────────────────────────────────────
    #
    # Two starts per branch: the previous solution and the centroid of the
    # anchors.  The start with the smaller residual wins.
    #
    # R7-M2 / P0-B: the ABSOLUTE RESIDUAL GATE and the CONVERGENCE VERDICT.
    # The gate is applied to the CANDIDATE, before the gain test: a 3D
    # candidate that does not fit the data is not compared with the
    # horizontal reference at all, it is thrown away -- and the horizontal
    # attempt takes over.
    abs_gate = POLICY_ABS_GATE.get(POLICY, True)

    # The noise the MEASUREMENTS carry, and the bound of the residual that
    # follows from it.  The weights are 1/sigma^2, so the effective sigma
    # of the set is sqrt(count / sum) -- the same number the tag computes
    # for its quality score.  With no noise information at all the nominal
    # noise of one TDOA is used instead.
    sigma_model = SIGMA_TDOA_CM
    if prior_weight is not None:
        wsum = 0.0
        wcnt = 0
        for k in range(1, n):
            w = prior_weight[k]
            if not (w > 0.0):
                continue
            wsum += w
            wcnt += 1
        if wcnt > 0 and wsum > 0.0:
            sigma_model = math.sqrt(float(wcnt) / wsum)
    rms_limit = RMS_ABS_MAX_CM
    if RMS_ABS_SIGMA_K * sigma_model > rms_limit:
        rms_limit = RMS_ABS_SIGMA_K * sigma_model

    def _attempt(try_2d):
        best = None
        starts = []
        if seed_valid:
            # In the horizontal solve the height is FIXED at the anchor
            # plane, so it is seeded with cz and not with the previous
            # height: the residuals and the reported height then agree.
            starts.append((seed_x, seed_y, cz if try_2d else seed_z))
        starts.append((cx, cy, cz))
        for (sx, sy, sz) in starts:
            r = gn_solve(anchors, tdoa_cm, n, try_2d, sx, sy, sz, prior_n)
            if r is None:
                continue
            if not _z_result_usable(try_2d, r["z_info"]):
                continue
            if best is None or r["rms"] < best["rms"]:
                best = r
        if best is None:
            return None, REJ_NONE, 0.0
        # the ABSOLUTE RESIDUAL GATE: a candidate whose residual is metres
        # is the aftermath of a failed iteration, whatever its geometry says.
        # It is applied to the 3D candidate ONLY: the horizontal fit has the
        # height FIXED at the plane of the anchors, so its residual carries
        # the height error of the tag -- tens of centimetres even for a
        # perfectly good position.
        if abs_gate and not try_2d:
            if not (best["rms"] <= rms_limit):
                return None, REJ_RMS, best["rms"]
        return best, REJ_NONE, 0.0

    used_2d = True
    best = None
    rej2 = REJ_NONE
    rej3 = REJ_NONE
    rej3_rms = 0.0
    r3 = None
    r2 = None
    if use_2d:
        # coplanar anchors, or too few of them for a 3D fit
        best, rej2, _ = _attempt(1)
    elif POLICY == "legacy":
        # the rule of before R7-M: the 3D attempt first, the horizontal one
        # only when the 3D one could not produce an answer
        best, rej3, rej3_rms = _attempt(0)
        used_2d = False
        if best is None:
            best, rej2, _ = _attempt(1)
            used_2d = True
    else:
        # R7-M: the 3D attempt AND the horizontal reference are both run.
        # The height is only published when the 3D fit explains the data
        # clearly better than the "the height is the plane of the anchors"
        # hypothesis -- otherwise the height was not observed, it was
        # assumed, and the assumption is published as a fallback.
        r3, rej3, rej3_rms = _attempt(0)
        r2, rej2, _ = _attempt(1)
        if r3 is not None and r2 is not None:
            if r3["rms"] * r3["rms"] <= GAIN_SQ * r2["rms"] * r2["rms"] + 0.25:
                best = r3
                used_2d = False
            else:
                best = r2
                used_2d = True
        elif r3 is not None:
            best = r3
            used_2d = False
        else:
            best = r2
            used_2d = True

    if best is None:
        return None, -1

    # R7-M2 / P0-B: the diagnostic of the frame -- a candidate of this frame
    # came out of an iteration that had not converged.
    no_converge = 0
    if abs_gate:
        if r3 is not None and not r3["converged"]:
            no_converge = 1
        if best is not None and not best["converged"]:
            no_converge = 1

    bx, by, bz, br, bn = best["x"], best["y"], best["z"], best["rms"], best["n_used"]
    if not (br >= 0.0) or not (br <= spread):
        return None, -1

    z_valid = 0 if used_2d else 1
    z = cz if used_2d else bz
    # R7-M2 / P1-A: the height can be determined and still be worthless.
    # When its uncertainty is larger than the threshold, the height is not
    # published -- but the 3D POSITION and the 3D HEIGHT are both kept,
    # because the 3D fit is still the better fit; only the flag that says
    # "this height was measured" is taken away.
    if (z_valid and best.get("z_too_uncertain")
            and gate() == "sigma_z"):
        z_valid = 0
        if SIGMA_Z_ACTION == "invalidate":
            z = cz

    # Which branch produced the answer (R7-M).
    if not used_2d:
        mode = SOLVE_MODE_3D
    elif not use_2d:
        mode = SOLVE_MODE_2D_FALLBACK
    elif few_anchors:
        mode = SOLVE_MODE_2D_FEW
    elif coplanar:
        mode = SOLVE_MODE_2D_COPLANAR
    else:
        # Only reachable under the "legacy" policy: the height was thrown
        # away by the old "fewer than five anchors" rule.
        mode = SOLVE_MODE_2D_FALLBACK

    return {
        "x_cm": bx, "y_cm": by, "z_cm": z,
        "rms": br, "n_inlier": bn,
        "seed": {"x_cm": bx, "y_cm": by, "z_cm": bz, "valid": True},
        "z_valid": z_valid,
        # 1 when the solver was forced into 2D: z is then pinned to the
        # anchor centroid (cz) and is NOT observable
        "used_2d": (1 if used_2d else 0),
        "n_distinct": n_distinct,
        "mode": mode,
        "dz_spread": dz_spread,
        "coplanar": (1 if coplanar else 0),
        # R7-M2 / P1-A: the uncertainty of the height at the published
        # position (cm), and whether it was too large to be published.
        "sigma_z": best.get("sigma_z", 0.0),
        "z_too_uncertain": (1 if best.get("z_too_uncertain") else 0),
        # R7-M2 / P0-B: the diagnostic of the frame.
        "no_converge": no_converge,
        "rms_limit": rms_limit,
        # R7-M2 / P0-B: WHY the 3D candidate was refused and how big its
        # residual was (0 when it was not refused).
        "rej3": (rej3 if r3 is None else REJ_NONE),
        "rej3_rms_cm": (rej3_rms if r3 is None else 0.0),
    }, (1 if z_valid else 0)


_GLOBAL_SEED = {"x_cm": 0.0, "y_cm": 0.0, "z_cm": 0.0, "valid": False}


class Track(object):
    """The state of the height of ONE network -- the mirror of
    dl_tdoa_track_t.

    It belongs to the caller (one per zone, next to the seed): the height
    is a property of the network, not of the solver.
    """

    def __init__(self):
        self.state = ZSTATE_NONE
        self.good_run = 0
        self.bad_run = 0
        self.z_hold_cm = 0.0
        self.z_hold_valid = False
        self.mode = SOLVE_MODE_3D


def tdoa_solve_tracked(anchors, toa_dtu, num_anchors, seed=None,
                       prior_weight=None, track=None):
    """The solve WITH the state of the height (R7-M3 / P0-M3).

    The plain solve is a function of one frame.  This one keeps the last
    MEASURED height and holds it over the frames that cannot measure one,
    so the published height does not jump when the 3D fit is refused for a
    frame -- and the mode of the frame does not flicker either (the grace
    period of the hysteresis).

    Returns (result_dict, status) like tdoa_solve_seeded_w; the status is
    0 on success (the tracked solve always succeeds when the plain one
    does) and the negative codes of the plain solve otherwise.
    """
    res, status = tdoa_solve_seeded_w(anchors, toa_dtu, num_anchors,
                                      seed, prior_weight)
    if res is None:
        return None, status
    if track is None:
        track = Track()

    mode = res["mode"]
    sigma_z = res.get("sigma_z", 0.0)
    three_d = (mode == SOLVE_MODE_3D)
    measurable = bool(three_d and sigma_z <= SIGMA_Z_MAX_CM)

    if measurable:
        track.good_run = min(track.good_run + 1, 255)
        track.bad_run = 0
    else:
        track.bad_run = min(track.bad_run + 1, 255)
        track.good_run = 0

    out = dict(res)
    out["raw_mode"] = mode
    out["z_held"] = 0
    out["z_reference"] = 0
    out["z_uncertain"] = 0
    out["grace"] = 0

    if measurable:
        if (track.z_hold_valid
                and track.state != ZSTATE_MEASURED
                and track.good_run < Z_ENTER_FRAMES):
            # DEGRADED and this is the first good frame: one good frame is
            # not a confirmation, so the height measured before is kept.
            out["z_cm"] = track.z_hold_cm
            out["z_valid"] = 0
            out["z_held"] = 1
        else:
            track.state = ZSTATE_MEASURED
            track.z_hold_cm = res["z_cm"]
            track.z_hold_valid = True
            out["z_cm"] = res["z_cm"]
            out["z_valid"] = 1
    else:
        if (track.state == ZSTATE_MEASURED
                and track.bad_run >= Z_EXIT_FRAMES):
            track.state = ZSTATE_DEGRADED
        if track.z_hold_valid:
            # The height was measured a moment ago and this frame cannot
            # measure it: keep the measured height.  This is the frame that
            # used to jump to the plane of the anchors.
            out["z_cm"] = track.z_hold_cm
            out["z_valid"] = 0
            out["z_held"] = 1
            if three_d:
                # The 3D fit DID run, but its own height was too uncertain
                # to be published.
                out["z_uncertain"] = 1
        elif three_d:
            # (R7-M2 / P1-A) the 3D fit ran and its height is too
            # uncertain: there is no measured height to hold.
            out["z_valid"] = 0
            out["z_uncertain"] = 1
        else:
            # No height has ever been measured: the plane of the anchors is
            # the honest answer.
            out["z_valid"] = 0
            out["z_reference"] = 1

        # The grace period: the 3D fit was refused (the gain test), but the
        # state has not flipped yet, so the frame is still reported as a 3D
        # one -- with the height flagged as HELD.
        if (mode == SOLVE_MODE_2D_FALLBACK
                and track.state == ZSTATE_MEASURED):
            out["mode"] = SOLVE_MODE_3D
            out["grace"] = 1

    track.mode = out["mode"]
    return out, 0


def tdoa_solve(anchors, toa_dtu, num_anchors):
    global _GLOBAL_SEED
    res, status = tdoa_solve_seeded(anchors, toa_dtu, num_anchors, _GLOBAL_SEED)
    if res is not None:
        _GLOBAL_SEED = res["seed"]
    return res, status

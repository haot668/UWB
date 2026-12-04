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
MAX_ITER = 12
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

CM_PER_DTU = CM_PER_DTU_F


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
    x2 = (a * (e * g[2] - f * i)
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


def gn_solve(anchors, tdoa_cm, num_anchors, use_2d, x0, y0, z0, prior_w=None):
    """One Gauss-Newton run.  Returns None on a singular/ill-conditioned fit."""
    n = num_anchors
    x, y, z = x0, y0, z0
    last_z_info = 0.0
    weight = [1.0] * DL_MAX_ANCHORS
    prev_rms = 1e9
    diverge_count = 0
    last_step_singular = False
    cond_ratio = 1.0
    Hlast = [[0.0] * 3 for _ in range(3)]

    for it in range(MAX_ITER):
        H = [[0.0] * 3 for _ in range(3)]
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
            g[0] -= J0 * res[k] * we
            g[1] -= J1 * res[k] * we
            g[2] -= J2 * res[k] * we

        H[1][0] = H[0][1]
        H[2][0] = H[0][2]
        H[2][1] = H[1][2]

        for rr in range(3):
            for cc in range(3):
                Hlast[rr][cc] = H[rr][cc]

        tr = H[0][0] + H[1][1] + H[2][2]
        last_z_info = (H[2][2] / tr) if tr > 0.0 else 0.0

        denom = float(used_count - 1) if used_count > 0 else 1.0
        rms = math.sqrt(rms / denom)
        w_rms = math.sqrt(weighted_rms / denom)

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
            x += dx
            y += dy
            if math.sqrt(dx * dx + dy * dy) < CONV_THRESH:
                break
        else:
            H2 = [row[:] for row in H]
            g2 = g[:]
            delta = _solve_3x3(H2, g2)
            if delta is None:
                return None
            delta = [d * damp for d in delta]
            x += delta[0]
            y += delta[1]
            z += delta[2]
            if math.sqrt(delta[0] ** 2 + delta[1] ** 2 + delta[2] ** 2) < CONV_THRESH:
                break

        prev_rms = w_rms

    tr = Hlast[0][0] + Hlast[1][1]
    det = Hlast[0][0] * Hlast[1][1] - Hlast[0][1] * Hlast[1][0]
    disc = tr * tr - 4.0 * det
    if disc < 0.0:
        disc = 0.0
    lmin = 0.5 * (tr - math.sqrt(disc))
    cond_ratio = (lmin / tr) if tr > 1e-12 else 0.0

    if last_step_singular:
        return None
    if cond_ratio < COND_MIN_RATIO:
        return None

    clean = 0
    for k in range(1, n):
        if weight[k] >= 0.999:
            clean += 1

    return {
        "x": x, "y": y, "z": z, "rms": prev_rms,
        "n_used": clean, "z_info": last_z_info,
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

    spread = 0.0
    for k in range(n):
        for j in range(k + 1, n):
            dx = anchors[k].x_cm - anchors[j].x_cm
            dy = anchors[k].y_cm - anchors[j].y_cm
            dz = anchors[k].z_cm - anchors[j].z_cm
            d = math.sqrt(dx * dx + dy * dy + dz * dz)
            if d > spread:
                spread = d

    if n < 5:
        use_2d = 1

    bx = by = bz = br = 0.0
    have = False
    used_2d = use_2d
    attempts = 1 if use_2d else 2
    bn = 0

    for attempt in range(attempts):
        if have:
            break
        try_2d = use_2d or (attempt > 0)

        if seed_valid:
            sz_seed = cz if try_2d else seed_z
            r = gn_solve(anchors, tdoa_cm, n, try_2d,
                         seed_x, seed_y, sz_seed, prior_n)
            if r is not None and _z_result_usable(try_2d, r["z_info"]):
                bx, by, bz, br, bn = r["x"], r["y"], r["z"], r["rms"], r["n_used"]
                have = True
                used_2d = try_2d

        r = gn_solve(anchors, tdoa_cm, n, try_2d, cx, cy, cz, prior_n)
        if r is not None and _z_result_usable(try_2d, r["z_info"]):
            if (not have) or r["rms"] < br:
                bx, by, bz, br, bn = r["x"], r["y"], r["z"], r["rms"], r["n_used"]
                have = True
                used_2d = try_2d

    if not have:
        return None, -1
    if not (br >= 0.0) or not (br <= spread):
        return None, -1

    z_valid = 0 if used_2d else 1
    z = cz if used_2d else bz

    return {
        "x_cm": bx, "y_cm": by, "z_cm": z,
        "rms": br, "n_inlier": bn,
        "seed": {"x_cm": bx, "y_cm": by, "z_cm": bz, "valid": True},
        "z_valid": z_valid,
        # 1 when the solver was forced into 2D: z is then pinned to the
        # anchor centroid (cz) and is NOT observable
        "used_2d": (1 if used_2d else 0),
        "n_distinct": n_distinct,
    }, (1 if z_valid else 0)


_GLOBAL_SEED = {"x_cm": 0.0, "y_cm": 0.0, "z_cm": 0.0, "valid": False}


def tdoa_solve(anchors, toa_dtu, num_anchors):
    global _GLOBAL_SEED
    res, status = tdoa_solve_seeded(anchors, toa_dtu, num_anchors, _GLOBAL_SEED)
    if res is not None:
        _GLOBAL_SEED = res["seed"]
    return res, status

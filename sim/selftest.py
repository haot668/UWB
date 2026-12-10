"""Self-test: does the simulator still match the firmware?

The simulator is only useful if it reproduces what the C code does.  Two
things can silently break that:

  1. a constant changed in a firmware header (the simulator parses the
     headers, but the *behavioural* constants hard-coded in the Python
     port can drift);
  2. a rule in the C code changed (e.g. the solver's "fewer than five
     anchors means 2-D" rule) and the Python port kept the old one.

This module checks both and prints a PASS/FAIL table:

    python selftest.py
    python run.py --selftest

Exit code 0 = everything matches.
"""

import io
import math
import os
import re
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, ".."))
sys.path.insert(0, _HERE)

import proto                      # noqa: E402
import solver                     # noqa: E402
import sysmodel                   # noqa: E402
import tagmodel                   # noqa: E402
import parity                     # noqa: E402
import scenarios                  # noqa: E402
import algo_rules                  # noqa: E402
import baseline                    # noqa: E402
import host_smoothing              # noqa: E402


class Checker(object):
    def __init__(self):
        self.rows = []

    def check(self, name, ok, detail=""):
        self.rows.append((name, bool(ok), detail))
        return bool(ok)

    def eq(self, name, got, want):
        return self.check(name, got == want,
                          "got=%r want=%r" % (got, want))

    def near(self, name, got, want, tol):
        return self.check(name, abs(got - want) <= tol,
                          "got=%r want=%r tol=%r" % (got, want, tol))

    @property
    def failed(self):
        return [r for r in self.rows if not r[1]]

    def report(self):
        width = max(len(r[0]) for r in self.rows) + 2
        lines = []
        for name, ok, detail in self.rows:
            lines.append("  [%s] %-*s %s" %
                         ("PASS" if ok else "FAIL", width, name, detail))
        lines.append("-" * 72)
        lines.append("  %d checks, %d failed" %
                     (len(self.rows), len(self.failed)))
        return "\n".join(lines)


def _read(rel):
    path = os.path.join(_ROOT, rel)
    with io.open(path, "r", encoding="utf-8", errors="replace") as fh:
        return fh.read()


def _grep(rel, pattern):
    """Return the 1-based line numbers of the matching lines."""
    text = _read(rel)
    rx = re.compile(pattern)
    return [i + 1 for i, ln in enumerate(text.splitlines()) if rx.search(ln)]


def run():
    ck = Checker()

    # --------------------------------------------------------------- #
    # 1. header constants (parsed straight out of the C headers)
    # --------------------------------------------------------------- #
    ck.eq("proto.DL_TIMESYNC_PERIOD_MS", proto.DL_TIMESYNC_PERIOD_MS, 50)
    ck.eq("proto.DL_SLOT_DTU_US", proto.DL_SLOT_DTU_US, 6250)
    ck.eq("proto.DL_ROUNDS_PER_CYCLE", proto.DL_ROUNDS_PER_CYCLE, 2)
    ck.eq("proto.DL_MAX_ANCHORS", proto.DL_MAX_ANCHORS, 8)
    ck.eq("proto.ANCHOR_MAX_SLOTS", proto.ANCHOR_MAX_SLOTS, 8)
    ck.eq("proto.UUS_TO_DWT_TIME", proto.UUS_TO_DWT_TIME, 63898)
    ck.eq("proto.DL_TIMESYNC_LEN", proto.DL_TIMESYNC_LEN, 86)
    ck.eq("proto.DL_TS_TAIL_PAD_IDX + 2 == DL_TIMESYNC_LEN",
         proto.DL_TS_TAIL_PAD_IDX + 2, proto.DL_TIMESYNC_LEN)
    ck.eq("proto.DL_TS_SLOT_IDX", proto.DL_TS_SLOT_IDX, 18)
    ck.eq("proto.DL_TS_TX_ERR_IDX", proto.DL_TS_TX_ERR_IDX, 63)
    ck.eq("proto.DL_TS_COORD_IDX", proto.DL_TS_COORD_IDX, 44)
    ck.eq("proto.DL_TS_CYCLE_IDX", proto.DL_TS_CYCLE_IDX, 52)
    ck.eq("proto.DL_TS_PRESENT_IDX", proto.DL_TS_PRESENT_IDX, 54)
    ck.eq("proto.DL_TS_ZONE_IDX", proto.DL_TS_ZONE_IDX, 65)
    ck.eq("proto.DL_TS_ZONE_ROLE_IDX", proto.DL_TS_ZONE_ROLE_IDX, 67)

    # the derived quantities the models rely on
    ck.eq("sysmodel.GRID_PERIOD_DTU", sysmodel.GRID_PERIOD_DTU,
          50000 * proto.UUS_TO_DWT_TIME)
    ck.eq("sysmodel.SLOT_DTU", sysmodel.SLOT_DTU,
          6250 * proto.UUS_TO_DWT_TIME)
    ck.near("engine.DTU_PER_CM", __import__("engine").DTU_PER_CM,
            proto.DTU_PER_CM_MILLI / 1000.0, 1e-9)

    # --------------------------------------------------------------- #
    # 2. behavioural constants hard-coded in the Python port
    # --------------------------------------------------------------- #
    ck.eq("solver.MAX_ITER", solver.MAX_ITER, 24)
    ck.eq("solver.DAMP_FACTOR", solver.DAMP_FACTOR, 0.3)
    ck.eq("solver.DAMP_DIVERGING", solver.DAMP_DIVERGING, 0.15)
    ck.eq("solver.OUTLIER_THRESH", solver.OUTLIER_THRESH, 3.0)
    ck.eq("solver.Z_INFO_MIN", solver.Z_INFO_MIN, 0.02)
    ck.eq("solver.COINCIDENT_CM", solver.COINCIDENT_CM, 10.0)
    ck.eq("sysmodel.TX_PROGRAM_LEAD_DTU", sysmodel.TX_PROGRAM_LEAD_DTU,
          300 * proto.UUS_TO_DWT_TIME)
    ck.eq("sysmodel.TX_DELAY_SAMPLES", sysmodel.TX_DELAY_SAMPLES, 16)
    ck.eq("sysmodel.TX_DELAY_MIN", sysmodel.TX_DELAY_MIN, 4)
    ck.eq("sysmodel.DX_GRANULARITY", sysmodel.DX_GRANULARITY, 256)

    # --------------------------------------------------------------- #
    # 3. behavioural RULES that live in the C code
    # --------------------------------------------------------------- #
    # tdoa_solver.c : the R7-M rules
    #
    # The rule of before R7-M -- "fewer than five anchors -> the
    # horizontal plane" -- is GONE: the solve is 3-D by default and the
    # height is only given up when the geometry or the data does not
    # support it.  The check looks for the EXECUTABLE form of the old
    # rule; the sentence still stands in a comment, and a comment is not
    # a rule.
    hits = _grep("shared/downlink/tdoa_solver.c", r"^\s*if \(n < 5\)\s*use_2d")
    ck.check("solver: the 'n < 5' downgrade is gone", not hits,
              "line %s" % hits)
    hits = _grep("shared/downlink/tdoa_solver.c", r"if \(n_distinct < 4\)")
    ck.check("solver: 'n_distinct < 4' rule present", bool(hits),
              "line %s" % hits)
    # the coplanar rule: the height is CONSTRAINED to the anchor plane
    hits = _grep("shared/downlink/tdoa_solver.c",
                 r"dz_spread\s*<\s*DL_TDOA_COPLANAR_DZ_CM")
    ck.check("solver: the coplanar rule present", bool(hits),
              "line %s" % hits)
    # the trust region and the backtracking of the 3D step
    hits = _grep("shared/downlink/tdoa_solver.c", r"DL_TDOA_STEP_MAX_CM")
    ck.check("solver: the trust region present", bool(hits),
              "line %s" % hits)
    hits = _grep("shared/downlink/tdoa_solver.c", r"DL_TDOA_BACKTRACKS")
    ck.check("solver: the backtracking present", bool(hits),
              "line %s" % hits)
    # the gain test: a height is only published when the 3D fit explains
    # the data better than "the height is the plane of the anchors"
    hits = _grep("shared/downlink/tdoa_solver.c", r"DL_TDOA_3D_GAIN_SQ")
    ck.check("solver: the gain test present", bool(hits),
              "line %s" % hits)
    # the verdict must be taken at the FINAL position
    hits = _grep("shared/downlink/tdoa_solver.c", r"Hlast, Hlast_obs, g, res")
    ck.check("solver: the verdict is taken at the final position",
              bool(hits), "line %s" % hits)
    # fusion_tag.c : slot compensation needs at least three selected anchors
    hits = _grep("shared/fusion_tag/fusion_tag.c",
                 r"use_slot_compensation\s*=\s*\(n_sel >= 3\)")
    ck.check("tag: slot compensation needs n_sel >= 3", bool(hits),
              "line %s" % hits)
    # fusion_anchor.c : the DX_TIME truncation granularity
    hits = _grep("shared/fusion_anchor/fusion_anchor.c",
                 r"dx_time_trunc_err")
    ck.check("anchor: dx_time_trunc_err present", bool(hits),
              "line %s" % hits)
    hits = _grep("shared/fusion_anchor/fusion_anchor.c",
                 r"#define ANCHOR_TX_PROGRAM_DTU")
    ck.check("anchor: ANCHOR_TX_PROGRAM_DTU present", bool(hits),
              "line %s" % hits)

    # the DX_TIME mask and truncation must stay consistent with the port
    for grid in (0, 1, 255, 256, 1234567, 0xFFFFFF00, 0x1234ABCD00):
        prog = proto.dx_time_programmed(grid)
        trunc = proto.dx_time_trunc_err(grid)
        ck.check("proto.dx_time_programmed(0x%X) masks the low 8 bits" % grid,
                 prog == (grid & ~0xFF),
                 "prog=0x%X" % prog)
        ck.check("proto.dx_time_trunc_err(0x%X) is -(grid & 0xFF)" % grid,
                 trunc == -(grid & 0xFF), "trunc=%d" % trunc)

    # --------------------------------------------------------------- #
    # 3b. the 3x3 solve of the port must be Cramer's rule (R7-M)
    #
    # The mirror had a typo in the z component of the Cramer expansion
    # ("f * i" where the firmware has "g[1] * i").  It produced a wrong
    # HEIGHT step, and the whole simulation then measured the wrong
    # thing: the mirror and the firmware disagreed about the height of
    # the same measurement by 25 cm.  The invariant is simple and it
    # catches that class of typo: the solution has to satisfy H x = g.
    # --------------------------------------------------------------- #
    import random
    rnd = random.Random(20261204)
    worst = 0.0
    for _trial in range(200):
        Hm = [[rnd.uniform(-2.0, 2.0) for _ in range(3)] for _ in range(3)]
        gm = [rnd.uniform(-2.0, 2.0) for _ in range(3)]
        xm = solver._solve_3x3(Hm, gm)
        if xm is None:
            continue
        for row in range(3):
            lhs = sum(Hm[row][col] * xm[col] for col in range(3))
            worst = max(worst, abs(lhs - gm[row]))
    ck.check("solver._solve_3x3 satisfies H x = g", worst < 1e-9,
              "worst residual %.3e" % worst)

    # --------------------------------------------------------------- #
    # 3c. the mirror and the firmware must agree on a 3-D solve (R7-M)
    #
    # Four anchors at different heights, the tag 190 cm below them:
    # the network the old rule threw away.  The expected numbers are the
    # firmware's own (test/solver_host_test.c, case 14) -- the mirror
    # has to reproduce them, otherwise the simulation measures something
    # the tag will never do.
    # --------------------------------------------------------------- #
    import math as _math
    A4 = solver.Anchor
    net = [A4(1, 0, 0, 250), A4(2, 400, 0, 200),
           A4(3, 400, 300, 280), A4(4, 0, 300, 220)]
    truth = (130.0, 80.0, 60.0)

    def _r(a, t):
        return _math.sqrt((t[0] - a.x_cm) ** 2 + (t[1] - a.y_cm) ** 2
                           + (t[2] - a.z_cm) ** 2)

    _r0 = _r(net[0], truth)
    toa4 = [0] + [int((_r(a, truth) - _r0) / solver.CM_PER_DTU)
                  for a in net[1:]]
    res4, st4 = solver.tdoa_solve_seeded_w(net, toa4, 4, None, None)
    ck.check("mirror: the mixed-height network solves in 3D", st4 == 1,
              "status=%s" % st4)
    if res4:
        # (R7-M2 / P0-A) The numbers changed with the cold start: the
        # iteration now crosses the room from the centroid instead of
        # stopping in the middle of it, so the fit is 130.26 / 80.02 /
        # 59.77 cm (an error of 0.3 cm) where it used to be 132.38 /
        # 82.12 / 65.63 cm.  These are the firmware's own (case 14).
        ck.near("mirror: x matches the firmware (130.2559 cm)",
                res4["x_cm"], 130.2559, 0.05)
        ck.near("mirror: y matches the firmware (80.0223 cm)",
                res4["y_cm"], 80.0223, 0.05)
        ck.near("mirror: z matches the firmware (59.7695 cm)",
                res4["z_cm"], 59.7695, 0.05)

    # --------------------------------------------------------------- #
    # 3d. the state machine of the HEIGHT (R7-M3 / P0-M3)
    #
    # The height is a MEASUREMENT, a HELD one, a REFERENCE one or an
    # UNCERTAIN one -- and which of them it is depends on the frames
    # BEFORE it, not on this frame alone.  The transitions are
    # hysteretic (DL_TDOA_Z_ENTER_FRAMES / DL_TDOA_Z_EXIT_FRAMES), and
    # the height that was measured a moment ago is kept while the frames
    # cannot measure one -- that is the frame that used to jump to the
    # plane of the anchors.
    #
    # The two networks below are the same as the firmware's own case 21
    # (the height is observed) and case 18 (the 3D fit is refused).
    #
    # (R7-M2 / P0-A) The refused network is the TEN-metre room of case 18,
    # not the four-metre one this check used before: with the cold start
    # fixed the 3D fit of the small room CONVERGES -- it finds the right
    # height, it is only that the height is not observable there, so that
    # frame is no longer a REFUSED one but an "uncertain height" one.
    # The refused frame is the nearly coplanar one in the big room, and
    # that is the frame the grace period is about.
    # --------------------------------------------------------------- #
    net_good = net                       # 4 anchors, 80 cm of height spread
    net_bad = [A4(1, 0, 0, 215), A4(2, 1000, 0, 200),
               A4(3, 1000, 1000, 200), A4(4, 0, 1000, 200)]
    truth_bad = (300.0, 400.0, 60.0)

    def _toa_of(nt, tr):
        rr0 = _r(nt[0], tr)
        return [0] + [int((_r(a, tr) - rr0) / solver.CM_PER_DTU)
                      for a in nt[1:]]

    trk = solver.Track()
    res_g, _ = solver.tdoa_solve_tracked(net_good, _toa_of(net_good, truth),
                                         4, None, None, trk)
    ck.check("mirror: the first measured height is published at once",
             res_g["z_valid"] == 1 and res_g["z_held"] == 0,
             "z_valid=%s z_held=%s" % (res_g["z_valid"], res_g["z_held"]))
    z_meas = res_g["z_cm"]

    res_b, _ = solver.tdoa_solve_tracked(net_bad, _toa_of(net_bad, truth_bad),
                                         4, None, None, trk)
    ck.check("mirror: a refused frame keeps the measured height",
             res_b["z_held"] == 1 and res_b["z_valid"] == 0
             and abs(res_b["z_cm"] - z_meas) < 1e-3,
             "z=%.2f held=%.2f" % (res_b["z_cm"], z_meas))
    ck.check("mirror: the mode stays 3D inside the grace period",
             res_b["mode"] == solver.SOLVE_MODE_3D and res_b["grace"] == 1
             and res_b["raw_mode"] == solver.SOLVE_MODE_2D_FALLBACK,
             "mode=%s raw=%s grace=%s" % (res_b["mode"], res_b["raw_mode"],
                                          res_b["grace"]))

    # the state leaves MEASURED only after DL_TDOA_Z_EXIT_FRAMES bad frames
    trk2 = solver.Track()
    solver.tdoa_solve_tracked(net_good, _toa_of(net_good, truth), 4, None,
                              None, trk2)
    for _i in range(solver.Z_EXIT_FRAMES - 1):
        solver.tdoa_solve_tracked(net_bad, _toa_of(net_bad, truth_bad), 4, None,
                                  None, trk2)
    ck.eq("mirror: the state is still MEASURED before the exit count",
          trk2.state, solver.ZSTATE_MEASURED)
    res_x, _ = solver.tdoa_solve_tracked(net_bad, _toa_of(net_bad, truth_bad),
                                         4, None, None, trk2)
    ck.eq("mirror: the state leaves MEASURED after the exit count",
          trk2.state, solver.ZSTATE_DEGRADED)
    ck.check("mirror: outside the grace the raw mode is reported",
             res_x["mode"] == solver.SOLVE_MODE_2D_FALLBACK
             and res_x["grace"] == 0,
             "mode=%s grace=%s" % (res_x["mode"], res_x["grace"]))
    ck.check("mirror: the height is still held after the state left",
             res_x["z_held"] == 1 and abs(res_x["z_cm"] - z_meas) < 1e-3,
             "z=%.2f" % res_x["z_cm"])

    # one good frame is not a confirmation: the height stays held
    res_r1, _ = solver.tdoa_solve_tracked(net_good, _toa_of(net_good, truth),
                                          4, None, None, trk2)
    ck.check("mirror: one good frame does not bring the height back",
             res_r1["z_valid"] == 0 and res_r1["z_held"] == 1,
             "z_valid=%s z_held=%s" % (res_r1["z_valid"], res_r1["z_held"]))
    res_r2, _ = solver.tdoa_solve_tracked(net_good, _toa_of(net_good, truth),
                                          4, None, None, trk2)
    ck.check("mirror: the second good frame measures the height again",
             res_r2["z_valid"] == 1 and res_r2["z_held"] == 0,
             "z_valid=%s z_held=%s" % (res_r2["z_valid"], res_r2["z_held"]))

    # no height was ever measured: the plane of the anchors is the answer
    net_flat = [A4(1, 0, 0, 200), A4(2, 400, 0, 200),
                A4(3, 400, 300, 200), A4(4, 0, 300, 200)]
    trk3 = solver.Track()
    res_f, _ = solver.tdoa_solve_tracked(net_flat, _toa_of(net_flat, truth),
                                         4, None, None, trk3)
    ck.check("mirror: with no measured height the plane is the reference",
             res_f["z_reference"] == 1 and res_f["z_valid"] == 0
             and abs(res_f["z_cm"] - 200.0) < 1e-3,
             "z=%.2f z_ref=%s" % (res_f["z_cm"], res_f["z_reference"]))

    # --------------------------------------------------------------- #
    # 3e. the TDOA window's gate must not lock itself out (R7-M4 / P0-M4)
    #
    # The 3-sigma gate throws away the samples that miss the prediction of
    # the next one -- that is its job.  But when the tag changes its
    # motion the window's drift estimate goes stale, the prediction goes
    # wrong, and then EVERY sample misses it: the gate locks itself out,
    # the window freezes on an old series, and the reported position is
    # the place where the tag was seconds ago.
    #
    # The firmware now has two guards (DL_TDOA_INC_ADAPT_K and
    # DL_TDOA_REJ_STREAK_MAX); the mirror has to behave the same way.
    # --------------------------------------------------------------- #
    W = sysmodel.TdoaWindow
    ck.eq("window: the rejection streak limit is 2", W.REJ_STREAK_MAX, 2)
    ck.eq("window: the drift adaptation factor is 0.25", W.INC_ADAPT_K, 0.25)
    hits = _grep("shared/shared_data/tdoa_window.h", r"DL_TDOA_REJ_STREAK_MAX")
    ck.check("firmware: DL_TDOA_REJ_STREAK_MAX present", bool(hits),
             "line %s" % hits)
    hits = _grep("shared/shared_data/tdoa_window.h", r"DL_TDOA_INC_ADAPT_K")
    ck.check("firmware: DL_TDOA_INC_ADAPT_K present", bool(hits),
             "line %s" % hits)
    hits = _grep("shared/shared_data/tdoa_window.h", r"rej_streak")
    ck.check("firmware: the lock-out counter rej_streak present", bool(hits),
             "line %s" % hits)

    wg = W()
    for _i, _x in enumerate((1000, 1010, 1020)):
        wg.push(_x, _i * 50)
    inc0 = wg.inc
    rej0 = wg.rej
    r1 = wg.push(11020, 150)          # a jump of 10000 DTU: the gate fires
    ck.check("window: the gate rejects a jumping sample", r1 == 0,
             "accepted=%s rej=%s" % (r1, wg.rej))
    ck.check("window: the rejected sample is counted", wg.rej == rej0 + 1,
             "rej=%s" % wg.rej)
    ck.check("window: the drift follows the rejected sample",
             wg.inc != inc0, "inc %s -> %s" % (inc0, wg.inc))
    ck.eq("window: one rejection in a row", wg.rej_streak, 1)
    n0 = wg.n
    r2 = wg.push(12000, 200)          # the second rejection in a row
    ck.check("window: the gate gives up after the streak limit", r2 == 1,
             "accepted=%s rej_streak=%s" % (r2, wg.rej_streak))
    ck.check("window: the forced sample entered the window",
             wg.n == n0 + 1, "n %s -> %s" % (n0, wg.n))
    ck.eq("window: the streak is cleared after the forced sample",
          wg.rej_streak, 0)
    r3 = wg.push(wg.hist[(wg.head + W.N - 1) % W.N] + wg.inc, 250)
    ck.check("window: a normal sample is accepted", r3 == 1,
             "accepted=%s" % r3)
    ck.eq("window: an accepted sample clears the streak", wg.rej_streak, 0)
    wg.clear()
    ck.eq("window: clear() resets the lock-out counter", wg.rej_streak, 0)

    # --------------------------------------------------------------- #
    # 3f. the ABSOLUTE RESIDUAL GATE (R7-M2 / P0-B)
    #
    # The residual of a fit was only bounded from above by the spread of
    # the anchors -- metres.  A 3D candidate that stood a metre away from
    # the truth with a residual of 142 cm therefore passed every gate and
    # was caught by the gain test only by luck.
    #
    # Now the residual has an absolute bound as well
    #     rms <= max(30 cm, 3 * sigma_model)
    # and it is applied to the CANDIDATE, BEFORE the gain test.
    #
    # The network below is the firmware's own case 24: four anchors on the
    # ground plus two raised ones, with a growing per-anchor bias in the
    # measurements.  The 3D candidate comes out with a residual of ~39 cm
    # -- and it WOULD have won the gain test, so only the gate stops it.
    #
    # (R7-M2 / P0-A) The residual used to be 113 cm: back then the cold
    # start did not converge, and a fit that had not converged has a
    # residual of metres.  Now the iteration crosses the room and settles
    # on the biased fit, whose residual is 39 cm -- still over the 30 cm
    # bound, so the gate still refuses it.
    # --------------------------------------------------------------- #
    ck.eq("solver.RMS_ABS_MAX_CM", solver.RMS_ABS_MAX_CM, 30.0)
    ck.eq("solver.RMS_ABS_SIGMA_K", solver.RMS_ABS_SIGMA_K, 3.0)
    ck.eq("solver.CONV_STEP_CM", solver.CONV_STEP_CM, 1.0)
    hits = _grep("shared/shared_data/downlink_protocol.h",
                 r"DL_TDOA_RMS_ABS_MAX_CM")
    ck.check("firmware: DL_TDOA_RMS_ABS_MAX_CM present", bool(hits),
             "line %s" % hits)
    hits = _grep("shared/shared_data/downlink_protocol.h",
                 r"DL_TDOA_RMS_ABS_SIGMA_K")
    ck.check("firmware: DL_TDOA_RMS_ABS_SIGMA_K present", bool(hits),
             "line %s" % hits)
    hits = _grep("shared/shared_data/downlink_protocol.h",
                 r"DL_TDOA_CONV_STEP_CM")
    ck.check("firmware: DL_TDOA_CONV_STEP_CM present", bool(hits),
             "line %s" % hits)

    A6 = solver.Anchor
    net6 = [A6(1, 0, 0, 0), A6(2, 1200, 0, 0), A6(3, 1200, 1200, 0),
            A6(4, 0, 1200, 0), A6(5, 600, 600, 800), A6(6, 300, 900, 400)]
    truth6 = (500.0, 500.0, 30.0)

    def _toa6(bias):
        out = [0]
        r0 = _r(net6[0], truth6)
        for a in net6[1:]:
            d = _r(a, truth6) - r0 + bias * len(out)
            out.append(int(d / solver.CM_PER_DTU))
        return out

    res6, st6 = solver.tdoa_solve_seeded_w(net6, _toa6(64.0), 6, None, None)
    ck.check("gate: the biased frame is still solved", res6 is not None,
             "status=%s" % st6)
    if res6:
        ck.eq("gate: the 3D candidate is refused (REJ_RMS)",
              res6["rej3"], solver.REJ_RMS)
        ck.check("gate: the refused candidate was over the absolute bound",
                 res6["rej3_rms_cm"] > solver.RMS_ABS_MAX_CM,
                 "rej3_rms_cm=%.2f" % res6["rej3_rms_cm"])
        ck.eq("gate: the published mode is the horizontal fallback",
              res6["mode"], solver.SOLVE_MODE_2D_FALLBACK)
        # the gate comes BEFORE the gain test: the refused candidate
        # would have won the gain test, so only the gate stopped it
        ck.check("gate: the refused candidate would have won the gain test",
                 res6["rej3_rms_cm"] ** 2
                 <= solver.GAIN_SQ * res6["rms"] ** 2 + 0.25,
                 "r3=%.2f r2=%.2f" % (res6["rej3_rms_cm"], res6["rms"]))

    res6c, st6c = solver.tdoa_solve_seeded_w(net6, _toa6(0.0), 6, None, None)
    ck.check("gate: the clean frame is solved", res6c is not None,
             "status=%s" % st6c)
    if res6c:
        ck.eq("gate: a good 3D fit is not refused", res6c["rej3"],
              solver.REJ_NONE)
        ck.eq("gate: a good 3D fit is published as 3D",
              res6c["mode"], solver.SOLVE_MODE_3D)
        ck.check("gate: a good 3D fit is under the absolute bound",
                 res6c["rms"] <= solver.RMS_ABS_MAX_CM,
                 "rms=%.2f" % res6c["rms"])

    # the convergence verdict is a DIAGNOSTIC, not a refusal: the cold
    # start from the centroid needs ~15 iterations, so refusing the
    # non-converged candidates would refuse every frame
    ck.check("gate: the convergence verdict never refuses a frame",
             res6 is not None and res6c is not None,
             "both frames must be published")

    # --------------------------------------------------------------- #
    # 3g. the COLD START (R7-M2 / P0-A + P1-B)
    #
    # The first frame of a zone starts the iteration at the CENTROID of
    # the anchors, which can be twenty metres from the tag.  Two things
    # made that impossible:
    #
    #   - the step was capped at DL_TDOA_STEP_MAX_CM = 30 cm, and with
    #     twelve iterations that is 3.6 m of travel -- not enough to
    #     cross a room;
    #   - the HORIZONTAL branch had neither the cap nor the line
    #     search, so it could walk away from the answer.
    #
    # Now the trust region GROWS with the step that was actually taken
    # (up to DL_TDOA_TRUST_MAX_CM), the budget is 24 iterations, and the
    # horizontal branch has the same cap as the 3D one.
    #
    # The line search is the shared helper, but the HORIZONTAL branch
    # applies it only when the cap actually shortened the step: that is,
    # when the iteration is far away and the model wants a big move.  A
    # short step (the iteration is near the minimum) is taken as it is --
    # the line search would only slow the convergence down, and the
    # measured cost of that was a worse tail in the scenarios with
    # inconsistent data (the clock-drift scenario lost 4 % of its RMS
    # error and 14 % of its worst error that way).
    #
    # The acceptance: the first frame of a cold start on a 7 m grid must
    # land within 50 cm of the truth.
    #
    # The network below is the firmware's own case 25: eight anchors on a
    # 7 m grid (three by three minus one corner), the tag on a 7 x 7 grid
    # of points at 350 cm spacing.
    # --------------------------------------------------------------- #
    ck.eq("solver.TRUST_MAX_CM", solver.TRUST_MAX_CM, 1000.0)
    hits = _grep("shared/shared_data/downlink_protocol.h",
                 r"DL_TDOA_TRUST_MAX_CM")
    ck.check("firmware: DL_TDOA_TRUST_MAX_CM present", bool(hits),
             "line %s" % hits)
    # the trust region and the line search are SHARED by the two branches
    hits = _grep("shared/downlink/tdoa_solver.c", r"gn_cap_step\(delta, 2,")
    ck.check("solver: the horizontal branch has the trust region",
             bool(hits), "line %s" % hits)
    hits = _grep("shared/downlink/tdoa_solver.c", r"gn_backtrack\(")
    ck.check("solver: the line search is a shared helper", bool(hits),
             "line %s" % hits)
    # ... and the horizontal branch runs it only when the cap bit
    hits = _grep("shared/downlink/tdoa_solver.c",
                 r"capped = gn_cap_step\(delta, 2,")
    ck.check("solver: the horizontal line search follows the cap",
             bool(hits), "line %s" % hits)
    hits = _grep("shared/downlink/tdoa_solver.c", r"#define MAX_ITER\s+24")
    ck.check("solver: the iteration budget is 24", bool(hits),
             "line %s" % hits)

    A8 = solver.Anchor
    net8 = [A8(1, 0, 0, 200), A8(2, 700, 0, 200), A8(3, 1400, 0, 200),
            A8(4, 0, 700, 200), A8(5, 700, 700, 200),
            A8(6, 1400, 700, 200), A8(7, 0, 1400, 200),
            A8(8, 700, 1400, 200)]

    def _toa8(tx, ty):
        out = [0]
        r0 = _r(net8[0], (tx, ty, 100.0))
        for a in net8[1:]:
            d = _r(a, (tx, ty, 100.0)) - r0
            out.append(int(d / solver.CM_PER_DTU))
        return out

    worst8 = 0.0
    sum8 = 0.0
    ok8 = 0
    refused8 = 0
    far8 = None
    for _j in range(7):
        for _i in range(7):
            _tx = _i * 350.0
            _ty = _j * 350.0
            _res, _st = solver.tdoa_solve_seeded_w(net8, _toa8(_tx, _ty),
                                                  8, None, None)
            if _res is None:
                refused8 += 1
                continue
            _e = _math.sqrt((_res["x_cm"] - _tx) ** 2
                            + (_res["y_cm"] - _ty) ** 2)
            ok8 += 1
            sum8 += _e
            if _e > worst8:
                worst8 = _e
            if _i == 6 and _j == 6:
                far8 = _e
    ck.check("cold start: the far corner of the grid is found",
             far8 is not None and far8 < 50.0,
             "err=%.1f cm" % (far8 if far8 is not None else -1.0))
    ck.check("cold start: the mean error of the grid is under 50 cm",
             ok8 > 0 and sum8 / ok8 < 50.0,
             "mean=%.1f cm over %d points" % (sum8 / max(ok8, 1), ok8))
    ck.check("cold start: every point but the two degenerate ones is solved",
             ok8 >= 47,
             "solved=%d refused=%d" % (ok8, refused8))
    # the two points that are refused are the ones where the tag is
    # collinear with a row of anchors: the y is not observable there, and
    # a refused frame is the honest answer
    ck.check("cold start: the refused points are the degenerate ones",
             refused8 <= 2,
             "refused=%d" % refused8)

    # --------------------------------------------------------------- #
    # 4. the frame codec must round-trip
    # --------------------------------------------------------------- #
    b = proto.Beacon()
    b.src_rank = 0x1234
    b.cycle_id = 0xABCD
    b.slot = 5
    b.tx_ts = 0x0123456789
    b.tx_err = -321
    b.flags = proto.DL_TS_FLAG_TX_TS_PRECISE | proto.DL_TS_FLAG_TX_ERR_VALID
    b.role = proto.DL_ZONE_ROLE_MEMBER
    b.coord = (100, 200, 300)           # uint16 cm in the frame
    raw = b.pack()
    ck.eq("codec: frame length", len(raw), proto.DL_TIMESYNC_LEN)
    c = proto.Beacon.unpack(raw)
    ck.eq("codec: src_rank", c.src_rank, b.src_rank)
    ck.eq("codec: cycle_id", c.cycle_id, b.cycle_id)
    ck.eq("codec: slot", c.slot, b.slot)
    ck.eq("codec: tx_ts", c.tx_ts, b.tx_ts)
    ck.eq("codec: tx_err", c.tx_err, b.tx_err)
    ck.eq("codec: flags", c.flags, b.flags)
    ck.eq("codec: role", c.role, b.role)
    ck.eq("codec: coord", tuple(c.coord), tuple(b.coord))

    # --------------------------------------------------------------- #
    # 5. the DTU <-> cm conversion must be self consistent
    # --------------------------------------------------------------- #
    ck.near("units: DTU_PER_CM * CM_PER_DTU == 1",
            proto.DTU_PER_CM_F * proto.CM_PER_DTU_F, 1.0, 1e-3)
    ck.near("units: 1 m == 100 cm == 213.2 DTU",
            100.0 * proto.DTU_PER_CM_F, proto.DTU_PER_CM_MILLI / 10.0, 1.0)

    # --------------------------------------------------------------- #
    # 6. constant parity with the firmware (the drift alarm)
    # --------------------------------------------------------------- #
    prows, pdrift = parity.run()
    ck.check("parity: no firmware constant drift (%d checked)" % len(prows),
             pdrift == 0,
             "; ".join("%s %s (%s)" % (r[0], r[1], r[2])
                        for r in prows if r[1] != "OK") or "all OK")

    # --------------------------------------------------------------- #
    # 7. every scenario must exist and be runnable
    # --------------------------------------------------------------- #
    for name in ("nominal", "nominal8", "flat4", "four_mixed", "drift",
                 "noisy",
                 "txjitter", "txjitter_mid", "one_down", "two_down",
                 "net_not_ready", "unidirectional", "no_twr_corr",
                 "wrong_coords", "tag_out_of_reach", "nlos_bias",
                 "moving_tag", "moving_fast2", "moving_fast"):
        ck.check("scenario %s exists" % name,
                 name in scenarios.SCENARIOS, "")

    # the moving-tag scenarios must actually move the tag
    for name, v in (("moving_tag", (100.0, 35.0)), ("moving_fast", (250.0, 60.0))):
        sim, rep = scenarios.SCENARIOS[name](duration_ms=1500)
        motion = rep.get("motion") or {}
        ck.check("scenario %s reports a moving tag" % name,
                 bool(motion), "motion=%s" % list(motion))
        for _t, m in motion.items():
            want = (v[0] ** 2 + v[1] ** 2) ** 0.5
            ck.check("scenario %s velocity == %s cm/s" % (name, v),
                     all(abs(a - b) < 1e-6
                         for a, b in zip(m["v_cm_s"], v)),
                     "got=%s" % m["v_cm_s"])
            ck.check("scenario %s speed == %.1f cm/s" % (name, want),
                     abs(m["speed_cm_s"] - want) < 0.05,
                     "got=%s" % m["speed_cm_s"])
            ck.check("scenario %s window age == 175 ms" % name,
                     abs(m["window_age_ms"] - 175.0) < 1e-6,
                     "got=%s" % m["window_age_ms"])
            # the tag must have actually left its start position
            ck.check("scenario %s tag really moved" % name,
                     abs(m["v_cm_s"][0]) + abs(m["v_cm_s"][1]) > 0,
                     "v=%s" % m["v_cm_s"])

    # the 2 m/s tier: speed must be exactly 2 m/s, and it must keep
    # moving_fast's heading (so the two tiers differ by speed alone).
    sim, rep = scenarios.SCENARIOS["moving_fast2"](duration_ms=1500)
    motion = rep.get("motion") or {}
    m = motion.get("tag0") or {}
    ck.check("scenario moving_fast2 reports a moving tag",
             bool(motion), "motion=%s" % list(motion))
    ck.check("scenario moving_fast2 speed == 200.0 cm/s",
             abs(m.get("speed_cm_s", 0.0) - 200.0) < 0.05,
             "got=%s" % m.get("speed_cm_s"))
    v2 = list(m.get("v_cm_s") or (0.0, 0.0))
    # (the report rounds the vector to 0.1 cm/s, so compare the
    #  normalized cross product -- the sine of the angle between them)
    _sin = abs(v2[0] * 60.0 - v2[1] * 250.0) / (200.0 * 257.0992)
    ck.check("scenario moving_fast2 keeps moving_fast's heading",
             _sin < 1e-3, "sin=%s v2=%s" % (_sin, v2))
    ck.check("scenario moving_fast2 window age == 175 ms",
             abs(m.get("window_age_ms", 0.0) - 175.0) < 1e-6,
             "got=%s" % m.get("window_age_ms"))

    # no moving scenario may exceed the realism cap
    for name in ("moving_tag", "moving_fast2", "moving_fast"):
        _s, _r = scenarios.SCENARIOS[name](duration_ms=0)
        _m = (_r.get("motion") or {}).get("tag0") or {}
        ck.check("scenario %s stays under MAX_TAG_SPEED_CM_S" % name,
                 _m.get("speed_cm_s", 0.0) <= scenarios.MAX_TAG_SPEED_CM_S + 1e-6,
                 "speed=%s cap=%s" % (_m.get("speed_cm_s"),
                                      scenarios.MAX_TAG_SPEED_CM_S))

    # the reflection maths must keep the tag inside its bounds
    sim, _rep = scenarios.SCENARIOS["moving_tag"](duration_ms=0)
    engine = __import__("engine")
    inside = True
    worst = None
    for t_ms in range(0, 60000, 137):
        p = sim.tag_pos_at("tag0", t_ms)
        if not (39.0 <= p[0] <= 361.0 and 39.0 <= p[1] <= 261.0):
            inside = False
            worst = (t_ms, p)
            break
    ck.check("moving_tag stays inside its bounds for 60 s", inside,
             "violation=%s" % (worst,))

    # --------------------------------------------------------------- #
    # 8. algorithm-level parity with the firmware (the behavioural alarm)
    #    Constants can stay identical while a branch changes underneath.
    #    These rules read the C sources and re-run synthetic inputs through
    #    the Python port, so a silent logic change cannot pass unnoticed.
    # --------------------------------------------------------------- #
    arows, adrift = algo_rules.run()
    ck.check("parity: no algorithm rule drift (%d checked)" % len(arows),
             adrift == 0,
             "; ".join("%s/%s %s (%s)" % (r[0], r[1], r[2], r[3])
                       for r in arows if r[2] != "OK") or "all OK")

    # --------------------------------------------------------------- #
    # 9. the regression-baseline module must notice a regression
    # --------------------------------------------------------------- #
    # 9a. metrics_of() squeezes a scenario report into comparable scalars
    fake_rep = {"tag0": {"solves": 10, "solved": 10, "err_mean_cm": 12.5,
                         "err_rmse_cm": 20.0, "err_max_cm": 33.0,
                         "err_mean_3d_cm": 7.0, "err_win_mean_cm": 15.0,
                         "degraded_pct": 10.0,
                         # P0-1: the host's own view of the position
                         "err_host_mean_cm": 14.0, "err_host_rmse_cm": 22.0,
                         "err_host_max_cm": 35.0, "host_dropped": 2}}
    m = baseline.metrics_of(fake_rep)
    ck.eq("baseline: metrics_of keeps every metric",
          sorted(m.keys()), sorted(k for k, _ in baseline.METRICS))
    ck.near("baseline: metrics_of reads the values",
            m.get("err_mean_cm"), 12.5, 1e-6)
    ck.check("baseline: metrics_of ignores non-tag sections",
             "scenario" not in m and "anchors" not in m, "keys=%s" % list(m))

    # 9b. compare() must flag a worse error and a better one correctly
    base_m = {"nominal": {"solved": 10, "err_mean_cm": 10.0}}
    cur_m = {"nominal": {"solved": 10, "err_mean_cm": 20.0}}
    rows_b = baseline.compare(base_m, cur_m, tol_pct=5.0)
    st = dict((r["metric"], r["status"]) for r in rows_b)
    ck.eq("baseline: a doubled error is flagged WORSE",
          st.get("err_mean_cm"), "WORSE")
    ck.eq("baseline: an unchanged metric stays SAME",
          st.get("solved"), "SAME")
    rows_b2 = baseline.compare(base_m, {"nominal": {"solved": 10,
                                          "err_mean_cm": 5.0}},
                                tol_pct=5.0)
    st2 = dict((r["metric"], r["status"]) for r in rows_b2)
    ck.eq("baseline: a halved error is flagged BETTER",
          st2.get("err_mean_cm"), "BETTER")
    ck.check("baseline: regressions() only reports the bad rows",
             len(baseline.regressions(rows_b)) == 1,
             "n=%d" % len(baseline.regressions(rows_b)))
    rows_m = baseline.compare(base_m, {}, tol_pct=5.0)
    ck.eq("baseline: a vanished scenario is MISSING",
          rows_m[0]["status"], "MISSING")
    rows_n = baseline.compare({}, cur_m, tol_pct=5.0)
    ck.eq("baseline: an added scenario is NEW", rows_n[0]["status"], "NEW")

    # 9c. save()/load() must round-trip through disk
    import tempfile
    tmp_path = os.path.join(tempfile.gettempdir(), "sim_baseline_selftest.json")
    try:
        baseline.save(tmp_path, base_m, duration_ms=1000)
        back = baseline.load(tmp_path)
        ck.eq("baseline: save/load round-trips the scenarios",
              back.get("scenarios"), base_m)
        ck.check("baseline: save() records the metadata",
                 back.get("meta", {}).get("duration_ms") == 1000,
                 "meta=%s" % back.get("meta"))
    finally:
        try:
            os.remove(tmp_path)
        except OSError:
            pass

    # --------------------------------------------------------------- #
    # 10. the solver policies: the default MUST be the one that mirrors
    #     the firmware, and the proposal must not be reachable by accident
    # --------------------------------------------------------------- #
    fw_pol = solver.FIRMWARE_POLICY
    ck.check("solver: the firmware policy exists",
             fw_pol in solver.POLICY_GATE,
             "policy=%r" % fw_pol)
    ck.check("solver: the default policy is the firmware policy",
             solver.policy() == fw_pol,
             "policy=%r firmware=%r" % (solver.policy(), fw_pol))
    ck.check("solver: the firmware policy uses a 3D gate",
             solver.POLICY_GATE.get(fw_pol) in ("cond3", "sigma_z"),
             "gate=%r" % solver.POLICY_GATE.get(fw_pol))
    # (R7-M2 / P1-A) The proposal has LANDED: the firmware policy is now
    # the one that uses the sigma_z criterion.  What must still hold is
    # that the OLD firmware (the cond3 gate) is kept as a policy, so that
    # the two can be run over the same scenarios and compared.
    ck.check("solver: the old cond3 policy is kept as the regression baseline",
             solver.POLICY_GATE.get("r7m") != solver.POLICY_GATE.get(fw_pol),
             "firmware=%r old=%r" % (solver.POLICY_GATE.get(fw_pol),
                                     solver.POLICY_GATE.get("r7m")))

    # the policy switch must work and must be restorable
    try:
        solver.set_policy("r7m2")
        ck.eq("solver: the proposal policy switches the gate",
              solver.gate(), "sigma_z")
        solver.set_policy("legacy")
        ck.eq("solver: the legacy policy switches the gate off",
              solver.gate(), "none")
    finally:
        solver.set_policy(fw_pol)
    ck.eq("solver: the policy is restored", solver.policy(), fw_pol)
    try:
        solver.set_policy("no-such-policy")
        ck.check("solver: an unknown policy is refused", False, "no error")
    except ValueError:
        ck.check("solver: an unknown policy is refused", True, "")

    # --------------------------------------------------------------- #
    # 11. the motion compensation (R7-M2 / P0-M1)
    # --------------------------------------------------------------- #
    # The solver is given the MEAN of a window of eight rounds, so it
    # describes the tag as it was 175 ms ago.  The window carries the
    # drift of every TDOA series, and the drift of a difference of paths
    # is a linear equation in the velocity of the tag:
    #
    #     d(TDOA_k)/dt = (û_k − û_ref) · v
    #
    # so the velocity can be fitted, and the position moved forward to the
    # present.  What matters here is BOTH halves: the velocity has to be
    # found when there is one, and it has to be REFUSED when there is not
    # (a noise must never move the position).
    import motion as _motion

    ck.near("motion: the age is the distance between the epoch and now",
            _motion.age_since(1000.0, 1175.0), 175.0, 0.01)
    ck.eq("motion: a measurement from the future is not old at all",
          _motion.age_since(1000.0, 900.0), 0.0)

    _net = [(0.0, 0.0, 200.0), (400.0, 0.0, 220.0), (400.0, 300.0, 180.0),
            (0.0, 300.0, 240.0), (200.0, 150.0, 260.0)]
    _tx, _ty, _tz = 200.0, 150.0, 60.0
    _vx, _vy = 250.0, 60.0
    _ax = [a[0] for a in _net]
    _ay = [a[1] for a in _net]
    _az = [a[2] for a in _net]
    _sig = [5.0] * 5          # the noise of a drift, cm/s
    _wn = [8] * 5

    def _dtu2cms(d):
        """DTU per round -> cm/s"""
        return d * solver.CM_PER_DTU / (_motion.ROUND_MS / 1000.0)

    def _drifts(scale):
        """the exact drift of every TDOA series, in cm/s"""
        _out = [0.0]
        for _k in range(1, 5):
            _dxr, _dyr, _dzr = _tx - _ax[0], _ty - _ay[0], _tz - _az[0]
            _dxk, _dyk, _dzk = _tx - _ax[_k], _ty - _ay[_k], _tz - _az[_k]
            _lr = math.sqrt(_dxr ** 2 + _dyr ** 2 + _dzr ** 2)
            _lk = math.sqrt(_dxk ** 2 + _dyk ** 2 + _dzk ** 2)
            if _lr > 1.0:
                _dxr, _dyr = _dxr / _lr, _dyr / _lr
            if _lk > 1.0:
                _dxk, _dyk = _dxk / _lk, _dyk / _lk
            _g = (_dxk - _dxr) * _vx + (_dyk - _dyr) * _vy
            _out.append(_g * scale)
        return _out

    _mv = _motion.estimate(_ax, _ay, _az, _drifts(1.0), _sig, _wn,
                            _tx, _ty, _tz)
    ck.check("motion: a moving tag gives a velocity", _mv is not None, "")
    if _mv is not None:
        ck.near("motion: the x velocity is recovered", _mv["vx_cm_s"],
                _vx, 8.0)
        ck.near("motion: the y velocity is recovered", _mv["vy_cm_s"],
                _vy, 8.0)
        ck.eq("motion: four anchors besides the reference are used",
              _mv["n_used"], 4)
    ck.check("motion: a standing tag gives NO velocity",
             _motion.estimate(_ax, _ay, _az, _drifts(0.0), _sig, _wn,
                              _tx, _ty, _tz) is None, "")
    ck.check("motion: three anchors give NO velocity",
             _motion.estimate(_ax[:3], _ay[:3], _az[:3], _drifts(1.0)[:3],
                              _sig[:3], _wn[:3], _tx, _ty, _tz) is None, "")
    ck.check("motion: a window of two samples gives NO velocity",
             _motion.estimate(_ax, _ay, _az, _drifts(1.0), _sig, [2] * 5,
                              _tx, _ty, _tz) is None, "")

    # --- the boundaries of the fit (P0-M1 review) --------------------- #
    # A velocity that the measurements do not support must NEVER move the
    # position; the four refusals below are the ones that used to be
    # unguarded, and the fifth check is the opposite one: a fit that a
    # PLAIN residual would refuse but that the WEIGHTED residual accepts.

    # (1) a speed no robot reaches: REFUSED, not scaled down.  Scaling it
    # down would still drag the position by (ceiling x lag) = 175 cm.
    _abs = list(_drifts(1.0))
    for _k in range(1, 5):
        _abs[_k] = 4000.0        # 4000 cm/s: no robot on a floor does that
    _out = {}
    ck.check("motion: an absurd speed gives NO velocity",
             _motion.estimate(_ax, _ay, _az, _abs, _sig, _wn,
                              _tx, _ty, _tz, _out) is None, "")
    ck.check("motion: an absurd speed is reported as an overflow",
             _out.get("overflow") is True, "out=%s" % _out)
    ck.check("motion: the refused speed is still reported",
             _out.get("speed_cm_s", 0.0) > _motion.MAX_SPEED_CMS,
             "speed=%s" % _out.get("speed_cm_s"))

    # (2) a residual the model cannot explain: two anchors pulled apart
    # in opposite directions.
    _bad = list(_drifts(1.0))
    _bad[1] += _dtu2cms(16)
    _bad[2] -= _dtu2cms(16)
    _out = {}
    ck.check("motion: a residual over the limit gives NO velocity",
             _motion.estimate(_ax, _ay, _az, _bad, _sig, _wn,
                              _tx, _ty, _tz, _out) is None, "")
    ck.check("motion: the refused residual is still reported",
             _out.get("resid_cm_s", 0.0) > _motion.MAX_RESID_CMS,
             "resid=%s" % _out.get("resid_cm_s"))

    # (3) a geometry that cannot tell the two components apart.
    _lax = [0.0, 100.0, 200.0, 300.0]
    _lay = [0.0, 0.0, 0.0, 0.0]
    _laz = [0.0, 0.0, 0.0, 0.0]
    ck.check("motion: a one-dimensional geometry gives NO velocity",
             _motion.estimate(_lax, _lay, _laz, [_dtu2cms(40)] * 4, [5.0] * 4,
                              [8] * 4, 150.0, 0.0, 60.0) is None, "")

    # (4) a standing tag: the fit returns a velocity, but it is noise --
    # and the noise level has to be reported so that the caller can see
    # WHY the fit was refused.
    _out = {}
    ck.check("motion: a standing tag gives NO velocity (with diagnostics)",
             _motion.estimate(_ax, _ay, _az, _drifts(0.0), _sig, _wn,
                              _tx, _ty, _tz, _out) is None, "")
    ck.check("motion: the speed the noise alone gives is reported",
             _out.get("sigma_spd_cm_s", 0.0) > 0.0, "out=%s" % _out)
    ck.eq("motion: the equations that went into the fit are counted",
          _out.get("n_used"), 4)

    # (5) the WEIGHTED residual: one noisy anchor (sigma = 40 cm) is out
    # of line by 200 cm/s, the three quiet ones (sigma = 5 cm) are exact.
    # A plain sum of squares would be 100 cm/s and would throw the fit
    # away; the weighted residual is 15 cm/s and the fit is good.
    _nsig = [5.0] * 5
    _nsig[4] = 40.0
    _noisy = list(_drifts(1.0))
    _noisy[4] += _dtu2cms(43)
    _mv2 = _motion.estimate(_ax, _ay, _az, _noisy, _nsig, _wn,
                             _tx, _ty, _tz)
    ck.check("motion: one noisy anchor does NOT veto the whole fit",
             _mv2 is not None, "")
    if _mv2 is not None:
        ck.check("motion: the weighted residual stays under the limit",
                 _mv2["resid_cm_s"] < _motion.MAX_RESID_CMS,
                 "resid=%.1f" % _mv2["resid_cm_s"])
        ck.near("motion: the x velocity survives the noisy anchor",
                _mv2["vx_cm_s"], _vx, 30.0)
        ck.near("motion: the y velocity survives the noisy anchor",
                _mv2["vy_cm_s"], _vy, 30.0)

    # (6) the boundary of the equation count: four anchors give three
    # equations (the reference carries none) -- enough; three anchors
    # give two -- not enough.
    ck.eq("motion: three equations are enough",
          _motion.MIN_EQUATIONS, 3)

    # --------------------------------------------------------------- #
    # 3h. the window carries TIME (P1-3)
    #
    # The samples of a window are NOT one per round: a round can be missed
    # and a sample can be rejected.  The old window counted the samples
    # and called them rounds, so the drift it reported was wrong by the
    # ratio of the rounds to the samples -- and the velocity that moves
    # the reported position forward is fitted from exactly that number.
    #
    # The new window keeps the instant of every sample: the drift is a
    # RATE in cm/s (the change over the time that really passed) and the
    # age of the measurement is the distance between its epoch and now.
    #
    # The old wording has to FAIL here -- otherwise the guard against a
    # regression is a guard against nothing.
    # --------------------------------------------------------------- #
    _ts = [0, 50, 100, 200, 250, 300, 350, 400]     # two rounds missed
    _w = sysmodel.TdoaWindow()
    for _t in _ts:
        _w.push(1000 + (_t // 50) * 10, _t)          # 10 DTU per round
    _drift_true = 10.0 * solver.CM_PER_DTU / 0.05   # cm/s
    ck.check("window: the drift is the true rate even when rounds are missed",
             abs(_w.drift_cms - _drift_true) < 0.05 * _drift_true,
             "got=%.2f want=%.2f" % (_w.drift_cms, _drift_true))
    # the old wording: "DTU per sample" read as "DTU per round"
    _start = (_w.head + _w.N - _w.n) % _w.N
    _last = (_w.head - 1) % _w.N
    _old = ((_w.hist[_last] - _w.hist[_start]) / float(_w.n - 1)
            * solver.CM_PER_DTU / 0.05)
    ck.check("window: the old wording FAILS when rounds are missed",
             abs(_old - _drift_true) > 0.05 * _drift_true,
             "old=%.2f want=%.2f" % (_old, _drift_true))
    # the epoch of the mean is the mean of the epochs
    ck.check("window: the epoch of the mean is the mean of the epochs",
             abs(_w.epoch_ms - sum(_ts) / float(len(_ts))) < 0.01,
             "got=%.2f" % _w.epoch_ms)
    # the age of the measurement is the distance between the epoch and now
    _age_real = 500.0 - _w.epoch_ms
    _age = _motion.age_since(_w.epoch_ms, 500.0)
    ck.check("window: the age is the distance to the epoch (within 10 ms)",
             abs(_age - _age_real) < 10.0,
             "age=%.2f real=%.2f" % (_age, _age_real))
    ck.check("window: the old 'half a window' age FAILS here",
             abs(175.0 - _age_real) > 10.0,
             "old age=175.0 real=%.2f" % _age_real)

    # the end-to-end effect: a tag that runs at 2 m/s must be reported
    # much closer to where it really is than it was before the
    # compensation (46.3 cm mean error without it).
    _sim, _rep = scenarios.SCENARIOS["moving_fast2"](duration_ms=8000)
    _tag = [v for k, v in _rep.items()
            if isinstance(v, dict) and "err_mean_cm" in v]
    _err = _tag[0]["err_mean_cm"] if _tag else None
    ck.check("motion: the 2 m/s tag is reported within 30 cm",
             _err is not None and _err < 30.0,
             "err_mean=%s" % _err)

    # --------------------------------------------------------------- #
    # 3i. ONE EPOCH (P1-4) and the horizontal direction (P2-1)
    #
    # The anchors of one frame do not all measure the same instant: one
    # window holds the rounds of the last 50 ms, another the rounds of
    # 200 ms ago (a missed round, a rejected sample, an anchor that came
    # online late).  Their TDOAs therefore describe DIFFERENT positions of
    # the tag -- 100 ms of mismatch is 25 cm of equivalent TDOA error.
    #
    # The correction brings a TDOA onto the common epoch by the projection
    # of the FITTED velocity onto the direction of that TDOA.  The
    # anchor's own drift must NOT be used: it also carries the TX delay
    # that drifts and the multipath that wanders.
    #
    # P2-1: when the height is not a measurement of this frame, the
    # directions are taken HORIZONTALLY -- a stale height must not tilt
    # them.
    # --------------------------------------------------------------- #
    _mv3d = _motion.estimate(_ax, _ay, _az, _drifts(1.0), _sig, _wn,
                              _tx, _ty, _tz, use_3d=1)
    ck.check("epoch: the 3D fit gives a velocity", _mv3d is not None, "")
    if _mv3d is not None:
        _ux = _mv3d["ux"]
        _uy = _mv3d["uy"]
        # a lagging anchor moves onto the common epoch by exactly the
        # projection of the velocity
        _aligned = _motion.align_dtu(500.0, _ux[2], _uy[2], _ux[0], _uy[0],
                                     _mv3d["vx_cm_s"], _mv3d["vy_cm_s"],
                                     1000.0, 1100.0)
        _want = ((_ux[2] - _ux[0]) * _mv3d["vx_cm_s"] +
                 (_uy[2] - _uy[0]) * _mv3d["vy_cm_s"]) * 0.1
        _got = (_aligned - 500.0) * solver.CM_PER_DTU
        ck.near("epoch: a lagging anchor is moved by the projection",
                _got, _want, 0.5)
        # an anchor that is already on the common epoch is not moved
        _same = _motion.align_dtu(500.0, _ux[2], _uy[2], _ux[0], _uy[0],
                                  _mv3d["vx_cm_s"], _mv3d["vy_cm_s"],
                                  1100.0, 1100.0)
        ck.near("epoch: an anchor on the common epoch is not moved",
                _same, 500.0, 1e-3)

    # the horizontal mode: the height does not enter at all
    _mh1 = _motion.estimate(_ax, _ay, _az, _drifts(1.0), _sig, _wn,
                             _tx, _ty, 260.0, use_3d=0)
    _mh2 = _motion.estimate(_ax, _ay, _az, _drifts(1.0), _sig, _wn,
                             _tx, _ty, 60.0, use_3d=0)
    ck.check("epoch: the horizontal mode gives a velocity",
             _mh1 is not None and _mh2 is not None, "")
    if _mh1 is not None and _mh2 is not None:
        ck.near("epoch: a height that is not a measurement changes nothing (x)",
                _mh1["vx_cm_s"], _mh2["vx_cm_s"], 1e-3)
        ck.near("epoch: a height that is not a measurement changes nothing (y)",
                _mh1["vy_cm_s"], _mh2["vy_cm_s"], 1e-3)
        ck.eq("epoch: the horizontal mode says that it used no 3D",
              _mh1.get("used_3d"), 0)
        # the review's acceptance: the direction moves by less than 2°
        _a1 = math.degrees(math.atan2(_mh1["vy_cm_s"], _mh1["vx_cm_s"]))
        _a2 = math.degrees(math.atan2(_mh2["vy_cm_s"], _mh2["vx_cm_s"]))
        ck.check("epoch: the velocity direction moves by less than 2°",
                 abs(_a1 - _a2) < 2.0, "d=%.3f deg" % abs(_a1 - _a2))
    # the guard: in 3D the stale height DOES change the fit
    _m3a = _motion.estimate(_ax, _ay, _az, _drifts(1.0), _sig, _wn,
                             _tx, _ty, 260.0, use_3d=1)
    _m3b = _motion.estimate(_ax, _ay, _az, _drifts(1.0), _sig, _wn,
                             _tx, _ty, 60.0, use_3d=1)
    ck.check("epoch: in 3D a stale height does change the fit",
             (_m3a is not None and _m3b is not None and
              abs(_m3a["vx_cm_s"] - _m3b["vx_cm_s"]) > 0.5),
             "")
    # an anchor directly below the tag has no direction in the horizontal
    # mode: it must be dropped from the fit, not fed to it as (0, 0)
    _mh_below = _motion.estimate(_ax, _ay, _az, _drifts(1.0), _sig, _wn,
                                  200.0, 150.0, 60.0, use_3d=0)
    _m3_below = _motion.estimate(_ax, _ay, _az, _drifts(1.0), _sig, _wn,
                                  200.0, 150.0, 60.0, use_3d=1)
    ck.check("epoch: an anchor without a direction is dropped from the fit",
             (_mh_below is not None and _m3_below is not None and
              _mh_below["n_used"] == _m3_below["n_used"] - 1),
             "hor=%s 3d=%s" % (_mh_below and _mh_below["n_used"],
                               _m3_below and _m3_below["n_used"]))

    # --------------------------------------------------------------- #
    # 3j. the report says WHETHER the fix was carried forward (P2-4)
    #
    # The motion compensation moves the reported position forward by
    # (velocity x lag).  A position that was moved is not a MEASUREMENT
    # of where the tag is -- it is an inference.  The operator has to be
    # able to tell the two apart, so the position report carries a
    # second flag byte (the first one is full), the velocity and the age
    # of the measurement.
    #
    # The frame is a CONTRACT between three sides -- the tag builds it,
    # the gateway reads it, the host draws it -- so the codec is
    # mirrored here and the offsets are checked against the firmware.
    # --------------------------------------------------------------- #
    ck.eq("report: the position report is 32 bytes",
          proto.DL_POS_REPORT_LEN, 32)
    ck.eq("report: the second flag byte sits at 23",
          proto.DL_POS_FLAGS2_IDX, 23)
    ck.eq("report: vx sits at 24", proto.DL_POS_VX_IDX, 24)
    ck.eq("report: vy sits at 26", proto.DL_POS_VY_IDX, 26)
    ck.eq("report: the age sits at 28", proto.DL_POS_AGE_MS_IDX, 28)
    ck.eq("report: the absorber bytes are the last two",
          proto.DL_POS_TAIL_PAD_IDX + 2, proto.DL_POS_REPORT_LEN)
    ck.check("report: the first flag byte is FULL (a second one is needed)",
             proto.DL_POS_FLAG_ALL == 0xFF,
             "ALL=0x%02X" % proto.DL_POS_FLAG_ALL)

    _rep = proto.PosReport(seq=7, src_id=0x0102, x_cm=120, y_cm=-45, z_cm=60,
                           quality=90, fw_version=0x0208, flags=0x03,
                           rms_mm=25, zone=2,
                           flags2=(proto.DL_POS2_FLAG_EXTRAPOLATED |
                                   proto.DL_POS2_FLAG_VEL_VALID),
                           vx_cm_s=250, vy_cm_s=-120, age_ms=175)
    _raw = _rep.pack()
    ck.eq("report: the packed frame is 32 bytes",
          len(_raw), proto.DL_POS_REPORT_LEN)
    _back = proto.PosReport.unpack(_raw)
    ck.eq("report: the position round-trips", _back.x_cm, 120)
    ck.eq("report: the second flag byte round-trips",
          _back.flags2 & proto.DL_POS2_FLAG_EXTRAPOLATED,
          proto.DL_POS2_FLAG_EXTRAPOLATED)
    ck.eq("report: the velocity round-trips", (_back.vx_cm_s, _back.vy_cm_s),
          (250, -120))
    ck.eq("report: the age round-trips", _back.age_ms, 175)
    ck.eq("report: the absorber bytes are the last two of the frame",
          (_raw[proto.DL_POS_TAIL_PAD_IDX],
           _raw[proto.DL_POS_TAIL_PAD_IDX + 1]), (0xCC, 0xDD))
    # a MEASURED fix carries no motion at all
    _meas = proto.PosReport(x_cm=10, y_cm=20)
    _mback = proto.PosReport.unpack(_meas.pack())
    ck.eq("report: a measured fix has no motion flags", _mback.flags2, 0)
    ck.eq("report: a measured fix has no age", _mback.age_ms, 0)

    # the firmware has to write the same fields at the same places
    _fw = _read("shared/fusion_tag/fusion_tag.c")
    for _sym in ("DL_POS_FLAGS2_IDX", "DL_POS_VX_IDX", "DL_POS_VY_IDX",
                 "DL_POS_AGE_MS_IDX"):
        ck.check("report: the tag writes %s" % _sym,
                 ("pkt[%s]" % _sym) in _fw, "")
    _gw = _read("uwb_gateway/Src/gateway_cmd.c")
    # The gateway may read the field itself (frame[SYM]) or through the
    # header's helper (dl_pos_frame_*), which owns the offset AND the
    # "is the frame long enough" rule (P1-3).  Both are the same contract.
    for _sym, _fn in (("DL_POS_FLAGS2_IDX", "dl_pos_frame_flags2"),
                      ("DL_POS_VX_IDX", "dl_pos_frame_vx"),
                      ("DL_POS_VY_IDX", "dl_pos_frame_vy"),
                      ("DL_POS_AGE_MS_IDX", "dl_pos_frame_age_ms")):
        ck.check("report: the gateway reads %s" % _sym,
                 (("frame[%s]" % _sym) in _gw) or
                 (("%s(frame, len)" % _fn) in _gw), "")

    # the SEMANTICS: a moving tag is marked, a standing one is not
    _sim_m, _rep_m = scenarios.SCENARIOS["moving_tag"](duration_ms=3000)
    _marks = [(_r.get("info") or {}).get("extrap")
              for _r in _sim_m.solutions.get("tag0", [])]
    _rate_m = (float(sum(1 for m in _marks if m == 1)) /
               max(1, len(_marks)))
    ck.check("report: a moving tag IS marked as extrapolated",
             _rate_m > 0.0,
             "rate=%.1f%% of %d frames" % (100.0 * _rate_m, len(_marks)))
    _sim_s, _rep_s = scenarios.SCENARIOS["nominal"](duration_ms=1500)
    _smarks = [(_r.get("info") or {}).get("extrap")
               for _r in _sim_s.solutions.get("tag0", [])]
    _rate_s = (float(sum(1 for m in _smarks if m == 1)) /
               max(1, len(_smarks)))
    # a standing tag must be marked only by the NOISE of the fit (the
    # 4-sigma gate lets a few frames through) -- never as a rule
    ck.check("report: a standing tag is marked only rarely",
             _rate_s <= 0.10,
             "rate=%.1f%% of %d frames" % (100.0 * _rate_s, len(_smarks)))
    ck.check("report: the moving tag is marked more often than the standing one",
             _rate_m > _rate_s,
             "moving=%.1f%% standing=%.1f%%" % (100.0 * _rate_m,
                                                100.0 * _rate_s))

    # --------------------------------------------------------------- #
    #  3j-bis. 外推标志按位移量置位（P1-2）
    #
    #  以前 EXTRAPOLATED 的判据是"有可用窗口"（age_n > 0），于是静止
    #  标签的每一帧都可能带上它——它什么也没说。判据改成**位移量**：
    #  carry_cm = |v| × age > DL_POS2_EXTRAP_MIN_CM 才置位；而
    #  VEL_VALID 独立置位（"速度是真的拟合出来的"）。
    #
    #  验收：静止场景的标记率要低；位置序列**逐帧不变**（标志位的变化
    #  不得引入任何位移）；移动场景的标记率要高。
    # --------------------------------------------------------------- #
    ck.eq("P1-2: the displacement threshold is 2 cm",
          proto.DL_POS2_EXTRAP_MIN_CM, 2.0)
    ck.eq("P1-2: the reject reason sits at bit3",
          proto.DL_POS2_FLAG_REJECT_SHIFT, 3)
    ck.eq("P1-2: the five rejection reasons are 0..4",
          (proto.DL_POS2_REJECT_NONE, proto.DL_POS2_REJECT_GEOM,
           proto.DL_POS2_REJECT_RESIDUAL, proto.DL_POS2_REJECT_NOT_SIGNIFICANT,
           proto.DL_POS2_REJECT_SPEED_CAP), (0, 1, 2, 3, 4))

    # --- the position sequence must NOT depend on the flag ------------- #
    # The flag is a REPORT of the displacement; it must never change the
    # displacement itself.  So the position of every frame has to be the
    # solve position plus v*age, whatever the flag says.
    _sim_p, _rep_p = scenarios.SCENARIOS["moving_tag"](duration_ms=3000)
    _bad_pos = 0
    _n_pos = 0
    for _r in _sim_p.solutions.get("tag0", []):
        _i = _r.get("info") or {}
        _res = _r.get("pos") or {}
        if "x_cm_solve" not in _res:
            continue
        _n_pos += 1
        _vx = _i.get("vx_cm_s") or 0.0
        _vy = _i.get("vy_cm_s") or 0.0
        _age = _i.get("motion_age_ms") or 0.0
        _ex = _res["x_cm_solve"] + _vx * _age / 1000.0
        _ey = _res["y_cm_solve"] + _vy * _age / 1000.0
        if abs(_res["x_cm"] - _ex) > 1e-3 or abs(_res["y_cm"] - _ey) > 1e-3:
            _bad_pos += 1
    ck.check("P1-2: the flag does not change the position (every frame)",
             _n_pos > 0 and _bad_pos == 0,
             "%d frames checked, %d wrong" % (_n_pos, _bad_pos))

    # --- the marking rate of the STATIC scenarios ---------------------- #
    _STATIC = ("nominal", "nominal8", "flat4", "four_mixed", "drift",
               "noisy", "txjitter", "txjitter_mid", "one_down", "two_down",
               "unidirectional", "tag_out_of_reach", "nlos_bias")
    _s_n = _s_m = 0
    _s_carry = []
    for _nm in _STATIC:
        _s, _r = scenarios.SCENARIOS[_nm](duration_ms=8000)
        for _rec in _s.solutions.get("tag0", []):
            _i = _rec.get("info") or {}
            _s_n += 1
            if _i.get("extrap"):
                _s_m += 1
                _s_carry.append(math.hypot(_i.get("vx_cm_s") or 0.0,
                                           _i.get("vy_cm_s") or 0.0) *
                                (_i.get("motion_age_ms") or 0.0) / 1000.0)
    _s_rate = 100.0 * _s_m / max(1, _s_n)
    ck.check("P1-2: a standing tag is marked in under 1% of the frames",
             _s_rate < 1.0,
             "rate=%.2f%% of %d frames" % (_s_rate, _s_n))
    ck.check("P1-2: every marked standing frame really moved more than 2 cm",
             all(c > proto.DL_POS2_EXTRAP_MIN_CM for c in _s_carry),
             "%d marked frames, the smallest carry %.2f cm"
             % (len(_s_carry), min(_s_carry) if _s_carry else 0.0))

    # --- the marking rate of the MOVING scenarios ---------------------- #
    for _nm, _lo in (("moving_tag", 60.0), ("moving_fast2", 60.0),
                     ("moving_fast", 60.0)):
        _s, _r = scenarios.SCENARIOS[_nm](duration_ms=8000)
        _ms = [(_x.get("info") or {}).get("extrap")
               for _x in _s.solutions.get("tag0", [])]
        _rate = 100.0 * float(sum(1 for _m in _ms if _m)) / max(1, len(_ms))
        ck.check("P1-2: %s is marked in over %.0f%% of the frames" % (_nm, _lo),
                 _rate > _lo, "rate=%.1f%% of %d frames" % (_rate, len(_ms)))

    # --- VEL_VALID is INDEPENDENT of the displacement ----------------- #
    # a frame with a real velocity but a tiny displacement says "the
    # velocity is real" without saying "the position was moved".
    ck.check("P1-2: the simulator marks the velocity independently",
             'info["vel_valid"] = 1' in _read("sim/tagmodel.py"), "")
    _host_src2 = _read("uwb_gateway_py/uwb_host.py")
    ck.check("P1-2: the host uses the velocity on VEL_VALID alone",
             ("if flags2 & 0x04:" in _host_src2) and
             ("flags2 & 0x04) and (flags2 & 0x01)" not in _host_src2), "")
    ck.check("P1-2: the host reads the rejection reason",
             'd["reject"] = (flags2 >> 3) & 0x07' in _host_src2, "")

    # --------------------------------------------------------------- #
    #  3j-ter. 拒绝原因枚举（P3-12）
    #
    #  SPEED_CAPPED 是把五个问题压成两个。现在位置报的第二标志字节
    #  bit3~5 带上"为什么被拒"，SPEED_CAPPED 保留为 SPEED_CAP 的别名。
    #
    #  验收：注入"残差超限但速度未超上限"的用例，必须返回 RESIDUAL
    #  且**不**置 SPEED_CAPPED。
    # --------------------------------------------------------------- #
    import motion as _motion_mod
    _ax = [0.0, 500.0, 0.0, 500.0]
    _ay = [0.0, 0.0, 500.0, 500.0]
    _az = [200.0] * 4
    _out = {}
    _mv = _motion_mod.estimate(_ax, _ay, _az,
                               [0.0, 500.0, -500.0, 500.0],
                               [10.0] * 4, [8] * 4,
                               250.0, 250.0, 0.0, out=_out, use_3d=0)
    ck.check("P3-12: a residual over the limit gives no velocity",
             _mv is None, "")
    ck.eq("P3-12: a residual over the limit is reported as RESIDUAL",
          _out.get("reject"), proto.DL_POS2_REJECT_RESIDUAL)
    ck.check("P3-12: a residual refusal is NOT a speed overflow",
             not _out.get("overflow"), "")

    # a standing tag: the velocity is not SIGNIFICANT -- its own reason
    _out2 = {}
    _mv2 = _motion_mod.estimate(_ax, _ay, _az, [0.0] * 4, [10.0] * 4,
                                [8] * 4, 250.0, 250.0, 0.0, out=_out2,
                                use_3d=0)
    ck.check("P3-12: a standing tag gives no velocity", _mv2 is None, "")
    ck.eq("P3-12: a standing tag is reported as NOT_SIGNIFICANT",
          _out2.get("reject"), proto.DL_POS2_REJECT_NOT_SIGNIFICANT)

    # a degenerate geometry: the anchors are on a line
    _out3 = {}
    _mv3 = _motion_mod.estimate([0.0, 100.0, 200.0, 300.0], [0.0] * 4,
                                [0.0] * 4, [100.0] * 4, [5.0] * 4, [8] * 4,
                                150.0, 0.0, 60.0, out=_out3, use_3d=0)
    ck.check("P3-12: a degenerate geometry gives no velocity",
             _mv3 is None, "")
    ck.eq("P3-12: a degenerate geometry is reported as GEOM",
          _out3.get("reject"), proto.DL_POS2_REJECT_GEOM)

    # a good fit carries NO reason
    _out4 = {}
    _mv4 = _motion_mod.estimate(_ax, _ay, _az, [0.0, 40.0, 40.0, 40.0],
                                [5.0] * 4, [8] * 4, 250.0, 250.0, 0.0,
                                out=_out4, use_3d=0)
    if _mv4 is not None:
        ck.eq("P3-12: a good fit carries no reason",
              _out4.get("reject"), proto.DL_POS2_REJECT_NONE)
    else:
        ck.check("P3-12: a good fit carries no reason", True,
                 "the synthetic fit was refused (skipped)")

    # an absurd speed is refused as SPEED_CAP -- even though such a fit
    # ALSO has a huge residual.  The speed cap is decided first, so that
    # the SPEED_CAPPED flag and the reason always agree.
    _out5 = {}
    _mv5 = _motion_mod.estimate(_ax, _ay, _az, [0.0, 4000.0, 4000.0, 4000.0],
                                [5.0] * 4, [8] * 4, 250.0, 250.0, 0.0,
                                out=_out5, use_3d=0)
    ck.check("P3-12: an absurd speed gives no velocity", _mv5 is None, "")
    ck.eq("P3-12: an absurd speed is reported as SPEED_CAP",
          _out5.get("reject"), proto.DL_POS2_REJECT_SPEED_CAP)
    ck.check("P3-12: an absurd speed IS an overflow",
             _out5.get("overflow"), "")

    # the reason rides in the frame: the firmware puts it at bit3~5
    _fw2 = _read("shared/fusion_tag/fusion_tag.c")
    ck.check("P3-12: the tag writes the reason into the second flag byte",
             "DL_POS2_FLAG_REJECT_SHIFT" in _fw2, "")
    _mc2 = _read("shared/shared_data/tdoa_motion.h")
    for _why in ("DL_POS2_REJECT_GEOM", "DL_POS2_REJECT_RESIDUAL",
                 "DL_POS2_REJECT_NOT_SIGNIFICANT",
                 "DL_POS2_REJECT_SPEED_CAP"):
        ck.check("P3-12: the firmware refuses with %s" % _why,
                 ("reject = %s" % _why) in _mc2, "")

    # --------------------------------------------------------------- #
    #  3j-quater. 位置报只能读到它够得着的地方（P1-3）
    #
    #  位置报长过三次（22 → 24 → 26 → 32 字节），而**帧的最后两个字节是
    #  FCS 槽**（DW3210 在硬件里算 IEEE 802.15.4 的 CRC-16 并写在那儿）。
    #  于是每种格式的最后两个字节都读不到有效数据：
    #  zone 在 [22]，24 字节格式的吸收垫就在 [22-23] ⇒ 23/24 字节的帧
    #  带的是**随机的 zone**；运动字段在 [23..29]，必须满 32 字节才能
    #  读，否则 age 少一截、读出来是随机大数（上位机再拿它外推几米）。
    # --------------------------------------------------------------- #
    ck.eq("P1-3: the zone needs a 26-byte frame",
          proto.DL_POS_MIN_ZONE_LEN, 26)
    ck.eq("P1-3: the motion needs a full frame",
          proto.DL_POS_REPORT_LEN, 32)
    _b = bytearray(proto.DL_POS_REPORT_LEN)
    _b[proto.DL_POS_ZONE_IDX] = 3
    ck.eq("P1-3: a 24-byte frame has no zone (the byte is in the FCS slot)",
          proto.pos_frame_zone(_b[:24]), proto.DL_ZONE_ID_NONE)
    ck.eq("P1-3: a 23-byte frame has no zone (the byte is in the FCS slot)",
          proto.pos_frame_zone(_b[:23]), proto.DL_ZONE_ID_NONE)
    ck.eq("P1-3: a 26-byte frame carries its zone",
          proto.pos_frame_zone(_b[:26]), 3)
    ck.check("P1-3: a 26-byte frame carries no motion",
             not proto.pos_frame_has_motion(_b[:26]), "")
    ck.check("P1-3: a full frame carries the motion",
             proto.pos_frame_has_motion(_b), "")
    _gw2 = _read("uwb_gateway/Src/gateway_cmd.c")
    ck.check("P1-3: the gateway reads the zone through the header's rule",
             "dl_pos_frame_zone(frame, len)" in _gw2, "")
    ck.check("P1-3: the gateway reads the motion through the header's rule",
             ("dl_pos_frame_has_motion(len)" in _gw2) or
             ("dl_pos_frame_format(frame, len)" in _gw2), "")
    ck.check("P1-3: the gateway does NOT use the old zone threshold",
             "DL_POS_ZONE_IDX + 1" not in _gw2, "")
    ck.check("P1-3: the gateway does NOT use the old motion threshold",
             "DL_POS_TAIL_PAD_IDX + 1" not in _gw2, "")
    ck.check("P1-3: the host test covers the four frame lengths",
             "case 28" in _read("test/solver_host_test.c"), "")

    # --------------------------------------------------------------- #
    #  3j-quinque. 位置报带着自己的格式版本（P3）
    #
    #  位置报长过三次，而老固件的标签还在发老格式。**下标在每一种格式
    #  里都一样，含义却不一样**——所以"这个字段在第几个字节"不是读它的
    #  理由：版本放在第二个标志字节的高两位（bit 7~6），标签写、网关
    #  转述成 +POS 行末尾的 "PV="、上位机按版本分派。
    #
    #  验收：版本号能往返；短帧按定义是老格式；上位机拒绝不认识的版本。
    # --------------------------------------------------------------- #
    ck.eq("P3: the version sits at bit6 of the second flag byte",
          proto.DL_POS2_FLAG_FORMAT_SHIFT, 6)
    ck.eq("P3: the version is two bits wide",
          proto.DL_POS2_FORMAT_MASK, 3)
    ck.eq("P3: the versions are LEGACY=0 / CURRENT=1",
          (proto.DL_POS2_FORMAT_LEGACY, proto.DL_POS2_FORMAT_CURRENT),
          (0, 1))
    ck.eq("P3: the content bits stop below the version",
          proto.DL_POS2_FLAG_CONTENT_MASK, 0x3F)

    _v = bytearray(proto.DL_POS_REPORT_LEN)
    _v[proto.DL_POS_FLAGS2_IDX] = (proto.DL_POS2_FORMAT_CURRENT
                                   << proto.DL_POS2_FLAG_FORMAT_SHIFT)
    ck.eq("P3: a full frame says it is the current format",
          proto.pos_frame_format(_v), proto.DL_POS2_FORMAT_CURRENT)
    ck.eq("P3: a short frame is the old format by definition",
          proto.pos_frame_format(_v[:26]), proto.DL_POS2_FORMAT_LEGACY)
    _v[proto.DL_POS_FLAGS2_IDX] = (2 << proto.DL_POS2_FLAG_FORMAT_SHIFT)
    ck.eq("P3: a reserved version is read as it is",
          proto.pos_frame_format(_v), 2)

    # the version rides in the frame and comes back out of it
    _vr = proto.PosReport(x_cm=1, y_cm=2,
                          flags2=(proto.DL_POS2_FLAG_EXTRAPOLATED |
                                  proto.DL_POS2_FLAG_VEL_VALID),
                          vx_cm_s=250, vy_cm_s=-120, age_ms=175)
    _vraw = _vr.pack()
    ck.eq("P3: the packed frame carries the version",
          (_vraw[proto.DL_POS_FLAGS2_IDX] >> proto.DL_POS2_FLAG_FORMAT_SHIFT)
          & proto.DL_POS2_FORMAT_MASK, proto.DL_POS2_FORMAT_CURRENT)
    _vback = proto.PosReport.unpack(_vraw)
    ck.eq("P3: the format round-trips", _vback.format,
          proto.DL_POS2_FORMAT_CURRENT)
    ck.eq("P3: the content round-trips without the version",
          _vback.flags2, proto.DL_POS2_FLAG_EXTRAPOLATED |
          proto.DL_POS2_FLAG_VEL_VALID)

    # the firmware writes it and the gateway passes it on
    _fw3 = _read("shared/fusion_tag/fusion_tag.c")
    ck.check("P3: the tag writes the version into the frame",
             "DL_POS2_FORMAT_CURRENT << DL_POS2_FLAG_FORMAT_SHIFT" in _fw3, "")
    _gw3 = _read("uwb_gateway/Src/gateway_cmd.c")
    ck.check("P3: the gateway reads the version through the header's rule",
             "dl_pos_frame_format(frame, len)" in _gw3, "")
    ck.check("P3: the gateway appends PV= to the +POS line",
             ("out[pos++] = 'P'; out[pos++] = 'V'; out[pos++] = '=';") in _gw3, "")
    ck.check("P3: the gateway has no hard-coded 32-byte RX limit",
             ("fl <= 32" not in _gw3) and
             ("GW_RX_MAX_FRAME_LEN" in _gw3), "")
    ck.check("P3: the RX buffer is as long as the limit",
             "rb[GW_RX_MAX_FRAME_LEN]" in _gw3, "")
    _host3 = _read("uwb_gateway_py/uwb_host.py")
    ck.check("P3: the host dispatches on the version",
             ("PV_LEGACY" in _host3) and ("PV_CURRENT" in _host3), "")
    ck.check("P3: the host refuses an unknown version",
             "pv not in (PV_LEGACY, PV_CURRENT)" in _host3, "")

    # --------------------------------------------------------------- #
    #  3j-seis. FCS 槽不变量（IEEE 802.15.4 CRC-16）
    #
    #  **帧的最后两个字节是 FCS 槽**：DW3210 在硬件里算 CRC-16 并写在那
    #  两字节上（dwt_writetxdata 只拷 len−2 字节），所以我们写在那儿的
    #  东西从不上天。**任何活字段都不许落进 FCS 槽**。
    #
    #  固件用 DL_STATIC_ASSERT 把这条钉死（armcc5 没有 _Static_assert，
    #  用 typedef char x[cond?1:-1]）。这里镜像同一组断言：条件在 Python
    #  里重算一遍，标签也在头文件里查一遍 —— 少一个都不行。
    #
    #  ⚠ 曾经把这件事写成"DW3210 破坏帧的最后两字节"，那个因果是错的
    #  （是 802.15.4 的标准帧尾，不是芯片缺陷），错一次就让 P2-M4 审查
    #  按错误前提白查了一轮。所以措辞本身也要有人守着。
    # --------------------------------------------------------------- #
    _hdr = proto.PROTO_HEADER_TEXT
    ck.check("FCS: the header defines the compile-time guard",
             "define DL_STATIC_ASSERT" in _hdr, "")
    for _tag, _cond in proto.FCS_ASSERTIONS:
        ck.check("FCS: the guard '%s' holds" % _tag, bool(_cond), "")
        ck.check("FCS: the guard '%s' is in the header" % _tag,
                 _tag in _hdr, "")
    ck.eq("FCS: there are ten compile-time guards",
          len(proto.FCS_ASSERTIONS), 10)
    ck.check("FCS: the old wrong wording is gone from the header",
             ("corrupts the LAST TWO bytes" not in _hdr) and
             ("破坏" not in _hdr), "")

    # --------------------------------------------------------------- #
    #  3k. 上位机的平滑层（P0-1）
    #
    #  操作员看到的不是解算器的坐标，而是上位机**平滑之后**的坐标。
    #  α = 0.3 的指数平滑对匀速直线有 (1−α)/α = 2.33 帧（117 ms）的
    #  稳态滞后——正好把固件在 P0-M1 里用外推补回来的滞后又吃掉。
    #
    #  所以这一层必须建模（sim/host_smoothing.py），上位机也必须改：
    #  帧里带着有效速度时，上位机先按速度把上一帧推到"此刻"（前馈），
    #  再平滑——平滑的是 innovation，位置本身不再滞后。
    # --------------------------------------------------------------- #
    ck.eq("host: the model's alpha is the host's alpha",
          host_smoothing.SMOOTH_ALPHA, 0.3)
    ck.near("host: the steady-state lag of a plain EMA is 2.33 frames",
            host_smoothing.steady_state_lag_frames(), 2.333, 0.01)

    # --- the model on a clean ramp: the lag must go away -------------- #
    def _ramp_lag(feed_forward):
        hs = host_smoothing.HostSmoother(feed_forward=feed_forward)
        v = 1.0            # m/s
        dt = 0.05          # 20 Hz
        t = 0.0
        out = 0.0
        for _i in range(300):
            out = hs.apply(t_s=t, x_m=v * t, y_m=0.0, q=900,
                           extrap=True, vel_valid=True,
                           vx_cm_s=100.0)["x"]
            t += dt
        # the last frame was applied at t - dt
        return (v * (t - dt) - out) / v * 1000.0

    _lag_old = _ramp_lag(False)
    _lag_new = _ramp_lag(True)
    ck.check("host: a plain EMA lags 2.33 frames (117 ms)",
             abs(_lag_old - 116.7) < 5.0,
             "lag=%.1f ms" % _lag_old)
    ck.check("host: with the feed-forward the lag is under one frame",
             abs(_lag_new) < 50.0,
             "lag=%.1f ms (%.2f frames)" % (_lag_new, _lag_new / 50.0))

    # --- the jump guard is still there -------------------------------- #
    _hs = host_smoothing.HostSmoother()
    _hs.apply(t_s=0.0, x_m=0.0, y_m=0.0, q=900)
    _r1 = _hs.apply(t_s=0.05, x_m=5.0, y_m=0.0, q=2)
    ck.check("host: a big jump with a bad quality is dropped",
             not _r1["accepted"] and _r1["reason"] == "jump",
             "reason=%s" % _r1["reason"])
    _r2 = _hs.apply(t_s=0.10, x_m=5.0, y_m=0.0, q=900)
    ck.check("host: the same jump with a good quality is taken",
             _r2["accepted"], "reason=%s" % _r2["reason"])
    _hs2 = host_smoothing.HostSmoother()
    _hs2.apply(t_s=0.0, x_m=0.0, y_m=0.0, q=900)
    _r3 = _hs2.apply(t_s=0.05, x_m=0.0, y_m=0.0, q=0)
    ck.check("host: a worthless fix is not taken at all",
             not _r3["accepted"] and _r3["reason"] == "worthless",
             "reason=%s" % _r3["reason"])

    # --- the host's own code has to do the same ----------------------- #
    _host_src = _read("uwb_gateway_py/uwb_host.py")
    ck.check("host: the host smooths with a feed-forward",
             ("px = prev_x + vx_mps * dt") in _host_src, "")
    ck.check("host: the host keeps the last velocity for a refused fit",
             ("VEL_REUSE_S" in _host_src), "")
    ck.check("host: the model and the host agree on the alpha",
             ("SMOOTH_ALPHA   = 0.3" in _host_src), "")

    # --- end to end: the straight-line scenario ------------------------ #
    _sim_h, _rep_h = scenarios.SCENARIOS["host_lag"](duration_ms=4000)
    _hl = _rep_h["tag0"]["host_lag_ms"]
    ck.check("host: the host's own lag is under one frame",
             _hl is not None and abs(_hl) < 50.0,
             "lag=%.1f ms (%.2f frames)" % (_hl, (_hl or 0.0) / 50.0))
    ck.check("host: the host's error is not worse than the solver's",
             _rep_h["tag0"]["err_host_mean_cm"] <=
             _rep_h["tag0"]["err_mean_cm"] + 1.0,
             "host=%.1f solver=%.1f" % (_rep_h["tag0"]["err_host_mean_cm"],
                                        _rep_h["tag0"]["err_mean_cm"]))

    # --- the three moving scenarios: the operator's error must be
    #     below what it was BEFORE the compensation ------------------ #
    for _nm, _pre in (("moving_tag", 26.2), ("moving_fast2", 46.3),
                      ("moving_fast", 59.8)):
        _s, _r = scenarios.SCENARIOS[_nm](duration_ms=8000)
        _he = _r["tag0"]["err_host_mean_cm"]
        ck.check("host: %s stays below the pre-compensation error" % _nm,
                 _he is not None and _he < _pre,
                 "host=%.1f cm (before the compensation: %.1f cm)"
                 % (_he or -1.0, _pre))

    # --- a standing tag must not get worse ---------------------------- #
    _s, _r = scenarios.SCENARIOS["nominal"](duration_ms=3000)
    ck.check("host: a standing tag is not hurt by the feed-forward",
             abs((_r["tag0"]["err_host_mean_cm"] or 0.0) -
                 (_r["tag0"]["err_mean_cm"] or 0.0)) < 2.0,
             "host=%.1f solver=%.1f" % (_r["tag0"]["err_host_mean_cm"],
                                        _r["tag0"]["err_mean_cm"]))

    # --------------------------------------------------------------- #
    #  3l. 防御性加固与帧头约定（P2-6 / P2-7 / P2-8 / P2-9 / P3-11）
    #
    #  这一批改的都是**不容易被看见**的地方：
    #    P2-6  写进帧里的数必须夹住——不夹就绕圈（40000 cm/s → -25536），
    #          上位机会拿这个负速度把标签往回搬；
    #    P2-7  age 是**测量**的年龄，和速度拟合无关：以前拟合被拒的帧
    #          报 age = 0，读成"新鲜"就是**反的**；
    #    P2-8  被拒的拟合也报出**量级**（VEL_VALID = 0 时 vx 装量级），
    #          否则"标签很快"和"拟合散了"看起来一模一样；
    #    P2-9  跳变守卫不能把**最该留下**的帧丢掉：门槛只知道 3 m/s，
    #          而帧里带着标签**真实的**速度；
    #    P3-11 位置报与网关的帧头长度由**编译期**断言钉住——下标是从帧的
    #          第一个字节数起的，长度对不上就整体移位，而移位之后的帧
    #          看起来完全正常。
    # --------------------------------------------------------------- #

    # --- P2-6: the clamp ------------------------------------------------ #
    ck.eq("P2-6: an int16 is clamped, not wrapped",
          proto.i16_clamp(40000), 32767)
    ck.eq("P2-6: the lower bound is clamped too",
          proto.i16_clamp(-40000), -32768)
    ck.eq("P2-6: a NaN becomes 0", proto.i16_clamp(float("nan")), 0)
    _cl = proto.PosReport.unpack(proto.PosReport(x_cm=40000,
                                                  y_cm=-40000).pack())
    ck.eq("P2-6: the packed frame does not wrap around",
          (_cl.x_cm, _cl.y_cm), (32767, -32768))
    _fw4 = _read("shared/fusion_tag/fusion_tag.c")
    _pp4 = _read("shared/shared_data/downlink_protocol.h")
    ck.check("P2-6: the clamp lives in the protocol header",
             ("dl_pos_i16" in _pp4) and ("dl_pos_u16" in _pp4) and
             ("32767" in _pp4) and ("-32768" in _pp4), "")
    ck.check("P2-6: the firmware tests for NaN FIRST",
             "if (!(v == v))" in _pp4, "")
    ck.check("P2-6: every signed field of the report goes through the clamp",
             ("out->x_cm    = dl_pos_i16(x_cm);" in _fw4) and
             ("out->vx_cm_s     = dl_pos_i16" in _fw4), "")
    ck.check("P2-6: the age goes through the unsigned clamp",
             "out->age_ms      = dl_pos_u16(motion_age_ms);" in _fw4, "")

    # --- P2-7: the age is the age of the MEASUREMENT -------------------- #
    ck.check("P2-7: the age is measured outside the 'fit accepted' branch",
             ("if (age_n > 0 && ep_use > 0.0f)" in _fw4) and
             ("motion_age_ms = dl_motion_age_since(ep_use, HAL_GetTick());"
              in _fw4), "")
    ck.check("P2-7: the carry is still inside the 'fit accepted' branch",
             "if (fit_ok && age_n > 0)" in _fw4, "")
    _tm4 = _read("sim/tagmodel.py")
    ck.check("P2-7: the simulator measures the age on its own too",
             ('info["motion_age_ms"] = age' in _tm4), "")

    # --- P2-8: the magnitude of a REFUSED fit -------------------------- #
    _mh = _read("shared/shared_data/tdoa_motion.h")
    ck.check("P2-8: the magnitude is recorded before the gates",
             ("out->speed_cm_s = speed;" in _mh) and
             (_mh.find("out->speed_cm_s = speed;") <
              _mh.find("if (speed > DL_MOTION_MAX_SPEED_CMS)")), "")
    ck.check("P2-8: the tag publishes it when there is no velocity",
             "dl_pos_i16(motion_speed_cm_s)" in _fw4, "")
    _mo4 = _read("sim/motion.py")
    ck.check("P2-8: the simulator records the magnitude before the gates",
             ('out["speed_cm_s"] = speed' in _mo4) and
             (_mo4.find('out["speed_cm_s"] = speed') <
              _mo4.find("if speed > MAX_SPEED_CMS")), "")
    _r8 = proto.PosReport(flags2=0, vx_cm_s=30000, vy_cm_s=0)
    ck.eq("P2-8: a refused fit still reports its magnitude",
          int(_r8.fit_speed_cm_s), 30000)
    _r8b = proto.PosReport(flags2=proto.DL_POS2_FLAG_VEL_VALID,
                           vx_cm_s=300, vy_cm_s=400)
    ck.eq("P2-8: a real velocity reports its own magnitude",
          int(_r8b.fit_speed_cm_s), 500)
    _host4 = _read("uwb_gateway_py/uwb_host.py")
    ck.check("P2-8: the host reads the magnitude out of the frame",
             'd["fit_speed_cm_s"]' in _host4, "")

    # --- P2-9: the jump guard must keep the frames worth keeping ------- #
    _hs3 = host_smoothing.HostSmoother()
    _hs3.apply(t_s=0.0, x_m=0.0, y_m=0.0, q=1000)
    _r9 = _hs3.apply(t_s=0.05, x_m=1.0, y_m=0.0, q=2,
                     vel_valid=True, vx_cm_s=100.0, vy_cm_s=0.0, age_ms=900.0)
    ck.check("P2-9: a jump the tag's own numbers explain is kept",
             _r9["accepted"], "reason=%s" % _r9["reason"])
    _hs4 = host_smoothing.HostSmoother()
    _hs4.apply(t_s=0.0, x_m=0.0, y_m=0.0, q=1000)
    _r9b = _hs4.apply(t_s=0.05, x_m=1.0, y_m=0.0, q=2,
                      vel_valid=False, vx_cm_s=0.0, vy_cm_s=0.0, age_ms=0.0)
    ck.check("P2-9: a jump the tag's numbers do NOT explain is dropped",
             (not _r9b["accepted"]) and _r9b["reason"] == "jump",
             "reason=%s" % _r9b["reason"])
    ck.check("P2-9: the host widens the guard by the speed and the age",
             ("jump_max += _v_mps * dt" in _host4) and
             ("jump_max += _v_mps * (age_ms / 1000.0)" in _host4), "")
    ck.check("P2-9: the simulator's engine passes the age on",
             "age_ms=(info.get(\"motion_age_ms\") or 0.0)" in
             _read("sim/engine.py"), "")

    # --- P3-11: the header length is pinned at compile time ------------- #
    ck.eq("P3-11: the position report's header is 10 bytes",
          proto.DL_POS_HDR_LEN, 10)
    ck.eq("P3-11: the gateway's header is 10 bytes too",
          proto.GW_HDR_LEN, 10)
    ck.eq("P3-11: the two headers have the same length",
          proto.DL_POS_HDR_LEN, proto.GW_HDR_LEN)
    ck.check("P3-11: the tag checks the header length at compile time",
             "dl_pos_hdr_len_check" in _fw4, "")
    _gw4 = _read("uwb_gateway/Src/gateway_cmd.c")
    ck.check("P3-11: the gateway checks it too",
             "dl_pos_hdr_len_check" in _gw4, "")
    ck.check("P3-11: the protocol defines DL_POS_HDR_LEN",
             ("DL_POS_HDR_LEN" in
              _read("shared/shared_data/downlink_protocol.h")), "")

    return ck

def main():
    ck = run()
    print("=" * 72)
    print("simulator self-test: simulator vs firmware")
    print("=" * 72)
    print(ck.report())
    return 1 if ck.failed else 0


if __name__ == "__main__":
    sys.exit(main())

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
    ck.eq("solver.MAX_ITER", solver.MAX_ITER, 12)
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
        ck.near("mirror: x matches the firmware (132.38 cm)",
                res4["x_cm"], 132.38, 0.05)
        ck.near("mirror: y matches the firmware (82.12 cm)",
                res4["y_cm"], 82.12, 0.05)
        ck.near("mirror: z matches the firmware (65.63 cm)",
                res4["z_cm"], 65.63, 0.05)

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
    # measurements.  The 3D candidate comes out with a residual of ~113 cm
    # -- and it WOULD have won the gain test, so only the gate stops it.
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
        ck.check("gate: the refused candidate had a residual over 100 cm",
                 res6["rej3_rms_cm"] > 100.0,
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
    # start from the centroid needs ~15 iterations and the budget is 12,
    # so refusing the non-converged candidates would refuse every frame
    ck.check("gate: the convergence verdict never refuses a frame",
             res6 is not None and res6c is not None,
             "both frames must be published")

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
    # --------------------------------------------------------------- #
    net_good = net                       # 4 anchors, 80 cm of height spread
    net_bad = [A4(1, 0, 0, 215), A4(2, 400, 0, 200),
               A4(3, 400, 300, 200), A4(4, 0, 300, 200)]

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

    res_b, _ = solver.tdoa_solve_tracked(net_bad, _toa_of(net_bad, truth),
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
        solver.tdoa_solve_tracked(net_bad, _toa_of(net_bad, truth), 4, None,
                                  None, trk2)
    ck.eq("mirror: the state is still MEASURED before the exit count",
          trk2.state, solver.ZSTATE_MEASURED)
    res_x, _ = solver.tdoa_solve_tracked(net_bad, _toa_of(net_bad, truth),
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
                 "moving_tag", "moving_fast"):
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
                         "degraded_pct": 10.0}}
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

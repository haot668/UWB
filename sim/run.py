"""Command line front-end of the UWB simulator.

    python run.py --list
    python run.py --scenario nominal
    python run.py --all
    python run.py --selftest
    python run.py --parity
    python run.py --shadow
    python run.py --baseline            # record the regression baseline
    python run.py --regress             # compare against the baseline
    python run.py --regress --tol 3     # tighter tolerance (default 5%)
    python run.py --scenario nominal --duration 5000 --verbose
"""

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import scenarios  # noqa: E402
import decompose  # noqa: E402
import solver     # noqa: E402


def print_report(rep):
    print("=" * 72)
    print("scenario: %s" % rep["scenario"])
    print("-" * 72)
    print("%-6s %-5s %-5s %-6s %-6s %-9s %-8s %-6s" %
          ("rank", "role", "slot", "tx", "rx", "txdelay", "grid", "corr"))
    for a in rep["anchors"]:
        print("%-6d %-5s %-5d %-6d %-6d %-9s %-8s %-6s" %
              (a["rank"], a["role"], a["slot"], a["tx"], a["rx"],
               a["tx_delay_dtu"], a["on_grid"], a["twr_corr"]))
    for name, t in rep.items():
        if name in ("scenario", "anchors", "decomp", "motion"):
            continue
        print("-" * 72)
        print("tag %s: solves=%d solved=%d  err_mean=%s err_max=%s" %
              (name, t["solves"], t["solved"], t["err_mean_cm"],
               t["err_max_cm"]))
        print("        last=%s reason=%s n_valid=%s" %
              (t["last_pos"], t["last_info"], t["n_valid"]))
        if t["tdoa"]:
            print("        tdoa err per anchor (cm): %s" %
                  ", ".join("R%d:%+.1f(n=%d)" % (r, e, n)
                            for r, e, n in t["tdoa"]))
        if t.get("err_win_mean_cm") is not None:
            print("        err vs window centre (lag removed): %s cm" %
                  t["err_win_mean_cm"])
    if rep.get("motion"):
        for tname, m in rep["motion"].items():
            print("-" * 72)
            print("tag %s is moving: v=%s cm/s (%.0f cm/s), "
                  "TDOA window age %.0f ms" %
                  (tname, m["v_cm_s"], m["speed_cm_s"], m["window_age_ms"]))
    dec = rep.get("decomp")
    if dec and not dec.get("error"):
        print("-" * 72)
        print("TDOA error budget:")
        print(decompose.format_report(dec))
    elif dec:
        print("TDOA error budget: unavailable (%s)" % dec.get("error"))
    print()


_MODE_NAMES = {
    solver.SOLVE_MODE_3D: "3D",
    solver.SOLVE_MODE_2D_COPLANAR: "2D-coplanar",
    solver.SOLVE_MODE_2D_FEW: "2D-few",
    solver.SOLVE_MODE_2D_FALLBACK: "2D-fallback",
}

_REPORT_RESERVED = ("scenario", "anchors", "decomp", "motion")


def _mode_text(modes):
    if not modes:
        return "-"
    out = []
    for m in sorted(modes):
        out.append("%s:%d" % (_MODE_NAMES.get(m, "?%d" % m), modes[m]))
    return " ".join(out)


def _shadow(names, args):
    """The shadow comparison.

    Every scenario is run TWICE: once with the solver of before R7-M
    ("fewer than five anchors -> the horizontal plane, the height pinned
    to the anchor plane") and once with the one the FIRMWARE RUNS TODAY
    (solver.FIRMWARE_POLICY -- R7-M2 / P1-A at the moment: the height is
    judged by its own Cramer-Rao bound instead of the cond3 ratio).

    The "new" side always follows solver.FIRMWARE_POLICY, so the table
    always describes the behaviour of the board that is flashed right
    now -- not the behaviour of an older revision of it.

    The two runs see the SAME measurements -- the simulation is seeded, and
    the solver does not feed back into the radio -- so the difference in
    the error is the difference in the SOLVER and nothing else.

    The table is the acceptance criterion of the change:
      * a non-coplanar network: the 3-D solve has to be clearly better,
      * a coplanar network: the two have to agree (the height was never
        observable in either).
    """
    new_policy = solver.FIRMWARE_POLICY
    print("=" * 78)
    print("shadow comparison -- old 2-D downgrade (legacy) vs the current"
          " firmware solve (%s, gate=%s)" % (new_policy, solver.POLICY_GATE[new_policy]))
    print("=" * 78)
    print("%-13s %-6s %10s %10s %9s  %s" %
          ("scenario", "tag", "old RMSE", "new RMSE", "change", "modes (new)"))
    improved = worse = same = 0
    for n in names:
        fn = scenarios.SCENARIOS[n]
        reps = {}
        for pol in ("legacy", new_policy):
            solver.set_policy(pol)
            if args.duration is not None:
                _sim, rep = fn(duration_ms=args.duration)
            else:
                _sim, rep = fn()
            reps[pol] = rep
        solver.set_policy(new_policy)
        for tag in sorted(reps[new_policy]):
            if tag in _REPORT_RESERVED:
                continue
            old = reps["legacy"].get(tag) or {}
            new = reps[new_policy].get(tag) or {}
            o = old.get("err_rmse_cm")
            w = new.get("err_rmse_cm")
            if o is None or w is None:
                print("%-13s %-6s %10s %10s %9s  %s" %
                      (n, tag, "-", "-", "-", "-"))
                continue
            change = (w - o) / o * 100.0 if o > 0 else 0.0
            if change < -5.0:
                improved += 1
            elif change > 5.0:
                worse += 1
            else:
                same += 1
            print("%-13s %-6s %10.1f %10.1f %8.1f%%  %s" %
                  (n, tag, o, w, change, _mode_text(new.get("modes"))))
    print("-" * 78)
    print("better: %d   unchanged: %d   worse: %d" % (improved, same, worse))
    print("(the RMSE is the 3-D error of the published positions)")
    return 0


# --------------------------------------------------------------------------- #
#  the regression baseline
# --------------------------------------------------------------------------- #
def _baseline_cmd(names, args):
    """Record the baseline, or compare against it.

    The point of the baseline is that a firmware change often moves the
    error by a few percent, and a few percent is invisible in 17 blocks
    of console output.  The baseline freezes the numbers of "before", and
    the comparison says which scenarios got better and which got worse.
    A regression makes the command exit non-zero, so it can be used as a
    CI gate.
    """
    import baseline

    print("running %d scenario(s)..." % len(names))
    cur = baseline.collect(names, duration_ms=args.duration)
    path = args.baseline_file or baseline.BASELINE_PATH

    if not args.regress:
        meta = baseline.save(path, cur, duration_ms=args.duration)
        print("=" * 72)
        print("baseline written: %s" % path)
        print("=" * 72)
        width = max([len(n) for n in cur] + [9])
        print("%-*s  %-16s %10s %10s %10s" %
              (width, "scenario", "solved", "err_mean", "err_3d", "2D%"))
        print("-" * 72)
        for name in sorted(cur):
            m = cur[name]
            def _f(key):
                v = m.get(key)
                return ("%.1f" % v) if v is not None else "-"
            print("%-*s  %-16s %10s %10s %10s" %
                  (width, name, _f("solved"), _f("err_mean_cm"),
                   _f("err_mean_3d_cm"), _f("degraded_pct")))
        print("-" * 72)
        print("created %s | git %s | duration %s ms | %d scenarios" %
              (meta["created"], meta["git"] or "(none)",
               meta["duration_ms"] or "(default)", meta["scenarios"]))
        print("compare with it later:  python run.py --regress")
        return 0

    # --- compare ---------------------------------------------------- #
    if not os.path.exists(path):
        print("no baseline at %s" % path)
        print("record one first:  python run.py --baseline")
        return 2
    doc = baseline.load(path)
    base = doc.get("scenarios", {})
    meta = doc.get("meta", {})
    print("=" * 72)
    print("regression check against %s" % path)
    print("baseline: %s | git %s | duration %s ms" %
          (meta.get("created", "?"), meta.get("git") or "(none)",
           meta.get("duration_ms") or "(default)"))
    print("=" * 72)
    rows = baseline.compare(base, cur, tol_pct=args.tol)
    print(baseline.format_rows(rows))
    print("-" * 72)
    cnt = baseline.summary(rows)
    print("better: %d   unchanged: %d   worse: %d   new: %d   missing: %d"
          % (cnt.get("BETTER", 0), cnt.get("SAME", 0), cnt.get("WORSE", 0),
             cnt.get("NEW", 0), cnt.get("MISSING", 0)))
    regs = baseline.regressions(rows)
    if regs:
        print()
        print("REGRESSION in %d metric(s) (tolerance %.1f%%):" %
              (len(regs), args.tol))
        for r in regs:
            print("  %-14s %-16s %s -> %s" %
                  (r["scenario"], r["metric"], r["base"], r["cur"]))
        return 1
    print("no regression (tolerance %.1f%%)" % args.tol)
    return 0


# --------------------------------------------------------------------------- #
def _gate_cmd(names, args):
    """Compare the firmware's 3-D gate with the P1-A proposal.

    The simulator has two 3-D acceptance gates:

      * **cond3** -- what the firmware did until R7-M2: the ratio between
        the pivots of the Cholesky factorisation of the 3x3 normal matrix.
      * **sigma_z** -- the R7-M2 / P1-A criterion the firmware runs today:
        the Cramer-Rao bound of the height.

    This command runs the same scenarios over both gates and says which
    scenarios got better and which got worse.  It is the tool that
    decided P1-A, and it is the tool that re-checks a threshold change.
    """
    import baseline
    import solver

    thresholds = []
    if args.sigma_z_max:
        for part in args.sigma_z_max.split(","):
            part = part.strip()
            if part:
                thresholds.append(float(part))
    if not thresholds:
        thresholds = [solver.SIGMA_Z_MAX_CM]

    # (R7-M2 / P1-A) The proposal has LANDED: the firmware now uses the
    # sigma_z criterion.  The comparison therefore runs the OLD firmware
    # (the cond3 gate, policy "r7m") against the NEW one (policy "r7m2") --
    # that is the regression the change is supposed to remove.
    fw_policy = "r7m"
    prop_policy = "r7m2"
    if fw_policy not in solver.POLICY_GATE or prop_policy not in solver.POLICY_GATE:
        print("no policy %r / %r to compare" % (fw_policy, prop_policy))
        return 2

    print("running %d scenario(s) x %d gate(s)..." % (len(names), len(thresholds) + 1))

    solver.set_policy(fw_policy)
    fw = baseline.collect(names, duration_ms=args.duration)

    # --- the firmware gate ------------------------------------------------ #
    print("=" * 78)
    print("gate: %s (the firmware BEFORE R7-M2, %s)" % (fw_policy, solver.gate()))
    print("=" * 78)
    _gate_table(fw, names)

    # --- the proposal, once per threshold --------------------------------- #
    worse_total = better_total = 0
    saved_thr = solver.SIGMA_Z_MAX_CM
    for t in thresholds:
        solver.SIGMA_Z_MAX_CM = t
        solver.set_policy(prop_policy)
        prop = baseline.collect(names, duration_ms=args.duration)
        rows = baseline.compare(fw, prop, tol_pct=args.tol)
        cnt = baseline.summary(rows)
        better = cnt.get("BETTER", 0)
        worse = cnt.get("WORSE", 0)
        better_total += better
        worse_total += worse
        print("=" * 78)
        print("gate: %s (the firmware as it stands, sigma_z <= %.0f cm)" % (prop_policy, t))
        print("=" * 78)
        _gate_table(prop, names)
        print("-" * 78)
        print("vs the old gate: better %d   unchanged %d   worse %d" %
              (better, cnt.get("SAME", 0), worse))
        print("")

    # --- back to the firmware --------------------------------------------- #
    solver.SIGMA_Z_MAX_CM = saved_thr
    solver.set_policy(solver.FIRMWARE_POLICY)

    print("=" * 78)
    print("SUMMARY: over %d threshold(s) the sigma_z gate (R7-M2, now in the" %
          len(thresholds))
    print("        firmware) made %d metric(s) better and %d worse" %
          (better_total, worse_total))
    if worse_total:
        print("        -> some metrics got worse: read the table before "
              "changing the threshold")
    else:
        print("        -> no metric got worse")
    print("=" * 78)
    return 0


def _gate_table(metrics, names):
    """Print the per-scenario metrics of one gate."""
    print("%-16s %8s %10s %10s %10s %8s" %
          ("scenario", "solved", "err_mean", "err_rmse", "err_3d", "2D%"))
    print("-" * 78)
    for name in names:
        m = metrics.get(name) or {}

        def _f(key):
            v = m.get(key)
            return ("%.1f" % v) if v is not None else "-"
        print("%-16s %8s %10s %10s %10s %8s" %
              (name, _f("solved"), _f("err_mean_cm"), _f("err_rmse_cm"),
               _f("err_mean_3d_cm"), _f("degraded_pct")))
    print("-" * 78)

def main():
    ap = argparse.ArgumentParser(description="UWB TDOA downlink simulator")
    ap.add_argument("--list", action="store_true", help="list the scenarios")
    ap.add_argument("--scenario", help="run one scenario")
    ap.add_argument("--all", action="store_true", help="run every scenario")
    ap.add_argument("--duration", type=int, default=None,
                    help="simulation length in ms (default: scenario default)")
    ap.add_argument("--json", action="store_true", help="machine readable output")
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--selftest", action="store_true",
                    help="run the static consistency self-check and exit")
    ap.add_argument("--parity", action="store_true",
                    help="compare the firmware constants with the Python port")
    ap.add_argument("--shadow", action="store_true",
                    help="run every scenario twice -- with the solver of "
                         "before R7-M and with the current one -- and "
                         "compare the errors")
    ap.add_argument("--baseline", action="store_true",
                    help="run every scenario and store the metrics as the "
                         "regression baseline (sim/baseline.json)")
    ap.add_argument("--regress", action="store_true",
                    help="run every scenario and compare it against the "
                         "stored baseline; exits non-zero on a regression")
    ap.add_argument("--tol", type=float, default=5.0,
                    help="regression tolerance in percent (default: 5)")
    ap.add_argument("--baseline-file",
                    help="where the baseline lives (default: sim/baseline.json)")
    ap.add_argument("--compare-gates", action="store_true",
                    help="compare the OLD firmware's 3-D gate (cond3) with "
                         "the current one (sigma_z) over the same scenarios")
    ap.add_argument("--sigma-z-max",
                    help="the sigma_z threshold(s) to try, in cm "
                         "(comma separated, default: the built-in one)")
    args = ap.parse_args()

    if args.selftest:
        import selftest
        return selftest.main()

    if args.parity:
        import parity
        return parity.main()

    if args.list:
        for k in scenarios.SCENARIOS:
            print(k)
        return 0

    names = []
    if args.all:
        names = list(scenarios.SCENARIOS.keys())
    elif args.scenario:
        if args.scenario not in scenarios.SCENARIOS:
            print("unknown scenario: %s (use --list)" % args.scenario)
            return 2
        names = [args.scenario]
    else:
        # --baseline / --regress without a scenario name means "all of
        # them" -- the point of a baseline is the whole picture.
        if args.baseline or args.regress or args.compare_gates:
            names = list(scenarios.SCENARIOS.keys())
        else:
            names = ["nominal"]

    reports = []
    if args.shadow:
        return _shadow(names, args)
    if args.baseline or args.regress:
        return _baseline_cmd(names, args)
    if args.compare_gates:
        return _gate_cmd(names, args)
    for n in names:
        fn = scenarios.SCENARIOS[n]
        if args.duration is not None:
            sim, rep = fn(duration_ms=args.duration)
        else:
            sim, rep = fn()
        reports.append(rep)
        if not args.json:
            print_report(rep)
    if args.json:
        print(json.dumps(reports, indent=2, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())

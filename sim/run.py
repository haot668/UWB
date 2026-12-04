"""Command line front-end of the UWB simulator.

    python run.py --list
    python run.py --scenario nominal
    python run.py --all
    python run.py --selftest
    python run.py --parity
    python run.py --shadow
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
    """The R7-M shadow comparison.

    Every scenario is run TWICE: once with the solver of before R7-M
    ("fewer than five anchors -> the horizontal plane, the height pinned
    to the anchor plane") and once with the current one ("3-D by default,
    the horizontal plane only when the geometry does not allow a 3-D
    fit").

    The two runs see the SAME measurements -- the simulation is seeded, and
    the solver does not feed back into the radio -- so the difference in
    the error is the difference in the SOLVER and nothing else.

    The table is the acceptance criterion of the change:
      * a non-coplanar network: the 3-D solve has to be clearly better,
      * a coplanar network: the two have to agree (the height was never
        observable in either).
    """
    print("=" * 78)
    print("R7-M shadow comparison -- old 2-D downgrade vs the current 3-D solve")
    print("=" * 78)
    print("%-13s %-6s %10s %10s %9s  %s" %
          ("scenario", "tag", "old RMSE", "new RMSE", "change", "modes (new)"))
    improved = worse = same = 0
    for n in names:
        fn = scenarios.SCENARIOS[n]
        reps = {}
        for pol in ("legacy", "r7m"):
            solver.set_policy(pol)
            if args.duration is not None:
                _sim, rep = fn(duration_ms=args.duration)
            else:
                _sim, rep = fn()
            reps[pol] = rep
        solver.set_policy("r7m")
        for tag in sorted(reps["r7m"]):
            if tag in _REPORT_RESERVED:
                continue
            old = reps["legacy"].get(tag) or {}
            new = reps["r7m"].get(tag) or {}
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
        names = ["nominal"]

    reports = []
    if args.shadow:
        return _shadow(names, args)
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

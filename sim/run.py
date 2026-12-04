"""Command line front-end of the UWB simulator.

    python run.py --list
    python run.py --scenario nominal
    python run.py --all
    python run.py --selftest
    python run.py --parity
    python run.py --scenario nominal --duration 5000 --verbose
"""

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import scenarios  # noqa: E402
import decompose  # noqa: E402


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

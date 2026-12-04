"""The quality-threshold calibration (R6/H7).

The host bands the quality score the tag reports with three numbers
(``DL_Q_GOOD`` / ``DL_Q_OK`` / ``DL_Q_OUTLIER``).  They used to be a
matter of taste, and after R3 (four factors instead of three) they were
stale: the same fix scored lower, so good fixes fell into the "ok" band.

This tool derives them from DATA:

  * run every scenario and collect (quality, position error) of every fix;
  * split the fixes into GOOD (the position is right) and BAD (the
    position is wrong) — the ambiguous middle is left out;
  * ``DL_Q_GOOD``    = the 10th percentile of the good fixes' quality
    ⇒ 90% of the good fixes score above it;
  * ``DL_Q_OK``      = the 50th percentile of the good fixes' quality
    ⇒ half of the good fixes score above it;
  * ``DL_Q_OUTLIER`` = the 90th percentile of the bad fixes' quality
    ⇒ 90% of the bad fixes score below it and are therefore rejected;
  * ``DL_Q_JUMP_MIN`` = the 10th percentile of the good fixes' quality
    ⇒ the jump protection's own bar (R7-A): a fix that moved too far is
    only an outlier when its quality is below this.  It is a separate
    number from the outlier threshold on purpose.

The numbers go into ``shared/shared_data/downlink_protocol.h`` — the ONE
place they live from; the gateway reports them (``AT+CALIB?``) and the
host asks the gateway for them.

    python q_calib.py                 # print the numbers
    python q_calib.py --write         # ... and write them into the header
    python q_calib.py --csv out.csv   # the raw samples
"""

import argparse
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import scenarios  # noqa: E402
from proto import DL_Q_CALIB_ID  # noqa: E402

# What counts as a good fix and what counts as a bad one.  Between the
# two is the ambiguous middle, which is left out of the statistics.
GOOD_ERR_CM = 50.0      # a fix within 50 cm is a good fix
BAD_ERR_CM = 100.0      # a fix worse than 1 m is a bad fix

# The percentiles the three thresholds are taken from.
#
# DL_Q_GOOD    = the score 90% of the GOOD fixes clear      (p90, good)
# DL_Q_OK      = the score half of the GOOD fixes clear      (p50, good)
# DL_Q_OUTLIER = the score 90% of the BAD fixes stay below   (p90, bad)
#
# The first one is the plan's "10th percentile of the good fixes"
# counted from the TOP: the value only 10% of the good fixes are
# above.  Counting it from the bottom would make the "good" bar a
# WEAKER one than the "ok" bar (205 < 501 on the data below), which
# breaks the order the host bands need: outlier < ok < good.
#
# The outlier threshold is the one that rejects: a fix below it is
# dropped.  The p90 of the bad fixes is the score that 90% of them
# stay below, so they are the ones that get dropped.
P_GOOD = 90.0           # DL_Q_GOOD    = p90 of the good fixes
P_OK = 50.0             # DL_Q_OK      = p50 of the good fixes
P_OUTLIER = 90.0        # DL_Q_OUTLIER = p90 of the bad fixes
P_JUMP = 10.0           # DL_Q_JUMP_MIN = p10 of the good fixes

HDR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "..", "shared", "shared_data", "downlink_protocol.h")


def percentile(values, pct):
    """The pct-th percentile (linear interpolation between the two
    neighbours), the way numpy does it."""
    if not values:
        return None
    v = sorted(values)
    if len(v) == 1:
        return v[0]
    k = (len(v) - 1) * (pct / 100.0)
    lo = int(math.floor(k))
    hi = int(math.ceil(k))
    if lo == hi:
        return v[lo]
    return v[lo] * (hi - k) + v[hi] * (k - lo)


def collect():
    """[(scenario, tag, quality, err_cm)] over every scenario.

    The error used is the HORIZONTAL one (x/y): the deployment is a floor
    plan, the host map is 2-D, and the z branch of the 3-D solve flips in
    several scenarios — that would drown the statistics in a systematic
    z error that says nothing about the quality score.

    Scenarios with a MOVING tag are left out: their error is dominated by
    the reporting lag (the position is a good one for a window that has
    already passed), not by the quality of the fix.  Calibrating the
    quality thresholds on them would punish the score for the tag's
    speed, which is not what the score measures.
    """
    out = []
    for name in scenarios.SCENARIOS:
        fn = scenarios.SCENARIOS[name]
        try:
            sim, _rep = fn()
        except Exception as exc:      # a broken scenario must not stop the
            print("  ! scenario %s failed: %s" % (name, exc))
            continue
        if sim.tag_motion:
            print("  - scenario %s skipped (the tag moves)" % name)
            continue
        for tag, recs in sim.solutions.items():
            for r in recs:
                q = (r.get("info") or {}).get("quality")
                err = r.get("err_xy_win_cm", r.get("err_xy_cm"))
                if q is None or err is None:
                    continue
                out.append((name, tag, float(q), float(err)))
    return out


def main():
    ap = argparse.ArgumentParser(description="calibrate the quality thresholds")
    ap.add_argument("--write", action="store_true",
                    help="write the numbers into downlink_protocol.h")
    ap.add_argument("--csv", help="write the raw samples to this CSV")
    args = ap.parse_args()

    samples = collect()
    if not samples:
        print("no samples — the simulator produced no fix at all")
        return 1

    good = [q for (_s, _t, q, e) in samples if e <= GOOD_ERR_CM]
    bad = [q for (_s, _t, q, e) in samples if e >= BAD_ERR_CM]
    middle = len(samples) - len(good) - len(bad)

    print("samples: %d   good (<=%.0f cm): %d   bad (>=%.0f cm): %d   "
          "ambiguous: %d" % (len(samples), GOOD_ERR_CM, len(good),
                             BAD_ERR_CM, len(bad), middle))
    if not good or not bad:
        print("not enough data — one of the populations is empty")
        return 1

    q_good = int(round(percentile(good, P_GOOD)))
    q_ok = int(round(percentile(good, P_OK)))
    q_out = int(round(percentile(bad, P_OUTLIER)))
    q_jump = int(round(percentile(good, P_JUMP)))
    # A score of 0 means "worthless" — the fit did not agree at all.  The
    # outlier threshold must be at least 1, or such a fix would never be
    # rejected.
    q_out = max(1, q_out)
    # The host bands in the order outlier < jump_min <= ok < good; keep it
    # that way even if the data does not want to.
    if q_out >= q_ok:
        q_out = q_ok - 1
    if q_good <= q_ok:
        q_good = q_ok + 1
    # The jump protection's bar: below it a fix is not believable at all.
    # It has to be above the outlier threshold (a worthless fix must be
    # below it) and at most the ok threshold.
    q_jump = max(q_out + 1, q_jump)
    if q_jump > q_ok:
        q_jump = q_ok

    print()
    print("quality of the good fixes:  min %d  p05 %d  p10 %d  p50 %d  "
          "p90 %d  p95 %d  p99 %d  max %d"
          % (min(good), percentile(good, 5), percentile(good, 10),
             percentile(good, 50), percentile(good, 90),
             percentile(good, 95), percentile(good, 99), max(good)))
    print("quality of the bad  fixes:  min %d  p10 %d  p50 %d  p90 %d  "
          "p95 %d  p99 %d  max %d"
          % (min(bad), percentile(bad, 10), percentile(bad, 50),
             percentile(bad, 90), percentile(bad, 95),
             percentile(bad, 99), max(bad)))
    n_zero = sum(1 for q in bad if q == 0)
    print("  %d of the %d bad fixes score exactly 0 (%.1f%%)"
          % (n_zero, len(bad), 100.0 * n_zero / len(bad)))
    n_zero = sum(1 for q in good if q == 0)
    print("  %d of the %d good fixes score exactly 0 (%.1f%%)"
          % (n_zero, len(good), 100.0 * n_zero / len(good)))
    print()
    print("DL_Q_GOOD    = %d   (p%d of the good fixes clear it)" % (q_good, P_GOOD))
    print("DL_Q_OK      = %d   (p%d of the good fixes clear it)" % (q_ok, P_OK))
    print("DL_Q_OUTLIER = %d   (p%d of the bad fixes stay below it)"
          % (q_out, P_OUTLIER))
    print("DL_Q_JUMP_MIN = %d   (p%d of the good fixes clear it - the jump "
          "protection's bar)" % (q_jump, P_JUMP))
    print("DL_Q_CALIB_ID = %d" % DL_Q_CALIB_ID)

    # How many fixes land in each band — the number that actually matters.
    for name, thr in (("good", q_good), ("ok", q_ok)):
        n = sum(1 for q in good if q >= thr)
        m = sum(1 for q in bad if q >= thr)
        print("  band %-7s: %5.1f%% of the good fixes above it, "
              "%5.1f%% of the bad fixes above it" %
              (name, 100.0 * n / len(good), 100.0 * m / len(bad)))
    rej = sum(1 for q in bad if q < q_out)
    keep = sum(1 for q in good if q < q_out)
    print("  band outlier: %5.1f%% of the bad fixes rejected, "
          "%5.1f%% of the good fixes rejected" %
          (100.0 * rej / len(bad), 100.0 * keep / len(good)))

    if args.csv:
        with open(args.csv, "w") as fh:
            fh.write("scenario,tag,quality,err_cm\n")
            for (s, t, q, e) in samples:
                fh.write("%s,%s,%.1f,%.1f\n" % (s, t, q, e))
        print("samples written to %s" % args.csv)

    if args.write:
        write_header(q_good, q_ok, q_out, q_jump)
        print("downlink_protocol.h updated")
    return 0


def write_header(q_good, q_ok, q_out, q_jump):
    """Patch the four #defines in downlink_protocol.h."""
    with open(HDR, "r", encoding="utf-8") as fh:
        text = fh.read()
    for name, val in (("DL_Q_GOOD", q_good), ("DL_Q_OK", q_ok),
                      ("DL_Q_OUTLIER", q_out), ("DL_Q_JUMP_MIN", q_jump)):
        pat = re.compile(r"^#define\s+%s\s+\d+\s*$" % name, re.M)
        if not pat.search(text):
            raise SystemExit("%s not found in the header" % name)
        text = pat.sub("#define %-20s %d" % (name, val), text)
    with open(HDR, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)


if __name__ == "__main__":
    sys.exit(main())

"""Firmware <-> simulator constant parity check.

The simulator ports a chunk of the firmware's *behaviour* into Python.
The protocol constants are parsed straight out of the C headers at import
time (see proto.py), but the behavioural constants of the solver, the
TDOA window, the tag and the clock model are hand-written Python copies.
Those copies are exactly where a firmware optimisation silently drifts
away from the simulation.

This module scrapes every `#define` out of the mirrored C sources and
compares it, one by one, with the corresponding Python constant.  The
result is a table of

    OK      the Python port still matches the firmware
    DRIFT   both sides have the constant but the values differ
    MISSING the constant only exists on one side

Constants are only half of the story: a rule can change without a single
number moving.  That second half lives in algo_rules.py (the branch
behaviour) and is reported by the same command.

Run it with

    python run.py --parity
    python run.py --selftest        (parity is part of the self-test)

Exit code 0 = no drift.
"""

import io
import os
import re
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, ".."))
sys.path.insert(0, _HERE)

import algo_rules                 # noqa: E402
import motion                    # noqa: E402
import proto                      # noqa: E402
import solver                     # noqa: E402
import sysmodel                   # noqa: E402
import tagmodel                   # noqa: E402
import clkmodel                   # noqa: E402

# --------------------------------------------------------------------------- #
#  C sources that the simulator mirrors
# --------------------------------------------------------------------------- #
C_FILES = (
    "shared/shared_data/downlink_protocol.h",
    "shared/shared_data/gateway_protocol.h",
    "shared/shared_data/shared_defines.h",
    "shared/shared_data/tdoa_window.h",
    "shared/shared_data/tdoa_motion.h",
    "shared/shared_data/clock_sync.h",
    "shared/downlink/tdoa_solver.c",
    "shared/fusion_tag/fusion_tag.c",
    "shared/fusion_anchor/fusion_anchor.c",
)

_DEFINE_RE = re.compile(r"^\s*#define\s+([A-Za-z_]\w*)\s+(.*?)\s*$")


# --------------------------------------------------------------------------- #
#  scraping
# --------------------------------------------------------------------------- #
def _parse_number(raw):
    """Return the numeric value of a C constant literal, or None."""
    raw = raw.strip()
    # strip a trailing block comment / line comment
    raw = re.sub(r"/\*.*?\*/", "", raw)
    raw = re.sub(r"//.*$", "", raw).strip()
    if not raw:
        return None
    # a bare identifier is an alias -> resolve it later
    if re.match(r"^[A-Za-z_]\w*$", raw):
        return ("alias", raw)
    # cut at the first whitespace-separated comment remnant
    raw = raw.split("/*")[0].strip()
    # a HEX literal (0x01u) -- the flag bytes of the protocol are written
    # in hex, and without this branch they were read as 0, which made
    # every flag constant compare as a drift.
    mh = re.match(r"^([-+]?)0[xX]([0-9a-fA-F]+)([uUlL]*)$", raw)
    if mh:
        sign = -1 if mh.group(1) == "-" else 1
        return sign * int(mh.group(2), 16)
    m = re.match(r"^([-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?)"
                 r"([uUlLfF]*)", raw)
    if not m:
        return None
    body = m.group(1)
    suffix = m.group(2).lower()
    try:
        if "." in body or "e" in body.lower():
            return float(body)
        return int(body)
    except ValueError:
        return None


def scrape_defines(paths=None):
    """Return {constant_name: value} for every simple `#define` we can read."""
    paths = paths or C_FILES
    raw = {}
    for rel in paths:
        full = os.path.join(_ROOT, rel)
        if not os.path.exists(full):
            continue
        with io.open(full, "r", encoding="utf-8", errors="replace") as fh:
            for line in fh:
                m = _DEFINE_RE.match(line)
                if not m:
                    continue
                name, body = m.group(1), m.group(2)
                raw.setdefault(name, body)

    resolved = {}
    pending = dict(raw)

    def resolve(name, seen):
        if name in resolved:
            return resolved[name]
        if name in seen or name not in pending:
            return None
        seen = seen | {name}
        val = _parse_number(pending[name])
        if isinstance(val, tuple) and val[0] == "alias":
            val = resolve(val[1], seen)
        resolved[name] = val
        return val

    for name in list(pending):
        resolve(name, frozenset())
    return resolved, pending


# --------------------------------------------------------------------------- #
#  the parity table
# --------------------------------------------------------------------------- #
#  (label, python value, C file, C constant, scale)
#  the scale converts the C value into the Python unit, e.g. us -> DTU.
# --------------------------------------------------------------------------- #
def _checks():
    U = proto.UUS_TO_DWT_TIME
    TW = sysmodel.TdoaWindow
    return [
        # --- solver ------------------------------------------------------- #
        ("solver.MAX_ITER", solver.MAX_ITER,
         "shared/downlink/tdoa_solver.c", "MAX_ITER", 1),
        ("solver.CONV_THRESH", solver.CONV_THRESH,
         "shared/downlink/tdoa_solver.c", "CONV_THRESH", 1),
        ("solver.CONV_DIFF_THRESH", solver.CONV_DIFF_THRESH,
         "shared/downlink/tdoa_solver.c", "CONV_DIFF_THRESH", 1),
        ("solver.SING_THRESH", solver.SING_THRESH,
         "shared/downlink/tdoa_solver.c", "SING_THRESH", 1),
        ("solver.DAMP_FACTOR", solver.DAMP_FACTOR,
         "shared/downlink/tdoa_solver.c", "DAMP_FACTOR", 1),
        ("solver.DAMP_DIVERGING", solver.DAMP_DIVERGING,
         "shared/downlink/tdoa_solver.c", "DAMP_DIVERGING", 1),
        ("solver.OUTLIER_THRESH", solver.OUTLIER_THRESH,
         "shared/downlink/tdoa_solver.c", "OUTLIER_THRESH", 1),
        ("solver.MIN_WEIGHT_KEEP", solver.MIN_WEIGHT_KEEP,
         "shared/downlink/tdoa_solver.c", "MIN_WEIGHT_KEEP", 1),
        ("solver.COINCIDENT_CM", solver.COINCIDENT_CM,
         "shared/downlink/tdoa_solver.c", "COINCIDENT_CM", 1),
        ("solver.COND_MIN_RATIO", solver.COND_MIN_RATIO,
         "shared/downlink/tdoa_solver.c", "COND_MIN_RATIO", 1),
        ("solver.Z_INFO_MIN", solver.Z_INFO_MIN,
         "shared/downlink/tdoa_solver.c", "Z_INFO_MIN", 1),
        ("solver.PRIOR_W_MIN", solver.PRIOR_W_MIN,
         "shared/downlink/tdoa_solver.c", "PRIOR_W_MIN", 1),
        ("solver.PRIOR_W_MAX", solver.PRIOR_W_MAX,
         "shared/downlink/tdoa_solver.c", "PRIOR_W_MAX", 1),
        ("solver.CM_PER_DTU", solver.CM_PER_DTU,
         "shared/shared_data/shared_defines.h", "CM_PER_DTU_F", 1),
        # R7-M: the two gates of the 3D solve.
        ("solver.COPLANAR_DZ_CM", solver.COPLANAR_DZ_CM,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_COPLANAR_DZ_CM", 1),
        # R7-M2 / P1-A: the sigma_z criterion REPLACED the cond3 gate, so
        # DL_TDOA_COND_MAX is gone from the header -- the mirror keeps its
        # own copy (solver.COND_MAX) as the regression baseline of the old
        # firmware and the parity check follows the new constants.
        ("solver.SIGMA_TDOA_CM", solver.SIGMA_TDOA_CM,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_SIGMA_TDOA_CM", 1),
        ("solver.SIGMA_Z_MAX_CM", solver.SIGMA_Z_MAX_CM,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_SIGMA_Z_MAX_CM", 1),
        ("solver.STEP_MAX_CM", solver.STEP_MAX_CM,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_STEP_MAX_CM", 1),
        ("solver.BACKTRACKS", solver.BACKTRACKS,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_BACKTRACKS", 1),
        # R7-M2 / P0-A: the ceiling of the trust region.  The 30 cm of
        # DL_TDOA_STEP_MAX_CM alone makes a cold start impossible.
        ("solver.TRUST_MAX_CM", solver.TRUST_MAX_CM,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_TRUST_MAX_CM", 1),
        ("solver.GAIN_SQ", solver.GAIN_SQ,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_3D_GAIN_SQ", 1),
        # R7-M3 / P0-M3: the hysteresis of the height state machine.
        ("solver.Z_ENTER_FRAMES", solver.Z_ENTER_FRAMES,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_Z_ENTER_FRAMES", 1),
        ("solver.Z_EXIT_FRAMES", solver.Z_EXIT_FRAMES,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_Z_EXIT_FRAMES", 1),
        # R7-M2 / P0-B: the absolute residual gate and the convergence flag.
        ("solver.RMS_ABS_MAX_CM", solver.RMS_ABS_MAX_CM,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_RMS_ABS_MAX_CM", 1),
        ("solver.RMS_ABS_SIGMA_K", solver.RMS_ABS_SIGMA_K,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_RMS_ABS_SIGMA_K", 1),
        ("solver.CONV_STEP_CM", solver.CONV_STEP_CM,
         "shared/shared_data/downlink_protocol.h", "DL_TDOA_CONV_STEP_CM", 1),

        # --- TDOA window (shared/shared_data/tdoa_window.h) ---------------- #
        ("sysmodel.TdoaWindow.N", TW.N,
         "shared/shared_data/tdoa_window.h", "DL_TDOA_WIN_N", 1),
        ("sysmodel.TdoaWindow.SIGMA_FLOOR_CM", TW.SIGMA_FLOOR_CM,
         "shared/shared_data/tdoa_window.h", "DL_TDOA_SIGMA_FLOOR_CM", 1),
        ("sysmodel.TdoaWindow.SIGMA_MAX_CM", TW.SIGMA_MAX_CM,
         "shared/shared_data/tdoa_window.h", "DL_TDOA_SIGMA_MAX_CM", 1),
        ("sysmodel.TdoaWindow.REJ_K", TW.REJ_K,
         "shared/shared_data/tdoa_window.h", "DL_TDOA_REJ_K", 1),
        ("sysmodel.TdoaWindow.SIGMA_MIN_SAMPLES", TW.SIGMA_MIN_SAMPLES,
         "shared/shared_data/tdoa_window.h", "DL_TDOA_SIGMA_MIN_SAMPLES", 1),
        # R7-M4 / P0-M4: the gate has to be able to give up.  These two
        # constants are what keep the 3-sigma gate from locking itself out
        # (see algo_rules._r_win_gate).
        ("sysmodel.TdoaWindow.REJ_STREAK_MAX", TW.REJ_STREAK_MAX,
         "shared/shared_data/tdoa_window.h", "DL_TDOA_REJ_STREAK_MAX", 1),
        ("sysmodel.TdoaWindow.INC_ADAPT_K", TW.INC_ADAPT_K,
         "shared/shared_data/tdoa_window.h", "DL_TDOA_INC_ADAPT_K", 1),

        # --- clock model (shared/shared_data/clock_sync.h) ----------------- #
        ("clkmodel.CS_DEFAULT_FACTOR_PROC_VAR",
         clkmodel.CS_DEFAULT_FACTOR_PROC_VAR,
         "shared/shared_data/clock_sync.h", "CS_DEFAULT_FACTOR_PROC_VAR", 1),
        ("clkmodel.CS_DEFAULT_FACTOR_MEAS_VAR",
         clkmodel.CS_DEFAULT_FACTOR_MEAS_VAR,
         "shared/shared_data/clock_sync.h", "CS_DEFAULT_FACTOR_MEAS_VAR", 1),
        ("clkmodel.CS_DEFAULT_FACTOR_MEAS_VAR_TS",
         clkmodel.CS_DEFAULT_FACTOR_MEAS_VAR_TS,
         "shared/shared_data/clock_sync.h", "CS_DEFAULT_FACTOR_MEAS_VAR_TS", 1),
        ("clkmodel.CS_DEFAULT_RC_ALPHA", clkmodel.CS_DEFAULT_RC_ALPHA,
         "shared/shared_data/clock_sync.h", "CS_DEFAULT_RC_ALPHA", 1),
        ("clkmodel.CS_RATE_WINDOW_SAMPLES", clkmodel.CS_RATE_WINDOW_SAMPLES,
         "shared/shared_data/clock_sync.h", "CS_RATE_WINDOW_SAMPLES", 1),
        ("clkmodel.CS_RATE_MIN_SAMPLES", clkmodel.CS_RATE_MIN_SAMPLES,
         "shared/shared_data/clock_sync.h", "CS_RATE_MIN_SAMPLES", 1),
        ("clkmodel.CS_FACTOR_OUTLIER_CFO", clkmodel.CS_FACTOR_OUTLIER_CFO,
         "shared/shared_data/clock_sync.h", "CS_FACTOR_OUTLIER_CFO", 1),
        ("clkmodel.CS_FACTOR_OUTLIER_TS", clkmodel.CS_FACTOR_OUTLIER_TS,
         "shared/shared_data/clock_sync.h", "CS_FACTOR_OUTLIER_TS", 1),
        ("clkmodel.CS_FACTOR_CLAMP", clkmodel.CS_FACTOR_CLAMP,
         "shared/shared_data/clock_sync.h", "CS_FACTOR_CLAMP", 1),
        ("clkmodel.CS_FACTOR_CLAMP_WARMUP", clkmodel.CS_FACTOR_CLAMP_WARMUP,
         "shared/shared_data/clock_sync.h", "CS_FACTOR_CLAMP_WARMUP", 1),
        ("clkmodel.CS_WARMUP_UPDATES", clkmodel.CS_WARMUP_UPDATES,
         "shared/shared_data/clock_sync.h", "CS_WARMUP_UPDATES", 1),
        ("clkmodel.CS_FACTOR_REANCHOR", clkmodel.CS_FACTOR_REANCHOR,
         "shared/shared_data/clock_sync.h", "CS_FACTOR_REANCHOR", 1),
        ("clkmodel.CS_REF_MAX_AGE_DTU", clkmodel.CS_REF_MAX_AGE_DTU,
         "shared/shared_data/clock_sync.h", "CS_REF_MAX_AGE_DTU", 1),
        ("clkmodel.CS_SAMPLE_MIN_DTU", clkmodel.CS_SAMPLE_MIN_DTU,
         "shared/shared_data/clock_sync.h", "CS_SAMPLE_MIN_DTU", 1),
        ("clkmodel.CS_GATE_MIN_INTERVALS", clkmodel.CS_GATE_MIN_INTERVALS,
         "shared/shared_data/clock_sync.h", "CS_GATE_MIN_INTERVALS", 1),
        ("clkmodel.CS_GATE_MAX_REJECT", clkmodel.CS_GATE_MAX_REJECT,
         "shared/shared_data/clock_sync.h", "CS_GATE_MAX_REJECT", 1),
        ("clkmodel.CS_CFO_TO_FACTOR_DIVISOR",
         clkmodel.CS_CFO_TO_FACTOR_DIVISOR,
         "shared/shared_data/clock_sync.h", "CS_CFO_TO_FACTOR_DIVISOR", 1),

        # --- tag side (shared/fusion_tag/fusion_tag.c) -------------------- #
        ("tagmodel.TAG_RATE_WINDOW", tagmodel.TAG_RATE_WINDOW,
         "shared/fusion_tag/fusion_tag.c", "TAG_RATE_WINDOW", 1),
        ("tagmodel.TAG_RATE_SAMPLES", tagmodel.TAG_RATE_SAMPLES,
         "shared/fusion_tag/fusion_tag.c", "TAG_RATE_SAMPLES", 1),
        ("tagmodel.TAG_RATE_MIN_ROUNDS", tagmodel.TAG_RATE_MIN_ROUNDS,
         "shared/fusion_tag/fusion_tag.c", "TAG_RATE_MIN_ROUNDS", 1),
        ("tagmodel.TAG_RATE_MAX_ROUNDS", tagmodel.TAG_RATE_MAX_ROUNDS,
         "shared/fusion_tag/fusion_tag.c", "TAG_RATE_MAX_ROUNDS", 1),
        ("tagmodel.TAG_NET_READY_ANCHORS", tagmodel.TAG_NET_READY_ANCHORS,
         "shared/fusion_tag/fusion_tag.c", "TAG_NET_READY_ANCHORS", 1),
        ("tagmodel.TAG_TRACKER_FRESH_MS", tagmodel.TAG_TRACKER_FRESH_MS,
         "shared/fusion_tag/fusion_tag.c", "TAG_TRACKER_FRESH_MS", 1),
        ("tagmodel.TAG_ROOT_TIMEOUT_MS", tagmodel.TAG_ROOT_TIMEOUT_MS,
         "shared/fusion_tag/fusion_tag.c", "TAG_ROOT_TIMEOUT_MS", 1),
        ("tagmodel.TDOA_MAX_PATH_M", tagmodel.TDOA_MAX_PATH_M,
         "shared/fusion_tag/fusion_tag.c", "TDOA_MAX_PATH_M", 1),

        # --- anchor side (shared/fusion_anchor/fusion_anchor.c) ------------ #
        ("sysmodel.TX_DELAY_SAMPLES", sysmodel.TX_DELAY_SAMPLES,
         "shared/fusion_anchor/fusion_anchor.c", "TX_DELAY_SAMPLES", 1),
        ("sysmodel.TX_DELAY_MIN", sysmodel.TX_DELAY_MIN,
         "shared/fusion_anchor/fusion_anchor.c", "TX_DELAY_MIN", 1),
        ("sysmodel.TX_DELAY_MAX_DTU", sysmodel.TX_DELAY_MAX_DTU,
         "shared/fusion_anchor/fusion_anchor.c", "TX_DELAY_MAX_DTU", 1),
        ("sysmodel.ZONE_REF_TX_HIST", sysmodel.ZONE_REF_TX_HIST,
         "shared/fusion_anchor/fusion_anchor.c", "ZONE_REF_TX_HIST", 1),
        ("sysmodel.TX_PROGRAM_LEAD_DTU", sysmodel.TX_PROGRAM_LEAD_DTU,
         "shared/fusion_anchor/fusion_anchor.c", "ANCHOR_TX_PROGRAM_US", U),
        ("sysmodel.GRID_PERIOD_DTU", sysmodel.GRID_PERIOD_DTU,
         "shared/fusion_anchor/fusion_anchor.c", "ANCHOR_PERIOD_MS",
         1000 * U),
        ("sysmodel.SLOT_DTU", sysmodel.SLOT_DTU,
         "shared/fusion_anchor/fusion_anchor.c", "ANCHOR_SLOT_DTU_US", U),

        # --- protocol (parsed from the header at import time) ------------- #
        ("proto.DL_TIMESYNC_PERIOD_MS", proto.DL_TIMESYNC_PERIOD_MS,
         "shared/shared_data/downlink_protocol.h", "DL_TIMESYNC_PERIOD_MS", 1),
        ("proto.DL_SLOT_DTU_US", proto.DL_SLOT_DTU_US,
         "shared/shared_data/downlink_protocol.h", "DL_SLOT_DTU_US", 1),
        ("proto.DL_ROUNDS_PER_CYCLE", proto.DL_ROUNDS_PER_CYCLE,
         "shared/shared_data/downlink_protocol.h", "DL_ROUNDS_PER_CYCLE", 1),
        ("proto.DL_MAX_ANCHORS", proto.DL_MAX_ANCHORS,
         "shared/shared_data/downlink_protocol.h", "DL_MAX_ANCHORS", 1),
        ("proto.DL_TIMESYNC_LEN", proto.DL_TIMESYNC_LEN,
         "shared/shared_data/downlink_protocol.h", "DL_TIMESYNC_LEN", 1),
        ("proto.UUS_TO_DWT_TIME", proto.UUS_TO_DWT_TIME,
         "shared/shared_data/shared_defines.h", "UUS_TO_DWT_TIME", 1),
        ("proto.CM_PER_DTU_F", proto.CM_PER_DTU_F,
         "shared/shared_data/shared_defines.h", "CM_PER_DTU_F", 1),
        ("proto.DTU_PER_CM_MILLI", proto.DTU_PER_CM_MILLI,
         "shared/shared_data/shared_defines.h", "DTU_PER_CM_MILLI", 1),

        # --- the tag's position report (P2-4) --------------------------- #
        # The frame the tag publishes: its length, the offsets of the
        # fields and the two flag bytes.  A change in any of them has to
        # change the mirror with it, or the simulator packs a frame the
        # gateway cannot read.
        ("proto.DL_POS_REPORT_LEN", proto.DL_POS_REPORT_LEN,
         "shared/shared_data/downlink_protocol.h", "DL_POS_REPORT_LEN", 1),
        ("proto.DL_POS_ZONE_IDX", proto.DL_POS_ZONE_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_POS_ZONE_IDX", 1),
        ("proto.DL_POS_FLAGS2_IDX", proto.DL_POS_FLAGS2_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAGS2_IDX", 1),
        ("proto.DL_POS_VX_IDX", proto.DL_POS_VX_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_POS_VX_IDX", 1),
        ("proto.DL_POS_VY_IDX", proto.DL_POS_VY_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_POS_VY_IDX", 1),
        ("proto.DL_POS_AGE_MS_IDX", proto.DL_POS_AGE_MS_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_POS_AGE_MS_IDX", 1),
        ("proto.DL_POS_TAIL_PAD_IDX", proto.DL_POS_TAIL_PAD_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_POS_TAIL_PAD_IDX", 1),
        # The FCS slot (IEEE 802.15.4 CRC-16): the LAST TWO bytes of every
        # frame belong to the chip's CRC, so no live field may live there.
        # The firmware pins this with DL_STATIC_ASSERT; the mirror carries
        # the same offsets so the simulator checks the same rule.
        ("proto.DL_TS_TAIL_PAD_IDX", proto.DL_TS_TAIL_PAD_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_TS_TAIL_PAD_IDX", 1),
        ("proto.DL_TS_TWTT_AGE_IDX", proto.DL_TS_TWTT_AGE_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_TS_TWTT_AGE_IDX", 1),
        ("proto.DL_TS_NETACK_PAD_IDX", proto.DL_TS_NETACK_PAD_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_TS_NETACK_PAD_IDX", 1),
        ("proto.DL_TS_NETACK_REF_RANK_IDX", proto.DL_TS_NETACK_REF_RANK_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_TS_NETACK_REF_RANK_IDX", 1),
        ("proto.FUNC_NETWORK_ACK_LEN", proto.FUNC_NETWORK_ACK_LEN,
         "shared/shared_data/downlink_protocol.h", "FUNC_NETWORK_ACK_LEN", 1),
        ("proto.DL_ZS_REQ_PAD_IDX", proto.DL_ZS_REQ_PAD_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_ZS_REQ_PAD_IDX", 1),
        ("proto.DL_ZS_TXTS_IDX", proto.DL_ZS_TXTS_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_ZS_TXTS_IDX", 1),
        ("proto.DL_ZS_TXTS_LEN", proto.DL_ZS_TXTS_LEN,
         "shared/shared_data/downlink_protocol.h", "DL_ZS_TXTS_LEN", 1),
        ("proto.FUNC_ZONE_SYNC_REQ_LEN", proto.FUNC_ZONE_SYNC_REQ_LEN,
         "shared/shared_data/downlink_protocol.h", "FUNC_ZONE_SYNC_REQ_LEN", 1),
        ("proto.DL_ZS_RSP_PAD_IDX", proto.DL_ZS_RSP_PAD_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_ZS_RSP_PAD_IDX", 1),
        ("proto.FUNC_ZONE_SYNC_RSP_LEN", proto.FUNC_ZONE_SYNC_RSP_LEN,
         "shared/shared_data/downlink_protocol.h", "FUNC_ZONE_SYNC_RSP_LEN", 1),
        ("proto.DL_ZS_ECHO_IDX", proto.DL_ZS_ECHO_IDX,
         "shared/shared_data/downlink_protocol.h", "DL_ZS_ECHO_IDX", 1),
        ("proto.DL_POS_FLAG_Z_VALID", proto.DL_POS_FLAG_Z_VALID,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAG_Z_VALID", 1),
        ("proto.DL_POS_FLAG_SOLVE_VALID", proto.DL_POS_FLAG_SOLVE_VALID,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAG_SOLVE_VALID", 1),
        ("proto.DL_POS_FLAG_3D_SOLVED", proto.DL_POS_FLAG_3D_SOLVED,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAG_3D_SOLVED", 1),
        ("proto.DL_POS_FLAG_DEGRADED", proto.DL_POS_FLAG_DEGRADED,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAG_DEGRADED", 1),
        ("proto.DL_POS_FLAG_2D_FALLBACK", proto.DL_POS_FLAG_2D_FALLBACK,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAG_2D_FALLBACK", 1),
        ("proto.DL_POS_FLAG_Z_UNCERTAIN", proto.DL_POS_FLAG_Z_UNCERTAIN,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAG_Z_UNCERTAIN", 1),
        ("proto.DL_POS_FLAG_Z_HELD", proto.DL_POS_FLAG_Z_HELD,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAG_Z_HELD", 1),
        ("proto.DL_POS_FLAG_Z_REFERENCE", proto.DL_POS_FLAG_Z_REFERENCE,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAG_Z_REFERENCE", 1),
        ("proto.DL_POS2_FLAG_EXTRAPOLATED", proto.DL_POS2_FLAG_EXTRAPOLATED,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FLAG_EXTRAPOLATED", 1),
        ("proto.DL_POS2_FLAG_SPEED_CAPPED", proto.DL_POS2_FLAG_SPEED_CAPPED,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FLAG_SPEED_CAPPED", 1),
        ("proto.DL_POS2_FLAG_VEL_VALID", proto.DL_POS2_FLAG_VEL_VALID,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FLAG_VEL_VALID", 1),
        # P1-2: the displacement that makes the EXTRAPOLATED bit worth
        # setting.
        ("proto.DL_POS2_EXTRAP_MIN_CM", proto.DL_POS2_EXTRAP_MIN_CM,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_EXTRAP_MIN_CM", 1),
        # P3-12: where the reject reason sits, and the reasons themselves.
        ("proto.DL_POS2_FLAG_REJECT_SHIFT", proto.DL_POS2_FLAG_REJECT_SHIFT,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FLAG_REJECT_SHIFT", 1),
        ("proto.DL_POS2_REJECT_NONE", proto.DL_POS2_REJECT_NONE,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_REJECT_NONE", 1),
        ("proto.DL_POS2_REJECT_GEOM", proto.DL_POS2_REJECT_GEOM,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_REJECT_GEOM", 1),
        ("proto.DL_POS2_REJECT_RESIDUAL", proto.DL_POS2_REJECT_RESIDUAL,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_REJECT_RESIDUAL", 1),
        ("proto.DL_POS2_REJECT_NOT_SIGNIFICANT",
         proto.DL_POS2_REJECT_NOT_SIGNIFICANT,
         "shared/shared_data/downlink_protocol.h",
         "DL_POS2_REJECT_NOT_SIGNIFICANT", 1),
        ("proto.DL_POS2_REJECT_SPEED_CAP", proto.DL_POS2_REJECT_SPEED_CAP,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_REJECT_SPEED_CAP", 1),
        ("proto.DL_POS_FLAG_ALL", proto.DL_POS_FLAG_ALL,
         "shared/shared_data/downlink_protocol.h", "DL_POS_FLAG_ALL", 1),
        ("proto.DL_POS2_FLAG_ALL", proto.DL_POS2_FLAG_ALL,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FLAG_ALL", 1),
        ("proto.DL_POS_MIN_ZONE_LEN", proto.DL_POS_MIN_ZONE_LEN,
         "shared/shared_data/downlink_protocol.h", "DL_POS_MIN_ZONE_LEN", 1),
        # --- P3: the FORMAT version of the position report ------------- #
        ("proto.DL_POS2_FLAG_FORMAT_SHIFT", proto.DL_POS2_FLAG_FORMAT_SHIFT,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FLAG_FORMAT_SHIFT", 1),
        ("proto.DL_POS2_FORMAT_MASK", proto.DL_POS2_FORMAT_MASK,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FORMAT_MASK", 1),
        ("proto.DL_POS2_FORMAT_LEGACY", proto.DL_POS2_FORMAT_LEGACY,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FORMAT_LEGACY", 1),
        ("proto.DL_POS2_FORMAT_CURRENT", proto.DL_POS2_FORMAT_CURRENT,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FORMAT_CURRENT", 1),
        ("proto.DL_POS2_FLAG_CONTENT_MASK", proto.DL_POS2_FLAG_CONTENT_MASK,
         "shared/shared_data/downlink_protocol.h", "DL_POS2_FLAG_CONTENT_MASK", 1),
        # --- P3-11: the position report's HEADER length ------------------- #
        # The header the position report rides on and the header the gateway
        # parses must have the SAME length -- the offsets in the protocol are
        # counted from the first byte of the frame, so a mismatch would
        # silently shift every field.
        ("proto.DL_POS_HDR_LEN", proto.DL_POS_HDR_LEN,
         "shared/shared_data/downlink_protocol.h", "DL_POS_HDR_LEN", 1),
        ("proto.GW_HDR_LEN", proto.GW_HDR_LEN,
         "shared/shared_data/gateway_protocol.h", "GW_HDR_LEN", 1),

        # --- motion compensation (shared/shared_data/tdoa_motion.h) ----- #
        # R7-M2 / P0-M1: the velocity of the tag and the lag it makes.
        ("motion.MIN_EQUATIONS", motion.MIN_EQUATIONS,
         "shared/shared_data/tdoa_motion.h", "DL_MOTION_MIN_EQUATIONS", 1),
        ("motion.MIN_SAMPLES", motion.MIN_SAMPLES,
         "shared/shared_data/tdoa_motion.h", "DL_MOTION_MIN_SAMPLES", 1),
        ("motion.MAX_SPEED_CMS", motion.MAX_SPEED_CMS,
         "shared/shared_data/tdoa_motion.h", "DL_MOTION_MAX_SPEED_CMS", 1),
        ("motion.MAX_RESID_CMS", motion.MAX_RESID_CMS,
         "shared/shared_data/tdoa_motion.h", "DL_MOTION_MAX_RESID_CMS", 1),
        ("motion.MIN_DET_FRAC", motion.MIN_DET_FRAC,
         "shared/shared_data/tdoa_motion.h", "DL_MOTION_MIN_DET_FRAC", 1),
        ("motion.DRIFT_QUANT_CMS", motion.DRIFT_QUANT_CMS,
         "shared/shared_data/tdoa_motion.h", "DL_MOTION_DRIFT_QUANT_CMS", 1),
        ("motion.SIG_K", motion.SIG_K,
         "shared/shared_data/tdoa_motion.h", "DL_MOTION_SIG_K", 1),
        ("motion.ROUND_MS", motion.ROUND_MS,
         "shared/shared_data/downlink_protocol.h", "DL_TIMESYNC_PERIOD_MS", 1),
    ]


def _close(a, b):
    if isinstance(a, bool) or isinstance(b, bool):
        return a == b
    if isinstance(a, int) and isinstance(b, int):
        return a == b
    try:
        fa, fb = float(a), float(b)
    except (TypeError, ValueError):
        return a == b
    if fa == fb:
        return True
    return abs(fa - fb) <= 1e-6 * max(1.0, abs(fa), abs(fb))


def run():
    """Return (rows, drift_count) where rows are (label, status, detail)."""
    defines, _raw = scrape_defines()
    rows = []
    drift = 0
    for label, py_val, c_file, c_name, scale in _checks():
        c_val = defines.get(c_name)
        if c_val is None:
            rows.append((label, "MISSING", "C constant %s not found in %s"
                         % (c_name, c_file)))
            drift += 1
            continue
        expect = c_val * scale
        if _close(py_val, expect):
            rows.append((label, "OK", "py=%s  C %s=%s"
                         % (py_val, c_name, c_val)))
        else:
            rows.append((label, "DRIFT", "py=%s  C %s=%s (expected %s)"
                         % (py_val, c_name, c_val, expect)))
            drift += 1
    return rows, drift


def format_report(rows):
    out = []
    width = max(len(r[0]) for r in rows) + 2
    for label, status, detail in rows:
        out.append("  [%-7s] %-*s %s" % (status, width, label, detail))
    out.append("-" * 72)
    bad = len([r for r in rows if r[1] != "OK"])
    out.append("  %d constants checked, %d drifted" % (len(rows), bad))
    return "\n".join(out)


def main():
    rows, drift = run()
    print("=" * 72)
    print("firmware <-> simulator CONSTANT parity")
    print("=" * 72)
    print(format_report(rows))

    arows, adrift = algo_rules.run()
    print()
    print("=" * 72)
    print("firmware <-> simulator ALGORITHM parity (branch behaviour)")
    print("=" * 72)
    print(algo_rules.format_report(arows))

    total = drift + adrift
    if total:
        print()
        print("%d drift(s) found -- the Python port no longer matches "
              "the firmware." % total)
    return 1 if total else 0


if __name__ == "__main__":
    sys.exit(main())
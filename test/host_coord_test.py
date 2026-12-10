"""Host-side checks for the coordinate logic of the upper computer
(the R6 review round: H1 / H2 / H3 / H5).

The upper computer has no unit tests of its own; these are the cases that
are easy to get wrong and impossible to see on the screen:

  * H3 — the coincidence criterion is floor-aware and HORIZONTAL, so an
    anchor on the floor above may sit at the same (x, y);
  * H2 — the anchor set is chosen with is_anchor_device(), so a flipped
    type does not drop a configured anchor;
  * H1 — the parameter indicator counts the sticky anchors and keeps the
    anchor's own "I have no coordinate" above the host's copy;
  * H5 — a learned coordinate never overwrites the operator's own.

Run from the repository root:

    python test/host_coord_test.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "uwb_gateway_py"))
import uwb_host as H

FAILED = []


def check(name, cond, extra=""):
    if cond:
        print(f"  ok   {name}")
    else:
        print(f"  FAIL {name} {extra}")
        FAILED.append(name)


# ── H3: the coincidence criterion is floor-aware and horizontal ─────────
others = {
    "AAAA": (0.0, 0.0, 0.0),      # same floor
    "BBBB": (10.0, 0.0, 0.0),
    "CCCC": (20.0, 0.0, 0.0),
}
# 1. same floor, 0.30 m apart horizontally -> refused
r, d, w = H._coord_sanity((0.30, 0.0, 0.0), others)
check("H3 same floor 0.30 m is refused", r == "TOOCLOSE", f"got {r}")

# 2. same x/y but 3 m higher -> a different floor -> allowed
r, d, w = H._coord_sanity((0.0, 0.0, 3.0), others)
check("H3 other floor, same (x,y) is allowed", r is None, f"got {r} {d}")

# 3. same floor, 0.80 m apart -> allowed
r, d, w = H._coord_sanity((0.80, 0.0, 0.0), others)
check("H3 same floor 0.80 m is allowed", r is None, f"got {r}")

# 4. the layer boundary: 0.49 m of height difference is still "the same
#    floor", 0.51 m is not
r, d, w = H._coord_sanity((0.0, 0.0, 0.49), others)
check("H3 0.49 m height difference is the same floor", r == "TOOCLOSE", f"got {r}")
r, d, w = H._coord_sanity((0.0, 0.0, 0.51), others)
check("H3 0.51 m height difference is another floor", r is None, f"got {r}")

# ── H2: the anchor set is chosen with is_anchor_device() ────────────────
H.S.devices = {
    "AAAA": {"type": "ANCHOR", "ax": 0.0, "ay": 0.0, "az": 0.0},
    "T001": {"type": "ANCHOR", "is_anchor": True, "ax": 5.0, "ay": 0.0, "az": 0.0},
    "T002": {"type": "TAG", "ax": 9.0, "ay": 0.0, "az": 0.0},
}
o = H._coord_others()
check("H2 flipped type still counts as an anchor",
      set(o.keys()) == {"AAAA", "T001"}, f"got {sorted(o.keys())}")

# ── H1: the parameter indicator uses the sticky flag and two flags ───────
H.S.devices = {
    "AAAA": {"type": "ANCHOR", "coord_ok": True},
    "T001": {"type": "ANCHOR", "is_anchor": True, "coord_ok": False},
    "T002": {"type": "ANCHOR", "is_anchor": True, "coord_known": True},
    "T003": {"type": "ANCHOR", "coord_ok": True},
}
txt, col = H.param_sync_status()
check("H1 four anchors are counted", txt.startswith("参数同步 3/4"), f"got {txt!r}")

H.S.devices = {
    "AAAA": {"type": "ANCHOR", "coord_ok": False, "coord_known": True},
}
txt, col = H.param_sync_status()
check("H1 the anchor's own 'no coordinate' wins", txt.startswith("参数同步 0/1"),
      f"got {txt!r}")

# ── H5: +COORDLEARN does not overwrite the operator's coordinate ─────────
H.S.devices = {
    "AAAA": {"type": "ANCHOR", "ax": 1.0, "ay": 2.0, "az": 0.0, "coord_ok": True},
}
H.S.anchor_coords = {"AAAA": (1.0, 2.0, 0.0)}
H.S._dirty = False
H.handle_coord_learn(["+COORDLEARN", "AAAA", "9.00", "9.00", "0.00"])
d = H.S.devices["AAAA"]
check("H5 the operator's coordinate is kept",
      (d["ax"], d["ay"]) == (1.0, 2.0), f"got {d['ax']},{d['ay']}")
check("H5 the learned coordinate is kept aside",
      (d["gw_ax"], d["gw_ay"]) == (9.0, 9.0), f"got {d.get('gw_ax')},{d.get('gw_ay')}")

# an anchor the host knows nothing about -> the learned value is adopted
H.S.devices = {}
H.S.anchor_coords = {}
H.handle_coord_learn(["+COORDLEARN", "BBBB", "3.00", "4.00", "0.50"])
d = H.S.devices.get("BBBB")
check("H5 an unknown anchor adopts the learned coordinate",
      d is not None and (d["ax"], d["ay"], d["az"]) == (3.0, 4.0, 0.5),
      f"got {d}")
check("H5 the adopted anchor is marked as an anchor",
      d is not None and H.is_anchor_device(d))

# a malformed line must not raise (it would kill the serial poll loop)
H.handle_coord_learn(["+COORDLEARN", "CCCC", "x", "y", "z"])
check("H5 a malformed line is ignored", "CCCC" not in H.S.devices)

# ── H4: the low-confidence marker is a TIMER, not a flag ─────────────────
import time


def _tag(**kw):
    d = {"trail": [], "type": "TAG"}
    d.update(kw)
    return d


def _pos(uid, x, y, z=0.0, q=800, zone=255, seq=1):
    return ["+POS", uid, str(x), str(y), str(z), str(q),
            "1", "10", str(seq), str(zone)]


H.S.devices = {"T100": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.S.last_update = {}
H.S.timed_out = set()

# a zone switch: the marker goes up
H.handle_pos(_pos("T100", 5.0, 5.0, zone=1))
d = H.S.devices["T100"]
check("H4 a zone switch marks the frame low-confidence", d.get("low_conf") == 1,
      f"got {d.get('low_conf')}")

# the NEXT frame is an ordinary one — the marker must stay up (it used to
# be cleared by the very next frame, i.e. it blinked for 50 ms)
H.handle_pos(_pos("T100", 5.1, 5.1, zone=1, seq=2))
d = H.S.devices["T100"]
check("H4 the marker survives the frames after the switch",
      d.get("low_conf") == 1, f"got {d.get('low_conf')}")

# the hold expires
d["low_conf_until"] = time.time() - 0.01
H.handle_pos(_pos("T100", 5.2, 5.2, zone=1, seq=3))
d = H.S.devices["T100"]
check("H4 the marker expires after the hold", d.get("low_conf") == 0,
      f"got {d.get('low_conf')}")

# a no-fix frame does not clear the marker either
H.S.devices = {"T100": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos("T100", 5.0, 5.0, zone=1))
H.handle_pos(_pos("T100", 0.0, 0.0, q=65535, zone=1, seq=2))
d = H.S.devices["T100"]
check("H4 a no-fix frame does not clear the marker", d.get("low_conf") == 1,
      f"got {d.get('low_conf')}")

# the zone-switch step is capped: after a long gap the position may not
# jump all the way to the new zone's coordinates
H.S.devices = {"T100": _tag(x=0.0, y=0.0, zone=0,
                            last_acc_t=time.time() - 5.0)}
H.handle_pos(_pos("T100", 10.0, 0.0, zone=1))
d = H.S.devices["T100"]
check("H4 the zone-switch step is capped",
      0.0 < d["x"] <= 3.5 + 1e-6, f"got x={d['x']}")

# ── H6: the layout is recognised from EVERY anchor with a coordinate ─────
H.S.devices = {
    "A001": {"type": "ANCHOR", "is_anchor": True, "rank": 1, "coord_ok": True,
             "ax": 0.0, "ay": 0.0, "az": 0.0},
    "A002": {"type": "ANCHOR", "is_anchor": True, "rank": 2, "coord_ok": True,
             "ax": 10.0, "ay": 0.0, "az": 0.0},
    "A003": {"type": "ANCHOR", "is_anchor": True, "rank": 3, "coord_ok": True,
             "ax": 20.0, "ay": 0.0, "az": 0.0},
    # the fourth anchor is OFF the line and has no measured TWTT edge
    "A004": {"type": "ANCHOR", "is_anchor": True, "rank": 4, "coord_ok": True,
             "ax": 10.0, "ay": 8.0, "az": 0.0},
}
xyz = H._anchor_xyz_map()
check("H6 every anchor with a coordinate is in the map",
      sorted(xyz.keys()) == [1, 2, 3, 4], f"got {sorted(xyz.keys())}")
pts_all = [xyz[r] for r in sorted(xyz.keys())]
check("H6 the layout is NOT 1-D once the off-line anchor counts",
      H._layout_is_1d(pts_all) is False)
check("H6 the layout WOULD be 1-D on the measured edges alone",
      H._layout_is_1d([xyz[1], xyz[2], xyz[3]]) is True)

# ── H7: the quality thresholds come from the gateway ─────────────────────
# The numbers live in the firmware (shared/shared_data/downlink_protocol.h)
# and the gateway reports them.  These checks make sure the host really
# uses the gateway's numbers and does not quietly keep its own.

import re

REPO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
_hdr = open(os.path.join(REPO, "shared", "shared_data",
                          "downlink_protocol.h"), encoding="utf-8").read()


def _hdr_const(name):
    m = re.search(r"^#define\s+%s\s+(\d+)" % name, _hdr, re.M)
    return int(m.group(1)) if m else None


check("H7 the host's fallback numbers are the header's numbers",
      H.Q_GOOD == _hdr_const("DL_Q_GOOD")
      and H.Q_OK == _hdr_const("DL_Q_OK")
      and H.Q_OUTLIER == _hdr_const("DL_Q_OUTLIER")
      and H.Q_JUMP_MIN == _hdr_const("DL_Q_JUMP_MIN")
      and H.Q_CALIB_ID == _hdr_const("DL_Q_CALIB_ID"),
      f"host {H.Q_GOOD}/{H.Q_OK}/{H.Q_OUTLIER}/{H.Q_JUMP_MIN}"
      f"/{H.Q_CALIB_ID} "
      f"header {_hdr_const('DL_Q_GOOD')}/{_hdr_const('DL_Q_OK')}"
      f"/{_hdr_const('DL_Q_OUTLIER')}/{_hdr_const('DL_Q_JUMP_MIN')}"
      f"/{_hdr_const('DL_Q_CALIB_ID')}")

# the gateway answers with the version the host knows: its numbers win
H.S.q_thresholds.update({"good": 900, "ok": 500, "outlier": 100,
                         "jump_min": 200, "calib_id": H.Q_CALIB_ID,
                         "from_gateway": False})
H.handle_calib(["+CALIB", "900", "500", "100", str(H.Q_CALIB_ID), "200"])
check("H7 the gateway's thresholds are adopted",
      H.S.q_thresholds["good"] == 900 and H.S.q_thresholds["ok"] == 500
      and H.S.q_thresholds["outlier"] == 100
      and H.S.q_thresholds["jump_min"] == 200
      and H.S.q_thresholds["from_gateway"] is True,
      f"got {H.S.q_thresholds}")

# an old gateway sends four fields: the jump protection falls back to the
# built-in value, and says so
H.S.q_thresholds.update({"good": 900, "ok": 500, "outlier": 100,
                         "jump_min": 200, "calib_id": H.Q_CALIB_ID,
                         "from_gateway": False})
H.handle_calib(["+CALIB", "900", "500", "100", str(H.Q_CALIB_ID)])
check("H7 an old gateway leaves the jump bar at the built-in value",
      H.S.q_thresholds["jump_min"] == max(H.Q_JUMP_MIN, 101)
      and H.S.q_thresholds["outlier"] == 100,
      f"got {H.S.q_thresholds}")

# the outlier test uses the LOADED threshold, not the compiled-in one
H.S.q_thresholds.update({"good": 900, "ok": 500, "outlier": 400,
                         "jump_min": 100, "calib_id": 7,
                         "from_gateway": False})
H.S.devices = {"T200": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos("T200", 10.0, 0.0, q=450, zone=0))     # 450 >= 400 -> kept
d = H.S.devices["T200"]
check("H7 a fix above the loaded outlier threshold is kept",
      d.get("dropped", 0) == 0 and d["x"] > 1.0, f"got {d}")

H.S.devices = {"T200": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos("T200", 10.0, 0.0, q=350, zone=0))     # 350 < 400 -> dropped
d = H.S.devices["T200"]
check("H7 a fix below the loaded outlier threshold is dropped",
      d.get("dropped", 0) == 1, f"got {d.get('dropped')}")

# a different calibration version is not an error — the gateway's numbers
# are still the ones in use
H.S.q_thresholds.update({"good": 900, "ok": 500, "outlier": 400,
                         "jump_min": 100, "calib_id": 7,
                         "from_gateway": False})
H.handle_calib(["+CALIB", "800", "450", "150", "99", "200"])
check("H7 a foreign calib_id does not keep the old numbers",
      H.S.q_thresholds["outlier"] == 150 and H.S.q_thresholds["from_gateway"],
      f"got {H.S.q_thresholds}")

# bands out of order are not trusted: the fallback stays in use
H.S.q_thresholds.update({"good": 900, "ok": 500, "outlier": 400,
                         "jump_min": 100, "calib_id": 7,
                         "from_gateway": True})
H.handle_calib(["+CALIB", "300", "800", "500", "7", "100"])
check("H7 bands out of order are refused",
      H.S.q_thresholds["outlier"] == 400, f"got {H.S.q_thresholds}")

# the jump bar must sit between the outlier bar and the ok bar
H.handle_calib(["+CALIB", "900", "500", "100", "7", "600"])
check("H7 a jump bar above the ok bar is refused",
      H.S.q_thresholds["jump_min"] == 100, f"got {H.S.q_thresholds}")

# a malformed line must not raise
H.handle_calib(["+CALIB", "x", "y", "z", "w"])
check("H7 a malformed line is ignored", H.S.q_thresholds["outlier"] == 400,
      f"got {H.S.q_thresholds}")

# ── A: the two bars are two different questions ─────────────────────────────
# With the real numbers (956 / 497 / 1 / 4):
H.S.q_thresholds.update({"good": H.Q_GOOD, "ok": H.Q_OK,
                         "outlier": H.Q_OUTLIER, "jump_min": H.Q_JUMP_MIN,
                         "calib_id": H.Q_CALIB_ID, "from_gateway": True})

# A fix the outlier bar rejects is not taken AT ALL — not even when it did
# not move.  Before R7-A nothing rejected on the quality alone, so a
# garbage fix that landed near the previous position was smoothed in.
H.S.devices = {"T300": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos("T300", 0.05, 0.0, q=0, zone=0))      # 0 < 1 -> refused
d = H.S.devices["T300"]
check("A a worthless fix is refused even when it does not jump",
      d.get("dropped", 0) == 1 and d["x"] == 0.0,
      f"got dropped={d.get('dropped')} x={d.get('x')}")

# a jump with a middling quality is KEPT: it may really be a moving tag
H.S.devices = {"T300": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos("T300", 10.0, 0.0, q=300, zone=0))     # 300 >= 4 -> kept
d = H.S.devices["T300"]
check("A a jump with a middling quality is kept",
      d.get("dropped", 0) == 0 and d["x"] > 1.0,
      f"got dropped={d.get('dropped')} x={d.get('x')}")

# a jump with a hopeless quality is dropped by the jump protection
H.S.devices = {"T300": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos("T300", 10.0, 0.0, q=2, zone=0))       # 2 < 4 -> dropped
d = H.S.devices["T300"]
check("A a jump below the jump bar is dropped",
      d.get("dropped", 0) == 1 and d["x"] == 0.0,
      f"got dropped={d.get('dropped')} x={d.get('x')}")

# back to the fallback for the tests that follow
H.S.q_thresholds.update({"good": H.Q_GOOD, "ok": H.Q_OK,
                         "outlier": H.Q_OUTLIER, "jump_min": H.Q_JUMP_MIN,
                         "calib_id": H.Q_CALIB_ID, "from_gateway": False})

# ── B: the coordinate-conflict closed loop ────────────────────────────────
# The gateway hears every beacon and a beacon carries the anchor's own
# coordinate, so it can notice — without being asked — that an anchor holds
# a different coordinate than the gateway believes.  The host must turn
# that into a state that BLOCKS the network formation.

H.S.devices = {
    "A001": {"type": "ANCHOR", "is_anchor": True, "ax": 1.0, "ay": 2.0,
             "az": 0.0, "coord_ok": True, "coord_known": True},
}
H.S.anchor_coords = {"A001": (1.0, 2.0, 0.0)}
H.S._dirty = False

# a conflict: the gateway says (1,2,0), the anchor says (5,2,0)
H.handle_coord_conflict(["+COORDCONFLICT", "A001", "1.00", "2.00", "0.00",
                         "5.00", "2.00", "0.00"])
d = H.S.devices["A001"]
check("B a conflict is recorded", d.get("coord_conflict") is True, f"got {d}")
check("B a conflict makes the anchor unusable", d.get("coord_ok") is False,
      f"got {d.get('coord_ok')}")
check("B a conflict keeps the coordinate known", d.get("coord_known") is True)
check("B a conflicting anchor cannot join the network",
      H.anchor_can_join(d) is False)

# the indicator has a red third state
txt, col = H.param_sync_status()
check("B the indicator names the conflict",
      "坐标冲突" in txt and col == H.C["red"], f"got {txt!r} {col}")

# the anchor's own "I have a coordinate" flag must NOT clear the conflict
H.handle_coordstat(["+COORDSTAT", "A001", "1"])
d = H.S.devices["A001"]
check("B 'I have a coordinate' does not clear a conflict",
      d.get("coord_conflict") is True and d.get("coord_ok") is False,
      f"got {d}")

# the conflict goes away when the two sides agree again
H.handle_coord_conflict(["+COORDCONFLICT", "A001", "1.00", "2.00", "0.00",
                         "1.00", "2.00", "0.00"])
d = H.S.devices["A001"]
check("B an agreeing pair clears the conflict",
      d.get("coord_conflict") is False and d.get("coord_ok") is True,
      f"got {d}")
check("B a cleared conflict lets the anchor join again",
      H.anchor_can_join(d) is True)

# a learned coordinate that differs from the operator's is a conflict too
H.S.devices = {
    "A002": {"type": "ANCHOR", "ax": 1.0, "ay": 2.0, "az": 0.0,
             "coord_ok": True, "coord_known": True},
}
H.handle_coord_learn(["+COORDLEARN", "A002", "7.00", "2.00", "0.00"])
d = H.S.devices["A002"]
check("B a learned coordinate that differs is a conflict",
      d.get("coord_conflict") is True and d.get("coord_ok") is False,
      f"got {d}")
check("B a conflicting learned anchor cannot join",
      H.anchor_can_join(d) is False)

# an anchor with no coordinate at all is a different state and is also
# refused — but it is NOT a conflict
H.S.devices = {"A003": {"type": "ANCHOR", "ax": None, "ay": None}}
check("B an anchor without a coordinate cannot join",
      H.anchor_can_join(H.S.devices["A003"]) is False)
H.handle_coordstat(["+COORDSTAT", "A003", "0"])
check("B 'no coordinate' is not a conflict",
      H.S.devices["A003"].get("coord_conflict") is not True,
      f"got {H.S.devices['A003']}")

# ── B: the formation is HARD-refused, and only one question is asked ─────
diffs = [("A001", (1.0, 2.0, 0.0), (5.0, 2.0, 0.0))]
check("B no difference forms the network",
      H.coord_check_decision([]) == "form")
check("B a difference offers the rewrite",
      H.coord_check_decision(diffs, answer=True) == "rewrite")
check("B refusing the rewrite rejects the network",
      H.coord_check_decision(diffs, answer=False) == "reject")
check("B a difference after the rewrite rejects the network",
      H.coord_check_decision(diffs, rewritten=True, answer=True) == "reject")
check("B there is no path that forms the network with a difference",
      H.coord_check_decision(diffs, rewritten=True, answer=False) == "reject")

# ── C: the coordinate survives the power cycle ───────────────────────────
# The anchor keeps its coordinate in its own flash (R7-C) and the gateway
# keeps its BELIEF about the anchors in its own flash page.  The host's
# copy is the SECOND LAYER: an anchor whose flash store is empty or
# broken says "I have no coordinate", and the host writes its copy back
# before the network is formed.

# an anchor that has its own coordinate is not written again
H.S.devices = {
    "A010": {"type": "ANCHOR", "rank": 10, "ax": 1.0, "ay": 2.0, "az": 0.0,
             "coord_ok": True, "coord_known": True},
}
check("C an anchor with its own coordinate is not written again",
      H.coord_fill_targets(H.S.devices) == {}, f"got {H.coord_fill_targets(H.S.devices)}")

# an anchor whose flash store is empty: the host knows the coordinate
H.S.devices = {
    "A011": {"type": "ANCHOR", "rank": 11, "ax": 1.0, "ay": 2.0, "az": 0.5,
             "coord_ok": False, "coord_known": True},
}
check("C an anchor without its own coordinate is written again",
      H.coord_fill_targets(H.S.devices) == {"A011": (1.0, 2.0, 0.5)},
      f"got {H.coord_fill_targets(H.S.devices)}")
check("C the anchor that needs a fill is recognised",
      H.coord_needs_fill(H.S.devices["A011"]) is True)
check("C an anchor with a coordinate does not need a fill",
      H.coord_needs_fill({"coord_ok": True, "ax": 1.0, "ay": 2.0}) is False)

# an anchor the host knows nothing about cannot be filled
H.S.devices = {
    "A012": {"type": "ANCHOR", "rank": 12, "ax": None, "ay": None,
             "coord_ok": False},
}
check("C an anchor the host does not know is not written",
      H.coord_fill_targets(H.S.devices) == {})

# a conflict is never "fixed" by writing
H.S.devices = {
    "A013": {"type": "ANCHOR", "rank": 13, "ax": 1.0, "ay": 2.0, "az": 0.0,
             "coord_ok": False, "coord_conflict": True},
}
check("C a conflict is not written away",
      H.coord_fill_targets(H.S.devices) == {})
check("C a conflicting anchor does not need a fill",
      H.coord_needs_fill(H.S.devices["A013"]) is False)

# a tag is never written
H.S.devices = {
    "T010": {"type": "TAG", "rank": 14, "ax": 1.0, "ay": 2.0, "az": 0.0,
             "coord_ok": False},
}
check("C a tag is not written",
      H.coord_fill_targets(H.S.devices) == {})

# only the roster is filled
H.S.devices = {
    "A014": {"type": "ANCHOR", "rank": 20, "ax": 1.0, "ay": 2.0, "az": 0.0,
             "coord_ok": False},
    "A015": {"type": "ANCHOR", "rank": 21, "ax": 3.0, "ay": 4.0, "az": 0.0,
             "coord_ok": False},
}
check("C only the roster is filled",
      set(H.coord_fill_targets(H.S.devices, roster={20}).keys()) == {"A014"},
      f"got {H.coord_fill_targets(H.S.devices, roster={20})}")

# an anchor that was already written in this round is not written again —
# this is what stops the fill from looping
check("C an anchor that was already tried is not written again",
      H.coord_fill_targets(H.S.devices, roster={20, 21},
                           attempted={"A014", "A015"}) == {})

# after a successful write the anchor HAS a coordinate, so it is not
# written again and it takes part in the read-back check
H.S.devices = {
    "A016": {"type": "ANCHOR", "rank": 22, "ax": 1.0, "ay": 2.0, "az": 0.0,
             "coord_ok": False},
}
H.S._coord_batch = {"want": {"A016": (1.0, 2.0, 0.0), "A017": (0.0, 0.0, 0.0)},
                    "ok": {}, "rejected": {}, "timer": None, "warnings": []}
H.handle_coord(["+COORDAck", "A016", "1.00", "2.00", "0.00", "1"])
check("C a written anchor has a coordinate afterwards",
      H.S.devices["A016"].get("coord_ok") is True,
      f"got {H.S.devices['A016']}")
check("C a written anchor is not written again",
      H.coord_fill_targets(H.S.devices) == {})

# ── D: the calibration version is a GATE, not a suggestion (R7-E) ───────
# The gateway's thresholds are the ones its own firmware uses, so the host
# normally takes them as they are.  But a gateway whose calibration
# VERSION is not the one the host knows has been calibrated on different
# data — the host cannot tell which of the two sets is right.  So a
# mismatch is not "take the gateway's numbers anyway": every bar takes the
# STRICTER of the two, and the operator is told.

# 1. the same version -> the gateway's numbers are taken as they are
u, note = H.calib_gate({"good": 900, "ok": 400, "outlier": 1,
                        "jump_min": 4, "calib_id": H.Q_CALIB_ID})
check("D the same version is adopted as it is",
      u is not None and u["good"] == 900 and u["ok"] == 400 and note is None,
      f"got {u} {note}")

# 2. a foreign version whose numbers are LOOSER -> the host's own, stricter
#    bars win, bar by bar
u, note = H.calib_gate({"good": 500, "ok": 300, "outlier": 0,
                        "jump_min": 2, "calib_id": 9})
check("D a looser foreign version does not loosen the host",
      u is not None and u["good"] == H.Q_GOOD and u["ok"] == H.Q_OK
      and u["outlier"] == H.Q_OUTLIER and u["jump_min"] == H.Q_JUMP_MIN,
      f"got {u}")
check("D the operator is told that the versions differ", note is not None)

# 3. a foreign version whose numbers are STRICTER -> the gateway wins
u, note = H.calib_gate({"good": 990, "ok": 600, "outlier": 5,
                        "jump_min": 10, "calib_id": 9})
check("D a stricter foreign version is adopted",
      u is not None and u["good"] == 990 and u["ok"] == 600
      and u["outlier"] == 5 and u["jump_min"] == 10, f"got {u}")

# 4. one bar stricter and one bar looser -> each bar is decided on its own
u, note = H.calib_gate({"good": 990, "ok": 300, "outlier": 0,
                        "jump_min": 2, "calib_id": 9})
check("D each bar is decided on its own",
      u is not None and u["good"] == 990 and u["ok"] == H.Q_OK
      and u["outlier"] == H.Q_OUTLIER and u["jump_min"] == H.Q_JUMP_MIN,
      f"got {u}")

# 5. a merge that is no longer ordered -> nothing is adopted
u, note = H.calib_gate({"good": 200, "ok": 300, "outlier": 5,
                        "jump_min": 10, "calib_id": 9},
                       built={"good": 100, "ok": 50, "outlier": 1,
                              "jump_min": 2})
check("D an unordered merge is not adopted", u is None, f"got {u}")
check("D an unordered merge says why", note is not None)

# 6. numbers that are not numbers -> nothing is adopted
u, note = H.calib_gate({"good": "x", "ok": 400, "outlier": 1,
                        "jump_min": 4, "calib_id": 9})
check("D a non-numeric threshold is not adopted", u is None, f"got {u}")

# 7. the end-to-end path: the thresholds that end up in use
H.S.q_thresholds = {"good": H.Q_GOOD, "ok": H.Q_OK, "outlier": H.Q_OUTLIER,
                    "jump_min": H.Q_JUMP_MIN, "calib_id": H.Q_CALIB_ID,
                    "from_gateway": False, "calib_mismatch": False}
H.handle_calib(["+CALIB", "900", "400", "1", str(H.Q_CALIB_ID), "4"])
check("D the same version reaches the thresholds in use",
      H.S.q_thresholds["good"] == 900 and H.S.q_thresholds["from_gateway"]
      and H.S.q_thresholds["calib_mismatch"] is False,
      f"got {H.S.q_thresholds}")

H.S.q_thresholds = {"good": H.Q_GOOD, "ok": H.Q_OK, "outlier": H.Q_OUTLIER,
                    "jump_min": H.Q_JUMP_MIN, "calib_id": H.Q_CALIB_ID,
                    "from_gateway": False, "calib_mismatch": False}
H.handle_calib(["+CALIB", "500", "300", "0", "9", "2"])
check("D a foreign version reaches the thresholds in use, stricter",
      H.S.q_thresholds["good"] == H.Q_GOOD
      and H.S.q_thresholds["jump_min"] == H.Q_JUMP_MIN
      and H.S.q_thresholds["calib_mismatch"] is True,
      f"got {H.S.q_thresholds}")

# ── E: the MOTION of the tag (P2-4) ─────────────────────────────────────────
#
# The tag carries the position of a moving tag FORWARD to the present
# (P0-M1).  A position that was carried forward is not a measurement of
# where the tag is right now, and a consumer that cannot tell the two
# apart draws a path the tag never walked.  The report says which it is
# (the second flag byte), and the host has to keep that distinction.
H.S.devices = {"T200": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.S.last_update = {}
H.S.timed_out = set()


def _pos_motion(uid, x, y, flags2, vx=0, vy=0, age=0, seq=1):
    return ["+POS", uid, str(x), str(y), "0.0", "800",
            "1", "10", str(seq), "255",
            str(flags2), str(vx), str(vy), str(age)]


# a carried-forward position is marked as such, and the velocity comes
# with it
H.handle_pos(_pos_motion("T200", 5.0, 5.0, 0x05, 250, -30, 175))
d = H.S.devices["T200"]
check("E a carried-forward fix is marked as extrapolated",
      d.get("extrap") is True, f"got {d.get('extrap')}")
check("E the velocity and the age come with it",
      d.get("vx") == 250 and d.get("vy") == -30 and d.get("age_ms") == 175,
      f"got vx={d.get('vx')} vy={d.get('vy')} age={d.get('age_ms')}")
check("E the trail point carries the mark",
      len(d["trail"]) == 1 and len(d["trail"][0]) > 2 and d["trail"][0][2] == 1,
      f"got {d.get('trail')}")

# a plain measured fix is NOT extrapolated, and its trail point says so
H.handle_pos(_pos_motion("T200", 5.1, 5.1, 0x00, seq=2))
d = H.S.devices["T200"]
check("E a measured fix is not extrapolated",
      d.get("extrap") is False, f"got {d.get('extrap')}")
check("E its trail point carries no mark",
      len(d["trail"]) == 2 and d["trail"][1][2] == 0, f"got {d.get('trail')}")

# a velocity fit that hit the speed ceiling is a DIAGNOSTIC: the fit was
# refused, so the position was not moved -- but the operator has to be
# able to see that it happened
H.handle_pos(_pos_motion("T200", 5.2, 5.2, 0x02, seq=3))
d = H.S.devices["T200"]
check("E a refused (over-speed) velocity fit is reported",
      d.get("speed_capped") is True, f"got {d.get('speed_capped')}")
check("E a refused fit does not mark the fix as extrapolated",
      d.get("extrap") is False, f"got {d.get('extrap')}")

# an OLD gateway sends no motion field at all: the motion is then "none",
# which is right -- an old tag never extrapolates
H.S.devices = {"T300": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(["+POS", "T300", "1.0", "2.0", "0.0", "800", "1", "10", "1", "255"])
d = H.S.devices["T300"]
check("E an old gateway line means no motion at all",
      d.get("extrap") is False and d.get("vx") == 0 and d.get("age_ms") == 0,
      f"got {d.get('extrap')} {d.get('vx')} {d.get('age_ms')}")

# ── F: the FORMAT of the report (P3) ───────────────────────────────────────
#
# The report has grown three times and a tag that runs an old firmware
# still sends the old layout.  The offsets are the same in every layout,
# but the MEANING of the tail is not -- so the consumer has to be told
# which layout it is looking at.  The gateway says so in the "PV=" field
# it appends to the +POS line.
#
#   PV = 0  the old report: NO motion fields (they are zeroed, not read)
#   PV = 1  the report of today: the motion fields are read
#   PV = 2  a layout the host does not know: the report is REFUSED


def _pos_pv(uid, x, y, flags2, vx=0, vy=0, age=0, seq=1, pv=None):
    parts = ["+POS", uid, str(x), str(y), "0.0", "800",
             "1", "10", str(seq), "255",
             str(flags2), str(vx), str(vy), str(age)]
    if pv is not None:
        parts.append(str(pv))
    return parts


# the current format: the motion is read
H.S.devices = {"T400": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos_pv("T400", 5.0, 5.0, 0x05, 250, -30, 175, pv=1))
d = H.S.devices["T400"]
check("F the current format carries the motion",
      d.get("extrap") is True and d.get("vx") == 250 and d.get("age_ms") == 175,
      f"got {d.get('extrap')} {d.get('vx')} {d.get('age_ms')}")

# the OLD format: the fields are there in the line, but the version says
# this layout has none -- so they must NOT be read
H.S.devices = {"T500": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos_pv("T500", 5.0, 5.0, 0x05, 250, -30, 175, pv=0))
d = H.S.devices["T500"]
check("F the old format has no motion, even if the fields are there",
      d.get("extrap") is False and d.get("vx") == 0 and d.get("age_ms") == 0,
      f"got {d.get('extrap')} {d.get('vx')} {d.get('age_ms')}")

# an UNKNOWN format: the report is refused -- it is not drawn and not
# smoothed, because its bytes are not the fields of this layout
H.S.devices = {"T600": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos_pv("T600", 5.0, 5.0, 0x05, 250, -30, 175, pv=2))
d = H.S.devices["T600"]
check("F an unknown format is refused",
      len(d.get("trail") or []) == 0 and d.get("pos_format") == 2,
      f"got trail={d.get('trail')} format={d.get('pos_format')}")
check("F an unknown format is counted",
      d.get("pos_format_bad") == 1, f"got {d.get('pos_format_bad')}")

# ── G: the MAGNITUDE of a refused fit, and the jump guard (P2-8 / P2-9) ────
#
# P2-8: what the velocity field carries depends on ONE flag.  With
# VEL_VALID the field is a real velocity; without it, it is the MAGNITUDE
# the refused fit claimed -- because "the tag is quick" and "the fit fell
# apart" look identical if the number is thrown away.
#
# P2-9: the jump guard knows the tag's speed only as a fixed 3 m/s, while
# the frame carries the tag's REAL speed and the age of its measurement.
# A frame that was carried forward describes the position at the epoch of
# its measurement, so two frames of the same tag can differ by the carry
# as well as by the walk.  The guard has to keep those frames -- and it
# still has to catch the jumps the tag's own numbers do NOT explain.


def _pos_full(uid, x, y, q, flags2, vx=0, vy=0, age=0, seq=1, pv=1):
    return ["+POS", uid, str(x), str(y), "0.0", str(q),
            "1", "10", str(seq), "255",
            str(flags2), str(vx), str(vy), str(age), str(pv)]


# a refused fit: no usable velocity, but the magnitude it claimed is there
H.S.devices = {"T700": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos_full("T700", 5.0, 5.0, 800, 0x00, vx=30000, vy=0, age=0))
d = H.S.devices["T700"]
check("G a refused fit still reports the magnitude it claimed",
      d.get("fit_speed_cm_s") == 30000, f"got {d.get('fit_speed_cm_s')}")
check("G a refused fit carries no velocity",
      d.get("vel_valid") is False, f"got {d.get('vel_valid')}")

# a real fit: the magnitude is the length of the velocity
H.S.devices = {"T701": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos_full("T701", 5.0, 5.0, 800, 0x04, vx=300, vy=400, age=0))
d = H.S.devices["T701"]
check("G a real fit reports the length of its velocity",
      d.get("fit_speed_cm_s") == 500, f"got {d.get('fit_speed_cm_s')}")

# a jump of 1 m in 50 ms at 1 m/s, carried forward over 900 ms: the tag's
# own numbers explain the whole jump, so the guard must keep it
H.S.devices = {"T702": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos_full("T702", 1.0, 0.0, 2, 0x04, vx=100, vy=0, age=900))
d = H.S.devices["T702"]
check("G a jump the tag's own numbers explain is kept",
      d.get("dropped", 0) == 0, f"got dropped={d.get('dropped')}")

# the same jump WITHOUT a velocity: nothing explains it -- it is a glitch
H.S.devices = {"T703": _tag(x=0.0, y=0.0, zone=0, last_acc_t=time.time())}
H.handle_pos(_pos_full("T703", 1.0, 0.0, 2, 0x00, vx=0, vy=0, age=0))
d = H.S.devices["T703"]
check("G a jump the tag's numbers do NOT explain is dropped",
      d.get("dropped", 0) == 1, f"got dropped={d.get('dropped')}")

print()
if FAILED:
    print(f"=== {len(FAILED)} checks FAILED ===")
    sys.exit(1)
print("=== all checks passed ===")

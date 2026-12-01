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

print()
if FAILED:
    print(f"=== {len(FAILED)} checks FAILED ===")
    sys.exit(1)
print("=== all checks passed ===")

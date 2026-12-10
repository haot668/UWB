"""Protocol constants + beacon frame codec.

The constants are PARSED OUT OF THE FIRMWARE HEADERS at import time, so the
simulator cannot silently drift away from the C code: if a byte index or a
DTU factor is changed in downlink_protocol.h / shared_defines.h, the
simulator changes with it (and the self-test reports the change).

Mirrors:
  shared/shared_data/downlink_protocol.h   (frame layout, grid constants)
  shared/shared_data/shared_defines.h       (DTU <-> cm conversions)
"""

import os
import re
import struct
import math

_HDR_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "..", "shared", "shared_data")

_DEFINE_RE = re.compile(r"#define\s+([A-Za-z_]\w*)\s+([^\s/]+)")
_IGNORE_SUFFIX = ("u", "U", "l", "L")


def _parse_value(raw):
    raw = raw.strip()
    if raw.endswith("f") or raw.endswith("F"):
        body = raw[:-1]
        try:
            return float(body)
        except ValueError:
            return None
    if raw.endswith("u") or raw.endswith("U"):
        raw = raw[:-1]
    try:
        return int(raw, 0)
    except ValueError:
        return None


def _parse_headers():
    consts = {}
    for fname in ("downlink_protocol.h", "shared_defines.h",
                  "gateway_protocol.h"):
        path = os.path.join(_HDR_DIR, fname)
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            text = fh.read()
        for name, raw in _DEFINE_RE.findall(text):
            if "(" in raw or ")" in raw:
                continue
            val = _parse_value(raw)
            if val is None:
                continue
            consts.setdefault(name, val)
    return consts


C = _parse_headers()


def _c(name, default=None):
    if name not in C:
        if default is None:
            raise KeyError("constant %s not found in the firmware headers" % name)
        return default
    return C[name]


# ── grid / timing ───────────────────────────────────────────────────────────
DL_TIMESYNC_PERIOD_MS = _c("DL_TIMESYNC_PERIOD_MS", 50)
DL_TIMESYNC_PERIOD_UUS = _c("DL_TIMESYNC_PERIOD_UUS", 50000)
DL_SLOT_DTU_US = _c("DL_SLOT_DTU_US", 6250)
DL_ROUNDS_PER_CYCLE = _c("DL_ROUNDS_PER_CYCLE", 2)
ANCHOR_MAX_SLOTS = _c("ANCHOR_MAX_SLOTS", 8)
DL_MAX_ANCHORS = _c("DL_MAX_ANCHORS", 8)
DL_MAX_ZONES = _c("DL_MAX_ZONES", 4)
DL_ZONE_MAX_MEMBERS = _c("DL_ZONE_MAX_MEMBERS", 8)

UUS_TO_DWT_TIME = _c("UUS_TO_DWT_TIME", 63898)
CM_PER_DTU_F = _c("CM_PER_DTU_F", 0.46907)
DTU_PER_CM_F = _c("DTU_PER_CM_F", 2.1320)
DTU_PER_CM_MILLI = _c("DTU_PER_CM_MILLI", 2132)
CM_PER_DTU_MILLI = _c("CM_PER_DTU_MILLI", 469)

#: length of one TDMA slot in device time units (DTU)
DTU_PER_SLOT = DL_SLOT_DTU_US * UUS_TO_DWT_TIME
#: length of one round (8 slots) in DTU
DTU_PER_ROUND = DTU_PER_SLOT * ANCHOR_MAX_SLOTS
#: length of one cycle (DL_ROUNDS_PER_CYCLE rounds) in DTU
DTU_PER_CYCLE = DTU_PER_ROUND * DL_ROUNDS_PER_CYCLE

# ── frame layout ───────────────────────────────────────────────────────────
DL_TIMESYNC_LEN = _c("DL_TIMESYNC_LEN", 75)
DL_TIMESYNC_V2_LEN = _c("DL_TIMESYNC_V2_LEN", 67)
DL_TIMESYNC_MIN_LEN = _c("DL_TIMESYNC_MIN_LEN", 63)
DL_TS_TAIL_PAD_IDX = _c("DL_TS_TAIL_PAD_IDX", 73)
DL_TS_TX_TS_IDX = _c("DL_TS_TX_TS_IDX", 10)
DL_TS_FLAGS_IDX = _c("DL_TS_FLAGS_IDX", 15)
DL_TS_TX_ERR_IDX = _c("DL_TS_TX_ERR_IDX", 63)
DL_TS_SLOT_IDX = _c("DL_TS_SLOT_IDX", 18)
DL_TS_TWTT_NRSP_IDX = _c("DL_TS_TWTT_NRSP_IDX", 16)
DL_TS_TWTT_NREQ_IDX = _c("DL_TS_TWTT_NREQ_IDX", 17)
DL_TS_TWTT_PEER_IDX = _c("DL_TS_TWTT_PEER_IDX", 19)
DL_TS_TWTT_OFFSET_IDX = _c("DL_TS_TWTT_OFFSET_IDX", 21)
DL_TS_TWTT_DELAY_IDX = _c("DL_TS_TWTT_DELAY_IDX", 25)
DL_TS_ROLE_IDX = _c("DL_TS_ROLE_IDX", 27)
DL_TS_SLOT_TABLE_IDX = _c("DL_TS_SLOT_TABLE_IDX", 28)
DL_TS_COORD_IDX = _c("DL_TS_COORD_IDX", 44)
DL_TS_CYCLE_IDX = _c("DL_TS_CYCLE_IDX", 52)
DL_TS_PRESENT_IDX = _c("DL_TS_PRESENT_IDX", 54)
DL_TS_ZONE_IDX = _c("DL_TS_ZONE_IDX", 65)
DL_TS_LINK_QUALITY_IDX = _c("DL_TS_LINK_QUALITY_IDX", 66)
DL_TS_ZONE_ROLE_IDX = _c("DL_TS_ZONE_ROLE_IDX", 67)
DL_TS_ZONE_REF_TS_IDX = _c("DL_TS_ZONE_REF_TS_IDX", 68)
DL_TS_RX_REF_TS_IDX = _c("DL_TS_RX_REF_TS_IDX", 56)
DL_TS_RX_REF_CYCLE_IDX = _c("DL_TS_RX_REF_CYCLE_IDX", 61)

# ── flags ──────────────────────────────────────────────────────────────────
DL_TS_FLAG_TX_TS_PRECISE = _c("DL_TS_FLAG_TX_TS_PRECISE", 0x01)
DL_TS_FLAG_TX_ERR_VALID = _c("DL_TS_FLAG_TX_ERR_VALID", 0x02)
DL_TS_FLAG_TX_OFFGRID = _c("DL_TS_FLAG_TX_OFFGRID", 0x04)
DL_TS_FLAG_COORD_VALID = _c("DL_TS_FLAG_COORD_VALID", 0x08)
DL_TS_FLAG_ZONE_REF_VALID = _c("DL_TS_FLAG_ZONE_REF_VALID", 0x10)
DL_TS_FLAG_ROLE_V2 = _c("DL_TS_FLAG_ROLE_V2", 0x20)
DL_TS_FLAG_TWTT_VALID = _c("DL_TS_FLAG_TWTT_VALID", 0x40)
DL_TS_FLAG_TWTT_REF_BAD = _c("DL_TS_FLAG_TWTT_REF_BAD", 0x80)

# ── zone roles ─────────────────────────────────────────────────────────────
DL_ZONE_ROLE_MEMBER = _c("DL_ZONE_ROLE_MEMBER", 0)
DL_ZONE_ROLE_REF = _c("DL_ZONE_ROLE_REF", 1)
DL_ZONE_ID_NONE = _c("DL_ZONE_ID_NONE", 0xFF)

# ── the quality scale (R6/H7) ──────────────────────────────────────────────
# The residual at which the "fit" factor of the quality score reaches 0.
DL_POS_RMS_ZERO_CM = _c("DL_POS_RMS_ZERO_CM", 50)
# The thresholds the host uses to band the quality score.  ONE source of
# truth: the header, the gateway (AT+CALIB?) and the simulator all read
# them from here.
#
# The fallbacks below MUST be the same numbers as the header's.  When
# they were not (700/400/300 against the header's 956/497/1) the drift
# was silent — the simulator banded the score with one scale and the
# host with another, and nobody noticed.  So a missing macro is now
# LOUD: the fallback is used and a warning is printed.
#
# R7-A: DL_Q_JUMP_MIN is the jump protection's bar, a different question
# from DL_Q_OUTLIER ("is this fix worthless?").
def _q(name, default):
    v = C.get(name)
    if v is None:
        print("WARNING: %s not found in the firmware headers — using the "
              "fallback %d.  The simulator and the firmware may band the "
              "quality score differently." % (name, default))
        return default
    return v


DL_Q_GOOD = _q("DL_Q_GOOD", 956)
DL_Q_OK = _q("DL_Q_OK", 497)
DL_Q_OUTLIER = _q("DL_Q_OUTLIER", 1)
DL_Q_CALIB_ID = _q("DL_Q_CALIB_ID", 3)
DL_Q_JUMP_MIN = _q("DL_Q_JUMP_MIN", 4)

FUNC_DOWNLINK_BEACON = _c("FUNC_DOWNLINK_BEACON", 0xEE)
FUNC_DL_POS_REPORT = _c("FUNC_DL_POS_REPORT", 0xE3)

FUNC_TWR_CORR = _c("FUNC_TWR_CORR", 0xE7)
DL_TWR_CORR_HDR_LEN = _c("DL_TWR_CORR_HDR_LEN", 12)
DL_TWR_CORR_COUNT_IDX = _c("DL_TWR_CORR_COUNT_IDX", 10)
DL_TWR_CORR_QUAL_IDX = _c("DL_TWR_CORR_QUAL_IDX", 11)
DL_TWR_CORR_ENTRY_IDX = _c("DL_TWR_CORR_ENTRY_IDX", 12)
DL_TWR_CORR_ENTRY_LEN = _c("DL_TWR_CORR_ENTRY_LEN", 4)
DL_TWR_CORR_MAX_ENTRIES = _c("DL_TWR_CORR_MAX_ENTRIES", 8)
DL_TWR_CORR_MIN_DTU = _c("DL_TWR_CORR_MIN_DTU", 40)
DL_TWR_CORR_MAX_DTU = _c("DL_TWR_CORR_MAX_DTU", 22000)
DL_TWR_CORR_MAX_AGE_CYCLES = _c("DL_TWR_CORR_MAX_AGE_CYCLES", 2)

#: DX_TIME can only express multiples of this many DTU
DX_TIME_GRANULARITY_DTU = 256


# ── the tag's position report (P2-4) ───────────────────────────────────────
#
# The frame the tag publishes: 32 bytes, of which the last two are the
# absorber pad (the LAST TWO BYTES of a frame are the FCS slot -- the
# DW3210's IEEE 802.15.4 CRC-16 lands there).  The layout is mirrored here
# so that the simulator and the firmware cannot disagree about it -- the
# offsets are read out of the header, not written down here.
DL_POS_REPORT_LEN = _c("DL_POS_REPORT_LEN", 32)
DL_POS_ZONE_IDX = _c("DL_POS_ZONE_IDX", 22)
DL_POS_FLAGS2_IDX = _c("DL_POS_FLAGS2_IDX", 23)
DL_POS_VX_IDX = _c("DL_POS_VX_IDX", 24)
DL_POS_VY_IDX = _c("DL_POS_VY_IDX", 26)
DL_POS_AGE_MS_IDX = _c("DL_POS_AGE_MS_IDX", 28)
DL_POS_TAIL_PAD_IDX = _c("DL_POS_TAIL_PAD_IDX", 30)
#: the shortest report that carries a ZONE (the 26-byte format -- the
#: 24-byte one had its absorber on the zone byte itself, so the zone of
#: a 23/24-byte frame is IN the FCS slot)
DL_POS_MIN_ZONE_LEN = _c("DL_POS_MIN_ZONE_LEN", 26)
#: P3-11: the length of the position report's HEADER -- the bytes before
#: the payload starts.  Every offset in the protocol is counted from the
#: FIRST byte of the frame; the tag's header and the gateway's header have
#: the same shape and the same length, and the firmware checks that at
#: compile time.
DL_POS_HDR_LEN = _c("DL_POS_HDR_LEN", 10)
#: the length of the DOWNLINK frame header (FC[2]+SEQ[1]+PAN[2]+DST[2]+
#: SRC[2]+FUNC[1]) -- the same header the position report rides on.
GW_HDR_LEN = _c("GW_HDR_LEN", 10)


# ── the FCS slot (IEEE 802.15.4 CRC-16) ────────────────────────────────────
#
# The LAST TWO bytes of a frame are the FCS slot: the DW3210 computes the
# IEEE 802.15.4 CRC-16 in hardware and writes it over them, so whatever we
# put there never reaches the air.  NO live field may live inside it.
#
# The firmware pins this with DL_STATIC_ASSERT (downlink_protocol.h); the
# same rules are mirrored here, so the simulator checks the same invariants
# the compiler does.
DL_TS_TAIL_PAD_IDX = _c("DL_TS_TAIL_PAD_IDX")
DL_TS_TWTT_AGE_IDX = _c("DL_TS_TWTT_AGE_IDX")
DL_TS_NETACK_PAD_IDX = _c("DL_TS_NETACK_PAD_IDX")
DL_TS_NETACK_REF_RANK_IDX = _c("DL_TS_NETACK_REF_RANK_IDX")
FUNC_NETWORK_ACK_LEN = _c("FUNC_NETWORK_ACK_LEN")
DL_ZS_REQ_PAD_IDX = _c("DL_ZS_REQ_PAD_IDX")
DL_ZS_TXTS_IDX = _c("DL_ZS_TXTS_IDX")
DL_ZS_TXTS_LEN = _c("DL_ZS_TXTS_LEN")
FUNC_ZONE_SYNC_REQ_LEN = _c("FUNC_ZONE_SYNC_REQ_LEN")
DL_ZS_RSP_PAD_IDX = _c("DL_ZS_RSP_PAD_IDX")
FUNC_ZONE_SYNC_RSP_LEN = _c("FUNC_ZONE_SYNC_RSP_LEN")
DL_ZS_ECHO_IDX = _c("DL_ZS_ECHO_IDX")

#: every compile-time guard of the firmware header, as (tag, condition).
#: The condition is evaluated here the same way the C compiler evaluates it,
#: so a frame that grows into the FCS slot fails HERE as well as in Keil.
FCS_ASSERTIONS = (
    ("ts_fcs_slot_is_the_last_two_bytes",
     DL_TS_TAIL_PAD_IDX + 2 == DL_TIMESYNC_LEN),
    ("ts_live_fields_stop_before_the_fcs_slot",
     DL_TS_TWTT_AGE_IDX + 2 <= DL_TS_TAIL_PAD_IDX),
    ("pos_fcs_slot_is_the_last_two_bytes",
     DL_POS_TAIL_PAD_IDX + 2 == DL_POS_REPORT_LEN),
    ("pos_live_fields_stop_before_the_fcs_slot",
     DL_POS_AGE_MS_IDX + 2 <= DL_POS_TAIL_PAD_IDX),
    ("netack_fcs_slot_is_the_last_two_bytes",
     DL_TS_NETACK_PAD_IDX + 2 == FUNC_NETWORK_ACK_LEN),
    ("netack_live_fields_stop_before_the_fcs_slot",
     DL_TS_NETACK_REF_RANK_IDX + 2 <= DL_TS_NETACK_PAD_IDX),
    ("zsreq_fcs_slot_is_the_last_two_bytes",
     DL_ZS_REQ_PAD_IDX + 2 == FUNC_ZONE_SYNC_REQ_LEN),
    ("zsreq_live_fields_stop_before_the_fcs_slot",
     DL_ZS_TXTS_IDX + DL_ZS_TXTS_LEN <= DL_ZS_REQ_PAD_IDX),
    ("zsrsp_fcs_slot_is_the_last_two_bytes",
     DL_ZS_RSP_PAD_IDX + 2 == FUNC_ZONE_SYNC_RSP_LEN),
    ("zsrsp_live_fields_stop_before_the_fcs_slot",
     DL_ZS_ECHO_IDX + DL_ZS_TXTS_LEN <= DL_ZS_RSP_PAD_IDX),
)


def _read_proto_header():
    path = os.path.join(_HDR_DIR, "downlink_protocol.h")
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        return fh.read()


#: the raw text of the firmware header -- the self-test looks for the
#: DL_STATIC_ASSERT tags in it, so the mirror cannot drift away from the
#: compiler-time guards.
PROTO_HEADER_TEXT = _read_proto_header()


def pos_frame_zone(buf):
    """The zone of a report, or DL_ZONE_ID_NONE when the frame is too
    short to carry one.  The mirror of dl_pos_frame_zone() in the header:
    a frame that does not reach the zone must not be believed about it."""
    if len(buf) < DL_POS_MIN_ZONE_LEN:
        return DL_ZONE_ID_NONE
    return buf[DL_POS_ZONE_IDX]


def pos_frame_has_motion(buf):
    """Does this frame carry the MOTION part?  Only a FULL frame does."""
    return len(buf) >= DL_POS_REPORT_LEN

#: the first flag byte -- the height and the mode of the solve
DL_POS_FLAG_Z_VALID = _c("DL_POS_FLAG_Z_VALID", 0x01)
DL_POS_FLAG_SOLVE_VALID = _c("DL_POS_FLAG_SOLVE_VALID", 0x02)
DL_POS_FLAG_3D_SOLVED = _c("DL_POS_FLAG_3D_SOLVED", 0x04)
DL_POS_FLAG_DEGRADED = _c("DL_POS_FLAG_DEGRADED", 0x08)
DL_POS_FLAG_2D_FALLBACK = _c("DL_POS_FLAG_2D_FALLBACK", 0x10)
DL_POS_FLAG_Z_UNCERTAIN = _c("DL_POS_FLAG_Z_UNCERTAIN", 0x20)
DL_POS_FLAG_Z_HELD = _c("DL_POS_FLAG_Z_HELD", 0x40)
DL_POS_FLAG_Z_REFERENCE = _c("DL_POS_FLAG_Z_REFERENCE", 0x80)
#: all eight bits of the first byte are spoken for -- a second byte is needed
DL_POS_FLAG_ALL = _c("DL_POS_FLAG_ALL", 0xFF)

#: the second flag byte -- the MOTION of the tag
DL_POS2_FLAG_EXTRAPOLATED = _c("DL_POS2_FLAG_EXTRAPOLATED", 0x01)
DL_POS2_FLAG_SPEED_CAPPED = _c("DL_POS2_FLAG_SPEED_CAPPED", 0x02)
DL_POS2_FLAG_VEL_VALID = _c("DL_POS2_FLAG_VEL_VALID", 0x04)
#: the EXTRAPOLATED bit means "the position was moved by a MEANINGFUL
#: amount" -- below this the bit stays clear even when the fit was used
#: (P1-2).
DL_POS2_EXTRAP_MIN_CM = _c("DL_POS2_EXTRAP_MIN_CM", 2.0)
#: where the reject reason sits in the second flag byte (P3-12).
DL_POS2_FLAG_REJECT_SHIFT = _c("DL_POS2_FLAG_REJECT_SHIFT", 3)
#: WHY the fit was refused -- the FIRST check that refused it, in code
#: order (P3-12).
DL_POS2_REJECT_NONE = _c("DL_POS2_REJECT_NONE", 0)
DL_POS2_REJECT_GEOM = _c("DL_POS2_REJECT_GEOM", 1)
DL_POS2_REJECT_RESIDUAL = _c("DL_POS2_REJECT_RESIDUAL", 2)
DL_POS2_REJECT_NOT_SIGNIFICANT = _c("DL_POS2_REJECT_NOT_SIGNIFICANT", 3)
DL_POS2_REJECT_SPEED_CAP = _c("DL_POS2_REJECT_SPEED_CAP", 4)
DL_POS2_FLAG_ALL = _c("DL_POS2_FLAG_ALL", 0xFF)
#: the FORMAT of the report (P3) -- the top two bits of the second flag
#: byte.  0 = the old 26-byte report (no motion), 1 = the 32-byte one of
#: today, 2/3 = RESERVED (a consumer must refuse to interpret them).
DL_POS2_FLAG_FORMAT_SHIFT = _c("DL_POS2_FLAG_FORMAT_SHIFT", 6)
DL_POS2_FORMAT_MASK = _c("DL_POS2_FORMAT_MASK", 3)
DL_POS2_FORMAT_LEGACY = _c("DL_POS2_FORMAT_LEGACY", 0)
DL_POS2_FORMAT_CURRENT = _c("DL_POS2_FORMAT_CURRENT", 1)
#: the bits of the second flag byte that carry CONTENT -- the version
#: lives above them, so the content is masked off before the version is
#: put in.
DL_POS2_FLAG_CONTENT_MASK = _c("DL_POS2_FLAG_CONTENT_MASK", 0x3F)


def pos_frame_format(buf):
    """Which layout is this report?  The mirror of dl_pos_frame_format().

    A frame that is not long enough to carry the version is LEGACY (that
    is what the old firmware sends), and a frame whose version bits say 2
    or 3 is a layout this firmware does not know."""
    if not pos_frame_has_motion(buf):
        return DL_POS2_FORMAT_LEGACY
    return (buf[DL_POS_FLAGS2_IDX] >> DL_POS2_FLAG_FORMAT_SHIFT) & \
        DL_POS2_FORMAT_MASK


def i16_clamp(v):
    """P2-6: a number into an int16 -- CLAMPED, never wrapped.

    The firmware does this in dl_pos_i16(): a value above the range is
    clamped to the boundary, a NaN becomes 0.  Wrapping around (what a
    plain C cast does) turns a coordinate of 40000 cm into -25536 cm --
    a position on the other side of the world, and the consumer cannot
    tell it from a real one.
    """
    if v != v:                      # NaN: the only test that is true of it
        return 0
    if v > 32767:
        return 32767
    if v < -32768:
        return -32768
    return int(v)


def u16_clamp(v):
    """P2-6: a number into a uint16 -- clamped (the mirror of dl_pos_u16())."""
    if v != v:
        return 0
    if v > 65535:
        return 65535
    if v < 0:
        return 0
    return int(v)


class PosReport(object):
    """The tag's position report -- mirror of tag_build_pos_report().

    The simulator does not put the tag's report on the air, but the frame
    is mirrored here anyway: it is the CONTRACT between the tag, the
    gateway and the host, and a contract that only exists on one side is
    a contract that drifts (P2-6).
    """

    __slots__ = ("seq", "src_id", "x_cm", "y_cm", "z_cm", "quality",
                 "fw_version", "flags", "rms_mm", "zone", "flags2",
                 "vx_cm_s", "vy_cm_s", "age_ms", "format")

    def __init__(self, seq=0, src_id=0, x_cm=0, y_cm=0, z_cm=0, quality=0,
                 fw_version=0, flags=0, rms_mm=0, zone=0xFF, flags2=0,
                 vx_cm_s=0, vy_cm_s=0, age_ms=0,
                 fmt=DL_POS2_FORMAT_CURRENT):
        self.seq = seq
        self.src_id = src_id
        self.x_cm = x_cm
        self.y_cm = y_cm
        self.z_cm = z_cm
        self.quality = quality
        self.fw_version = fw_version
        self.flags = flags
        self.rms_mm = rms_mm
        self.zone = zone
        self.flags2 = flags2
        self.vx_cm_s = vx_cm_s
        self.vy_cm_s = vy_cm_s
        self.age_ms = age_ms
        self.format = fmt

    def pack(self):
        pkt = bytearray(DL_POS_REPORT_LEN)
        pkt[0] = 0x41; pkt[1] = 0x88
        pkt[2] = self.seq & 0xFF
        pkt[3] = 0xCA; pkt[4] = 0xDE
        pkt[5] = 0xFF; pkt[6] = 0xFF
        pkt[7] = self.src_id & 0xFF
        pkt[8] = (self.src_id >> 8) & 0xFF
        pkt[9] = FUNC_DL_POS_REPORT
        for off, val in ((10, self.x_cm), (12, self.y_cm), (14, self.z_cm)):
            v = i16_clamp(val) & 0xFFFF
            pkt[off] = v & 0xFF
            pkt[off + 1] = (v >> 8) & 0xFF
        q = self.quality & 0xFFFF
        pkt[16] = q & 0xFF
        pkt[17] = (q >> 8) & 0xFF
        fv = self.fw_version & 0xFFFF
        pkt[18] = fv & 0xFF
        pkt[19] = (fv >> 8) & 0xFF
        pkt[20] = self.flags & 0xFF
        pkt[21] = self.rms_mm & 0xFF
        pkt[DL_POS_ZONE_IDX] = self.zone & 0xFF
        # P3: the FORMAT version goes into the top two bits of the second
        # flag byte -- the content is masked off first, so a stray content
        # bit can never change the version.
        pkt[DL_POS_FLAGS2_IDX] = ((self.flags2 & DL_POS2_FLAG_CONTENT_MASK) |
                                  ((self.format & DL_POS2_FORMAT_MASK)
                                   << DL_POS2_FLAG_FORMAT_SHIFT)) & 0xFF
        # P2-6: the signed fields are CLAMPED, not wrapped (the mirror of
        # dl_pos_i16() in the firmware).
        v = i16_clamp(self.vx_cm_s) & 0xFFFF
        pkt[DL_POS_VX_IDX] = v & 0xFF
        pkt[DL_POS_VX_IDX + 1] = (v >> 8) & 0xFF
        v = i16_clamp(self.vy_cm_s) & 0xFFFF
        pkt[DL_POS_VY_IDX] = v & 0xFF
        pkt[DL_POS_VY_IDX + 1] = (v >> 8) & 0xFF
        a = u16_clamp(self.age_ms) & 0xFFFF
        pkt[DL_POS_AGE_MS_IDX] = a & 0xFF
        pkt[DL_POS_AGE_MS_IDX + 1] = (a >> 8) & 0xFF
        pkt[DL_POS_TAIL_PAD_IDX] = 0xCC
        pkt[DL_POS_TAIL_PAD_IDX + 1] = 0xDD
        return bytes(pkt)

    @staticmethod
    def unpack(buf):
        def s16(off):
            return struct.unpack_from("<h", buf, off)[0]
        def u16(off):
            return struct.unpack_from("<H", buf, off)[0]
        r = PosReport()
        r.seq = buf[2]
        r.src_id = buf[7] | (buf[8] << 8)
        r.x_cm = s16(10)
        r.y_cm = s16(12)
        r.z_cm = s16(14)
        r.quality = u16(16)
        r.fw_version = u16(18)
        r.flags = buf[20]
        r.rms_mm = buf[21]
        r.zone = buf[DL_POS_ZONE_IDX]
        r.flags2 = buf[DL_POS_FLAGS2_IDX] & DL_POS2_FLAG_CONTENT_MASK
        r.format = pos_frame_format(buf)
        r.vx_cm_s = s16(DL_POS_VX_IDX)
        r.vy_cm_s = s16(DL_POS_VY_IDX)
        r.age_ms = u16(DL_POS_AGE_MS_IDX)
        return r

    # ------------------------------------------------------------------ #
    @property
    def vel_valid(self):
        """VEL_VALID: the velocity in the frame is a REAL fit."""
        return bool(self.flags2 & DL_POS2_FLAG_VEL_VALID)

    @property
    def fit_speed_cm_s(self):
        """P2-8: the speed the velocity fit CLAIMED (cm/s).

        When VEL_VALID is set the frame carries a real velocity, so the
        speed is the magnitude of that velocity.  When the fit was REFUSED
        the frame carries no velocity -- but the tag still knows how fast
        the fit wanted to go, and that number is worth reporting ("the fit
        said 30000 cm/s"): the tag put the MAGNITUDE into vx and left vy
        at 0.
        """
        if self.vel_valid:
            return math.hypot(self.vx_cm_s, self.vy_cm_s)
        return abs(self.vx_cm_s)


def pack_40bit_ts(buf, offset, value):
    """Mirror of pack_40bit_ts() in the firmware."""
    value &= 0xFFFFFFFFFF
    for i in range(5):
        buf[offset + i] = (value >> (8 * i)) & 0xFF


def unpack_40bit_ts(buf, offset):
    value = 0
    for i in range(5):
        value |= buf[offset + i] << (8 * i)
    return value & 0xFFFFFFFFFF


def dx_time_programmed(grid_dtu):
    """The instant the DW3210 can actually be programmed for."""
    return (grid_dtu // DX_TIME_GRANULARITY_DTU) * DX_TIME_GRANULARITY_DTU


def dx_time_trunc_err(grid_dtu):
    """How much EARLY the beacon leaves (grid instant floored to 256 DTU).

    Mirrors dx_time_trunc_err() in fusion_anchor.c:504 -> a NEGATIVE
    number in [-255, 0]: the programmed instant is the grid instant
    floored to 256 DTU, so the beacon leaves that much too early.
    """
    return -(grid_dtu & 0xFF)


class Beacon(object):
    """The 75-byte TimeSync frame (FUNC_DOWNLINK_BEACON)."""

    __slots__ = ("seq", "src_rank", "tx_ts", "flags", "slot", "role", "zone_id",
                 "zone_role", "cycle_id", "present", "slot_table", "coord",
                 "tx_err", "tx_err_valid", "n_rsp", "n_req", "twtt_peer",
                 "twtt_offset", "twtt_delay", "link_quality", "zone_ref_ts",
                 "rx_ref_ts", "rx_ref_cycle")

    def __init__(self, src_rank=0, seq=0, tx_ts=0, flags=0, slot=255,
                 role=DL_ZONE_ROLE_MEMBER, zone_id=DL_ZONE_ID_NONE,
                 zone_role=DL_ZONE_ROLE_MEMBER, cycle_id=0, present=0,
                 slot_table=None, coord=(0, 0, 0), tx_err=0, n_rsp=0,
                 n_req=0, twtt_peer=0, twtt_offset=0, twtt_delay=0,
                 link_quality=0, zone_ref_ts=0, rx_ref_ts=0,
                 rx_ref_cycle=0):
        self.src_rank = src_rank
        self.seq = seq & 0xFF
        self.tx_ts = tx_ts
        self.flags = flags
        self.slot = slot
        self.role = role
        self.zone_id = zone_id
        self.zone_role = zone_role
        self.cycle_id = cycle_id
        self.present = present
        self.slot_table = list(slot_table) if slot_table else [0] * ANCHOR_MAX_SLOTS
        self.coord = coord
        self.tx_err = tx_err
        self.tx_err_valid = 0
        self.n_rsp = n_rsp
        self.n_req = n_req
        self.twtt_peer = twtt_peer
        self.twtt_offset = twtt_offset
        self.twtt_delay = twtt_delay
        self.link_quality = link_quality
        self.zone_ref_ts = zone_ref_ts
        self.rx_ref_ts = rx_ref_ts
        self.rx_ref_cycle = rx_ref_cycle

    # -- codec ------------------------------------------------------------
    def pack(self):
        pkt = bytearray(DL_TIMESYNC_LEN)
        # IEEE 802.15.4 header, exactly as the firmware builds it in
        # anchor_tx_timesync() (fusion_anchor.c:1270).
        pkt[0] = 0x41; pkt[1] = 0x88
        pkt[2] = self.seq & 0xFF
        pkt[3] = 0xCA; pkt[4] = 0xDE
        pkt[5] = 0xFF; pkt[6] = 0xFF
        pkt[7] = self.src_rank & 0xFF
        pkt[8] = (self.src_rank >> 8) & 0xFF
        pack_40bit_ts(pkt, DL_TS_TX_TS_IDX, self.tx_ts)
        pkt[DL_TS_FLAGS_IDX] = self.flags
        pkt[DL_TS_TWTT_NRSP_IDX] = self.n_rsp & 0xFF
        pkt[DL_TS_TWTT_NREQ_IDX] = self.n_req & 0xFF
        pkt[DL_TS_SLOT_IDX] = self.slot & 0xFF
        pkt[DL_TS_TWTT_PEER_IDX] = self.twtt_peer & 0xFF
        pkt[DL_TS_TWTT_PEER_IDX + 1] = (self.twtt_peer >> 8) & 0xFF
        pkt[DL_TS_TWTT_OFFSET_IDX] = self.twtt_offset & 0xFF
        pkt[DL_TS_TWTT_OFFSET_IDX + 1] = (self.twtt_offset >> 8) & 0xFF
        pkt[DL_TS_TWTT_OFFSET_IDX + 2] = (self.twtt_offset >> 16) & 0xFF
        pkt[DL_TS_TWTT_OFFSET_IDX + 3] = (self.twtt_offset >> 24) & 0xFF
        pkt[DL_TS_TWTT_DELAY_IDX] = self.twtt_delay & 0xFF
        pkt[DL_TS_TWTT_DELAY_IDX + 1] = (self.twtt_delay >> 8) & 0xFF
        pkt[DL_TS_ROLE_IDX] = self.role
        for si in range(ANCHOR_MAX_SLOTS):
            r = self.slot_table[si] if si < len(self.slot_table) else 0
            pkt[DL_TS_SLOT_TABLE_IDX + si * 2] = r & 0xFF
            pkt[DL_TS_SLOT_TABLE_IDX + si * 2 + 1] = (r >> 8) & 0xFF
        for k in range(3):
            v = self.coord[k] & 0xFFFF
            pkt[DL_TS_COORD_IDX + k * 2] = v & 0xFF
            pkt[DL_TS_COORD_IDX + k * 2 + 1] = (v >> 8) & 0xFF
        pkt[DL_TS_CYCLE_IDX] = self.cycle_id & 0xFF
        pkt[DL_TS_CYCLE_IDX + 1] = (self.cycle_id >> 8) & 0xFF
        pkt[DL_TS_PRESENT_IDX] = self.present & 0xFF
        pkt[DL_TS_PRESENT_IDX + 1] = (self.present >> 8) & 0xFF
        pack_40bit_ts(pkt, DL_TS_RX_REF_TS_IDX, self.rx_ref_ts)
        pkt[DL_TS_RX_REF_CYCLE_IDX] = self.rx_ref_cycle & 0xFF
        pkt[DL_TS_RX_REF_CYCLE_IDX + 1] = (self.rx_ref_cycle >> 8) & 0xFF
        u = self.tx_err & 0xFFFF
        self.tx_err_valid = 1 if (self.flags & DL_TS_FLAG_TX_ERR_VALID) else 0
        pkt[DL_TS_TX_ERR_IDX] = u & 0xFF
        pkt[DL_TS_TX_ERR_IDX + 1] = (u >> 8) & 0xFF
        pkt[DL_TS_ZONE_IDX] = self.zone_id & 0xFF
        pkt[DL_TS_LINK_QUALITY_IDX] = self.link_quality & 0xFF
        pkt[DL_TS_ZONE_ROLE_IDX] = self.zone_role & 0xFF
        pack_40bit_ts(pkt, DL_TS_ZONE_REF_TS_IDX, self.zone_ref_ts)
        pkt[DL_TS_TAIL_PAD_IDX] = 0xCC
        pkt[DL_TS_TAIL_PAD_IDX + 1] = 0xDD
        return bytes(pkt)

    @staticmethod
    def unpack(buf):
        b = Beacon()
        b.seq = buf[2]
        b.src_rank = buf[7] | (buf[8] << 8)
        b.tx_ts = unpack_40bit_ts(buf, DL_TS_TX_TS_IDX)
        b.flags = buf[DL_TS_FLAGS_IDX]
        b.n_rsp = buf[DL_TS_TWTT_NRSP_IDX]
        b.n_req = buf[DL_TS_TWTT_NREQ_IDX]
        b.slot = buf[DL_TS_SLOT_IDX]
        b.twtt_peer = buf[DL_TS_TWTT_PEER_IDX] | (buf[DL_TS_TWTT_PEER_IDX + 1] << 8)
        b.twtt_offset = int.from_bytes(
            buf[DL_TS_TWTT_OFFSET_IDX:DL_TS_TWTT_OFFSET_IDX + 4], "little", signed=True)
        b.twtt_delay = buf[DL_TS_TWTT_DELAY_IDX] | (buf[DL_TS_TWTT_DELAY_IDX + 1] << 8)
        b.role = buf[DL_TS_ROLE_IDX]
        b.slot_table = []
        for si in range(ANCHOR_MAX_SLOTS):
            off = DL_TS_SLOT_TABLE_IDX + si * 2
            b.slot_table.append(buf[off] | (buf[off + 1] << 8))
        # The firmware writes the coordinates as uint16_t (cm), so they
        # are decoded unsigned here as well.
        b.coord = tuple(
            int.from_bytes(buf[DL_TS_COORD_IDX + k * 2:DL_TS_COORD_IDX + k * 2 + 2],
                           "little", signed=False) for k in range(3))
        b.cycle_id = buf[DL_TS_CYCLE_IDX] | (buf[DL_TS_CYCLE_IDX + 1] << 8)
        b.present = buf[DL_TS_PRESENT_IDX] | (buf[DL_TS_PRESENT_IDX + 1] << 8)
        b.rx_ref_ts = unpack_40bit_ts(buf, DL_TS_RX_REF_TS_IDX)
        b.rx_ref_cycle = buf[DL_TS_RX_REF_CYCLE_IDX] | (buf[DL_TS_RX_REF_CYCLE_IDX + 1] << 8)
        b.tx_err = int.from_bytes(buf[DL_TS_TX_ERR_IDX:DL_TS_TX_ERR_IDX + 2],
                                  "little", signed=True)
        b.tx_err_valid = 1 if (b.flags & DL_TS_FLAG_TX_ERR_VALID) else 0
        b.zone_id = buf[DL_TS_ZONE_IDX]
        b.link_quality = buf[DL_TS_LINK_QUALITY_IDX]
        b.zone_role = buf[DL_TS_ZONE_ROLE_IDX]
        b.zone_ref_ts = unpack_40bit_ts(buf, DL_TS_ZONE_REF_TS_IDX)
        return b

    # -- helpers ----------------------------------------------------------
    @property
    def tx_precise(self):
        return bool(self.flags & DL_TS_FLAG_TX_TS_PRECISE)

    @property
    def offgrid(self):
        return bool(self.flags & DL_TS_FLAG_TX_OFFGRID)

    @property
    def coord_valid(self):
        return bool(self.flags & DL_TS_FLAG_COORD_VALID)




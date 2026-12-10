#!/usr/bin/env python3
"""UWB Gateway — Host Application (Python + tkinter)"""

import tkinter as tk
from tkinter import ttk, messagebox
import ctypes
import threading
import queue
import time
import math
import json
import os
import sys
import serial
import serial.tools.list_ports

# ══════════════════════════════════════════════
#  方案参数（必须与固件 downlink_protocol.h 保持一致）
# ══════════════════════════════════════════════
# NET_MAX_PARTICIPANTS：一次组网最多参与的基站总数（1 个 Root + 7 个子站）。
# 固件侧 NET_MAX_PARTICIPANTS 也是 8，超出的成员会被丢弃，所以上位机要拦。
NET_MAX_PARTICIPANTS = 8
# 少于 3 个基站时 TDOA 解算没有几何约束，坐标会退化到质心。
NET_MIN_PARTICIPANTS = 3

# ── High DPI ──
if sys.platform == "win32":
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(2)  # PerMonitorV2
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass

# ---------------------------------------------------------------------
#  Network phase (P1-5)
# ---------------------------------------------------------------------
NET_PHASE_IDLE     = "IDLE"
NET_PHASE_STARTING = "STARTING"
NET_PHASE_RUNNING  = "RUNNING"
NET_PHASE_DEGRADED = "DEGRADED"

NET_PHASE_LABEL = {
    NET_PHASE_IDLE:     "未组网",
    NET_PHASE_STARTING: "组网中",
    NET_PHASE_RUNNING:  "运行中",
    NET_PHASE_DEGRADED: "降级运行",
}

# P0-3 (stability plan): the ZONE's three-state status.  It is not the
# same question as the network phase: the phase asks "are all the members
# on the grid", the zone status asks "does the zone still have a time
# axis".  A zone whose axis anchor is gone keeps running for a few
# seconds on an extrapolated grid and then stops — that has to be visible.
ZONE_STATUS_OK       = "OK"
ZONE_STATUS_DEGRADED = "DEGRADED"
ZONE_STATUS_DOWN     = "DOWN"

ZONE_STATUS_LABEL = {
    ZONE_STATUS_OK:       "正常",
    ZONE_STATUS_DEGRADED: "降级",
    ZONE_STATUS_DOWN:     "停发",
}

# P1-5: how long the anchors are given to confirm their slot before the
# host complains.  The anchor de-bounces NETWORK_START for 800 ms, answers
# with an ALOHA beacon every 500 ms and needs up to 3 s to confirm its slot
# -- so 5 s is the first moment at which "still missing" means something.
NET_SETTLE_MS = 5000

# P1-5: how often the network is looked at again.
NET_RECHECK_MS = 2000

# The quality scale of the tag's position report: 0..1000, HIGHER IS
# BETTER.  65535 is the "no solution" marker and is NOT a quality value.
QUALITY_NONE = 65535

# P3: the FORMAT of the position report (the "PV=" field the gateway
# appends to its +POS line; the version itself lives in the top two bits
# of the second flag byte of the frame -- DL_POS2_FLAG_FORMAT_SHIFT in
# shared/shared_data/downlink_protocol.h).
#
#   PV_LEGACY   the old 26-byte report: no motion fields at all.
#   PV_CURRENT  the 32-byte report of today, with the motion fields.
#   anything else is a layout this host does NOT know -- the report must
#   not be interpreted (its bytes are not the fields of this layout).
PV_LEGACY = 0
PV_CURRENT = 1

# THE QUALITY THRESHOLDS (R6/H7) — ONE source of truth.
#
# The numbers live in the firmware: shared/shared_data/downlink_protocol.h
# (DL_Q_GOOD / DL_Q_OK / DL_Q_OUTLIER / DL_Q_CALIB_ID / DL_Q_JUMP_MIN).
# The gateway reports them (AT+CALIB? ->
# +CALIB,<good>,<ok>,<outlier>,<calib_id>,<jump_min>) and the host asks
# for them, so the two cannot drift apart.
#
# The values below are only the FALLBACK for a gateway that does not
# answer the command (an old firmware).  They are the same numbers as the
# ones in the header — if the header changes, they change with it (see
# sim/q_calib.py, which is where the numbers come from).
#
# R7-A: Q_OUTLIER and Q_JUMP_MIN are TWO different questions and must not
# be merged:
#
#   Q_OUTLIER  "is this fix worthless?" — a fix below it is rejected and
#              its position is not taken.
#   Q_JUMP_MIN "may this jump be believed?" — a fix that moved further
#              than the tag could physically have moved is an outlier
#              only when its quality is below this.  A fix with a
#              middling quality may really be a moving tag or a zone
#              handover, and rejecting it would throw away good fixes.
Q_GOOD = 956
Q_OK = 497
Q_OUTLIER = 1
Q_CALIB_ID = 3
Q_JUMP_MIN = 4

# How long the gateway is given to answer AT+CALIB? before the host falls
# back to the compiled-in thresholds.
CALIB_TIMEOUT_MS = 1500

# The thresholds in use are held in S.q_thresholds — filled from the
# gateway at connect time; the fallback above is used until then (and
# forever with an old gateway).


# ══════════════════════════════════════════════
#  State
# ══════════════════════════════════════════════
class State:
    def __init__(self):
        self.ser: serial.Serial | None = None
        self.devices: dict[str, dict] = {}
        # How many position reports arrived for an id that belongs to an
        # anchor (a tag and an anchor with the same CRC16 id).
        self.n_id_conflicts: int = 0
        self.selected_uid: str = ""
        self.find_states: dict[str, bool] = {}
        self.anchor_coords: dict[str, tuple] = {}
        self.anchor_counter: int = 0
        self.anchor_label: dict[str, str] = {}
        self.tag_counter: int = 0
        self.tag_label: dict[str, str] = {}

        # The quality thresholds in use (R6/H7).  They are asked from the
        # gateway (AT+CALIB?); the compiled-in fallback is used until it
        # answers, and forever with a gateway that does not know the
        # command.
        self.q_thresholds: dict = {
            "good": Q_GOOD,
            "ok": Q_OK,
            "outlier": Q_OUTLIER,
            "calib_id": Q_CALIB_ID,
            "jump_min": Q_JUMP_MIN,
            "from_gateway": False,
            # R7-E: True when the gateway's calibration version is not the
            # one the host knows and the bars had to be merged.
            "calib_mismatch": False,
        }
        self.demo_active: bool = False
        self.ota_active: bool = False
        self.ota_uid: str = ""
        self.ota_data: bytes = b""
        self.ota_offset: int = 0
        self.ota_total: int = 0
        self.ota_chunk: int = 104   # max safe: 127B PHY - overhead, 8-byte aligned for STM32L4 flash

        # Map
        self.scale: float = 1.0
        self.ox: float = 0.0
        self.oy: float = 0.0
        self.drag: bool = False
        self.dx: float = 0
        self.dy: float = 0
        self.moved: float = 0
        self.mx: int = 0
        self.my: int = 0
        self.hover_uid: str = ""

        # Display
        self.show_grid: bool = True
        self.show_trails: bool = True
        self.show_labels: bool = True
        self.show_links: bool = True
        self.link_quality: dict[tuple, int] = {}

        # Batch OTA
        self.batch_ota_active: bool = False
        self.batch_ota_queue: list[str] = []
        self.batch_ota_results: dict[str, str] = {}
        self.batch_ota_dialog: tk.Toplevel | None = None
        self.batch_ota_file_path: str = ""

        # Liveness
        self.last_update: dict[str, float] = {}
        self.refresh_pending: bool = False
        self.refresh_seen: set[str] = set()
        self.timed_out: set[str] = set()  # locally timed-out, don't resurrect via refresh

        # Network formation (P1-1/P1-3)
        self.net_roster: list[int] = []       # ranks taking part in the network
        self.net_missing_ranks: set[int] = set()  # roster members nobody hears
        # P0-4: the roster members that never ACKED the network start —
        # a DIFFERENT fact from the presence union above.
        self.net_ack_missing_ranks: set[int] = set()
        self.net_root_rank: int = 0
        # rank -> how many anchors it hears.  The Root has to be heard by
        # everybody, so this is its coverage — and therefore the measure the
        # netstart dialog uses to pick a sensible default Root.
        self.net_nbr_count: dict[int, int] = {}

        # P1-5: the network phase and the persistent alarm
        #   IDLE     — nothing has been started
        #   STARTING — the network was asked for, not every member is up yet
        #   RUNNING  — every roster member is on the grid
        #   DEGRADED — the network was running and a member dropped out
        self.net_phase: str = NET_PHASE_IDLE
        self.net_dropped_ranks: set[int] = set()
        # The gateway's own count of the roster members that are really ON
        # THE GRID (+NETGRID).  It hears every beacon, so it is the
        # authority on "the network is formed" — the ACK count only says
        # that an anchor HEARD the broadcast.
        self.net_grid_up: int | None = None
        self.net_grid_total: int | None = None
        self.net_up_count: int = -1
        # P0-1/P0-3: the roster members the ZONE as a whole cannot hear
        # (the union over all the members' presence bitmaps — the gateway
        # sends it as +NETMISS), and the members the AXIS ANCHOR alone
        # cannot hear (+NETAXIS).  The first is "who is really gone", the
        # second is "whose link to the zone's time axis is impaired".
        self.net_axis_missing_ranks: set[int] = set()
        # R1-3: the AXIS ANCHOR ITSELF is gone (+NETAXIS,...,LOST).  This
        # is not "the axis cannot hear R5" — it is "there is no axis any
        # more", and the zone has no time axis to be degraded about.
        self.net_axis_lost: bool = False
        # R1-5: when the host last received a +NETMISS line.  The gateway
        # only sends it when the union CHANGES, so the age of this stamp
        # is what tells "everything is fine" from "the gateway stopped
        # telling us".
        self.netmiss_ts: float = 0.0
        # The roster members that are really on the grid (from +NETGRID).
        self.net_grid_ranks: set[int] = set()
        # P0-2: the link matrix.  Key = (low rank, high rank); value =
        # (rate at which the low rank hears the high rank,
        #  rate at which the high rank hears the low rank,
        #  age of the last frame in either direction, ms,
        #  when the host received the line,
        #  P1-2: the gateway's bidirectional verdict — 0 = synced,
        #  1 = the edge is NOT good enough to carry the time axis).
        self.link_matrix: dict[tuple[int, int], tuple[int, int, int, float, int]] = {}
        # P1-1: the TWTT edges.  Key = (the anchor that measured, the peer);
        # value = (clock phase Ω in DTU, one-way delay p in DTU, when the
        # host received the line).  The anchor carries ONE edge per beacon
        # and rotates through its neighbours, so the table fills up over
        # time instead of being complete every round.
        self.twtt_edges: dict[tuple[str, int], tuple] = {}
        self._net_recheck_id = None       # the 2 s re-check timer
        self._net_settle_at = 0.0         # when the anchors had their chance
        self._net_warned = False          # the "still missing" popup was shown

        self.grid_w: float = 100.0
        self.grid_h: float = 100.0

        # ── M5: 区域管理 ────────────────────────────────────────────────
        # A zone is a group of anchors with its OWN clock reference and its
        # OWN TDMA grid.  The tag solves every zone separately, so the
        # host has to be able to define more than one of them.
        #   {zone_id: {"ref": int, "members": [rank], "sent": bool,
        #               "ack": int, "note": str}}
        self.zones: dict[int, dict] = {}
        # The zone whose NETWORK_START is on the air right now.  The
        # gateway broadcasts one zone at a time (the burst is one state
        # machine), so the zones are sent one after the other.
        self.zone_sending: int | None = None
        self.zone_queue: list[int] = []
        self.zone_dispatch_deadline: float = 0.0
        self._zone_selected: int | None = None
        # The zone of the network that is currently on the air.  The
        # gateway broadcasts one zone at a time, so this is the zone the
        # +NETSTART_OK answer and the +NETMISS list belong to.
        self.net_zone: int | None = None

S = State()
rx_queue = queue.Queue()
root: tk.Tk | None = None

# ══════════════════════════════════════════════
#  Colors
# ══════════════════════════════════════════════
C = {
    "bg":       "#f6f8fa",
    "surface":  "#ffffff",
    "card":     "#ffffff",
    "border":   "#d0d7de",
    "text":     "#1f2328",
    "muted":    "#656d76",
    "accent":   "#0969da",
    "green":    "#1a7f37",
    "yellow":   "#9a6700",
    "red":      "#cf222e",
    "orange":   "#bc4c00",
    "anchor":   "#0969da",
    "tag":      "#cf222e",
}

# ══════════════════════════════════════════════
#  Serial
# ══════════════════════════════════════════════
def serial_thread():
    buf = b""
    while True:
        if S.ser and S.ser.is_open:
            try:
                if S.ser.in_waiting:
                    data = S.ser.read(S.ser.in_waiting)
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        line = line.strip()
                        if line:
                            rx_queue.put(line.decode("utf-8", errors="replace"))
            except (serial.SerialException, OSError):
                rx_queue.put(("__ERR__",))
                S.ser = None
                buf = b""
                time.sleep(1)
        else:
            time.sleep(0.1)

def send_cmd(cmd: str):
    if S.ser and S.ser.is_open:
        try:
            S.ser.write((cmd + "\r\n").encode())
            return True
        except serial.SerialException:
            return False
    return False

def process_rx():
    while not rx_queue.empty():
        item = rx_queue.get_nowait()
        if isinstance(item, tuple) and item[0] == "__ERR__":
            on_disconnected()
            continue
        parse_line(str(item).strip())

def parse_line(line: str):
    if not line:
        return
    # Debug: print every received line to terminal (even when host app occupies COM port)
    # Guarded: when the app is packaged with pythonw there is no stdout at
    # all, and an unguarded print() raised -- which, through poll_serial(),
    # killed the serial polling loop.
    try:
        print(f"[RX] {line}", flush=True)
    except Exception:
        pass
    parts = line.split(",")
    head = parts[0].strip()
    if head == "+ONLINE" and len(parts) >= 3:
        handle_online(parts)
    elif head == "+SEEN" and len(parts) >= 3:
        handle_seen(parts)
    elif head == "+OFFLINE" and len(parts) >= 2:
        handle_offline(parts)
    elif head == "+NETMISS" and len(parts) >= 3:
        handle_netmiss(parts)
    elif head == "+NETAXIS" and len(parts) >= 3:
        handle_netaxis(parts)
    elif head == "+NETSTATE" and len(parts) >= 3:
        handle_netstate(parts)
    elif head == "+NETNBR" and len(parts) >= 3:
        handle_netnbr(parts)
    elif head == "+RANKCOLL" and len(parts) >= 3:
        handle_rankcoll(parts)
    elif head == "+DEVTYPE" and len(parts) >= 4:
        handle_devtype(parts)
    elif head == "+NETGRID" and len(parts) >= 3:
        handle_netgrid(parts)
    elif head == "+POS" and len(parts) >= 6:
        handle_pos(parts)
    elif head == "+POSMISS" and len(parts) >= 3:
        handle_posmiss(parts)
    elif head == "+COORDSTAT" and len(parts) >= 3:
        handle_coordstat(parts)
    elif head == "+CFG" and len(parts) >= 2:
        handle_cfg(parts)
    elif head == "+CFGERR" and len(parts) >= 2:
        handle_cfgerr(parts)
    elif head == "+NOCOORD" and len(parts) >= 2:
        handle_nocoord(parts)
    elif head == "+COORDAck" and len(parts) >= 5:
        handle_coord(parts)
    elif head == "+COORD" and len(parts) >= 5:
        # AT+COORD? read response — metres, like +COORDAck (P1-3)
        handle_coord(parts)
    elif head == "+COORDERR" and len(parts) >= 2:
        # P1-2: the anchor did not answer a coordinate query
        handle_coord_err(parts)
    elif head == "+COORD_ERR" and len(parts) >= 2:
        uid = parts[1].strip()
        reason = parts[2].strip().upper() if len(parts) >= 3 else ""
        # D5: the gateway reports "-" when the command itself is invalid
        # (the uid could not be parsed) — there is no device to point at.
        if uid == "-":
            set_status("坐标写入被拒绝：命令中的基站 ID 非法", "error")
            messagebox.showerror("坐标写入失败",
                "命令中的基站 ID 无法解析，整条命令已作废。\n"
                "请检查输入的 ID 是否为 1~4 位十六进制。",
                parent=root)
            return
        label = get_label(uid)
        # Cancel pending timeout
        if getattr(S, "_coord_pending", None) == uid:
            S._coord_pending = None
            if hasattr(S, "_coord_timeout_id") and S._coord_timeout_id:
                root.after_cancel(S._coord_timeout_id)
                S._coord_timeout_id = None
        # D6: a batch write is in progress — record the refusal and move on
        # to the next anchor instead of raising a dialog per anchor.  The
        # summary is shown once, when the batch finishes.
        bat = getattr(S, "_coord_batch", None)
        if bat and uid in bat["want"]:
            bat["rejected"][uid] = reason or "ERROR"
            bat["want"].pop(uid, None)
            set_status(f"坐标写入被拒绝 → {label}: "
                       f"{_coord_reason_text(reason)}", "error")
            if not bat["want"]:
                root.after(0, coord_batch_finish)
            else:
                _coord_batch_next()
            return
        if reason == "RANGE":
            set_status(f"坐标写入被拒绝 → {label}: 坐标超出量程", "error")
            messagebox.showerror("坐标写入失败",
                f"基站 {label} ({uid})\n\n"
                f"坐标超出有效范围（±{COORD_ABS_MAX_M} m），未下发到基站。\n"
                "请检查输入的坐标数值。",
                parent=root)
            return
        if reason == "FORMAT":
            set_status(f"坐标写入被拒绝 → {label}: 坐标格式错误", "error")
            messagebox.showerror("坐标写入失败",
                f"基站 {label} ({uid})\n\n"
                "坐标格式无法解析，未下发到基站。\n"
                "请检查输入的坐标数值。",
                parent=root)
            return
        if reason == "TOOCLOSE":
            # P5-1: the gateway refused a coordinate that lands on top of
            # another anchor of the same zone.
            set_status(f"坐标写入被拒绝 → {label}: 与同一层其它基站的水平距离过近", "error")
            messagebox.showerror("坐标写入失败",
                f"基站 {label} ({uid})\n\n"
                f"该坐标与同一层另一个基站的水平距离不足 {COORD_MIN_SEP_M:.2f} m，"
                "未下发到基站。\n\n"
                "同一层的两个基站站在同一个位置时，它们之间的时差恒为 0，"
                "定位结果会静默地算错。请重新核对坐标。",
                parent=root)
            return
        set_status(f"坐标写入失败 → {label}: 主基站未确认", "error")
        messagebox.showerror("坐标写入失败",
            f"基站 {label} ({uid})\n\n"
            "网关已发送，但未收到主基站确认。\n请检查:\n"
            "  • 主基站是否上电\n"
            "  • 主基站是否在网关通信范围内",
            parent=root)
    elif head == "+COORDLEARN" and len(parts) >= 5:
        # G4: the gateway learned a coordinate from an anchor's beacon
        handle_coord_learn(parts)
    elif head == "+COORDCONFLICT" and len(parts) >= 8:
        # R7-B: the gateway's belief and the anchor's own coordinate differ
        handle_coord_conflict(parts)
    elif head == "+CALIB" and len(parts) >= 5:
        # R6/H7: the gateway's quality thresholds
        handle_calib(parts)
    elif head == "+OTA_BCAST_READY" and len(parts) >= 2:
        handle_bcast_ready(parts)
    elif head == "+OTA_BCAST_DONE":
        handle_bcast_done()
    elif head == "+OTA_BCAST_ERROR" and len(parts) >= 2:
        handle_bcast_error(parts)
    elif head == "+OTA_SKIP" and len(parts) >= 3:
        uid = parts[1].strip()
        seq = parts[2].strip()
        set_status(f"OTA → {get_label(uid)}: 块 {seq} 跳过 (网关重试耗尽)", "warning")
    elif head == "+OTA_SKIP_NACK" and len(parts) >= 3:
        uid = parts[1].strip()
        seq = parts[2].strip()
        set_status(f"OTA → {get_label(uid)}: 块 {seq} NACK跳过 (Flash错误)", "warning")
    elif head == "+OTA_READY":
        handle_ota_ready(parts)
    elif head == "+OTA_PROGRESS" and len(parts) >= 3:
        handle_ota_progress(parts)
    elif head == "+OTA_ACK" and len(parts) >= 4:
        handle_ota_ack(parts)
    elif head == "+OTA_DONE":
        handle_ota_done(parts)
    elif head == "+OTA_ERROR" and len(parts) >= 3:
        handle_ota_error(parts)
    elif head == "+LINK" and len(parts) >= 3:
        handle_link(parts)
    elif head == "+LINKM" and len(parts) >= 5:
        handle_linkm(parts)
    elif head == "+TWTT" and len(parts) >= 5:
        handle_twtt(parts)
    elif head == "+ZONE" and len(parts) >= 3:
        handle_zone(parts)
    elif head == "+FIND" and len(parts) >= 2:
        if len(parts) >= 3:
            uid = parts[1].strip()
            state = parts[2].strip()
            label = get_label(uid)
            set_status(f"寻找命令已发送 → {label} ({uid})", "info")
        else:
            set_status(f"FIND回执: {line.strip()}", "info")
    elif head == "+PONG":
        set_status("网关 Ping 成功 — 收到 +PONG", "success")
        if getattr(S, "_ping_pending", False):
            S._ping_pending = False
            if hasattr(S, "_ping_timeout_id") and S._ping_timeout_id:
                root.after_cancel(S._ping_timeout_id)
                S._ping_timeout_id = None
            # Restore PING button
            if hasattr(S, "_ping_btn") and S._ping_btn:
                S._ping_btn.config(text="发送", bg=C["card"], fg=C["text"], state="normal")
                S._ping_btn = None
            messagebox.showinfo("AT+PING 结果", "网关 Ping 成功 — 收到 +PONG")
    elif head == "+RATE_OK" and len(parts) >= 2:
        try:
            ms = int(parts[1].strip())
        except (ValueError, IndexError):
            ms = 0
        hz = 1000.0 / ms if ms > 0 else 0
        set_status(f"标签更新频率已设置: {ms}ms ({hz:.1f} Hz)", "success")
        if getattr(S, "_rate_pending", False):
            S._rate_pending = False
            if hasattr(S, "_rate_timeout_id") and S._rate_timeout_id:
                root.after_cancel(S._rate_timeout_id)
            if hasattr(S, "_rate_btn") and S._rate_btn:
                S._rate_btn.config(text="发送", bg=C["card"], fg=C["text"], state="normal")
                S._rate_btn = None
            messagebox.showinfo("AT+RATE 结果", f"标签更新频率已设置:\n{ms} ms ({hz:.1f} Hz)")
    elif head == "+RATE_ERR":
        set_status("频率被拒绝 (有效范围: 20–5000ms)", "warning")
        if getattr(S, "_rate_pending", False):
            S._rate_pending = False
            if hasattr(S, "_rate_timeout_id") and S._rate_timeout_id:
                root.after_cancel(S._rate_timeout_id)
            S._rate_timeout_id = None
            if hasattr(S, "_rate_btn") and S._rate_btn:
                S._rate_btn.config(text="发送", bg=C["card"], fg=C["text"], state="normal")
                S._rate_btn = None
            messagebox.showwarning("AT+RATE 结果", "频率被拒绝 (有效范围: 20–5000ms)")
    elif head == "+FWV" and len(parts) >= 4:
        handle_fwv(parts)
    elif head == "+START_OK":
        set_status("TDOA 已启动 — Master 开始发送信标", "success")
    elif head == "+START_ERR":
        set_status("启动失败 — Master 未响应 START 命令", "error")
    elif head == "+STOP_OK":
        set_status("TDOA 已停止 — Master 返回配置模式", "info")
    elif head == "+STOP_ERR":
        set_status("停止失败 — Master 未响应 STOP 命令", "error")
    elif head == "+NET_OK" and len(parts) >= 2:
        mask_str = parts[1].strip()
        set_status(f"组网配置已确认 → 掩码 0x{mask_str}", "success")
    elif head == "+NET_ERR":
        set_status("组网配置失败 — Master 未响应", "error")
    elif head == "+NETSTART_OK" and len(parts) >= 3:
        # P0: a malformed line must not raise out of the handler (see
        # poll_serial).  A line that cannot be parsed is ignored.
        try:
            ack_count = int(parts[1].strip())
            root_rank = int(parts[2].strip())
        except (ValueError, IndexError):
            set_status("组网回执格式错误（已忽略）", "warning")
            ack_count = 0
            root_rank = 0
        # P1-1: the gateway appends the roster members that never answered:
        #   +NETSTART_OK,<ack>,<root>,<miss_cnt>,<rank1>,<rank2>,...
        miss_ranks = []
        if len(parts) >= 5:
            try:
                miss_cnt = int(parts[3].strip())
                miss_ranks = [int(p.strip()) for p in parts[4:4 + miss_cnt]
                              if p.strip().isdigit()]
            except (ValueError, IndexError):
                miss_ranks = []
        if miss_ranks:
            miss_txt = ", ".join(f"R{r}" for r in miss_ranks)
            set_status(f"组网启动 → {ack_count} 个基站响应 (Root=R{root_rank})，"
                       f"未加入: {miss_txt}", "warning")
            # Anchors that never joined must be kept out of the TDOA solve.
            # P0-4: the ACK shortfall and the presence shortfall are two
            # DIFFERENT facts and are kept apart — the presence union
            # (+NETMISS) overwrites its own set when the reports arrive.
            S.net_ack_missing_ranks = set(miss_ranks)
            messagebox.showwarning("组网不完整",
                f"以下基站未加入网络：\n\n  {miss_txt}\n\n"
                "它们不会进入 TDOA 解算集合，定位精度会下降。\n"
                "请检查这些基站的供电与射频链路，然后重新组网。",
                parent=root)
        else:
            set_status(f"组网启动成功 → {ack_count} 个基站响应 (Root=R{root_rank})", "success")
            S.net_ack_missing_ranks = set()
        # M5: the answer belongs to the zone that is on the air right now.
        zone_on_netstart_ok(ack_count, root_rank, miss_ranks)
        if hasattr(S, "_netstart_btn") and S._netstart_btn:
            # NOT "✓ 组网成功".  The ACK count says only that an anchor
            # HEARD the broadcast — the anchor still needs up to 3 s to get
            # its slot confirmed by the Root, and the roster may be missing
            # members altogether.  The button follows the derived phase and
            # only turns green when every roster member is really on the
            # grid (see _net_btn_update and _net_recheck).
            S._netstart_btn.config(text="⏳ 组网中...", state="normal",
                                   bg="#e6a800", fg="#1f2328")
        # P1-3/P1-5: the anchor-side timing is much slower than the
        # gateway's broadcast (de-bounce 800 ms, ALOHA 500 ms, slot
        # confirmation up to 3 s).  The optimistic ACK count is therefore
        # not the result — the periodic re-check watches the real states.
        _net_recheck_start()
    elif head == "+NETSTART_ERR" and len(parts) >= 2 and parts[1].strip() == "NOROSTER":
        # P2-12: the gateway refuses to invent a roster
        set_status("组网启动被拒绝 — 没有参与基站名单", "error")
        messagebox.showerror("组网启动被拒绝",
            "网关没有收到参与基站名单，拒绝组网。\n\n"
            "以前网关会把「它认识的所有基站」当成名单，"
            "其中可能包含没有坐标的基站，会把解算拉向原点。\n"
            "现在必须显式给出名单。", parent=root)
        if hasattr(S, "_netstart_btn") and S._netstart_btn:
            S._netstart_btn.config(text="开始组网", state="normal", bg=C["card"])
            S._netstart_btn = None
    elif head == "+NETSTART_ERR" and len(parts) >= 2 and parts[1].strip() == "ROOTNOTINROSTER":
        # M3: the zone's clock reference has to be a member of the zone
        set_status("组网启动被拒绝 — 参考锚点不在名单里", "error")
        messagebox.showerror("组网启动被拒绝",
            "区的时钟参考锚点必须是该区的成员。\n\n"
            "名单已满（8 个），网关无法把参考锚点也放进去，"
            "于是拒绝组网，而不是悄悄丢掉一个你选中的基站。\n\n"
            "请减少名单成员，或换一个参考锚点。", parent=root)
        if hasattr(S, "_netstart_btn") and S._netstart_btn:
            S._netstart_btn.config(text="开始组网", state="normal", bg=C["card"])
            S._netstart_btn = None
    elif head == "+NETSTART_ERR":
        set_status("组网启动失败 — 基站未响应", "error")
        if hasattr(S, "_netstart_btn") and S._netstart_btn:
            S._netstart_btn.config(text="开始组网", state="normal", bg=C["card"])
            S._netstart_btn = None
    elif head == "+FIND_ERR" and len(parts) >= 2:
        set_status(f"查找失败 — 设备 {parts[1].strip()} 未响应", "error")
    else:
        # Show unrecognized lines in status bar for debugging
        if line and not line.startswith("B,") and not line.startswith("T,") \
           and not line.startswith("S,") and not line.startswith("W,") \
           and not line.startswith("K,") and not line.startswith("M,") \
           and not line.startswith("L,") and not line.startswith("R,"):
            set_status(f"[GW] {line.strip()}", "info")

# ── TDOA geometry self-check ────────────────────────────────────────────
# The solve needs a non-degenerate geometry: at least NET_MIN_PARTICIPANTS
# anchors, no two of them practically on top of each other, and not all of
# them on one straight line — a pair a few centimetres apart contributes no
# direction information, and a collinear layout leaves the TDOA unconstrained
# in the direction perpendicular to the line.
MIN_ANCHOR_SEP_M   = 0.50   # two anchors closer than this are "the same place"
MIN_TRI_AREA_M2    = 0.05   # the best-conditioned triangle must have some area


def _geom_warnings(items):
    """items: list of (rank, x_m, y_m).  Returns a list of warning strings."""
    warns = []
    pts = [(int(r), float(x), float(y)) for r, x, y in items]
    n = len(pts)
    if n < 2:
        return warns

    # ── closest pair ──
    min_d = None
    for i in range(n):
        for j in range(i + 1, n):
            d = math.hypot(pts[i][1] - pts[j][1], pts[i][2] - pts[j][2])
            if min_d is None or d < min_d[0]:
                min_d = (d, pts[i][0], pts[j][0])
    if min_d and min_d[0] < MIN_ANCHOR_SEP_M:
        warns.append(f"R{min_d[1]} 与 R{min_d[2]} 相距只有 {min_d[0]:.2f} m"
                     f"（< {MIN_ANCHOR_SEP_M:.2f} m），距离过近的基站几乎不提供方向信息")

    # ── collinearity: the best-conditioned triangle of all triples ──
    best = 0.0
    for i in range(n):
        for j in range(i + 1, n):
            for k in range(j + 1, n):
                ax = pts[j][1] - pts[i][1]; ay = pts[j][2] - pts[i][2]
                bx = pts[k][1] - pts[i][1]; by = pts[k][2] - pts[i][2]
                area = abs(ax * by - ay * bx) / 2.0
                if area > best:
                    best = area
    if n >= 3 and best < MIN_TRI_AREA_M2:
        warns.append(f"所有基站近似共线（最大三角形面积 {best:.3f} m² < "
                     f"{MIN_TRI_AREA_M2:.3f} m²），"
                     "垂直于该直线的方向上没有约束，解算精度会明显变差")
    return warns


# P2-2: the order of the roster IS the order of the slots.
#
# The slot compensation multiplies the slot index by the slot period, so the
# residual of a pair of anchors grows with their slot-index distance:
#   (slot_k - slot_j) * 6.25 ms * df
# With the clocks NOT synchronised (20 ppm) that is 125 ns = 37.5 m of
# equivalent path per slot, i.e. up to 262 m over the full 7-slot span —
# by far the largest error in the system.  With the clock sync working
# (~1.5 ppb) the same span is down to 0.075 ns ≈ 2.2 cm.
#
# NOTE that the residual depends ONLY on the slot-index difference: which
# anchor sits in which slot does not change it, so re-ordering the roster
# cannot reduce it.  What re-ordering does is keep the anchors that stand
# next to each other in neighbouring slots, so that the pair which dominates
# the local accuracy of the solve keeps a small index distance.  These are
# the rules the netstart dialog offers.
SLOT_ORDER_MODES = (
    "按到 Root 距离",
    "按极角(绕 Root)",
    "按 X 坐标",
    "按 Y 坐标",
    "按 Rank",
)


def _anchor_coord_map():
    """rank -> (x_m, y_m) for every anchor that has a coordinate."""
    out = {}
    for _uid, d in S.devices.items():
        if d.get("type") != "ANCHOR":
            continue
        r = int(d.get("rank") or 0)
        if r <= 0:
            continue
        if d.get("coord_ok") and d.get("ax") is not None:
            out[r] = (float(d["ax"]), float(d["ay"]))
    return out


def _anchor_xyz_map():
    """rank -> (x_m, y_m, z_m) for every anchor that has a coordinate.

    Same as _anchor_coord_map() but 3D — the per-link ranging residual
    (P1-3) needs the height too, because the anchors are not always
    mounted at the same level.
    """
    out = {}
    for _uid, d in S.devices.items():
        if not is_anchor_device(d):
            continue
        r = int(d.get("rank") or 0)
        if r <= 0:
            continue
        if d.get("coord_ok") and d.get("ax") is not None:
            out[r] = (float(d["ax"]), float(d["ay"]), float(d.get("az") or 0.0))
    return out


def _sort_roster_members(members, mode, coords, root_rank):
    """Order the roster members — the order becomes the slot order.

    members : list of ranks (the Root is NOT in the list)
    mode    : one of SLOT_ORDER_MODES
    coords  : rank -> (x_m, y_m)
    root_rank : the rank of the Root
    """
    members = list(members)
    if not members:
        return members
    rx, ry = coords.get(root_rank, (0.0, 0.0))

    def k_dist(r):
        x, y = coords.get(r, (rx, ry))
        return ((x - rx) ** 2 + (y - ry) ** 2, r)

    def k_angle(r):
        x, y = coords.get(r, (rx, ry))
        return (math.atan2(y - ry, x - rx), r)

    def k_x(r):
        return (coords.get(r, (0.0, 0.0))[0], r)

    def k_y(r):
        return (coords.get(r, (0.0, 0.0))[1], r)

    if mode == "按到 Root 距离":
        members.sort(key=k_dist)
    elif mode == "按极角(绕 Root)":
        members.sort(key=k_angle)
    elif mode == "按 X 坐标":
        members.sort(key=k_x)
    elif mode == "按 Y 坐标":
        members.sort(key=k_y)
    else:
        members.sort()
    return members


def anchor_net_state(d):
    """The network state of an anchor, for the map and the device card.

    "root" — the Root of the running network (the clock source)
    "run"  — a member that is on the grid
    "wait" — a member of the roster that is not (yet) on the grid
    "idle" — an anchor that is NOT part of any network
    "off"  — offline
    ""     — not an anchor at all (a tag or the gateway)

    "idle" used to be "" — and "" fell through to the same branch as
    "run", so an anchor that had never joined a network was drawn on the
    map exactly like a member that is on the grid.  With a green circle
    around the Root and blue circles around the members, an idle anchor
    that looked like a member was a way of telling the operator that a
    network was covering more ground than it really did.

    An anchor without a coordinate has no place on the map at all — it is
    not drawn, because there is nowhere truthful to draw it.  The device
    card marks it with "⚠ 未设坐标".
    """
    if d.get("type") != "ANCHOR":
        return ""
    rank = int(d.get("rank") or 0)
    # P1-5: "lost" — the member was on the grid and fell off it.  This is
    # the alarm, so it outranks "offline": an anchor that dropped out is
    # more than an anchor that happens to be off.
    if d.get("net_dropped"):
        return "lost"
    if not d.get("online"):
        return "off"
    roster = getattr(S, "net_roster", []) or []
    if not roster or rank not in roster:
        # Online, but not a member of any network.
        return "idle"
    if d.get("net_state") == 3:
        return "root" if rank == getattr(S, "net_root_rank", 0) else "run"
    return "wait"


def _anchor_running(rank):
    """True when this roster member is on the grid.

    Three independent signals have to agree: the anchor's own state (from
    the beacons the gateway hears), its liveness (the gateway stops seeing
    it altogether when it goes away), and the Root's presence bitmap (the
    Root is the only one that can tell whether a member is reachable
    THROUGH the grid).
    """
    d = S.devices.get(f"{rank:04X}", {})
    if not d.get("net_state") == 3:
        return False
    if not d.get("online", True):
        return False
    if rank in (getattr(S, "net_missing_ranks", None) or set()):
        return False
    if rank in (getattr(S, "net_ack_missing_ranks", None) or set()):
        return False
    return True


def net_phase():
    """The state of the network, derived from what is known right now.

    IDLE      — nothing has been started
    STARTING  — the network was asked for, not every member is on the grid
    RUNNING   — every roster member is on the grid
    DEGRADED  — the network was running and a member has dropped out

    The phase is DERIVED, never set by a command: the host hears the
    anchors' own states (+NETSTATE) and the Root's presence bitmap
    (+NETMISS), and those are the only things that say whether the network
    is really up.
    """
    roster = getattr(S, "net_roster", []) or []
    if not roster:
        return NET_PHASE_IDLE
    up = sum(1 for r in roster if _anchor_running(r))
    if up == len(roster):
        return NET_PHASE_RUNNING
    # Once the network has been up, a member that is missing is a DROP, not
    # a slow start — the difference decides whether the operator sees a
    # transient "组网中" or a standing "降级运行" alarm.
    prev = getattr(S, "net_phase", NET_PHASE_IDLE)
    if prev in (NET_PHASE_RUNNING, NET_PHASE_DEGRADED):
        return NET_PHASE_DEGRADED
    return NET_PHASE_STARTING


def set_net_phase(phase, dropped=None):
    """The persistent network indicator (P1-5).

    The status bar auto-resets after a few seconds, so it cannot carry an
    alarm: a dropped anchor has to stay visible until it comes back.

    P0-3: the ZONE status (OK / DEGRADED / DOWN) joins it, because the
    zone's time axis is the more urgent of the two facts: a member that
    dropped out degrades the solve, but the axis anchor that dropped out
    ends the zone.
    """
    if not hasattr(S, "_net_label") or not S._net_label:
        return
    zst = getattr(S, "zone_sys_status", None)
    axis = getattr(S, "net_root_rank", 0) or 0
    axis_gone = bool(axis) and (axis in (getattr(S, "net_missing_ranks", None) or set()))
    if phase == NET_PHASE_DEGRADED and dropped:
        txt = "⚠ " + NET_PHASE_LABEL[phase] + " — 掉线: " + \
              ", ".join(f"R{r}" for r in sorted(dropped))
        fg = C["red"]
    elif phase == NET_PHASE_RUNNING:
        txt = "● " + NET_PHASE_LABEL[phase]
        fg = C["green"]
    elif phase == NET_PHASE_STARTING:
        txt = "◐ " + NET_PHASE_LABEL[phase]
        fg = C["orange"]
    else:
        txt = ""
        fg = C["muted"]
    if zst == ZONE_STATUS_DOWN:
        txt = "⛔ 区停发 — 无可用轴锚"
        fg = C["red"]
    elif zst == ZONE_STATUS_DEGRADED and axis_gone:
        txt = "⚠ 轴锚离线 — 区时钟轴待接管"
        fg = C["red"]
    S._net_label.config(text=txt, fg=fg)
    # P5-3: the parameter / clock indicators follow the zone status.
    update_sync_labels()


def zone_sys_status():
    """The zone's three-state status (P0-3, stability plan).

    OK       — everybody is present.
    DEGRADED — the AXIS ANCHOR is gone, but the other members are still
               present and still on the grid.
    DOWN     — no usable axis: the zone has no time axis left.

    The axis anchor is the member whose clock the whole zone references
    itself to.  When it goes quiet the members keep transmitting for up
    to DL_REF_STALE_MS (3 s) on an extrapolated grid and then stop — so a
    zone without an axis is a zone that is ABOUT TO STOP, not a zone that
    is "slightly less accurate".  The difference has to be visible.

    The inputs are the two presence views of P0-1: the union (+NETMISS,
    "nobody hears them") and the axis anchor's own view (+NETAXIS, "the
    axis cannot hear them").
    """
    roster = getattr(S, "net_roster", []) or []
    if not roster:
        return None
    axis = getattr(S, "net_root_rank", 0) or 0
    missing = getattr(S, "net_missing_ranks", None) or set()
    grid = getattr(S, "net_grid_ranks", None) or set()
    # R1-3: the axis anchor itself may be gone (+NETAXIS,...,LOST).  That
    # is a stronger statement than "the axis cannot hear R5": there is no
    # axis any more, so the zone has no time axis to be degraded about.
    axis_lost = bool(getattr(S, "net_axis_lost", False))
    axis_missing = bool(axis) and (axis in missing)
    if grid:
        others_up = [r for r in roster if r != axis and r in grid]
    else:
        # The gateway has not reported the grid yet — fall back to the
        # presence union, which is the same question asked differently.
        others_up = [r for r in roster if r != axis and r not in missing]
    if axis_missing or axis_lost:
        return ZONE_STATUS_DOWN if not others_up else ZONE_STATUS_DEGRADED
    if missing:
        return ZONE_STATUS_DEGRADED
    return ZONE_STATUS_OK


# ══════════════════════════════════════════════════════════════════════
#  P5-3: PARAMETER synchronisation and CLOCK synchronisation are TWO
#  different questions, and they are reported separately.
#
#  PARAMETER sync — has every anchor been given its coordinates, and has
#  it confirmed them?  An anchor without a coordinate cannot take part
#  in the solve (it would drag the solution towards the origin), and the
#  fix is to write the coordinates again.
#
#  CLOCK sync — does the zone still have a time axis, and are the links
#  good enough to carry it?  The fix is completely different: wait for
#  the axis anchor, or repair the link.
#
#  Both used to be answered by ONE indicator, so "the network is not
#  working" never said WHICH half was broken — and the two halves are
#  fixed in completely different places.
# ══════════════════════════════════════════════════════════════════════
def anchor_can_join(d):
    """Can this anchor take part in the network?  (R7-B)

    Three states, and the worst one wins:

      * a COORDINATE CONFLICT — the gateway's table and the anchor's own
        coordinate disagree, so the solve would run against a coordinate
        nobody can vouch for.  NO.
      * no coordinate at all — the solve would use (0,0) and pull the
        answer towards the origin.  NO.
      * a confirmed coordinate — YES.
    """
    if d.get("coord_conflict"):
        return False
    return bool(d.get("coord_ok")) and d.get("ax") is not None


def coord_check_decision(diffs, rewritten=False, answer=None):
    """What to do after the anchors were asked for their coordinates.

    R7-B: there is NO path that forms the network with coordinates that
    disagree.  The decision is one of three:

      "form"    — the coordinates agree (or there was nothing to check);
      "rewrite" — they disagree and the operator may rewrite them once;
      "reject"  — refuse the network.

    ``rewritten`` says the operator already agreed to a rewrite and it
    was done: if the coordinates STILL disagree, the answer is "reject" —
    the old second question ("仍然组网吗？") is gone on purpose.
    """
    if not diffs:
        return "form"
    if rewritten:
        return "reject"
    return "rewrite" if answer else "reject"


def coord_needs_fill(d):
    """R7-C: this anchor has no coordinate of its own, but the host knows
    one — so the coordinate can be written back before the network is
    formed.

    That is the case of an anchor whose flash store is empty (a
    factory-fresh anchor), whose write failed, or whose page was
    corrupted.  The anchor says "I have no coordinate"; the host still
    knows where it stands, so the coordinate is simply written again and
    the read-back that follows proves that it landed.
    """
    if d.get("coord_conflict"):
        return False
    if d.get("coord_ok"):
        return False
    return d.get("ax") is not None and d.get("ay") is not None


def coord_fill_targets(devices, roster=None, attempted=None):
    """The anchors whose coordinate has to be put back before forming.

    R7-C: the anchor keeps its coordinate in its own flash, so in the
    normal case it still has it after a power cycle.  But the flash can
    be empty (a factory-fresh anchor), the write can have failed, or the
    page can be corrupted — and then the anchor says "I have no
    coordinate" while the HOST still knows where it stands.

    That is the case this function picks out: the anchor's OWN copy is
    missing, the host's copy is there, and the coordinate can simply be
    written again.  It is the SECOND LAYER behind the anchor's own flash:
    the flash keeps the coordinate, the host's copy puts it back when the
    flash does not have it.

    ``roster`` limits the answer to the ranks taking part in the network
    (None = every anchor).  ``attempted`` is the set of uids that were
    already written in this round — an anchor that was written and still
    has no coordinate is NOT written again, so this can never loop.

    Returns {uid: (x_m, y_m, z_m)}.
    """
    out = {}
    for uid, d in devices.items():
        if not is_anchor_device(d):
            continue
        if roster is not None:
            if int(d.get("rank") or 0) not in roster:
                continue
        if not coord_needs_fill(d):
            continue
        if attempted and uid in attempted:
            continue            # already tried once in this round
        out[uid] = (float(d["ax"]), float(d["ay"]),
                    float(d.get("az") or 0.0))
    return out


def param_sync_status():
    """(text, colour) of the parameter-synchronisation indicator.

    Two per-anchor flags are used, and they answer different questions:

      coord_ok    — the ANCHOR says it has a coordinate (its own "do I have
                    one" bit, reported by +COORDSTAT / +COORDAck).  False
                    means the anchor lost it on reboot and will not be in
                    the TDOA solve.
      coord_known — the HOST holds a usable coordinate for it (the config
                    file, a read-back, or a coordinate learned from the
                    anchor's beacon).

    An anchor that confirmed "no coordinate" is counted as missing even
    when the host still has a value: the anchor's own statement wins,
    because the SOLVE uses the anchor's copy.

    The anchor set is chosen with is_anchor_device() and not with
    "type == ANCHOR": the gateway reports the type of the frame it saw
    LAST, so the type can flip to TAG and a configured anchor would drop
    out of the count (and its coordinates would stop being drawn).
    """
    anchors = [d for d in S.devices.values() if is_anchor_device(d)]
    if not anchors:
        return "", C["muted"]
    ok = 0
    missing = 0
    conflict = 0
    for d in anchors:
        if d.get("coord_conflict"):
            # R7-B: a conflict is its own state — neither "synchronised"
            # nor "no coordinate".  It is the worst of the two: the
            # anchor HAS a coordinate, and it is not the one everybody
            # thinks it has.
            conflict += 1
        elif d.get("coord_ok") is False:
            missing += 1
        elif d.get("coord_ok") is True or d.get("coord_known"):
            ok += 1
    total = len(anchors)
    if conflict:
        return (f"参数同步 {ok}/{total} ⚠ 坐标冲突 {conflict} 个",
                C["red"])
    if missing:
        return (f"参数同步 {ok}/{total} — {missing} 个基站没有坐标",
                C["red"] if ok == 0 else C["yellow"])
    if ok == total:
        return (f"参数同步 {ok}/{total} ✓", C["green"])
    return (f"参数同步 {ok}/{total}", C["yellow"])


def clock_sync_status():
    """(text, colour) of the clock-synchronisation indicator."""
    zst = zone_sys_status()
    if zst is None:
        return "", C["muted"]
    edges = list(S.link_matrix.values())
    if edges:
        synced = sum(1 for e in edges if len(e) >= 5 and e[4] == 0)
        edge_txt = f" · 已同步边 {synced}/{len(edges)}"
    else:
        edge_txt = ""
    label = {"OK": ("时钟同步 正常", C["green"]),
             "DEGRADED": ("时钟同步 降级", C["yellow"]),
             "DOWN": ("时钟同步 停发", C["red"])}.get(
                 zst, ("时钟同步 ?", C["muted"]))
    return label[0] + edge_txt, label[1]


def update_sync_labels():
    """Refresh the two synchronisation indicators in the footer."""
    for attr, fn in (("_param_label", param_sync_status),
                     ("_clock_label", clock_sync_status)):
        lab = getattr(S, attr, None)
        if lab is None:
            continue
        try:
            txt, fg = fn()
            lab.config(text=txt, fg=fg)
        except Exception:
            pass


def net_success_missing():
    """Who is missing for the network to count as FORMED (P0-4).

    The criterion has THREE parts, and all of them have to hold:

      1. every roster member ACKED the network start — the ACK says
         "the broadcast arrived at that anchor";
      2. the presence union covers every roster member — the union says
         "somebody in the zone can hear that anchor";
      3. every roster member is on the grid — the gateway hears every
         beacon, so it is the authority on "the anchor has a slot".

    The old criterion was one of these at a time, and the weakest one
    won: the ACK count alone turned a half-formed zone into a green
    "✓ 组网成功".  The result is the list of the members that are NOT
    covered, so the failure can name them.
    """
    roster = getattr(S, "net_roster", []) or []
    miss = set(getattr(S, "net_missing_ranks", None) or set())
    ack_miss = set(getattr(S, "net_ack_missing_ranks", None) or set())
    out = []
    for r in roster:
        if r in miss or r in ack_miss or not _anchor_running(r):
            out.append(r)
    # R1-3: the axis anchor being gone means the zone has no time axis —
    # it counts as missing even when somebody else still hears it.
    axis = getattr(S, "net_root_rank", 0) or 0
    if axis and getattr(S, "net_axis_lost", False) and axis not in out:
        out.append(axis)
    return out


def _net_btn_update(phase, up, total):
    """The network button follows the DERIVED phase, never the ACK count.

    The old code set the button to "✓ 组网成功" as soon as the gateway
    answered the NETSTART, and only an error put it back.  The ACK count
    says "this anchor heard the broadcast" — nothing more: the anchor
    still needs up to 3 s to get its slot confirmed by the Root, and the
    roster may be missing members altogether.  With an incomplete roster
    the button showed a green "组网成功" over a network that was not
    complete, and nothing on the screen explained the difference.

    So the button shows what is actually known:
      组网中 n/m   — n of the m roster members are on the grid
      ✓ 组网成功   — every member is on the grid
      ⚠ 降级运行   — the network was up and a member dropped out

    P0-4: the green button is additionally gated on the tightened
    criterion (net_success_missing) — a phase of RUNNING with a member
    that never ACKED is not a formed network.
    """
    btn = getattr(S, "_netstart_btn", None)
    if not btn:
        return
    try:
        if phase == NET_PHASE_RUNNING and not net_success_missing():
            btn.config(text="✓ 组网成功", state="disabled", bg=C["green"])
        elif phase == NET_PHASE_DEGRADED:
            btn.config(text="⚠ 降级运行", state="normal",
                       bg="#e6a800", fg="#1f2328")
        else:
            btn.config(text=f"⏳ 组网中 {up}/{total}", state="normal",
                       bg="#e6a800", fg="#1f2328")
    except Exception:
        pass


def _net_recheck():
    """P1-5: look at the network again, every 2 s.

    A netstart is not a one-shot event.  An anchor can fall off the grid
    minutes later, and the TDOA solve then silently runs on fewer anchors
    — or on none — while the map still shows a perfectly plausible trail.
    The phase is therefore derived continuously, and a dropped anchor
    raises an alarm that STAYS until the anchor is back.
    """
    S._net_recheck_id = None
    roster = getattr(S, "net_roster", []) or []
    if not roster:
        # The network was stopped — stop looking.
        S.net_phase = NET_PHASE_IDLE
        S.net_dropped_ranks = set()
        set_net_phase(NET_PHASE_IDLE)
        return

    phase = net_phase()
    prev = getattr(S, "net_phase", NET_PHASE_IDLE)
    dropped = [r for r in roster if not _anchor_running(r)]
    up = len(roster) - len(dropped)

    # P0-3: the zone's own three-state status.  It is derived from the
    # multi-source presence (P0-1), not from the phase: a zone can be
    # "running" while its axis anchor is already gone.
    zst = zone_sys_status()
    prev_zst = getattr(S, "zone_sys_status", None)
    S.zone_sys_status = zst

    changed = (phase != prev
               or set(dropped) != set(getattr(S, "net_dropped_ranks", set()))
               or up != getattr(S, "net_up_count", -1)
               or zst != prev_zst)
    S.net_phase = phase
    S.net_dropped_ranks = set(dropped)
    S.net_up_count = up
    # The map and the device card show the alarm through this flag.
    for r in roster:
        d = S.devices.get(f"{r:04X}")
        if d is not None:
            d["net_dropped"] = (phase == NET_PHASE_DEGRADED and r in S.net_dropped_ranks)
    # Only rebuild the lists when something actually changed — the re-check
    # runs every 2 s and a needless rebuild would fight the operator's
    # scrolling.
    if changed:
        S._dirty = True

    set_net_phase(phase, dropped)
    # The gateway's own count of the members that are ON THE GRID is the
    # authority (it hears every beacon of the grid); the host's own
    # derivation is only used until the gateway has reported one.
    g_up = getattr(S, "net_grid_up", None)
    g_total = getattr(S, "net_grid_total", None)
    if g_total == len(roster):
        disp_up, disp_total = g_up, g_total
    else:
        disp_up, disp_total = up, len(roster)
    # The button follows the phase — never the ACK count (see
    # _net_btn_update).
    _net_btn_update(phase, disp_up, disp_total)

    if phase != prev or (phase == NET_PHASE_STARTING and changed):
        if phase == NET_PHASE_RUNNING:
            set_status(f"● 网络运行中 — {len(roster)} 个基站在时隙表上", "success")
        elif phase == NET_PHASE_DEGRADED:
            txt = ", ".join(f"R{r}" for r in sorted(dropped))
            set_status(f"⚠ 网络降级 — {txt} 掉线，已退出 TDOA 解算", "error")
        elif phase == NET_PHASE_STARTING:
            if dropped:
                txt = ", ".join(f"R{r}" for r in sorted(dropped))
                set_status(f"◐ 网络组网中 — {disp_up}/{disp_total} 已上槽，"
                           f"待就绪: {txt}", "info")
            else:
                set_status(f"◐ 网络组网中 — {disp_up}/{disp_total} 已上槽", "info")
        else:
            set_status("网络已停止", "info")

    # P0-3: the AXIS alarm.  A zone whose axis anchor is gone is a zone
    # that is ABOUT TO STOP: the members keep transmitting for at most
    # DL_REF_STALE_MS (3 s) on an extrapolated grid and then go quiet.
    # This must NOT be shown as "组网成功" any more.
    axis = getattr(S, "net_root_rank", 0) or 0
    axis_gone = bool(axis) and (axis in (getattr(S, "net_missing_ranks", None) or set()))
    if axis_gone and phase != NET_PHASE_IDLE:
        others = ", ".join(f"R{r}" for r in sorted(dropped) if r != axis) or "无"
        set_status(f"⚠ 轴锚 R{axis} 离线 — 区时钟轴待接管（区即将停发）；"
                   f"其余掉线: {others}", "error")

    # P0-4: the one-shot complaint, with the TIGHTENED criterion.  The
    # network counts as formed only when EVERY member ACKED the network
    # start AND the presence union covers everybody AND every member is
    # on the grid.  Anything less is a FAILURE, and the failure has to
    # name WHO is missing.
    if not S._net_warned and time.time() >= S._net_settle_at:
        S._net_warned = True
        missing = net_success_missing()
        if missing:
            detail = ", ".join(f"R{r}" for r in sorted(missing))
            set_status(f"组网失败，缺 {detail}", "error")
            messagebox.showwarning("组网失败",
                f"组网未成功 — 缺 {detail}\n\n"
                f"判据：全员 ACK（FUNC_NETWORK_ACK）且 presence 并集覆盖全员。\n"
                "缺勤的基站不会进入 TDOA 解算集合，定位精度会下降。\n"
                "请检查这些基站的供电与射频链路，然后重新组网。", parent=root)
        _check_root_coverage()

    S._net_recheck_id = root.after(NET_RECHECK_MS, _net_recheck)


def _net_recheck_start():
    """Start the periodic re-check (idempotent)."""
    if S._net_recheck_id:
        return
    S._net_settle_at = time.time() + NET_SETTLE_MS / 1000.0
    S._net_warned = False
    S._net_recheck_id = root.after(NET_RECHECK_MS, _net_recheck)


def _net_recheck_stop():
    """Stop the periodic re-check."""
    if S._net_recheck_id:
        try:
            root.after_cancel(S._net_recheck_id)
        except Exception:
            pass
        S._net_recheck_id = None
    S.net_phase = NET_PHASE_IDLE
    S.net_dropped_ranks = set()
    S.net_up_count = -1
    S.net_grid_up = None
    S.net_grid_total = None
    set_net_phase(NET_PHASE_IDLE)
    # The network is gone — the button must be usable again.
    if getattr(S, "_netstart_btn", None):
        try:
            S._netstart_btn.config(text="开始组网", state="normal", bg=C["card"])
        except Exception:
            pass
        S._netstart_btn = None


def net_running():
    """True while the formed network is up.

    The gateway reports every anchor's state as "+NETSTATE,<uid>,<state>"
    (3 = RUNNING), derived from the beacons it hears on the grid.  While
    the grid is running an anchor's coordinate must NOT change: the Tag
    compensates every beacon by its slot instant, so a moved anchor shifts
    the solution silently — the map still looks fine, the numbers are just
    wrong.  Coordinate editing is therefore locked until the network is
    stopped.
    """
    roster = getattr(S, "net_roster", []) or []
    for r in roster:
        d = S.devices.get(f"{r:04X}", {})
        if d.get("net_state") == 3:
            return True
    return False


def is_anchor_device(d) -> bool:
    """Is this device an anchor?

    The "type" of a device can flip between ANCHOR and TAG when two
    devices share an id -- the gateway reports the type of the frame it
    saw last.  Everything that must not be confused by that (writing a
    tag's position into an anchor's record, drawing an anchor as a tag)
    therefore asks this helper, which honours the STICKY "is_anchor" flag
    that is set the first time the device is seen as an anchor.
    """
    if d is None:
        return False
    return bool(d.get("is_anchor")) or d.get("type") == "ANCHOR"


def get_label(uid: str) -> str:
    """Return display label for a device."""
    dtype = S.devices.get(uid, {}).get("type", "")
    if dtype == "GATEWAY":
        return "网关"
    elif dtype == "ANCHOR":
        return S.anchor_label.get(uid, uid)
    elif dtype == "TAG":
        return S.tag_label.get(uid, uid)
    return uid

def dev_link_state(d):
    """R4-1: the two-level online semantics of a device record.

    2 = LIVE  — the device was heard within the last second
    1 = STALE — the device was heard, but not within the last second
    0 = OFFLINE

    A record without a state comes from an older gateway, which only knew
    "online" — that used to mean "heard within 15 s", and it is counted as
    LIVE so that the display does not change for an old system.
    """
    if not d.get("online"):
        return 0
    st = d.get("state")
    if st is None:
        return 2
    try:
        st = int(st)
    except (TypeError, ValueError):
        return 2
    return st if st in (0, 1, 2) else 2


def handle_online(parts):
    uid = parts[1].strip()
    raw_type = parts[2].strip().upper()
    if raw_type in ("TAG", "T"):
        dtype = "TAG"
    elif raw_type.startswith("GATE"):
        dtype = "GATEWAY"
    else:
        dtype = "ANCHOR"
    # Rank from +ONLINE message (e.g. "+ONLINE,0001,ANCHOR,08" → rank=8)
    rank = 0
    if len(parts) >= 4:
        try:
            rank = int(parts[3].strip(), 10)
        except (ValueError, IndexError):
            rank = 0
    # R4-1: the state — the second level of the online semantics.
    # 2 = heard within the last second, 1 = heard but stale, 0 = offline.
    # An older gateway does not send it: then the device counts as LIVE,
    # which is what "online" meant before.
    state = 2
    if len(parts) >= 5:
        try:
            state = int(parts[4].strip(), 10)
        except (ValueError, IndexError):
            state = 2
    if state not in (0, 1, 2):
        state = 2
    is_new = uid not in S.devices
    if is_new:
        S.devices[uid] = {"trail": [], "coord_known": False}
    d = S.devices[uid]
    was_offline = not d.get("online")
    old_type = d.get("type")
    # A type CHANGE for the same id is a conflict: anchors and tags share
    # the id space (both are a CRC16 over the 96-bit STM32 UID rendered as
    # 4 hex digits), so one of them shadows the other.  It is counted and
    # reported — the two devices have to be told apart by the operator, the
    # host may not merge them silently.
    if old_type is not None and old_type != dtype:
        d["id_conflict"] = d.get("id_conflict", 0) + 1
        S.n_id_conflicts = getattr(S, "n_id_conflicts", 0) + 1
        set_status(f"⚠ ID 冲突：{uid} 的类型由 {old_type} 变为 {dtype}", "warning")
    d["type"] = dtype
    # P0: the type can FLIP between ANCHOR and TAG when two devices share
    # an id (the gateway reports the type of the frame it saw last).  The
    # question "is this an anchor" must therefore be answered by a STICKY
    # flag and not by the current type -- otherwise the guard in
    # handle_pos() can be talked out of the way and a tag's position is
    # written into the anchor's record (the anchor is then drawn on the
    # tag's position and its real coordinates stop being drawn at all).
    if dtype == "ANCHOR":
        d["is_anchor"] = True
    d["rank"] = rank  # store rank for display
    d["state"] = state  # R4-1: the two-level online semantics
    d["pending"] = False   # confirmed online now (it was only "seen" before)
    S.last_update[uid] = time.time()
    # Persist device roster so reconnect doesn't show empty list
    if not hasattr(S, "_saved_devices"): S._saved_devices = {}
    S._saved_devices[uid] = {"type": dtype}
    if dtype == "GATEWAY":
        d["online"] = True
    elif S.refresh_pending:
        pass  # defer online decision to _finish_refresh
    else:
        d["online"] = True  # non-refresh +ONLINE: authoritative
        S.timed_out.discard(uid)
    if dtype == "GATEWAY":
        pass  # Gateway has no position, online-only
    elif dtype == "ANCHOR" and uid in S.anchor_coords:
        # P2-2: an anchor without configured coordinates must NOT be given a
        # made-up position.  The fake coordinates put the anchor at a wrong
        # place on the map and in the TDOA solve, and the UI then claimed
        # "✓已设坐标" for an anchor that was never configured.  Leave the
        # coordinates empty — the card then shows "⚠ 未设坐标".
        d["ax"], d["ay"], d["az"] = S.anchor_coords[uid]
        # The host KNOWS the coordinate (it is in anchor_cfg.json), so the
        # anchor counts as "configured" here.  Whether the ANCHOR still has
        # it is a different question -- the anchor keeps it in its own
        # flash (R7-C), but that store can be empty or broken -- and that
        # is what the read-back before every network formation verifies,
        # using the anchor's own "do I have a coordinate" flag.  An anchor
        # that says it has none is written back from this copy before the
        # network is formed (coord_fill_targets).
        #
        # Without this the flag was only ever set by a live +COORD answer,
        # so after a restart of the host every anchor showed "未设坐标" and
        # the network formation refused to start.
        d["coord_ok"] = True
        # The host holds a usable coordinate for this anchor (H1).
        d["coord_known"] = True
    if dtype == "ANCHOR" and uid not in S.anchor_label:
        S.anchor_counter += 1
        S.anchor_label[uid] = f"A{S.anchor_counter:02d}"
        save_anchor_config()
    if dtype == "TAG" and uid not in S.tag_label:
        S.tag_counter += 1
        S.tag_label[uid] = f"T{S.tag_counter}"
        save_anchor_config()
    if S.refresh_pending:
        S.refresh_seen.add(uid)
        return  # suppress per-line refresh; _finish_refresh will rebuild once
    # Only refresh UI when state actually changes (new, offline→online, or type change)
    changed = is_new or was_offline or old_type != dtype
    if changed:
        S._dirty = True; refresh_lists()

def handle_offline(parts):
    uid = parts[1].strip()
    if uid in S.devices:
        S.devices[uid]["online"] = False
        # R4-1: the state follows the offline line.
        S.devices[uid]["state"] = 0
    S._dirty = True; refresh_lists()

def handle_devtype(parts):
    """+DEVTYPE,<uid>,<old>,<new> — the same id was seen with a different
    identity.

    The gateway can tell an anchor from a tag by the frame type, so this is
    not a guess: it means a tag and an anchor share the same CRC16 id and
    the host would otherwise merge the two devices into one record.
    """
    if len(parts) < 4:
        return
    uid = parts[1].strip()
    old = parts[2].strip().upper()
    new = parts[3].strip().upper()
    names = {"A": "基站", "T": "标签", "G": "网关"}
    old_n = names.get(old, old)
    new_n = names.get(new, new)
    S.n_id_conflicts = getattr(S, "n_id_conflicts", 0) + 1
    d = S.devices.setdefault(uid, {"trail": []})
    d["id_conflict"] = d.get("id_conflict", 0) + 1
    set_status(f"⚠ ID 冲突：{uid} 同时被识别为{old_n}和{new_n}", "warning")
    S._dirty = True; refresh_lists()

def handle_netgrid(parts):
    """+NETGRID,<on_grid>,<total>[,<rank>...] — the roster members that are
    really on the grid.

    The gateway hears every beacon of the grid, so it can tell a member
    that has a slot from one that merely HEARD the network start.  That
    distinction is the whole point: the ACK count says "the broadcast
    arrived", the grid count says "the member is scheduled", and only the
    second one may be called a formed network.

    The ranks that are on the grid are appended, so the host learns the
    states of the members even when it connected after the network was
    formed (the gateway only sends +NETSTATE when a state CHANGES).
    """
    try:
        up = int(parts[1].strip())
        total = int(parts[2].strip())
    except (ValueError, IndexError):
        return
    S.net_grid_up = up
    S.net_grid_total = total
    # P0-3: keep the ranks themselves, not only the count — the zone's
    # three-state status needs to know WHO is still on the grid.
    grid_ranks = set()
    for p in parts[3:]:
        p = p.strip()
        if not p.isdigit():
            continue
        r = int(p)
        grid_ranks.add(r)
        uid = f"{r:04X}"
        d = S.devices.get(uid)
        if d is not None and d.get("type") == "ANCHOR":
            if d.get("net_state") != 3:
                d["net_state"] = 3
                S._dirty = True
    S.net_grid_ranks = grid_ranks

def handle_seen(parts):
    """A device the gateway has sighted ONCE (the gateway needs 2 sightings
    before it reports a device online).

    P2-3: such a device used to be invisible to the host until the second
    sighting arrived, which is exactly the "上位机搜不到基站" symptom — the
    host polled AT+LIST faster than the debounce could complete.  Register it
    right away, marked as "待确认", so the operator sees it in the list.
    """
    uid = parts[1].strip()
    raw_type = parts[2].strip().upper()
    if raw_type in ("TAG", "T"):
        dtype = "TAG"
    elif raw_type.startswith("GATE"):
        dtype = "GATEWAY"
    else:
        dtype = "ANCHOR"
    rank = 0
    if len(parts) >= 4:
        try:
            rank = int(parts[3].strip(), 10)
        except (ValueError, IndexError):
            rank = 0
    if uid not in S.devices:
        S.devices[uid] = {"trail": []}
    d = S.devices[uid]
    d["type"] = dtype
    if dtype == "ANCHOR":
        d["is_anchor"] = True
    d["rank"] = rank
    d["pending"] = True      # sighted, not yet confirmed online
    S.last_update[uid] = time.time()
    if dtype == "ANCHOR":
        if uid in S.anchor_coords:
            d["ax"], d["ay"], d["az"] = S.anchor_coords[uid]
        if uid not in S.anchor_label:
            S.anchor_counter += 1
            S.anchor_label[uid] = f"A{S.anchor_counter:02d}"
            save_anchor_config()
    if S.refresh_pending:
        S.refresh_seen.add(uid)
        return
    S._dirty = True; refresh_lists()

def handle_netmiss(parts):
    """+NETMISS,<root>,<cnt>,<rank1>,... — these roster members are missing.

    P0-1 (stability plan): the source of the bitmap changed.  It used to
    be the zone's axis anchor alone, so the list froze when the axis
    anchor went quiet.  Now EVERY member publishes the members it has
    heard and the gateway reports the UNION: a member is listed here only
    when NOBODY in the zone can hear it.  The axis anchor's own view
    arrives separately as +NETAXIS.
    """
    try:
        root_rank = int(parts[1].strip())
        miss_cnt = int(parts[2].strip())
    except (ValueError, IndexError):
        return
    miss_ranks = [int(p.strip()) for p in parts[3:3 + miss_cnt]
                  if p.strip().isdigit()]
    # P1-5: the set is updated ALWAYS — including when it becomes empty.
    # The Root's presence bitmap is a level, not an edge: it also reports
    # "everybody is back", and without clearing the set here a member that
    # had dropped out would stay excluded from the solve for ever.
    S.net_missing_ranks = set(miss_ranks)
    # R1-5: when did this report arrive?  The gateway only sends the line
    # when the union CHANGES, so a host that has not heard from the
    # gateway for a while is holding an old view — the freshness is what
    # tells "everything is fine" from "the gateway stopped telling us".
    S.netmiss_ts = time.time()
    if not miss_ranks:
        set_status(f"✓ 区 R{root_rank} 报告全部成员在位", "success")
        return
    miss_txt = ", ".join(f"R{r}" for r in miss_ranks)
    set_status(f"⚠ 区 R{root_rank} 无人收到: {miss_txt} — 这些基站不参与 TDOA 解算",
               "warning")


def handle_netaxis(parts):
    """+NETAXIS,<axis>,<cnt>,<rank1>,... — the AXIS ANCHOR's own view.

    P0-3 (stability plan): this is the early warning.  The axis anchor
    hears the zone's members; when it stops hearing one of them, that
    member's link to the zone's time axis is already impaired — long
    before the member disappears from the union.  The host uses it to
    raise the axis alarm instead of waiting for the member to vanish.

    R1-3: the line may end with ",LOST".  That is a DIFFERENT statement:
    the axis anchor ITSELF has gone silent, so its view is stale and says
    nothing about who is in the zone any more.  The tail is at the end of
    the line so that an old parser (count in parts[2], the ranks right
    after it) still reads the line correctly.
    """
    try:
        axis_rank = int(parts[1].strip())
        miss_cnt = int(parts[2].strip())
    except (ValueError, IndexError):
        return
    miss_ranks = [int(p.strip()) for p in parts[3:3 + miss_cnt]
                  if p.strip().isdigit()]
    axis_lost = (parts[-1].strip().upper() == "LOST")
    S.net_axis_lost = bool(axis_lost)
    if axis_lost:
        # R1-3: the view is stale.  It does NOT say that the axis cannot
        # hear these members — it says there is no view any more, because
        # the axis anchor itself has gone silent.  Keeping the member list
        # would blame the wrong link.
        S.net_axis_missing_ranks = set()
        set_status(f"⛔ 轴锚 R{axis_rank} 失联 — 区时轴失去参考", "error")
        return
    S.net_axis_missing_ranks = set(miss_ranks)
    if not miss_ranks:
        return
    # Only interesting while the member is still present in the union —
    # otherwise the union already reports the absence.
    still_there = [r for r in miss_ranks
                   if r not in (getattr(S, "net_missing_ranks", None) or set())]
    if still_there:
        txt = ", ".join(f"R{r}" for r in still_there)
        set_status(f"⚠ 轴锚 R{axis_rank} 听不到: {txt} — 该链路到区时轴已受损",
                   "warning")

def handle_netstate(parts):
    """+NETSTATE,<uid>,<state> — anchor network state
    (0=idle, 1=starting, 2=wait_confirm, 3=running)."""
    uid = parts[1].strip()
    try:
        state = int(parts[2].strip())
    except (ValueError, IndexError):
        return
    if uid not in S.devices:
        S.devices[uid] = {"trail": [], "type": "ANCHOR"}
    S.devices[uid]["net_state"] = state

def handle_rankcoll(parts):
    """+RANKCOLL,<uid>,<rank> — two different anchors share one 16-bit rank.

    The rank is the 802.15.4 short address AND the identity used by the
    host list, so a collision makes the two anchors look like one device and
    they fight over the same TDMA slot (P1-4)."""
    try:
        uid = parts[1].strip()
        rank = int(parts[2].strip())
    except (ValueError, IndexError):
        return
    label = get_label(uid)
    set_status(f"⚠ rank 冲突: 基站 {label} (R{rank}) 与另一台基站 rank 相同", "warning")
    d = S.devices.get(uid)
    if d is not None:
        d["rank_collision"] = True

def handle_netnbr(parts):
    """+NETNBR,<rank>,<n_neighbors>[,<zone_id>,<ref_rank>] — how many anchors
    this one hears.
    The Root's neighbour count is its coverage: a Root that hears almost
    nobody can never complete the network, so the operator should pick a
    better one (P1-1).

    M2 appends the zone the anchor joined and the clock reference it picked
    (65535 = none yet).  They are optional: an anchor running the old
    firmware does not send them."""
    try:
        rank = int(parts[1].strip())
        n = int(parts[2].strip())
    except (ValueError, IndexError):
        return
    S.net_nbr_count[rank] = n
    uid = f"{rank:04X}"
    if uid not in S.devices:
        S.devices[uid] = {"trail": [], "type": "ANCHOR", "rank": rank}
    d = S.devices[uid]
    d["n_neighbors"] = n
    # The zone and the reference edge — the two things that make the mesh
    # work without a Root.  Optional: an old anchor sends neither.
    if len(parts) > 3:
        try:
            d["zone"] = int(parts[3].strip())
        except ValueError:
            pass
    if len(parts) > 4:
        try:
            d["zone_ref"] = int(parts[4].strip())
        except ValueError:
            pass

def _check_root_coverage():
    """P1-1: the Root must be able to reach the other anchors.  Its neighbour
    count is the only coverage measure we have; if the chosen Root hears
    almost nobody, suggest the anchor with the best coverage instead.
    """
    root_rank = getattr(S, "net_root_rank", 0)
    root_nbr = S.devices.get(f"{root_rank:04X}", {}).get("n_neighbors")
    if root_nbr is not None and root_nbr < 2:
        cands = [(d.get("n_neighbors", 0), int(d.get("rank") or 0))
                 for uid, d in S.devices.items()
                 if d.get("type") == "ANCHOR" and d.get("n_neighbors") is not None]
        best = max(cands) if cands else None
        hint = ""
        if best and best[1] != root_rank and best[0] > root_nbr:
            hint = (f"\n\n覆盖度更好的基站：R{best[1]}（邻居数 {best[0]}）。\n"
                    f"建议改用 R{best[1]} 作为 Root 重新组网。")
        set_status(f"⚠ Root R{root_rank} 覆盖不足（邻居数 {root_nbr}）", "warning")
        messagebox.showwarning("Root 覆盖不足",
            f"Root R{root_rank} 只能听到 {root_nbr} 个邻居基站。\n\n"
            "覆盖不足的 Root 无法把时隙表分发给所有基站，\n"
            "组网可能不完整。\n"
            f"请把 Root 换到覆盖更好的基站后重新组网。{hint}",
            parent=root)

def handle_posmiss(parts):
    """+POSMISS,<uid>,<lost_this_gap>,<total_lost> -- the reports of a
    tag that never arrived.

    The tag counts the rounds it solves in and publishes the number with
    every report (byte 2 of the frame).  A round whose report could not be
    sent leaves a hole in that number, and the hole IS the loss.  The
    gateway used to throw the number away, so a tag that was silently
    dropping half of its reports looked exactly like a working one.
    """
    uid = parts[1].strip()
    try:
        lost = int(parts[2].strip())
        total = int(parts[3].strip()) if len(parts) > 3 else lost
    except (ValueError, IndexError):
        return
    d = S.devices.get(uid)
    if d is not None:
        d["pos_lost"] = total
    set_status(f"标签 {get_label(uid)} 丢失 {lost} 个上报（累计 {total} 个）", "warning")


def handle_pos(parts):
    uid = parts[1].strip()
    # P0: a corrupted serial line (a truncated field, a stray character)
    # used to raise ValueError right here.  The exception propagated out
    # of parse_line() into poll_serial(), which then never re-armed its
    # own timer -- the live view froze for good and the RX queue grew
    # without bound.  A line that cannot be parsed is DROPPED.
    try:
        x, y, z = float(parts[2]), float(parts[3]), float(parts[4])
        q = int(parts[5])
        # The flags and the residual are appended at the end of the line.
        flags  = int(parts[6]) if len(parts) > 6 else 0
        rms_mm = int(parts[7]) if len(parts) > 7 else 0
        # P1-7: the round counter of the tag (byte 2 of the report).  A hole
        # in it is a report that never arrived -- the gateway counts those.
        seq = int(parts[8]) if len(parts) > 8 else None
        # M2: the zone the fix was solved in.  The same (x,y) means
        # different things in different zones, so the zone belongs to the
        # position -- a consumer that drops it mixes two coordinate
        # systems.  255 (DL_ZONE_ID_NONE) = "solved in no zone", which is
        # what a tag running the old firmware sends.
        zone = int(parts[9]) if len(parts) > 9 else 255
        # P2-4: the MOTION of the tag.  The position of a moving tag is
        # CARRIED FORWARD to the present by the tag itself, so it is not a
        # measurement of where the tag is right now -- and a consumer that
        # cannot tell the two apart draws a path the tag never walked.
        #
        # flags2 bit 0 = the position was carried forward (by more than
        #          DL_POS2_EXTRAP_MIN_CM -- a displacement, not just "there
        #          was a window"),
        #          bit 1 = a velocity fit hit the speed ceiling (refused),
        #          bit 2 = vx/vy/age carry real numbers (a REAL fit),
        #          bit 3..5 = WHY the fit was refused (P3-12): 0 none,
        #          1 geometry, 2 residual, 3 not significant, 4 speed cap.
        # A gateway that runs the old firmware sends no such field, and the
        # motion is then "none" -- which is right: an old tag never
        # extrapolates.
        flags2 = int(parts[10]) if len(parts) > 10 else 0
        vx     = int(parts[11]) if len(parts) > 11 else 0
        vy     = int(parts[12]) if len(parts) > 12 else 0
        age_ms = int(parts[13]) if len(parts) > 13 else 0
        # P3: the FORMAT of the report.  The gateway appends "PV=<n>" to
        # the line; a line without it comes from a gateway that is too old
        # to say which layout it is looking at.
        pv = int(parts[14]) if len(parts) > 14 else None
    except (ValueError, IndexError):
        return
    # P3: DISPATCH ON THE FORMAT.
    #
    # The report has grown three times (22 -> 24 -> 26 -> 32 bytes) and a
    # tag that runs an old firmware still sends the old layout.  The
    # offsets are the same in every layout, but the MEANING of the tail is
    # not -- so "the field is at this index" is not a reason to read it:
    # the consumer has to be told WHICH layout it is looking at.
    #
    #   PV = 0 (LEGACY)   the old report: no motion fields at all.  They
    #                      are zeroed -- not "read and believed".
    #   PV = 1 (CURRENT)  the report of today: the motion fields are read.
    #   PV = 2, 3          a layout this host does not know.  The report
    #                      is REFUSED: it is not drawn and not smoothed,
    #                      because its bytes are not the fields this host
    #                      would read.
    #
    # A line WITHOUT the PV field comes from a gateway that predates the
    # version.  Such a gateway forwards the motion fields only if it is
    # the one that was updated with them (P2-4) -- so the presence of the
    # fields in the line is what decides, and the behaviour is exactly
    # what it was before this change.
    if pv is None:
        pv = PV_CURRENT if len(parts) > 13 else PV_LEGACY
    if pv == PV_LEGACY:
        flags2 = 0; vx = 0; vy = 0; age_ms = 0
    elif pv != PV_CURRENT:
        # An unknown format: refuse the whole report (see below).
        pass
    if uid not in S.devices:
        S.devices[uid] = {"trail": [], "type": "TAG", "coord_known": False}
    d = S.devices[uid]
    if seq is not None:
        d["seq"] = seq
    # P3: an UNKNOWN format is refused.  The report is not drawn, not
    # smoothed and not counted as a fix: the bytes of a layout this host
    # does not know are not the fields it would read out of them, and a
    # position that was read out of the wrong bytes is worse than no
    # position at all.  The tag stays in the device list (it is alive) and
    # the operator is told, once per report.
    if pv not in (PV_LEGACY, PV_CURRENT):
        d["pos_format"] = pv
        d["pos_format_bad"] = d.get("pos_format_bad", 0) + 1
        set_status(f"标签 {get_label(uid)} 的位置报格式无法识别（PV={pv}），已拒绝绘制",
                   "warning")
        return
    d["pos_format"] = pv
    # P4-2: a ZONE SWITCH is not a jump.
    #
    # The same (x, y) means different things in different zones — the tag
    # is solved against a different set of anchors — so a tag that walks
    # from one zone into another produces a position jump that is NOT an
    # error.  Treating it as an outlier would freeze the displayed
    # position at the old zone's coordinates, and treating it as a normal
    # fix would draw a straight line across the boundary that the tag
    # never walked.
    #
    # So the switch is SMOOTHED (tau = 300 ms) and the frame is marked
    # low-confidence.  This is a display-level treatment: the tag's own
    # solve is per zone anyway, and the multi-zone handover (one beacon
    # carrying several zones) would need a frame format change, which is
    # out of scope here.
    prev_zone = d.get("zone")
    zone_switched = (prev_zone is not None and zone != 255 and prev_zone != 255
                      and int(prev_zone) != int(zone))
    d["zone"] = zone

    # --- The ID space is shared by anchors and tags -------------------------
    # Both are a CRC16 over the 96-bit STM32 UID, rendered as 4 hex digits,
    # so a tag can collide with an anchor's id (8 anchors x 16 tags ~ 2%).
    # The host keys the devices by that id alone, so a colliding tag would
    # have its position written into the ANCHOR's record — and the anchor
    # would then be drawn at the tag's place on the map.
    #
    # The position of a colliding tag is therefore NOT written into the
    # anchor's record.  The conflict is counted and reported: it is a
    # configuration problem (two devices with the same id) and the operator
    # has to fix it, not something the host may paper over.
    if is_anchor_device(d):
        d["id_conflict"] = d.get("id_conflict", 0) + 1
        S.n_id_conflicts = getattr(S, "n_id_conflicts", 0) + 1
        # The raw values are kept for diagnostics only — the smoothed
        # position, the height and the trail stay untouched.
        d["conf_rx"] = x; d["conf_ry"] = y; d["conf_q"] = q
        return

    # --- TDOA position smoothing: outlier rejection + exponential filter ---
    SMOOTH_ALPHA   = 0.3      # blend factor (0.3 = 30% new, 70% old)

    # P0-1: how long the last known velocity may still be used to push the
    # previous position forward (seconds).  A frame without a velocity
    # means the tag refused the motion fit on THAT frame — it may well be
    # moving still — so the last velocity is used instead of letting the
    # filter drag the position back.  0.3 s = 6 frames: long enough to
    # bridge a refused fit, short enough that a tag that stopped long ago
    # is not pushed on.
    VEL_REUSE_S     = 0.30

    # P2-1: the jump threshold follows the TIME, not a fixed distance.
    # A fixed 2 m is wrong in both directions: after a stall (a second
    # without a fix) a tag that simply walked 2.5 m is legitimate and used
    # to be thrown away, while at 20 Hz a 1 m glitch is not a jump at all
    # and used to be accepted.  The threshold is therefore the distance a
    # tag can cover in the gap at OUTLIER_SPEED_MPS, with a floor of
    # OUTLIER_MIN_M for the fast case (20 Hz → 50 ms → 0.15 m).
    OUTLIER_MIN_M    = 0.5    # never accept a jump shorter than this
    OUTLIER_SPEED_MPS = 3.0   # ... but always accept this fast

    # P4-2: the time constant of the smoothing across a zone boundary.
    # Long enough that the trail does not jump, short enough that the tag
    # is where it really is within a third of a second.
    ZONE_SWITCH_TAU_S = 0.30

    # The largest step the zone-switch smoothing may take in one frame.
    # alpha = 1 − exp(−dt/τ) grows with the gap: after a second without a
    # fix it is 0.96, i.e. the position jumps almost all the way to the new
    # zone's coordinates — which is exactly the jump the smoothing is
    # there to hide.  Capping it keeps the handover gradual whatever the
    # gap was.
    ZONE_SWITCH_ALPHA_MAX = 0.35

    # How long the low-confidence marker is held after a zone switch.
    # The marker used to be a FLAG: the switch set it, and the very next
    # frame (50 ms later at 20 Hz) cleared it again — so it blinked for
    # one frame and the operator saw nothing.  Held for 0.8 s it can be
    # read.
    LOW_CONF_HOLD_S = 0.8

    # THE QUALITY SCALE.
    #
    # The tag sends a SCORE on 0..1000 (bigger is better) and the special
    # value 65535 for "no solution".  Before the scale was pinned down the
    # tag sent the RESIDUAL in millimetres under the same name — so a big
    # number meant a BAD fix — while this code read it as "higher is
    # better".  The host therefore threw the good fixes away and kept the
    # bad ones.  One scale, one meaning.
    #
    # The thresholds are NOT written here: they live in the firmware
    # (shared/shared_data/downlink_protocol.h) and the gateway reports
    # them (AT+CALIB? -> +CALIB,...).  The host asks for them at connect
    # time and uses the gateway's numbers from then on — so a change of
    # the quality model can no longer leave the host banding the score
    # with stale numbers.  The values in S.q_thresholds are the gateway's
    # until it answers, and the compiled-in ones after that only if it
    # does not know the command at all.
    q_thr = S.q_thresholds
    # The two bars in use (the gateway's numbers, or the built-in
    # fallback).  .get() so a state that does not know one of them still
    # works instead of raising.
    outlier_thr = q_thr.get("outlier", Q_OUTLIER)
    jump_min_thr = q_thr.get("jump_min", Q_JUMP_MIN)

    prev_x = d.get("x")       # last smoothed position (None on first fix)
    prev_y = d.get("y")
    now = time.time()

    # A "no solution" report (or one that went stale in the tag) carries no
    # position at all.  It must not be smoothed into the previous fix —
    # that would drag the displayed position towards the origin — and it
    # must not extend the trail either: the trail is the path the tag
    # actually walked.
    no_fix = (q >= QUALITY_NONE)

    # R7-A: a fix the outlier threshold rejects is not taken AT ALL.
    #
    # Before this, nothing rejected on the quality alone: the score only
    # ever came into the jump guard below, and that guard only fired
    # when the position had ALSO moved too far.  A garbage fix (the
    # calibration set says a bad fix scores 0) that happened to land
    # near the previous position was therefore smoothed into the trail
    # and shown as if it were good.  The threshold was documented as
    # "rejected — the position is not taken", and now it is.
    #
    # The tag is still alive, so the bookkeeping below still runs; only
    # the POSITION is refused.
    worthless = (not no_fix) and q < outlier_thr

    if worthless:
        d["dropped"] = d.get("dropped", 0) + 1
    elif not no_fix and prev_x is not None and prev_y is not None:
        # The gap is measured from the last ACCEPTED position — a dropped
        # frame must not make the next jump look bigger than it is.
        dt = now - d.get("last_acc_t", now)
        if dt < 0.0:
            dt = 0.0
        jump_max = max(OUTLIER_MIN_M, OUTLIER_SPEED_MPS * dt)
        # P2-9: the jump guard must not throw away the frames that are
        # hardest to replace.
        #
        # The threshold above is "how far the tag could have walked while
        # nothing was measured" -- it knows about the tag's SPEED only as a
        # fixed 3 m/s.  But a frame that carries a velocity says how fast
        # the tag is REALLY going, and a frame that was carried forward
        # (EXTRAPOLATED) describes the position at the epoch of its
        # measurement, not at this instant: two frames of the same tag can
        # therefore differ by the CARRY as well as by the walk.
        #
        # The guard threw those frames away -- and it threw them away at
        # exactly the moment they matter most (a fast-moving tag), leaving
        # a HOLE in the trail right where the operator is looking.
        #
        # So the allowance grows by what the tag itself says:
        #   - the walk at the reported speed over the gap (dt),
        #   - the carry: the position of an extrapolated frame belongs to
        #     the epoch of its measurement, so it may differ from the
        #     previous frame by the carry itself (speed x age).
        # The guard still catches a jump that the tag's own numbers do
        # NOT explain -- which is what a glitch looks like.
        if flags2 & 0x04:
            _v_mps = math.hypot(vx, vy) * 0.01
            jump_max += _v_mps * dt
            jump_max += _v_mps * (age_ms / 1000.0)
        dist = math.hypot(x - prev_x, y - prev_y)
        if zone_switched:
            # P4-2: the zone changed under the tag's feet — smooth it
            # with a 300 ms time constant instead of calling it an
            # outlier, and mark the handover low-confidence.
            alpha = 1.0 - math.exp(-dt / ZONE_SWITCH_TAU_S) if dt > 0 else 1.0
            if alpha > ZONE_SWITCH_ALPHA_MAX:
                alpha = ZONE_SWITCH_ALPHA_MAX
            d["x"] = prev_x * (1.0 - alpha) + x * alpha
            d["y"] = prev_y * (1.0 - alpha) + y * alpha
            d["last_acc_t"] = now
            # The marker is a TIMER, not a flag: it survives the frames
            # that follow the switch (see the single decision point
            # below).
            d["low_conf_until"] = now + LOW_CONF_HOLD_S
        elif dist > jump_max and q < jump_min_thr:
            # Outlier: position jumped too far for the time that passed
            # AND the fix is too poor to believe.  The quality bar here
            # is DL_Q_JUMP_MIN, not DL_Q_OUTLIER: with the outlier
            # threshold at 1 this guard degenerated into "the quality is
            # 0", which is the rejection bar above, and so it never
            # fired on its own.  A jump with a middling quality may
            # really be a tag that moved (or a zone handover) and must
            # not be thrown away.
            d["dropped"] = d.get("dropped", 0) + 1
        else:
            # Accepted: exponential smoothing — but with a FEED-FORWARD.
            #
            # P0-1: a frame the tag CARRIED FORWARD to the present is
            # already "now".  Smoothing it against the PREVIOUS position
            # (one frame older still) drags it back by the filter's lag:
            # an exponential filter lags a ramp by (1-α)/α frames, and
            # with α = 0.3 and 50 ms frames that is 2.33 frames = 117 ms.
            # That is exactly the lag the tag's own extrapolation just
            # removed — so the operator would watch the compensation
            # (P0-M1) being undone again, at 12/23/35 cm for 1/2/3 m/s.
            #
            # So the previous position is first advanced by the tag's
            # velocity over the gap (a feed-forward).  The filter then
            # smooths the INNOVATION — how far the tag departed from a
            # straight line — instead of the position itself, and the lag
            # is gone while the noise smoothing stays.
            #
            # The velocity is the one in the frame.  P1-2: VEL_VALID alone
            # is enough -- it says "the velocity is a real fit", and it is
            # deliberately INDEPENDENT of EXTRAPOLATED (which says "the
            # position was moved by more than 2 cm").  A frame whose
            # displacement was small still carries a usable velocity, and
            # demanding the EXTRAPOLATED bit as well would throw it away.
            #
            # A frame without one means the tag refused the fit on THIS
            # frame (it may well still be moving), so the last velocity
            # seen is used — but only while it is younger than
            # VEL_REUSE_S, or a tag that stopped long ago would keep being
            # pushed forward.
            vx_mps = 0.0
            vy_mps = 0.0
            if flags2 & 0x04:
                # the frame carries a real velocity (cm/s -> m/s)
                vx_mps = vx * 0.01
                vy_mps = vy * 0.01
                d["last_vx_mps"] = vx_mps
                d["last_vy_mps"] = vy_mps
                d["last_v_t"] = now
            elif (d.get("last_v_t") is not None
                  and now - d["last_v_t"] <= VEL_REUSE_S):
                vx_mps = d.get("last_vx_mps", 0.0)
                vy_mps = d.get("last_vy_mps", 0.0)
            px = prev_x + vx_mps * dt
            py = prev_y + vy_mps * dt
            d["x"] = px * (1.0 - SMOOTH_ALPHA) + x * SMOOTH_ALPHA
            d["y"] = py * (1.0 - SMOOTH_ALPHA) + y * SMOOTH_ALPHA
            d["last_acc_t"] = now
    elif not no_fix:
        # First fix: no smoothing
        d["x"] = x
        d["y"] = y
        d["last_acc_t"] = now

    # ONE place decides the low-confidence marker (P4-2 / R6-H4).
    #
    # It is a TIMER: a zone switch sets "low confidence until T", and the
    # marker stays up for LOW_CONF_HOLD_S even when the frames that follow
    # are ordinary ones.  A no-fix frame does not clear it either — it is
    # a statement about the last handover, not about this frame.
    d["low_conf"] = 1 if now < d.get("low_conf_until", 0.0) else 0

    d["rx"] = x; d["ry"] = y  # raw (unsmoothed) for diagnostics
    d["online"] = True; d["z"] = z; d["q"] = q
    d["flags"] = flags
    d["rms_mm"] = rms_mm
    # Was the height MEASURED, or is it the plane of the anchors?  The tag
    # says so in the flags; with coplanar anchors the height carries no
    # information at all and must not be used as if it did.
    d["z_valid"] = bool(flags & 0x01)
    # (R7-M2 / P1-A) The 3D solve ran, but the height's own uncertainty was
    # too large to publish it as a measurement: z_valid is then 0 while the
    # position is still the 3D fit.
    d["z_uncertain"] = bool(flags & 0x20)
    d["no_fix"] = no_fix
    # P2-4: the MOTION of the tag.  "extrap" says that this position was
    # CARRIED FORWARD to the present by the tag (the solution of an older
    # window plus the fitted velocity times the age) -- it is not a
    # measurement of where the tag is right now, and the trail draws it
    # differently for that reason.
    d["extrap"] = bool(flags2 & 0x01)
    d["speed_capped"] = bool(flags2 & 0x02)
    d["vel_valid"] = bool(flags2 & 0x04)
    # P3-12: WHY the tag refused the velocity fit on this frame (0 = it
    # did not refuse it): 1 geometry, 2 residual, 3 not significant,
    # 4 speed ceiling.
    d["reject"] = (flags2 >> 3) & 0x07
    d["vx"] = vx
    d["vy"] = vy
    # P2-8: what the velocity field carries depends on ONE flag.
    #
    #   VEL_VALID = 1  the frame carries a REAL velocity -- vx/vy are its
    #                  components and the magnitude is their length.
    #   VEL_VALID = 0  there is no usable velocity, and vx carries the
    #                  MAGNITUDE the refused fit claimed (vy is 0).  The
    #                  fit was refused, but it did say something, and
    #                  without this the operator sees "0 cm/s" and cannot
    #                  tell "the tag is quick" from "the fit fell apart".
    #
    # The magnitude is NOT a velocity: it must never be used to move the
    # tag.  The rule is the flag, and the flag is in the frame.
    if d["vel_valid"]:
        d["fit_speed_cm_s"] = math.hypot(vx, vy)
    else:
        d["fit_speed_cm_s"] = abs(vx)
    d["age_ms"] = age_ms
    S.last_update[uid] = time.time()
    S.timed_out.discard(uid)

    if not no_fix and not worthless:
        # Trail uses smoothed position.  P2-4: the point carries the
        # "carried forward" mark, so the trail can show which part of the
        # path is an extrapolation and which part is measured.
        d["trail"].append((d["x"], d["y"], 1 if d.get("extrap") else 0))
        if len(d["trail"]) > 300:
            d["trail"].pop(0)

# ═══════════════════════════════════════════════════════════════════════════
#  P1-2: the coordinate read-back
#
#  The coordinate is the ONE thing the TDOA solve depends on, and it lives
#  on the anchor — the host's copy is only what it *believes* the anchor
#  holds.  Before a network is started the host therefore asks every anchor
#  what it actually has (AT+COORD? → the gateway queries the anchor over
#  UWB) and compares the two.  A mismatch is not cosmetic: the anchors
#  would solve against a coordinate that nobody has verified.
#
#  The coordinate of an anchor is lost on reboot (it lives in the anchor's
#  RAM only), so this check is what makes that visible instead of letting
#  the network silently solve against (0,0).
# ═══════════════════════════════════════════════════════════════════════════
def coord_check_begin(expected, timeout_ms=15000):
    """Ask every anchor for its coordinate.

    expected : {uid: (x_m, y_m, z_m)} — the host's own values
    The result is delivered to S._coord_check_cb as a list of
    (uid, expected, got); got is None when the anchor did not answer.
    """
    S._coord_check = {
        "expect": dict(expected),
        "got": {},
        "pending": set(expected.keys()),
        "queue": list(expected.keys()),
        "timer": None,
    }
    S._coord_check["timer"] = root.after(timeout_ms, coord_check_finish)
    _coord_check_next()


def _coord_check_next():
    """Ask the next anchor.

    One query at a time: the gateway blocks for a few hundred milliseconds
    while it waits for an anchor to answer, and asking the whole roster in
    one go would pile every command into the gateway's UART ring at once.
    """
    chk = getattr(S, "_coord_check", None)
    if chk is None or not chk["queue"]:
        return
    uid = chk["queue"].pop(0)
    send_cmd(f"AT+COORD?={uid}")


def coord_check_finish():
    """The read-back is complete (all the answers are in, or it timed out)."""
    chk = getattr(S, "_coord_check", None)
    if chk is None:
        return
    S._coord_check = None
    if chk["timer"]:
        try:
            root.after_cancel(chk["timer"])
        except Exception:
            pass
    diffs = []
    for uid, exp in chk["expect"].items():
        got = chk["got"].get(uid)
        if got is None:
            diffs.append((uid, exp, None))
        elif (abs(got[0] - exp[0]) > 0.02
              or abs(got[1] - exp[1]) > 0.02
              or abs(got[2] - exp[2]) > 0.02):
            diffs.append((uid, exp, got))
    cb = getattr(S, "_coord_check_cb", None)
    S._coord_check_cb = None
    if cb:
        cb(diffs)


def handle_coord_err(parts):
    """The anchor did not answer a coordinate query."""
    uid = parts[1].strip()
    chk = getattr(S, "_coord_check", None)
    if chk and uid in chk["pending"]:
        chk["got"][uid] = None
        chk["pending"].discard(uid)
        if not chk["pending"]:
            root.after(0, coord_check_finish)
        else:
            _coord_check_next()
        return
    set_status(f"基站 {uid} 没有回答坐标查询", "warning")


def coord_batch_write(pairs, timeout_ms=20000):
    """Write coordinates to the anchors and wait for the acknowledgements.

    pairs : {uid: (x_m, y_m, z_m)}
    The result is delivered to S._coord_batch_cb as (acked, rejected):
      acked    : the uids that acknowledged
      rejected : {uid: reason} — refused by the host (out of range, or
                 P5-1: standing on top of another anchor) or by the
                 gateway / the anchor (COORD_ERR).  D6: before, a
                 refused anchor simply vanished from the result, so the
                 caller could not tell "refused" from "timed out".
    """
    pairs = dict(pairs)
    # P5-1: check every coordinate against the anchors around it BEFORE
    # anything goes out.  A coincidence is refused (the anchor keeps the
    # coordinate it had); a strange spacing is only reported, because a
    # deliberately spread-out anchor is legal.
    rejected = {}
    warn_lines = []
    for uid in list(pairs.keys()):
        others = _coord_others(exclude_uid=uid)
        reason, detail, warns = _coord_sanity(pairs[uid], others)
        if reason:
            pairs.pop(uid, None)
            rejected[uid] = reason
            set_status(f"坐标不合理，未下发 → {get_label(uid)}：{detail}",
                       "error")
        for w in warns:
            warn_lines.append(f"{get_label(uid)}：{w}")
    S._coord_batch = {"want": pairs, "ok": {}, "rejected": rejected,
                      "timer": None, "warnings": warn_lines}
    S._coord_batch["timer"] = root.after(timeout_ms, coord_batch_finish)
    _coord_batch_next()


# The coordinate is shipped to the anchor as a signed 16-bit centimetre
# value.  Anything beyond the deployment envelope wraps around inside the
# anchor and places it at a mirrored position, which silently destroys
# the TDOA solution for the whole zone — so the host refuses it up front.
#
# D3 (stability plan): the envelope is now +-300 m on all three layers
# (host / gateway / anchor).  A wrapped payload cannot be told apart from
# a legitimate negative coordinate, so the limit has to sit clearly below
# the int16 range (327.67 m) while staying far above any real site.
COORD_ABS_MAX_M = 300.0


def _coord_range_ok(x, y, z):
    """True when all three coordinates fit the int16 centimetre field."""
    try:
        vals = (float(x), float(y), float(z))
    except (TypeError, ValueError):
        return False
    return all(abs(v) <= COORD_ABS_MAX_M for v in vals)


# ══════════════════════════════════════════════════════════════════════
#  P5-1: is this coordinate PLAUSIBLE?
#
#  Two mistakes actually happen when a site is deployed, and both of them
#  destroy the TDOA solution of the whole zone SILENTLY:
#
#    1. two anchors are given (nearly) the same position — their TDOA
#       pair is degenerate, they sit in each other's near field, and the
#       tag hears one of them much louder than the other;
#    2. one anchor is given a position that does not fit the pattern of
#       the others — a typo (10.0 written as 100.0), or an anchor of
#       another site that was left in the roster.
#
#  The first is REFUSED (it is never what anybody wants); the second is
#  only a WARNING (a deliberately spread-out anchor is legal).
#
#  The hard limit: two anchors closer than this are not two anchors.  At
#  0.5 m their antennas are in each other's near field, and the TDOA
#  between them says nothing about where the tag is.
COORD_MIN_SEP_M = 0.50

# Two anchors are treated as standing on the SAME floor when their
# heights differ by less than this.  The coincidence test below is a
# HORIZONTAL one, and it needs the floor first: an anchor 2 m above
# another one can be 0.1 m away horizontally without being anywhere near
# it — the old 3-D test refused that layout, and the operator had no way
# to get past the refusal.
#
# The value matches the gateway's GW_COORD_SAME_FLOOR_CM (50 cm), so the
# host and the gateway agree on what "the same floor" means.
COORD_SAME_FLOOR_M = 0.50

# The soft limits: the nearest-neighbour distance of the anchor being
# written, compared with the MEDIAN nearest-neighbour distance of the
# anchors around it.  A factor of five up or down is not a layout, it is
# a typo — but it is the operator's call, not ours.
COORD_SPACING_HI = 5.0
COORD_SPACING_LO = 0.2

# The accuracy requirement of the deployment profile: the coordinate
# error must stay below 5% of the spacing (10 m spacing -> 0.5 m).  In a
# ONE-DIMENSIONAL layout (a corridor) the requirement is 2%, because
# there the spacing IS the whole geometry.
COORD_ERR_PCT    = 0.05
COORD_ERR_PCT_1D = 0.02


def _coord_reason_text(reason):
    """Human-readable text for a coordinate-write refusal.

    The reason travels as a short code (the wire format allows 8
    characters), so it has to be translated before it reaches the
    operator — a raw "TOOCLOSE" in a dialog tells nobody anything. """
    return {
        "RANGE":    "坐标超出量程",
        "FORMAT":   "坐标格式错误",
        "TOOCLOSE": "与同一层其它基站的水平距离过近（小于 0.50 m）",
    }.get(reason, reason or "未知原因")


def _coord_others(exclude_uid=None):
    """{uid: (x, y, z)} — the coordinates of every anchor but one.

    is_anchor_device() and not "type == ANCHOR": the type the gateway
    reports is the type of the frame it saw last, so a flipped type would
    silently remove an anchor from the geometry check that is supposed to
    catch exactly that kind of mistake.
    """
    out = {}
    for uid, d in S.devices.items():
        if not is_anchor_device(d):
            continue
        if exclude_uid is not None and uid == exclude_uid:
            continue
        if d.get("ax") is None:
            continue
        out[uid] = (float(d["ax"]), float(d["ay"]), float(d.get("az") or 0.0))
    return out


def _median(vals):
    """The median of a list of numbers (None for an empty list)."""
    v = sorted(vals)
    n = len(v)
    if n == 0:
        return None
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def _coord_sanity(xyz, others):
    """Is this position plausible next to the anchors around it?

    xyz     : (x, y, z) in metres — the position that is about to be written
    others  : {uid: (x, y, z)} — the positions of the OTHER anchors

    Returns (reason, detail, warnings):
      reason  : None, or a machine-readable refusal ("TOOCLOSE")
      detail  : the sentence that explains the refusal
      warnings: a list of sentences about a suspicious (but legal) layout
    """
    warnings = []
    try:
        x, y, z = (float(v) for v in xyz)
    except (TypeError, ValueError):
        return ("FORMAT", "坐标不是数字", warnings)
    if not others:
        return None, None, warnings

    # ── 1. the coincidence ────────────────────────────────────────────
    # Two anchors on the SAME floor that are less than COORD_MIN_SEP_M
    # apart HORIZONTALLY stand on top of each other: the time difference
    # between them is 0 and the solve goes silently wrong.
    #
    # The distance is horizontal on purpose.  Anchors on different floors
    # are always allowed — a vertical stack is a legal deployment, and the
    # old 3-D test refused it whenever the floor-to-floor gap happened to
    # be below 0.5 m.
    #
    # The 3-D distance is kept separately: it is what the SPACING check
    # below compares against the median, and that statistic describes how
    # the whole neighbourhood is spread out.
    best_d = None          # nearest 3-D distance  (spacing statistics)
    best_uid = None
    best_h = None          # nearest horizontal distance on the same floor
    best_h_uid = None
    for uid, (ox, oy, oz) in others.items():
        d = math.sqrt((x - ox) ** 2 + (y - oy) ** 2 + (z - oz) ** 2)
        if best_d is None or d < best_d:
            best_d = d
            best_uid = uid
        if abs(z - oz) < COORD_SAME_FLOOR_M:
            h = math.hypot(x - ox, y - oy)
            if best_h is None or h < best_h:
                best_h = h
                best_h_uid = uid
    if best_h is not None and best_h < COORD_MIN_SEP_M:
        return ("TOOCLOSE",
                f"与基站 {get_label(best_h_uid)} 在同一层的水平距离只有 {best_h:.2f} m"
                f"（小于 {COORD_MIN_SEP_M:.2f} m）——两个基站不能站在同一个位置",
                warnings)

    # ── 2. the spacing against the spacing of the others ───────────────
    # The median nearest-neighbour distance of the anchors around it is
    # the "typical spacing" of this site.  With fewer than three of them
    # there is no typical spacing to compare against, and inventing one
    # would produce noise instead of a finding.
    if len(others) >= 3:
        nn = []
        for uid, (ox, oy, oz) in others.items():
            dmin = None
            for uid2, (qx, qy, qz) in others.items():
                if uid2 == uid:
                    continue
                d = math.sqrt((ox - qx) ** 2 + (oy - qy) ** 2 + (oz - qz) ** 2)
                if dmin is None or d < dmin:
                    dmin = d
            if dmin is not None:
                nn.append(dmin)
        med = _median(nn)
        if med and med > 0.0 and best_d is not None:
            if best_d > COORD_SPACING_HI * med:
                warnings.append(
                    f"孤立：最近邻 {best_d:.2f} m（三维），是周围基站间距中位数 "
                    f"{med:.2f} m 的 {best_d / med:.1f} 倍")
            elif best_d < COORD_SPACING_LO * med:
                warnings.append(
                    f"过近：最近邻 {best_d:.2f} m（三维），只有周围基站间距中位数 "
                    f"{med:.2f} m 的 {best_d / med:.2f} 倍")
    return None, None, warnings


def _layout_is_1d(points):
    """True when the anchors lie (nearly) on a line.

    The deployment profile asks for 2% of the spacing in a ONE-
    DIMENSIONAL layout (a corridor) and 5% everywhere else — and the
    difference matters, because in a corridor the spacing IS the whole
    geometry.  So the layout has to be RECOGNISED, not assumed: a
    warehouse aisle of eight anchors and a square of four anchors look
    the same in the file format.

    The test: the farthest pair defines the axis, and every other anchor
    has to sit within 5% of that length from the line through them.
    """
    pts = [(float(p[0]), float(p[1])) for p in points if p is not None]
    if len(pts) < 3:
        return False
    best = (0.0, 0, 1)
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            d = math.dist(pts[i], pts[j])
            if d > best[0]:
                best = (d, i, j)
    d, i, j = best
    if d <= 0.0:
        return False
    ux = (pts[j][0] - pts[i][0]) / d
    uy = (pts[j][1] - pts[i][1]) / d
    max_perp = 0.0
    for p in pts:
        vx = p[0] - pts[i][0]
        vy = p[1] - pts[i][1]
        perp = abs(vx * uy - vy * ux)     # the component across the axis
        if perp > max_perp:
            max_perp = perp
    return max_perp < 0.05 * d


def _coord_batch_next():
    """Write to the next anchor — one at a time, so that the gateway's UART
    ring never holds more than one command."""
    bat = getattr(S, "_coord_batch", None)
    if bat is None or not bat["want"]:
        return
    uid = next(iter(bat["want"]))
    x, y, z = bat["want"][uid]
    if not _coord_range_ok(x, y, z):
        # Drop it from the batch and report it — never send a coordinate
        # the anchor would have to wrap around.  D6: it goes into the
        # "rejected" set, so the summary at the end names it instead of
        # letting it vanish from the result.
        bat["want"].pop(uid, None)
        bat["rejected"][uid] = "RANGE"
        set_status(f"坐标超量程，未下发 → {get_label(uid)}", "error")
        if not bat["want"]:
            root.after(0, coord_batch_finish)
        else:
            _coord_batch_next()
        return
    send_cmd(f"AT+COORD={uid},{x:.2f},{y:.2f},{z:.2f}")


def coord_batch_finish():
    bat = getattr(S, "_coord_batch", None)
    if bat is None:
        return
    S._coord_batch = None
    if bat["timer"]:
        try:
            root.after_cancel(bat["timer"])
        except Exception:
            pass
    acked = set(bat["ok"].keys())
    # D6: the rejected set (refused by the host, by the gateway or by the
    # anchor) is handed to the caller as well.  What is neither acked nor
    # rejected is what timed out — the caller can tell the two apart now.
    rejected = dict(bat.get("rejected", {}))
    # P5-1: the warnings (a legal but suspicious layout) are NOT a
    # refusal — the coordinate was written.  They are reported here, so
    # they cannot be lost between the check and the result.
    warns = list(bat.get("warnings", []))
    if warns:
        try:
            messagebox.showwarning(
                "坐标布局可疑",
                "以下坐标已经写入，但布局有点不对：\n\n" +
                "\n".join("  " + w for w in warns) +
                "\n\n请核对是不是把某个坐标写错了（常见：10.0 写成 100.0）。",
                parent=root)
        except Exception:
            set_status("坐标布局可疑：" + "；".join(warns), "warning")
    cb = getattr(S, "_coord_batch_cb", None)
    S._coord_batch_cb = None
    if cb:
        cb(acked, rejected)


def handle_cfg(parts):
    """R7-C: +CFG,<n> — the gateway reports how many anchor coordinates
    it has in its flash page.

    The number is the gateway's BELIEF table (what it was told), not the
    anchors' own state.  It is worth showing at boot: a gateway that
    comes up with 0 has no memory, and every coordinate it uses from then
    on is one it learned from a beacon.
    """
    try:
        n = int(parts[1].strip())
    except (ValueError, IndexError):
        return
    S.cfg_anchors = n
    if n > 0:
        set_status(f"网关已保存 {n} 个基站坐标（flash）", "info")


def handle_cfgerr(parts):
    """R7-C: +CFGERR,<reason> — the gateway could not write its
    coordinate table to the flash.

    The gateway keeps working (the table stays in RAM), but the
    coordinates are gone at the next power cycle and the conflict check
    starts blind.  Say so.
    """
    reason = parts[1].strip() if len(parts) > 1 else "?"
    set_status(f"网关坐标表写入 flash 失败（{reason}）"
               "—— 断电后网关会忘记基站坐标", "error")


def handle_coordstat(parts):
    """The gateway learned from an anchor's beacon whether it has a
    coordinate: +COORDSTAT,<uid>,<0|1>.

    The flag comes from the anchor itself (the COORD_VALID bit in its
    TimeSync beacon), so it is false for an anchor that was never written
    and for one that lost its coordinate on reboot.
    """
    uid = parts[1].strip()
    try:
        valid = int(parts[2].strip()) != 0
    except (ValueError, IndexError):
        return
    d = S.devices.get(uid)
    if d is not None:
        # R7-B: "the anchor says it has a coordinate" and "the anchor's
        # coordinate is the one we think it is" are different questions.
        # A conflict outranks this flag: an anchor that reports "I have a
        # coordinate" while the conflict is still open is still NOT
        # usable, so the flag must not clear the conflict.
        if valid and d.get("coord_conflict"):
            pass
        else:
            d["coord_ok"] = valid
    if not valid:
        set_status(f"基站 {get_label(uid)} 没有坐标 — 不会被算进 TDOA 解算", "warning")


def handle_coord_learn(parts):
    """+COORDLEARN,<uid>,<X.XX>,<Y.YY>,<Z.ZZ> — the gateway learned a
    coordinate from an anchor's own beacon.

    The TimeSync beacon carries the anchor's coordinate in bytes [44-49].
    That is the very same three numbers the tag's TDOA solve uses, so it
    is the strongest available evidence that this anchor really sits
    there.  The gateway sends this line only when the learned value
    CHANGES (the beacon goes out once per slot, so reporting every time
    would flood the serial line).

    Two different "coordinates" are involved and they must not be mixed:

      * the OPERATOR's coordinate — what the host has in anchor_cfg.json,
        i.e. where the operator believes the anchor is;
      * the ANCHOR's coordinate — what the anchor reports and what the
        solve actually uses.

    The learned value is therefore NOT allowed to overwrite the operator's
    value: the read-back check before network formation compares the two,
    and overwriting the operator's side would make it compare the anchor
    against itself and always agree.  When the host has no coordinate at
    all, the learned value is the only one there is and it is adopted.

    The operator's config file is never written from here either: the file
    is the operator's statement, and a beacon-learned value that quietly
    replaces it would hide a mis-placed anchor instead of reporting it.
    """
    uid = parts[1].strip()
    try:
        x, y, z = float(parts[2]), float(parts[3]), float(parts[4])
    except (ValueError, IndexError):
        return

    d = S.devices.get(uid)
    if d is None:
        d = S.devices.setdefault(uid, {"trail": []})
        d["is_anchor"] = True
    # The beacon is an anchor's beacon — the sticky flag is what keeps a
    # later "+ONLINE ... TAG" (a flipped type) from turning this record
    # into a tag again.
    d["is_anchor"] = True

    # Always remember what the anchor says, whoever the operator thinks
    # the anchor is at.
    d["gw_ax"], d["gw_ay"], d["gw_az"] = x, y, z
    d["coord_src"] = "gateway"

    old = (d.get("ax"), d.get("ay"), d.get("az"))
    known = old[0] is not None and old[1] is not None
    if known:
        try:
            same = (abs(old[0] - x) < 0.01 and abs(old[1] - y) < 0.01
                    and abs(float(old[2] or 0.0) - z) < 0.01)
        except TypeError:
            same = False
        if same:
            # The same number the operator already has — nothing changed,
            # so nothing is reported and nothing is touched.
            return
        # R7-B: a disagreement is a CONFLICT, not "known and synchronised".
        #
        # This used to set coord_ok = True (the anchor says it HAS a
        # coordinate) and coord_known = True, and only warned.  The
        # "parameters synchronised" light therefore stayed green while the
        # two numbers were different — and the light is what the operator
        # looks at before forming a network.
        #
        # coord_known stays True: the host DOES know where the anchor is.
        # coord_ok goes False: the anchor's own copy has NOT been
        # confirmed to be the one the host has.
        d["coord_conflict"] = True
        d["coord_conflict_exp"] = old
        d["coord_conflict_act"] = (x, y, z)
        d["coord_ok"] = False
        d["coord_known"] = True
        S._dirty = True
        set_status(
            f"基站 {get_label(uid)} 信标学到的坐标 ({x:.2f}, {y:.2f}, {z:.2f}) m "
            f"与上位机记录的 ({old[0]:.2f}, {old[1]:.2f}, {float(old[2] or 0.0):.2f}) m 不一致 — "
            "已标记为坐标冲突，不允许组网",
            "error")
        return

    # The host has nothing — adopt the learned coordinate.
    d["ax"], d["ay"], d["az"] = x, y, z
    d["coord_ok"] = True
    d["coord_known"] = True
    S.anchor_coords[uid] = (x, y, z)
    S._dirty = True
    set_status(f"基站 {get_label(uid)} 坐标已从信标学到: "
               f"({x:.2f}, {y:.2f}, {z:.2f}) m", "info")


def handle_coord_conflict(parts):
    """+COORDCONFLICT,<uid>,<ex>,<ey>,<ez>,<ax>,<ay>,<az> — the gateway's
    belief and the anchor's own coordinate differ (R7-B).

    The gateway hears every beacon of the grid, and a beacon carries the
    anchor's own coordinate — the very bytes the tag solves with.  So
    the gateway can notice, WITHOUT being asked, that an anchor holds a
    different coordinate than the gateway believes: the anchor was moved,
    re-programmed, or written by somebody else.

    The line carries BOTH numbers:

      * the first triple is what the gateway believes (a write the anchor
        confirmed, or a read-back);
      * the second triple is what the anchor says.

    The state is derived from them: equal means "in agreement", different
    means "conflict".  The same line is sent when the conflict goes away,
    so the host hears both.

    A conflict is not a warning — it is a reason NOT to form a network:
    the anchors would solve against a coordinate nobody believes, and the
    result would be quietly wrong.
    """
    uid = parts[1].strip()
    try:
        ex, ey, ez = float(parts[2]), float(parts[3]), float(parts[4])
        ax, ay, az = float(parts[5]), float(parts[6]), float(parts[7])
    except (ValueError, IndexError):
        return

    d = S.devices.get(uid)
    if d is None:
        d = S.devices.setdefault(uid, {"trail": []})
        d["is_anchor"] = True
    d["is_anchor"] = True

    same = (abs(ex - ax) < 0.01 and abs(ey - ay) < 0.01 and abs(ez - az) < 0.01)
    d["coord_conflict_exp"] = (ex, ey, ez)
    d["coord_conflict_act"] = (ax, ay, az)
    d["coord_known"] = True
    if same:
        # The anchor agrees with the gateway again.
        if d.get("coord_conflict"):
            d["coord_conflict"] = False
            d["coord_ok"] = True
            S._dirty = True
            set_status(f"基站 {get_label(uid)} 的坐标冲突已解除 "
                       f"({ax:.2f}, {ay:.2f}, {az:.2f}) m", "info")
        return

    d["coord_conflict"] = True
    d["coord_ok"] = False
    S._dirty = True
    set_status(f"基站 {get_label(uid)} 坐标冲突：网关记的是 "
               f"({ex:.2f}, {ey:.2f}, {ez:.2f}) m，基站自报的是 "
               f"({ax:.2f}, {ay:.2f}, {az:.2f}) m — 不允许组网", "error")


def _load_q_thresholds():
    """Ask the gateway which quality thresholds to use (R6/H7).

    The numbers live in the firmware (shared/shared_data/downlink_protocol.h)
    and the gateway reports them.  The host therefore does not keep its own
    copy of the bands — it asks, and falls back to the compiled-in numbers
    only if the gateway does not answer (an old firmware that does not
    know AT+CALIB?).

    The answer arrives asynchronously, so a timeout is armed here: if the
    gateway stays silent the fallback stays in use and the operator is
    told once, so a wrong band is visible instead of silent.
    """
    S.q_thresholds["from_gateway"] = False
    send_cmd("AT+CALIB?")
    tid = getattr(S, "_calib_timeout_id", None)
    if tid:
        try:
            root.after_cancel(tid)
        except Exception:
            pass
        S._calib_timeout_id = None
    try:
        S._calib_timeout_id = root.after(CALIB_TIMEOUT_MS, _calib_timeout)
    except Exception:
        S._calib_timeout_id = None


def _calib_timeout():
    """The gateway did not answer AT+CALIB? — keep the fallback and say so."""
    S._calib_timeout_id = None
    if S.q_thresholds.get("from_gateway"):
        return
    _t = S.q_thresholds
    set_status("网关没有回答 AT+CALIB?（固件可能太旧）— "
               f"沿用上位机内置的质量门限 (好≥{_t['good']}, 可用≥{_t['ok']}, "
               f"异常<{_t['outlier']}, 跳变<{_t['jump_min']})", "warning")


def calib_gate(gw, built=None):
    """R7-E: the calib_id is a VERSION GATE, not a suggestion.

    The gateway's thresholds are the ones its own firmware uses, so the
    host normally takes them as they are.  But a gateway whose
    calibration VERSION is not the one the host knows has been
    calibrated on different data, and the host cannot tell which of the
    two sets is right.

    So a mismatch is NOT "take the gateway's numbers anyway" (that is what
    the code did before R7-E, and it meant that a gateway with a
    *looser* calibration silently made the host accept fixes its own
    calibration would have rejected).  Instead every bar takes the
    STRICTER of the two:

      * outlier / jump_min / ok / good — a HIGHER bar is the stricter one
        (more frames rejected, fewer "good" labels), so the merged set
        can never let through a fix that either calibration would have
        rejected.

    The merged set must still be ordered (outlier < jump_min <= ok <=
    good); if it is not, nothing is adopted and the host keeps its own
    numbers.

    Returns (thresholds, note).  ``thresholds`` is None when the merge
    is not usable.
    """
    b = built or {"good": Q_GOOD, "ok": Q_OK, "outlier": Q_OUTLIER,
                  "jump_min": Q_JUMP_MIN}
    if gw.get("calib_id") == Q_CALIB_ID:
        return dict(gw), None

    use = {}
    for k in ("good", "ok", "outlier", "jump_min"):
        try:
            g = int(gw.get(k, b[k]))
        except (TypeError, ValueError):
            return None, "网关门限数字非法"
        use[k] = max(g, int(b[k]))          # the stricter bar wins

    if not (0 <= use["outlier"] and use["outlier"] < use["jump_min"]
            <= use["ok"] <= use["good"] <= 1000):
        return None, "取严之后门限不再有序"

    return use, "标定版本不同，逐条取更严的一档"


def handle_calib(parts):
    """+CALIB,<good>,<ok>,<outlier>,<calib_id>[,<jump_min>] — the gateway's
    quality thresholds (R6/H7, extended by R7-A).

    These are the numbers the host bands the tag's quality score with.
    They are taken from the gateway so that the two cannot drift apart:
    a host that used its own copy would reject good fixes after the
    quality model changed — which is exactly what happened.

    jump_min (R7-A) is the jump protection's bar and is a separate
    number from the outlier threshold.  A gateway that does not know it
    (an older firmware) sends only four fields; the built-in value is
    then used for the jump protection and the operator is told, so the
    difference is visible instead of silent.

    calib_id is the version of the calibration set.  R7-E: a gateway
    that answers with a DIFFERENT version is not adopted as it is — the
    two sets are merged bar by bar, taking the stricter one, so that a
    gateway with a looser calibration cannot make the host accept fixes
    the host's own calibration would have rejected.  See calib_gate().
    """
    try:
        good, ok, outlier = (int(parts[1]), int(parts[2]), int(parts[3]))
        calib_id = int(parts[4])
    except (ValueError, IndexError):
        return

    jump_min = Q_JUMP_MIN
    old_gw = False
    if len(parts) >= 6:
        try:
            jump_min = int(parts[5])
        except (ValueError, IndexError):
            return
    else:
        # An old gateway: it does not know the jump protection's bar.
        # The built-in one is used, but it has to stay above the
        # gateway's outlier bar — the two are ordered bars, and a jump
        # bar below the outlier bar would mean "a fix that is not
        # worthless is not believable", which is nonsense.
        jump_min = max(jump_min, outlier + 1)
        old_gw = True

    if not (0 <= good <= 1000 and 0 <= ok <= 1000 and 0 <= outlier <= 1000
            and 0 <= jump_min <= 1000):
        return
    if not (outlier < jump_min <= ok <= good):
        # The bands must be ordered; a gateway that sends them out of
        # order is not trusted — the fallback stays in use.
        set_status(f"网关的质量门限不合理 (异常<{outlier}, 跳变<{jump_min}, "
                   f"可用≥{ok}, 好≥{good}) — 沿用上位机内置的门限", "error")
        return

    # R7-E: a calibration version the host does not know is a GATE, not
    # a suggestion — the two sets are merged bar by bar, taking the
    # stricter one.
    use, note = calib_gate({"good": good, "ok": ok, "outlier": outlier,
                            "jump_min": jump_min, "calib_id": calib_id})
    if use is None:
        set_status(f"网关的质量门限无法采用（{note}）"
                   " — 沿用上位机内置的门限", "error")
        return

    S.q_thresholds.update({"good": use["good"], "ok": use["ok"],
                           "outlier": use["outlier"],
                           "jump_min": use["jump_min"],
                           "calib_id": calib_id,
                           "from_gateway": True,
                           "calib_mismatch": calib_id != Q_CALIB_ID})
    tid = getattr(S, "_calib_timeout_id", None)
    if tid:
        try:
            root.after_cancel(tid)
        except Exception:
            pass
        S._calib_timeout_id = None
    bands = (f"好≥{use['good']}, 可用≥{use['ok']}, 异常<{use['outlier']}, "
             f"跳变<{use['jump_min']}")
    if old_gw:
        set_status(f"质量门限已从网关同步 ({bands}) — 网关固件较旧，"
                   f"跳变保护门限用上位机内置值 {use['jump_min']}", "warning")
    elif note:
        set_status(f"网关的质量门限标定版本是 {calib_id}，上位机预期 {Q_CALIB_ID}"
                   f" — {note} ({bands})", "warning")
    else:
        set_status(f"质量门限已从网关同步 ({bands})", "info")


def handle_nocoord(parts):
    """+NOCOORD,<rank>,<rank>... -- the roster members that are known to
    have no coordinate.  The network still forms, but it runs with fewer
    anchors than the roster says."""
    ranks = [p.strip() for p in parts[1:] if p.strip()]
    if not ranks:
        return
    txt = ", ".join(f"R{r}" for r in ranks)
    set_status(f"组网启动 → 以下基站没有坐标: {txt}", "warning")


def handle_coord(parts):
    """Handle a coordinate line from the gateway.

    P1-3: BOTH the read response (+COORD) and the write ACK (+COORDAck)
    carry METRES ("2.00" = 2.00 m).  The read response used to carry raw
    centimetres ("200" = 2.00 m), which forced the host to know which of
    the two lines it was looking at; now there is a single unit.
    """
    uid = parts[1].strip()
    # P0: a malformed line must not raise out of the handler -- see
    # poll_serial(): an exception there kills the serial polling loop.
    try:
        x, y, z = float(parts[2]), float(parts[3]), float(parts[4])
    except (ValueError, IndexError):
        return

    # P0-2: the gateway appends the anchor's "do I have a coordinate" flag.
    # Without it a (0,0,0) answer is ambiguous -- a real coordinate at the
    # origin, or an anchor whose coordinate store is empty (a fresh
    # anchor, or a failed write).  An anchor without a coordinate is NOT
    # in the TDOA solve set, so it must not look configured here either.
    coord_valid = True
    if len(parts) >= 6:
        try:
            coord_valid = int(parts[5].strip()) != 0
        except (ValueError, IndexError):
            coord_valid = True
    if not coord_valid:
        if uid in S.devices:
            S.devices[uid]["coord_ok"] = False
        chk0 = getattr(S, "_coord_check", None)
        if chk0 and uid in chk0["pending"]:
            # Same as "the anchor did not answer": the coordinate the
            # operator expects is not on the anchor.
            chk0["got"][uid] = None
            chk0["pending"].discard(uid)
            if not chk0["pending"]:
                root.after(0, coord_check_finish)
            else:
                _coord_check_next()
            return
        set_status(f"基站 {get_label(uid)} 没有坐标 — 坐标回读返回「未配置」", "error")
        return

    # P1-2: a read-back is in progress — record the answer and do NOT touch
    # the local model.  The whole point of the check is to COMPARE the two.
    chk = getattr(S, "_coord_check", None)
    if chk and uid in chk["pending"]:
        chk["got"][uid] = (x, y, z)
        chk["pending"].discard(uid)
        if not chk["pending"]:
            root.after(0, coord_check_finish)
        else:
            _coord_check_next()
        return

    # A batch write is in progress — collect the acknowledgements.
    bat = getattr(S, "_coord_batch", None)
    if bat and uid in bat["want"]:
        bat["ok"][uid] = (x, y, z)
        bat["want"].pop(uid, None)
        # R7-C: the anchor acknowledged a coordinate, so it HAS one now.
        # The flag used to stay as it was, which left the anchor looking
        # "no coordinate" after a successful write — and an anchor that
        # looks like that is left out of the read-back check that is
        # supposed to prove that the write landed.
        if uid in S.devices:
            S.devices[uid]["coord_ok"] = True
            S.devices[uid]["coord_known"] = True
        if not bat["want"]:
            root.after(0, coord_batch_finish)
        else:
            _coord_batch_next()
        return

    old = S.devices.get(uid, {})
    old_x, old_y, old_z = old.get("ax"), old.get("ay"), old.get("az")
    if uid in S.devices:
        S.devices[uid]["ax"] = x; S.devices[uid]["ay"] = y; S.devices[uid]["az"] = z
        S.devices[uid]["coord_ok"] = True
        S.devices[uid]["coord_known"] = True
    S.anchor_coords[uid] = (x, y, z)
    S._dirty = True
    save_anchor_config()
    # Cancel pending timeout and show success popup
    if getattr(S, "_coord_pending", None) == uid:
        S._coord_pending = None
        if hasattr(S, "_coord_timeout_id") and S._coord_timeout_id:
            root.after_cancel(S._coord_timeout_id)
            S._coord_timeout_id = None
        messagebox.showinfo("坐标写入成功",
            f"基站 {get_label(uid)} ({uid})\n"
            f"X = {x:.2f} m\nY = {y:.2f} m\nZ = {z:.2f} m\n\n"
            "网关已确认发送。\n请检查主基站串口 COORD OK 确认实际写入。",
            parent=root)
    else:
        set_status(f"基站 {uid} 坐标已更新: ({x:.2f}, {y:.2f}, {z:.2f}) m", "success")

def handle_ota_ready(parts):
    """Gateway is ready to receive OTA data."""
    if not S.ota_active:
        return
    _clear_ota_timeout()
    set_status(f"OTA 已开始 → {S.ota_uid}", "info")
    send_ota_chunk()

def handle_ota_progress(parts):
    """Gateway acknowledged a chunk (unicast SW-ARQ)."""
    _clear_ota_timeout()
    S.ota_retry_count = 0
    # Format: "+OTA_PROGRESS,<UID>,<OFFSET>"
    if not S.ota_active:
        return
    try:
        offset = int(parts[2].strip())
    except (ValueError, IndexError):
        return
    S.ota_offset = offset
    pct = min(100, int(offset / S.ota_total * 100))
    set_status(f"OTA → {S.ota_uid}  {pct}%  ({offset}/{S.ota_total})", "info")
    if hasattr(S, "_ota_progress_var"):
        S._ota_progress_var.set(pct)
        S._ota_status_var.set(f"发送中...  {offset:,} / {S.ota_total:,} 字节  ({pct}%)")
    if hasattr(S, "_ota_progress_pct_var"):
        S._ota_progress_pct_var.set(f"{pct}%")
    if S.batch_ota_active and hasattr(S, "_batch_progress_var"):
        S._batch_progress_var.set(pct)
        if hasattr(S, "_batch_progress_pct_var"):
            S._batch_progress_pct_var.set(f"{pct}%")
    if offset < S.ota_total:
        root.after(5, send_ota_chunk)
    else:
        _reset_ota_timeout(5)
        send_cmd(f"AT+OTA_END={S.ota_uid}")

def handle_ota_ack(parts):
    """Device ACK/NACK — informational only (SW-ARQ handles retry at Gateway)."""
    if not S.ota_active:
        return
    try:
        uid = parts[1].strip()
        seq = int(parts[2].strip(), 16)
        status = int(parts[3].strip())
    except (ValueError, IndexError):
        return
    if status == 0:
        return  # ACK OK — Gateway already printed +OTA_PROGRESS
    # NACK (flash error) — Gateway ARQ will retry automatically
    label = get_label(uid)
    set_status(f"OTA → {label}: 块 {seq} NACK → Gateway 重试中...", "warning")

def _batch_ota_next():
    """Start OTA for the next device in the batch queue."""
    if not S.batch_ota_active or not S.batch_ota_queue:
        return
    uid = S.batch_ota_queue.pop(0)
    label = get_label(uid)
    set_status(f"批量升级 → {label}  (剩余 {len(S.batch_ota_queue)})", "info")
    if hasattr(S, "_batch_status_var"):
        done = len(S.batch_ota_results)
        total = done + len(S.batch_ota_queue)
        S._batch_status_var.set(f"设备 {done + 1}/{total + 1}: {label}")
    # Start single-device OTA for this uid
    S.ota_active = True
    S.ota_uid = uid
    S.ota_offset = 0
    S.ota_total = len(S.ota_data)
    S.ota_retry_count = 0
    _reset_ota_timeout(10)
    send_cmd(f"AT+OTA_START={uid},{S.ota_total}")


def handle_ota_done(parts):
    """OTA completed successfully."""
    _clear_ota_timeout()
    S.ota_active = False
    label = get_label(S.ota_uid)
    set_status(f"OTA 完成 → {label}", "success")
    if S.batch_ota_active:
        S.batch_ota_results[S.ota_uid] = "OK"
        _update_batch_log(S.ota_uid, "OK")
        if S.batch_ota_queue:
            root.after(200, _batch_ota_next)
        else:
            _batch_ota_finish()
    else:
        if hasattr(S, "_ota_status_var"):
            S._ota_status_var.set("升级完成！设备将重启。")
        if hasattr(S, "_ota_btn"):
            S._ota_btn.config(text="完成", state="disabled")
        messagebox.showinfo("升级成功", f"{label}\n\n固件升级完成，设备将自动重启。")


def handle_ota_error(parts):
    """OTA failed."""
    _clear_ota_timeout()
    S.ota_active = False
    msg = parts[2].strip() if len(parts) > 2 else "未知错误"
    label = get_label(S.ota_uid)
    set_status(f"OTA 失败 → {label}: {msg}", "error")
    if S.batch_ota_active:
        S.batch_ota_results[S.ota_uid] = f"FAIL: {msg}"
        _update_batch_log(S.ota_uid, f"FAIL: {msg}")
        if S.batch_ota_queue:
            root.after(200, _batch_ota_next)
        else:
            _batch_ota_finish()
    else:
        if hasattr(S, "_ota_status_var"):
            S._ota_status_var.set(f"Error: {msg}")
        if hasattr(S, "_ota_btn"):
            S._ota_btn.config(text="开始升级", state="normal")
        messagebox.showerror("升级失败", f"{label}\n\nOTA 升级失败: {msg}")

# ── Broadcast OTA handlers ──

def handle_bcast_ready(parts):
    """Broadcast OTA: gateway collected PREP_ACKs, ready for data."""
    if not S.batch_ota_active:
        return
    _clear_ota_timeout()
    try:
        count = int(parts[1].strip())
    except ValueError:
        count = 0
    S.bcast_dev_count = count
    S.ota_offset = 0
    S.ota_retry_count = 0
    S.ota_active = True  # reuse ota_active flag for broadcast mode
    S._bcast_mode = True
    set_status(f"广播OTA → {count} 个设备就绪", "info")
    if hasattr(S, "_batch_status_var"):
        S._batch_status_var.set(f"广播模式: {count} 设备同步升级中...")
    _reset_ota_timeout(15)  # generous timeout for first chunk
    send_bcast_chunk()

def handle_bcast_done():
    """Broadcast OTA completed on all devices."""
    _clear_ota_timeout()
    S.ota_active = False
    S._bcast_mode = False
    set_status("广播OTA 完成 → 所有设备升级成功", "success")
    if S.batch_ota_active:
        # Mark all queued devices as OK
        for uid in list(S.batch_ota_queue):
            S.batch_ota_results[uid] = "OK"
            _update_batch_log(uid, "OK")
        S.batch_ota_queue.clear()
        _batch_ota_finish()

def handle_bcast_error(parts):
    """Broadcast OTA error."""
    _clear_ota_timeout()
    S.ota_active = False
    S._bcast_mode = False
    msg = parts[1].strip() if len(parts) > 1 else "未知错误"
    set_status(f"广播OTA 失败: {msg}", "error")
    if S.batch_ota_active:
        for uid in list(S.batch_ota_queue):
            S.batch_ota_results[uid] = f"FAIL: bcast {msg}"
            _update_batch_log(uid, f"FAIL: bcast {msg}")
        S.batch_ota_queue.clear()
        _batch_ota_finish()

def send_bcast_chunk():
    """Send next chunk in broadcast OTA mode — always 104 bytes (padded with 0xFF)."""
    if not S.ota_active or S.ota_offset >= S.ota_total:
        return
    end = min(S.ota_offset + S.ota_chunk, S.ota_total)
    chunk = S.ota_data[S.ota_offset:end]
    if len(chunk) < S.ota_chunk:
        chunk = chunk + b'\xFF' * (S.ota_chunk - len(chunk))
    hex_data = chunk.hex()
    send_cmd(f"AT+OTA_BCAST_DATA={hex_data}")
    _reset_ota_timeout(10)

def _clear_ota_timeout():
    """Cancel any pending OTA timeout."""
    tid = getattr(S, "_ota_timeout_id", None)
    if tid is not None:
        root.after_cancel(tid)
        S._ota_timeout_id = None


def _reset_ota_timeout(seconds=10):
    """Reset the OTA watchdog timer. If no response within `seconds`, OTA is aborted."""
    _clear_ota_timeout()
    S._ota_timeout_id = root.after(int(seconds * 1000), _ota_timeout)


def _ota_timeout():
    """OTA chunk timed out — retry up to 2 times before aborting.
    Gateway ARQ handles up to 15 retries internally (~4.5s).
    Host retry here covers the case where +OTA_PROGRESS was lost on UART."""
    retry = getattr(S, "ota_retry_count", 0) + 1
    S.ota_retry_count = retry
    label = get_label(S.ota_uid)
    if retry < 2:
        set_status(f"OTA 超时 → {label}: 重试 {retry}/2...", "warning")
        send_ota_chunk()
        return
    # 2 retries exhausted → abort
    S.ota_active = False
    S.ota_retry_count = 0
    set_status(f"OTA 超时 → {label}: 2次重试失败，升级中止", "error")
    if hasattr(S, "_ota_status_var"):
        S._ota_status_var.set("超时 — 2次重试失败。请检查网关固件。")
    if hasattr(S, "_ota_btn"):
        S._ota_btn.config(text="开始升级", state="normal")
    if S.batch_ota_active:
        S.batch_ota_results[S.ota_uid] = "FAIL: timeout x2"
        _update_batch_log(S.ota_uid, "FAIL: timeout x2")
        if S.batch_ota_queue:
            root.after(200, _batch_ota_next)
        else:
            _batch_ota_finish()
    else:
        messagebox.showerror("升级失败", f"{label}\n\nOTA 升级超时 — 2次重试均失败。\n请检查:\n"
                             "  • 网关固件是否正常运行\n"
                             "  • 设备是否在线\n"
                             "  • 串口连接是否稳定")

def _update_batch_log(uid, result):
    """Append a result line to the batch OTA log widget."""
    if not hasattr(S, "_batch_log_text"):
        return
    label = get_label(uid)
    tag = "ok" if result == "OK" else "fail"
    S._batch_log_text.config(state="normal")
    S._batch_log_text.insert(tk.END, f"  {label}  {uid}  ", "")
    S._batch_log_text.insert(tk.END, f"{result}\n", tag)
    S._batch_log_text.tag_config("ok", foreground=C["green"])
    S._batch_log_text.tag_config("fail", foreground=C["red"])
    S._batch_log_text.see(tk.END)
    S._batch_log_text.config(state="disabled")


def _batch_ota_finish():
    """Complete the batch OTA operation."""
    S.batch_ota_active = False
    ok = sum(1 for v in S.batch_ota_results.values() if v == "OK")
    fail = len(S.batch_ota_results) - ok
    set_status(f"批量升级完成 → {ok} 成功, {fail} 失败", "success" if fail == 0 else "warning")
    if hasattr(S, "_batch_status_var"):
        S._batch_status_var.set(f"完成: {ok} 成功, {fail} 失败")
    if hasattr(S, "_batch_log_text"):
        S._batch_log_text.config(state="normal")
        S._batch_log_text.insert(tk.END, f"\n  ── 批量升级完成: {ok} 成功, {fail} 失败 ──\n", "summary")
        S._batch_log_text.tag_config("summary", foreground=C["accent"])
        S._batch_log_text.see(tk.END)
        S._batch_log_text.config(state="disabled")
    if hasattr(S, "_batch_start_btn"):
        S._batch_start_btn.config(text="开始批量升级", state="normal")
    if fail == 0:
        messagebox.showinfo("批量升级完成", f"批量固件升级已完成\n\n成功: {ok} 台\n失败: {fail} 台")
    else:
        messagebox.showwarning("批量升级完成", f"批量固件升级已完成（有失败）\n\n成功: {ok} 台\n失败: {fail} 台\n\n请检查失败设备的日志。")

def send_ota_chunk():
    """Send the next chunk of OTA data — always 104 bytes (padded with 0xFF)."""
    if not S.ota_active or S.ota_offset >= S.ota_total:
        return
    end = min(S.ota_offset + S.ota_chunk, S.ota_total)
    chunk = S.ota_data[S.ota_offset:end]
    if len(chunk) < S.ota_chunk:
        chunk = chunk + b'\xFF' * (S.ota_chunk - len(chunk))
    hex_data = chunk.hex()
    send_cmd(f"AT+OTA_DATA={S.ota_uid},{S.ota_offset},{hex_data}")
    _reset_ota_timeout(20)  # 20s — gateway ARQ 20 retries + backoff

def handle_fwv(parts):
    """Store firmware version: +FWV,<type>,<uid>,<version>"""
    try:
        dtype = parts[1].strip()
        uid = parts[2].strip()
        ver = parts[3].strip()
    except (ValueError, IndexError):
        return
    if uid in S.devices:
        S.devices[uid]["fw_ver"] = ver
    # Collect for AT+FWV popup
    if getattr(S, "_fwv_pending", False):
        label = get_label(uid)
        S._fwv_versions[uid] = (label, dtype, ver)
    set_status(f"固件版本: {uid} → {ver}", "info")

def _show_fwv_popup():
    """Show firmware version popup after AT+FWV, then refresh the device list."""
    S._fwv_pending = False
    if hasattr(S, "_fwv_btn") and S._fwv_btn:
        S._fwv_btn.config(text="发送", bg=C["card"], fg=C["text"], state="normal")
        S._fwv_btn = None
    versions = dict(getattr(S, "_fwv_versions", {}))
    # Also include devices that already have fw_ver from auto-detection
    for uid, d in S.devices.items():
        if uid not in versions and d.get("fw_ver"):
            label = get_label(uid)
            dtype = d.get("type", "?")
            versions[uid] = (label, dtype, d["fw_ver"])
    if versions:
        lines = []
        for uid, (label, dtype, ver) in sorted(versions.items()):
            dtype_cn = {"GATEWAY": "网关", "ANCHOR": "基站", "TAG": "标签"}.get(dtype, dtype)
            lines.append(f"  {label}  ({dtype_cn})  →  {ver}")
        messagebox.showinfo("固件版本", "当前设备固件版本:\n\n" + "\n".join(lines))
    else:
        messagebox.showinfo("固件版本", "未收到设备版本响应")
    S._fwv_versions = {}
    S._dirty = True
    refresh_lists()

def handle_link(parts):
    """The link diagnostic of one anchor: +LINK,<uid>,<beacons per second>.

    M5.  The gateway hears EVERY beacon of every zone, so the beacon rate
    is the one link-health number that needs no extra uplink: an anchor
    whose beacons stop is an anchor the tag can no longer hear, and the tag
    cannot tell that from a geometric problem.

    An anchor that is on the grid sends 20 beacons per second (one per
    50 ms round).  A rate far below that means the anchor is only
    intermittently heard — the beacon is then often NOT the one the tag
    pairs with, which shows up as a TDOA that jumps around.

    (The old format of this line was +LINK,<uid1>,<uid2>,<quality>, a
    pairwise link score.  NOTHING ever emitted it — the gateway had no
    pairwise link measurement — so the line is used for the beacon rate
    instead, which the gateway really does measure.)
    """
    try:
        uid = parts[1].strip()
        rate = int(parts[2].strip())
    except (ValueError, IndexError):
        return
    rate = max(0, min(255, rate))
    d = S.devices.get(uid)
    if d is not None:
        d["beacon_rate"] = rate


# P1-2: the bidirectional gate (the firmware's constant, see
# shared/shared_data/downlink_protocol.h: DL_LINK_BI_RATE_MIN_PCT).  An edge
# is only good enough to carry the zone's time axis when BOTH directions
# carry at least this share of the frames.
LINK_BI_RATE_MIN_PCT = 85


def handle_linkm(parts):
    """+LINKM,<a>,<b>,<a<-b>,<b<-a>,<age_ms> — one link of the matrix.

    P0-2: <a<-b> is the percentage of a's beacons in which a HEARD b.
    The TWO directions are what tell a one-way link from a dead one: a link
    that only works in one direction is exactly the failure the whole
    stability plan is about — the anchor hears the zone, but the zone
    (and therefore the axis anchor) cannot hear the anchor.

    The gateway derives the rates from the multi-source presence bitmaps
    (P0-1), so the matrix costs no extra uplink.
    """
    try:
        a = int(parts[1].strip())
        b = int(parts[2].strip())
        r_ab = int(parts[3].strip())
        r_ba = int(parts[4].strip())
        age = int(parts[5].strip()) if len(parts) >= 6 else 0
        # P1-2: the gateway's verdict on the bidirectional gate.  An older
        # gateway does not send it — then the host applies the same
        # threshold itself.
        synced = int(parts[6].strip()) if len(parts) >= 7 else None
    except (ValueError, IndexError):
        return
    if a == b:
        return
    # Normalise the key to (low rank, high rank) and keep the rates in
    # the same order: [0] = low hears high, [1] = high hears low.
    if a < b:
        key, r_lo, r_hi = (a, b), r_ab, r_ba
    else:
        key, r_lo, r_hi = (b, a), r_ba, r_ab
    r_lo = max(0, min(100, r_lo))
    r_hi = max(0, min(100, r_hi))
    if synced is None:
        synced = 0 if (r_lo >= LINK_BI_RATE_MIN_PCT
                       and r_hi >= LINK_BI_RATE_MIN_PCT) else 1
    S.link_matrix[key] = (r_lo, r_hi, age, time.time(), synced)
    # P5-3: the matrix arrives once a second, so this is the natural
    # moment to refresh the clock-synchronisation indicator (it counts
    # the edges that pass the 85% gate).
    update_sync_labels()


# P1-1: the DTU conversions (the firmware's constants, see
# shared/shared_data/shared_defines.h): 1 cm = 2.132 DTU, 1 DTU = 15.649 ps.
DTU_PER_CM_MILLI = 2132
DTU_TO_NS = 0.015649

# R4-8/R4-2: the TWTT status byte (the firmware's DL_TS_TWTT_STAT_*).
TWTT_STAT_DELAY_RANGE = 0x01  # the delay is out of range (or never measured)
TWTT_STAT_COLDSTART   = 0x02  # fewer than three good measurements on the edge


def handle_twtt(parts):
    """+TWTT,<uid>,<peer>,<offset_dtu>,<delay_dtu>[,<n_rsp>,<n_req>,<ref>[,<stat>,<age_ms>]]

    One measured edge (P1-1), plus the R2 health fields.

    The anchor publishes the edge it measured most recently: the clock
    phase between itself and the peer (the peer's clock − its own) and the
    one-way propagation delay of that edge.

    These are the two quantities the beacon-based clock model CANNOT
    separate: the model only ever sees their DIFFERENCE (the propagation
    delay − the clock phase), because one frame cannot tell a long path
    from a late clock.  One round trip does.

    The gateway forwards one line every 200 ms (R4-2) and the anchor
    rotates through its neighbours, so the table fills up over a few
    seconds rather than being complete every round.

    R2-2: <n_rsp>/<n_req> are the answer and request counters of that edge.
    They are the only honest evidence that the link is really TWO-WAY: the
    presence bitmap says "I heard it", which is one direction and survives
    ten rounds after the anchor is gone.

    R2-1: <ref> is the verdict on the clock MODEL of that edge —
    0 = not judged yet, 1 = the model agrees with the measurement,
    2 = the model has drifted (the edge must not be used as a reference).

    R4-8: <stat> is the status byte — bit 0 the delay is outside the
    publishable range (or was never measured), bit 1 the edge is still in
    its cold start (fewer than three good measurements, so the model on
    that edge has not been judged yet).

    R4-2: <age_ms> is the age of the MEASUREMENT — how long ago it was
    taken at the anchor.  The host's own age (the arrival time of the
    serial line) says nothing about that: the anchor publishes the edge it
    measured LAST, and a peer that stopped answering keeps that edge
    published for ever.  Without the measurement age a frozen edge looks
    alive.
    """
    try:
        uid = parts[1].strip()
        peer = int(parts[2].strip())
        off = int(parts[3].strip())
        dly = int(parts[4].strip())
        n_rsp = int(parts[5].strip()) if len(parts) >= 6 else 0
        n_req = int(parts[6].strip()) if len(parts) >= 7 else 0
        ref = int(parts[7].strip()) if len(parts) >= 8 else 0
        stat = int(parts[8].strip()) if len(parts) >= 9 else 0
        age_ms = int(parts[9].strip()) if len(parts) >= 10 else 0
    except (ValueError, IndexError):
        return
    if not uid:
        return
    S.twtt_edges[(uid, peer)] = (off, dly, time.time(), n_rsp, n_req, ref,
                                  stat, age_ms)


def link_rate(a, b):
    """The rate at which `a` hears `b` (0..100), or None if unknown."""
    if a == b:
        return None
    key = (a, b) if a < b else (b, a)
    e = S.link_matrix.get(key)
    if e is None:
        return None
    return e[0] if a < b else e[1]


def _link_cell_color(rate):
    """Green = solid, yellow = lossy, red = broken, grey = unknown."""
    if rate is None:
        return C["border"], C["muted"]
    if rate >= 90:
        return "#d7f2dc", "#1f7a3d"
    if rate >= 50:
        return "#fdf0cd", "#8a6d00"
    return "#fbdcdc", "#a32626"


def show_link_matrix():
    """The link matrix panel (P0-2).

    One cell per ORDERED pair: the row is the reporter, the column the
    member, and the number is the percentage of the reporter's beacons in
    which the reporter HEARD the member.

    A row that is green while the matching column is red is a ONE-WAY
    link — the anchor hears the zone, but the zone cannot hear the
    anchor.  That asymmetry is invisible in every other view of the
    system and it is the failure mode the whole stability plan is about.
    """
    roster = sorted(set(getattr(S, "net_roster", []) or []) |
                    {a for k in S.link_matrix for a in k})
    if not roster:
        messagebox.showinfo("链路矩阵",
                            "还没有组网 — 先组网，链路矩阵才有数据。", parent=root)
        return

    dlg = tk.Toplevel(root)
    dlg.title("链路矩阵")
    dlg.configure(bg=C["bg"])
    dlg.transient(root)
    try:
        dlg.geometry("+40+40")
    except Exception:
        pass

    hdr = tk.Frame(dlg, bg=C["accent"], height=46)
    hdr.pack(fill=tk.X)
    tk.Label(hdr, text="链路矩阵", bg=C["accent"], fg="#ffffff",
             font=("Segoe UI", 13, "bold")).pack(side="left", padx=14, pady=12)
    tk.Label(hdr, text="行 = 听到方，列 = 被听到方；数字 = 对方的 beacon 中听到的比例",
             bg=C["accent"], fg="#d6e9ff",
             font=("Segoe UI", 9)).pack(side="left", padx=8)

    body = tk.Frame(dlg, bg=C["bg"])
    body.pack(fill=tk.BOTH, expand=True, padx=14, pady=12)

    axis = getattr(S, "net_root_rank", 0) or 0
    tbl = tk.Frame(body, bg=C["bg"])
    tbl.pack(anchor="nw")

    for j, b in enumerate(roster):
        lbl = f"R{b}" + (" ★" if b == axis else "")
        tk.Label(tbl, text=lbl, bg=C["bg"], fg=C["text"],
                 font=("Consolas", 9, "bold"), width=7).grid(
            row=0, column=j + 1, padx=2, pady=2)
    for i, a in enumerate(roster):
        lbl = f"R{a}" + (" ★" if a == axis else "")
        tk.Label(tbl, text=lbl, bg=C["bg"], fg=C["text"],
                 font=("Consolas", 9, "bold"), width=8).grid(
            row=i + 1, column=0, padx=2, pady=2, sticky="e")
        for j, b in enumerate(roster):
            if a == b:
                txt, bg, fg = "—", C["border"], C["muted"]
            else:
                r = link_rate(a, b)
                txt = "?" if r is None else str(r)
                bg, fg = _link_cell_color(r)
                # P1-2: an edge that fails the bidirectional gate is
                # marked, whatever its rate looks like: it must not be
                # used to carry the zone's time axis.
                e = S.link_matrix.get((a, b) if a < b else (b, a))
                if e is not None and e[4] and time.time() - e[3] <= 5.0:
                    txt = "✗" + txt
                    bg, fg = "#fbdcdc", "#a32626"
            tk.Label(tbl, text=txt, bg=bg, fg=fg, width=7,
                     font=("Consolas", 9)).grid(row=i + 1, column=j + 1,
                                               padx=2, pady=2)

    # ── the summary: which links are one-way ──
    tk.Label(body, text="单向链路（★ = 轴锚）", bg=C["bg"], fg=C["text"],
             font=("Segoe UI", 10, "bold")).pack(anchor="w", pady=(14, 4))
    notes = []
    unsynced = []
    for x in range(len(roster)):
        for y in range(x + 1, len(roster)):
            a, b = roster[x], roster[y]
            e = S.link_matrix.get((a, b))
            if e is None:
                continue
            r_ab, r_ba, age, ts, synced = e
            if time.time() - ts > 5.0:
                continue        # stale line
            if r_ab >= 90 and r_ba < 10:
                notes.append(f"R{a} 能听到 R{b}，但 R{b} 听不到 R{a} — 单向可达")
            elif r_ba >= 90 and r_ab < 10:
                notes.append(f"R{b} 能听到 R{a}，但 R{a} 听不到 R{b} — 单向可达")
            elif r_ab < 10 and r_ba < 10:
                notes.append(f"R{a} ↔ R{b} 双向不通")
            if age >= 999999:
                notes.append(f"R{a} ↔ R{b} 已 {age} ms 没有收到任何一帧")
            # P1-2: the bidirectional gate.
            if synced:
                unsynced.append(
                    f"R{a} ↔ R{b} 未同步（双向率 {r_ab}% / {r_ba}%，"
                    f"门限 {LINK_BI_RATE_MIN_PCT}%）— 不得用于时间轴合成")
    if notes:
        for n in notes:
            tk.Label(body, text="• " + n, bg=C["bg"], fg=C["red"],
                     font=("Segoe UI", 9), anchor="w").pack(fill="x")
    else:
        tk.Label(body, text="• 没有单向或不通的链路", bg=C["bg"], fg=C["green"],
                 font=("Segoe UI", 9), anchor="w").pack(fill="x")

    # P1-2: the unsynced edges — the ones the zone's time axis must not
    # be built on.
    tk.Label(body, text=f"未同步链路（双向率门限 {LINK_BI_RATE_MIN_PCT}%）",
             bg=C["bg"], fg=C["text"],
             font=("Segoe UI", 10, "bold")).pack(anchor="w", pady=(14, 4))
    if unsynced:
        for n in unsynced:
            tk.Label(body, text="• " + n, bg=C["bg"], fg=C["red"],
                     font=("Segoe UI", 9), anchor="w").pack(fill="x")
    else:
        tk.Label(body, text="• 所有链路都满足双向率门限", bg=C["bg"], fg=C["green"],
                 font=("Segoe UI", 9), anchor="w").pack(fill="x")

    lg = tk.Frame(body, bg=C["bg"])
    lg.pack(anchor="w", pady=(12, 0))
    for txt, rate in (("≥90% 稳", 95), ("50–89% 有损", 60), ("<50% 差", 10),
                      ("? 未知", None)):
        bg, fg = _link_cell_color(rate)
        tk.Label(lg, text=txt, bg=bg, fg=fg, font=("Segoe UI", 9),
                 padx=8, pady=2).pack(side="left", padx=3)

    tk.Button(body, text="关闭", bg=C["surface"], fg=C["text"],
              font=("Segoe UI", 9), bd=1, relief="solid", padx=12, pady=4,
              cursor="hand2", activebackground=C["border"],
              command=dlg.destroy).pack(anchor="e", pady=(14, 0))


def _twtt_geometry(uid, peer, dly, xyz):
    """The geometry of one TWTT edge.

    Returns (measured_m, expected_m, residual_m) — or None when the edge
    has no usable delay (R4-8: the anchor publishes the saturated value
    when the last exchange measured a delay outside the publishable range)
    or when one of the two anchors has no configured coordinate.

    The anchors do NOT know each other's coordinates, so this can only be
    computed here, on the host, which has the zone layout.
    """
    if dly is None or dly >= 0xFFFF:
        return None
    meas_rank = int((S.devices.get(uid) or {}).get("rank") or 0)
    a = xyz.get(meas_rank)
    b = xyz.get(int(peer))
    if a is None or b is None:
        return None
    dly_m = dly * 1000.0 / DTU_PER_CM_MILLI / 100.0
    exp_m = math.sqrt((a[0] - b[0]) ** 2
                      + (a[1] - b[1]) ** 2
                      + (a[2] - b[2]) ** 2)
    return dly_m, exp_m, dly_m - exp_m


def _twtt_antenna_bias(rows, xyz):
    """R4-9: the antenna-delay bias of the zone (in metres), or None.

    The one-way delay the TWTT measures is not the propagation time: it
    also contains the TX antenna delay of the sender and the RX antenna
    delay of the receiver (TX_ANT_DLY = RX_ANT_DLY = 16385 DTU, i.e.
    ~7.7 cm each and ~15.4 cm together).  Every measured distance
    therefore carries a constant offset that has nothing to do with the
    geometry.

    That offset is COMMON to all the edges of a zone, while the error
    that actually matters (an anchor not standing where it is configured)
    is PER EDGE.  So the bias is estimated as the MEDIAN of the residuals
    over all the edges — a robust estimator that ignores the few edges
    that are really wrong — and each edge's residual is reported with that
    bias removed.  What is left is the placement error of that edge, which
    is the number the operator can act on.

    The estimate is published only when at least THREE edges contribute:
    with one or two, the "median" is a single edge's error, and
    subtracting it would hide exactly what we want to see.
    """
    res = []
    for (uid, peer), rec in rows:
        stat = rec[6] if len(rec) >= 7 else 0
        if stat & TWTT_STAT_DELAY_RANGE:
            continue          # the delay of that edge is not usable
        g = _twtt_geometry(uid, peer, rec[1], xyz)
        if g is None:
            continue
        res.append(g[2])
    if len(res) < 3:
        return None
    res.sort()
    n = len(res)
    return res[n // 2] if n % 2 else 0.5 * (res[n // 2 - 1] + res[n // 2])


def show_twtt():
    """The per-edge TWTT table (P1-1).

    One row per measured edge: who measured whom, the clock phase between
    the two (the peer's clock − the measurer's) and the one-way
    propagation delay of that edge.

    This is the first view in the system that shows the two quantities
    SEPARATED.  Everywhere else (the beacon clock model, the slot
    compensation) only their difference is visible, and that difference is
    exactly what a long path looks like.
    """
    if not S.twtt_edges:
        messagebox.showinfo(
            "TWTT 链路",
            "还没有 TWTT 数据。\n\n"
            "TWTT 需要基站两两互 ping（每轮一次），"
            "所以要组网之后跑几秒才有。", parent=root)
        return

    dlg = tk.Toplevel(root)
    dlg.title("TWTT 链路")
    dlg.configure(bg=C["bg"])
    dlg.transient(root)
    try:
        dlg.geometry("+60+60")
    except Exception:
        pass

    hdr = tk.Frame(dlg, bg=C["accent"], height=46)
    hdr.pack(fill=tk.X)
    tk.Label(hdr, text="TWTT 链路", bg=C["accent"], fg="#ffffff",
             font=("Segoe UI", 13, "bold")).pack(side="left", padx=14, pady=12)
    tk.Label(hdr, text="每条边一次往返的结果：时钟相位与单程时延（信标模型只能看到两者的差）",
             bg=C["accent"], fg="#d6e9ff",
             font=("Segoe UI", 9)).pack(side="left", padx=8)

    body = tk.Frame(dlg, bg=C["bg"])
    body.pack(fill=tk.BOTH, expand=True, padx=14, pady=12)

    cols = ("测量方", "对端", "时钟相位 Ω", "单程时延 p",
            "实测距离", "期望距离", "测距残差", "请求/应答",
            "时钟模型", "测量年龄", "数据年龄")
    tbl = tk.Frame(body, bg=C["bg"])
    tbl.pack(anchor="nw")
    for j, c in enumerate(cols):
        tk.Label(tbl, text=c, bg=C["bg"], fg=C["text"],
                 font=("Segoe UI", 9, "bold"), width=13).grid(
            row=0, column=j, padx=4, pady=2)

    now = time.time()
    xyz = _anchor_xyz_map()
    rows = sorted(S.twtt_edges.items(),
                  key=lambda kv: (kv[0][0], kv[0][1]))
    # R4-9: the common antenna-delay bias of the zone — see
    # _twtt_antenna_bias().
    bias_m = _twtt_antenna_bias(rows, xyz)
    # P5-1: the accuracy requirement of the deployment profile — the
    # coordinate error must stay below 5% of the SPACING, and below 2% in
    # a one-dimensional layout (a corridor), where the spacing is the
    # whole geometry.  The layout is RECOGNISED, not assumed: a corridor
    # of eight anchors and a square of four look the same on the wire.
    # R6-H6: the layout is recognised from EVERY anchor that has a
    # coordinate, not only from the ones that happen to have a measured
    # TWTT edge.  A brand-new anchor has no edge yet, and if it is the
    # one off the corridor line, the layout would be judged "1-D" (2%
    # tolerance) on the strength of the older anchors alone — the wrong
    # tolerance for the zone.
    _pts = [xyz[r] for r in sorted(xyz.keys())]
    layout_1d = _layout_is_1d(_pts)
    err_pct = COORD_ERR_PCT_1D if layout_1d else COORD_ERR_PCT
    err_limit = None       # the limit of the current edge
    offenders = []         # the edges whose coordinate is probably wrong
    for i, ((uid, peer), rec) in enumerate(rows):
        off, dly, ts = rec[0], rec[1], rec[2]
        n_rsp = rec[3] if len(rec) >= 4 else 0
        n_req = rec[4] if len(rec) >= 5 else 0
        ref = rec[5] if len(rec) >= 6 else 0
        stat = rec[6] if len(rec) >= 7 else 0
        meas_age_ms = rec[7] if len(rec) >= 8 else 0
        age = now - ts
        # The offset is the peer's clock − the measurer's: positive means
        # the peer's counter runs AHEAD of the measurer's.
        off_ns = off * DTU_TO_NS

        # P1-3 — the per-link ranging residual.
        # p_expected comes from the CONFIGURED coordinates of the two
        # anchors; p_measured is the one-way delay the TWTT round trip
        # produced.  The difference is what is left over once the geometry
        # is taken out: the antenna delays, the clock error that survived
        # the offset resolution and the calibration error.
        #
        # R4-8: an edge whose delay came out outside the publishable range
        # has NO usable distance — the anchor publishes the saturated value
        # and the status byte says so.  It must not be turned into 30 m.
        geo_res = _twtt_geometry(uid, peer, dly, xyz)
        err_limit = None
        if geo_res is None:
            res_m = None
            if dly is not None and dly >= 0xFFFF:
                geo = ("越界", "—", "—")
            else:
                geo = ("—", "无坐标", "—")
        else:
            dly_m, exp_m, res_raw = geo_res
            # R4-9: the common antenna-delay bias is removed, so what is
            # left is the placement error of this edge.
            res_m = res_raw - bias_m if bias_m is not None else res_raw
            # P5-1: the profile's own limit for this edge.  A residual
            # beyond it is not "the radio is noisy" — it says the
            # CONFIGURED COORDINATE of this edge is wrong (the anchors
            # are not where the file says they are).
            err_limit = err_pct * exp_m
            geo = (f"{dly_m:.3f} m", f"{exp_m:.3f} m", f"{res_m:+.3f} m")
            if abs(res_m) > err_limit:
                geo = (geo[0], geo[1], f"{res_m:+.3f} m ⚠")
                offenders.append((uid, peer, res_m, exp_m, err_limit))

        # R2-2: the request/answer counters — the evidence that the link is
        # really two-way.  R2-1: the verdict on the clock model of the edge.
        if n_rsp or n_req:
            bi = f"{n_req}/{n_rsp}"
        else:
            bi = "—"
        ref_txt = {0: "未确认", 1: "正常", 2: "已漂移"}.get(ref, "未确认")
        if stat & TWTT_STAT_COLDSTART:
            # Fewer than three good measurements: the model on this edge
            # has NOT been judged, so "未确认" is the honest word — and it
            # must not be read as a verdict.
            ref_txt = "冷启动"

        # R4-2: the age of the MEASUREMENT (the anchor's own clock) next to
        # the age of the serial line.  The second says how long ago the
        # numbers arrived here; the first says how long ago they were
        # MEASURED — which is what says whether they are still true.
        if meas_age_ms:
            m_age = f"{meas_age_ms} ms"
        else:
            m_age = "—"

        vals = (uid, f"R{peer}", f"{off_ns:+.1f} ns") + geo + (bi, ref_txt,
                                                              m_age,
                                                              f"{age:.0f} s")
        for j, v in enumerate(vals):
            fg = C["text"]
            if j == 10 and age > 5.0:
                fg = C["muted"]
            elif j == 9 and meas_age_ms > 2000:
                # The measurement itself is stale: the edge was measured
                # long ago and is still being published.
                fg = C["yellow"]
            elif j == 8 and ref == 2:
                # The clock model on this edge has drifted: the edge can no
                # longer carry the zone's time axis.
                fg = C["red"]
            elif j == 8 and ref == 0:
                fg = C["muted"]
            elif j == 6 and res_m is not None:
                # P5-1: the profile's limit comes first — a residual
                # beyond 5% of the spacing (2% in a corridor) says the
                # COORDINATE is wrong, which is a different (and much
                # more actionable) fault than "the radio is noisy".
                if err_limit is not None and abs(res_m) > err_limit:
                    fg = C["red"]
                # A residual of one metre on a zone-wide layout is a real
                # problem; a few centimetres is the antenna delay.
                elif abs(res_m) > 1.0:
                    fg = C["red"]
                elif abs(res_m) > 0.3:
                    fg = C["yellow"]
            elif j in (4, 5) and res_m is None:
                fg = C["muted"]
            tk.Label(tbl, text=v, bg=C["bg"], fg=fg,
                     font=("Consolas", 9), width=13).grid(
                row=i + 1, column=j, padx=4, pady=1)

    tk.Label(body,
             text="时钟相位以发送方自己的计数器历元为基准；"
                  "某个基站重启后它的相位会跳变（见架构文档 §3.17.5）。",
             bg=C["bg"], fg=C["muted"], font=("Segoe UI", 9),
             anchor="w").pack(fill="x", pady=(6, 0))
    tk.Label(body,
             text="测距残差 = 实测距离 − 期望距离（期望距离由两个基站的配置坐标算出）。"
                  "残差里含收发天线延时这一段固定偏置（收发各约 7.7 cm），"
                  "这一段是全网共有的，已经用各边残差的中位数估出来并扣除；"
                  "剩下的就是这条边自己的摆放误差。",
             bg=C["bg"], fg=C["muted"], font=("Segoe UI", 9),
             anchor="w").pack(fill="x", pady=(2, 0))
    if bias_m is not None:
        tk.Label(body,
                 text=f"天线延时偏置估计 = {bias_m:+.3f} m（各边残差的中位数，"
                      f"共 {len(rows)} 条边）——残差列已扣除该偏置。",
                 bg=C["bg"], fg=C["muted"], font=("Segoe UI", 9),
                 anchor="w").pack(fill="x", pady=(2, 0))
    else:
        tk.Label(body,
                 text="天线延时偏置估计：可用的边不足 3 条，暂不扣除偏置"
                      "（少于 3 条时「中位数」就是某一条边的误差，扣掉它反而会掩盖问题）。",
                 bg=C["bg"], fg=C["muted"], font=("Segoe UI", 9),
                 anchor="w").pack(fill="x", pady=(2, 0))
    # P5-1: the accuracy requirement of the deployment profile, and the
    # edges that do not meet it.
    tk.Label(body,
             text=f"坐标误差门限 = 间距的 {err_pct * 100:.0f}%"
                  f"（{'一维布局（走廊），按技术档案用 2%' if layout_1d else '二维布局，按技术档案用 5%'}）。"
                  "残差超过这条线的边，说明这两个基站的配置坐标和它们实际站的位置对不上——"
                  "先量一下这两个基站的位置，再改坐标。",
             bg=C["bg"], fg=C["muted"], font=("Segoe UI", 9),
             anchor="w").pack(fill="x", pady=(2, 0))
    if offenders:
        _lines = []
        for (uid, peer, res_m, exp_m, lim) in offenders:
            _lines.append(f"  {get_label(uid)} ↔ R{peer}：残差 {res_m:+.3f} m，"
                          f"间距 {exp_m:.2f} m，门限 {lim:.3f} m")
        tk.Label(body,
                 text="以下边的坐标误差超过门限（" + str(len(offenders)) + " 条）：\n" +
                      "\n".join(_lines),
                 bg=C["bg"], fg=C["red"], font=("Segoe UI", 9),
                 anchor="w").pack(fill="x", pady=(2, 0))
    tk.Label(body,
             text="请求/应答 = 这条边上发过的 ping 与收到的应答（基站侧累计）。"
                  "应答 ≥ 3 且应答率 ≥ 80% 才算真正双向可达——"
                  "在场位图只说明「我听到了它」，那是单向的。\n"
                  "时钟模型 = 该边的时钟模型与实测是否一致："
                  "「已漂移」表示这条边不能再当参考边用，"
                  "「冷启动」表示这条边还没攒够 3 次好测量、尚未判决。\n"
                  "测量年龄 = 基站侧这次测量距今多久（锚点自己的时钟）；"
                  "数据年龄 = 这一行数据从串口进来多久。"
                  "两者不是一回事：锚点轮流测各邻居，"
                  "发出来的那条边未必是刚测的，对端不回也照样一直发着。",
             bg=C["bg"], fg=C["muted"], font=("Segoe UI", 9),
             anchor="w").pack(fill="x", pady=(2, 0))

    tk.Button(body, text="关闭", bg=C["surface"], fg=C["text"],
              font=("Segoe UI", 9), bd=1, relief="solid", padx=12, pady=4,
              cursor="hand2", activebackground=C["border"],
              command=dlg.destroy).pack(anchor="e", pady=(14, 0))


def handle_zone(parts):
    """The zone and the slot of one anchor: +ZONE,<uid>,<zone>,<slot>.

    M5.  Both fields come from the anchor's own beacon, so the gateway
    learns the zone layout just by listening.  The host needs them to draw
    the zones, to colour the anchors by zone and to tell the operator which
    anchor holds which slot.

    zone 255 (DL_ZONE_ID_NONE) = the anchor is in no zone.
    slot  255 = the anchor has no slot yet (it has not closed its DS-TWR
    round trip with the zone reference).
    """
    try:
        uid = parts[1].strip()
        zone = int(parts[2].strip())
        slot = int(parts[3].strip()) if len(parts) > 3 else 255
    except (ValueError, IndexError):
        return
    d = S.devices.get(uid)
    if d is None:
        return
    changed = (d.get("zone") != zone) or (d.get("slot") != slot)
    d["zone"] = zone
    d["slot"] = slot
    if changed:
        S._dirty = True
        refresh_lists()

def on_disconnected():
    for d in S.devices.values():
        d["online"] = False
    set_status("已断开连接", "warning")
    S._dirty = True; refresh_lists()
    if hasattr(S, "_conn_btn") and S._conn_btn:
        S._conn_btn.config(text="●  连接", style="Accent.TButton")

# ── Device liveness ──
# P2-1: the OFFLINE decision belongs to the gateway only.  The gateway sees
# every UWB frame, so it can tell "device is silent" from "device is gone"
# much better than the host, which only sees the UART stream.  The host used
# to run its own 30 s timer for anchors while the gateway already declared a
# device offline after 15 s — two different standards, and the host was the
# one that wrongly kept showing stale devices as online (and the other way
# round).  The gateway now sends +OFFLINE and that is the single authority.
TAG_TIMEOUT_S   = 0     # 0 = disabled, the gateway decides
ANCHOR_TIMEOUT_S = 0    # 0 = disabled, the gateway decides

def check_device_timeout():
    """Kept for the periodic tick — the offline decision is the gateway's
    (P2-1): it reports +OFFLINE after 15 s of silence.  The host only keeps
    the timestamps fresh for the debug output."""
    now = time.time()
    for uid, d in S.devices.items():
        if not d.get("online"):
            continue
        dtype = d.get("type", "")
        if dtype == "GATEWAY":
            continue
        last = S.last_update.get(uid, 0)
        timeout = TAG_TIMEOUT_S if dtype == "TAG" else ANCHOR_TIMEOUT_S
        if timeout > 0 and now - last > timeout:
            d["online"] = False
            S.timed_out.add(uid)
            print(f"[liveness] {uid} ({dtype}) offline: {now - last:.1f}s (timeout={timeout}s)")
            S._dirty = True
            refresh_lists()

def refresh_device_list():
    """Send AT+LIST and mark non-responding devices offline after a grace period."""
    if not (S.ser and S.ser.is_open):
        return
    if S.refresh_pending:
        return  # already refreshing
    S.refresh_seen.clear()
    S.refresh_pending = True
    send_cmd("AT+LIST")
    # P2-3: the gateway needs 2 sightings before it reports a device online
    # (phantom filter), and the anchors beacon every 2 s while networked.
    # A 2.5 s window was shorter than the debounce needed, so a device could
    # never confirm within one refresh cycle and flickered in and out of the
    # list.  3 s gives the debounce room to complete.
    root.after(3000, _finish_refresh)

def _finish_refresh():
    """Commit refresh: bring back any device the gateway can still see."""
    S.refresh_pending = False
    changed = False
    gateway_online = False
    for uid, d in S.devices.items():
        if d.get("type", "") == "GATEWAY":
            gateway_online = d.get("online", False)
            continue
        if uid in S.refresh_seen:
            if not d.get("online", False):
                d["online"] = True
                S.last_update[uid] = time.time()
                S.timed_out.discard(uid)
                changed = True
    S.refresh_seen.clear()

    # Always refresh UI after AT+LIST — gateway authoritative
    S._dirty = True
    refresh_lists()

    # Restore LIST button
    if hasattr(S, "_list_btn") and S._list_btn:
        S._list_btn.config(text="发送", bg=C["card"], fg=C["text"], state="normal")
        S._list_btn = None

    if changed:
        set_status("设备列表已刷新", "success")

    # Show popup for user-requested AT+LIST
    if getattr(S, "_list_popup_pending", False):
        online = sum(1 for d in S.devices.values() if d.get("online"))
        total = len(S.devices)
        # If nothing came back, auto-retry once after 3 s
        if online == 0 and total == 0:
            set_status("未检测到设备 — 3 秒后重试...", "warning")
            S._list_popup_pending = True
            S._list_retry_count = getattr(S, "_list_retry_count", 0) + 1
            if S._list_retry_count <= 2:
                root.after(3000, refresh_device_list)
                return
            # Retries exhausted — explain what to check instead of a bare count.
            messagebox.showwarning(
                "AT+LIST 结果",
                "未检测到任何设备。\n\n"
                "基站通过 FUNC_ANCHOR_DISCOVERY(0xEC) 主动播报自身，\n"
                "网关收到后才会登记为在线。\n\n"
                "请检查：\n"
                "  1) 基站固件是否已升级（支持 0xEC 发现帧）\n"
                "  2) 基站与网关是否同信道 / 同一 PAN\n"
                "  3) 组网时可先用「开始组网 → 手动 Rank」直接下发 Root 地址")
            S._list_popup_pending = False
            S._list_retry_count = 0
            return
        S._list_retry_count = 0
        S._list_popup_pending = False
        anchor_count = sum(1 for d in S.devices.values()
                          if d.get("type") == "ANCHOR" and d.get("online"))
        tag_count = sum(1 for d in S.devices.values()
                       if d.get("type") == "TAG" and d.get("online"))
        msg = f"在线: {online} / {total} 设备\n\n"
        msg += f"  网关: {'在线' if gateway_online else '离线'}\n"
        msg += f"  基站: {anchor_count}\n"
        msg += f"  标签: {tag_count}"
        messagebox.showinfo("AT+LIST 结果", msg)

# ══════════════════════════════════════════════
#  Config
# ══════════════════════════════════════════════
CONFIG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "anchor_cfg.json")

def load_anchor_config():
    try:
        if os.path.exists(CONFIG_FILE):
            with open(CONFIG_FILE, "r") as f:
                data = json.load(f)
                S.anchor_coords = data.get("coords", {})
                S.anchor_label = data.get("labels", {})
                S.anchor_counter = data.get("counter", 0)
                S.tag_label = data.get("tag_labels", {})
                S.tag_counter = data.get("tag_counter", 0)
                # Do NOT restore stale saved devices from disk.
                # Devices are re-discovered live via +ONLINE / +POS messages.
                S._saved_devices = {}
    except Exception:
        pass

def save_anchor_config():
    try:
        with open(CONFIG_FILE, "w") as f:
            json.dump({
                "coords": S.anchor_coords,
                "labels": S.anchor_label,
                "counter": S.anchor_counter,
                "tag_labels": S.tag_label,
                "tag_counter": S.tag_counter,
                "devices": getattr(S, "_saved_devices", {}),
            }, f, indent=2)
    except Exception:
        pass

# ══════════════════════════════════════════════
#  M5 — 区域管理（zone management）
# ══════════════════════════════════════════════
#
# 一个"区" = 一组基站 + 一个**区参考锚点** + 一张自己的时隙表 + 一条
# 自己的时间轴。标签按区分桶解算，所以上位机必须能划出不止一个区。
#
# 网关一次只能广播一个区的 NETWORK_START（突发是一个状态机），所以
# 多个区只能**一个一个下发**：AT+ZONE=<z> 然后 AT+NETSTART=…，等这一
# 个区的 2 秒突发窗口过去再发下一个。基站侧按 zone_id 过滤广播，所以
# 后面的区不会把前面的区重置掉。

MAX_ZONES = 4          # 与固件的 DL_MAX_ZONES 一致


def zone_anchor_list():
    """[(rank, label)] — the anchors the host knows, by rank."""
    out = []
    for uid, d in S.devices.items():
        if d.get("type") != "ANCHOR":
            continue
        try:
            r = int(d.get("rank") or 0)
        except (TypeError, ValueError):
            continue
        if r > 0:
            out.append((r, get_label(uid), uid))
    out.sort()
    return out


def zone_get(zid):
    """The zone record, created on demand."""
    z = S.zones.get(zid)
    if z is None:
        z = {"ref": 0, "members": [], "sent": False, "ack": -1, "note": ""}
        S.zones[zid] = z
    return z


def zone_ranks(zid):
    """The ranks of a zone: the reference plus the members."""
    z = S.zones.get(zid)
    if not z:
        return []
    out = []
    if z.get("ref"):
        out.append(int(z["ref"]))
    for r in z.get("members", []):
        if r not in out:
            out.append(int(r))
    return out


def zone_coord(rank):
    """(x, y) of an anchor rank, or None when it has no coordinate."""
    for uid, d in S.devices.items():
        if d.get("type") != "ANCHOR":
            continue
        try:
            if int(d.get("rank") or 0) != int(rank):
                continue
        except (TypeError, ValueError):
            continue
        if d.get("ax") is None or d.get("ay") is None:
            return None
        try:
            return (float(d["ax"]), float(d["ay"]))
        except (TypeError, ValueError):
            return None
    return None


def zone_check_detail(zid):
    """The geometric sanity of a zone, split into BLOCKING and WARNING.

    Two things make a zone unusable, and BOTH are visible from the
    coordinates the operator entered — no hardware needed:

    * fewer than three anchors: two TDOAs for two unknowns is exactly
      determined, there is nothing left to check the solution against.
      Such a zone can carry the time sync but it can NEVER produce a
      position, so forming it is pointless — this one is BLOCKING.
    * a missing coordinate: the anchor would enter the solve at the
      origin and drag the whole solution towards (0,0).  BLOCKING as
      well — the operator has to set the coordinates first.
    * a collinear layout: the TDOA hyperbolas of anchors on one line do
      not intersect in a unique point, so the solve is degenerate however
      good the measurements are.  This one is only a WARNING: the mesh
      still comes up, the tags just get a poor fix, and the operator may
      have a reason for it.

    The collinearity test is the area of the triangle spanned by the
    anchors against the square of their spread: below 1 % the layout is
    a line for every practical purpose.

    Returns (blocking, warnings) — two lists of readable text.
    """
    ranks = zone_ranks(zid)
    pts = [zone_coord(r) for r in ranks]
    pts = [p for p in pts if p is not None]
    blocking = []
    warnings = []
    if len(ranks) < 3:
        blocking.append(f"只有 {len(ranks)} 个基站（TDOA 定位至少要 3 个）")
    missing = [r for r in ranks if zone_coord(r) is None]
    if missing:
        blocking.append("未设坐标: " + ",".join(f"R{r}" for r in missing))
    if len(pts) >= 3:
        # The convex hull (monotone chain).  Collinear points are dropped
        # from the hull, so a hull of fewer than three points means the
        # anchors lie on a line — the most common degenerate layout, and
        # exactly the one a naive "area of the hull" test would miss.
        hull = convex_hull(pts)
        if len(hull) < 3:
            warnings.append("基站共线（TDOA 几何退化）")
        else:
            a = 0.0
            for i in range(len(hull)):
                x1, y1 = hull[i]
                x2, y2 = hull[(i + 1) % len(hull)]
                a += x1 * y2 - x2 * y1
            area = abs(a) / 2.0
            xs = [p[0] for p in hull]
            ys = [p[1] for p in hull]
            span = max(max(xs) - min(xs), max(ys) - min(ys))
            if span > 0 and area / (span * span) < 0.01:
                warnings.append("基站共线（TDOA 几何退化）")
    return blocking, warnings


def zone_check(zid):
    """Every problem of a zone, blocking ones first."""
    blocking, warnings = zone_check_detail(zid)
    return blocking + warnings


def zone_status(zid):
    """One line of status for a zone — the text of the zone table."""
    z = S.zones.get(zid)
    if not z:
        return "（空）"
    parts = []
    parts.append(f"参考 R{z.get('ref') or '-'}")
    parts.append(f"成员 {len(z.get('members', []))}")
    if z.get("sent"):
        if z.get("ack", -1) >= 0:
            parts.append(f"已下发 {z['ack']} 应答")
        else:
            parts.append("已下发")
    probs = zone_check(zid)
    if probs:
        parts.append("⚠ " + "；".join(probs))
    return "  ".join(parts)


def zone_send_one(zid):
    """Send ONE zone: AT+ZONE=<z> then AT+NETSTART=<ref>,<members…>.

    The reference has to be inside the roster — the gateway refuses the
    network otherwise (+NETSTART_ERR,ROOTNOTINROSTER), because a zone
    without a reference has no time axis at all.
    """
    z = zone_get(zid)
    ranks = zone_ranks(zid)
    if not z.get("ref"):
        set_status(f"区 {zid} 没有参考锚点 — 先选一个", "error")
        return False
    if z["ref"] not in ranks:
        ranks = [z["ref"]] + [r for r in ranks if r != z["ref"]]
    # P2-1: the check that used to run here only looked at the GEOMETRY
    # and printed a warning; a zone with two anchors, or with anchors
    # without coordinates, was formed anyway — and then it could never
    # produce a position, which looks like a broken tag rather than a
    # broken roster.  The blocking problems (fewer than three anchors,
    # missing coordinates) now stop the dispatch, the degenerate geometry
    # stays a warning.
    blocking, warnings = zone_check_detail(zid)
    if blocking:
        set_status(f"区 {zid} 不能组网：{'；'.join(blocking)}", "error")
        return False
    if warnings:
        set_status(f"区 {zid} 几何有问题：{'；'.join(warnings)}", "warning")
    send_cmd(f"AT+ZONE={zid}")
    send_cmd("AT+NETSTART=" + str(ranks[0]) + "," + ",".join(str(r) for r in ranks[1:]))
    z["sent"] = True
    z["ack"] = -1
    z["note"] = "下发中"
    S.zone_sending = zid
    S.net_zone = zid
    S.net_roster = list(ranks)
    S.net_root_rank = int(ranks[0])
    S.net_missing_ranks = set()
    S.net_ack_missing_ranks = set()
    S.net_phase = NET_PHASE_STARTING
    set_net_phase(NET_PHASE_STARTING)
    S.zone_dispatch_deadline = time.time() + 4.0
    set_status(f"区 {zid} 组网中 — 参考 R{z['ref']}，成员 {len(ranks)} 个…", "info")
    refresh_zone_panel()
    # The safety net: if the gateway never answers, the queue still moves.
    root.after(500, zone_dispatch_tick)
    return True


def zone_send_all():
    """Send every zone, one after the other.

    The gateway's NETWORK_START is a burst state machine — one zone at a
    time.  The zones are queued and the next one goes out when the
    previous burst is over (the gateway answers +NETSTART_OK about two
    seconds later).
    """
    zids = sorted(S.zones.keys())
    good = []
    for zid in zids:
        # P2-1: the same rule as zone_send_one() -- a zone that cannot
        # produce a position is not dispatched at all.
        blocking, _ = zone_check_detail(zid)
        if zone_get(zid).get("ref") and not blocking:
            good.append(zid)
        else:
            zone_get(zid)["note"] = "跳过（缺参考、基站太少或没设坐标）"
    if not good:
        set_status("没有可下发的区 — 每个区至少要有 3 个基站、1 个参考，且都已设坐标", "error")
        return
    S.zone_queue = list(good)
    zone_send_next()


def zone_send_next():
    """The next zone of the queue (called when the previous one is done)."""
    if not S.zone_queue:
        S.zone_sending = None
        set_status("全部区下发完成", "success")
        refresh_zone_panel()
        return
    zid = S.zone_queue.pop(0)
    zone_send_one(zid)


def zone_dispatch_tick():
    """The safety net of the zone queue.

    The gateway answers +NETSTART_OK when the burst is over, and that
    answer moves the queue on.  But if the gateway never answers (the
    cable fell out), the queue would stall forever — so this tick gives
    every zone a deadline.
    """
    if S.zone_sending is None and not S.zone_queue:
        return
    if time.time() < S.zone_dispatch_deadline:
        root.after(500, zone_dispatch_tick)
        return
    z = S.zones.get(S.zone_sending)
    if z is not None and z.get("ack", -1) < 0:
        z["note"] = "网关没有应答"
        z["ack"] = -1
    zone_send_next()


def zone_on_netstart_ok(ack_count, root_rank, miss):
    """The gateway answered a zone's NETWORK_START.

    The zone the answer belongs to is the one on the air — the host knows
    which one it sent last, because it sends them one at a time.
    """
    zid = getattr(S, "zone_sending", None)
    if zid is None:
        return
    z = zone_get(zid)
    z["ack"] = int(ack_count)
    z["note"] = f"应答 {ack_count}" + (f"，缺 {len(miss)}" if miss else "")
    refresh_zone_panel()
    # The burst of this zone is over — the next one may go out.
    S.zone_sending = None
    if S.zone_queue:
        root.after(300, zone_send_next)


# ── The zone panel (M5) ───────────────────────────────────────────────────
#
# The panel has two halves:
#   * the EDITOR — the zone being edited (its id, its reference anchor and
#     its members).  The editor is built ONCE and keeps the operator's
#     typing; only the LIST below it is rebuilt when something changes.
#   * the LIST — one row per zone with its status and its own buttons.

def zone_fill_members():
    """(Re)fill the member listbox from the stored zone.

    The selection is stored live in S.zones (see zone_sync_members), so
    rebuilding the listbox never loses the operator's picks.
    """
    box = getattr(S, "_zone_members_box", None)
    if box is None:
        return
    zid = getattr(S, "_zone_edit_id", 0)
    members = set(S.zones.get(zid, {}).get("members", []))
    box.delete(0, "end")
    for r, label, _uid in zone_anchor_list():
        box.insert("end", f"R{r:<3d} {label}")
        if r in members:
            box.selection_set("end")


def zone_sync_members():
    """The operator changed the member selection — store it right away."""
    box = getattr(S, "_zone_members_box", None)
    if box is None:
        return
    zid = getattr(S, "_zone_edit_id", 0)
    z = S.zones.get(zid)
    if z is None:
        return
    anchors = zone_anchor_list()
    sel = []
    for i in range(box.size()):
        if box.selection_includes(i):
            sel.append(anchors[i][0])
    ref = z.get("ref") or 0
    z["members"] = [m for m in sel if m != ref]


def zone_load_editor():
    """Load the zone that is being edited into the editor widgets."""
    try:
        zid = int(S._zone_id_var.get())
    except Exception:
        zid = 0
    zid = max(0, min(MAX_ZONES - 1, zid))
    S._zone_id_var.set(str(zid))
    S._zone_edit_id = zid
    z = S.zones.get(zid)
    ref = str(z.get("ref") or "") if z else ""
    S._zone_ref_var.set(ref)
    zone_fill_members()
    refresh_zone_panel()


def zone_save_editor():
    """Write the editor back into the zone table."""
    try:
        zid = int(S._zone_id_var.get())
    except Exception:
        zid = 0
    zid = max(0, min(MAX_ZONES - 1, zid))
    ref = 0
    rv = S._zone_ref_var.get().strip()
    if rv:
        try:
            ref = int(rv.split()[0].lstrip("R"))
        except (ValueError, IndexError):
            ref = 0
    members = []
    box = getattr(S, "_zone_members_box", None)
    if box:
        anchors = zone_anchor_list()
        for i in range(box.size()):
            if box.selection_includes(i):
                members.append(anchors[i][0])
    z = zone_get(zid)
    z["ref"] = ref
    z["members"] = [m for m in members if m != ref]
    set_status(f"区 {zid} 已保存 — 参考 R{ref or '-'}，成员 {len(z['members'])} 个", "info")
    refresh_zone_panel()


def zone_select(zid):
    """The operator clicked a zone in the list — edit it."""
    S._zone_id_var.set(str(zid))
    zone_load_editor()


def zone_delete_selected():
    try:
        zid = int(S._zone_id_var.get())
    except Exception:
        zid = 0
    if zid not in S.zones:
        return
    if not messagebox.askyesno("删除区",
            f"删除区 {zid}？\n\n"
            "（已经下发的基站不会因此停下 —— 要停网请用「开始组网」里的停止流程。）",
            parent=root):
        return
    S.zones.pop(zid, None)
    set_status(f"区 {zid} 已删除", "info")
    refresh_zone_panel()


def zone_send_selected():
    try:
        zid = int(S._zone_id_var.get())
    except Exception:
        zid = 0
    zone_save_editor()
    zone_send_one(zid)


def refresh_zone_panel():
    """Rebuild the zone list (and refresh the editor's anchor list).

    The EDITOR is not rebuilt — the operator may be typing in it.  Only
    its combobox values are refreshed, because the set of known anchors
    grows while the network forms.
    """
    # The reference anchor combobox: the anchors the host knows.
    box = getattr(S, "_zone_ref_box", None)
    if box is not None:
        vals = [""]
        for r, label, _uid in zone_anchor_list():
            vals.append(f"R{r}  {label}")
        try:
            box["values"] = vals
        except Exception:
            pass

    lf = getattr(S, "_zone_list_frame", None)
    if lf is None:
        return
    # The set of known anchors grows while the network forms — refresh the
    # member list so the operator sees the new ones.
    zone_fill_members()
    for w in lf.winfo_children():
        w.destroy()

    if not S.zones:
        tk.Label(lf, text="还没有区 — 在上面填区号、选参考锚点、勾成员，"
                          "然后点「新建/更新」",
                 bg=C["bg"], fg=C["muted"], font=("Segoe UI", 8),
                 justify="left", anchor="w").pack(fill="x")
        return

    for zid in sorted(S.zones.keys()):
        row = tk.Frame(lf, bg=C["card"], highlightthickness=1,
                       highlightbackground=C["border"])
        row.pack(fill="x", pady=2)
        head = tk.Frame(row, bg=C["card"])
        head.pack(fill="x", padx=6, pady=(4, 0))
        tk.Label(head, text=f"区 {zid}", bg=C["card"], fg=C["accent"],
                 font=("Segoe UI", 10, "bold")).pack(side="left")
        tk.Label(head, text=zone_status(zid), bg=C["card"], fg=C["muted"],
                 font=("Segoe UI", 8)).pack(side="left", padx=6)
        act = tk.Frame(row, bg=C["card"])
        act.pack(fill="x", padx=6, pady=(2, 4))
        tk.Button(act, text="编辑", bg=C["surface"], fg=C["text"],
                  font=("Segoe UI", 8), bd=1, relief="solid", padx=8, pady=1,
                  cursor="hand2", activebackground=C["border"],
                  command=lambda z=zid: zone_select(z)).pack(side="left")
        tk.Button(act, text="下发", bg=C["surface"], fg=C["text"],
                  font=("Segoe UI", 8), bd=1, relief="solid", padx=8, pady=1,
                  cursor="hand2", activebackground=C["border"],
                  command=lambda z=zid: (zone_select(z),
                                         zone_send_selected())).pack(side="left", padx=4)


def build_zones():
    """Build the zone panel (M5).  Called when the 区域 tab is shown."""
    for w in S._zone_frame.winfo_children():
        w.destroy()

    tk.Label(S._zone_frame, text="区域管理", bg=C["bg"], fg=C["text"],
             font=("Segoe UI", 14, "bold")).pack(anchor="w", pady=(0, 2))
    tk.Label(S._zone_frame,
             text="一个区 = 一组基站 + 一个参考锚点 + 一张自己的时隙表。\n"
                  "标签按区分别解算 —— 跨区的 TDOA 不会混算。",
             bg=C["bg"], fg=C["muted"], font=("Segoe UI", 8),
             justify="left", anchor="w").pack(fill="x", pady=(0, 8))

    # --- the editor ---
    row1 = tk.Frame(S._zone_frame, bg=C["bg"])
    row1.pack(fill="x")
    tk.Label(row1, text="区号", bg=C["bg"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(side="left")
    S._zone_id_var = tk.StringVar(value="0")
    ent = tk.Entry(row1, textvariable=S._zone_id_var, width=4,
                   bg=C["surface"], fg=C["text"], insertbackground=C["text"],
                   relief="solid", bd=1, font=("Consolas", 10), justify="right")
    ent.pack(side="left", padx=(4, 10))
    ent.bind("<Return>", lambda e: zone_load_editor())
    tk.Label(row1, text="参考锚点", bg=C["bg"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(side="left")
    S._zone_ref_var = tk.StringVar(value="")
    S._zone_ref_box = ttk.Combobox(row1, textvariable=S._zone_ref_var,
                                   state="readonly", width=16, font=("Segoe UI", 9))
    S._zone_ref_box.pack(side="left", padx=4)
    S._zone_ref_box.bind("<<ComboboxSelected>>", lambda e: zone_save_editor())
    tk.Button(row1, text="新建/更新", bg=C["surface"], fg=C["text"],
              font=("Segoe UI", 9), bd=1, relief="solid", padx=10, pady=2,
              cursor="hand2", activebackground=C["border"],
              command=zone_save_editor).pack(side="right")

    tk.Label(S._zone_frame, text="成员（Ctrl 多选）", bg=C["bg"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(anchor="w", pady=(8, 2))
    lb = tk.Listbox(S._zone_frame, selectmode="multiple", height=7,
                    exportselection=False, bg=C["surface"], fg=C["text"],
                    font=("Consolas", 9), relief="solid", bd=1,
                    highlightthickness=0, activestyle="none")
    lb.pack(fill="both", expand=True)
    S._zone_members_box = lb
    lb.bind("<<ListboxSelect>>", lambda e: zone_sync_members())

    b = tk.Frame(S._zone_frame, bg=C["bg"])
    b.pack(fill="x", pady=6)
    tk.Button(b, text="下发此区", bg=C["accent"], fg="#ffffff",
              font=("Segoe UI", 9, "bold"), bd=0, relief="flat", padx=10, pady=4,
              cursor="hand2", activebackground="#6cb2ff",
              command=zone_send_selected).pack(side="left")
    tk.Button(b, text="下发全部区", bg=C["surface"], fg=C["text"],
              font=("Segoe UI", 9), bd=1, relief="solid", padx=10, pady=4,
              cursor="hand2", activebackground=C["border"],
              command=zone_send_all).pack(side="left", padx=4)
    tk.Button(b, text="删除此区", bg=C["surface"], fg=C["red"],
              font=("Segoe UI", 9), bd=1, relief="solid", padx=10, pady=4,
              cursor="hand2", activebackground=C["border"],
              command=zone_delete_selected).pack(side="left")
    # P0-2: the link matrix.  It is the only view that shows a ONE-WAY
    # link, which no other indicator in the system can show.
    tk.Button(b, text="链路矩阵", bg=C["surface"], fg=C["text"],
              font=("Segoe UI", 9), bd=1, relief="solid", padx=10, pady=4,
              cursor="hand2", activebackground=C["border"],
              command=show_link_matrix).pack(side="left", padx=4)
    # P1-1: the TWTT table.  The link matrix shows HOW WELL two anchors
    # hear each other; this shows the CLOCK PHASE and the DISTANCE of the
    # same edge — the two quantities the matrix cannot tell apart.
    tk.Button(b, text="TWTT 链路", bg=C["surface"], fg=C["text"],
              font=("Segoe UI", 9), bd=1, relief="solid", padx=10, pady=4,
              cursor="hand2", activebackground=C["border"],
              command=show_twtt).pack(side="left", padx=4)

    # --- the list ---
    tk.Label(S._zone_frame, text="已定义的区", bg=C["bg"], fg=C["muted"],
             font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(4, 2))
    S._zone_list_frame = tk.Frame(S._zone_frame, bg=C["bg"])
    S._zone_list_frame.pack(fill="x")

    zone_load_editor()


# ══════════════════════════════════════════════
#  Root Window
# ══════════════════════════════════════════════
def build_ui():
    global root
    root = tk.Tk()
    root.title("UWB 网关 — 定位系统")
    root.configure(bg=C["bg"])
    root.minsize(1100, 650)

    # Start maximized
    try:
        sw = root.winfo_screenwidth()
        sh = root.winfo_screenheight()
        root.geometry(f"{int(sw*0.82)}x{int(sh*0.82)}+{int(sw*0.09)}+{int(sh*0.06)}")
    except Exception:
        root.geometry("1400x900")

    # Style
    style = ttk.Style(root)
    style.theme_use("clam")

    # Base
    style.configure(".", background=C["bg"], foreground=C["text"], font=("Segoe UI", 9))
    style.configure("TFrame", background=C["bg"])
    style.configure("TLabel", background=C["bg"], foreground=C["text"])
    style.configure("TLabelframe", background=C["bg"])
    style.configure("TLabelframe.Label", background=C["bg"], foreground=C["muted"])

    # Buttons
    style.configure("TButton",
        background=C["surface"], foreground=C["text"],
        borderwidth=1, padding=(10, 4), relief="flat",
        font=("Segoe UI", 9))
    style.map("TButton",
        background=[("active", C["border"]), ("pressed", C["accent"])],
        foreground=[("active", C["text"])])

    # Accent button
    style.configure("Accent.TButton",
        background=C["accent"], foreground="#ffffff",
        borderwidth=0, padding=(12, 5), font=("Segoe UI", 9, "bold"))
    style.map("Accent.TButton",
        background=[("active", "#6cb2ff")])

    # Danger button
    style.configure("Danger.TButton",
        background=C["red"], foreground="#ffffff",
        borderwidth=0, padding=(10, 4), font=("Segoe UI", 9))
    style.map("Danger.TButton",
        background=[("active", "#ff6b6b")])

    # Small button
    style.configure("Small.TButton", padding=(6, 2), font=("Segoe UI", 8))

    # Combobox
    style.configure("TCombobox",
        fieldbackground=C["surface"], foreground=C["text"],
        arrowcolor=C["text"], background=C["surface"],
        selectbackground=C["accent"], selectforeground="#ffffff")
    style.map("TCombobox",
        fieldbackground=[("readonly", C["surface"])],
        background=[("active", C["accent"])])

    # Entry
    style.configure("TEntry",
        fieldbackground=C["surface"], foreground=C["text"],
        insertcolor=C["text"], relief="flat", borderwidth=1,
        padding=4)

    # Scrollbar
    style.configure("Vertical.TScrollbar",
        background=C["surface"], troughcolor=C["bg"],
        arrowcolor=C["muted"], relief="flat", borderwidth=0)

    # Green progress bar
    style.configure("green.Horizontal.TProgressbar",
        background="#2da44e", troughcolor=C["border"])

    # Treeview (for potential use)
    style.configure("Treeview",
        background=C["surface"], foreground=C["text"],
        fieldbackground=C["surface"], borderwidth=0)
    style.configure("Treeview.Heading",
        background=C["card"], foreground=C["text"],
        relief="flat", padding=4)

    # Layout
    root.grid_rowconfigure(1, weight=1)
    root.grid_columnconfigure(1, weight=1)

    build_header(root)
    build_sidebar(root)
    build_map(root)
    build_footer(root)

    root.bind("<F11>", toggle_fullscreen)
    root.bind("<Escape>", exit_fullscreen)

    root.after(50, poll_serial)
    root.after(33, render_loop)
    root.after(3000, check_liveness)

    # Set initial sidebar width
    root.after(100, lambda: root.grid_columnconfigure(0, minsize=320))
    return root

def toggle_fullscreen(e=None):
    root.attributes("-fullscreen", True)

def exit_fullscreen(e=None):
    root.attributes("-fullscreen", False)

# ══════════════════════════════════════════════
#  Header
# ══════════════════════════════════════════════
def build_header(parent):
    hdr = tk.Frame(parent, bg=C["surface"], height=52)
    hdr.grid(row=0, column=0, columnspan=2, sticky="ew")
    hdr.grid_propagate(False)

    # Left: brand
    left = tk.Frame(hdr, bg=C["surface"])
    left.pack(side=tk.LEFT, padx=16)
    tk.Label(left, text="◈  UWB 定位系统", bg=C["surface"], fg=C["text"],
             font=("Segoe UI", 15, "bold")).pack(side=tk.LEFT)
    tk.Label(left, text="  v1.0", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(side=tk.LEFT)

    # Right: controls
    right = tk.Frame(hdr, bg=C["surface"])
    right.pack(side=tk.RIGHT, padx=14)

    # Baud rate
    tk.Label(right, text="波特率", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(0, 4))
    baud_var = tk.StringVar(value="921600")
    baud_cb = ttk.Combobox(right, textvariable=baud_var, width=8,
        values=["9600","19200","38400","57600","115200","230400","460800","921600"],
        state="readonly", font=("Segoe UI", 10))
    baud_cb.pack(side=tk.LEFT, padx=(0, 12))
    S._baud_var = baud_var

    # COM port
    tk.Label(right, text="COM", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(0, 4))
    com_var = tk.StringVar()
    com_cb = ttk.Combobox(right, textvariable=com_var, width=9,
        state="readonly", font=("Segoe UI", 10))
    com_cb.pack(side=tk.LEFT, padx=(0, 6))
    S._com_var = com_var; S._com_cb = com_cb

    # Refresh
    ttk.Button(right, text="⟳", width=3, style="Small.TButton",
               command=refresh_ports).pack(side=tk.LEFT, padx=(0, 10))

    # Connect button
    S._conn_btn = ttk.Button(right, text="●  连接", style="Accent.TButton",
                              command=btn_connect)
    S._conn_btn.pack(side=tk.LEFT)

    # Demo button
    S._demo_btn = ttk.Button(right, text="◉  演示", style="Small.TButton",
                              command=toggle_demo)
    S._demo_btn.pack(side=tk.LEFT, padx=(8, 0))

    refresh_ports()

def refresh_ports():
    ports = [p.device for p in serial.tools.list_ports.comports()]
    S._com_cb["values"] = ports
    if ports and not S._com_var.get():
        S._com_var.set(ports[0])

def btn_connect():
    # Prevent rapid connect/disconnect re-entry
    if getattr(S, "_connecting", False):
        return
    S._connecting = True

    if S.ser and S.ser.is_open:
        S.ser.close(); S.ser = None
        on_disconnected()
        S._conn_btn.config(text="●  连接", style="Accent.TButton")
        set_status("已断开连接", "warning")
        S._connecting = False
        return

    port = S._com_var.get()
    baud = int(S._baud_var.get())
    if not port:
        messagebox.showwarning("未选择端口", "请选择 COM 端口。")
        S._connecting = False
        return

    try:
        if S.demo_active:
            clear_demo()
        S.ser = serial.Serial(port, baud, timeout=0.1)
        S._conn_btn.config(text="◉  断开连接", style="Danger.TButton")
        set_status(f"已连接  →  {port} @ {baud}", "success")
        # Restore saved device roster so list isn't empty on reconnect
        Saved = getattr(S, "_saved_devices", {})
        if Saved:
            for uid, info in Saved.items():
                if uid not in S.devices:
                    S.devices[uid] = {"trail": []}
                    S.devices[uid]["type"] = info.get("type", "?")
                    S.devices[uid]["online"] = False
            S._dirty = True
            refresh_lists()
        # AT+LIST retries — devices appear within ~400ms after initial beacon
        for d in (400, 1200, 3000):
            root.after(d, lambda d=d: send_cmd("AT+LIST"))
        # The quality thresholds come from the gateway (R6/H7) — ask for
        # them as soon as it is up.
        root.after(300, _load_q_thresholds)
    except serial.SerialException as e:
        messagebox.showerror("错误", f"无法打开 {port}:\n{e}")
    finally:
        S._connecting = False

# ══════════════════════════════════════════════
#  Sidebar
# ══════════════════════════════════════════════
def build_sidebar(parent):
    sb = tk.Frame(parent, bg=C["bg"], width=300)
    sb.grid(row=1, column=0, sticky="ns", padx=(4,0), pady=4)
    sb.grid_propagate(False)

    # Tabs
    tabf = tk.Frame(sb, bg=C["surface"])
    tabf.pack(fill=tk.X, padx=6, pady=(6, 2))

    S._tab_dev = tk.Label(tabf, text="设备", bg=C["accent"], fg="#ffffff",
                          font=("Segoe UI", 11, "bold"), padx=22, pady=7,
                          cursor="hand2")
    S._tab_dev.pack(side=tk.LEFT, fill=tk.X, expand=True)
    S._tab_dev.bind("<Button-1>", lambda e: show_tab("devices"))

    S._tab_set = tk.Label(tabf, text="设置", bg=C["surface"], fg=C["muted"],
                          font=("Segoe UI", 11), padx=22, pady=7,
                          cursor="hand2")
    S._tab_set.pack(side=tk.LEFT, fill=tk.X, expand=True)
    S._tab_set.bind("<Button-1>", lambda e: show_tab("settings"))

    S._tab_zone = tk.Label(tabf, text="区域", bg=C["surface"], fg=C["muted"],
                           font=("Segoe UI", 11), padx=22, pady=7,
                           cursor="hand2")
    S._tab_zone.pack(side=tk.LEFT, fill=tk.X, expand=True)
    S._tab_zone.bind("<Button-1>", lambda e: show_tab("zones"))

    # Device panel
    S._dev_frame = tk.Frame(sb, bg=C["bg"])
    S._dev_frame.pack(fill=tk.BOTH, expand=True)

    # Search
    sf = tk.Frame(S._dev_frame, bg=C["surface"])
    sf.pack(fill=tk.X, padx=6, pady=(4, 2))

    search_icon = tk.Label(sf, text="⌕", bg=C["surface"], fg=C["muted"],
                           font=("Segoe UI", 12))
    search_icon.pack(side=tk.LEFT, padx=(6, 0))
    search_var = tk.StringVar()
    search_entry = tk.Entry(sf, textvariable=search_var,
        bg=C["surface"], fg=C["text"], insertbackground=C["text"],
        relief="flat", font=("Segoe UI", 11), width=16)
    search_entry.pack(side=tk.LEFT, padx=4, pady=5, fill=tk.X, expand=True)
    search_var.trace_add("write", lambda *a: refresh_lists())
    S._search_var = search_var

    # Count + Add button
    ctrl_bar = tk.Frame(S._dev_frame, bg=C["bg"])
    ctrl_bar.pack(fill=tk.X, padx=8, pady=(4, 0))

    S._count_label = tk.Label(ctrl_bar, text="0 / 0 在线",
        bg=C["bg"], fg=C["muted"], font=("Segoe UI", 8), anchor="w")
    S._count_label.pack(side=tk.LEFT)

    tk.Button(ctrl_bar, text="⟳ 刷新", bg=C["surface"], fg=C["text"],
              font=("Segoe UI", 8), bd=1, relief="solid",
              padx=8, pady=2, cursor="hand2",
              activebackground=C["border"],
              command=refresh_device_list).pack(side=tk.RIGHT, padx=(0, 6))

    # Hint
    S._hint_label = tk.Label(S._dev_frame,
        text="  基站显示 R=xx (rank) → 未设坐标标黄 ⚠",
        bg=C["bg"], fg=C["yellow"], font=("Segoe UI", 7), anchor="w")
    S._hint_label.pack(fill=tk.X, padx=8, pady=(1, 2))

    # Scrollable card list
    card_canvas = tk.Canvas(S._dev_frame, bg=C["bg"], highlightthickness=0,
                            bd=0, relief="flat")
    scrollbar = tk.Scrollbar(S._dev_frame, orient="vertical",
        command=card_canvas.yview, bg=C["surface"],
        troughcolor=C["bg"], bd=0, relief="flat",
        activebackground=C["border"])
    S._card_container = tk.Frame(card_canvas, bg=C["bg"])
    S._card_container.bind("<Configure>",
        lambda e: card_canvas.configure(scrollregion=card_canvas.bbox("all")))
    win = card_canvas.create_window((0, 0), window=S._card_container,
                                     anchor="nw", tags="inner")

    # Resize inner frame to match canvas width
    def on_card_canvas_resize(e):
        card_canvas.itemconfig("inner", width=e.width)
    card_canvas.bind("<Configure>", on_card_canvas_resize)

    card_canvas.configure(yscrollcommand=scrollbar.set)
    card_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
    scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
    S._card_canvas = card_canvas

    # Mouse wheel scroll for card list
    def on_card_wheel(e):
        card_canvas.yview_scroll(int(-1*(e.delta/120)), "units")
    card_canvas.bind("<Enter>", lambda e: card_canvas.bind_all("<MouseWheel>", on_card_wheel))
    card_canvas.bind("<Leave>", lambda e: card_canvas.unbind_all("<MouseWheel>"))

    # Settings frame (hidden)
    S._set_frame = tk.Frame(sb, bg=C["bg"])

    # Zone frame (hidden) — the zone mesh panel (M5)
    S._zone_frame = tk.Frame(sb, bg=C["bg"])

def show_tab(tab):
    for f in (S._dev_frame, S._set_frame, S._zone_frame):
        f.pack_forget()
    for t in (S._tab_dev, S._tab_set, S._tab_zone):
        t.config(bg=C["surface"], fg=C["muted"], font=("Segoe UI", 11))
    if tab == "devices":
        S._dev_frame.pack(fill=tk.BOTH, expand=True)
        S._tab_dev.config(bg=C["accent"], fg="#ffffff", font=("Segoe UI", 11, "bold"))
    elif tab == "zones":
        S._zone_frame.pack(fill=tk.BOTH, expand=True)
        S._tab_zone.config(bg=C["accent"], fg="#ffffff", font=("Segoe UI", 11, "bold"))
        build_zones()
    else:
        S._set_frame.pack(fill=tk.BOTH, expand=True)
        S._tab_set.config(bg=C["accent"], fg="#ffffff", font=("Segoe UI", 11, "bold"))
        build_settings()

def build_settings():
    for w in S._set_frame.winfo_children():
        w.destroy()

    inner = tk.Frame(S._set_frame, bg=C["bg"])
    inner.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

    tk.Label(inner, text="系统", bg=C["bg"], fg=C["text"],
             font=("Segoe UI", 14, "bold")).pack(anchor="w", pady=(0, 10))

    # Status card
    card = tk.Frame(inner, bg=C["surface"], bd=0, relief="flat",
                    highlightthickness=1, highlightbackground=C["border"])
    card.pack(fill=tk.X, pady=3)

    conn = "● 已连接" if (S.ser and S.ser.is_open) else "○ 未连接"
    conn_color = C["green"] if (S.ser and S.ser.is_open) else C["red"]
    tk.Label(card, text=f"  串口:  {conn}  ", bg=C["surface"],
             fg=conn_color, font=("Segoe UI", 11)).pack(anchor="w", padx=12, pady=8)

    port = S.ser.port if S.ser else "--"
    tk.Label(card, text=f"  端口:  {port}", bg=C["surface"],
             fg=C["text"], font=("Segoe UI", 10)).pack(anchor="w", padx=12, pady=3)

    devs = len(S.devices)
    online = sum(1 for d in S.devices.values() if d.get("online"))
    tk.Label(card, text=f"  设备:  {online} / {devs} 在线", bg=C["surface"],
             fg=C["text"], font=("Segoe UI", 10)).pack(anchor="w", padx=12, pady=(3, 10))

    # Commands card
    tk.Label(inner, text="命令", bg=C["bg"], fg=C["text"],
             font=("Segoe UI", 14, "bold")).pack(anchor="w", pady=(18, 10))

    cmds = [
        ("AT+LIST",  "列出所有设备",   "已发送 AT+LIST — 刷新设备列表中...", "info"),
        ("AT+FWV",   "查询固件版本",   "已发送 AT+FWV...", "info"),
    ]
    connected = S.ser and S.ser.is_open
    for cmd, desc, feedback, level in cmds:
        row = tk.Frame(inner, bg=C["surface"], bd=0, relief="flat",
                       highlightthickness=1, highlightbackground=C["border"])
        row.pack(fill=tk.X, pady=3)

        tk.Label(row, text=f"  {cmd}", bg=C["surface"], fg=C["accent"],
                 font=("Consolas", 11, "bold")).pack(side=tk.LEFT, padx=12, pady=8)
        tk.Label(row, text=desc, bg=C["surface"], fg=C["muted"],
                 font=("Segoe UI", 10)).pack(side=tk.LEFT, padx=8)

        def _make_btn_handler(_cmd, _btn, _feedback, _level):
            def _restore_btn():
                _btn.config(text="发送", bg=C["card"], fg=C["text"],
                            state="normal")
            def _handler():
                if not (S.ser and S.ser.is_open):
                    set_status("未连接 — 请先连接串口", "warning")
                    return
                # Set loading state
                _btn.config(text="⏳ 等待中", bg="#e6a800", fg="#1f2328",
                            state="disabled")
                if _cmd == "AT+LIST":
                    if S.refresh_pending:
                        set_status("正在刷新 — 请稍候...", "warning")
                        _restore_btn()
                        return
                    S._list_popup_pending = True
                    S._list_btn = _btn
                    refresh_device_list()
                elif _cmd == "AT+PING":
                    if not send_cmd(_cmd):
                        set_status("命令发送失败 — 串口错误", "error")
                        _restore_btn()
                        return
                    S._ping_pending = True
                    S._ping_btn = _btn
                    def _ping_timeout():
                        if getattr(S, "_ping_pending", False):
                            S._ping_pending = False
                            if hasattr(S, "_ping_btn") and S._ping_btn:
                                S._ping_btn.config(text="发送", bg=C["card"], fg=C["text"], state="normal")
                                S._ping_btn = None
                            messagebox.showwarning("AT+PING 结果",
                                "无响应 — 网关可能离线或忙碌")
                    S._ping_timeout_id = root.after(4000, _ping_timeout)
                elif _cmd == "AT+FWV":
                    if not send_cmd(_cmd):
                        set_status("命令发送失败 — 串口错误", "error")
                        _restore_btn()
                        return
                    S._fwv_pending = True
                    S._fwv_versions = {}
                    S._fwv_btn = _btn
                    root.after(5000, _show_fwv_popup)
                elif _cmd == "AT+RESET":
                    if not send_cmd(_cmd):
                        set_status("命令发送失败 — 串口错误", "error")
                        _restore_btn()
                        return
                    _restore_btn()
                    messagebox.showinfo("AT+RESET 结果",
                        "已发送重置命令。\n\n"
                        "网关将重启。\n"
                        "串口连接将暂时断开。")
                else:
                    if not send_cmd(_cmd):
                        set_status("命令发送失败 — 串口错误", "error")
                        _restore_btn()
                        return
                    # Simple command — flash then restore
                    root.after(800, _restore_btn)
                set_status(_feedback, _level)
            return _handler

        btn_state = "normal" if connected else "disabled"
        btn = tk.Button(row, text="发送", bg=C["card"], fg=C["text"],
                  font=("Segoe UI", 10), bd=1, relief="solid",
                  padx=14, pady=3, cursor="hand2",
                  activebackground=C["accent"], activeforeground="#ffffff",
                  state=btn_state)
        btn.config(command=_make_btn_handler(cmd, btn, feedback, level))
        btn.pack(side=tk.RIGHT, padx=12, pady=8)

    # --- Network config ---
    net_row = tk.Frame(inner, bg=C["surface"], bd=0, relief="flat",
                       highlightthickness=1, highlightbackground=C["border"])
    net_row.pack(fill=tk.X, pady=3)
    tk.Label(net_row, text="  组网配置", bg=C["surface"], fg=C["accent"],
             font=("Consolas", 11, "bold")).pack(side=tk.LEFT, padx=12, pady=8)
    tk.Label(net_row, text="选择参与定位的基站", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 10)).pack(side=tk.LEFT, padx=8)
    def _open_network_dialog():
        if not (S.ser and S.ser.is_open):
            set_status("未连接", "warning"); return
        anchors = []
        for uid, d in S.devices.items():
            if d.get("type") == "ANCHOR":
                online = d.get("online", False)
                ax, ay = d.get("ax"), d.get("ay")
                coord_str = f"({ax:.0f}, {ay:.0f})" if ax is not None else "—"
                anchors.append((uid, get_label(uid), online, coord_str))
        if not anchors:
            anchors = [("0000", "A01", False, "—")]
        anchors.sort(key=lambda x: x[0])
        n = len(anchors)
        h = 420 + n * 50
        dlg = tk.Toplevel(root)
        dlg.title("组网配置")
        dlg.geometry(f"750x{h}")
        dlg.minsize(700, 400)
        dlg.configure(bg=C["bg"])
        dlg.transient(root); dlg.grab_set()
        dlg.resizable(True, True)

        # ── Header bar (same style as OTA dialog) ──
        hdr = tk.Frame(dlg, bg=C["accent"], height=52)
        hdr.pack(fill=tk.X)
        hdr.grid_propagate(False)
        tk.Label(hdr, text="  ⚙  组网配置", bg=C["accent"], fg="#ffffff",
                 font=("Segoe UI", 14, "bold")).pack(side=tk.LEFT, padx=18, pady=13)
        online_cnt = sum(1 for _, _, on, _ in anchors if on)
        tk.Label(hdr, text=f"{online_cnt}/{n} 在线  ", bg=C["accent"], fg="#a5d6ff",
                 font=("Segoe UI", 11)).pack(side=tk.RIGHT, padx=18, pady=13)

        # ── Body ──
        body = tk.Frame(dlg, bg=C["bg"])
        body.pack(fill=tk.BOTH, expand=True, padx=16, pady=(12, 6))

        # Hint card
        hint = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                        highlightbackground=C["border"])
        hint.pack(fill=tk.X, pady=(0, 10))
        tk.Label(hint, text="  选择参与 TDOA 定位的基站（至少 2 个，含主基站 0000）",
                 bg=C["surface"], fg=C["text"], font=("Segoe UI", 10)).pack(
                     anchor="w", padx=12, pady=10)

        # Anchor list card
        card = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                        highlightbackground=C["border"])
        card.pack(fill=tk.X, pady=(0, 10))
        # Table header inside card
        thdr = tk.Frame(card, bg=C["surface"])
        thdr.pack(fill=tk.X, padx=10, pady=(10, 4))
        for txt, w in [("基站", 8), ("UID", 6), ("坐标(cm)", 14), ("状态", 7), ("启用", 6)]:
            tk.Label(thdr, text=txt, bg=C["surface"], fg=C["muted"],
                     font=("Segoe UI", 9, "bold"), width=w, anchor="w").pack(side=tk.LEFT, padx=2)
        tk.Frame(card, bg=C["border"], height=1).pack(fill=tk.X, padx=8)

        vars_dict = {}
        for uid, label, online, coord in anchors:
            row = tk.Frame(card, bg=C["surface"])
            row.pack(fill=tk.X, padx=10, pady=2)
            rfg = C["text"] if online else C["muted"]
            tk.Label(row, text=label, bg=C["surface"], fg=rfg,
                     font=("Consolas", 11, "bold"), width=8, anchor="w").pack(side=tk.LEFT, padx=2)
            tk.Label(row, text=uid, bg=C["surface"], fg=rfg,
                     font=("Consolas", 10), width=6, anchor="w").pack(side=tk.LEFT, padx=2)
            tk.Label(row, text=coord, bg=C["surface"], fg=rfg,
                     font=("Consolas", 10), width=14, anchor="w").pack(side=tk.LEFT, padx=2)
            stxt, sfg = ("● 在线", C["green"]) if online else ("○ 离线", C["muted"])
            tk.Label(row, text=stxt, bg=C["surface"], fg=sfg,
                     font=("Segoe UI", 9), width=7, anchor="w").pack(side=tk.LEFT, padx=2)
            v = tk.BooleanVar(value=online)
            vars_dict[uid] = v
            tk.Checkbutton(row, variable=v, bg=C["surface"], fg=C["text"],
                           selectcolor=C["surface"], activebackground=C["surface"],
                           activeforeground=C["accent"]).pack(side=tk.LEFT, padx=14)

        # ── Bottom buttons ──
        bf = tk.Frame(body, bg=C["bg"])
        bf.pack(fill=tk.X, pady=(4, 8))
        def _sel(val): return lambda: [x.set(val) for x in vars_dict.values()]
        tk.Button(bf, text="全选", bg=C["surface"], fg=C["text"],
                  font=("Segoe UI", 10), bd=1, relief="solid",
                  highlightbackground=C["border"],
                  padx=18, pady=5, cursor="hand2",
                  activebackground=C["card"],
                  command=_sel(True)).pack(side=tk.LEFT, padx=3)
        tk.Button(bf, text="全不选", bg=C["surface"], fg=C["text"],
                  font=("Segoe UI", 10), bd=1, relief="solid",
                  highlightbackground=C["border"],
                  padx=18, pady=5, cursor="hand2",
                  activebackground=C["card"],
                  command=_sel(False)).pack(side=tk.LEFT, padx=3)
        def _save():
            mask = 0; cnt = 0
            for uid, v in vars_dict.items():
                if v.get():
                    mask |= (1 << int(uid, 16)); cnt += 1
            if cnt < 2:
                messagebox.showwarning("组网配置", "至少需要选择 2 个基站。", parent=dlg); return
            send_cmd(f"AT+NETWORK={mask:04X}")
            set_status(f"组网已配置: {cnt} 个基站 (掩码 0x{mask:04X})", "success")
            dlg.destroy()
        tk.Button(bf, text="取消", bg=C["surface"], fg=C["muted"],
                  font=("Segoe UI", 11), bd=1, relief="solid",
                  highlightbackground=C["border"],
                  padx=20, pady=5, cursor="hand2",
                  activebackground=C["card"],
                  command=dlg.destroy).pack(side=tk.RIGHT, padx=3)
        tk.Button(bf, text="✓ 保存配置", bg=C["accent"], fg="#ffffff",
                  font=("Segoe UI", 11, "bold"), bd=0, relief="flat",
                  padx=22, pady=7, cursor="hand2",
                  activebackground="#218bff",
                  command=_save).pack(side=tk.RIGHT, padx=6)
    tk.Button(net_row, text="配置", bg=C["card"], fg=C["text"],
              font=("Segoe UI", 10), bd=1, relief="solid",
              padx=14, pady=3, cursor="hand2",
              command=_open_network_dialog,
              state="normal" if connected else "disabled").pack(side=tk.RIGHT, padx=12, pady=8)

    def _open_netstart_dialog():
        """Open Root-selection dialog and send AT+NETSTART=<root_rank>.

        The gateway parses <root_rank> as a DECIMAL number and puts it on the
        air as the anchor's 16-bit short address, so the host must send the
        rank (not the hex UID).  A manual rank entry is provided as a fallback
        for the case where no anchor has been discovered yet.
        """
        if not (S.ser and S.ser.is_open):
            set_status("未连接", "warning"); return
        # Collect online anchors as candidates for Root.
        #
        # P0-2: an anchor WITHOUT a coordinate cannot take part.  The TDOA
        # solve needs the anchor positions; an anchor without one would be
        # used as (0,0) and silently drag the solution towards the origin.
        # Such an anchor is listed greyed out, cannot be ticked and cannot
        # be chosen as Root.
        anchors = []
        for uid, d in S.devices.items():
            if d.get("type") == "ANCHOR" and d.get("online"):
                label = get_label(uid)
                # R7-B: a coordinate conflict (the gateway's table and the
                # beacon's own coordinate disagree) makes the anchor
                # unusable — the solve would run against a coordinate that
                # nobody can vouch for.  Such an anchor is greyed out and
                # cannot be ticked, and it is listed in red at the top.
                conflict = bool(d.get("coord_conflict"))
                has_coord = anchor_can_join(d)
                needs_fill = coord_needs_fill(d)
                if conflict:
                    coord = "坐标冲突"
                    can_join = False
                elif has_coord:
                    coord = f"({d['ax']:.2f}, {d['ay']:.2f}, {d['az']:.2f})m"
                    can_join = True
                elif needs_fill:
                    # R7-C: the anchor has no coordinate of its own (its
                    # flash store is empty or broken), but the host knows
                    # where it stands.  The coordinate is written back
                    # before the network is formed and the read-back
                    # proves that it landed — so the anchor may take part.
                    coord = f"待补写 ({d['ax']:.2f}, {d['ay']:.2f}, {d['az']:.2f})m"
                    can_join = True
                else:
                    coord = "未设坐标"
                    can_join = False
                anchors.append((uid, label, coord, int(d.get("rank") or 0),
                                can_join, conflict))
        # Rank 0 is reserved for the gateway — an anchor without a valid rank
        # cannot be designated Root.
        anchors = [a for a in anchors if a[3] > 0]
        anchors.sort(key=lambda x: (x[3], x[0]))
        # Only the anchors that have a coordinate are allowed to take part.
        candidates = [a for a in anchors if a[4]]
        conflict_anchors = [a for a in anchors if a[5]]
        if anchors and not candidates:
            if conflict_anchors:
                messagebox.showerror("开始组网",
                    "所有在线基站的坐标都存在冲突，无法组网。\n\n" +
                    "\n".join(f"  {a[1]} ({a[0]})" for a in conflict_anchors) +
                    "\n\n网关记录的坐标与基站自己上报的坐标不一致。\n"
                    "请先重新写入这些基站的坐标，再核对一次。",
                    parent=root)
            else:
                messagebox.showwarning("开始组网",
                    "所有在线基站都没有坐标，无法组网。\n\n"
                    "TDOA 解算必须知道每个基站的安装坐标，\n"
                    "请先在基站列表里为它们设置坐标。",
                    parent=root)
            return

        dlg = tk.Toplevel(root)
        dlg.title("开始组网 — 选择 Root 基站")
        dlg.geometry("640x560")
        dlg.minsize(590, 460)
        dlg.configure(bg=C["bg"])
        dlg.transient(root); dlg.grab_set()

        hdr = tk.Frame(dlg, bg=C["accent"], height=52)
        hdr.pack(fill=tk.X)
        hdr.grid_propagate(False)
        tk.Label(hdr, text="  ⚡  开始组网", bg=C["accent"], fg="#ffffff",
                 font=("Segoe UI", 14, "bold")).pack(side=tk.LEFT, padx=18, pady=13)
        tk.Label(hdr, text=f"{len(candidates)}/{len(anchors)} 可参与  ",
                 bg=C["accent"], fg="#a5d6ff",
                 font=("Segoe UI", 11)).pack(side=tk.RIGHT, padx=18, pady=13)

        body = tk.Frame(dlg, bg=C["bg"])
        body.pack(fill=tk.BOTH, expand=True, padx=16, pady=(12, 6))

        hint = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                        highlightbackground=C["border"])
        hint.pack(fill=tk.X, pady=(0, 10))
        tk.Label(hint, text="  选择作为 Root（时钟源）的基站，组网后将由该基站统一广播时钟同步。",
                 bg=C["surface"], fg=C["text"], font=("Segoe UI", 10)).pack(
                     anchor="w", padx=12, pady=10)
        tk.Label(hint, text="  没有坐标的基站不能参与组网（灰色行），请先设置坐标。",
                 bg=C["surface"], fg=C["orange"], font=("Segoe UI", 10)).pack(
                     anchor="w", padx=12, pady=(0, 10))
        # R7-B: the conflicting anchors are named in red at the top of the
        # dialog — they are the reason the "开始组网" button is blocked.
        if conflict_anchors:
            tk.Label(hint, text="  ⚠ 坐标冲突（不能组网）：" +
                     "、".join(f"{a[1]}({a[0]})" for a in conflict_anchors),
                     bg=C["surface"], fg=C["red"], font=("Segoe UI", 10, "bold")).pack(
                         anchor="w", padx=12, pady=(0, 6))
            tk.Label(hint, text="    网关记录的坐标与基站自己上报的坐标不一致，"
                                "请先重新写入坐标再核对。",
                     bg=C["surface"], fg=C["red"], font=("Segoe UI", 9)).pack(
                         anchor="w", padx=12, pady=(0, 10))

        card = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                        highlightbackground=C["border"])
        card.pack(fill=tk.BOTH, expand=True, pady=(0, 10))
        thdr = tk.Frame(card, bg=C["surface"])
        thdr.pack(fill=tk.X, padx=10, pady=(10, 4))
        for txt, w in [("基站", 8), ("UID", 8), ("Rank", 7), ("坐标", 16),
                       ("覆盖", 5), ("参与", 5), ("Root", 5)]:
            tk.Label(thdr, text=txt, bg=C["surface"], fg=C["muted"],
                     font=("Segoe UI", 9, "bold"), width=w, anchor="w").pack(side=tk.LEFT, padx=2)
        tk.Frame(card, bg=C["border"], height=1).pack(fill=tk.X, padx=8)

        # Radio value IS the decimal rank — that is what goes on the air.
        #
        # P1-7: the default Root is the anchor with the best COVERAGE among
        # the ones that have a coordinate.  The Root has to be heard by
        # everybody, and the neighbour count the gateway reports (+NETNBR)
        # is the only coverage measure available.  It is filled in during
        # the network formation, so after the first attempt the dialog
        # already pre-selects the better Root.
        def _coverage(item):
            return S.net_nbr_count.get(item[3], 0)

        if candidates:
            default_root = max(candidates, key=lambda a: (_coverage(a), -a[3]))
            selected_root = tk.StringVar(value=str(default_root[3]))
        else:
            selected_root = tk.StringVar(value=str(anchors[0][3]) if anchors else "")
        # P1-1: the participant roster.  Every anchor must know the full list,
        # otherwise a Root that only hears half of the network can never
        # complete it — and nobody can tell which member is missing.
        # All anchors take part by default; the Root is always included.
        participate = {}
        if not anchors:
            tk.Label(card, text="  未发现在线基站 — 请在下方手动输入 Root 的 Rank",
                     bg=C["surface"], fg=C["muted"],
                     font=("Segoe UI", 10)).pack(anchor="w", padx=12, pady=14)
        for uid, label, coord, rank, has_coord, conflict in anchors:
            row = tk.Frame(card, bg=C["surface"])
            row.pack(fill=tk.X, padx=10, pady=2)
            tk.Label(row, text=label, bg=C["surface"],
                     fg=C["text"] if has_coord else C["muted"],
                     font=("Consolas", 11, "bold"), width=8, anchor="w").pack(side=tk.LEFT, padx=2)
            tk.Label(row, text=uid, bg=C["surface"], fg=C["text"],
                     font=("Consolas", 10), width=8, anchor="w").pack(side=tk.LEFT, padx=2)
            tk.Label(row, text=str(rank), bg=C["surface"], fg=C["accent"],
                     font=("Consolas", 10, "bold"), width=7, anchor="w").pack(side=tk.LEFT, padx=2)
            tk.Label(row, text=coord, bg=C["surface"],
                     fg=C["red"] if conflict else
                        (C["text"] if has_coord else C["orange"]),
                     font=("Consolas", 10), width=16, anchor="w").pack(side=tk.LEFT, padx=2)
            # Coverage = how many anchors this one hears (+NETNBR).
            cov = S.net_nbr_count.get(rank)
            tk.Label(row, text="—" if cov is None else str(cov), bg=C["surface"],
                     fg=C["text"] if cov else C["muted"],
                     font=("Consolas", 10), width=5, anchor="w").pack(side=tk.LEFT, padx=2)
            # P0-2: an anchor without a coordinate cannot be ticked.
            pvar = tk.BooleanVar(value=has_coord)
            participate[rank] = pvar
            tk.Checkbutton(row, variable=pvar, bg=C["surface"], fg=C["accent"],
                           selectcolor=C["surface"], activebackground=C["surface"],
                           activeforeground=C["accent"],
                           state="normal" if has_coord else "disabled",
                           disabledforeground=C["muted"]).pack(side=tk.LEFT, padx=2)
            tk.Radiobutton(row, variable=selected_root, value=str(rank),
                           bg=C["surface"], fg=C["accent"], selectcolor=C["surface"],
                           activebackground=C["surface"], activeforeground=C["accent"],
                           font=("Segoe UI", 10, "bold"),
                           state="normal" if has_coord else "disabled",
                           disabledforeground=C["muted"]).pack(side=tk.LEFT, padx=8)

        # --- P2-2: the slot order -------------------------------------
        # The order of the roster is the order of the slots on the grid, so
        # the operator picks it explicitly instead of getting it by
        # accident from the order the checkboxes were ticked in.
        order_row = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                             highlightbackground=C["border"])
        order_row.pack(fill=tk.X, pady=(0, 10))
        tk.Label(order_row, text="  槽位顺序", bg=C["surface"], fg=C["accent"],
                 font=("Consolas", 11, "bold")).pack(side=tk.LEFT, padx=12, pady=9)
        order_mode = tk.StringVar(value=SLOT_ORDER_MODES[0])
        ttk.Combobox(order_row, textvariable=order_mode, values=SLOT_ORDER_MODES,
                     state="readonly", width=14, font=("Segoe UI", 10)
                     ).pack(side=tk.LEFT, padx=6)
        order_preview = tk.StringVar(value="")
        tk.Label(order_row, textvariable=order_preview, bg=C["surface"],
                 fg=C["text"], font=("Consolas", 10)).pack(side=tk.LEFT, padx=10)

        def _current_order():
            """The roster in slot order: the Root first, then the members
            sorted by the selected rule."""
            root_r = int(selected_root.get() or 0)
            members = [r for r, var in sorted(participate.items())
                       if var.get() and r != root_r]
            return [root_r] + _sort_roster_members(members, order_mode.get(),
                                                    _anchor_coord_map(), root_r)

        def _update_order_preview():
            try:
                order_preview.set(" → ".join(f"R{r}" for r in _current_order() if r))
            except Exception:
                order_preview.set("")

        order_mode.trace_add("write", lambda *a: _update_order_preview())
        selected_root.trace_add("write", lambda *a: _update_order_preview())
        for _var in participate.values():
            _var.trace_add("write", lambda *a: _update_order_preview())
        _update_order_preview()

        # --- Manual rank entry (fallback when no anchor was discovered) ---
        manual = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                          highlightbackground=C["border"])
        manual.pack(fill=tk.X, pady=(0, 10))
        tk.Label(manual, text="  手动 Rank", bg=C["surface"], fg=C["accent"],
                 font=("Consolas", 11, "bold")).pack(side=tk.LEFT, padx=12, pady=9)
        manual_rank_var = tk.StringVar(value="")
        ment = tk.Entry(manual, textvariable=manual_rank_var, bg=C["bg"], fg=C["text"],
                        font=("Consolas", 11), relief="solid", bd=1, width=8,
                        justify="right", insertbackground=C["text"])
        ment.pack(side=tk.LEFT, padx=6)
        tk.Label(manual, text="十进制地址 (1–65535)，填写后优先使用",
                 bg=C["surface"], fg=C["muted"],
                 font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=4)

        bf = tk.Frame(body, bg=C["bg"])
        bf.pack(fill=tk.X, pady=(4, 8))
        tk.Button(bf, text="取消", bg=C["surface"], fg=C["muted"],
                  font=("Segoe UI", 11), bd=1, relief="solid",
                  highlightbackground=C["border"],
                  padx=20, pady=5, cursor="hand2",
                  activebackground=C["card"],
                  command=dlg.destroy).pack(side=tk.RIGHT, padx=3)
        def _expected_coords(roster):
            """{uid: (x, y, z)} — the host's own value for every roster member
            the host knows and that has a coordinate."""
            by_rank = {}
            for uid, d in S.devices.items():
                if not is_anchor_device(d):
                    continue
                r = int(d.get("rank") or 0)
                if r > 0:
                    by_rank[r] = uid
            exp = {}
            for r in roster:
                uid = by_rank.get(r)
                if not uid:
                    continue
                d = S.devices[uid]
                if d.get("coord_ok") and d.get("ax") is not None:
                    exp[uid] = (float(d["ax"]), float(d["ay"]),
                                float(d.get("az") or 0.0))
            return exp

        def _dlg_alive():
            """The operator may close the dialog while the read-back runs."""
            try:
                return bool(dlg.winfo_exists())
            except Exception:
                return False

        def _send_netstart(roster, root_rank):
            """Actually start the network."""
            if _dlg_alive():
                dlg.destroy()
            S._netstart_btn = netstart_btn
            netstart_btn.config(text="⏳ 组网中...", state="disabled", bg="#e6a800", fg="#1f2328")
            S.net_roster = list(roster)
            S.net_root_rank = root_rank
            S.net_missing_ranks = set()
            S.net_ack_missing_ranks = set()
            S.net_grid_up = 0
            S.net_grid_total = len(roster)
            S.net_phase = NET_PHASE_STARTING
            _net_recheck_start()
            set_net_phase(NET_PHASE_STARTING)
            send_cmd("AT+NETSTART=" + str(root_rank) + "," + ",".join(str(r) for r in roster[1:]))
            set_status(f"正在组网 — Root=R{root_rank}，参与基站 {len(roster)} 个"
                       f"（槽位顺序 {'→'.join(f'R{r}' for r in roster)}）...", "info")

        def _reject_netstart(reason_lines, title="坐标核对不一致"):
            """Hard refusal: the network is NOT formed.

            R7-B: this is the only way out of a coordinate mismatch.  The
            old code asked a second time ("仍然组网吗？") and then formed
            the network anyway — the solve would have run against a
            coordinate that nobody could vouch for.  There is no such
            path any more: either the coordinates agree, or there is no
            network.
            """
            set_status("组网被拒绝：基站坐标与上位机记录不一致", "error")
            try:
                messagebox.showerror(title,
                    "组网被拒绝。\n\n" + "\n".join(reason_lines) +
                    "\n\nTDOA 解算用的是基站上保存的坐标，"
                    "坐标不一致时解算结果不可信，因此不组网。\n"
                    "请先修正这些基站的坐标，再次组网。", parent=dlg)
            except Exception:
                pass

        def _after_coord_write(acked, rejected, diffs, roster, root_rank):
            """The re-write of the mismatched coordinates is done.

            D6: the refused anchors are named with their reason — before,
            a refusal (out of range, malformed, refused by the anchor)
            simply made the anchor disappear from the result, and the
            operator could not tell it apart from a timeout."""
            if not _dlg_alive():
                return
            rejected = rejected or {}
            failed = [uid for uid, _exp, _got in diffs
                      if uid not in acked and uid not in rejected]
            lines = []
            for uid, reason in rejected.items():
                lines.append(f"  {get_label(uid)} ({uid})：被拒绝（"
                             f"{_coord_reason_text(reason)}）")
            for uid in failed:
                lines.append(f"  {get_label(uid)} ({uid})：没有确认（超时）")
            if lines:
                # R7-B: the write did not go through, so the anchor still
                # carries the old coordinate — the network is refused
                # instead of being formed against it.
                try:
                    messagebox.showwarning("坐标写入未全部成功",
                        f"{len(acked)} 个成功，{len(rejected)} 个被拒，"
                        f"{len(failed)} 个超时：\n\n" +
                        "\n".join(lines), parent=dlg)
                except Exception:
                    pass
                _reject_netstart(
                    ["这些基站的坐标没有写入成功：", ""] + lines,
                    "坐标写入未全部成功")
                return
            if acked:
                set_status(f"坐标已重新写入 {len(acked)} 个基站", "success")
            # R7-B: the write is not proof — read the coordinates back and
            # compare again.  This second read-back is the single gate.
            expected = _expected_coords(roster)
            if not expected:
                _reject_netstart(["写入后无法再向基站核对坐标。"], "坐标核对失败")
                return
            try:
                ok_btn.config(state="disabled", text="重新核对中...")
            except Exception:
                pass
            S._coord_check_cb = lambda diffs: _after_coord_check(
                diffs, roster, root_rank, rewritten=True)
            set_status("正在重新从基站读回坐标核对…", "info")
            coord_check_begin(expected)

        def _run_coord_check(roster, root_rank):
            """Read the coordinates back FROM THE ANCHORS and compare.

            R7-C: this is also where the anchors that LOST their
            coordinate are put back — see _after_coord_fill.
            """
            expected = _expected_coords(roster)
            if not expected:
                _send_netstart(roster, root_rank)
                return
            ok_btn.config(state="disabled", text="核对坐标中...")
            S._coord_check_cb = lambda diffs: _after_coord_check(diffs, roster, root_rank)
            set_status("正在从基站读回坐标并核对…", "info")
            coord_check_begin(expected)

        def _after_coord_fill(acked, rejected, fill, roster, root_rank):
            """The missing coordinates were written again.

            R7-C: the anchor had no coordinate of its own, the host's
            copy was written back.  If that did not work the network is
            refused — an anchor without a coordinate would be solved
            against (0,0) and would drag the whole solution towards the
            origin.
            """
            if not _dlg_alive():
                return
            rejected = rejected or {}
            failed = [uid for uid in fill if uid not in acked and uid not in rejected]
            lines = []
            for uid, reason in rejected.items():
                lines.append(f"  {get_label(uid)} ({uid})：被拒绝（"
                             f"{_coord_reason_text(reason)}）")
            for uid in failed:
                lines.append(f"  {get_label(uid)} ({uid})：没有确认（超时）")
            if lines:
                try:
                    messagebox.showwarning("坐标补写未全部成功",
                        f"{len(acked)} 个成功，{len(rejected)} 个被拒，"
                        f"{len(failed)} 个超时：\n\n" +
                        "\n".join(lines), parent=dlg)
                except Exception:
                    pass
                _reject_netstart(
                    ["这些基站没有坐标，而且补写没有成功：", ""] + lines,
                    "坐标补写未全部成功")
                return
            set_status(f"已向 {len(acked)} 个基站补写坐标，正在读回核对…", "success")
            _run_coord_check(roster, root_rank)

        def _after_coord_check(diffs, roster, root_rank, rewritten=False):
            """The read-back is done: compare, then decide.

            R7-B: one question, one outcome.  "Yes" rewrites the
            coordinates and reads them back again; if they still disagree
            the network is refused.  "No" refuses the network right away.
            There is deliberately no second question and no way to form
            the network with inconsistent coordinates.
            """
            if not _dlg_alive():
                return          # the operator closed the dialog — stop here
            if coord_check_decision(diffs) == "form":
                _send_netstart(roster, root_rank)
                return
            lines = []
            for uid, exp, got in diffs:
                name = get_label(uid)
                if got is None:
                    # P0-2: "no answer" and "the anchor says it has no
                    # coordinate" both end up here (got=None) -- the anchor
                    # lost its coordinate on reboot, or never had one.
                    lines.append(f"  {name} ({uid})：基站没有回答，或没有配置坐标")
                else:
                    lines.append(
                        f"  {name} ({uid})：上位机 ({exp[0]:.2f}, {exp[1]:.2f}, {exp[2]:.2f}) m"
                        f"  /  基站 ({got[0]:.2f}, {got[1]:.2f}, {got[2]:.2f}) m")
            if rewritten and coord_check_decision(diffs, rewritten=True) == "reject":
                # We rewrote them once and they still disagree: the anchor
                # refuses the write, or the read-back itself is broken.
                _reject_netstart(
                    ["重新写入并读回后，坐标仍然与上位机记录不一致：", ""] + lines,
                    "坐标核对仍然不一致")
                return
            body = ("组网前从基站读回的坐标与上位机记录的不一致：\n\n" +
                    "\n".join(lines) +
                    "\n\nTDOA 解算用的是基站上保存的坐标，不一致时解算结果不可信。\n\n"
                    "用上位机的坐标重新写入这些基站并重新核对吗？\n\n"
                    "选择\"否\"将直接拒绝组网 —— 不会带着不一致的坐标组网。")
            try:
                rewrite = messagebox.askyesno("坐标核对不一致", body, parent=dlg)
            except Exception:
                rewrite = False
            if coord_check_decision(diffs, rewritten=False, answer=rewrite) != "rewrite":
                _reject_netstart(lines, "坐标核对不一致")
                return
            pairs = {uid: exp for uid, exp, got in diffs}
            S._coord_batch_cb = lambda acked, rejected: _after_coord_write(
                acked, rejected, diffs, roster, root_rank)
            set_status(f"正在重新写入 {len(pairs)} 个基站的坐标…", "info")
            coord_batch_write(pairs)

        def _do_netstart():
            manual_txt = manual_rank_var.get().strip()
            if manual_txt:
                if not manual_txt.isdigit() or not (1 <= int(manual_txt) <= 65535):
                    messagebox.showwarning("开始组网",
                        "手动 Rank 必须是 1–65535 之间的十进制整数。", parent=dlg)
                    return
                root_rank = int(manual_txt)
            else:
                sel = selected_root.get()
                if not sel:
                    messagebox.showwarning("开始组网",
                        "请选择一个 Root 基站，或手动输入 Rank。", parent=dlg)
                    return
                root_rank = int(sel)
            # P1-1: build the participant roster — the Root plus every anchor
            # the operator ticked.  The gateway broadcasts it with the
            # NETWORK_START frame so that all anchors know the full network
            # and the Root can report who is missing.
            # P2-2: the roster order IS the slot order on the grid, so the
            # members are sorted by the rule the operator chose in the
            # dialog — spatially close anchors get neighbouring slots.
            coords_all = _anchor_coord_map()
            members = [r for r, var in sorted(participate.items())
                       if var.get() and r != root_rank]
            roster = [root_rank] + _sort_roster_members(
                members, order_mode.get(), coords_all, root_rank)
            # P2-12: the gateway refuses a network without a participant
            # roster (it used to fall back to "every anchor it knows"), so a
            # Root-only network has to be stopped here — with a reason.
            if len(roster) < 2:
                messagebox.showerror("开始组网",
                    "组网至少需要 2 个基站（1 个 Root + 至少 1 个子站）。\n\n"
                    "只有 Root 一个基站时没有 TDOA 几何约束，无法解算位置。\n"
                    "请再勾选至少一个已设坐标的基站。", parent=dlg)
                return
            if len(roster) < NET_MIN_PARTICIPANTS:
                if not messagebox.askyesno("开始组网",
                        f"当前名单只有 {len(roster)} 个基站。\n\n"
                        f"少于 {NET_MIN_PARTICIPANTS} 个基站时 TDOA 解算没有几何约束，"
                        "坐标会退化到质心。\n"
                        "仍然继续组网吗？", parent=dlg):
                    return
            if len(roster) > NET_MAX_PARTICIPANTS:
                if not messagebox.askyesno("开始组网",
                        f"当前名单有 {len(roster)} 个基站。\n\n"
                        f"本方案最多支持 {NET_MAX_PARTICIPANTS} 个基站"
                        f"（1 个 Root + {NET_MAX_PARTICIPANTS - 1} 个子站），"
                        "超出的成员会被固件丢弃。\n"
                        "仍然继续组网吗？", parent=dlg):
                    return

            # ── P0-2: hard validation ────────────────────────────────────
            # Every member of the roster must have a coordinate.  This is an
            # ERROR, not a warning: without it the TDOA solve would use
            # (0,0) for that anchor and pull the answer towards the origin.
            coords = coords_all
            known_ranks = set()
            for uid, d in S.devices.items():
                if d.get("type") != "ANCHOR":
                    continue
                r = int(d.get("rank") or 0)
                if r > 0:
                    known_ranks.add(r)
            missing = [r for r in roster if r in known_ranks and r not in coords]
            if missing:
                messagebox.showerror("开始组网",
                    "以下参与基站没有坐标，无法组网：\n\n" +
                    "\n".join(f"  R{r}" for r in missing) +
                    "\n\nTDOA 解算必须知道每个基站的安装坐标。\n"
                    "请先在基站列表里为它们设置坐标，或取消勾选。", parent=dlg)
                return
            # Members the host has never seen (e.g. a manually entered rank):
            # their coordinates are unknown, so the geometry cannot be
            # checked for them — say so instead of silently proceeding.
            unknown = [r for r in roster if r not in known_ranks]
            if unknown:
                if not messagebox.askyesno("开始组网",
                        "以下成员上位机没有发现，坐标未知：\n\n" +
                        "\n".join(f"  R{r}" for r in unknown) +
                        "\n\n无法校验它们的几何布局，仍然继续组网吗？", parent=dlg):
                    return
            # ── geometry self-check ──────────────────────────────────────
            warns = _geom_warnings([(r, coords[r][0], coords[r][1])
                                    for r in roster if r in coords])
            if warns:
                if not messagebox.askyesno("组网几何检查",
                        "组网名单的几何布局有问题：\n\n" +
                        "\n".join("  • " + w for w in warns) +
                        "\n\n仍然继续组网吗？", parent=dlg):
                    return
            # ── P1-2: read the coordinates back FROM THE ANCHORS ────────
            # The coordinate lives on the anchor — and only in its RAM, so
            # it is gone after a reboot.  The host's own copy may therefore
            # be stale, and the solve would quietly use the wrong (or zero)
            # coordinate.  Ask the anchors themselves before starting.
            #
            # R7-C: the anchor now keeps its coordinate in its own flash,
            # so this is the normal case again — but an anchor whose flash
            # store is empty (or broken) still says "I have no
            # coordinate", and the host's copy is the second layer that
            # puts it back.  That happens BEFORE the read-back, so the
            # read-back then proves that the write landed.
            fill = coord_fill_targets(S.devices, roster,
                                       getattr(S, "_coord_fill_done", None))
            if fill:
                done = set(getattr(S, "_coord_fill_done", set()))
                done |= set(fill.keys())
                S._coord_fill_done = done
                ok_btn.config(state="disabled", text="补写坐标中...")
                S._coord_batch_cb = lambda acked, rejected: _after_coord_fill(
                    acked, rejected, fill, roster, root_rank)
                set_status(f"正在向 {len(fill)} 个没有坐标的基站补写坐标…", "info")
                coord_batch_write(fill)
                return
            _run_coord_check(roster, root_rank)
        # R7-B: a coordinate conflict blocks the formation altogether.  The
        # gateway's table and the beacon's own coordinate disagree, so the
        # solve would run against a coordinate nobody can vouch for — and
        # there must be no path that forms the network anyway.
        if conflict_anchors:
            ok_btn = tk.Button(bf, text="⚠ 存在坐标冲突", bg=C["border"],
                               fg=C["red"], font=("Segoe UI", 11, "bold"),
                               bd=0, relief="flat", padx=22, pady=7,
                               state="disabled")
        else:
            ok_btn = tk.Button(bf, text="✓ 开始组网", bg=C["green"], fg="#ffffff",
                               font=("Segoe UI", 11, "bold"), bd=0, relief="flat",
                               padx=22, pady=7, cursor="hand2",
                               activebackground="#218b21",
                               command=_do_netstart)
        ok_btn.pack(side=tk.RIGHT, padx=6)

    netstart_btn = tk.Button(net_row, text="开始组网", bg=C["card"], fg=C["text"],
                             font=("Segoe UI", 10), bd=1, relief="solid",
                             padx=14, pady=3, cursor="hand2",
                             command=_open_netstart_dialog,
                             state="normal" if connected else "disabled")
    netstart_btn.pack(side=tk.RIGHT, padx=(0, 6), pady=8)

    # --- Uniform Z write (all online anchors) ---
    z_row = tk.Frame(inner, bg=C["surface"], bd=0, relief="flat",
                     highlightthickness=1, highlightbackground=C["border"])
    z_row.pack(fill=tk.X, pady=3)
    tk.Label(z_row, text="  统一写Z", bg=C["surface"], fg=C["accent"],
             font=("Consolas", 11, "bold")).pack(side=tk.LEFT, padx=12, pady=8)
    z_var = tk.StringVar(value="0.00")
    tk.Entry(z_row, textvariable=z_var, bg=C["bg"], fg=C["text"],
             font=("Consolas", 11), relief="solid", bd=1, width=8,
             justify="right", insertbackground=C["text"]).pack(side=tk.LEFT, padx=6)
    tk.Label(z_row, text="米 → 所有在线基站", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=2)
    def _write_uniform_z():
        if not (S.ser and S.ser.is_open):
            set_status("未连接", "warning"); return
        # P1-1: same lock as the single-anchor coordinate dialog.
        if net_running():
            messagebox.showwarning("网络运行中，不能修改坐标",
                "组网运行期间不能修改基站坐标。\n\n"
                "请先停止组网，再统一写 Z。", parent=root)
            return
        try:
            z = float(z_var.get())
        except ValueError:
            messagebox.showerror("无效输入", "Z 值必须为数字。")
            return
        targets = []
        for uid, d in S.devices.items():
            if d.get("type") == "ANCHOR" and d.get("online"):
                ax, ay = d.get("ax"), d.get("ay")
                if ax is None or ay is None:
                    continue
                targets.append((uid, ax, ay))
        if not targets:
            messagebox.showwarning("统一写入Z", "没有在线且已设置 X/Y 的基站。\n\n请先逐个写入各基站的 X/Y 坐标。")
            return
        for uid, ax, ay in targets:
            if not _coord_range_ok(ax, ay, z):
                messagebox.showerror("统一写入Z",
                    f"基站 {get_label(uid)} ({uid}) 的坐标 "
                    f"({ax}, {ay}, {z}) 超出有效范围（±{COORD_ABS_MAX_M} m），未下发。")
                return
            # P5-1: the X/Y are NOT changed here, so a coincidence already
            # exists and is not this write's fault — it is only REPORTED
            # (blocking here would leave the site without a height at all).
            _reason, _detail, _warns = _coord_sanity(
                (ax, ay, z), _coord_others(exclude_uid=uid))
            if _reason:
                set_status(f"注意：基站 {get_label(uid)} {_detail}", "warning")
            for _w in _warns:
                set_status(f"注意：基站 {get_label(uid)} {_w}", "warning")
            send_cmd(f"AT+COORD={uid},{ax:.2f},{ay:.2f},{z:.2f}")
            S.devices[uid]["az"] = z
            S.anchor_coords[uid] = (ax, ay, z)
        save_anchor_config()
        set_status(f"已向 {len(targets)} 个在线基站写入 Z = {z:.2f} m", "success")
        S._dirty = True; refresh_lists()
    tk.Button(z_row, text="写入", bg=C["card"], fg=C["text"],
              font=("Segoe UI", 10), bd=1, relief="solid",
              padx=14, pady=3, cursor="hand2",
              activebackground=C["accent"], activeforeground="#ffffff",
              command=_write_uniform_z,
              state="normal" if connected else "disabled").pack(side=tk.RIGHT, padx=12, pady=8)

    # --- Start TDOA ---
    start_row = tk.Frame(inner, bg=C["surface"], bd=0, relief="flat",
                         highlightthickness=1, highlightbackground=C["green"])
    start_row.pack(fill=tk.X, pady=3)
    tk.Label(start_row, text="  AT+START", bg=C["surface"], fg="#28a745",
             font=("Consolas", 11, "bold")).pack(side=tk.LEFT, padx=12, pady=8)
    tk.Label(start_row, text="启动 TDOA 定位", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 10)).pack(side=tk.LEFT, padx=8)
    def _do_start():
        if not (S.ser and S.ser.is_open):
            set_status("未连接", "warning"); return
        send_cmd("AT+START")
        set_status("已发送 AT+START — 等待 Master 启动 TDOA...", "info")
        messagebox.showinfo("启动 TDOA",
            "已发送启动命令。\n\nMaster 将退出配置模式，开始发送信标。\nTag 将开始定位。",
            parent=root)
    def _do_stop():
        if not (S.ser and S.ser.is_open):
            set_status("未连接", "warning"); return
        send_cmd("AT+STOP")
        # The grid is down: drop the roster and the per-anchor state, so the
        # coordinate lock is released and the map stops showing the network.
        S.net_roster = []
        S.net_missing_ranks = set()
        S.net_ack_missing_ranks = set()
        S.net_root_rank = 0
        _net_recheck_stop()
        for d in S.devices.values():
            d.pop("net_state", None)
            d.pop("net_dropped", None)
        S._dirty = True
        refresh_lists()
        set_status("已发送 AT+STOP — Master 返回配置模式", "info")
    tk.Button(start_row, text="⏹ 停止", bg="#dc3545", fg="#ffffff",
              font=("Segoe UI", 10, "bold"), bd=1, relief="solid",
              padx=14, pady=3, cursor="hand2",
              activebackground="#c82333", activeforeground="#ffffff",
              command=_do_stop,
              state="normal" if connected else "disabled").pack(side=tk.RIGHT, padx=4, pady=8)
    tk.Button(start_row, text="▶ 启动", bg="#28a745", fg="#ffffff",
              font=("Segoe UI", 10, "bold"), bd=1, relief="solid",
              padx=14, pady=3, cursor="hand2",
              activebackground="#218838", activeforeground="#ffffff",
              command=_do_start,
              state="normal" if connected else "disabled").pack(side=tk.RIGHT, padx=12, pady=8)

    # --- Tag update rate ---
    rate_row = tk.Frame(inner, bg=C["surface"], bd=0, relief="flat",
                        highlightthickness=1, highlightbackground=C["border"])
    rate_row.pack(fill=tk.X, pady=3)

    tk.Label(rate_row, text="  AT+RATE", bg=C["surface"], fg=C["accent"],
             font=("Consolas", 11, "bold")).pack(side=tk.LEFT, padx=12, pady=8)
    tk.Label(rate_row, text="设置标签更新频率", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 10)).pack(side=tk.LEFT, padx=8)

    RATE_PRESETS = {"1 Hz": 1000, "2 Hz": 500, "5 Hz": 200, "10 Hz": 100, "20 Hz": 50, "50 Hz": 20}
    rate_var = tk.StringVar(value="10 Hz")
    rate_combo = ttk.Combobox(rate_row, textvariable=rate_var,
                              values=list(RATE_PRESETS.keys()), state="readonly",
                              width=8, font=("Segoe UI", 10))
    rate_combo.pack(side=tk.LEFT, padx=6, pady=8)

    rate_btn = tk.Button(rate_row, text="发送", bg=C["card"], fg=C["text"],
                         font=("Segoe UI", 10), bd=1, relief="solid",
                         padx=14, pady=3, cursor="hand2",
                         activebackground=C["accent"], activeforeground="#ffffff",
                         state=btn_state)
    def _rate_handler(_btn=rate_btn):
        if not (S.ser and S.ser.is_open):
            set_status("未连接 — 请先连接串口", "warning")
            return
        sel = rate_var.get()
        ms = RATE_PRESETS.get(sel, 100)
        cmd = f"AT+RATE={ms}"
        if not send_cmd(cmd):
            set_status("命令发送失败 — 串口错误", "error")
            return
        _btn.config(text="⏳ 等待中", bg="#e6a800", fg="#1f2328", state="disabled")
        S._rate_pending = True
        S._rate_ms = ms
        S._rate_sel = sel
        S._rate_btn = _btn
        set_status(f"已发送 AT+RATE={ms} ({sel}) — 等待响应...", "info")
        def _rate_timeout():
            if getattr(S, "_rate_pending", False):
                S._rate_pending = False
                if hasattr(S, "_rate_btn") and S._rate_btn:
                    S._rate_btn.config(text="发送", bg=C["card"], fg=C["text"], state="normal")
                    S._rate_btn = None
                messagebox.showwarning("AT+RATE 结果", f"无响应 — 网关可能离线或忙碌")
        S._rate_timeout_id = root.after(3500, _rate_timeout)
    rate_btn.config(command=_rate_handler)
    rate_btn.pack(side=tk.RIGHT, padx=12, pady=8)

    # Batch OTA
    tk.Label(inner, text="批量固件升级", bg=C["bg"], fg=C["text"],
             font=("Segoe UI", 14, "bold")).pack(anchor="w", pady=(24, 10))

    batch_row = tk.Frame(inner, bg=C["bg"])
    batch_row.pack(fill=tk.X, pady=(0, 4))

    anchor_cnt = sum(1 for d in S.devices.values()
                     if d.get("type") == "ANCHOR" and d.get("online"))
    tag_cnt = sum(1 for d in S.devices.values()
                  if d.get("type") == "TAG" and d.get("online"))

    tk.Button(batch_row, text=f"⬆ 批量升级基站  ({anchor_cnt} online)",
              bg=C["surface"], fg=C["text"], font=("Segoe UI", 10),
              bd=1, relief="solid", padx=14, pady=8, cursor="hand2",
              activebackground=C["accent"], activeforeground="#ffffff",
              command=lambda: open_batch_ota_dialog("ANCHOR")).pack(
              side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))

    tk.Button(batch_row, text=f"⬆ 批量升级标签  ({tag_cnt} online)",
              bg=C["surface"], fg=C["text"], font=("Segoe UI", 10),
              bd=1, relief="solid", padx=14, pady=8, cursor="hand2",
              activebackground=C["accent"], activeforeground="#ffffff",
              command=lambda: open_batch_ota_dialog("TAG")).pack(
              side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 0))

    # Display toggles — large toggle buttons
    tk.Label(inner, text="显示", bg=C["bg"], fg=C["text"],
             font=("Segoe UI", 14, "bold")).pack(anchor="w", pady=(18, 10))

    for key, label in [("show_grid", "网格"), ("show_trails", "轨迹"),
                        ("show_labels", "标签"), ("show_links", "连线")]:
        row = tk.Frame(inner, bg=C["surface"], bd=0, relief="flat",
                       highlightthickness=1, highlightbackground=C["border"])
        row.pack(fill=tk.X, pady=3)
        tk.Label(row, text=f"  {label}", bg=C["surface"], fg=C["text"],
                 font=("Segoe UI", 11), width=14, anchor="w").pack(side=tk.LEFT, padx=12, pady=10)

        # Toggle button instead of tiny checkbox
        def make_toggle(k=key):
            on = getattr(S, k)
            return tk.Button(row, text="◉  ON" if on else "○  OFF",
                bg=C["green"] if on else C["border"], fg="#ffffff" if on else C["muted"],
                font=("Segoe UI", 10, "bold"), bd=0, relief="flat",
                padx=16, pady=5, cursor="hand2",
                activebackground=C["green"] if not on else C["border"],
                activeforeground="#ffffff" if not on else C["muted"],
                command=lambda k=k: toggle_display(k))
        btn = make_toggle()
        btn.pack(side=tk.RIGHT, padx=12, pady=8)
        # Store reference for updates
        if not hasattr(S, "_toggle_btns"):
            S._toggle_btns = {}
        S._toggle_btns[key] = (row, btn)

    def toggle_display(k):
        new_val = not getattr(S, k)
        setattr(S, k, new_val)
        # Update button in-place — no rebuild needed
        if hasattr(S, "_toggle_btns") and k in S._toggle_btns:
            row, btn = S._toggle_btns[k]
            if new_val:
                btn.config(text="◉  ON", bg=C["green"], fg="#ffffff",
                          activebackground=C["border"], activeforeground=C["muted"])
            else:
                btn.config(text="○  OFF", bg=C["border"], fg=C["muted"],
                          activebackground=C["green"], activeforeground="#ffffff")

    # Clear tag trails
    def clear_trails():
        n = 0
        for uid, d in S.devices.items():
            if d.get("type") == "TAG" and d.get("trail"):
                d["trail"] = []
                n += 1
        set_status(f"已清除 {n} 个标签的轨迹" if n else "当前没有标签轨迹", "info")

    tk.Button(inner, text="🗑 清除标签轨迹",
              bg=C["surface"], fg=C["text"], font=("Segoe UI", 10),
              bd=1, relief="solid", padx=14, pady=8, cursor="hand2",
              activebackground=C["accent"], activeforeground="#ffffff",
              command=clear_trails).pack(fill=tk.X, pady=(14, 0))

def refresh_lists(force_rebuild=False):
    search = S._search_var.get().lower() if hasattr(S, "_search_var") else ""

    def sort_key(item):
        uid, d = item
        dtype = d.get("type", "")
        return (not d.get("online"),
                0 if dtype == "GATEWAY" else 1 if dtype == "ANCHOR" else 2,
                uid)

    items = sorted(((k, v) for k, v in S.devices.items()
                    if not search or search in k.lower() or search in v.get("type","").lower()),
                   key=sort_key)

    online_cnt = sum(1 for _, d in items if d.get("online"))
    offline_cnt = len(items) - online_cnt
    # R4-1: the stale devices are counted separately — they are still
    # "online" in the 15 s sense, but their beacons have stopped.
    stale_cnt = sum(1 for _, d in items if dev_link_state(d) == 1)
    S._count_label.config(
        text=f"● {online_cnt} 在线  ◐ {stale_cnt} 陈旧  ○ {offline_cnt} 离线")

    visible_uids = tuple(uid for uid, _ in items)
    prev_uids = getattr(S, "_prev_visible_uids", ())
    dirty = getattr(S, "_dirty", True)

    if not force_rebuild and not dirty and visible_uids == prev_uids:
        return

    S._prev_visible_uids = visible_uids
    S._dirty = False

    for w in S._card_container.winfo_children():
        w.destroy()

    online_items = [(u, d) for u, d in items if d.get("online")]
    offline_items = [(u, d) for u, d in items if not d.get("online")]

    def render_card(uid, d, is_offline=False):
        online = d.get("online", False)
        dtype = d.get("type", "?")
        is_tag = dtype == "TAG"
        is_gw  = dtype == "GATEWAY"

        border_color = C["red"] if is_offline else C["border"]
        card_bg = "#fafafa" if is_offline else C["card"]

        card = tk.Frame(S._card_container, bg=card_bg,
                        highlightthickness=1, highlightbackground=border_color)
        card.pack(fill=tk.X, padx=8, pady=2)

        top = tk.Frame(card, bg=card_bg)
        top.pack(fill=tk.X, padx=8, pady=(6, 2))

        dot_color = C["green"] if online else C["red"]
        # R4-1: three states, not two.  A link that died a moment ago must
        # not look the same as one that died a quarter of a minute ago —
        # that difference is the whole point of the second level.
        lstate = dev_link_state(d)
        if lstate == 1:
            dot_color = C["yellow"]
        dot = tk.Canvas(top, width=8, height=8, bg=card_bg, highlightthickness=0)
        dot.create_oval(0, 0, 8, 8, fill=dot_color, outline="")
        dot.pack(side=tk.LEFT, padx=(0, 6))

        label_color = C["green"] if online else C["red"]
        label = get_label(uid)
        fw = d.get("fw_ver", "")
        if fw:
            label = f"{label} ({fw})"
        tk.Label(top, text=label, bg=card_bg, fg=label_color,
                 font=("Consolas", 11, "bold")).pack(side=tk.LEFT)

        if is_gw:
            badge_bg, badge_fg = C["green"], "#ffffff"
        elif is_tag:
            badge_bg, badge_fg = "#e6a800", "#1f2328"
        else:
            badge_bg, badge_fg = C["anchor"], "#ffffff"
        tk.Label(top, text=f" {dtype} ", bg=badge_bg, fg=badge_fg,
                 font=("Segoe UI", 8, "bold"), padx=4).pack(side=tk.LEFT, padx=8)

        if uid == S.selected_uid:
            tk.Label(top, text="◀", bg=card_bg, fg=C["accent"],
                     font=("Segoe UI", 10)).pack(side=tk.RIGHT)

        info = ""
        if is_gw:
            info = "● 在线" if online else "○ 离线"
            if lstate == 1:
                info = "◐ 陈旧"
        elif dtype == "ANCHOR":
            rank = d.get("rank", 0)
            info = f"R={rank:02d}  "
            if d.get("ax") is not None:
                info += f"({d['ax']:.2f}, {d['ay']:.2f}, {d['az']:.2f})m  ✓已设坐标"
            else:
                info += "⚠ 未设坐标"
            # P1-1: an anchor that did not join the network must be visible
            # as such — it must not be used in the TDOA solve.
            if rank in (getattr(S, "net_missing_ranks", None) or set()):
                info += "  ⚠ 未加入网络"
            elif d.get("pending"):
                info += "  ○ 待确认"
            else:
                # P1-7: show where the anchor stands in the network.
                st = anchor_net_state(d)
                if st == "root":
                    info += "  ● Root"
                elif st == "run":
                    info += "  ● 在网"
                elif st == "wait":
                    info += "  ○ 等待确认"
                elif st == "idle":
                    # D: online, but it belongs to no network at all
                    info += "  ○ 未组网"
                elif st == "lost":
                    # P1-5: it was on the grid and fell off it
                    info += "  ⚠ 掉线"
            # R4-1: the LINK state, which is a different question from the
            # network state: the anchor can still be on the grid while its
            # beacons have already stopped arriving.
            if lstate == 1:
                info += "  ◐ 陈旧"
            if d.get("rank_collision"):
                info += "  ⚠ rank冲突"
            # M5: the zone and the slot the anchor is on.  The zone is what
            # the tag buckets on, and the slot is its place in the zone's
            # time axis.
            zn = d.get("zone")
            if zn is not None and zn != 255:
                info += f"  区{zn}"
                sl = d.get("slot")
                if sl is not None and sl != 255:
                    info += f"/槽{sl}"
            elif d.get("slot") not in (None, 255):
                info += f"  槽{d.get('slot')}"
        elif d.get("x") is not None:
            info = f"{d['x']:.2f}  {d['y']:.2f}  Q:{d.get('q','?')}"
            # P4-2: the frame right after a zone switch is smoothed and
            # marked — the position is a blend of two coordinate systems,
            # so it is not yet a position the tag was ever at.
            if d.get("low_conf"):
                info += "  ⚠ 跨区低置信"
        else:
            info = "—"
        tk.Label(card, text=info, bg=card_bg, fg=C["muted"],
                 font=("Consolas", 8)).pack(anchor="w", padx=8, pady=(0, 4))

        # Actions only for online non-gateway devices
        if not is_offline and not is_gw:
            act = tk.Frame(card, bg=card_bg)
            act.pack(fill=tk.X, padx=6, pady=(0, 6))

            tk.Button(act, text="📍", bg=C["surface"], fg=C["text"],
                      font=("Segoe UI", 10), bd=0, relief="flat", cursor="hand2",
                      activebackground=C["accent"],
                      command=lambda u=uid: select_device(u)).pack(side=tk.LEFT, padx=1)

            is_master = (uid == "0000")  # Master blinks LED on power-up, no Find needed
            if not is_master and not is_tag:
                find_on = uid in S.find_states and S.find_states[uid]
                find_bg = C["green"] if find_on else C["surface"]
                find_text = "◉ 寻找" if find_on else "○ 寻找"
                tk.Button(act, text=find_text, bg=find_bg, fg=C["text"],
                          font=("Segoe UI", 9), bd=0, relief="flat", cursor="hand2",
                          activebackground=C["green"],
                          command=lambda u=uid: toggle_find(u)).pack(side=tk.LEFT, padx=1)

            if not is_tag:
                tk.Button(act, text="⚙ 坐标", bg=C["surface"], fg=C["text"],
                          font=("Segoe UI", 9), bd=0, relief="flat", cursor="hand2",
                          activebackground=C["accent"],
                          command=lambda u=uid: open_coord_dialog(u)).pack(side=tk.LEFT, padx=1)

            tk.Button(act, text="⬆ OTA", bg=C["surface"], fg=C["text"],
                      font=("Segoe UI", 8), bd=0, relief="flat", cursor="hand2",
                      activebackground=C["orange"],
                      command=lambda u=uid: open_ota_dialog(u)).pack(side=tk.RIGHT, padx=1)

    for uid, d in online_items:
        render_card(uid, d, is_offline=False)

    if offline_items:
        sep = tk.Frame(S._card_container, bg=C["bg"])
        sep.pack(fill=tk.X, padx=8, pady=(10, 4))
        tk.Label(sep, text=f"──  离线设备 ({len(offline_items)})  ──",
                 bg=C["bg"], fg=C["red"], font=("Segoe UI", 8, "bold")).pack()

        for uid, d in offline_items:
            render_card(uid, d, is_offline=True)

    # M5: the zone panel shows the anchors too — its member list has to
    # follow the device list.
    refresh_zone_panel()
    # P5-3: the parameter indicator counts the anchors with a coordinate,
    # so it has to follow the device list too.
    update_sync_labels()

def select_device(uid):
    S.selected_uid = uid
    refresh_lists(force_rebuild=True)
    d = S.devices.get(uid, {})
    x, y = get_anchor_xy(d)
    S.ox = x if x is not None else 0
    S.oy = y if y is not None else 0
    show_info(uid)

def toggle_find(uid):
    """Momentary trigger — anchor auto-stops blinking after 5s."""
    send_cmd(f"AT+FIND={uid},1")
    set_status(f"已发送寻找命令 → {uid}", "info")

# ══════════════════════════════════════════════
#  Coord Dialog
# ══════════════════════════════════════════════
def open_coord_dialog(uid):
    d = S.devices.get(uid, {})
    # P1-1: no coordinate edits while the network is running.
    if net_running():
        messagebox.showwarning("网络运行中，不能修改坐标",
            "组网运行期间不能修改基站坐标。\n\n"
            "标签按栅格槽位补偿每一帧信标，运行中改动坐标会让解算结果\n"
            "整体漂移，而且从界面上看不出来。\n\n"
            "请先停止组网，再修改坐标。", parent=root)
        return
    DW, DH = 460, 460
    dialog = tk.Toplevel(root)
    dialog.title(f"基站坐标 — {uid}")
    dialog.configure(bg=C["bg"])
    dialog.transient(root)
    dialog.grab_set()
    dialog.resizable(False, False)

    # ── Header ──
    hdr = tk.Frame(dialog, bg=C["accent"], height=56)
    hdr.pack(fill=tk.X)
    hdr.grid_propagate(False)
    label = get_label(uid)
    header_text = f"  ▲  {label}" + (f"  ({uid})" if label != uid else "")
    tk.Label(hdr, text=header_text, bg=C["accent"], fg="#ffffff",
             font=("Segoe UI", 14, "bold")).pack(side=tk.LEFT, padx=18, pady=14)
    online = d.get("online", False)
    status_text = "● 在线" if online else "○ 离线"
    status_color = "#a5d6ff" if online else "#c8daf5"
    tk.Label(hdr, text=f"{status_text}  ", bg=C["accent"], fg=status_color,
             font=("Segoe UI", 9)).pack(side=tk.RIGHT, padx=18, pady=14)

    # ── Body ──
    body = tk.Frame(dialog, bg=C["bg"])
    body.pack(fill=tk.BOTH, expand=True, padx=16, pady=(14, 6))

    # Current position info
    cur_ax = d.get("ax")
    if cur_ax is not None:
        cur_text = f"当前位置:  ({cur_ax:.2f},  {d.get('ay',0):.2f},  {d.get('az',0):.2f})  m"
    else:
        cur_text = "未设置位置 — 请在下方输入坐标"
    tk.Label(body, text=cur_text, bg=C["bg"], fg=C["muted"],
             font=("Segoe UI", 8)).pack(anchor="w", pady=(0, 10))

    # Coordinate card
    card = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                    highlightbackground=C["border"])
    card.pack(fill=tk.X)

    tk.Label(card, text="  设置位置 (米)", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 8, "bold")).pack(anchor="w", padx=14, pady=(12, 10))

    entries = {}
    for label, key, clr in [("X", "ax", "#cf222e"), ("Y", "ay", "#1a7f37"), ("Z", "az", "#0969da")]:
        row = tk.Frame(card, bg=C["surface"])
        row.pack(fill=tk.X, padx=14, pady=6)

        # Colored axis label
        tk.Label(row, text=f"●", bg=C["surface"], fg=clr,
                 font=("Segoe UI", 8)).pack(side=tk.LEFT, padx=(0, 4))
        tk.Label(row, text=label, bg=C["surface"], fg=C["text"],
                 font=("Segoe UI", 13, "bold"), width=2, anchor="w").pack(side=tk.LEFT)

        v = tk.StringVar(value=f"{d.get(key, 0):.2f}")
        e = tk.Entry(row, textvariable=v, bg=C["bg"], fg=C["text"],
            font=("Consolas", 14), relief="solid", bd=1, width=14,
            justify="right", insertbackground=C["text"])
        e.pack(side=tk.RIGHT, padx=(0, 4))
        tk.Label(row, text="m", bg=C["surface"], fg=C["muted"],
                 font=("Segoe UI", 10)).pack(side=tk.RIGHT)
        e.select_range(0, tk.END)
        if key == "ax":
            e.focus_set()
        entries[key] = v

    # ── Buttons ──
    bf = tk.Frame(dialog, bg=C["bg"])
    bf.pack(fill=tk.X, padx=16, pady=(8, 16))

    tk.Button(bf, text="取消", bg=C["bg"], fg=C["muted"],
              font=("Segoe UI", 10), bd=1, relief="solid",
              padx=20, pady=6, cursor="hand2",
              activebackground=C["border"],
              command=dialog.destroy).pack(side=tk.LEFT)

    def save():
        try:
            x = float(entries["ax"].get())
            y = float(entries["ay"].get())
            z = float(entries["az"].get())
        except ValueError:
            messagebox.showerror("无效输入", "坐标必须为数字值。", parent=dialog)
            return
        if not _coord_range_ok(x, y, z):
            messagebox.showerror("无效输入",
                f"坐标 ({x}, {y}, {z}) 超出有效范围（±{COORD_ABS_MAX_M} m）。",
                parent=dialog)
            return
        # P5-1: the plausibility of the position next to the anchors
        # around it.  A coincidence is refused outright; a strange
        # spacing is confirmed with the operator (it may be deliberate).
        _reason, _detail, _warns = _coord_sanity(
            (x, y, z), _coord_others(exclude_uid=uid))
        if _reason:
            messagebox.showerror(
                "坐标不合理",
                f"这个位置不能写：{_detail}。\n\n"
                "两个基站站在同一个位置上，会让它们之间的 TDOA 失去意义，"
                "整个区的解算都会受影响。",
                parent=dialog)
            return
        if _warns:
            try:
                if not messagebox.askyesno(
                        "坐标布局可疑",
                        "这个位置和周围的基站不太搭：\n\n" +
                        "\n".join("  " + w for w in _warns) +
                        "\n\n仍然写入吗？", parent=dialog):
                    return
            except Exception:
                return
        if not send_cmd(f"AT+COORD={uid},{x:.2f},{y:.2f},{z:.2f}"):
            messagebox.showerror("发送失败", "串口未连接或写入错误。", parent=dialog)
            return
        d["ax"] = x; d["ay"] = y; d["az"] = z
        S.anchor_coords[uid] = (x, y, z)
        save_anchor_config()
        dialog.destroy()
        set_status(f"坐标已发送 → {uid}  等待网关确认...", "info")
        # Set 3s timeout for gateway +COORD response
        S._coord_pending = uid
        S._coord_x, S._coord_y, S._coord_z = x, y, z
        def _coord_timeout():
            if getattr(S, "_coord_pending", None) == uid:
                S._coord_pending = None
                messagebox.showwarning("坐标写入超时",
                    f"基站 {get_label(uid)} ({uid})\n\n"
                    "网关未回复确认。\n可能原因:\n"
                    "  • 网关忙碌中\n"
                    "  • 串口通信异常\n"
                    "  • 基站不在线",
                    parent=root)
        S._coord_timeout_id = root.after(3000, _coord_timeout)
        S._dirty = True; refresh_lists()

    tk.Button(bf, text="保存并发送", bg=C["accent"], fg="#ffffff",
              font=("Segoe UI", 10, "bold"), bd=0, relief="flat",
              padx=20, pady=6, cursor="hand2",
              activebackground="#218bff",
              command=save).pack(side=tk.RIGHT)

    dialog.bind("<Return>", lambda e: save())
    dialog.bind("<Escape>", lambda e: dialog.destroy())

    # Size after all widgets packed — use req size with min floor
    dialog.update_idletasks()
    rw_d, rh_d = dialog.winfo_reqwidth(), dialog.winfo_reqheight()
    w = max(DW, rw_d + 20)
    h = max(DH, rh_d + 20)
    rx, ry = root.winfo_rootx(), root.winfo_rooty()
    rw, rh = root.winfo_width(), root.winfo_height()
    dialog.geometry(f"{w}x{h}+{rx+(rw-w)//2}+{ry+(rh-h)//2}")

# ══════════════════════════════════════════════
#  OTA Dialog
# ══════════════════════════════════════════════
def open_ota_dialog(uid):
    d = S.devices.get(uid, {})
    label = get_label(uid)
    dtype = d.get("type", "?")
    DW, DH = 460, 380
    dialog = tk.Toplevel(root)
    dialog.title(f"固件升级 — {label}")
    dialog.configure(bg=C["bg"])
    dialog.transient(root)
    dialog.grab_set()
    dialog.resizable(False, False)

    # ── Header ──
    hdr = tk.Frame(dialog, bg=C["accent"], height=56)
    hdr.pack(fill=tk.X)
    hdr.grid_propagate(False)
    tk.Label(hdr, text=f"  ⬆  固件升级", bg=C["accent"], fg="#ffffff",
             font=("Segoe UI", 14, "bold")).pack(side=tk.LEFT, padx=18, pady=14)
    tk.Label(hdr, text=f"{label}  ", bg=C["accent"], fg="#a5d6ff",
             font=("Segoe UI", 11, "bold")).pack(side=tk.RIGHT, padx=18, pady=14)

    # ── Body ──
    body = tk.Frame(dialog, bg=C["bg"])
    body.pack(fill=tk.BOTH, expand=True, padx=16, pady=(14, 6))

    # Device info
    info_card = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                         highlightbackground=C["border"])
    info_card.pack(fill=tk.X, pady=(0, 10))

    tk.Label(info_card, text=f"  设备:  {label}  ({uid})   |   类型:  {dtype}",
             bg=C["surface"], fg=C["text"],
             font=("Segoe UI", 10)).pack(anchor="w", padx=12, pady=(8, 0))

    fw_label_text = f"  固件版本:  {S.devices.get(uid, {}).get('fw_ver', '未知')}"
    fw_ver_label = tk.Label(info_card, text=fw_label_text,
                            bg=C["surface"], fg=C["accent"],
                            font=("Segoe UI", 9))
    fw_ver_label.pack(anchor="w", padx=12, pady=(0, 8))

    # Firmware file selection
    file_frame = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                          highlightbackground=C["border"])
    file_frame.pack(fill=tk.X, pady=(0, 10))

    fw_path_var = tk.StringVar()
    fw_size_var = tk.StringVar(value="未选择文件")

    tk.Label(file_frame, text="  固件文件", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 8, "bold")).pack(anchor="w", padx=12, pady=(10, 2))

    def select_file():
        from tkinter import filedialog
        path = filedialog.askopenfilename(
            title="选择固件文件",
            filetypes=[("二进制文件", "*.bin"), ("所有文件", "*.*")],
            parent=dialog)
        if path:
            fw_path_var.set(path)
            size = os.path.getsize(path)
            fw_size_var.set(f"{os.path.basename(path)}   —   {size:,} bytes")
            S._ota_file_path = path

    btn_row = tk.Frame(file_frame, bg=C["surface"])
    btn_row.pack(fill=tk.X, padx=10, pady=(4, 2))
    tk.Button(btn_row, text="浏览...", bg=C["accent"], fg="#ffffff",
              font=("Segoe UI", 9, "bold"), bd=0, relief="flat",
              padx=12, pady=3, cursor="hand2",
              activebackground="#218bff",
              command=select_file).pack(side=tk.LEFT)

    tk.Label(file_frame, textvariable=fw_size_var, bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(anchor="w", padx=14, pady=(0, 8))

    # Progress
    prog_card = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                         highlightbackground=C["border"])
    prog_card.pack(fill=tk.X, pady=(0, 10))

    tk.Label(prog_card, text="  进度", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 8, "bold")).pack(anchor="w", padx=12, pady=(10, 2))

    progress_var = tk.IntVar(value=0)
    S._ota_progress_var = progress_var
    progress_pct_var = tk.StringVar(value="0%")
    S._ota_progress_pct_var = progress_pct_var
    prog_row = tk.Frame(prog_card, bg=C["surface"])
    prog_row.pack(fill=tk.X, padx=12, pady=(2, 4))
    progress_bar = ttk.Progressbar(prog_row, variable=progress_var,
                                   maximum=100, length=360,
                                   style="green.Horizontal.TProgressbar")
    progress_bar.pack(side=tk.LEFT, fill=tk.X, expand=True)
    tk.Label(prog_row, textvariable=progress_pct_var, bg=C["surface"], fg=C["accent"],
             font=("Segoe UI", 10, "bold"), width=5, anchor="e").pack(side=tk.RIGHT, padx=(8, 0))

    status_var = tk.StringVar(value="就绪")
    S._ota_status_var = status_var
    tk.Label(prog_card, textvariable=status_var, bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(anchor="w", padx=12, pady=(0, 10))

    # ── Buttons ──
    bf = tk.Frame(dialog, bg=C["bg"])
    bf.pack(fill=tk.X, padx=16, pady=(4, 14))

    def on_close():
        if S.ota_active:
            S.ota_active = False
            _clear_ota_timeout()
            set_status("OTA 已取消", "warning")
        dialog.destroy()

    tk.Button(bf, text="关闭", bg=C["bg"], fg=C["muted"],
              font=("Segoe UI", 10), bd=1, relief="solid",
              padx=18, pady=5, cursor="hand2",
              activebackground=C["border"],
              command=on_close).pack(side=tk.LEFT)

    def start_ota():
        if S.ota_active:
            messagebox.showwarning("OTA 忙碌", "另一个 OTA 正在进行中。", parent=dialog)
            return
        path = getattr(S, "_ota_file_path", "")
        if not path or not os.path.exists(path):
            messagebox.showerror("未选择文件", "请选择固件二进制文件。", parent=dialog)
            return
        if not S.ser or not S.ser.is_open:
            messagebox.showerror("未连接", "串口未连接。", parent=dialog)
            return

        try:
            with open(path, "rb") as f:
                S.ota_data = f.read()
        except Exception as e:
            messagebox.showerror("读取错误", f"无法读取文件:\n{e}", parent=dialog)
            return

        S.ota_active = True
        S.ota_uid = uid
        S.ota_offset = 0
        S.ota_total = len(S.ota_data)
        S.ota_retry_count = 0
        progress_var.set(0)
        status_var.set(f"开始中...  {S.ota_total:,} 字节")
        S._ota_btn = start_btn
        start_btn.config(text="发送中...", state="disabled")
        set_status(f"OTA 开始 → {label}", "info")
        _reset_ota_timeout(10)  # 10s for gateway to respond with +OTA_READY
        send_cmd(f"AT+OTA_START={uid},{S.ota_total}")

    start_btn = tk.Button(bf, text="开始升级", bg=C["accent"], fg="#ffffff",
              font=("Segoe UI", 10, "bold"), bd=0, relief="flat",
              padx=18, pady=5, cursor="hand2",
              activebackground="#218bff",
              command=start_ota)
    start_btn.pack(side=tk.RIGHT)

    dialog.bind("<Escape>", lambda e: on_close())

    # Size after all packed
    dialog.update_idletasks()
    rw_d, rh_d = dialog.winfo_reqwidth(), dialog.winfo_reqheight()
    w = max(DW, rw_d + 20)
    h = max(DH, rh_d + 20)
    rx, ry = root.winfo_rootx(), root.winfo_rooty()
    rw, rh = root.winfo_width(), root.winfo_height()
    dialog.geometry(f"{w}x{h}+{rx+(rw-w)//2}+{ry+(rh-h)//2}")

# ══════════════════════════════════════════════
#  Batch OTA Dialog
# ══════════════════════════════════════════════
def open_batch_ota_dialog(dtype):
    """Batch firmware upgrade for all anchors or all tags."""
    DW, DH = 520, 520
    dialog = tk.Toplevel(root)
    dialog.title(f"批量升级 — {'基站' if dtype == 'ANCHOR' else '标签'}")
    dialog.configure(bg=C["bg"])
    dialog.transient(root)
    dialog.grab_set()
    dialog.resizable(False, False)
    S.batch_ota_dialog = dialog

    # ── Header ──
    hdr = tk.Frame(dialog, bg=C["accent"], height=56)
    hdr.pack(fill=tk.X)
    hdr.grid_propagate(False)
    dtype_cn = "基站" if dtype == "ANCHOR" else "标签"
    tk.Label(hdr, text=f"  ⬆  批量升级{dtype_cn}", bg=C["accent"], fg="#ffffff",
             font=("Segoe UI", 14, "bold")).pack(side=tk.LEFT, padx=18, pady=14)

    # ── Body ──
    body = tk.Frame(dialog, bg=C["bg"])
    body.pack(fill=tk.BOTH, expand=True, padx=16, pady=(14, 6))

    # Device list
    tk.Label(body, text=f"选择要升级的{dtype_cn}  (仅在线设备)",
             bg=C["bg"], fg=C["text"], font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(0, 6))

    list_frame = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                           highlightbackground=C["border"])
    list_frame.pack(fill=tk.BOTH, expand=True, pady=(0, 8))

    # Scrollable device list with checkboxes
    list_canvas = tk.Canvas(list_frame, bg=C["surface"], highlightthickness=0, height=150)
    list_scroll = tk.Scrollbar(list_frame, orient="vertical", command=list_canvas.yview)
    list_inner = tk.Frame(list_canvas, bg=C["surface"])
    list_inner.bind("<Configure>",
        lambda e: list_canvas.configure(scrollregion=list_canvas.bbox("all")))
    list_win = list_canvas.create_window((0, 0), window=list_inner, anchor="nw")
    list_canvas.configure(yscrollcommand=list_scroll.set)

    def on_list_resize(e):
        list_canvas.itemconfig(list_win, width=e.width)
    list_canvas.bind("<Configure>", on_list_resize)

    list_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
    list_scroll.pack(side=tk.RIGHT, fill=tk.Y)

    # Mouse wheel
    def on_list_wheel(e):
        list_canvas.yview_scroll(int(-1 * (e.delta / 120)), "units")
    list_canvas.bind("<Enter>", lambda e: list_canvas.bind_all("<MouseWheel>", on_list_wheel))
    list_canvas.bind("<Leave>", lambda e: list_canvas.unbind_all("<MouseWheel>"))

    # Gather online devices of the given type
    device_vars = {}
    devices = [(uid, d) for uid, d in S.devices.items()
               if d.get("type") == dtype and d.get("online")]
    devices.sort(key=lambda x: x[0])

    if not devices:
        tk.Label(list_inner, text="  没有在线设备", bg=C["surface"], fg=C["muted"],
                 font=("Segoe UI", 10)).pack(anchor="w", padx=12, pady=12)

    # Store row frames and indicator labels for visual toggle
    device_rows = {}

    def toggle_device(uid, var, row, indicator):
        var.set(not var.get())
        _refresh_row_style(row, indicator, var.get())

    def _refresh_row_style(row, indicator, selected):
        if selected:
            row.configure(bg="#ebf3ff")
            indicator.configure(text="  ☑", fg=C["accent"], bg="#ebf3ff")
        else:
            row.configure(bg=C["surface"])
            indicator.configure(text="  ☐", fg=C["muted"], bg=C["surface"])

    for uid, d in devices:
        var = tk.BooleanVar(value=True)
        device_vars[uid] = var
        row = tk.Frame(list_inner, bg="#ebf3ff", cursor="hand2")
        row.pack(fill=tk.X, padx=6, pady=2)

        # Large checkbox indicator using unicode
        indicator = tk.Label(row, text="  ☑", bg="#ebf3ff", fg=C["accent"],
                             font=("Segoe UI", 16))
        indicator.pack(side=tk.LEFT, padx=(4, 0), pady=3)

        label = get_label(uid)
        fw = d.get("fw_ver", "?")
        info = f"{label}     {fw}     {'锚点' if dtype == 'ANCHOR' else '标签'}"
        if dtype == "TAG":
            x, y = d.get("x"), d.get("y")
            if x is not None and y is not None:
                info += f"     ({x:.1f}, {y:.1f})"
        info_label = tk.Label(row, text=info, bg="#ebf3ff", fg=C["text"],
                              font=("Consolas", 10))
        info_label.pack(side=tk.LEFT, padx=8, pady=5)

        device_rows[uid] = (row, indicator, info_label)

        # Click entire row to toggle
        def _make_handler(_uid, _var, _row, _ind):
            return lambda e: toggle_device(_uid, _var, _row, _ind)
        for w in (row, indicator, info_label):
            w.bind("<Button-1>", _make_handler(uid, var, row, indicator))

        # Hover effect (only when not selected)
        def _make_enter(_row, _ind, _info, _var):
            def _on_enter(e):
                if not _var.get():
                    _row.configure(bg="#f0f4f8")
                    _ind.configure(bg="#f0f4f8")
                    _info.configure(bg="#f0f4f8")
            return _on_enter

        def _make_leave(_row, _ind, _info, _var):
            def _on_leave(e):
                if not _var.get():
                    _row.configure(bg=C["surface"])
                    _ind.configure(bg=C["surface"])
                    _info.configure(bg=C["surface"])
            return _on_leave

        for w in (row, indicator, info_label):
            w.bind("<Enter>", _make_enter(row, indicator, info_label, var))
            w.bind("<Leave>", _make_leave(row, indicator, info_label, var))

    # Select All / Deselect All
    sel_bar = tk.Frame(body, bg=C["bg"])
    sel_bar.pack(fill=tk.X, pady=(0, 8))

    def select_all():
        for uid, (row, indicator, info_label) in device_rows.items():
            device_vars[uid].set(True)
            _refresh_row_style(row, indicator, True)

    def deselect_all():
        for uid, (row, indicator, info_label) in device_rows.items():
            device_vars[uid].set(False)
            _refresh_row_style(row, indicator, False)

    tk.Button(sel_bar, text="全选", bg=C["surface"], fg=C["text"],
              font=("Segoe UI", 9), bd=1, relief="solid", padx=10, pady=2,
              cursor="hand2", command=select_all).pack(side=tk.LEFT, padx=2)
    tk.Button(sel_bar, text="取消全选", bg=C["surface"], fg=C["text"],
              font=("Segoe UI", 9), bd=1, relief="solid", padx=10, pady=2,
              cursor="hand2", command=deselect_all).pack(side=tk.LEFT, padx=2)

    sel_count_label = tk.Label(sel_bar, text="", bg=C["bg"], fg=C["muted"],
                                font=("Segoe UI", 9))
    sel_count_label.pack(side=tk.RIGHT, padx=4)

    # Firmware file selection
    file_frame = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                           highlightbackground=C["border"])
    file_frame.pack(fill=tk.X, pady=(0, 8))

    fw_size_var = tk.StringVar(value="未选择固件文件")
    S._batch_fw_size_var = fw_size_var

    tk.Label(file_frame, text="  固件文件", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 8, "bold")).pack(anchor="w", padx=12, pady=(8, 2))

    file_row = tk.Frame(file_frame, bg=C["surface"])
    file_row.pack(fill=tk.X, padx=10, pady=(0, 6))

    tk.Label(file_row, textvariable=fw_size_var, bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=4)

    def select_file():
        from tkinter import filedialog
        path = filedialog.askopenfilename(
            title="选择批量升级固件文件",
            filetypes=[("二进制文件", "*.bin"), ("所有文件", "*.*")],
            parent=dialog)
        if path:
            S.batch_ota_file_path = path
            size = os.path.getsize(path)
            fw_size_var.set(f"  {os.path.basename(path)}   —   {size:,} bytes")

    tk.Button(file_row, text="浏览...", bg=C["accent"], fg="#ffffff",
              font=("Segoe UI", 9, "bold"), bd=0, relief="flat",
              padx=12, pady=3, cursor="hand2",
              activebackground="#218bff",
              command=select_file).pack(side=tk.RIGHT, padx=4)

    # Progress
    prog_frame = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                           highlightbackground=C["border"])
    prog_frame.pack(fill=tk.X, pady=(0, 8))

    batch_status_var = tk.StringVar(value="就绪")
    S._batch_status_var = batch_status_var
    tk.Label(prog_frame, text="  进度", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 8, "bold")).pack(anchor="w", padx=12, pady=(8, 2))
    tk.Label(prog_frame, textvariable=batch_status_var, bg=C["surface"], fg=C["text"],
             font=("Segoe UI", 10)).pack(anchor="w", padx=12, pady=(0, 4))

    batch_progress_var = tk.IntVar(value=0)
    S._batch_progress_var = batch_progress_var
    batch_pct_var = tk.StringVar(value="0%")
    S._batch_progress_pct_var = batch_pct_var
    batch_row = tk.Frame(prog_frame, bg=C["surface"])
    batch_row.pack(fill=tk.X, padx=12, pady=(2, 8))
    batch_bar = ttk.Progressbar(batch_row, variable=batch_progress_var,
                                 maximum=100, length=420,
                                 style="green.Horizontal.TProgressbar")
    batch_bar.pack(side=tk.LEFT, fill=tk.X, expand=True)
    tk.Label(batch_row, textvariable=batch_pct_var, bg=C["surface"], fg=C["accent"],
             font=("Segoe UI", 10, "bold"), width=5, anchor="e").pack(side=tk.RIGHT, padx=(8, 0))

    # Log
    log_frame = tk.Frame(body, bg=C["surface"], highlightthickness=1,
                          highlightbackground=C["border"])
    log_frame.pack(fill=tk.BOTH, expand=True)

    tk.Label(log_frame, text="  升级日志", bg=C["surface"], fg=C["muted"],
             font=("Segoe UI", 8, "bold")).pack(anchor="w", padx=12, pady=(8, 2))

    log_text = tk.Text(log_frame, bg=C["bg"], fg=C["text"], font=("Consolas", 8),
                       height=5, relief="flat", bd=0, state="disabled",
                       wrap="word", padx=8, pady=4)
    log_text.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))
    S._batch_log_text = log_text

    # ── Buttons ──
    bf = tk.Frame(dialog, bg=C["bg"])
    bf.pack(fill=tk.X, padx=16, pady=(4, 14))

    def on_close():
        if S.batch_ota_active:
            S.batch_ota_active = False
            S.batch_ota_queue.clear()
            _clear_ota_timeout()
            set_status("批量升级已取消", "warning")
        S.batch_ota_dialog = None
        dialog.destroy()

    tk.Button(bf, text="关闭", bg=C["bg"], fg=C["muted"],
              font=("Segoe UI", 10), bd=1, relief="solid",
              padx=18, pady=5, cursor="hand2",
              activebackground=C["border"],
              command=on_close).pack(side=tk.LEFT)

    def start_batch():
        if S.ota_active or S.batch_ota_active:
            messagebox.showwarning("忙碌", "另一个 OTA 正在进行中。", parent=dialog)
            return

        # Collect selected devices
        selected = [uid for uid, var in device_vars.items() if var.get()]
        if not selected:
            messagebox.showerror("未选择设备", "请至少选择一个设备。", parent=dialog)
            return

        path = S.batch_ota_file_path
        if not path or not os.path.exists(path):
            messagebox.showerror("未选择文件", "请选择固件二进制文件。", parent=dialog)
            return

        if not S.ser or not S.ser.is_open:
            messagebox.showerror("未连接", "串口未连接。", parent=dialog)
            return

        try:
            with open(path, "rb") as f:
                S.ota_data = f.read()
        except Exception as e:
            messagebox.showerror("读取错误", f"无法读取文件:\n{e}", parent=dialog)
            return

        S.ota_total = len(S.ota_data)
        batch_progress_var.set(0)

        # ── Sequential unicast OTA (reliable SW-ARQ, ~15s/device) ──
        S.batch_ota_active = True
        S.batch_ota_queue = list(selected)
        S.batch_ota_results.clear()
        S._bcast_mode = False
        S.bcast_dev_count = 0

        batch_status_var.set(f"顺序升级中... {len(selected)} 个设备")
        S._batch_start_btn = start_btn
        start_btn.config(text="升级中...", state="disabled")

        # Clear log
        log_text.config(state="normal")
        log_text.delete("1.0", tk.END)
        log_text.insert(tk.END, f"  批量OTA升级 — {len(selected)} 个设备 (顺序单播)\n", "summary")
        log_text.tag_config("summary", foreground=C["accent"])
        for uid in selected:
            label = get_label(uid)
            log_text.insert(tk.END, f"    {label}  {uid}\n", "")
        log_text.see(tk.END)
        log_text.config(state="disabled")

        set_status(f"批量OTA → {len(selected)} 设备 准备中...", "info")
        _batch_ota_next()

    start_btn = tk.Button(bf, text="开始批量升级", bg=C["green"], fg="#ffffff",
              font=("Segoe UI", 10, "bold"), bd=0, relief="flat",
              padx=18, pady=5, cursor="hand2",
              activebackground="#1a7f37",
              command=start_batch)
    start_btn.pack(side=tk.RIGHT)
    S._batch_start_btn = start_btn

    # Update selection count on checkbox change
    def update_sel_count(*_):
        n = sum(1 for var in device_vars.values() if var.get())
        sel_count_label.config(text=f"已选 {n}/{len(device_vars)}  ")
    for var in device_vars.values():
        var.trace_add("write", update_sel_count)
    update_sel_count()

    dialog.bind("<Escape>", lambda e: on_close())
    dialog.protocol("WM_DELETE_WINDOW", on_close)

    # Size
    dialog.update_idletasks()
    rw_d, rh_d = dialog.winfo_reqwidth(), dialog.winfo_reqheight()
    w = max(DW, rw_d + 20)
    h = max(DH, rh_d + 20)
    rx, ry = root.winfo_rootx(), root.winfo_rooty()
    rw, rh = root.winfo_width(), root.winfo_height()
    dialog.geometry(f"{w}x{h}+{rx+(rw-w)//2}+{ry+(rh-h)//2}")

# ══════════════════════════════════════════════
#  Map
# ══════════════════════════════════════════════
def build_map(parent):
    mf = tk.Frame(parent, bg=C["bg"])
    mf.grid(row=1, column=1, sticky="nsew", padx=2, pady=4)
    mf.grid_rowconfigure(0, weight=1)
    mf.grid_columnconfigure(0, weight=1)

    canvas = tk.Canvas(mf, bg=C["bg"], highlightthickness=0, bd=0)
    canvas.grid(row=0, column=0, sticky="nsew")
    S._canvas = canvas

    # Tooltip overlay
    tip = tk.Label(mf, text="", bg=C["card"], fg=C["text"],
                   font=("Consolas", 9), padx=6, pady=2,
                   borderwidth=1, relief="solid",
                   highlightbackground=C["border"], highlightthickness=1)
    tip.place(x=0, y=0); tip.place_forget()
    S._tip = tip

    # Info card
    info = tk.Label(mf, text="", bg=C["surface"], fg=C["text"],
                    font=("Consolas", 9), padx=10, pady=6,
                    borderwidth=1, relief="solid",
                    highlightbackground=C["border"], highlightthickness=1,
                    justify=tk.LEFT, anchor="w")
    info.place(x=10, rely=1.0, y=-10, anchor="sw")
    info.place_forget()
    S._info = info

    # Legend overlay
    leg = tk.Label(mf, text="", bg=C["card"], fg=C["text"],
                   font=("Segoe UI", 8), padx=8, pady=5,
                   borderwidth=1, relief="solid",
                   highlightbackground=C["border"], highlightthickness=1,
                   justify=tk.LEFT, anchor="w")
    leg.place(x=10, y=10)
    leg.place_forget()
    S._legend = leg

    # Coordinate display overlay
    coord_disp = tk.Label(mf, text="", bg=C["card"], fg=C["muted"],
                          font=("Consolas", 8), padx=6, pady=2,
                          borderwidth=1, relief="solid",
                          highlightbackground=C["border"], highlightthickness=1)
    coord_disp.place(relx=1.0, y=10, x=-10, anchor="ne")
    coord_disp.place_forget()
    S._coord_disp = coord_disp

    # Mouse bindings
    canvas.bind("<ButtonPress-1>", on_mouse_down)
    canvas.bind("<B1-Motion>", on_mouse_drag)
    canvas.bind("<ButtonRelease-1>", on_mouse_up)
    canvas.bind("<Motion>", on_mouse_move)
    canvas.bind("<MouseWheel>", on_mouse_wheel)
    canvas.bind("<Double-Button-1>", on_dbl_click)

    # Bind mouse enter/leave for hover cursor
    canvas.bind("<Enter>", lambda e: canvas.config(cursor="crosshair" if not S.hover_uid else "hand2"))

# ══════════════════════════════════════════════
#  Map transforms
# ══════════════════════════════════════════════
def w2s(wx, wy):
    c = S._canvas
    return (c.winfo_width()/2  + (wx - S.ox) * S.scale * c.winfo_width()/S.grid_w,
            c.winfo_height()/2 - (wy - S.oy) * S.scale * c.winfo_height()/S.grid_h)

def s2w(sx, sy):
    c = S._canvas
    wx = (sx - c.winfo_width()/2)  / (S.scale * c.winfo_width()/S.grid_w) + S.ox
    wy = -(sy - c.winfo_height()/2) / (S.scale * c.winfo_height()/S.grid_h) + S.oy
    return (wx, wy)

# ══════════════════════════════════════════════
#  Mouse handlers
# ══════════════════════════════════════════════
def on_mouse_down(e):
    S.drag = True; S.dx = e.x; S.dy = e.y; S.moved = 0.0

def on_mouse_drag(e):
    if not S.drag:
        return
    dx, dy = e.x - S.dx, e.y - S.dy
    c = S._canvas
    S.ox -= dx / (S.scale * c.winfo_width() / S.grid_w)
    S.oy += dy / (S.scale * c.winfo_height() / S.grid_h)
    S.dx, S.dy = e.x, e.y
    S.moved += abs(dx) + abs(dy)

def on_mouse_up(e):
    if S.drag and S.moved < 5:
        for uid, d in S.devices.items():
            x, y = get_anchor_xy(d)
            if x is None: continue
            sx, sy = w2s(x, y)
            if math.hypot(e.x - sx, e.y - sy) < 16:
                S.selected_uid = uid; show_info(uid); refresh_lists()
                S.drag = False; return
        hide_info(); S.selected_uid = ""; refresh_lists()
    S.drag = False

def on_mouse_move(e):
    S.mx, S.my = e.x, e.y
    if S.drag:
        S._canvas.config(cursor="fleur")
        return

    found = None
    for uid, d in S.devices.items():
        x, y = get_anchor_xy(d)
        if x is None: continue
        if math.hypot(e.x - w2s(x, y)[0], e.y - w2s(x, y)[1]) < 16:
            found = uid; break

    S.hover_uid = found or ""
    if found:
        S._canvas.config(cursor="hand2")
        show_tip(e.x, e.y, found, S.devices[found])
    else:
        S._canvas.config(cursor="crosshair")
        hide_tip()

def on_mouse_wheel(e):
    z = 1.12 if e.delta > 0 else 1/1.12
    ns = S.scale * z
    if ns < 0.005 or ns > 80:
        return
    c = S._canvas
    cx, cy = e.x - c.winfo_width()/2, c.winfo_height()/2 - e.y
    S.ox += cx/(S.scale*c.winfo_width()/S.grid_w) - cx/(ns*c.winfo_width()/S.grid_w)
    S.oy += cy/(S.scale*c.winfo_height()/S.grid_h) - cy/(ns*c.winfo_height()/S.grid_h)
    S.scale = ns

def on_dbl_click(e):
    anchors = [(d.get("ax",0), d.get("ay",0)) for d in S.devices.values()
               if d.get("ax") is not None and is_anchor_device(d)]
    if anchors:
        xs, ys = [a[0] for a in anchors], [a[1] for a in anchors]
        S.ox = (min(xs)+max(xs))/2 if len(xs) > 1 else xs[0]
        S.oy = (min(ys)+max(ys))/2 if len(ys) > 1 else ys[0]
    else:
        S.ox = S.oy = 0; S.scale = 1.0
    hide_info()

def show_tip(sx, sy, uid, d):
    x, y = get_anchor_xy(d); x = x if x is not None else 0; y = y if y is not None else 0
    label = get_label(uid)
    S._tip.config(text=f"  {label}  [{d.get('type','?')}]  {x:.2f}, {y:.2f}  ")
    S._tip.place(x=sx+16, y=sy-10); S._tip.lift()

def hide_tip():
    S._tip.place_forget()

def show_info(uid):
    d = S.devices.get(uid)
    if not d:
        return
    dtype = d.get("type", "?")
    online = d.get("online", False)

    label = get_label(uid)
    lines = []
    lines.append(f"  {label}  " + (f"({uid})" if label != uid else ""))
    lines.append(f"类型:    {dtype}")
    lines.append(f"状态:  {'● 在线' if online else '○ 离线'}")

    if d.get("ax") is not None:
        lines.append(f"坐标:     {d['ax']:.3f}, {d['ay']:.3f}, {d['az']:.3f}")
    # D: when the z column carries no information (coplanar anchors), the
    # solver still returns a number — it is the height of the anchor plane.
    # Printing it to three decimals claims a precision the solve does not
    # have, so show "~" and say why.
    z_valid = d.get("z_valid")
    z_txt = "~" if z_valid is False else f"{d.get('z', 0):.3f}"
    if d.get("x") is not None:
        lines.append(f"实时:    {d['x']:.3f}, {d['y']:.3f}, {z_txt}")
    if d.get("q") is not None:
        lines.append(f"质量: {d['q']}/1000")
        if d.get("rms_mm") is not None and d.get("q", QUALITY_NONE) < QUALITY_NONE:
            lines.append(f"残差: {d['rms_mm']} mm")
        if z_valid is False:
            lines.append("高度: 无效（共面锚点，Z 仅为锚点平面）")
    if d.get("fw_ver"):
        lines.append(f"固件: {d['fw_ver']}")
    if d.get("id_conflict"):
        lines.append(f"⚠ ID 冲突：{d['id_conflict']} 次位置上报来自同 ID 的标签，"
                     f"其坐标未写入本记录")

    S._info.config(text="\n".join(lines))
    S._info.place(x=10, rely=1.0, y=-10, anchor="sw"); S._info.lift()

def hide_info():
    S._info.place_forget(); S.selected_uid = ""

# ══════════════════════════════════════════════
#  Render
# ══════════════════════════════════════════════
def render_loop():
    c = S._canvas
    c.delete("all")
    w, h = c.winfo_width(), c.winfo_height()
    if w < 10 or h < 10:
        root.after(33, render_loop)
        return

    # Background
    c.create_rectangle(0, 0, w, h, fill=C["bg"], outline="")

    # Grid
    if S.show_grid:
        mpp = S.grid_w / (S.scale * w)
        # Major grid spacing
        gs_major = 1.0
        while gs_major/mpp < 80: gs_major *= 2
        while gs_major/mpp > 300: gs_major /= 2
        gs_minor = gs_major / 5 if gs_major >= 5 else gs_major / 4

        # Minor grid (dashed/fainter)
        x0 = math.floor((S.ox - S.grid_w/(2*S.scale))/gs_minor)*gs_minor
        x1 = S.ox + S.grid_w/(2*S.scale)
        x = x0
        while x <= x1:
            sx, _ = w2s(x, 0)
            c.create_line(sx, 0, sx, h, fill="#e8eaed", width=1, dash=(2, 6))
            x += gs_minor

        y0 = math.floor((S.oy - S.grid_h/(2*S.scale))/gs_minor)*gs_minor
        y1 = S.oy + S.grid_h/(2*S.scale)
        y = y0
        while y <= y1:
            _, sy = w2s(0, y)
            c.create_line(0, sy, w, sy, fill="#e8eaed", width=1, dash=(2, 6))
            y += gs_minor

        # Major grid (solid, more visible)
        x = math.floor((S.ox - S.grid_w/(2*S.scale))/gs_major)*gs_major
        while x <= x1:
            sx, _ = w2s(x, 0)
            c.create_line(sx, 0, sx, h, fill="#d0d7de", width=1)
            # Label on X axis (bottom)
            _, oy_s = w2s(0, S.oy - S.grid_h/(2*S.scale))
            label_y = min(oy_s + 14, h - 2)
            c.create_text(sx, label_y, text=f"{x:.1f}" if gs_major < 1 else f"{x:.0f}",
                          fill=C["muted"], font=("Consolas", 7), anchor="n")
            x += gs_major

        y = math.floor((S.oy - S.grid_h/(2*S.scale))/gs_major)*gs_major
        while y <= y1:
            _, sy = w2s(0, y)
            c.create_line(0, sy, w, sy, fill="#d0d7de", width=1)
            # Label on Y axis (left)
            ox_s, _ = w2s(S.ox - S.grid_w/(2*S.scale), 0)
            label_x = max(ox_s + 14, 4)
            c.create_text(label_x, sy, text=f"{y:.1f}" if gs_major < 1 else f"{y:.0f}",
                          fill=C["muted"], font=("Consolas", 7), anchor="w")
            y += gs_major

    # Origin axes (stronger, with arrows and labels)
    ox_px, oy_px = w2s(0, 0)
    ax_color = "#7b828b"
    ax_width = 1.8

    # X axis
    c.create_line(0, oy_px, w, oy_px, fill=ax_color, width=ax_width)
    # X arrow (positive end — right side)
    ax_r = 6
    c.create_polygon(w-ax_r, oy_px-ax_r, w, oy_px, w-ax_r, oy_px+ax_r,
                     fill=ax_color, outline="")
    # X label
    c.create_text(w-16, oy_px-12, text="X", fill=ax_color,
                  font=("Consolas", 11, "bold"), anchor="e")

    # Y axis
    c.create_line(ox_px, 0, ox_px, h, fill=ax_color, width=ax_width)
    # Y arrow (positive end — top)
    c.create_polygon(ox_px-ax_r, ax_r, ox_px, 0, ox_px+ax_r, ax_r,
                     fill=ax_color, outline="")
    # Y label
    c.create_text(ox_px+12, 14, text="Y", fill=ax_color,
                  font=("Consolas", 11, "bold"), anchor="w")

    # Origin label
    c.create_text(ox_px+8, oy_px+8, text="O", fill=C["muted"], font=("Consolas", 8, "bold"))

    # Draw the zones first — they are the ground the anchors stand on.
    draw_zone_hulls(c)

    # Draw devices
    for uid, d in S.devices.items():
        if d.get("type") == "GATEWAY":
            continue  # Gateway has no position on map
        # P0: the drawing dispatch must not be talked out of the way by a
        # type flip.  An anchor whose type temporarily reads "TAG" was
        # drawn as a tag -- at the TAG's position, and its real
        # coordinates were not drawn at all.
        if d.get("type") == "TAG" and not is_anchor_device(d):
            if S.show_trails:
                draw_trail(c, d)
            draw_tag(c, uid, d)
        else:
            draw_anchor(c, uid, d)

    # Inter-anchor links
    if S.show_links:
        draw_links(c)

    # Scale bar
    draw_scale(c, w, h)

    # Legend
    draw_legend()

    # Coord display
    wx, wy = s2w(S.mx, S.my)
    S._coord_disp.config(text=f"  ({wx:.2f}, {wy:.2f})  ×{S.scale:.2f}  ")
    S._coord_disp.place(relx=1.0, y=10, x=-10, anchor="ne")
    S._coord_disp.lift()

    root.after(33, render_loop)

def get_anchor_xy(d):
    """Get anchor position, handling 0 values correctly."""
    x = d.get("ax") if d.get("ax") is not None else d.get("x")
    y = d.get("ay") if d.get("ay") is not None else d.get("y")
    return x, y

# ── The zones on the map (M5) ─────────────────────────────────────────────
#
# A zone is a group of anchors with its own clock reference and its own
# TDMA grid.  On the map a zone is drawn as the dashed hull of its
# anchors, in its own colour, so the operator can see that two groups are
# two separate time axes — and not one mesh that happens to be drawn twice.

ZONE_COLORS = ["#0969da", "#8250df", "#bf3989", "#1a7f37"]
ZONE_NONE = 255


def zone_color(zid):
    """The colour of a zone (grey for 'no zone')."""
    if zid is None or zid == ZONE_NONE:
        return "#8b9096"
    return ZONE_COLORS[int(zid) % len(ZONE_COLORS)]


def zone_groups():
    """{zone_id: [(x, y), …]} — the anchors of every zone, by position.

    The groups come from what the anchors REPORT (the gateway hears their
    beacons), not from what the host asked for — a zone that was formed
    by hand or by an older session still shows up here.
    """
    groups: dict[int, list] = {}
    for _uid, d in S.devices.items():
        if d.get("type") != "ANCHOR" and not is_anchor_device(d):
            continue
        z = d.get("zone")
        if z is None or z == ZONE_NONE:
            continue
        x, y = get_anchor_xy(d)
        if x is None or y is None:
            continue
        groups.setdefault(int(z), []).append((float(x), float(y)))
    return groups


def convex_hull(pts):
    """The convex hull of a point set (monotone chain)."""
    pts = sorted(set(pts))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def draw_zone_hulls(c):
    """Draw the zone hulls, under the devices."""
    for zid, pts in zone_groups().items():
        col = zone_color(zid)
        hull = convex_hull(pts)
        if len(hull) >= 3:
            flat = []
            for x, y in hull:
                sx, sy = w2s(x, y)
                flat.extend((sx, sy))
            c.create_polygon(flat, fill="", outline=col, width=2, dash=(6, 4))
        elif len(hull) == 2:
            sx0, sy0 = w2s(*hull[0])
            sx1, sy1 = w2s(*hull[1])
            c.create_line(sx0, sy0, sx1, sy1, fill=col, width=2, dash=(6, 4))
        if not pts:
            continue
        # The label at the centre of the group.
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        sx, sy = w2s(cx, cy)
        t = c.create_text(sx, sy, text=f"区{zid}", fill=col,
                          font=("Segoe UI", 11, "bold"))
        c.lift(t)


def draw_anchor(c, uid, d):
    x, y = get_anchor_xy(d)
    if x is None or y is None: return
    sx, sy = w2s(x, y)
    if sx < -100 or sx > c.winfo_width()+100 or sy < -100 or sy > c.winfo_height()+100: return

    selected = (uid == S.selected_uid)
    hovered = (uid == S.hover_uid)
    online = d.get("online", False)
    highlight = selected or hovered
    icon_s = max(0.4, min(5.0, S.scale))
    r = (14 if highlight else 10) * icon_s
    label = get_label(uid)
    rank = d.get("rank", 0)
    # P1-7: the network state decides both the colour and the badge.
    #   root → green  (the Root, the clock source of the grid)
    #   run  → blue   (a member on the grid)
    #   wait → amber  (in the roster, but not yet on the grid)
    net_st = anchor_net_state(d)
    map_label = f"A{rank:02d}"  # e.g. "A08" — rank shown on map icon
    label_color = C["text"]
    if net_st == "root":
        map_label = f"R{rank:02d}"  # the Root is marked with an R
    elif net_st == "lost":
        map_label = f"A{rank:02d}!"  # P1-5: dropped out of the grid
    elif net_st == "idle":
        # D: an anchor that is online but belongs to no network.  It must
        # not look like a member of the grid, so it gets its own label
        # and a muted colour.
        map_label = f"A{rank:02d}·未"
        label_color = "#8b9096"
    # M5: the zone the anchor belongs to — the tag buckets on it, so it
    # is the anchor's most important identity besides its rank.
    azn = d.get("zone")
    if azn is not None and azn != ZONE_NONE:
        map_label += f"·z{azn}"
        label_color = zone_color(azn)

    # Colors
    if net_st == "root":
        body_fill = C["green"]
        body_stroke = "#116329"
        glow_color = "#7ee787"
    elif net_st == "lost":
        body_fill = C["red"]
        body_stroke = "#a40e26"
        glow_color = "#ff8182"
    elif net_st == "wait":
        body_fill = "#e6a800"
        body_stroke = "#9a6700"
        glow_color = "#f0b72f"
    elif net_st == "idle":
        # D: online but not on any grid — grey, and drawn hollow (dashed
        # outline) so the eye reads it as "present but not participating".
        body_fill = "#eef0f2"
        body_stroke = "#8b9096"
        glow_color = "#d0d7de"
    elif online:
        body_fill = C["anchor"]     # blue
        body_stroke = "#0550ae"     # darker blue border
        glow_color = "#54aeff"      # light blue glow
    else:
        body_fill = "#c8cdd4"
        body_stroke = "#8b9096"
        glow_color = "#d0d7de"

    # --- Glow ring ---
    if selected:
        gr = r + 8 * icon_s
        c.create_oval(sx-gr, sy-gr, sx+gr, sy+gr,
                      fill="", outline=glow_color, width=max(1, 4*icon_s), dash=(4, 3))
    elif hovered:
        gr = r + 5 * icon_s
        c.create_oval(sx-gr, sy-gr, sx+gr, sy+gr,
                      fill="", outline=glow_color, width=max(1, 2*icon_s))

    # --- Shadow ---
    so = max(1, 2 * icon_s)
    c.create_oval(sx-r+so, sy-r+so, sx+r+so, sy+r+so,
                  fill="#e1e4e8", outline="")

    # --- Outer ring ---
    c.create_oval(sx-r, sy-r, sx+r, sy+r,
                  fill=body_stroke, outline="")

    # --- Inner filled circle ---
    ir = max(1, r - 3 * icon_s)
    if net_st == "idle":
        # hollow + dashed: present, but not a member of any grid
        c.create_oval(sx-ir, sy-ir, sx+ir, sy+ir,
                      fill=body_fill, outline=body_stroke,
                      width=max(1, 1.5*icon_s), dash=(3, 2))
    else:
        c.create_oval(sx-ir, sy-ir, sx+ir, sy+ir,
                      fill=body_fill, outline="")

    # --- Center dot (highlight) ---
    cd = max(2, 3 * icon_s)
    c.create_oval(sx-cd, sy-cd, sx+cd, sy+cd,
                  fill="#ffffff", outline="")

    # --- Ring accent ---
    if online and net_st not in ("root", "wait", "lost", "idle"):
        ar = max(r // 2, 4 * icon_s) + icon_s
        c.create_oval(sx-ar, sy-ar, sx+ar, sy+ar,
                      fill="", outline=C["green"], width=max(1, 2*icon_s))

    # --- Label badge ---
    if S.show_labels:
        fs = max(7, int(8 * min(icon_s, 1.8)))
        t = c.create_text(sx, sy+r+14*icon_s, text=map_label, fill=label_color,
                          font=("Segoe UI", fs, "bold"), anchor="n")
        bbox = c.bbox(t)
        if bbox:
            pad = max(2, 4 * icon_s)
            c.create_rectangle(bbox[0]-pad, bbox[1]-2, bbox[2]+pad, bbox[3]+2,
                             fill=C["surface"], outline=C["border"], width=1)
            c.lift(t)

def draw_tag(c, uid, d):
    x = d.get("x"); y = d.get("y")
    if x is None or y is None: return
    sx, sy = w2s(x, y)
    if sx < -80 or sx > c.winfo_width()+80 or sy < -80 or sy > c.winfo_height()+80: return

    selected = (uid == S.selected_uid)
    hovered = (uid == S.hover_uid)
    online = d.get("online", False)
    highlight = selected or hovered
    r = 32 if highlight else 22      # overall scale (fixed size)

    # Pin geometry: round head above, point at (sx, sy) = actual position
    hx, hy = sx, sy - r * 0.52        # head center
    hr = r * 0.54                      # head radius
    tip_x, tip_y = sx, sy + r * 0.32   # pin point tip
    # triangle side attachment points on the lower part of the head
    lx, ly = sx - hr * 0.80, hy + hr * 0.48
    rx, ry = sx + hr * 0.80, hy + hr * 0.48

    # Colors
    if online:
        body_fill = C["tag"]          # red
        body_stroke = "#8b1620"       # deep dark red
        body_mid = "#d8404f"          # mid red for 3D layering
        glow_color = "#ff7b72"        # light red glow
    else:
        body_fill = "#c8cdd4"
        body_stroke = "#7b8188"
        body_mid = "#b0b5bd"
        glow_color = "#d0d7de"

    # --- Glow ring around head ---
    if selected:
        gr = hr + 10
        c.create_oval(hx-gr, hy-gr, hx+gr, hy+gr,
                      fill="", outline=glow_color, width=5, dash=(5, 4))
        # Second outer glow pulse
        c.create_oval(hx-gr-5, hy-gr-5, hx+gr+5, hy+gr+5,
                      fill="", outline=glow_color, width=2, dash=(2, 4))
    elif hovered:
        gr = hr + 7
        c.create_oval(hx-gr, hy-gr, hx+gr, hy+gr,
                      fill="", outline=glow_color, width=3)

    # --- Shadow (offset dark ghost) ---
    so = 3
    c.create_oval(hx-hr+so, hy-hr+so, hx+hr+so, hy+hr+so,
                  fill="#e1e4e8", outline="")
    c.create_polygon(lx+so, ly+so, rx+so, ry+so, tip_x+so, tip_y+so,
                     fill="#e1e4e8", outline="", joinstyle="round")

    # --- Pin body: triangle (point) + circle (head) merged ---
    c.create_polygon(lx, ly, rx, ry, tip_x, tip_y,
                     fill=body_fill, outline="", joinstyle="round")
    c.create_oval(hx-hr, hy-hr, hx+hr, hy+hr,
                  fill=body_fill, outline="")

    # --- Head border ring ---
    c.create_oval(hx-hr, hy-hr, hx+hr, hy+hr,
                  fill="", outline=body_stroke, width=3)

    # --- 3D inner mid ring ---
    mir = hr - 5
    c.create_oval(hx-mir, hy-mir, hx+mir, hy+mir,
                  fill="", outline=body_mid, width=2)

    # --- Bright inner highlight (reflection dot) ---
    cd = 5
    c.create_oval(hx-cd-2, hy-cd-3, hx+cd-2, hy+cd-3,
                  fill="#ffffff", outline="")
    # Smaller secondary highlight
    sd = 2
    c.create_oval(hx+cd+2, hy-cd-1, hx+cd+2+sd, hy-cd-1+sd,
                  fill="#ffffff", outline="")

    # --- Quality indicator (colored arc inside head) ---
    # The quality is the tag's SCORE on 0..1000 (bigger is better).
    #
    # The bands come from S.q_thresholds — the gateway's own numbers
    # (R6/H7).  They used to be hard-coded here (700/400), which is how
    # the ring and the acceptance logic drifted apart in the first
    # place: the ring said "yellow" for a fix the logic threw away.
    q = d.get("q")
    if q is not None and q < QUALITY_NONE and online:
        _qt = S.q_thresholds
        if q >= _qt["good"]:
            qc = C["green"]
        elif q >= _qt["ok"]:
            qc = C["yellow"]
        elif q >= _qt["jump_min"]:
            qc = C["orange"]
        else:
            qc = C["red"]
        qr = max(hr // 2, 4) + 1
        c.create_oval(hx-qr, hy-qr, hx+qr, hy+qr,
                      fill="", outline=qc, width=3)
    elif q is not None and q >= QUALITY_NONE and online:
        # No-fix indicator — gray dashed ring
        qr = max(hr // 2, 4) + 1
        c.create_oval(hx-qr, hy-qr, hx+qr, hy+qr,
                      fill="", outline="#9ba0a8", width=2, dash=(2, 3))

    # --- Label badge above pin ---
    if S.show_labels:
        # M5: the zone the fix was solved in belongs to the label — a
        # position without its zone is meaningless.
        tzone = d.get("zone")
        tl = get_label(uid) + (f"·z{tzone}" if tzone is not None
                               and tzone != ZONE_NONE else "")
        t = c.create_text(sx, hy-hr-14, text=tl,
                          fill=zone_color(tzone) if tzone not in (None, ZONE_NONE)
                          else C["text"],
                          font=("Segoe UI", 11, "bold"), anchor="s")
        bbox = c.bbox(t)
        if bbox:
            pad = 5
            c.create_rectangle(bbox[0]-pad, bbox[1]-3, bbox[2]+pad, bbox[3]+3,
                             fill=C["surface"], outline=C["border"], width=1)
            c.lift(t)

def draw_trail(c, d):
    trail = d.get("trail", [])
    if len(trail) < 2: return
    n = len(trail)
    # M5: the trail is coloured by the zone the fix was solved in — the
    # same (x,y) means different things in two zones, so a trail that
    # crosses the zone border is a trail the operator must be able to
    # read as "this part belongs to zone 1, that part to zone 2".
    zc = zone_color(d.get("zone"))
    # P2-4: a segment whose point was CARRIED FORWARD to the present (the
    # tag extrapolated it) is drawn DASHED.  It is not a measurement of
    # where the tag was -- it is the solution of an older window moved by
    # the fitted velocity -- and on a turn or a change of speed that is
    # exactly the part of the path that is least trustworthy.  A solid
    # line would claim a precision the number does not have.
    for i in range(1, n):
        p0, p1 = w2s(trail[i-1][0], trail[i-1][1]), w2s(trail[i][0], trail[i][1])
        ex = 0
        for p in (trail[i-1], trail[i]):
            if len(p) > 2 and p[2]:
                ex = 1
        if ex:
            c.create_line(p0[0], p0[1], p1[0], p1[1], fill=zc, width=2,
                          dash=(4, 3))
        else:
            c.create_line(p0[0], p0[1], p1[0], p1[1], fill=zc, width=2,
                          capstyle="round")

def draw_scale(c, w, h):
    mpp = S.grid_w / (S.scale * w)
    target_px = 120
    scale_m = target_px * mpp
    nice = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500]
    best = min(nice, key=lambda n: abs(scale_m - n))
    scale_px = int(best / mpp)
    if scale_px < 35:
        best *= 2; scale_px = int(best / mpp)

    x2 = w - 18; x1 = x2 - scale_px; y = h - 20

    # Background
    c.create_rectangle(x1-6, y-14, x2+6, y+8, fill=C["bg"], outline="")

    c.create_line(x1, y, x2, y, fill=C["text"], width=2, capstyle="round")
    c.create_line(x1, y-5, x1, y+5, fill=C["text"], width=2)
    c.create_line(x2, y-5, x2, y+5, fill=C["text"], width=2)
    unit = f"{best:.0f}m" if best >= 1 else f"{best*100:.0f}cm"
    c.create_text((x1+x2)/2, y-10, text=unit, fill=C["text"],
                  font=("Consolas", 9, "bold"), anchor="s")

def draw_links(c):
    """Draw colored lines between anchors showing link quality."""
    anchors = [(uid, d) for uid, d in S.devices.items()
               if is_anchor_device(d) and d.get("ax") is not None]
    drawn = set()
    for i, (u1, d1) in enumerate(anchors):
        for j, (u2, d2) in enumerate(anchors):
            if i >= j:
                continue
            key = tuple(sorted([u1, u2]))
            q = S.link_quality.get(key, -1)
            if q < 0:
                continue
            # Quality → color
            if q >= 7:
                color = "#1a7f37"      # green — good
            elif q >= 4:
                color = "#d29922"      # yellow — medium
            else:
                color = "#cf222e"      # red — poor

            x1, y1 = d1["ax"], d1["ay"]
            x2, y2 = d2["ax"], d2["ay"]
            sx1, sy1 = w2s(x1, y1)
            sx2, sy2 = w2s(x2, y2)

            # Wider line with transparency effect (lighter color underneath)
            c.create_line(sx1, sy1, sx2, sy2, fill=color, width=2.5, capstyle="round")
            # Thinner bright center line
            c.create_line(sx1, sy1, sx2, sy2, fill=color, width=1.0, capstyle="round")

            # Rank-based link label at midpoint: "R=08-R=12 Q=9"
            r1 = d1.get("rank", 0)
            r2 = d2.get("rank", 0)
            mx, my = (sx1 + sx2) / 2, (sy1 + sy2) / 2
            c.create_text(mx, my, text=f"R={r1:02d}\nR={r2:02d} Q={q}", fill=color,
                         font=("Consolas", 7), anchor="c", justify="center")

    # Legend entry
    S._legend.config(text=" ▲ 基站显示R=xx(rank)  ● 在线   ⬤ 标签  ● 在线   ◉ 选中   "
                          "━ 连线: 7+ 5+ 0-3")

def draw_legend():
    if S.show_links and S.link_quality:
        # Keep legend built by draw_links
        S._legend.place(x=10, y=10); S._legend.lift()
    else:
        S._legend.config(text=" ▲ 基站  ● 在线   ⬤ 标签  ● 在线   ◉ 选中")
        S._legend.place(x=10, y=10); S._legend.lift()

# ══════════════════════════════════════════════
#  Demo Data
# ══════════════════════════════════════════════
def toggle_demo():
    """Toggle demo mode on/off."""
    if S.demo_active:
        clear_demo()
    else:
        load_demo_data()

def clear_demo():
    """Remove demo devices and restore real config that was saved before demo."""
    S.devices.clear()
    S.find_states.clear()
    S.link_quality.clear()
    S.selected_uid = ""
    S.demo_active = False
    S._demo_btn.config(text="◉  演示", style="Small.TButton")
    # Restore real config saved before demo
    if hasattr(S, "_saved_config") and S._saved_config:
        S.anchor_coords = S._saved_config.get("coords", {})
        S.anchor_label = S._saved_config.get("labels", {})
        S.anchor_counter = S._saved_config.get("counter", 0)
        S.tag_label = S._saved_config.get("tag_labels", {})
        S.tag_counter = S._saved_config.get("tag_counter", 0)
        S._saved_config = None
    refresh_lists()
    S.ox = 0; S.oy = 0; S.scale = 1.0
    set_status("演示已清除", "info")

def load_demo_data():
    """Load sample devices for map testing without serial connection."""
    import random
    # Save real config before overwriting with demo data
    S._saved_config = {
        "coords": dict(S.anchor_coords),
        "labels": dict(S.anchor_label),
        "counter": S.anchor_counter,
        "tag_labels": dict(S.tag_label),
        "tag_counter": S.tag_counter,
    }
    S.devices.clear()
    S.anchor_coords.clear()
    S.anchor_label.clear()
    S.anchor_counter = 0
    S.find_states.clear()
    S.selected_uid = ""

    # 4 anchors in a rectangle (with rank values)
    anchors = [
        ("0xA001", 0, 0, 2.0, 8),
        ("0xA002", 12, 0, 2.0, 12),
        ("0xA003", 0, 8, 2.0, 24),
        ("0xA004", 12, 8, 2.0, 188),
    ]
    for uid, ax, ay, az, rank in anchors:
        S.devices[uid] = {"type": "ANCHOR", "online": True,
                          "ax": ax, "ay": ay, "az": az, "trail": [], "rank": rank}
        S.anchor_coords[uid] = (ax, ay, az)
        S.anchor_counter += 1
        S.anchor_label[uid] = f"A{rank:02d}"
    # Do NOT save — demo data should not overwrite real anchor_cfg.json

    # 3 tags with positions and trails
    tag_positions = [
        ("T001", 4.5, 3.2),
        ("T002", 7.0, 4.5),
        ("T003", 2.5, 6.0),
    ]
    for uid, x, y in tag_positions:
        d = {"type": "TAG", "online": True, "x": x, "y": y, "z": 0, "q": 5, "trail": []}
        for i in range(20):
            tx = x + (random.random() - 0.5) * 2.0
            ty = y + (random.random() - 0.5) * 2.0
            d["trail"].append((tx, ty))
        S.devices[uid] = d

    # Link quality between anchor pairs (0xA001-0xA004)
    S.link_quality.clear()
    for pair, q in [((0, 1), 9), ((0, 2), 8), ((1, 3), 7), ((2, 3), 8), ((0, 3), 3), ((1, 2), 2)]:
        uids = [anchors[i][0] for i in pair]
        S.link_quality[tuple(sorted(uids))] = q

    S.demo_active = True
    S._demo_btn.config(text="✕  清除", style="Danger.TButton")
    refresh_lists()
    S.ox = 6; S.oy = 4; S.scale = 1.2
    set_status("演示模式 — 已加载 4 基站 + 3 标签", "info")

# ══════════════════════════════════════════════
#  Footer
# ══════════════════════════════════════════════
def build_footer(parent):
    ft = tk.Frame(parent, bg=C["surface"], height=40)
    ft.grid(row=2, column=0, columnspan=2, sticky="ew")
    ft.grid_propagate(False)

    # Color accent bar (left edge indicator)
    S._status_bar = tk.Frame(ft, bg=C["border"], width=4, height=40)
    S._status_bar.pack(side=tk.LEFT, fill=tk.Y)
    S._status_bar.pack_propagate(False)

    S._status_label = tk.Label(ft, text="  就绪", bg=C["surface"], fg=C["muted"],
                                font=("Segoe UI", 10), anchor="w")
    S._status_label.pack(side=tk.LEFT, padx=(6, 0))

    # P5-3: the PARAMETER synchronisation and the CLOCK synchronisation
    # are two different questions, so they get two different indicators.
    # They used to share one, which meant "something is wrong" without
    # saying whether the coordinates or the time axis was at fault.
    S._param_label = tk.Label(ft, text="", bg=C["surface"], fg=C["muted"],
                               font=("Segoe UI", 9), anchor="e")
    S._param_label.pack(side=tk.RIGHT, padx=(0, 10))
    S._clock_label = tk.Label(ft, text="", bg=C["surface"], fg=C["muted"],
                               font=("Segoe UI", 9), anchor="e")
    S._clock_label.pack(side=tk.RIGHT, padx=(0, 10))

    # P1-5: the network phase lives here, not in the status bar — the status
    # bar auto-resets, an alarm must not.
    S._net_label = tk.Label(ft, text="", bg=C["surface"], fg=C["muted"],
                             font=("Segoe UI", 10, "bold"), anchor="e")
    S._net_label.pack(side=tk.RIGHT, padx=(0, 12))

    tk.Label(ft, text="F11 全屏  |  双击居中  |  滚轮缩放  |  拖拽平移",
             bg=C["surface"], fg=C["muted"], font=("Segoe UI", 7)).pack(side=tk.RIGHT, padx=10)

    S._status_timer = None  # for auto-reset

def set_status(msg: str, level="info"):
    """Update status bar with color-coded message.
       level: 'info' (blue), 'success' (green), 'warning' (orange), 'error' (red)
       Auto-resets to 'Ready' after 6s for non-error messages."""
    if not hasattr(S, "_status_label") or not S._status_label:
        return

    colors = {
        "info":    C["accent"],
        "success": C["green"],
        "warning": C["orange"],
        "error":   C["red"],
    }
    color = colors.get(level, C["accent"])

    S._status_label.config(text=f"  {msg}", fg=color)
    if hasattr(S, "_status_bar") and S._status_bar:
        S._status_bar.configure(bg=color)

    # Cancel any pending auto-reset
    if S._status_timer:
        root.after_cancel(S._status_timer)
        S._status_timer = None

    # Auto-reset to Ready after 6s (info/success), 10s (warning), never (error)
    if level != "error":
        delay = 10000 if level == "warning" else 6000
        S._status_timer = root.after(delay, _reset_status)

def _reset_status():
    """Reset status bar to default 'Ready' state."""
    if hasattr(S, "_status_label") and S._status_label:
        S._status_label.config(text="  就绪", fg=C["muted"])
    if hasattr(S, "_status_bar") and S._status_bar:
        S._status_bar.configure(bg=C["border"])
    S._status_timer = None

def check_liveness():
    check_device_timeout()
    root.after(3000, check_liveness)

def poll_serial():
    # P0: the re-arm of the timer has to happen even when a handler
    # raises.  Without this, ONE bad line (a truncated "+POS" from a
    # noisy serial line, a missing field in a "+NETSTART_OK") killed the
    # polling loop for good: the view froze on the last frame and the RX
    # queue kept growing until the process died.
    try:
        process_rx()
    except Exception as e:          # noqa: BLE001 - the loop must survive
        try:
            set_status(f"串口数据解析异常（已跳过）：{e}", "warning")
        except Exception:
            pass
    root.after(30, poll_serial)

# ══════════════════════════════════════════════
#  Main
# ══════════════════════════════════════════════
def main():
    global root
    load_anchor_config()
    build_ui()

    def on_closing():
        """Graceful exit: disconnect serial, save config, destroy window."""
        if S.ser and S.ser.is_open:
            try: S.ser.close()
            except: pass
        S.ser = None
        save_anchor_config()
        root.destroy()
    root.protocol("WM_DELETE_WINDOW", on_closing)

    t = threading.Thread(target=serial_thread, daemon=True)
    t.start()

    root.mainloop()

if __name__ == "__main__":
    main()

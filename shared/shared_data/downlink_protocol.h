/*! ----------------------------------------------------------------------------
 * @file    downlink_protocol.h
 * @brief   BD8NCF-style mesh sync protocol for UWB TDOA positioning.
 *
 *          Architecture: ONE TDMA grid PER ZONE.  Each zone has its own
 *          REFERENCE ANCHOR (role byte 27 = DL_ZONE_ROLE_REF = 1) that owns
 *          slot 0; its
 *          beacon defines the origin of every round of that zone.  The
 *          members of a zone place their slots on that zone's own time
 *          axis — two zones are two independent axes and their TDOAs are
 *          never mixed.  Every anchor broadcasts one compact
 *          TimeSync frame per round (50 ms → 20 frames/s) at
 *              round_origin + slot × 6.25 ms
 *          where round_origin is taken from the DW3000 SYS_TIME axis, so
 *          all anchors of a zone share ONE physical time grid.  A round
 *          carries the embedded TX timestamp, so the Tag derives the
 *          anchor clock model from it (clock_sync.h) and the slot
 *          compensation cancels the grid offsets from the TDOA.
 *
 *          Frame types:
 *            0xEE  TIMESYNC          Anchor → broadcast   periodic sync
 *            0xED  CLOCK_FEEDBACK    Observer → unicast    sync error report
 *            0xE3  POS_REPORT        Tag → broadcast       solved position
 *
 *          One "cycle" (超周期) = DL_ROUNDS_PER_CYCLE rounds = 100 ms.
 *
 * @attention
 * Copyright 2026 (c) UWB project authors.
 * --------------------------------------------------------------------------- */
#ifndef DOWNLINK_PROTOCOL_H_
#define DOWNLINK_PROTOCOL_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* The DTU <-> cm conversion constants live in exactly ONE place:
 * shared_defines.h (CM_PER_DTU_F and friends).  Including it here means
 * every consumer of this header uses the same numbers, and a protocol
 * change cannot silently disagree with the solver about the units. */
#include "shared_defines.h"

/*============================================================================
 * Function codes
 *============================================================================*/
#define FUNC_DOWNLINK_BEACON   0xEEu   /* Anchor → All: TimeSync frame (BD8NCF) */
#define FUNC_CLOCK_FEEDBACK    0xEDu   /* Observer → Unicast: sync error       */
#define FUNC_DL_POS_REPORT     0xE3u   /* Tag → GW: solved position             */

/* Manual network startup — dedicated codes, MUST NOT collide with
 * gateway_protocol.h (FUNC_PREP_CMD 0xF0 / FUNC_PREP_ACK 0xF1). */
#define FUNC_NETWORK_START     0xE8u   /* GW → Anchor broadcast: start network  */
#define FUNC_NETWORK_ACK      0xE9u   /* Anchor → GW unicast: network ack      */

/* Anchor discovery — anchor announces itself while not yet networked */
#define FUNC_ANCHOR_DISCOVERY  0xECu   /* Anchor → GW broadcast: I exist       */

/* Zone mesh (M2) — per-edge clock sync inside a zone.
 *
 * M6 note: until P1-1 these two codes were NOT sent by the firmware.  The
 * per-edge clock sync rode on the beacon's own rate/offset fields, and the
 * DS-TWR path correction (FUNC_TWR_CORR) is still broadcast by the zone
 * reference -- the correction is what places the members' beacons on the
 * zone grid, so it must stay.
 *
 * P1-1: the two codes now carry the TWTT exchange between two anchors
 * (see the frame layout below).  Nothing else uses them. */
#define FUNC_ZONE_SYNC_REQ     0xEAu   /* Anchor → anchor unicast: TWTT request  */
#define FUNC_ZONE_SYNC_RSP     0xEBu   /* Anchor → anchor unicast: TWTT answer   */

/*============================================================================
 * Zone mesh (M2) — the "no Root" architecture
 *
 * A ZONE is one locating domain AND one clock domain: a set of anchors that
 * are mutually reachable and spatially close.  The zone has no master — the
 * anchors in it pick their own clock reference by link quality, and the
 * gateway hands the zone a common time base so that all of them end up on
 * ONE physical time axis (which is what the tag's slot-compensated TDOA
 * needs).
 *
 * The tag buckets the anchors by zone_id and solves each bucket SEPARATELY.
 * Anchors of different zones are never differenced against each other.
 *============================================================================*/
#define DL_MAX_ZONES             4u      /* zones one gateway can serve      */
#define DL_ZONE_MAX_MEMBERS      8u      /* anchors per zone (DL_MAX_ANCHORS)*/
#define DL_ZONE_ID_NONE        0xFFu     /* "not in any zone"                 */

/* An anchor whose best link is worse than this may not serve as a clock
 * reference — a bad reference poisons every TDOA of the zone. */
#define DL_REF_QUALITY_MIN      60u

/* A reference edge that has not been heard from for this long is dead. */
#define DL_REF_STALE_MS       3000u

/* Switching to a new reference anchor needs the new one to be this much
 * BETTER, otherwise the reference flaps and the TDOA jumps. */
#define DL_REF_SWITCH_HYSTERESIS 15u

/* A link is "bidirectional enough" when the two directions each carry at
 * least this share of the frames (uBeacon uses >85% for the same test). */
#define DL_LINK_BI_RATE_MIN_PCT 85u

/* How often an anchor probes its neighbours' clocks (edge clock sync). */
#define DL_EDGE_PROBE_PERIOD_MS 200u

/* A TDOA larger than this (20 m) is not a path difference of one zone — it
 * is a mis-pairing or a cross-zone frame. */
#define DL_TDOA_MAX_CM         2000u

/* The role an anchor plays in its zone.  Both roles are ordinary members;
 * the distinction is only bookkeeping (the reference provider publishes its
 * reference instant so the others can check they share the axis). */
#define DL_ZONE_ROLE_MEMBER     0u
#define DL_ZONE_ROLE_REF        1u

/* M7/P0-1: the role byte at [27] and the zone role at [67] MUST use the
 * SAME encoding — 0 = member, 1 = reference.  A mismatch would silently
 * invert the role of every anchor on the air (the reference would be taken
 * for a member and vice versa), and nothing downstream could tell.
 *
 * armcc5 has no _Static_assert, so the check is a typedef whose array size
 * is negative when the condition does not hold. */
typedef char dl_zone_role_polarity_check[
    ((DL_ZONE_ROLE_MEMBER == 0u) && (DL_ZONE_ROLE_REF == 1u)) ? 1 : -1];

/*============================================================================
 * Manual network configuration
 *============================================================================*/
#define NET_CHILD_TX_DELAY_MS   200u   /* Child waits this long after NET_START before TX */
#define NET_MAX_SLOTS          8u      /* Max TDMA slots (same as ANCHOR_MAX_SLOTS) */

/* Anchor network state — reported by the gateway to the host as
 * "+NETSTATE,<uid>,<state>".  The gateway derives it from the beacons it
 * hears on the grid, so no extra uplink is needed:
 *   IDLE      — the anchor is not on the grid (or was never heard)
 *   STARTING  — the anchor announces itself but has no slot yet
 *   WAIT      — the anchor transmits but the Root has not confirmed its slot
 *   RUNNING   — the anchor is on the grid and its beacon is on the slot
 */
#define GW_NETSTATE_IDLE       0u
#define GW_NETSTATE_STARTING   1u
#define GW_NETSTATE_WAIT       2u
#define GW_NETSTATE_RUNNING    3u
#define NET_CONFIRM_TIMEOUT_MS  3000u  /* Child waits up to 3s for Root slot confirmation */
#define NET_DISCOVERY_PERIOD_MS 300u   /* Anchor discovery beacon period while NET_IDLE */
#define NET_RUNNING_DISCOVERY_MS 2000u /* Low-rate discovery heartbeat once networked (P2-4) */
#define NET_START_DEDUP_MS      800u   /* Ignore repeated NETWORK_START of same root */
#define NET_ALOHA_RETRY_MS      500u   /* Retry interval for the Child's ALOHA beacon */

/* Roster of participating anchors carried by NETWORK_START (P1-1).
 * Every anchor receives the SAME ordered list, so bit N of the Root's
 * presence mask always refers to the same participant on every node. */
#define NET_MAX_PARTICIPANTS   8u
#define NET_MIN_PARTICIPANTS   3u     /* fewer anchors -> TDOA is degenerate */

/*============================================================================
 * ANCHOR_DISCOVERY frame (Anchor → GW broadcast, 24 bytes)
 *   Sent periodically by every anchor while it is NOT yet in a network
 *   (NET_IDLE), so the gateway / host can list candidate anchors and let
 *   the operator pick a Root.
 *   [0-1]   frame_ctrl       (0x41, 0x88)
 *   [2]     seq8
 *   [3-4]   pan_id           (0xCA, 0xDE)
 *   [5-6]   dest_addr        (0xFFFF broadcast)
 *   [7-8]   source_addr      (Anchor rank)
 *   [9]     func             (0xEC)
 *   [10-11] anchor_rank      (uint16 LE, redundant w/ source_addr)
 *   [12-13] fw_version       (uint16 LE)
 *   [14]    net_state        (0=idle, 1=starting, 2=wait_confirm, 3=running)
 *   [15]    reserved
 *   [16-23] uid_fp           (8 bytes, low 64 bit of the 96-bit STM32 UID)
 *           The rank is a CRC16 of the full UID, so two anchors can end up
 *           with the SAME short address.  The gateway compares the
 *           fingerprint and reports +RANKCOLL when it changes (P1-4).
 *============================================================================*/
#define FUNC_ANCHOR_DISCOVERY_LEN  24u
#define DL_TS_DISC_RANK_IDX       10u
#define DL_TS_DISC_FW_IDX         12u
#define DL_TS_DISC_STATE_IDX      14u
#define DL_TS_DISC_UID_IDX        16u   /* 8 bytes.
                                         * ⚠ THE LAST TWO OF THEM ARE THE FCS
                                         * SLOT: the discovery frame is 24
                                         * bytes long, so the chip's CRC
                                         * lands on [22-23] and the gateway
                                         * reads a fingerprint whose low two
                                         * bytes change with every frame.
                                         * Known defect, fix pending — see
                                         * THE FCS SLOT above. */

/*============================================================================
 * NETWORK_START frame (Gateway → All anchors, broadcast)
 *
 * ZONE MODE (M2).  The frame now has a FIXED length of 53 bytes and
 * carries the whole zone description — the roster, the zone's slot table
 * and the zone's time base — so that the slot table has exactly ONE source
 * of truth (the gateway) instead of one per anchor.
 *
 *   [0-1]   frame_ctrl       (0x41, 0x88)
 *   [2]     seq8
 *   [3-4]   pan_id           (0xCA, 0xDE)
 *   [5-6]   dest_addr        (0xFFFF broadcast)
 *   [7-8]   source_addr      (Gateway rank=0)
 *   [9]     func             (0xE8)
 *   [10-11] root_rank        (uint16 LE, legacy Root; in zone mode: the
 *                             anchor that provides the zone time base)
 *   [12]    flags            (bit[0] = 1 force reset)
 *   [13]    n_participants   (N, number of anchors taking part)
 *   [14]    zone_id          (uint8, DL_ZONE_ID_NONE = not zoned)
 *   [15]    n_slots          (number of valid entries in the slot table)
 *   [16-31] roster           (NET_MAX_PARTICIPANTS × uint16 LE; only the
 *                             first N are meaningful, the rest are 0xFFFF)
 *   [32-47] zone slot table  (DL_ZONE_MAX_MEMBERS × uint16 LE; entry i is
 *                             the TDMA slot of roster[i], 0xFFFF = none)
 *   [48-52] zone_time_base   (5 bytes, 40-bit DTU — the zone's common time
 *                             origin, the axis every member's slot instants
 *                             are placed on)
 *   [53-54] zone_ref_rank    (uint16 LE, M3) — the anchor that provides the
 *                             ZONE's clock reference.  In the old design
 *                             this was the global Root (byte 10); now every
 *                             zone has its own reference and the gateway
 *                             picks it from the roster, so the choice is the
 *                             HOST's and not the result of a boot-time
 *                             election race.
 *
 * The roster solves P1-1: a Root that only learns its neighbours from the
 * frames it happens to hear can never complete the network when one link is
 * one-way.  With the roster, every anchor knows how many members the network
 * must have and the Root can report which ones it is still missing.
 *
 * WHY THE ROSTER REGION IS FIXED-SIZE: the slot table and the time base
 * follow the roster, and a variable-length roster would make their offsets
 * depend on N — three different parsers would have to agree on where the
 * slot table starts.  The region is padded to NET_MAX_PARTICIPANTS instead,
 * and the unused entries are 0xFFFF.
 *============================================================================*/
#define FUNC_NETWORK_START_LEN    55u     /* the whole frame — fixed length  */
#define FUNC_NETWORK_START_MAX    FUNC_NETWORK_START_LEN
#define NET_FLAG_FORCE_RESET     0x01u
/* The zone_time_base field carries a MEANINGFUL origin.  The gateway has no
 * clock of its own in the anchors' domain, so it cannot invent one: until a
 * member has published a reference (M3 gives the reference edge that job),
 * the field is zero and this flag stays CLEAR — a member must not treat a
 * zero base as a real time axis. */
#define NET_FLAG_ZTBASE_VALID    0x02u
#define DL_TS_NET_ROOT_IDX      10u
#define DL_TS_NET_FLAGS_IDX     12u
#define DL_TS_NET_NPART_IDX     13u
#define DL_TS_NET_ZONE_IDX      14u
#define DL_TS_NET_NSLOT_IDX     15u
#define DL_TS_NET_ROSTER_IDX    16u
#define DL_TS_NET_ROSTER_LEN    (NET_MAX_PARTICIPANTS * 2u)   /* 16 bytes   */
#define DL_TS_NET_SLOT_TBL_IDX  32u
#define DL_TS_NET_SLOT_TBL_LEN  (DL_ZONE_MAX_MEMBERS * 2u)    /* 16 bytes   */
#define DL_TS_NET_ZTBASE_IDX    48u     /* 5 bytes, 40-bit DTU              */
#define DL_TS_NET_ZREF_IDX      53u     /* uint16 LE, the zone's clock ref.
                                         * ⚠ THIS FIELD IS CURRENTLY INSIDE
                                         * THE FCS SLOT: the frame is 55 bytes
                                         * long and the chip writes its CRC
                                         * over [53-54], so the anchor reads
                                         * the CRC instead of the rank.
                                         * Known defect, fix pending — see
                                         * THE FCS SLOT above. */

/*============================================================================
 * NETWORK_ACK frame (Anchor → Gateway, unicast to rank 0)
 *   [0-1]   frame_ctrl       (0x41, 0x88)
 *   [2]     seq8
 *   [3-4]   pan_id           (0xCA, 0xDE)
 *   [5-6]   dest_addr        (GW_MASTER_ADDR = 0x8001)
 *   [7-8]   source_addr      (Anchor rank)
 *   [9]     func             (0xE9)
 *   [10-11] root_rank        (confirmed root rank, uint16 LE)
 *   [12]    role             (uint8, DL_ZONE_ROLE_*) — M7/P0-1 flipped the
 *                             encoding (it used to be "0 = the zone's
 *                             reference, 1 = a member"); the hierarchy it
 *                             once described is gone (M3).  Nothing on the
 *                             wire reads it — the gateway derives the state
 *                             from the beacons.
 *   [13]    slot_idx         (TDMA slot, 255=unassigned)
 *   [14]    n_neighbors      (discovered neighbor count)
 *   [15]    zone_id          (uint8, the zone I joined)
 *   [16-17] ref_rank         (uint16 LE, the anchor I chose as my clock
 *                              reference; 0xFFFF = none chosen yet)
 *   [18-19] pad 0xCC 0xDD    (the FCS slot — see THE FCS SLOT above)
 *============================================================================*/
#define FUNC_NETWORK_ACK_LEN      20u
#define DL_TS_NETACK_ROOT_IDX    10u
#define DL_TS_NETACK_ROLE_IDX    12u    /* DL_ZONE_ROLE_* — M7/P0-1 flipped the
                                           * encoding (it used to be "0 = the
                                           * zone's reference, 1 = a member").
                                           * Nothing reads it on the wire.     */
#define DL_TS_NETACK_SLOT_IDX    13u
#define DL_TS_NETACK_NNEIGH_IDX  14u
#define DL_TS_NETACK_ZONE_IDX    15u
#define DL_TS_NETACK_REF_RANK_IDX 16u
#define DL_TS_NETACK_PAD_IDX     18u

/*============================================================================
 * Timing constants — per-anchor self-broadcast (BD8NCF style)
 *
 * TDMA grid (P0-2/P0-3): the network runs in ROUNDS of
 *   NET_MAX_SLOTS × DL_SLOT_DTU_US = 8 × 6.25 ms = 50 ms.
 * Slot 0 belongs to the Root; the Root's beacon defines the round origin.
 * Every anchor transmits exactly once per round, at
 *   round_origin + slot × 6.25 ms
 * where round_origin is derived from the DW3000 SYS_TIME axis (never from
 * HAL_GetTick()), so all anchors share ONE physical time grid.
 *
 * 一周期（超周期）= DL_ROUNDS_PER_CYCLE 轮 = 100 ms：
 *   • 锚站每轮广播一帧 → 20 帧/s；
 *   • 标签每轮解算一次 → 20 Hz 输出。
 *
 * 槽宽由 10 ms 收到 6.25 ms 的两个好处：
 *   • 频率：轮长 80 ms → 50 ms，帧率 12.5 → 20 Hz；
 *   • 精度：槽补偿后的残余误差项 (slot_k − slot_j) × S × δf 正比于轮内
 *     跨度 S，跨度 70 ms → 43.75 ms，主导误差项降到原来的 5/8。
 *
 * 网络规模上限 8 个锚站（1 Root + 7 子站），槽表同步减半，per-anchor 状态
 * 数组（ANCHOR_MAX_NEIGHBORS / DL_MAX_TRACKED_ANCHORS）随之减半 —— 这才是
 * 64 KB STM32L412 上真正的收益点。
 *============================================================================*/
#define DL_TIMESYNC_PERIOD_MS      50u     /* 一轮 = 8 槽 × 6.25 ms = 50 ms      */
#define DL_TIMESYNC_PERIOD_UUS     50000u
#define DL_SLOT_DTU_US             6250u   /* 一个 TDMA 槽 = 6.25 ms             */
#define DL_ROUNDS_PER_CYCLE        2u      /* 一个超周期 = 2 轮                   */
#define DL_SUPERCYCLE_MS           100u    /* 超周期（一周期）= 100 ms            */
#define DL_SOLVE_INTERVAL_MS       50u     /* 标签解算节拍 = 一轮 = 20 Hz         */
#define DL_RX_WINDOW_MS            100u    /* 标签 RX 窗口 = 一个超周期           */
#define DL_MAX_TRACKED_ANCHORS     8u      /* Tag tracks up to 8 anchors          */

/* M6: the anchor election is GONE (M3 replaced it with the zone reference
 * designated by the gateway), so its constants went with it:
 * DL_CS_LEVEL_UNINIT / DL_CS_LEVEL_ROOT / DL_PARENT_LOST_TIMEOUT_MS /
 * DL_SCAN_TIMEOUT_MS. */

/*============================================================================
 * TimeSync frame layout (75 bytes total, including the 10-byte header)
 *   [0-1]   frame_ctrl       (0x41, 0x88)
 *   [2]     seq8
 *   [3-4]   pan_id           (0xCA, 0xDE)
 *   [5-6]   dest_addr        (0xFFFF broadcast)
 *   [7-8]   source_addr      (anchor rank, LSB MSB)
 *   [9]     func             (0xEE)
 *   [10-14] tx_timestamp40   (40-bit, THIS frame's TX instant)
 *   [15]    flags             (bit0 = TX_TS_PRECISE, bit1 = TX_ERR_VALID,
 *                             bit2 = TX_OFFGRID, bit3 = COORD_VALID) <-- P0-2
 *   [16-17] reserved
 *   [18]    slot             (own TDMA slot, 255 = unassigned/ALOHA)
 *   [19-26] reserved         (the old parent EUI64 — no tree any more)
 *   [27]    zone role        (DL_ZONE_ROLE_*: 0 = a member, 1 = the zone's
 *                             reference) — the MIRROR of [67].  M7/P0-1
 *                             flipped the polarity (it used to be
 *                             "0 = reference, 1 = member"); see
 *                             DL_TS_FLAG_ROLE_V2.                        <-- P0-1
 *   [28-43] slot_table       (8 × uint16 rank, 0 = empty)      <-- P0-2
 *   [44-51] x/y/z coords (int16 each) + 2 pad bytes
 *   [52-53] cycle_id         (uint16, TDMA cycle counter)      <-- P0-4
 *   [54-55] present_mask     (uint16, roster presence bitmap)   <-- P1-1
 *   [56-60] rx_ref_ts40      (40-bit, RX instant of the frame this
 *                             beacon used as its clock reference) <-- DS-TWR
 *   [61-62] rx_ref_cycle     (uint16, cycle id of that frame)     <-- DS-TWR
 *   [63-64] tx_err           (int16, LE) — this frame's TX departure
 *                             error, in the SENDER's device time units
 *                             (DTU).  See "TX DEPARTURE ERROR" below.
 *   [65]    zone_id          (uint8, M2) — the zone this anchor belongs
 *                             to; DL_ZONE_ID_NONE (0xFF) = not in any
 *                             zone.  THE TAG BUCKETS BY THIS BYTE: anchors
 *                             of different zones are never differenced
 *                             against each other.
 *   [66]    link_quality     (uint8, M2) — the quality of this anchor's own
 *                             clock-reference edge (0..255).  0 = no
 *                             reference edge yet.
 *   [67]    zone_role        (uint8, M2) — DL_ZONE_ROLE_MEMBER (0) or
 *                             DL_ZONE_ROLE_REF (1).  M7/P0-1: byte [27]
 *                             now carries the SAME encoding, so the two
 *                             can no longer disagree.
 *   [68-72] zone_ref_ts      (5 bytes, 40-bit DTU, M2) — the TX instant of
 *                             THIS anchor's reference anchor's last beacon,
 *                             mapped onto the ZONE time base.  The tag uses
 *                             it to check that all the members of a zone
 *                             really do share one time axis.  Only valid
 *                             when DL_TS_FLAG_ZONE_REF_VALID is set.
 *   [73-74] tail pad 0xCC 0xDD — the FCS slot (see THE FCS SLOT above).
 *                             The DW3210 writes its own 2-byte CRC over
 *                             the last two bytes of every frame, so the
 *                             absorber has to be exactly at the END of
 *                             the frame: the two bytes we write there
 *                             never reach the air, and the receiver
 *                             reads the chip's CRC there.
 *
 * WHY THE ZONE FIELDS GO AT THE END AND NOT INTO THE ROLE BYTE
 * -------------------------------------------------------------------
 * The port plan proposed to re-use the role byte (27) for zone_id,
 * because the Root hierarchy it carried is deleted in M3.  That is right
 * for the END state, but it is wrong for the ORDER of the work: the byte
 * is read and written by the anchor's election logic (fusion_anchor.c) and
 * by the tag's reference detection, and changing its meaning in M2 — before M3
 * removes those readers — would silently corrupt the hierarchy.
 *
 * So M2 only ADDS bytes at the end of the frame.  The old fields stay
 * where they are until the milestone that actually deletes them; only then
 * are the freed bytes reclaimed, and by then the zone fields' offsets have
 * been frozen by the M2 release.
 *
 * M6: the hierarchy IS gone now, and byte 27 kept its wire value
 * (0 = the zone's reference, 1 = a member) — the tag and the gateway
 * both keyed on "== 0", so the encoding stayed.  What went away is the
 * NAME: the field in the anchor is `zone_role`, and the constant was named
 * after the old hierarchy level.  The zone id itself lives in its own byte
 * at the end of the frame ([65]).
 *
 * M7/P0-1: byte 27 is now the MIRROR of the zone role at [67] — same
 * DL_ZONE_ROLE_* values, same polarity.  Two bytes with the same meaning
 * used to disagree on their encoding (27: 0 = reference; 67: 1 =
 * reference), which is exactly the kind of trap that survives review
 * because each side is internally consistent.  The constant is renamed
 * DL_TS_ROLE_IDX (the old name is DELETED, so a missed reader fails to
 * COMPILE instead of silently reading the wrong byte), the polarity is
 * pinned by a compile-time check, and DL_TS_FLAG_ROLE_V2 tells a receiver
 * which encoding the sender used.
 *
 * ⚠️ THIS IS A BREAKING WIRE CHANGE: every node has to be reflashed.
 * A new anchor + an old tag ⇒ the tag reads the role byte with the old
 * polarity and the zone never gets a reference (no TDOA pairs at all).
 * An old anchor + a new tag ⇒ the new tag would take the member for the
 * reference and build its TDOA baseline on the wrong anchor (silently
 * wrong positions).  The ROLE_V2 bit makes the new tag REFUSE an
 * old-format beacon (and say so) instead of inverting the role.
 *
 * WHY THE FRAME USED TO BE 63 BYTES (a real bug, fixed):
 *   The frame was 63 bytes and [61-62] carried rx_ref_cycle — live data
 *   in exactly the FCS slot.  The Root reads those two bytes to
 *   close the DS-TWR round trip, but the chip put its CRC there, so the
 *   Root's DS-TWR never completed
 *   (the cycle-id delta check rejected the CRC), corr_valid stayed
 *   0, no path correction was ever unicasted, and every child anchor
 *   kept its Root->child propagation delay as a constant offset in its
 *   grid placement — a per-anchor bias of tens of metres in the Tag's
 *   TDOA, which collapses the solution towards the centroid.
 *   Note the pad at [50-51] does NOT protect anything: the FCS slot is
 *   at the end of the frame, not 12 bytes before it.
 *
 * TX DEPARTURE ERROR (tx_err, [63-64]):
 *   The instant an anchor's beacon actually leaves the antenna is NOT the
 *   instant it programmed.  Two effects add up:
 *
 *   (1) DX_TIME GRANULARITY.  dwt_setdelayedtrxtime() writes device time
 *       bits [39:8] only, so the programmed instant is FLOORED to a
 *       multiple of 256 DTU (4 ns).  The beacon therefore leaves up to
 *       255 DTU (1.2 m of path!) EARLIER than the grid instant the anchor
 *       aimed at.  The error is -(P & 0xFF) and it is different for every
 *       frame and for every anchor.
 *   (2) DEVICE TX DELAY.  Between the programmed instant and the antenna
 *       there is a fixed pipeline delay δ (a few hundred ns).  Each anchor
 *       has its own δ; the anchor calibrates its own (K_dev) and pulls its
 *       own grid target back by δ̂, so what is left is the residual
 *       δ − δ̂ (a few DTU).
 *
 *   tx_err carries (1) + (2) for THIS frame, in the SENDER's DTU, so the
 *   Tag can remove them from the TDOA observable:
 *
 *       toa_eq = rx_local − slot × slot_eff − tx_err
 *
 *   WHY AN int16 AND NOT A RAW TIMESTAMP: a measured TX stamp lives in the
 *   SENDER's clock, whose offset absorbs the Root→child propagation delay
 *   (tens of metres).  Two anchors' raw stamps therefore CANNOT be
 *   differenced.  What CAN be published across anchors is a small
 *   DEVIATION from the anchor's own grid — a duration, not an instant — and
 *   that is clock-domain free.
 *
 *   WHAT tx_err DOES NOT FIX: the error of the anchor's grid PLACEMENT
 *   (how far its own grid origin sits from the Root's grid).  That is a
 *   per-anchor constant and is handled by the Root's self-calibration.
 *
 * P0-1: the role byte and the slot used to share byte 18 — writing the slot
 *       overwrote the role, so every frame looked like role == slot.
 *       They are now separate bytes with separate indices.
 *
 * P0-4: cycle_id tells the Tag which TDMA round a beacon belongs to.  The
 *       slot-compensated TDOA formula
 *           toa = rx_local - slot × 6.25 ms
 *       only cancels the round origin when all beacons come from the SAME
 *       round; one round of skew is 50 ms = 3.19 M DTU, far beyond the
 *       ±1.06 M DTU acceptance window.  The Tag now only pairs beacons
 *       that carry the same cycle_id.
 *
 * P0-2 (clock domain): tx_timestamp40 used to carry the PREVIOUS frame's
 *       TX instant while the receiver paired it with THIS frame's RX
 *       instant — a whole TDMA period (and the propagation delay) leaked
 *       into the clock offset estimate.  It now carries THIS frame's TX
 *       instant.  For a delayed (on-grid) frame that instant is the
 *       programmed target of dwt_setdelayedtrxtime() and is known exactly
 *       before the frame is built, so flags bit0 (TX_TS_PRECISE) is set.
 *       For an immediate frame (ALOHA / bootstrap) the real TX instant is
 *       only readable after the transmission, so the field holds an
 *       estimate (SPI write + starttx ≈ 30 µs) and the PRECISE bit is
 *       CLEARED — receivers must ignore imprecise timestamps for the
 *       clock model and for the grid origin.
 *
 * DS-TWR: rx_ref_ts40 / rx_ref_cycle let the zone reference close the round
 *       trip with the sender:
 *           (r2 - T1) = prop_R->X + f * (T2 - r1) + prop_X->R
 *       with r1 = the sender's RX instant of the reference frame
 *       (rx_ref_ts40), T1 = that frame's TX instant (known from
 *       rx_ref_cycle), T2 = the sender's TX instant (tx_timestamp40) and
 *       r2 = the reference's RX instant.  The reference solves the
 *       propagation delay and unicasts the correction back
 *       (FUNC_TWR_CORR), so the member can place its own beacon exactly on
 *       the zone grid.
 *============================================================================*/
/*============================================================================
 * THE FCS SLOT — IEEE 802.15.4 CRC-16 (corrected 2026-12-10)
 *
 * The LAST TWO BYTES of every frame this project puts on the air are the
 * FCS slot, and what sits there is NOT our data:
 *
 *   • IEEE 802.15.4 ends every MAC frame with a 2-byte FCS (CRC-16).
 *   • The DW3210 computes it in hardware.  dwt_writetxdata(len, buf, 0)
 *     takes the FULL frame length but copies only len-2 bytes: the chip
 *     writes the CRC over the last two bytes of the buffer we hand it.
 *     Qorvo's own DW3000 example says so in as many words
 *     (API/Src/examples/ex_03a_tx_wait_resp/tx_wait_resp.c:206, note 7):
 *     "dwt_writetxdata() takes the full size of tx_msg as a parameter but
 *      only copies (size - 2) bytes as the check-sum at the end of the
 *      frame is automatically appended by the DW IC."
 *   • The receiver reads the chip's CRC into the last two bytes of the RX
 *     buffer, and RXFLEN is the length we passed to dwt_writetxdata() —
 *     the FCS slot is PART OF the frame length, not something after it.
 *     Qorvo's RX example subtracts FCS_LEN for exactly this reason
 *     (API/Src/examples/ex_02a_simple_rx/simple_rx.c:161).
 *
 * SO: the two bytes we write at the end of a frame NEVER REACH THE AIR.
 * They are not "corrupted" and the chip is not broken — they are simply
 * replaced by the CRC before the frame goes out.  This project used to
 * believe the opposite ("the DW3210 destroys the last two bytes of a
 * frame read back over SPI") and that misdiagnosis cost a real hunt: the
 * P2-M4 review raised length gates and moved pads around because it took
 * a protocol rule for a chip defect.  The CONVENTION (a void pad in the
 * last two bytes) was right all along — it is just the standard 802.15.4
 * frame tail, not a workaround for a broken radio.
 *
 *============================================================================*/
/*============================================================================
 * THE FRAME-LAYOUT HARD CONSTRAINT (R4-7)
 *
 * Every frame this project puts on the air obeys the same five rules.  They
 * are not style — each of them exists because breaking it produced a bug that
 * could not be seen in the code:
 *
 *   1. THE LAST TWO BYTES ARE THE FCS SLOT (the absorber).  The chip writes
 *      the CRC there, so the absorber (0xCC 0xDD) has to be the LAST thing
 *      in the frame — a pad in the middle of the frame protects nothing, and
 *      the field that really needed the room (the beacon's rx_ref_cycle)
 *      was dead for a long time because the pad sat at [50-51] instead of
 *      at the end.  The rule:
 *
 *          DL_TS_TAIL_PAD_IDX + 2 == DL_TIMESYNC_LEN
 *
 *      A frame that grows must move the pad with it, never leave it behind.
 *
 *   2. EVERY LIVE FIELD IS IN FRONT OF THE ABSORBER.  The absorber is the
 *      CRC on the air and garbage on the receiver — a receiver may read it,
 *      but it must never depend on it, and it must never put a live field
 *      behind it.
 *
 *   3. THE LENGTH IS A COMPILE-TIME CONSTANT AND EVERY OFFSET IS A NAMED
 *      CONSTANT.  No magic number may appear in a frame builder: the frame
 *      is read by three different receivers (the tag, the anchor, the
 *      gateway) in three different files, and a hand-typed index in one of
 *      them is a silent corruption of somebody else's data.
 *
 * And the two rules that make a MIXED network survivable:
 *
 *   4. ALL LENGTH CHECKS ARE LOWER BOUNDS (DL_TIMESYNC_MIN_LEN), never
 *      equality.  A frame that grows must not make an older receiver reject
 *      the frame outright.
 *   5. A FIELD IS ONLY MEANINGFUL TOGETHER WITH ITS FLAG.  Every optional
 *      block (the TWTT block, the zone reference stamp, the departure error)
 *      has a flag bit, and a receiver that does not see the flag must ignore
 *      the block — not interpret it.
 *==========================================================================*/
#define DL_TIMESYNC_LEN            86u
/* The length of the PREVIOUS revision of the beacon (67 bytes: the one
 * that carries tx_err and the full slot table).  Parsers that need the
 * tx_err field must test against THIS, not against DL_TIMESYNC_LEN —
 * otherwise a beacon from the 67-byte firmware would be treated as
 * "too short" and its departure error would be dropped, which is a
 * silent loss of a metre of path. */
#define DL_TIMESYNC_V2_LEN         67u
/* The SHORTEST beacon a receiver still accepts.  A beacon sent by an old
 * firmware (63 bytes, no tail pad) is still parsed — it just has a
 * rx_ref_cycle that reads back as the FCS, so the DS-TWR drops that link
 * and everything else keeps working.  That way a half-flashed network
 * degrades instead of going dark.  All frame_len checks are LOWER bounds
 * and use this, never DL_TIMESYNC_LEN. */
#define DL_TIMESYNC_MIN_LEN        63u
#define DL_TS_TAIL_PAD_IDX         84u    /* 2 pad bytes 0xCC 0xDD — the FCS
                                           * slot: the DW3210 writes its CRC
                                           * over the last two bytes of every
                                           * frame, so the absorber has to be
                                           * the last thing in the frame.  It
                                           * MOVES with the frame: see the
                                           * frame-layout hard constraint above. */
#define DL_TS_TX_TS_IDX           10u    /* 5-byte TX timestamp (lower 40 bits)    */
#define DL_TS_FLAGS_IDX           15u    /* bit0 = TX_TS_PRECISE
                                           * bit1 = TX_ERR_VALID
                                           * bit2 = TX_OFFGRID
                                           * bit4 = ZONE_REF_VALID (M2)            */
#define DL_TS_TX_ERR_IDX          63u    /* int16 LE: this frame's TX departure
                                           * error in the sender's DTU             */
#define DL_TS_SLOT_IDX            18u    /* own TDMA slot (255 = unassigned)        */
/* P1-1: the TWTT result of ONE edge, published in the sender's own beacon.
 * The bytes [19-26] were reserved since the hierarchy died (they used to
 * hold the parent's EUI64), so this costs nothing in air time and nothing
 * in the frame length:
 *   [19-20] peer rank  (uint16 LE) — the edge this result belongs to
 *   [21-24] offset     (int32 LE, DTU) — the peer's clock − my clock
 *   [25-26] delay      (uint16 LE, DTU) — the measured one-way delay
 * Only valid while DL_TS_FLAG_TWTT_VALID is set.  The anchor publishes the
 * edge it measured most recently; the host collects the results of all the
 * beacons into a per-edge table.
 *
 * R2: the two bytes [16-17] — which no field had claimed since the
 * hierarchy died — carry the request/answer counters of that edge.  They
 * are the only honest evidence that the link is really TWO-WAY: the
 * presence bitmap only says "I heard it" (one direction, and it survives
 * ten rounds after the anchor is gone).
 *   [16]    n_rsp      (uint8, saturating) — the answers we got back
 *   [17]    n_req      (uint8, saturating) — the pings we sent
 * A verdict needs three answers, so a reader that sees n_rsp = 0 knows the
 * counters are not filled in yet (an old firmware leaves them at 0). */
#define DL_TS_TWTT_NRSP_IDX      16u
#define DL_TS_TWTT_NREQ_IDX      17u
#define DL_TS_TWTT_PEER_IDX      19u
#define DL_TS_TWTT_OFFSET_IDX    21u
#define DL_TS_TWTT_DELAY_IDX     25u

/*============================================================================
 * THE TWO OPPOSITE-SIGNED OFFSETS (R4-6)
 *
 * Two numbers in this project are both called "the offset of an edge", they
 * are measured on the same link, and they have the OPPOSITE SIGN.  Mixing
 * them up is the single most likely mistake somebody makes when reading
 * this code, so they are spelled out here once and for all:
 *
 *   (a) THE CLOCK MODEL'S OFFSET — the one in the anchor's neighbour table
 *       (clock_sync.h: AnchorClockSync.offset_dtu).
 *
 *           offset_dtu = rx_local − factor · tx_peer
 *
 *       "MY clock's reading of the peer's clock", i.e. MY clock minus the
 *       peer's.  It is fitted from a SINGLE frame, and a single frame cannot
 *       tell a long path from a late clock — so the value it converges to is
 *
 *           offset_dtu  ≈  p − δ        (p = the one-way propagation delay)
 *
 *       i.e. the DELAY AND THE PHASE ARE MIXED IN IT.  (Sign: if the peer
 *       transmits LATE by δ, my clock sees its stamp as LATE too, so the
 *       fitted offset carries −δ.)
 *
 *   (b) THE TWTT'S PHASE — the one published at [21-24] and carried in
 *       +TWTT as <offset_dtu>.
 *
 *           ω_AB = [(t2 + t3) − (t1 + t4)] / 2
 *
 *       "THE PEER'S clock minus MINE" — the opposite sign of (a) — and it is
 *       PURE: the round trip separates the phase from the propagation
 *       delay, so ω_AB is the clock phase ALONE (the delay is published
 *       separately at [25-26]).
 *
 * THE RELATION BETWEEN THEM (the one the residual check uses):
 *
 *           p_model = offset_dtu + ω        (the delay the model implies)
 *           r       = p_model − p_twtt      (the residual; 0 while they agree)
 *
 * So: (a) is model-minus-peer with the delay mixed in, (b) is
 * peer-minus-model and pure.  They are NOT the same quantity with the same
 * sign — they are two different measurements of the same edge, and the
 * relation between them is the sum, not the difference.
 *
 * WHY IT MATTERS: writing (b) into (a) — or comparing them with the wrong
 * sign — is what P0-3 originally proposed, and it would have destroyed the
 * clock model instead of improving it.  Nothing in this project writes a
 * TWTT result into offset_dtu.
 *==========================================================================*/
#define DL_TS_ROLE_IDX            27u    /* zone role: DL_ZONE_ROLE_MEMBER (0) or
                                           * DL_ZONE_ROLE_REF (1) — the MIRROR
                                           * of the zone role at [67].  M7/P0-1
                                           * flipped the encoding: it used to be
                                           * "0 = reference, 1 = member".        */
#define DL_TS_SLOT_TABLE_IDX      28u    /* 8 × uint16_t rank, 0 = empty            */
#define DL_TS_COORD_IDX           44u    /* x/y/z coords appended after slot table  */
#define DL_TS_CYCLE_IDX           52u    /* uint16 TDMA cycle counter                */
#define DL_TS_PRESENT_IDX         54u    /* uint16 roster presence bitmap            */

/* Zone mesh fields (M2) — appended at the end, before the tail pad. */
#define DL_TS_ZONE_IDX            65u    /* uint8 zone id (0xFF = none)              */
#define DL_TS_LINK_QUALITY_IDX    66u    /* uint8 quality of my reference edge      */
#define DL_TS_ZONE_ROLE_IDX       67u    /* uint8 DL_ZONE_ROLE_*                     */
#define DL_TS_ZONE_REF_TS_IDX     68u    /* 5-byte reference instant on the zone axis */
#define DL_TS_ZONE_REF_TS_LEN      5u

/*============================================================================
 * R4-4: the per-member RECEPTION COUNTERS — the link rates from timestamps
 *       instead of from the presence bitmap.
 *
 * WHY THE BITMAP CANNOT CARRY A RATE
 * ----------------------------------
 * The presence bitmap at [54-55] says "the sender has heard roster member N
 * at least once in the last DL_PRESENCE_TIMEOUT_MS (500 ms = ten rounds)".
 * A BIT, not a COUNT.  Two consequences:
 *
 *   • a link that is heard once every two seconds still shows "heard" for
 *     500 ms after each reception ⇒ the rate computed from the bitmap
 *     (hits / the reporter's beacons) reads 25% instead of 0.5%;
 *   • a link that has just died keeps its bit for another 500 ms ⇒ the
 *     "one-way link" verdict is late by half a second.
 *
 * The bitmap is the RIGHT thing for the presence union (the gateway needs
 * "is anybody hearing this member", and the 500 ms dwell is what makes that
 * robust against a single lost frame).  It is the WRONG thing for a rate.
 *
 * WHAT IS PUBLISHED INSTEAD
 * --------------------------
 * One byte per roster member: the number of beacons of that member the
 * sender has received, counted since the network was formed (modulo 256).
 * The gateway keeps the previous value of every counter and adds the
 * DIFFERENCE to the window ⇒ the number of receptions in the window is
 * exact, and the rate is receptions / expected.
 *
 * The counter wraps at 256; the gateway reads every beacon of every anchor
 * (20 per second), so at most a handful of receptions happen between two
 * consecutive readings of the same counter and the wrap is unambiguous.
 *
 * The counters are indexed by ROSTER index — bit N of the presence bitmap
 * and byte N of this table mean the SAME anchor, because every member of
 * the zone receives the same ordered roster (NETWORK_START).
 *==========================================================================*/
#define DL_TS_RXCNT_IDX           73u    /* 8 × uint8: receptions per roster member */
#define DL_TS_RXCNT_LEN            8u

/*============================================================================
 * R4-8: the TWTT STATUS byte — why a published TWTT edge is what it is.
 *
 * The status byte does NOT carry a measurement; it says how much the
 * measurement next to it can be trusted.  Without it a receiver cannot tell
 * "the delay is 65535 because the path is longer than the project can
 * publish" from "the delay is 65535 because the field was never filled in".
 *==========================================================================*/
#define DL_TS_TWTT_STAT_IDX       81u    /* uint8, see the bits below               */
#define DL_TS_TWTT_STAT_DELAY_RANGE 0x01u /* the last exchange measured a one-way
                                           * delay OUTSIDE the publishable range
                                           * (> TWTT_MAX_DELAY_DTU = 305 m).  The
                                           * round trip completed — the link IS
                                           * two-way — but the path is longer than
                                           * this project publishes, and the
                                           * published delay is saturated at
                                           * 0xFFFF.  This is a fact about the
                                           * DEPLOYMENT, and it used to be thrown
                                           * away (see §3.23).                     */
#define DL_TS_TWTT_STAT_COLDSTART 0x02u   /* the edge has fewer than three good
                                           * measurements: its clock model has not
                                           * converged yet, so the offset was
                                           * accepted with the 10× COLD-START
                                           * tolerance and the residual is NOT a
                                           * verdict yet.                          */

/*============================================================================
 * R4-2: the AGE of the published TWTT measurement.
 *
 * The anchor publishes the edge it measured MOST RECENTLY, and it rotates
 * through its neighbours — one ping per TDMA round.  The published edge is
 * therefore not necessarily fresh: with four neighbours the same edge is
 * refreshed only every fourth round, and a peer that stopped answering keeps
 * its LAST measurement published for ever.
 *
 * Without an age the receiver cannot tell the two apart: the host showed the
 * "data age" of the SERIAL LINE, which says how long ago the gateway sent it
 * — not how long ago the measurement was made.  A frozen edge looked alive.
 *
 * The field is the age in milliseconds (uint16 LE), saturated at 65535.  It
 * counts from the moment the measurement was taken, so it says exactly how
 * stale the numbers next to it are.
 *==========================================================================*/
#define DL_TS_TWTT_AGE_IDX       82u    /* uint16 LE: the age of the measurement
                                        * in ms, saturated at 65535            */

/* P1-6: how recently a roster member has to have been heard to still count
 * as "present" in the Root's presence bitmap.  A round is 50 ms, so 500 ms
 * is ten rounds — a member that has been silent for that long is gone and
 * has to disappear from the bitmap (and therefore from the host's
 * "missing" list). */
#define DL_PRESENCE_TIMEOUT_MS     500u
#define DL_TS_RX_REF_TS_IDX       56u    /* 5-byte RX instant of the reference frame */
#define DL_TS_RX_REF_CYCLE_IDX    61u    /* uint16 cycle id of that reference frame  */

/* TimeSync frame flags */
#define DL_TS_FLAG_TX_TS_PRECISE  0x01u  /* tx_timestamp40 is exact (delayed TX)    */
#define DL_TS_FLAG_TX_ERR_VALID   0x02u  /* tx_err carries a usable departure error */
#define DL_TS_FLAG_TX_OFFGRID     0x04u  /* this frame did NOT go out on the grid:
                                           * the delayed TX failed (or the frame was
                                           * an immediate/ALOHA one).  Its tx_err is
                                           * meaningless — receivers must drop the
                                           * frame from the TDOA pairing instead of
                                           * poisoning the average with it.        */
#define DL_TS_FLAG_TWTT_VALID     0x40u  /* P1-1: the TWTT block at [19-26] holds a
                                           * usable result — the peer rank, the
                                           * clock offset (peer's clock − mine)
                                           * and the measured one-way delay of
                                           * that edge.  When this bit is clear
                                           * the block is meaningless and the
                                           * receiver must ignore it.            */
#define DL_TS_FLAG_TWTT_REF_BAD   0x80u  /* R2-1: the clock MODEL on the published
                                           * edge has DRIFTED: the residual between
                                           * the model's implied one-way delay and
                                           * the delay the TWTT measured stayed out
                                           * of bounds three times in a row, so the
                                           * edge must not be used as the zone's
                                           * clock reference any more.
                                           * Only the BAD verdict is published —
                                           * "not judged yet" and "judged good"
                                           * look the same on the wire, and the
                                           * counters ([16-17]) tell them apart. */
#define DL_TS_FLAG_ROLE_V2        0x20u  /* M7/P0-1: the role byte at [27] uses
                                           * the DL_ZONE_ROLE_* encoding (0 =
                                           * member, 1 = reference).  Firmware
                                           * that predates the flip used the
                                           * opposite polarity (0 = reference),
                                           * so a receiver MUST look at this bit
                                           * before it interprets [27] — a
                                           * half-flashed network would
                                           * otherwise invert every role.
                                           * Set in EVERY beacon this firmware
                                           * sends.                            */
#define DL_TS_FLAG_ZONE_REF_VALID 0x10u  /* M2: zone_ref_ts40 holds a usable
                                           * reference instant on the zone
                                           * time axis.  When this bit is
                                           * clear the field is meaningless
                                           * and the receiver must ignore it
                                           * (it is 0 on an anchor that has
                                           * no reference edge yet).      */
#define DL_TS_FLAG_COORD_VALID    0x08u  /* the coordinates in this frame are the
                                           * CONFIGURED ones — the anchor really has
                                           * a position, it is not the (0,0,0) of an
                                           * anchor that was never configured.
                                           *
                                           * The Tag's TDOA solve is a DIFFERENCE of
                                           * distances to the anchors, so an anchor
                                           * without a coordinate contributes the
                                           * distance to the ORIGIN — one bogus
                                           * anchor is enough to pull the whole
                                           * solution towards (0,0).  The Tag
                                           * therefore admits only the anchors that
                                           * set this bit to the solve.
                                           *
                                           * The bit is CLEAR after a reboot until
                                           * the host writes the coordinate again
                                           * (the flash persistence of the
                                           * coordinate is a stub — see the F9/F10
                                           * item of the review). */

/*============================================================================
 * ZONE_SYNC frames (P1-1) — the TWTT exchange between two anchors
 *
 * These two codes existed since M2 but NOTHING in the firmware ever sent
 * them (the per-edge clock sync rides on the beacon's own rate/offset
 * fields).  P1-1 gives them their real job: a TWO-WAY TIME TRANSFER
 * between two anchors.
 *
 * WHY A TWTT: the beacon-based clock model measures (propagation delay −
 * clock phase) of every edge it hears — the distance and the clock phase
 * are mixed and cannot be separated.  The zone's abstract time axis (P2)
 * needs the clock phase ALONE, and the per-link ranging residual (P1-3)
 * needs the propagation delay ALONE.  One round trip separates them:
 *
 *      t1 = A's TX instant        (A's clock, travels in the request)
 *      t2 = B's RX of A's frame   (B's clock, travels back in the answer)
 *      t3 = B's TX instant        (B's clock, travels in the answer)
 *      t4 = A's RX of B's frame   (A's clock, local)
 *
 *      Ω_AB = [(t2 + t3) − (t1 + t4)] / 2     the peer's clock − mine
 *      p_AB = [(t2 + t4) − (t1 + t3)] / 2     the one-way propagation delay
 *
 * ⚠️ The stability plan wrote the offset as
 *      Δ_AB = [(t4 − t1) − (t3 − t2)] / 2
 * which is p_AB — the PROPAGATION DELAY, not the clock offset: the two
 * clock offsets cancel in that expression.  See §3.17 of the architecture
 * document for the derivation.
 *
 *   FUNC_ZONE_SYNC_REQ (0xEA) — anchor A → anchor B (unicast), 20 bytes
 *     [0-9]   header (frame ctrl, seq8, pan, dst, src, func)
 *     [10-11] seq          (uint16 LE, the request's number)
 *     [12-16] tx_ts40      (5 bytes, A's TX instant, 40-bit device time)
 *     [17]    flags        (reserved, 0)
 *     [18-19] tail pad 0xCC 0xDD
 *
 *   FUNC_ZONE_SYNC_RSP (0xEB) — anchor B → anchor A (unicast), 29 bytes
 *     [0-9]   header
 *     [10-11] seq          (uint16 LE, the request's seq, echoed)
 *     [12-16] tx_ts40      (5 bytes, B's TX instant)
 *     [17-21] rx_ts40      (5 bytes, B's RX instant of the request)
 *     [22-26] echo_tx_ts40 (5 bytes, the request's tx_ts40, echoed)
 *     [27-28] tail pad 0xCC 0xDD
 *
 * WHY THE ANSWER CARRIES THREE STAMPS: the TWTT needs FOUR instants, and
 * only two of them live on the sender's side.  The plan's sketch of the
 * answer carried B's TX stamp and the echo of A's stamp — t2 was MISSING,
 * and without t2 the clock phase cannot be separated from the distance.
 * The payload therefore carries t3 AND t2 (plus the echo, so that A can
 * verify that the answer belongs to its own request).
 *
 * Both frames go out with a DELAYED TX, so the stamp they carry is exact:
 * the programmed instant (floored to the DX_TIME granularity) plus the
 * calibrated device TX delay — the same expression the beacon publishes.
 *==========================================================================*/
#define FUNC_ZONE_SYNC_REQ_LEN    20u
#define FUNC_ZONE_SYNC_RSP_LEN    29u
#define DL_ZS_SEQ_IDX             10u    /* uint16 LE                        */
#define DL_ZS_TXTS_IDX            12u    /* 5 bytes, 40-bit device time      */
#define DL_ZS_TXTS_LEN             5u
#define DL_ZS_RXTS_IDX            17u    /* 5 bytes (the answer only)        */
#define DL_ZS_ECHO_IDX            22u    /* 5 bytes (the answer only)        */
#define DL_ZS_REQ_PAD_IDX         18u
#define DL_ZS_RSP_PAD_IDX         27u

/*============================================================================
 * TWR correction frame (zone reference → broadcast, variable length)
 *   The zone reference solved the reference↔member propagation delay from
 *   the round trip and tells each member how far its own beacon was off the
 *   grid.  The member shifts its next slot instant accordingly, which
 *   removes the systematic (reference->member propagation delay) bias from
 *   the Tag's slot-compensated TDOA.
 *
 *   M6 note: the port plan asked for this frame to be deleted together with
 *   the Root.  That is WRONG for the zone architecture: the reference is the
 *   only node that knows the round trip, and the correction is exactly what
 *   places the members' beacons on the zone grid.  The frame stays; only the
 *   sender's role changed (Root → zone reference).
 *
 *   The delay is carried in DEVICE TIME UNITS, not centimetres: the DS-TWR
 *   solver works entirely in DTU and a cm round-trip would throw away the
 *   sub-cm resolution (1 cm = 2.132 DTU) — and it keeps the clock-domain
 *   question out of the wire format.  The member's clock differs from the
 *   reference's by f_ref, so the value sent is the delay expressed in the
 *   MEMBER's clock (p_ref / f_ref), which is the unit the member needs to
 *   shift its own grid origin.
 *
 *   P1-3: the corrections of ALL members travel in ONE frame, one batch
 *   per TDMA cycle.  The previous scheme (one unicast per cycle, round
 *   robin over the members) delayed a member's correction by up to N
 *   cycles — 0.64 s for 8 anchors — which made a "2 cycle" freshness
 *   limit impossible and let the path delay go badly stale.  With the
 *   batch every member learns its own delay every cycle.
 *
 *   [0-9]   header (10 B, dst = 0xFFFF broadcast)
 *   [10]    entry count N (1..DL_TWR_CORR_MAX_ENTRIES)
 *   [11]    quality: age of the OLDEST entry, in TDMA cycles
 *   [12..]  N entries of DL_TWR_CORR_ENTRY_LEN bytes:
 *             target_rank  (uint16 LE, the member this correction is for)
 *             corr_dtu     (uint16 LE, reference→member path delay in DTU)
 *
 *   corr_dtu fits in 16 bit: the plausible range is 40..22,000 DTU.
 *
 *   ⚠ THIS FRAME HAS NO ABSORBER: its length is variable
 *   (12 + 4N), so the FCS slot lands on the LAST TWO BYTES of the last
 *   entry — the last member's corr_dtu reads back as the chip's CRC and
 *   is garbage.  Known defect (the code-review report has always flagged
 *   this frame as "no tail pad"); the fix is two pad bytes at the end of
 *   the frame, which shifts nothing else.  See THE FCS SLOT above.
 *============================================================================*/
#define FUNC_TWR_CORR           0xE7u   /* ref → broadcast: path corrections       */
#define DL_TWR_CORR_HDR_LEN     12u    /* header + count + quality               */
#define DL_TWR_CORR_COUNT_IDX   10u
#define DL_TWR_CORR_QUAL_IDX    11u
#define DL_TWR_CORR_ENTRY_IDX   12u
#define DL_TWR_CORR_ENTRY_LEN   4u     /* rank (u16) + corr_dtu (u16)            */
#define DL_TWR_CORR_MAX_ENTRIES 8u
#define DL_TWR_CORR_MAX_LEN     (DL_TWR_CORR_HDR_LEN \
                                 + DL_TWR_CORR_ENTRY_LEN * DL_TWR_CORR_MAX_ENTRIES)

/* Plausible reference→member path delay, in DTU (member clock):
 *   0.2 m = 42.6 DTU .. 100 m = 21,320 DTU. */
#define DL_TWR_CORR_MIN_DTU     40u
#define DL_TWR_CORR_MAX_DTU     22000u

/* Freshness limit (P1-3): if our own entry has not been refreshed for more
 * than this many TDMA cycles, the correction is stale — the path delay may
 * have changed (the anchor moved) — and the member leaves the grid. */
#define DL_TWR_CORR_MAX_AGE_CYCLES 2u

/*============================================================================
 * Clock Feedback frame layout (Observer → unicast, 27 bytes payload)
 *   [0-9]   header (10 B, dst = target anchor EUI64)
 *   [10-17] dst_eui64 (8 B, mirror of header dst for clarity)
 *   [18]    func = 0xED
 *   [19-22] error_ticks     (int32 LE, signed, DW3000 ticks)
 *   [24-25] confidence      (uint16 LE, 0..65535)
 *============================================================================*/
#define DL_FEEDBACK_LEN            27u
#define DL_FB_ERROR_TICKS_IDX      19u
#define DL_FB_CONFIDENCE_IDX       24u

/*============================================================================
 * Tag Position Report (32 bytes -- see DL_POS_REPORT_LEN)
 *   [0-1]   frame type 0x41 0x88
 *   [2]     sequence (per tag, incremented per report)
 *   [3-4]   source EUI64 tag 0xCA 0xDE
 *   [5-6]   destination (0xFFFF = broadcast)
 *   [7-8]   source id (CRC16 over the tag's 96-bit STM32 UID)
 *   [9]     FUNC_DL_POS_REPORT
 *   [10-11] int16 x_cm (solved by the tag)
 *   [12-13] int16 y_cm
 *   [14-15] int16 z_cm
 *   [16-17] uint16 quality (0..1000, HIGHER IS BETTER; 65535 = no solution)
 *   [18-19] uint16 fw_version
 *   [20]    uint8 flags   (see DL_POS_FLAG_* below)
 *   [21]    uint8 rms_mm  (the residual in millimetres, 255 = saturated)
 *   [22]    uint8 zone_id (M2: the zone this fix was solved in,
 *                          DL_ZONE_ID_NONE = no valid zone)
 *   [23]    uint8 flags2  (see DL_POS2_FLAG_* below — the MOTION flags)
 *   [24-25] int16 vx_cm_s (P2-4: the velocity of the tag, cm/s.
 *                          P2-8: when DL_POS2_FLAG_VEL_VALID is NOT set
 *                          this field carries the MAGNITUDE the refused
 *                          fit claimed instead -- "the fit said 30000
 *                          cm/s" -- and [26-27] is then 0.  The direction
 *                          of a refused fit is the direction of noise and
 *                          is not published.)
 *   [26-27] int16 vy_cm_s
 *   [28-29] uint16 age_ms (P2-4/P2-7: the age of the MEASUREMENT the
 *                          fix was solved from, in milliseconds -- NOT
 *                          "how far the position was carried".  The
 *                          position is carried by the velocity times this
 *                          age, and it is carried only when the velocity
 *                          fit was accepted; whether it was carried is
 *                          what DL_POS2_FLAG_EXTRAPOLATED says.  The age
 *                          itself is reported on every frame, so a
 *                          consumer can tell how old a fix is even when
 *                          the tag did not move it.)
 *   [30-31] pad 0xCC 0xDD (the FCS slot — see THE FCS SLOT above)
 *
 * THE QUALITY SCALE
 * ------------------
 * quality is a SCORE, not a residual: 1000 is the best possible fix and 0
 * is worthless.  It is the product of FOUR factors,
 *
 *     q = q_residual * q_inliers * q_redundancy * q_noise / 1e9
 *     q_residual  = 1000 * clamp(1 - rms_cm/50, 0, 1)
 *     q_inliers   = 1000 * n_inlier / n_measurements
 *     q_redundancy= 500 (2 measurements) / 750 (3) / 1000 (4 or more)
 *     q_noise     = the measured noise of the measurements (R3)
 *
 * so a fix that is geometrically tight but rests on two out of six
 * measurements does not score well, and neither does a fix whose TDOAs
 * agree with each other but are noisy.  65535 is the "no solution" marker
 * and is NOT a quality value.
 *
 * The thresholds the host bands the score with live in this file too
 * (DL_Q_GOOD / DL_Q_OK / DL_Q_OUTLIER, see below) — the gateway reports
 * them (AT+CALIB?) and the host asks for them.  One scale, one meaning,
 * one set of numbers.
 *
 * (Before this was pinned down, the tag sent the residual in millimetres
 * under the name "quality" -- so a BIG number meant a BAD fix -- while the
 * host read it as "higher is better".  The host therefore threw away the
 * good fixes and kept the bad ones.  One scale, one meaning, from here on.)
 *
 * THE FLAGS
 * ---------
 * DL_POS_FLAG_Z_VALID is the honest answer to "is this height measured?":
 * with coplanar anchors the vertical direction carries no information at
 * all, and the solver then reports the plane of the anchors as the height.
 * That number is NOT a measurement and must not be used as one; the flag
 * says so.
 *
 * The frame grew from 22 to 24 bytes so that the flags and the residual
 * sit BEFORE the trailing pad, and from 24 to 26 bytes in M2 for the
 * zone_id.  The DW3210 writes its CRC over the LAST TWO BYTES of every
 * frame, so the pad has to stay at the very end.
 *
 * P2-4: it grew again, to 32 bytes, for the MOTION of the tag: the
 * position of a moving tag is carried forward to the present (P0-M1), and
 * a consumer that cannot tell a measured fix from a carried-forward one
 * is drawing a path the tag never walked.  So the report now carries the
 * second flag byte (DL_POS2_FLAG_*), the velocity and the age of the
 * extrapolation.  The old flags byte was FULL (all eight bits spoken
 * for), which is why the motion flags went into a byte of their own
 * instead of stealing bits from the height flags.
 *
 * The pad moved with the growth: it is at [30-31], the last two bytes of
 * the frame, which is where the FCS lands.  (Before this change it
 * sat at [23-24] of a 26-byte frame, so one of the two FCS bytes
 * fell on the payload's tail and not on the absorber.)
 *
 * The tag is a pure receiver in the TDMA grid.  Its report goes out in the
 * GUARD TIME OF SLOT 0: slot 0 belongs to the Root alone, so the interval
 * between the end of the Root's beacon and slot 1's beacon is guaranteed to
 * be free of any anchor transmission — no matter how many anchors are in the
 * network.  The tag therefore needs no slot of its own, and the anchor slot
 * table (8 anchors / 50 ms round / 100 ms super-cycle / 20 Hz) is untouched.
 *
 * The report instant is measured from the arrival of the ROOT's beacon at the
 * tag (rx_local), i.e. from the round origin itself:
 *
 *     report = root_rx_local + TAG_REPORT_DELAY_US + ALOHA jitter
 *
 * with DELAY + JITTER < DL_SLOT_DTU_US (6.25 ms), so the report always lands
 * inside slot 0's guard and never disturbs an anchor's reception.  With
 * DELAY = 2.2 ms and JITTER = 3.5 ms the last report leaves 0.55 ms of
 * margin before the next anchor's beacon.
 *
 * The position in the report is solved BY THE TAG; the gateway only relays
 * it.  The precision of the TX instant therefore does not affect the
 * accuracy of the position at all — the delayed TX exists only to place the
 * frame inside the guard window.
 *==========================================================================*/
#define DL_POS_REPORT_LEN          32u
/* The header of the position report: [0-1] type, [2] seq, [3-4] source
 * tag, [5-6] destination, [7-8] source id, [9] FUNC.
 *
 * P3-11: EVERY offset below is counted from the FIRST BYTE of the frame.
 * They have nothing to do with the gateway's own frame header -- the two
 * headers merely have the same SHAPE (FC[2] SEQ[1] PAN[2] DST[2] SRC[2]
 * FUNC[1]) and the same length, and the position report borrows the shape
 * so that the gateway can read it with the same parser.
 *
 * That coincidence used to be unprotected: change the length of either
 * header and every offset below shifts SILENTLY -- no compile error, no
 * runtime complaint, just a gateway that reads the wrong bytes.  So the
 * two lengths are compared at COMPILE TIME (see the dl_pos_hdr_len_check
 * typedef in fusion_tag.c and gateway_cmd.c) and the parity check keeps
 * comparing them as well. */
#define DL_POS_HDR_LEN            10u
/* P2-4: the MOTION part of the report.  The offsets are absolute (from the
 * first byte of the frame), the way DL_POS_ZONE_IDX is. */
#define DL_POS_FLAGS2_IDX          23u
#define DL_POS_VX_IDX              24u   /* int16 LE, cm/s */
#define DL_POS_VY_IDX              26u   /* int16 LE, cm/s */
#define DL_POS_AGE_MS_IDX          28u   /* uint16 LE, ms */
#define DL_POS_TAIL_PAD_IDX        30u   /* the two absorber bytes (the FCS
                                           * slot — see THE FCS SLOT above)  */
/* The zone the fix was solved in (M2).  DL_ZONE_ID_NONE means "this report
 * carries no position" — the consumer must not draw it. */
#define DL_POS_ZONE_IDX            22u
/* --- how LONG a report has to be before a field may be READ -------------
 *
 * The report has grown three times (22 -> 24 -> 26 -> 32 bytes) and the
 * DW3210 writes its CRC over the LAST TWO bytes of every frame — the FCS
 * slot.  So in each format the two bytes at its end are the FCS, and a
 * field that sits behind them in a LONGER format reads back as the CRC in
 * a shorter one:
 *
 *   - the ZONE is at [22].  In the 24-byte format the absorber was at
 *     [22-23] -- so in a 23/24-byte frame the zone IS one of the two
 *     FCS bytes: a random zone.  A tag that suddenly reads as
 *     "solved in zone 3" is a tag whose coordinates are about to be
 *     read in the WRONG coordinate system.  The zone is therefore only
 *     read from a frame of at least DL_POS_MIN_ZONE_LEN (26) bytes,
 *     the first format that carried it with a clean absorber behind
 *     it.
 *   - the MOTION fields sit at [23..29].  They are only read from a
 *     FULL DL_POS_REPORT_LEN (32) frame: in a shorter one the tail of
 *     the age is missing (or is the CRC), and the age would be read as a
 *     random large number (which then extrapolates the position by
 *     metres).
 *
 * These are the ONLY thresholds: a consumer that wants a field has to
 * ask for it by name, and gets "not there" instead of noise. */
#define DL_POS_MIN_ZONE_LEN       26u
/* The zone of a report, or DL_ZONE_ID_NONE when the frame is too short to
 * carry one.  ONE place decides it, so that the gateway and the host
 * test cannot drift apart. */
static inline uint8_t dl_pos_frame_zone(const uint8_t *f, uint16_t len)
{
    if (len < (uint16_t)DL_POS_MIN_ZONE_LEN) {
        return (uint8_t)DL_ZONE_ID_NONE;
    }
    return f[DL_POS_ZONE_IDX];
}
/* Does this frame carry the MOTION part at all?  Only a FULL frame
 * does -- see the note above. */
static inline int dl_pos_frame_has_motion(uint16_t len)
{
    return (len >= (uint16_t)DL_POS_REPORT_LEN);
}
static inline uint8_t dl_pos_frame_flags2(const uint8_t *f, uint16_t len)
{
    if (!dl_pos_frame_has_motion(len)) {
        return (uint8_t)0;
    }
    return f[DL_POS_FLAGS2_IDX];
}
static inline int16_t dl_pos_frame_vx(const uint8_t *f, uint16_t len)
{
    if (!dl_pos_frame_has_motion(len)) {
        return (int16_t)0;
    }
    return (int16_t)(f[DL_POS_VX_IDX] |
                     ((uint16_t)f[DL_POS_VX_IDX + 1] << 8));
}
static inline int16_t dl_pos_frame_vy(const uint8_t *f, uint16_t len)
{
    if (!dl_pos_frame_has_motion(len)) {
        return (int16_t)0;
    }
    return (int16_t)(f[DL_POS_VY_IDX] |
                     ((uint16_t)f[DL_POS_VY_IDX + 1] << 8));
}
static inline uint16_t dl_pos_frame_age_ms(const uint8_t *f, uint16_t len)
{
    if (!dl_pos_frame_has_motion(len)) {
        return (uint16_t)0;
    }
    return (uint16_t)(f[DL_POS_AGE_MS_IDX] |
                      ((uint16_t)f[DL_POS_AGE_MS_IDX + 1] << 8));
}

/* P2-6: a float into one of the report's 16-bit fields -- CLAMPED, never
 * wrapped.
 *
 * A plain C cast does NOT saturate: 40000 cm/s becomes -25536 cm/s, a
 * NEGATIVE speed that the host would use to move the tag BACKWARDS.  The
 * comment above the assignment used to promise "clamped to what the field
 * can hold" while the code did not clamp.
 *
 * Today the fit's own ceiling (1000 cm/s) keeps the value in range, but
 * that ceiling is a CONSTANT, not a guarantee: change it and the wrap comes
 * back.  So the clamp happens where the conversion happens -- and it lives
 * HERE, in the protocol header, so that the tag, the gateway and the host
 * test all use ONE definition of it.
 *
 * A NaN or an infinity is not a number and has no sign: it becomes 0, the
 * honest answer ("no velocity", "no position").  The NaN test has to come
 * FIRST, because every comparison with NaN is false. */
static inline int16_t dl_pos_i16(float v)
{
    if (!(v == v)) {              /* NaN — the only test that is true of it */
        return (int16_t)0;
    }
    if (v > 32767.0f) {
        return (int16_t)32767;
    }
    if (v < -32768.0f) {
        return (int16_t)-32768;
    }
    return (int16_t)v;
}
/* The same for an unsigned 16-bit field (the age). */
static inline uint16_t dl_pos_u16(float v)
{
    if (!(v == v)) {              /* NaN */
        return (uint16_t)0;
    }
    if (v > 65535.0f) {
        return (uint16_t)65535;
    }
    if (v < 0.0f) {
        return (uint16_t)0;
    }
    return (uint16_t)v;
}
#define TAG_REPORT_DELAY_US       3000u  /* 3.0 ms after the guard start      */
/* The ALOHA jitter spreads the reports of the tags that share the guard
 * time of slot 0.  The window used to be 2.0 ms, i.e. the reports of N tags
 * were crammed into 2 ms of a 4.25 ms window — with more than a handful of
 * tags the collisions were the rule, and a collided report is lost AND
 * corrupts the reception of the anchor that is speaking at that moment.
 *
 * P1-5: the window was too narrow.  With DELAY = 2.2 ms and JITTER =
 * 3.5 ms the last report left only 0.55 ms before the next anchor's
 * beacon -- barely enough to program the delayed TX (~300 us of SPI
 * writes), so reports were dropped or had to be sent immediately, in the
 * middle of the guard time.
 *
 * The window is now 3.0 .. 4.2 ms (DELAY = 3.0 ms, JITTER = 1.2 ms),
 * which leaves 2.05 ms of margin before the next anchor's beacon at
 * 6.25 ms: room for the delayed TX to be programmed, for a retry, and
 * for the frame itself to be on the air.
 *
 * This is the cheap half of the fix.  The proper one is a per-tag uplink
 * schedule (each tag gets its own slot inside the guard time), which is
 * out of scope for now. */
#define TAG_REPORT_JITTER_US      1200u  /* ALOHA jitter between tags        */
#define TAG_REPORT_QUALITY_NONE  65535u  /* "no solution" marker             */
#define DL_MAX_ANCHORS             8u     /* Backward-compat for tdoa_solver.c */

/* The quality thresholds — ONE source of truth (R6/H7).
 *
 * The tag sends a quality SCORE on 0..1000 (see "THE QUALITY SCALE"
 * above).  These are the bands the host bands it with:
 *
 *     q >= DL_Q_GOOD      a good fix
 *     q >= DL_Q_OK        usable
 *     q >= DL_Q_JUMP_MIN  usable at all (the jump protection's bar)
 *     q <  DL_Q_OUTLIER   rejected — the position is not taken
 *
 * They used to live in the host only, and they were calibrated for the
 * OLD three-factor scale.  Since R3 the score has four factors and the
 * same fix scores LOWER, so the numbers were stale (a good fix fell into
 * the "ok" band).
 *
 * They live here now, and the gateway REPORTS them
 * (AT+CALIB? -> +CALIB,<good>,<ok>,<outlier>,<calib_id>,<jump_min>), so the host
 * asks the gateway which numbers it should use instead of carrying a
 * second copy that can drift.  DL_Q_CALIB_ID is the version of the
 * calibration set: it lets the host tell whether the numbers it got are
 * the ones it expects.
 *
 * The numbers themselves are DATA, not taste: they come from
 * sim/q_calib.py, which runs the scenarios, splits the fixes into good
 * and bad ones and takes the percentiles of the two populations.  Re-run
 * it after changing the quality model.  (The simulator itself is not in
 * the repository yet — the working copy's sim/ directory — so the script
 * has to travel with it; the numbers below are the calibration set 2.)
 *
 * Calibration set 2 (2026-12): 1580 fixes of the static scenarios, of
 * which 1238 are good (horizontal error <= 50 cm) and 106 are bad
 * (>= 100 cm).  DL_Q_OUTLIER = the p90 of the bad fixes (they all score
 * 0 — their TDOAs do not agree), DL_Q_OK = the p50 and DL_Q_GOOD = the
 * p90 of the good fixes.  With these numbers 100% of the bad fixes are
 * rejected and only 9.8% of the good ones (the hand-tuned 700/400/300
 * threw 25.3% of them away).
 *
 * R7-A: DL_Q_OUTLIER and the jump protection are TWO DIFFERENT
 * questions, and they were sharing one number — which broke both.
 *
 *   DL_Q_OUTLIER  "is this fix worthless at all?"  A fix below it is
 *                 rejected and its position is not taken.  In calibration
 *                 set 2 every bad fix scores exactly 0 (min = max = p90
 *                 = 0), so "q < DL_Q_OUTLIER" is "q == 0" there.
 *
 *   DL_Q_JUMP_MIN "may this jump be believed?"  This one belongs to the
 *                 jump protection (a fix that moved further than the tag
 *                 could physically have moved).  A jump is only an
 *                 outlier when the quality is this low; a fix with a
 *                 middling quality may really be a tag that moved, or a
 *                 zone handover, and rejecting it would throw away good
 *                 fixes.
 *
 * With DL_Q_OUTLIER = 1 the jump protection degenerated into "q == 0",
 * i.e. into the rejection bar itself, and so it never fired on its own:
 * a garbage fix that happened to land near the previous position was
 * smoothed into the trail as if it were good.  DL_Q_JUMP_MIN is the p10
 * of the good fixes (calibration set 2: 4) — 90% of the good fixes are
 * above it, so the jump protection only fires on fixes that are
 * worthless anyway.
 *
 * The order the host relies on: outlier < jump_min <= ok <= good.
 *
 * Calibration set 3 (R7-A) is set 2's data plus the jump protection's
 * bar, so the version went from 2 to 3: a host that sees a different
 * id knows the numbers it got come from a different set and does not
 * use them blindly (see the host's calib_id gate). */
#define DL_Q_GOOD                  956
#define DL_Q_OK                    497
#define DL_Q_OUTLIER               1
#define DL_Q_CALIB_ID              3
#define DL_Q_JUMP_MIN              4

/* The flags byte of the position report ([20]). */
#define DL_POS_FLAG_Z_VALID      0x01u  /* the height was measured, not the
                                         * anchor plane (i.e. the anchors
                                         * were NOT coplanar and the 3D solve
                                         * carried real vertical information)
                                         * AND its own uncertainty (the
                                         * Cramer-Rao bound sigma_z) was small
                                         * enough to be worth publishing
                                         * (R7-M2 / P1-A).  Without this bit
                                         * the height is NOT a measurement:
                                         * it is the anchor plane, or a height
                                         * the geometry could not pin down
                                         * (see DL_POS_FLAG_Z_UNCERTAIN).
                                         * (R7-M3 / P0-M3) the bit means
                                         * "measured in THIS frame": a height
                                         * that was measured earlier and kept
                                         * (DL_POS_FLAG_Z_HELD) does NOT set
                                         * it.  */
#define DL_POS_FLAG_SOLVE_VALID  0x02u  /* the position is a fresh solution
                                         * (not the "no solution" marker)   */
#define DL_POS_FLAG_3D_SOLVED    0x04u  /* the frame is published as a 3D
                                         * one: the network's STATE is a 3D
                                         * one.  (R7-M3 / P0-M3) inside the
                                         * grace period of the hysteresis the
                                         * fit of this very frame fell back to
                                         * the horizontal plane, but the state
                                         * has not flipped yet -- and a one
                                         * frame fallback is noise, not
                                         * geometry.  The x/y of such a frame
                                         * are the horizontal ones; the height
                                         * is the last measured one
                                         * (DL_POS_FLAG_Z_HELD).             */
#define DL_POS_FLAG_DEGRADED     0x08u  /* the tag is alive but has NO
                                         * network: the Root is down, so
                                         * there is no solve and no TDOA
                                         * reference.  The report goes out
                                         * at a reduced rate, so the gaps in
                                         * the sequence number are DELIBERATE
                                         * and must not be counted as lost
                                         * frames by the consumer.         */
#define DL_POS_FLAG_2D_FALLBACK  0x10u  /* the network's STATE left the 3D
                                         * one: the 3D solve was REFUSED
                                         * (singular or badly conditioned
                                         * normal matrix) and the fix fell
                                         * back to the horizontal plane.
                                         * Without this
                                         * bit a 2D fix is a normal one --
                                         * coplanar anchors, or too few
                                         * anchors for a 3D fit; with it, it
                                         * says the geometry was not fit for
                                         * a 3D fix at all, and waiting will
                                         * not change that.
                                         * (R7-M3 / P0-M3) the state needs
                                         * DL_TDOA_Z_EXIT_FRAMES consecutive
                                         * refused frames to flip, so a single
                                         * refused frame does not set it.     */
#define DL_POS_FLAG_Z_UNCERTAIN 0x20u  /* the 3D solve RAN and is the better
                                         * fit, but the height's own
                                         * uncertainty (the Cramer-Rao bound
                                         * sigma_z of the height at the
                                         * published position) was larger
                                         * than DL_TDOA_SIGMA_Z_MAX_CM: the
                                         * height was NOT observed well enough
                                         * to be published as a measurement,
                                         * so Z_VALID is NOT set.  The x/y
                                         * are still the 3D fit and are as
                                         * good as any.  (R7-M2 / P1-A)
                                         * (R7-M3 / P0-M3) the PUBLISHED z
                                         * is then either the fit's own
                                         * uncertain height (when no height
                                         * has ever been measured) or the
                                         * last measured one -- the Z_HELD
                                         * bit says which of the two it
                                         * is.                               */
#define DL_POS_FLAG_Z_HELD      0x40u  /* the published height is the LAST
                                         * MEASURED height, kept because this
                                         * frame could not measure one (the
                                         * 3D fit was refused and the fix
                                         * fell back to the horizontal
                                         * plane).  The value is a real
                                         * measurement, but not of THIS
                                         * frame -- so Z_VALID is NOT set.
                                         * (R7-M3 / P0-M3)                  */
#define DL_POS_FLAG_Z_REFERENCE 0x80u  /* the published height is the PLANE
                                         * of the anchors: no height has ever
                                         * been measured in this network, so
                                         * this is a reference, not a
                                         * measurement.  (R7-M3 / P0-M3)    */
#define DL_POS_FLAG_ALL          0xFFu

/* The SECOND flag byte of the position report ([23]).
 *
 * The first byte was full — all eight of its bits are spoken for (see
 * above) — and stealing a bit from the HEIGHT flags would have taken
 * away the answer to "is this height a measurement?", which is a question
 * that has to keep being answerable.  So the motion flags got a byte of
 * their own (P2-4).
 *
 * WHY THEY EXIST: the tag carries the position of a MOVING tag forward
 * to the present (P0-M1).  A position that was carried forward is a
 * different kind of number than one that was measured where it stands:
 * it is the solution of an older window plus a velocity times an age,
 * and it is least trustworthy exactly where it matters most — when the
 * tag turns or changes speed.  A consumer that cannot tell the two
 * apart draws a path the tag never walked, and a navigation stack that
 * does not know will treat the carried-forward point as a measured one.
 *
 * A tag that runs the old firmware sends a 26-byte report: there is no
 * second flag byte, and the gateway reads the missing bytes as "no
 * motion", which is the right default (an old tag never extrapolates). */
#define DL_POS2_FLAG_EXTRAPOLATED 0x01u  /* the position was CARRIED FORWARD:
                                         *   it is the solution of an older
                                         *   window moved by the fitted
                                         *   velocity.  The consumer must not
                                         *   treat it as a measurement of
                                         *   where the tag is right now.     */
#define DL_POS2_FLAG_SPEED_CAPPED 0x02u  /* a velocity fit said the tag goes
                                         *   faster than DL_MOTION_MAX_SPEED_CMS
                                         *   (1000 cm/s), so the fit was
                                         *   REFUSED and the position was NOT
                                         *   moved.  It is a diagnostic: it
                                         *   says the drift of the TDOA series
                                         *   was not describable as the motion
                                         *   of a tag.  (P0-M1 / P1-1)       */
#define DL_POS2_FLAG_VEL_VALID    0x04u  /* vx, vy and age_ms carry real
                                         *   numbers.  Without this bit they
                                         *   are zero, and the consumer must
                                         *   not divide by them or draw a
                                         *   velocity arrow of length zero.  */
#define DL_POS2_FLAG_ALL          0xFFu

/* P1-2: how far the position has to be CARRIED FORWARD before the report
 * admits that it was.
 *
 * The flag used to say "there was a window, so the position was carried
 * forward" -- which is true of EVERY frame of every tag that has ever been
 * seen, because the middle of the window is always about 175 ms older than
 * the report.  What a consumer actually wants to know is "is this point a
 * MEASUREMENT of where the tag stands, or an old fix pushed forward by a
 * fitted velocity?"  A displacement of one or two centimetres is not
 * something anybody has to know about; a displacement of forty is.
 *
 * So the flag is decided by the DISPLACEMENT and the velocity flag by the
 * FIT: they say two different things and are no longer tied together.  A
 * frame whose velocity is a real fit but whose displacement stayed below
 * this threshold says "the velocity is real, the position barely moved" --
 * which is exactly what happened, and a consumer may use the velocity
 * (to draw an arrow, to carry its own dead reckoning forward) without
 * having to treat the position as an old fix.
 *
 * (The threshold is a DISPLACEMENT and not a speed: the age of the
 * measurement changes from frame to frame, and what the consumer has to
 * know is how far the point moved.) */
#define DL_POS2_EXTRAP_MIN_CM       2.0f

/* P3-12: WHY the velocity fit was refused.
 *
 * DL_POS2_FLAG_SPEED_CAPPED is a two-state answer to a five-state
 * question.  It says "the fit said the tag goes faster than a robot can"
 * -- but a fit can be refused for four other reasons, and an operator who
 * sees a report full of SPEED_CAPPED cannot tell "the robot really is
 * that fast" from "the fit fell apart".  The two are very different
 * faults and they are fixed in different places.
 *
 * So the second flag byte carries the reason of the refusal in three bits
 * (bit 3 to bit 5), and SPEED_CAPPED stays as the compatible alias of
 * SPEED_CAP: a consumer that only knows the old bit still learns the one
 * thing it knew before.
 *
 *   NONE            the fit was used (or no fit was needed at all)
 *   GEOM            the geometry cannot separate the two components of the
 *                   velocity: too few equations, no direction, or a
 *                   degenerate normal matrix
 *   RESIDUAL        the model (a straight line) does not describe the
 *                   measured drifts -- the tag turned, or the drifts are
 *                   noise
 *   NOT_SIGNIFICANT the fitted velocity is not bigger than the noise alone
 *                   would produce, so it is a noise and must not move the
 *                   position
 *   SPEED_CAP       the fit said the tag goes faster than
 *                   DL_MOTION_MAX_SPEED_CMS (1000 cm/s) -- the same thing
 *                   DL_POS2_FLAG_SPEED_CAPPED says
 *
 * The reason is the FIRST check that refused the fit, in the order the
 * checks run in tdoa_motion.h.  A fit that is over the speed ceiling AND
 * over the residual limit says RESIDUAL (that is the check that refused
 * it) while still raising SPEED_CAPPED (the speed really was over the
 * ceiling) -- both are true, and the consumer is told both. */
#define DL_POS2_FLAG_REJECT_SHIFT   3u
#define DL_POS2_REJECT_NONE            0u
#define DL_POS2_REJECT_GEOM            1u
#define DL_POS2_REJECT_RESIDUAL        2u
#define DL_POS2_REJECT_NOT_SIGNIFICANT 3u
#define DL_POS2_REJECT_SPEED_CAP       4u

/*============================================================================
 * P3: WHICH FORMAT is this report?
 *
 * The report has grown three times (22 -> 24 -> 26 -> 32 bytes) and every
 * tag that runs an older firmware still sends the older layout.  A consumer
 * that reads the fields by their OFFSET cannot tell the layouts apart: the
 * offsets are the same, but the MEANING of the tail is not -- in the
 * 26-byte layout there is no second flag byte at all, and the two bytes
 * that follow the zone are the absorber (the FCS slot — see THE FCS SLOT).
 *
 * So the second flag byte carries a two-bit FORMAT VERSION (bit 7..6):
 *
 *   0  LEGACY   the 26-byte report: a flag byte without a version, no
 *                motion fields, no extrapolation.  A tag that runs the old
 *                firmware sends this -- its byte 23 is zero.
 *   1  CURRENT  the 32-byte report of today, with the motion fields.
 *   2, 3        RESERVED.  A consumer MUST refuse to interpret a report of
 *                a version it does not know: the bytes it would read are
 *                not the ones it thinks they are.
 *
 * The version is only believable in a frame long enough to carry it, so a
 * SHORT frame is LEGACY by definition -- which is also what a tag that runs
 * the old firmware sends.
 *
 * (The version could not be given the whole of bit 6 and bit 7 alone: the
 * reject reason of P3-12 needs three bits, and 3 + 3 + 2 = 8 is exactly
 * the second flag byte.  The NO_DATA reason that was proposed for bit 6
 * would have collided with the version field -- one of the two had to go,
 * and the version is the one that says what the OTHER bits mean.)
 *==========================================================================*/
#define DL_POS2_FLAG_FORMAT_SHIFT  6u
#define DL_POS2_FORMAT_MASK        3u
#define DL_POS2_FORMAT_LEGACY      0u
#define DL_POS2_FORMAT_CURRENT     1u
/* The bits of the second flag byte that carry CONTENT (the motion flags
 * and the reject reason).  The two bits above them carry the format
 * version, so the content is masked off before the version is put in --
 * a stray bit in the content must not be able to change the version. */
#define DL_POS2_FLAG_CONTENT_MASK  0x3Fu

/* Which format is this report?  ONE place decides it, so that the tag,
 * the gateway, the host test and the simulator cannot drift apart.
 *
 * A frame that is not long enough to carry the version is LEGACY (the old
 * firmware), and a frame whose version bits say 2 or 3 is a version this
 * firmware does not know -- the caller must not read the motion out of
 * it. */
static inline uint8_t dl_pos_frame_format(const uint8_t *f, uint16_t len)
{
    if (!dl_pos_frame_has_motion(len)) {
        return (uint8_t)DL_POS2_FORMAT_LEGACY;
    }
    return (uint8_t)((f[DL_POS_FLAGS2_IDX] >> DL_POS2_FLAG_FORMAT_SHIFT) &
                     DL_POS2_FORMAT_MASK);
}

/* The quality scale of the position report ([16-17]). */
#define DL_POS_QUALITY_MAX      1000u   /* the best possible fix            */
#define DL_POS_QUALITY_NONE     65535u  /* "no solution" (same as TAG_REPORT_QUALITY_NONE) */
#define DL_POS_RMS_MM_MAX        255u   /* the residual byte saturates here */

/* The residual at which the residual factor of the quality reaches zero. */
#define DL_POS_RMS_ZERO_CM        50u

/*============================================================================
 * Per-anchor position entry (7 bytes, int16 cm — full field range)
 *   [0]     anchor_id  (uint8)
 *   [1-2]   x_cm       (int16 LE, cm)
 *   [3-4]   y_cm       (int16 LE, cm)
 *   [5-6]   z_cm       (int16 LE, cm)
 *============================================================================*/
#define DL_ANCHOR_ENTRY_SIZE  7u

/* TDOA conversion: 1 DW3000 device time unit ≈ 15.65 ps ≈ 0.46907 cm.
 * M1/M6: the number lives in ONE place only — shared_defines.h's
 * CM_PER_DTU_F.  The old alias here was removed in M6: nothing used it,
 * and a second name for the same constant is a second place to forget. */

typedef struct {
    uint16_t id;    /* anchor rank (16-bit to support ranks > 255) */
    int16_t  x_cm;
    int16_t  y_cm;
    int16_t  z_cm;
} dl_anchor_entry_t;

/*============================================================================
 * Inline pack/unpack helpers
 *============================================================================*/
static inline void pack_anchor_entry(uint8_t *buf, const dl_anchor_entry_t *a)
{
    buf[0] = (uint8_t)( a->id        & 0xFF);
    buf[1] = (uint8_t)((a->id >> 8)  & 0xFF);
    buf[2] = (uint8_t)( a->x_cm        & 0xFF);
    buf[3] = (uint8_t)((a->x_cm >> 8)  & 0xFF);
    buf[4] = (uint8_t)( a->y_cm        & 0xFF);
    buf[5] = (uint8_t)((a->y_cm >> 8)  & 0xFF);
    buf[6] = (uint8_t)( a->z_cm        & 0xFF);
    buf[7] = (uint8_t)((a->z_cm >> 8)  & 0xFF);
}

static inline void unpack_anchor_entry(const uint8_t *buf, dl_anchor_entry_t *a)
{
    a->id   = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
    a->x_cm = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
    a->y_cm = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));
    a->z_cm = (int16_t)((uint16_t)buf[6] | ((uint16_t)buf[7] << 8));
}

/*============================================================================
 * The gates of the 3D solve (R7-M)
 *
 * DL_TDOA_COPLANAR_DZ_CM -- the height spread below which the anchors are
 *   treated as COPLANAR.  Coplanar anchors cannot observe the height at
 *   all: every distance from the tag to a coplanar anchor depends on the
 *   height only through (z - z_plane)^2, so the whole set of TDOAs is the
 *   same for the tag at z and for the tag at 2*z_plane - z.  The height is
 *   then CONSTRAINED to the plane of the anchors instead of being solved
 *   for -- the horizontal solve gives x and y, and the height is the plane.
 *
 * Both are calibration numbers: they are thresholds of the DEPLOYMENT, not
 * of the algorithm, and they are the ones to touch first if a site reports
 * heights that do not make sense.
 *==========================================================================*/
#define DL_TDOA_COPLANAR_DZ_CM   10.0f

/*============================================================================
 * The uncertainty of the HEIGHT (R7-M2 / P1-A)
 *
 * The height is judged by its own Cramer-Rao bound:
 *
 *     sigma_z = sigma_tdoa * sqrt((H^-1)33)
 *
 * where H is the unit-weight observability matrix of the TDOA system (the
 * pure geometry, no noise weights) and sigma_tdoa is the noise of ONE TDOA
 * measurement.  It says how many centimetres of height one centimetre of
 * TDOA noise costs -- a physical quantity, the same for every topology.
 *
 * This replaced DL_TDOA_COND_MAX (the ratio between the pivots of the
 * Cholesky factorisation of the normal matrix).  That number was not a
 * measure of the height at all: it is the product of the horizontal
 * information and the VERTICAL IGNORANCE, so it is LARGEST exactly where
 * the horizontal geometry is best -- the middle of the room -- and it
 * refused the best positions of a network and accepted the worst ones.
 *
 * DL_TDOA_SIGMA_TDOA_CM -- the nominal noise of one TDOA measurement, in
 *   centimetres.  It is the yardstick the bound needs.  The solver uses
 *   the noise of the fit itself when the system has a degree of freedom to
 *   spare (four or more measurements), and this nominal value otherwise:
 *   with exactly three measurements the fit is exactly determined and its
 *   residual is zero whatever the noise is.
 *
 * DL_TDOA_SIGMA_Z_MAX_CM -- the largest uncertainty of the height that is
 *   still published as a MEASUREMENT.  Above it the height is not
 *   published at all (the flag Z_VALID says so) and the horizontal
 *   position is kept: the 3D fit is still the better fit, it is only its
 *   height that was not observed.
 *
 *   The value comes from the measured behaviour of the simulator (the
 *   scenarios of sim/scenarios.py, 8000 ms each):
 *
 *       nominal (5 anchors, mixed heights)   sigma_z  12 ..  37 cm
 *       nominal8 (8 anchors)                  sigma_z  14 ..  15 cm
 *       one_down (4 anchors, one down)        sigma_z  16 ..  18 cm
 *       unidirectional                        sigma_z  11 ..  14 cm
 *       four_mixed (4 anchors, 4 m box)       sigma_z  53 .. 152 cm
 *       noisy                                 sigma_z  10 .. 225 cm
 *       txjitter                              sigma_z  14 .. 6647 cm
 *
 *   40 cm is the gap between the two groups: the deployments whose
 *   geometry observes the height (up to 18 cm) are two and a half times
 *   below it, and the deployments whose geometry does not (from 53 cm on)
 *   are above it.
 *==========================================================================*/
#define DL_TDOA_SIGMA_TDOA_CM     5.0f
#define DL_TDOA_SIGMA_Z_MAX_CM   40.0f

/*============================================================================
 * The hysteresis of the HEIGHT (R7-M3 / P0-M3)
 *
 * The height is not a number that is measured every frame: it is a number
 * with a STATE.  The state machine is what keeps the published height from
 * jumping by a metre when the 3D fit is refused for one frame -- the frame
 * where that happens used to publish the plane of the anchors (245 cm) and
 * the next frame published the measured height again (100 cm): a 145 cm
 * jump at 20 Hz on a tag that had not moved.
 *
 * DL_TDOA_Z_ENTER_FRAMES -- how many consecutive frames with a MEASURABLE
 *   height are needed to (re-)enter the measured state.  One good frame
 *   after a bad one is not enough: the mode would flicker.  The very first
 *   height that is ever measured is an exception -- it is published at
 *   once, because there is nothing to hold and the alternative is to
 *   publish the anchor plane for a frame and then jump.
 *
 * DL_TDOA_Z_EXIT_FRAMES -- how many consecutive frames WITHOUT a measurable
 *   height are needed to leave the measured state.  One bad frame is not
 *   enough either: the height that was measured a moment ago is still the
 *   best height there is, and it is kept (DL_POS_FLAG_Z_HELD).
 *
 *   The value 6 is 300 ms at the 20 Hz solve rate, and it comes from the
 *   measurement: in the static scenario "nominal" the noise makes the gain
 *   test of the 3D fit fail for FIVE frames in a row now and then, and
 *   with three frames the mode still flipped twice per 142 frames.  Six
 *   frames swallows those episodes and the mode of a static scenario does
 *   not flip at all (0 flips per 142 frames, against 2 before).
 *==========================================================================*/
#define DL_TDOA_Z_ENTER_FRAMES     2u
#define DL_TDOA_Z_EXIT_FRAMES      6u

/* The states of the height (R7-M3 / P0-M3). */
#define DL_TDOA_ZSTATE_NONE       0u  /* no height has ever been measured   */
#define DL_TDOA_ZSTATE_MEASURED   1u  /* the height is measured, frame after
                                      * frame                              */
#define DL_TDOA_ZSTATE_DEGRADED   2u  /* the height cannot be measured right
                                      * now: the last measured one is kept  */

/*============================================================================
 * The trust region of the 3D step (R7-M)
 *
 * DL_TDOA_STEP_MAX_CM -- the largest distance a SINGLE Gauss-Newton step
 *   may carry the tag.  The vertical direction of a TDOA system is weak
 *   whenever the anchors hang at similar heights, and a weak direction
 *   turns the step into a wild excursion: the measured iteration went from
 *   z = 62 cm (the right answer) to 341 cm, then to -61 cm, then to
 *   1486 cm, and the residual got WORSE at every step.  Capping the step
 *   keeps the iteration in the neighbourhood where the linearisation
 *   holds.
 *
 * DL_TDOA_BACKTRACKS -- how many times a step may be halved before the
 *   iteration is given up.  A step is only taken when it makes the fit
 *   better; a step that cannot improve the fit even after being halved
 *   six times means the iteration stands on a local minimum, and it stops
 *   there.  The fit therefore never gets worse than the seed it started
 *   from -- which is what makes it safe to publish a HEIGHT.
 *
 * DL_TDOA_TRUST_MAX_CM -- the ceiling of the trust region (R7-M2 / P0-A).
 *   DL_TDOA_STEP_MAX_CM alone makes a COLD START physically impossible: the
 *   iteration begins at the centroid of the anchors, which can be 20 m from
 *   the tag, and 30 cm x 12 iterations is 3.6 m of travel.  The measured
 *   error at the far corner of a 7 m grid was 392 cm for that reason.
 *   The region therefore grows with the step that was actually taken (the
 *   line search keeps it honest: a step that does not improve the fit is
 *   rejected), and this constant is the ceiling of that growth.
 *
 * DL_TDOA_3D_GAIN_SQ -- the gain test of the 3D solve.  A 3D solution is
 *   only published when it explains the data clearly better than the
 *   hypothesis "the height is the plane of the anchors":  rms3^2 has to
 *   stay below DL_TDOA_3D_GAIN_SQ * rms2^2 + 0.25.  A 3D fit that does
 *   not beat the horizontal one by that margin has not OBSERVED the
 *   height -- it has fitted it -- and the fallback publishes the plane
 *   instead.
 *
 *   The value was picked on the host simulation (sim/run.py --shadow): at
 *   0.5 one scenario came out 5 % worse than the old 2D downgrade, from
 *   0.56 nothing regresses any more, and between 0.56 and 0.64 the
 *   measured result does not change at all.  0.6 sits in the middle of
 *   that plateau.  It is a calibration number: it is the first one to
 *   touch if a site reports heights that do not make sense.
 *==========================================================================*/
#define DL_TDOA_STEP_MAX_CM      30.0f
#define DL_TDOA_BACKTRACKS       6u
#define DL_TDOA_TRUST_MAX_CM   1000.0f
#define DL_TDOA_3D_GAIN_SQ       0.6f

/*============================================================================
 * The ABSOLUTE RESIDUAL GATE and the CONVERGENCE FLAG (R7-M2 / P0-B)
 *
 * Until now the residual of a fit was only bounded from ABOVE by the
 * spread of the anchors -- the largest distance between two of them, which
 * is metres.  A 3D candidate that stood a metre away from the truth and
 * had a residual of 142 cm therefore passed every gate there was: the
 * conditioning was healthy (cond3 = 45), the vertical direction carried
 * information (z_info = 0.029), and only the gain test caught it -- by
 * luck, not by design.  With a worse horizontal reference the same
 * candidate would have been published as a fix.
 *
 * So the residual now has an ABSOLUTE bound as well:
 *
 *     rms <= max(DL_TDOA_RMS_ABS_MAX_CM,
 *                DL_TDOA_RMS_ABS_SIGMA_K * sigma_model)
 *
 * where sigma_model is the noise the MEASUREMENTS carry -- the effective
 * sigma of the set of noise weights the caller handed in.  The floor of
 * 30 cm is six times the nominal noise of one TDOA (5 cm), so a fit that
 * is off by more than that is not a fit at all; the 3-sigma term lets a
 * genuinely noisy network (a grain silo, a metal container) have the
 * bound it needs.
 *
 * The gate is applied to the CANDIDATE and BEFORE the gain test: a 3D
 * candidate that does not fit the data is not compared with the
 * horizontal reference at all, it is thrown away -- and the horizontal
 * attempt takes over (DL_SOLVE_MODE_2D_FALLBACK).
 *
 * DL_TDOA_CONV_STEP_CM -- the step under which the iteration counts as
 *   having STOPPED.  An iteration that runs out of its budget while it is
 *   still moving has not converged, and its result is refused: the
 *   cold-start 3D branch of the review stopped 3.9 m from the truth after
 *   twelve 30 cm steps, and its residual was 142 cm.
 *
 *   The review proposed to compare the last step with CONV_DIFF_THRESH
 *   (0.02), but that constant is the threshold of the RMS IMPROVEMENT and
 *   its unit is centimetres of RESIDUAL, not a step length: a step of one
 *   centimetre is a settled position, a residual change of one
 *   centimetre is a different thing.  The comparison is therefore made
 *   against a step length of its own.
 *==========================================================================*/
#define DL_TDOA_RMS_ABS_MAX_CM    30.0f
#define DL_TDOA_RMS_ABS_SIGMA_K    3.0f
#define DL_TDOA_CONV_STEP_CM       1.0f

/* The diagnostic bit of a solve that did not converge (R7-M2 / P0-B).
 *
 * It is NOT a bit of the position report: the flags byte [20] is fully
 * allocated (DL_POS_FLAG_ALL = 0xFF -- every one of its eight bits has a
 * meaning), so the bit travels inside the solver's result and reaches the
 * field through the tag's diagnostic log.  Putting it on the air needs the
 * report frame to grow, which is the job of P1-D (the frame flags are
 * over-subscribed there as well). */
#define DL_TDOA_DIAG_NO_CONVERGE  0x01u

/* Why a candidate was refused (the diagnostic of the solve). */
#define DL_TDOA_REJ_NONE          0u  /* nothing was refused                */
#define DL_TDOA_REJ_RMS           1u  /* the residual was over the gate     */
#define DL_TDOA_REJ_NOCONV        2u  /* the iteration had not converged    */

/* The mode the solver ran in (R7-M).  It says WHICH branch produced the
 * position, and the caller logs it: a position whose height was never
 * observed has to be recognisable as such in the field. */
#define DL_SOLVE_MODE_3D           0u  /* a 3D fix: the height came out of
                                        * the TDOA differences                */
#define DL_SOLVE_MODE_2D_COPLANAR  1u  /* the anchors are coplanar: x/y were
                                        * solved and the height is the plane
                                        * of the anchors (a constraint, not a
                                        * failure)                            */
#define DL_SOLVE_MODE_2D_FEW       2u  /* fewer than four distinct anchors:
                                        * 2D is all the geometry allows       */
#define DL_SOLVE_MODE_2D_FALLBACK  3u  /* the 3D solve was refused (singular
                                        * or badly conditioned) and the fit
                                        * fell back to the horizontal plane   */

/*============================================================================
 * TDOA solver — improved Gauss-Newton with outlier rejection
 *
 * Returns  1 = solved and the height carries information,
 *          0 = solved but the height carries none (coplanar anchors),
 *         <0 = no solution (singular matrix, too few anchors).
 *
 * n_inlier_out receives the number of surviving TDOA measurements and may
 * be NULL.  mode_out receives the DL_SOLVE_MODE_* of the branch that
 * produced the answer and may be NULL as well; it is only written on
 * success.  The height must NOT be read as a measured one when the return
 * value is 0 — it is then the plane of the anchors, a placeholder.
 *============================================================================*/
int tdoa_solve(const dl_anchor_entry_t *anchors,
               const uint64_t *toa_dtu,
               uint8_t num_anchors,
               float *x_cm_out, float *y_cm_out, float *z_cm_out,
               float *rms_out,
               uint8_t *n_inlier_out,
               uint8_t *mode_out);

/*============================================================================
 * tdoa_solve_seeded -- the same solver with an EXPLICIT seed.
 *
 * Why this exists
 * ---------------
 * tdoa_solve() keeps the previous solution in a FILE-LEVEL static and uses
 * it as the primary seed of the next solve.  That is right for a solver
 * that serves ONE network, but the tag solves SEVERAL ZONES in one round
 * (zone 0 .. DL_MAX_ZONES-1), each of them an independent anchor set with
 * its own coordinates and its own clock.  With a shared static the
 * solution of zone A became the seed of zone B: the solver started
 * outside B's geometry, the residual came out large, and a good fix was
 * thrown away for a bad one.  With one zone only the bug is invisible.
 *
 * The caller therefore owns the seed and keeps ONE per zone.  The seed is
 * updated in place on a successful solve (the position just found is the
 * best seed for the next round of the SAME zone).
 *============================================================================*/
typedef struct {
    float    x_cm;
    float    y_cm;
    float    z_cm;
    uint8_t  valid;      /* 0 = no previous solution yet (start at the
                           *        centroid); 1 = the fields hold the
                           *        previous solution of this network.  */
} dl_tdoa_seed_t;

int tdoa_solve_seeded(const dl_anchor_entry_t *anchors,
                      const uint64_t *toa_dtu,
                      uint8_t num_anchors,
                      dl_tdoa_seed_t *seed,
                      float *x_cm_out, float *y_cm_out, float *z_cm_out,
                      float *rms_out,
                      uint8_t *n_inlier_out,
                      uint8_t *mode_out);

/*============================================================================
 * tdoa_solve_seeded_w -- the NOISE-WEIGHTED solve (R3).
 *
 * The same solver as tdoa_solve_seeded(), but every measurement carries a
 * weight that says how much it is worth:
 *
 *   prior_weight[k] is indexed like anchors[] -- index 0 is the reference
 *   anchor and carries no measurement, so its value is ignored.  A weight
 *   of 0 drops the measurement out of the fit, 1 is the neutral weight, and
 *   a larger value means the measurement is worth more than the others.
 *   The natural weight is 1/sigma^2 in cm^-2, with sigma the standard
 *   deviation the caller measured for that TDOA.
 *
 *   The weights are normalised to a mean of 1 over the measurements before
 *   they are used, so the absolute scale of 1/sigma^2 does not matter --
 *   only the ratios between the measurements do.  They are clamped so that
 *   no single anchor can dominate the fit.
 *
 *   prior_weight may be NULL, which means "no noise information" and is
 *   exactly what tdoa_solve_seeded() does.
 *
 *   mode_out receives the DL_SOLVE_MODE_* of the branch that produced the
 *   answer (R7-M) and may be NULL; it is only written on success.
 *============================================================================*/
int tdoa_solve_seeded_w(const dl_anchor_entry_t *anchors,
                        const uint64_t *toa_dtu,
                        uint8_t num_anchors,
                        dl_tdoa_seed_t *seed,
                        const float *prior_weight,
                        float *x_cm_out, float *y_cm_out, float *z_cm_out,
                        float *rms_out,
                        uint8_t *n_inlier_out,
                        uint8_t *mode_out);

/*============================================================================
 * The STATE of the height, and the solve that keeps it (R7-M3 / P0-M3)
 *
 * dl_tdoa_track_t is the memory of the height.  It belongs to the CALLER
 * (one per zone, next to the seed), because the state is a property of the
 * network and not of the solver: the solver is called with the state and
 * updates it.
 *
 *   state        DL_TDOA_ZSTATE_* -- see above
 *   good_run     consecutive frames with a measurable height
 *   bad_run      consecutive frames without one
 *   z_hold_cm    the last MEASURED height
 *   z_hold_valid 1 = z_hold_cm is a measured height
 *   mode         the mode of the last published frame
 *==========================================================================*/
typedef struct {
    uint8_t  state;
    uint8_t  good_run;
    uint8_t  bad_run;
    float    z_hold_cm;
    uint8_t  z_hold_valid;
    uint8_t  mode;
} dl_tdoa_track_t;

/*============================================================================
 * dl_tdoa_result_t -- what one tracked solve published
 *
 *   x_cm / y_cm / z_cm  the published position.  The height is the MEASURED
 *                       one when z_valid is set, the HELD one when z_held
 *                       is set, the anchor plane when z_reference is set,
 *                       and the (uncertain) height of the 3D fit when
 *                       z_uncertain is set.
 *   rms_cm              the residual of the fit
 *   sigma_z_cm          the Cramer-Rao bound of the height at the published
 *                       position (R7-M2 / P1-A); 0 for a horizontal fit
 *   n_inlier            the number of inliers
 *   mode                the mode of the PUBLISHED frame (with the
 *                       hysteresis): DL_SOLVE_MODE_*
 *   raw_mode            the mode of the solve itself, without the
 *                       hysteresis -- what the frame would have been
 *   z_valid             the height was measured in THIS frame
 *   z_held              the height is the last measured one
 *   z_reference          the height is the plane of the anchors
 *   z_uncertain         the 3D fit ran but its height was too uncertain to
 *                       be published as a measurement (R7-M2 / P1-A)
 *   grace               the frame is inside the hysteresis grace period:
 *                       the 3D fit was refused, but the state has not
 *                       flipped yet, so the frame is still reported as a
 *                       3D one
 *   no_converge         a candidate of this frame was refused because the
 *                       iteration had not converged (R7-M2 / P0-B); it is
 *                       the diagnostic DL_TDOA_DIAG_NO_CONVERGE
 *   rej3                WHY the 3D candidate was refused (DL_TDOA_REJ_*):
 *                       DL_TDOA_REJ_NONE when it was not refused,
 *                       DL_TDOA_REJ_RMS when the ABSOLUTE RESIDUAL GATE
 *                       threw it away (R7-M2 / P0-B).  A diagnostic only:
 *                       the frame itself is published, by the horizontal
 *                       candidate.
 *   rej3_rms_cm         the residual of that refused 3D candidate (0 when
 *                       there was none).  It is the number that says "the
 *                       3D fit was thrown away BEFORE the gain test".
 *==========================================================================*/
typedef struct {
    float    x_cm;
    float    y_cm;
    float    z_cm;
    float    rms_cm;
    float    sigma_z_cm;
    uint8_t  n_inlier;
    uint8_t  mode;
    uint8_t  raw_mode;
    uint8_t  z_valid;
    uint8_t  z_held;
    uint8_t  z_reference;
    uint8_t  z_uncertain;
    uint8_t  grace;
    uint8_t  no_converge;
    uint8_t  rej3;
    float    rej3_rms_cm;
} dl_tdoa_result_t;

/*============================================================================
 * tdoa_solve_tracked -- the solve WITH the state of the height
 *
 * The same solve as tdoa_solve_seeded_w(), plus the state machine of the
 * height: the measured height is kept across the frames that cannot
 * measure it, and the mode does not flicker on a single bad frame.
 *
 *   track  the state (one per zone); it is updated in place
 *   res    what was published
 *
 * Returns 0 on success and the negative codes of the plain solve (-1 =
 * the geometry failed, -2 = too few anchors).
 *==========================================================================*/
int tdoa_solve_tracked(const dl_anchor_entry_t *anchors,
                       const uint64_t *toa_dtu,
                       uint8_t num_anchors,
                       dl_tdoa_seed_t *seed,
                       const float *prior_weight,
                       dl_tdoa_track_t *track,
                       dl_tdoa_result_t *res);

/*============================================================================
 * Anchor runtime state (set via AT+COORD from host, broadcast in TimeSync)
 *============================================================================*/
/* R7 / G: dl_set_anchor_coord() / dl_get_anchor_coord() are GONE.  The
 * rank → coordinate TABLE they kept was write-only: the writer wrote a
 * row, and the only reader had been dead for a long time (the tag builds
 * its own anchor array out of the coordinates the beacons carry, and the
 * anchor broadcasts its own from g_anchor.my_pos).  The gateway's copy
 * of the same thing is its belief table (gw_store_coord), and the one
 * the gateway really used to call was a NO-OP stub.  Two copies of one
 * coordinate, one of them imaginary.
 *
 * The anchor's coordinate now lives in exactly two places:
 *   g_anchor.my_pos  — the RAM copy that goes out in the TimeSync beacon
 *   the flash page    — so it survives the power cycle (R7 / C)
 * Both are written in the same place (anchor_handle_coord_write). */
/* Change the beacon interval (AT+RATE).  The anchor implements it, the
 * gateway only provides the linkage stub — the prototype has to be HERE,
 * because the gateway calls it from the command handler long before the
 * stub is defined; without it the compiler takes an implicit "int
 * dl_set_beacon_interval()" and the later "void ... (uint16_t)" definition
 * is a hard error ("conflicting types"). */
void dl_set_beacon_interval(uint16_t ms);

/*============================================================================
 * COMPILE-TIME GUARDS FOR THE FCS SLOT
 *
 * The rule (see THE FCS SLOT at the top of this file): the FCS slot is the
 * last two bytes of a frame, and NO live field may live inside it.  These
 * assertions make the rule a COMPILE ERROR instead of a comment, so a
 * frame that grows a field into the FCS slot cannot be merged.
 *
 * armcc5 has no _Static_assert, so the project uses the negative-array-size
 * trick (the same one P3-11 uses for the frame header):
 *
 *     typedef char check[cond ? 1 : -1];
 *
 * The typedef is at file scope, so it costs nothing at run time, and every
 * translation unit that includes this header checks the rule — including
 * the host tests, which is why the rule is verified even though nothing has
 * been flashed yet.
 *==========================================================================*/
#define DL_STATIC_ASSERT(cond, tag) \
    typedef char dl_static_assert_##tag[(cond) ? 1 : -1]

/* the beacon: the absorber IS the FCS slot, and the last live field
 * (the TWTT age at [82..83]) stops exactly in front of it */
DL_STATIC_ASSERT(DL_TS_TAIL_PAD_IDX + 2u == DL_TIMESYNC_LEN,
                 ts_fcs_slot_is_the_last_two_bytes);
DL_STATIC_ASSERT(DL_TS_TWTT_AGE_IDX + 2u <= DL_TS_TAIL_PAD_IDX,
                 ts_live_fields_stop_before_the_fcs_slot);

/* the position report: same shape */
DL_STATIC_ASSERT(DL_POS_TAIL_PAD_IDX + 2u == DL_POS_REPORT_LEN,
                 pos_fcs_slot_is_the_last_two_bytes);
DL_STATIC_ASSERT(DL_POS_AGE_MS_IDX + 2u <= DL_POS_TAIL_PAD_IDX,
                 pos_live_fields_stop_before_the_fcs_slot);

/* the network ack */
DL_STATIC_ASSERT(DL_TS_NETACK_PAD_IDX + 2u == FUNC_NETWORK_ACK_LEN,
                 netack_fcs_slot_is_the_last_two_bytes);
DL_STATIC_ASSERT(DL_TS_NETACK_REF_RANK_IDX + 2u <= DL_TS_NETACK_PAD_IDX,
                 netack_live_fields_stop_before_the_fcs_slot);

/* the two TWTT frames */
DL_STATIC_ASSERT(DL_ZS_REQ_PAD_IDX + 2u == FUNC_ZONE_SYNC_REQ_LEN,
                 zsreq_fcs_slot_is_the_last_two_bytes);
DL_STATIC_ASSERT(DL_ZS_TXTS_IDX + DL_ZS_TXTS_LEN <= DL_ZS_REQ_PAD_IDX,
                 zsreq_live_fields_stop_before_the_fcs_slot);
DL_STATIC_ASSERT(DL_ZS_RSP_PAD_IDX + 2u == FUNC_ZONE_SYNC_RSP_LEN,
                 zsrsp_fcs_slot_is_the_last_two_bytes);
DL_STATIC_ASSERT(DL_ZS_ECHO_IDX + DL_ZS_TXTS_LEN <= DL_ZS_RSP_PAD_IDX,
                 zsrsp_live_fields_stop_before_the_fcs_slot);

#ifdef __cplusplus
}
#endif

#endif /* DOWNLINK_PROTOCOL_H_ */

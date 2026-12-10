/*! ----------------------------------------------------------------------------
 *  @file    fusion_anchor.c
 *  @brief   BD8NCF-style per-anchor TimeSync broadcaster (Phase 1.1)
 *
 *  Every anchor runs the same firmware.  Each anchor:
 *    - Broadcasts one compact 75-byte TimeSync frame per TDMA round (50 ms
 *      → 20 frames/s) at its own slot instant, carrying the exact TX
 *      timestamp, the zone role, the zone's axis stamp and the position.
 *    - Listens between broadcasts for other anchors' TimeSync frames and
 *      updates its per-source Kalman clock-sync state (see clock_sync.h).
 *    - Accepts COORD_WRITE from the Gateway via UWB unicast to set its
 *      position.  Position is then broadcast in every TimeSync.
 *    - Keeps all OTA hooks intact for in-field firmware updates.
 *
 *  ZONE MESH (M3): there is no Root, no election and no ALOHA.
 *    - The GATEWAY hands every anchor its zone, its slot and the zone's
 *      clock reference in one NETWORK_START command; the anchor's slot is
 *      known the moment the command arrives.
 *    - The zone's REFERENCE anchor defines the zone's common time axis
 *      (its beacon is the cycle origin) and closes the DS-TWR round trips
 *      of the zone's members.  It carries no hierarchy.
 *    - Every anchor of a zone places its slot instants on that axis, which
 *      is what makes the Tag's slot-compensated TDOA meaningful inside the
 *      zone.  Anchors of DIFFERENT zones sit on different axes and must
 *      never be differenced against each other.
 *
 * @attention
 * Copyright 2015-2026 (c) UWB project authors.
 * --------------------------------------------------------------------------- */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <main.h>
#include <deca_device_api.h>
#include <deca_regs.h>
#include <deca_spi.h>
#include <port.h>
#include <shared_defines.h>
#include <shared_functions.h>
#include <example_selection.h>
#include "gateway_protocol.h"
#include "firmware_version.h"
#include "../gw_ota/gw_ota.h"
#include "downlink_protocol.h"
#include "clock_sync.h"

/* P1-1 — the TWTT engine (two-way time transfer between two anchors).
 * Defined at the end of this file; twtt_publish_into() is called from the
 * beacon builder, which sits in front of the definition. */
static void twtt_publish_into(uint8_t *pkt);
static void twtt_ping_round(uint64_t beacon_target);
static void twtt_handle_req(const uint8_t *rx, uint32_t len, uint64_t rx_local);
static void twtt_handle_rsp(const uint8_t *rx, uint32_t len, uint64_t rx_local);
/* R2-4: the edge table's initial state.  It is also called from the
 * network force reset, which sits in front of the definition. */
static void twtt_init(void);

#if ENABLE_GATEWAY
#include "gateway_cmd.h"
#else
/* R7-C: the anchor's coordinate goes into the flash.  Until now this was
 * a stub that threw the value away, so the anchor came back at (0,0,0)
 * after every power cycle and the tag had to be told to exclude it.
 * The real store is further down, next to s_coord_valid. */
static int gateway_flash_save_coord(int16_t x, int16_t y, int16_t z);
static int gateway_flash_load_coord(int16_t *x, int16_t *y, int16_t *z);
#endif

#if defined(TEST_FUSION_ANCHOR)

extern void test_run_info(unsigned char *data);
#define DBG_PRINT(msg) test_run_info((unsigned char *)(msg))

#define APP_NAME "ANCHOR V1.0"   /* BD8NCF migration begins */

/*============================================================================
 * Compile-time configuration
 *============================================================================*/
#define ANCHOR_RX_POLL_MS         48       /* Listen window inside the 50 ms TDMA round */
#define ANCHOR_PERIOD_MS          DL_TIMESYNC_PERIOD_MS   /* 50 ms = 8 slots × 6.25 ms */
#define ANCHOR_MAX_NEIGHBORS      DL_MAX_TRACKED_ANCHORS
#define ANCHOR_SLOT_DTU_US        DL_SLOT_DTU_US           /* 6.25 ms per TDMA slot */
#define ANCHOR_MAX_SLOTS          8        /* max simultaneous anchors in slot table */

/* Lead time before the scheduled TX instant at which the listen window ends
 * and the delayed TX is armed.
 *
 * 4 ms — comfortably above the wake-up jitter of the listen window (Sleep(1)
 * granularity, ~1 ms) so that the anchor always still has time to program the
 * delayed TX, and still below the 6.25 ms slot width so the anchor keeps
 * hearing the beacon of the slot in front of it. */
#define ANCHOR_TX_LEAD_US         4000u
#define ANCHOR_TX_LEAD_DTU        ((uint64_t)ANCHOR_TX_LEAD_US * UUS_TO_DWT_TIME)

/* Minimum time that must still be left before the TX instant to program the
 * delayed TX (SPI writes + dwt_starttx, ~100 µs).  This — NOT the lead — is
 * the criterion for "can I still arm it": the lead only says when the listen
 * window ends.  Using the lead as the criterion made the check land exactly
 * on the wake-up boundary, and since the wake-up overshoots by up to one
 * Sleep(1) tick the anchor dropped every grid beacon. */
#define ANCHOR_TX_PROGRAM_US      300u
#define ANCHOR_TX_PROGRAM_DTU     ((uint64_t)ANCHOR_TX_PROGRAM_US * UUS_TO_DWT_TIME)

/* Diagnostic output throttling.
 *
 * The debug UART is a BLOCKING resource: HAL_UART_Transmit() spins until
 * the last byte has left the shift register, so every printed line stalls
 * the RX loop for (bytes x 10 bits) / baud.  An anchor hears one beacon
 * per neighbour per round (7 neighbours x 20 rounds/s = 140 RX/s) and the
 * DW3000 RX buffer is ONE frame deep — a print that outlasts the 6.25 ms
 * slot spacing overruns it and the beacon is lost.  The per-frame
 * diagnostics are therefore sampled; the low-rate health lines (TX_GRID,
 * TX_JITTER, GRID_TS, A_STATE) are untouched. */
#define ANCHOR_DIAG_EVERY         8u   /* per-frame diagnostics: 1 frame in 8 */

/* Antenna delay — must match Tag (same DW3000 hardware) */
#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

/* DW3000 channel config — same as Tag (channel 9, 128 preamble, 6.8Mbps) */
extern dwt_txconfig_t txconfig_options;
static dwt_config_t config = {
    UWB_CHANNEL, DWT_PLEN_128, DWT_PAC8,
    9, 9, 1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

/* BD8NCF frame header match (same byte layout, but func=0xEE reused) */
static const uint8_t match_timesync[] = {0x41, 0x88, 0,
                                         0xCA, 0xDE, 0xFF, 0xFF,
                                         0,    0,    0xEE};

/* DS-TWR correction frame header (unicast: dst = the child's rank) */
static const uint8_t match_twr_corr[] = {0x41, 0x88, 0,
                                          0xCA, 0xDE, 0, 0,
                                          0,    0,    FUNC_TWR_CORR};

/* NETWORK_START frame header (GW -> all anchors: dst = broadcast).
 *
 * P0: this frame needs its OWN pattern.  It used to share
 * match_twr_corr, whose byte 9 is FUNC_TWR_CORR (0xE7) -- and
 * match_header() compares byte 9 (it only skips the SN, the DST and the
 * SRC).  A NETWORK_START frame carries 0xE8 in byte 9, so the match
 * FAILED, `handled` stayed 0 and anchor_process_rx() was never called:
 * the gateway could not form a network at all, no anchor ever answered
 * with a NETWORK_ACK and the Root never started its grid.
 *
 * The two frames differ in exactly one byte -- the function code -- so
 * they need two patterns. */
static const uint8_t match_network_start[] = {0x41, 0x88, 0,
                                               0xCA, 0xDE, 0xFF, 0xFF,
                                               0,    0,    FUNC_NETWORK_START};

/*============================================================================
 * Anchor run state (M3: no hierarchy, no election)
 *
 * The old design had four states because the anchor ELECTED itself a role:
 * it scanned for peers, compared ranks, picked a parent and followed it.
 * The zone mesh has no hierarchy — the gateway hands every anchor its zone,
 * its slot and the zone's clock reference, so there is nothing to elect.
 *
 * STATE_IDLE  : no zone configuration yet (or the zone reference is gone).
 * STATE_SYNC  : on the zone's TDMA grid.
 *==========================================================================*/
typedef enum {
    STATE_IDLE = 0,   /* Not on a grid: waiting for NETWORK_START */
    STATE_SYNC        /* On the zone grid */
} AnchorRunState;

/*============================================================================
 * Manual network startup state (controlled by Gateway command)
 *
 * M3: there is no ALOHA and no confirmation handshake any more.  The gateway
 * distributes the zone's slot table together with the zone configuration, so
 * an anchor knows its slot the moment NETWORK_START arrives.  The only thing
 * it still has to learn from the radio is the grid itself (the zone
 * reference's beacon), which is not a state — it is a timestamp.
 *==========================================================================*/
typedef enum {
    NET_IDLE = 0,         /* Power-on: silent, waiting for NETWORK_START */
    NET_RUNNING           /* On the grid */
} NetworkState;

/*============================================================================
 * Per-anchor runtime state (BD8NCF)
 *============================================================================*/
typedef struct {
    uint16_t           rank;             /* Anchor rank (0..15) — same as SRC addr */
    uint64_t           my_eui64;         /* This anchor's EUI64 */
    dl_anchor_entry_t  my_pos;           /* My position, broadcast in TimeSync */
    uint64_t           prev_tx_ts;       /* Last actual TX timestamp (40-bit, latched) */
    uint64_t           prev_tx_ts_ext;   /* Extended prev_tx_ts for interval calc (no wrap) */
    uint64_t           prev_scheduled_tx; /* Planned TX time for scheduler (for next period calc) */
    uint32_t           seq;              /* Monotonic seq counter */
    uint32_t           tx_count;
    uint32_t           rx_count;

    /* Zone mesh run state (M3): no hierarchy, no election, no parent.
     * The anchor is either waiting for a zone configuration (NET_IDLE /
     * STATE_IDLE) or on the zone's grid (NET_RUNNING / STATE_SYNC). */
    AnchorRunState     run_state;        /* IDLE / SYNC */

    /* Per-source clock-sync state: when we RX another anchor's TimeSync, we
     * track its clock offset relative to ours via a Kalman filter. */
    AnchorClockSync    neighbors[ANCHOR_MAX_NEIGHBORS];

    /* Last heard timestamp per neighbor rank — for stale detection */
    uint32_t           last_heard_ms[ANCHOR_MAX_NEIGHBORS];

    /* TDMA TX slot scheduling: each slot holds one rank, anchors TX in rank order */
    uint16_t           slot_owners[DL_MAX_TRACKED_ANCHORS];  /* rank who owns each slot */
    uint8_t            my_slot_idx;    /* this anchor's TX slot (255 = none/root) */
    uint32_t           last_schedule_rx_ms; /* when we last got a slot schedule */

    /* ── Zone mesh (M2) ───────────────────────────────────────────────────
     * The zone this anchor belongs to, and the clock edge it uses to reach
     * the zone's common time axis.  In the "no Root" architecture every
     * anchor picks its OWN reference neighbour — there is no master to
     * follow — so the reference is stored per anchor, not globally.
     *
     * zone_time_base is the zone's common time origin, handed down by the
     * gateway in NETWORK_START.  It is what makes the anchors of a zone
     * share ONE physical time axis, which is the precondition for the
     * tag's slot-compensated TDOA to mean anything. */
    uint8_t            zone_id;         /* DL_ZONE_ID_NONE = not in any zone  */
    uint8_t            zone_role;       /* DL_ZONE_ROLE_MEMBER / _REF         */
    uint16_t           zone_ref_rank;   /* my clock reference (0xFFFF = none) */
    uint8_t            zone_link_quality; /* quality of that reference edge  */
    uint64_t           zone_time_base;  /* the zone's time origin (DTU)       */
    uint8_t            zone_time_base_valid;
    /* The zone reference's most recent TX instant (raw 40-bit, in the
     * reference's clock = the zone's axis).  Published in every beacon so
     * that the Tag can check that the anchors it buckets together really do
     * sit on ONE axis — two anchors of different zones publish different
     * stamps, and mixing them is exactly the error the zone split exists to
     * prevent. */
    uint64_t           zone_ref_ts;
    uint8_t            zone_ref_ts_valid;
} AnchorState;

static AnchorState g_anchor;

/* TDMA reference state: updated when we receive the ZONE REFERENCE's beacon.
 * Used by the zone's members to schedule their TX relative to the reference's
 * TX time.
 *
 * P0-3: the grid is anchored on the REFERENCE's clock, but every anchor
 * schedules its own delayed TX in ITS OWN DW3000 SYS_TIME.  The two clocks
 * are NOT the same (each DW3000's SYS_TIME starts at 0 on power-up, so the
 * offset between two anchors equals their power-up skew — potentially
 * seconds!).  Therefore the reference's grid instants MUST be converted into
 * the local clock before they are used as a delayed-TX target, using the
 * clock-sync model we maintain towards the reference (factor_R / offset_R).
 *
 * M3: "Root" became "zone reference".  There is no longer ONE master for the
 * whole network — every zone has its own reference, and the two live in
 * parallel without interfering.  The names below were renamed so that no
 * piece of code still reads as if a global master existed.
 */
static struct {
    uint64_t ref_tx_ts;       /* reference TX timestamp, EXTENDED to 64 bit    */
    uint64_t ref_tx_raw;      /* last raw 40-bit value (wrap detection)       */
    uint64_t ref_local_ts;    /* our SYS_TIME when that frame arrived          */
    uint64_t base_origin;     /* cycle origin in OUR clock (ref ts mapped)     */
    uint64_t base_local_time; /* cycle-count epoch in OUR clock (= base_origin) */
    uint32_t ref_rx_ms;       /* SysTick when we received that beacon           */
    uint8_t  ref_slot;        /* reference's slot index (normally 0)            */
    bool     have_ref;        /* true once we've received a reference beacon   */
    uint16_t ref_cycle_id;    /* cycle counter carried by the last ref beacon  */
} g_tdma_ref;

/* Grid base for the zone reference: its own first TX timestamp after joining
 * the zone.  Fixed, so the cycle index (now - base) / period is stable. */
static uint64_t s_zone_grid_base = 0;

/* Last grid instant (local clock) at which we actually transmitted.
 * Used to guarantee at most ONE transmission per TDMA cycle. */
static uint64_t s_last_tx_target = 0;

/* The ACTUAL grid period in OUR clock domain.
 *
 * Reference: the nominal period (DL_TIMESYNC_PERIOD_UUS x UUS_TO_DWT_TIME).
 * Member:    period x factor (our clock rate relative to the reference's).
 *
 * The "at most one transmission per cycle" guard and the "wake up for the
 * next grid instant" estimate MUST use this, not the nominal period: with a
 * nominal period the guard compares a member's local grid instant against a
 * threshold that is derived from a different clock domain.  It happens to be
 * harmless today (the factor is clamped to (0.5, 2.0) and a cycle is 50 ms,
 * so the two candidates stay far apart), but it is a silent trap: widening
 * the clamp or redefining the period's meaning would turn it into "two
 * beacons in one cycle" or "one cycle silently skipped".
 *
 * 0 = not known yet (no grid target computed); the callers then fall back to
 * the nominal period. */
static uint64_t s_grid_period = 0;

/* Extended (64-bit) local SYS_TIME — the DW3000 counter wraps every ~17 s. */
static uint64_t s_sys_time_ext = 0;

/* Participant roster received with NETWORK_START (P1-1). */
static uint16_t s_roster[NET_MAX_PARTICIPANTS];
static uint8_t  s_roster_n = 0;
/* Am I one of the participants the operator picked?
 *
 * NETWORK_START is a BROADCAST, so every anchor in the room receives it —
 * including the ones the operator did NOT tick in the host dialog.  Such an
 * anchor must not join the grid (it would contribute a beacon with the
 * coordinates it never had), but it must keep talking so the host still
 * sees it as an online device.  This flag is the switch between the two
 * behaviours. */
static uint8_t  s_roster_member = 0;

/* Does this anchor have a CONFIGURED coordinate?
 *
 * The coordinate comes from the host (AT+COORD) and is persisted in the
 * flash (R7-C) — before that it lived in RAM only, so after a reboot the
 * anchor was back at (0,0,0).  The Tag has to be able to tell
 * that apart from a real coordinate, because the TDOA solve is a DIFFERENCE
 * of distances: an anchor without one contributes the distance to the
 * ORIGIN and drags the whole solution towards (0,0). */
static uint8_t  s_coord_valid = 0;

/* ── R7-C: the coordinate store in the flash ──────────────────────────────
 *
 * The coordinate is the ONE number the whole system hangs on: the tag
 * solves against the coordinate the ANCHOR holds, not the one the host
 * remembers.  Keeping it in RAM only meant that every power cycle wiped
 * it, and the network had to be re-configured from scratch every time.
 *
 * The page: the project's flash map (shared/gw_ota/gw_ota.c) reserves
 * page 63 @ 0x0801F800 as the "Config" page — the OTA flag page is page
 * 62 and the OTA staging area ends at 0x0801F000, so the config page is
 * the one piece of flash that NOTHING else touches.  The anchor's code
 * region stops below it (see DWS3000_Anchor.sct).
 * It is a 2 KB page and the record is 24 bytes.
 *
 *   [0..3]   magic  AA 55 AA 55
 *   [4..5]   x, cm   (int16, little endian)
 *   [6..7]   y, cm
 *   [8..9]   z, cm
 *   [10..11] CRC-16/CCITT over bytes [0..9]
 *   [12..23] reserved (0xFF)
 *
 * The CRC is not decoration: a flash page that was erased reads as
 * 0xFF everywhere, and a half-written page must not be mistaken for a
 * real coordinate.  The magic says "this page was written", the CRC says
 * "and it was written WHOLE".
 */
#define ANCHOR_CFG_PAGE_ADDR  0x0801F800UL
#define ANCHOR_CFG_SIZE       24u

static void anchor_cfg_pack(uint8_t *buf, int16_t x, int16_t y, int16_t z)
{
    uint16_t crc;
    memset(buf, 0xFF, ANCHOR_CFG_SIZE);
    buf[0] = 0xAA; buf[1] = 0x55; buf[2] = 0xAA; buf[3] = 0x55;
    buf[4] = (uint8_t)((uint16_t)x & 0xFF);
    buf[5] = (uint8_t)(((uint16_t)x >> 8) & 0xFF);
    buf[6] = (uint8_t)((uint16_t)y & 0xFF);
    buf[7] = (uint8_t)(((uint16_t)y >> 8) & 0xFF);
    buf[8] = (uint8_t)((uint16_t)z & 0xFF);
    buf[9] = (uint8_t)(((uint16_t)z >> 8) & 0xFF);
    crc = port_crc16_ccitt(buf, 10);
    buf[10] = (uint8_t)(crc & 0xFF);
    buf[11] = (uint8_t)((crc >> 8) & 0xFF);
}

static int anchor_cfg_unpack(const uint8_t *buf, int16_t *x, int16_t *y, int16_t *z)
{
    uint16_t crc_calc, crc_stored;
    if (buf[0] != 0xAA || buf[1] != 0x55 || buf[2] != 0xAA || buf[3] != 0x55)
        return -1;                       /* never written (erased page) */
    crc_stored = (uint16_t)(buf[10] | ((uint16_t)buf[11] << 8));
    crc_calc   = port_crc16_ccitt(buf, 10);
    if (crc_calc != crc_stored)
        return -1;                       /* half-written / corrupted */
    *x = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));
    *y = (int16_t)((uint16_t)buf[6] | ((uint16_t)buf[7] << 8));
    *z = (int16_t)((uint16_t)buf[8] | ((uint16_t)buf[9] << 8));
    return 0;
}

/* Save the coordinate into the flash page.  The page is erased and
 * rewritten whole — there is no room for a wear-levelling scheme on a
 * page that is written a handful of times in the life of a device. */
static int gateway_flash_save_coord(int16_t x, int16_t y, int16_t z)
{
    uint8_t buf[ANCHOR_CFG_SIZE];

    anchor_cfg_pack(buf, x, y, z);
    if (port_flash_erase_page(ANCHOR_CFG_PAGE_ADDR) != 0)
        return -1;
    if (port_flash_write_block(ANCHOR_CFG_PAGE_ADDR, buf, ANCHOR_CFG_SIZE) != 0)
        return -1;
    return 0;
}

/* Read the coordinate back.  Returns 0 when there is a valid one. */
static int gateway_flash_load_coord(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t buf[ANCHOR_CFG_SIZE];
    uint32_t i;

    for (i = 0; i < ANCHOR_CFG_SIZE; i++)
        buf[i] = *(volatile const uint8_t *)(ANCHOR_CFG_PAGE_ADDR + i);
    return anchor_cfg_unpack(buf, x, y, z);
}

/* ── Zone mesh (M2) ─────────────────────────────────────────────────────
 * The zone's slot table, handed down by the GATEWAY in NETWORK_START.
 *
 * There is exactly ONE slot table for the whole zone and it comes from one
 * place.  The old scheme had two: the Root built one from the roster and
 * broadcast it, and every anchor ALSO built a private one from whatever
 * neighbours it happened to hear (tdma_build_table_from_neighbors()).  Two
 * tables for one grid means two different answers to "whose turn is it",
 * and the anchors disagreed — which is a collision.
 *
 * The table is indexed by ROSTER index (not by slot): entry i is the TDMA
 * slot of roster[i].  0xFFFF = that member has no slot. */
static uint16_t s_zone_slot_table[DL_ZONE_MAX_MEMBERS];
static uint8_t  s_zone_slot_n = 0;

/* The zone of every neighbour we hear, parallel to g_anchor.neighbors[].
 * A neighbour in another zone is NOT a clock reference candidate: its time
 * axis is a different one by construction. */
static uint8_t  s_neighbor_zone[ANCHOR_MAX_NEIGHBORS];


/*============================================================================
 * DS-TWR state
 *
 * The child's beacon is placed on the zone reference's grid by mapping the
 * reference's TX instant into the child's clock with the sync model
 *     local = factor * root + offset_dtu.
 * The offset estimate absorbs the reference→child propagation delay (a
 * one-way observation cannot separate clock offset from path length), so the
 * child's beacon lands one propagation delay LATE on the grid.  That delay is
 * a constant per-anchor bias in the Tag's slot-compensated TDOA — 30 ns
 * (≈ 1 m) at 10 m — which no amount of clock filtering can remove.
 *
 * The round trip removes it:
 *   forward leg  reference TX at T1 → child RX at r1
 *   reverse leg  child TX at T2 → reference RX at r2
 *     (r2 - T1) = prop_R->X + factor_root * (T2 - r1) + prop_X->R
 * The reference solves 2*prop and unicasts the correction (FUNC_TWR_CORR);
 * the child shifts its slot instant back onto the grid.
 *==========================================================================*/

/* The instant WE received the reference frame we used as clock reference,
 * and the cycle id that frame carried.  Reported in every beacon so the
 * reference can close the round trip. */
static uint64_t s_ref_rx_ts   = 0;    /* our clock */
static uint16_t s_ref_cycle   = 0;

/* Correction (DTU) received from the zone reference: how much our beacon is
 * late on the grid.  Subtracted from our slot instant. */
static uint32_t s_twr_corr_dtu    = 0;
static uint8_t  s_twr_corr_valid  = 0;
/* Freshness of that correction (P1-3): the Root cycle id in effect when the
 * correction was received.  If our own entry stops arriving, the path delay
 * may have changed (we may have been moved) — the correction then goes
 * stale and we leave the grid until a fresh one shows up. */
static uint16_t s_twr_corr_cycle  = 0;
static uint8_t  s_twr_corr_stale  = 0;

/* Root side: one link state per tracked neighbour. */
typedef struct {
    uint64_t child_tx;      /* the child's TX instant (the child's clock)      */
    uint64_t child_rx_ref;  /* the RX instant the child reported (its clock)   */
    uint16_t ref_cycle;     /* the Root cycle id that RX instant refers to    */
    uint8_t  have;          /* a usable measurement was received              */
    uint32_t corr_dtu;      /* smoothed propagation delay (DTU, CHILD's clock) */
    uint8_t  corr_valid;    /* corr_dtu holds a measurement                   */
    uint32_t corr_count;    /* number of round trips folded into corr_dtu      */
} TwrLinkState;

static TwrLinkState s_twr_link[ANCHOR_MAX_NEIGHBORS];
static uint32_t     s_twr_last_tx_ms = 0;  /* when the last correction batch went out */

/*============================================================================
 * F: the per-neighbour GRID residual (Root side).
 *
 * WHAT IT IS
 *   For every child: how far its beacon ACTUALLY landed from the instant
 *   the Root's grid says it must have landed —
 *
 *       residual = (rx_local - prop_C->R)
 *                - (grid_base + cycle*period + delta_root + slot*6.25 ms)
 *
 *   The first bracket is the child's real TX instant, put on the Root's
 *   clock (our RX instant minus the measured one-way delay); the second is
 *   the grid instant of that slot.
 *
 * WHY THIS IS THE RIGHT NUMBER
 *   The Tag does NOT use the advertised TX stamp: it compensates every
 *   beacon with  toa = rx_local - slot * 6.25 ms  in its own clock.  So the
 *   TDOA bias of anchor k is exactly "how late did anchor k really put its
 *   preamble on the air, compared to the grid instant the Tag assumes".
 *   That is the residual above (up to the Tag's own clock error).
 *
 * WHAT IS IN IT
 *   - the child's own placement error (its slot offset, its clock factor,
 *     its delta_child calibration),
 *   - the child's TX jitter,
 *   - the residual of the propagation estimate: the DS-TWR assumes
 *     prop_R->X ~ prop_X->R, so a per-link TX/RX hardware asymmetry shows up
 *     here as a constant (the Root's own RX delay is the same on every link,
 *     so that part is COMMON to all neighbours and cancels in the trend).
 *   The Root's own delta_root and its own grid placement CANCEL: the child
 *   anchors itself on the Root's ADVERTISED stamp, which carries the same
 *   delta_root.
 *
 * SIGN: positive = the beacon landed LATE with respect to its grid slot.
 *
 * HOW TO READ IT: the interesting signature is the TREND of the residual
 * across the neighbours against their slot index (the slot index is in the
 * TABLE line, printed whenever the slot table changes).  A residual that
 * grows with the slot index is the rate difference times the slot offset
 * (6.25 ms x 20 ppm = 125 ns = 3.75 m per slot), which is exactly the term
 * the Tag's slot compensation cannot remove.
 *
 * Printed 1 Hz per neighbour:  GR,<rank>,<residual cm>,<cs_count>,<cs_q>.
 *==========================================================================*/
static int32_t  s_gr_resid[ANCHOR_MAX_NEIGHBORS];  /* EMA, DTU, Root's clock */
static uint32_t s_gr_count[ANCHOR_MAX_NEIGHBORS];
static uint32_t s_gr_last_ms[ANCHOR_MAX_NEIGHBORS];
static uint8_t  s_gr_valid[ANCHOR_MAX_NEIGHBORS];

/*============================================================================
 * Device TX delay calibration (K_dev)
 *
 * The DW3000 does not put the preamble on the air at the programmed DX_TIME:
 * there is a fixed pipeline delay (digital TX start + PA ramp) between the
 * programmed instant and the antenna.  Call it δ_dev.  It is measured here as
 *     δ = (actual TX timestamp) − (programmed instant)
 * and averaged over the last frames.
 *
 * Why it matters (P0-5):
 *   - In the DS-TWR round trip, using the nominal TX instants biases the
 *     solved propagation delay by (δ_root + f·δ_child)/2.  That term is
 *     PER CHILD, so it does not cancel in the Tag's TDOA — it stays in.
 *   - In the Tag's time-of-arrival,  toa = δ_anchor + path,  so every
 *     anchor contributes its own δ as a constant TDOA bias (≈ 30 cm per ns).
 *
 * Both disappear once the TX instant is corrected with the calibrated δ.
 *
 * THE DX_TIME TRUNCATION (this used to be claimed to be a constant — it is
 * NOT):
 *   dwt_setdelayedtrxtime() writes device time bits [39:8] only, so the
 *   programmed instant is FLOORED to a multiple of 256 DTU (4 ns) and the
 *   beacon leaves up to 255 DTU (1.2 m of path) EARLY.  The old comment
 *   here said the TDMA round is an exact multiple of 256 DTU so the
 *   truncation would be a constant absorbed by the calibration.  That is
 *   false: 50 ms = 3,194,900,000 DTU and 3,194,900,000 mod 256 = 32, so the
 *   Root's truncation ADVANCES 32 DTU every cycle — a sawtooth with an
 *   8-cycle period (0.4 s).  For a child the step is
 *   (period × factor) mod 256, i.e. an arbitrary per-anchor phase.
 *   The truncation is therefore measured OUT of the calibration sample
 *   (the sample is taken against the PROGRAMMED instant, not against the
 *   grid instant) and it is published per frame in tx_err.
 *==========================================================================*/
#define TX_DELAY_SAMPLES  16u
#define TX_DELAY_MIN      4u      /* frames needed before the average is used */
/* Sanity bound for one TX-delay sample (3.1 us).  A real device TX delay
 * is a few hundred ns; a larger difference means the two stamps come from
 * different epochs (a wrap), not from the TX pipeline. */
#define TX_DELAY_MAX_DTU  200000u
static uint64_t s_tx_delay_buf[TX_DELAY_SAMPLES];
static uint8_t  s_tx_delay_idx   = 0;
static uint8_t  s_tx_delay_n     = 0;
static uint32_t s_tx_delay_dtu   = 0;     /* averaged δ in DTU                */
static uint8_t  s_tx_delay_valid = 0;

/* The instant the chip will really program: the DX_TIME register holds
 * device time bits [39:8], so the programmed instant is the grid instant
 * floored to a multiple of 256 DTU.  Everything that reasons about "when
 * did the beacon really leave" has to use THIS instant, not the grid one. */
static uint64_t dx_time_programmed(uint64_t scheduled)
{
    return scheduled & ~0xFFULL;
}

/* The truncation of this frame: how much EARLIER than the grid instant the
 * beacon leaves, because the DX_TIME register cannot express the remainder.
 *   0        -> the grid instant is a multiple of 256 DTU (no loss)
 *   -255     -> the grid instant is 1 DTU above a multiple (max loss)
 * In DTU.  A pure function of the grid instant, so it is known BEFORE the
 * frame is sent — which is what lets the anchor publish it in the same
 * frame it applies to. */
static int32_t dx_time_trunc_err(uint64_t scheduled)
{
    return -(int32_t)(scheduled & 0xFFULL);
}

/* Record one (actual − programmed) TX delay sample and refresh the average. */
static void tx_delay_note(uint64_t delta_dtu)
{
    s_tx_delay_buf[s_tx_delay_idx] = delta_dtu;
    s_tx_delay_idx = (uint8_t)((s_tx_delay_idx + 1u) % TX_DELAY_SAMPLES);
    if (s_tx_delay_n < TX_DELAY_SAMPLES) s_tx_delay_n++;

    uint64_t sum = 0;
    uint8_t i;
    for (i = 0; i < s_tx_delay_n; i++) sum += s_tx_delay_buf[i];
    s_tx_delay_dtu = (uint32_t)(sum / s_tx_delay_n);
    if (s_tx_delay_n >= TX_DELAY_MIN) s_tx_delay_valid = 1;
}

/*============================================================================
 * P1-9: the ONE place where the anchor leaves the grid.
 *
 * Losing the slot silently is the worst failure mode of the TDMA: the
 * anchor simply stops transmitting on the grid and the Tag sees a missing
 * anchor with no explanation.  Every reset of my_slot_idx therefore goes
 * through this function, which logs the reason.
 *==========================================================================*/
static void anchor_clear_slot(const char *reason)
{
    if (g_anchor.my_slot_idx != 255) {
        char dbg[72];
        sprintf(dbg, "SLOT_CLEAR %s (was %u)\r\n",
                reason, (unsigned)g_anchor.my_slot_idx);
        DBG_PRINT(dbg);
    }
    g_anchor.my_slot_idx = 255;
}

/*============================================================================
 * Root side: the ACTUAL TX instant of the last few cycles, keyed by cycle id.
 *
 * The DS-TWR round trip needs the Root's real TX instant (T1).  Using the
 * nominal grid instant instead leaks the grid placement error and δ_root
 * straight into the solved propagation delay (both of them ~ the whole
 * TDOA budget).  The history is short because the reference frame is at most
 * a couple of cycles old.
 *==========================================================================*/
#define ZONE_REF_TX_HIST 8u
static uint64_t s_zone_ref_tx_ts[ZONE_REF_TX_HIST];
static uint16_t s_zone_ref_tx_cycle[ZONE_REF_TX_HIST];
static uint8_t  s_zone_ref_tx_idx = 0;

/* Look up the zone reference's ACTUAL TX instant for a cycle id
 * (0 = not in history). */
static uint64_t zone_ref_tx_ts_for_cycle(uint16_t cycle)
{
    int i;
    for (i = 0; i < ZONE_REF_TX_HIST; i++) {
        /* newest first */
        uint8_t k = (uint8_t)((s_zone_ref_tx_idx + 1u + i) % ZONE_REF_TX_HIST);
        if (s_zone_ref_tx_ts[k] != 0 && s_zone_ref_tx_cycle[k] == cycle) {
            return s_zone_ref_tx_ts[k];
        }
    }
    return 0;
}

/* Manual network state: controlled by Gateway's NETWORK_START command */
static NetworkState s_net_state = NET_IDLE;
/* The zone's clock reference (M3).
 *
 * In the old design there was ONE Root for the whole network and every
 * anchor placed its slot instants on that Root's clock.  Now there is one
 * reference PER ZONE: the anchor named by the gateway in NETWORK_START
 * (DL_TS_NET_ZREF_IDX).  The gateway takes it from the host's choice, so
 * it is a CONFIGURATION, not the result of an election race between
 * anchors that may not hear each other.
 *
 * The name is "reference", not "Root", because it carries no hierarchy:
 * it does not own the slot table (the gateway does), it does not own the
 * parameter sync, and it does not have to be the anchor that others
 * "belong" to. */
static uint16_t     s_zone_ref_rank = 0;     /* the zone's clock reference */
static uint8_t      s_net_slot_idx = 255;    /* this anchor's assigned slot */
static uint32_t     s_net_start_ms = 0;      /* when NETWORK_START was received */
static uint32_t     s_last_start_ms = 0;     /* when NETWORK_START was last applied (dedup) */

/*============================================================================
 * Helpers
 *============================================================================*/
static uint64_t pack_eui64_u64(uint8_t *dst, uint64_t eui)
{
    /* EUI64 little-endian (LSB first) */
    int i;
    for (i = 0; i < 8; i++) {
        dst[i] = (uint8_t)((eui >> (i * 8)) & 0xFF);
    }
    return eui;
}

static uint64_t unpack_eui64_u64(const uint8_t *src)
{
    uint64_t eui = 0;
    int i;
    for (i = 0; i < 8; i++) {
        eui |= ((uint64_t)src[i]) << (i * 8);
    }
    return eui;
}

/* Derive 32-bit UID from STM32 96-bit unique ID */
static uint32_t compute_uid32(void)
{
    uint32_t id0 = HAL_GetUIDw0();
    uint32_t id1 = HAL_GetUIDw1();
    uint32_t id2 = HAL_GetUIDw2();
    return id0 ^ id1 ^ id2;
}

/* Get rank from UID — CRC16 over the full 96-bit STM32 unique ID.
 *
 * P1-4: the old scheme was `uid % 1000`, i.e. only 999 distinct ranks for an
 * unlimited number of anchors.  Two anchors in the room could therefore end up
 * with the SAME 802.15.4 short address, and the operator would see them
 * collapsed into one device in the host list.  A CRC16 over the whole UID
 * gives 65535 distinct ranks with a ~2^-16 collision probability.
 * Rank 0 stays reserved for the gateway / legacy master. */
static uint16_t compute_rank_from_uid(void)
{
    uint32_t w0 = HAL_GetUIDw0();
    uint32_t w1 = HAL_GetUIDw1();
    uint32_t w2 = HAL_GetUIDw2();
    uint8_t  idb[12];
    uint16_t crc = 0xFFFFu;
    int i, b;

    for (i = 0; i < 4; i++) idb[i]     = (uint8_t)((w0 >> (i * 8)) & 0xFF);
    for (i = 0; i < 4; i++) idb[4 + i] = (uint8_t)((w1 >> (i * 8)) & 0xFF);
    for (i = 0; i < 4; i++) idb[8 + i] = (uint8_t)((w2 >> (i * 8)) & 0xFF);

    for (i = 0; i < 12; i++) {
        crc ^= (uint16_t)((uint16_t)idb[i] << 8);
        for (b = 0; b < 8; b++) {
            if (crc & 0x8000u) crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else               crc = (uint16_t)(crc << 1);
        }
    }
    if (crc == 0) crc = 1;  /* Reserve 0 for the gateway / legacy master */
    return crc;
}

/* Low 64 bit of the 96-bit STM32 UID, little-endian.
 * P1-4: the rank is only 16 bit, so two anchors can collide.  The gateway
 * compares this fingerprint to detect "same rank, different anchor" and warn
 * the operator instead of silently showing one device twice. */
static uint64_t uid_fingerprint64(void)
{
    uint32_t w0 = HAL_GetUIDw0();
    uint32_t w1 = HAL_GetUIDw1();
    uint64_t fp = 0;
    int i;
    for (i = 0; i < 4; i++) fp |= ((uint64_t)((w0 >> (i * 8)) & 0xFF)) << (i * 8);
    for (i = 0; i < 4; i++) fp |= ((uint64_t)((w1 >> (i * 8)) & 0xFF)) << (32 + i * 8);
    return fp;
}

/* Compare rx buffer against pattern, masking SN/DST/SRC.
 * Returns 1 if header matches (with masked fields ignored), 0 otherwise. */
static int match_header(uint8_t *rx, uint8_t *pattern, uint8_t len,
                       uint8_t skip_sn, uint8_t skip_dst, uint8_t skip_src)
{
    uint8_t i;
    for (i = 0; i < len; i++) {
        if (i == 2 && skip_sn) continue;
        if ((i == 5 || i == 6) && skip_dst) continue;
        if ((i == 7 || i == 8) && skip_src) continue;
        if (rx[i] != pattern[i]) return 0;
    }
    return 1;
}

/* R7 / G: the rank → coordinate TABLE is gone.
 *
 * It was a write-only store: dl_set_anchor_coord() wrote a row, and the
 * only reader (dl_get_anchor_coord()) had been dead for a long time —
 * the tag builds its own anchor array out of the coordinates the
 * beacons carry, and the anchor's own coordinate goes out in its own
 * beacon (g_anchor.my_pos).  So the table was a second copy of a
 * coordinate that already had a home, and its only "user" was the
 * gateway calling a NO-OP stub (see uwb_gateway/Src/gateway_cmd.c).
 *
 * The anchor's own coordinate now lives in exactly two places:
 *   g_anchor.my_pos  — the RAM copy that goes out in the TimeSync beacon
 *   the flash page    — so it survives the power cycle (R7 / C)
 * Both are written in the same place (anchor_handle_coord_write). */

static int find_or_alloc_neighbor_slot(uint16_t rank)
{
    int i;
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        /* Allocate on first uninitialized slot */
        if (!g_anchor.neighbors[i].initialized) {
            clock_sync_init(&g_anchor.neighbors[i], 1.0, 0.0,
                            0.0, 0.0, 0.0);  /* defaults */
            g_anchor.neighbors[i].neighbor_rank = rank;
            g_anchor.last_heard_ms[i] = HAL_GetTick();
            return i;
        }
    }
    /* No free slot — overwrite the OLDEST entry, i.e. the one that has not
     * been heard from for the longest time.
     *
     * P2-6: the old code picked the HIGHEST last_heard_ms, which is the
     * most RECENTLY heard neighbour — exactly the one we want to keep.
     * With more than ANCHOR_MAX_NEIGHBORS neighbours the list therefore
     * thrashed: every new neighbour threw away the freshest entry, the
     * clock model of the anchors we could actually hear was reset over
     * and over, and the Root's view of the network kept changing.
     *
     * HAL_GetTick() is a free-running 32-bit counter, so the comparison
     * has to survive the wrap: the difference is evaluated as a SIGNED
     * 32-bit value, which is correct across the wrap point.
     */
    int oldest = 0;
    uint32_t oldest_ms = g_anchor.last_heard_ms[0];
    for (i = 1; i < ANCHOR_MAX_NEIGHBORS; i++) {
        int32_t d = (int32_t)(g_anchor.last_heard_ms[i] - oldest_ms);
        if (d < 0) {           /* strictly older than the current candidate */
            oldest_ms = g_anchor.last_heard_ms[i];
            oldest = i;
        }
    }
    clock_sync_init(&g_anchor.neighbors[oldest], 1.0, 0.0, 0.0, 0.0, 0.0);
    g_anchor.neighbors[oldest].neighbor_rank = rank;
    g_anchor.last_heard_ms[oldest] = HAL_GetTick();
    return oldest;
}

static int find_neighbor_slot_by_rank(uint16_t rank)
{
    int i;
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        if (g_anchor.neighbors[i].initialized
            && g_anchor.neighbors[i].neighbor_rank == rank) {
            return i;
        }
    }
    return -1;
}

/* TDMA slot scheduling helpers ------------------------------------------------*/

/* Find which slot index this anchor's rank occupies.
 * Returns 255 if not found (no slot assigned). */
static uint8_t find_my_slot(uint16_t my_rank)
{
    int i;
    for (i = 0; i < ANCHOR_MAX_SLOTS; i++) {
        if (g_anchor.slot_owners[i] == my_rank) return (uint8_t)i;
    }
    return 255;
}

/*============================================================================
 * The zone's slot table (M3)
 *
 * ONE table for the whole zone, and it comes from ONE place: the GATEWAY.
 *
 * The old scheme had two.  The Root built one from the roster and broadcast
 * it, and every anchor ALSO built a private one out of whatever neighbours
 * it happened to hear (tdma_build_table_from_neighbors()).  Two tables for
 * one grid means two different answers to "whose turn is it", and the
 * anchors disagreed — which is a collision, and a beacon that lands in the
 * wrong slot is charged to the TDOA as a real time difference.
 *
 * WHY THE TABLE HAS TO BE SHARED: the Tag compensates every beacon with
 *     toa_equiv = rx_local - slot x 6.25 ms
 * The slot is what tells the Tag HOW LATE the beacon was sent.  If one
 * anchor rebuilt the table from its own neighbours, ONE evicted or newly
 * heard anchor shifts the slot of every anchor behind it — and the Tag
 * compensates those beacons against the wrong slot instant, i.e. off by a
 * multiple of 6.25 ms (a multiple of ~2 km of path).
 *
 * The gateway's table is indexed by ROSTER index: entry i is the TDMA slot
 * of roster[i].  0xFFFF = that member has no slot.
 *
 * The anchor's OWN slot is taken from that table directly.  There is no
 * "tentative slot", no "wait until the Root admits us" state and no ALOHA:
 * the gateway knows the membership before it sends the command, so the
 * anchor knows its slot the moment the command arrives.
 *
 * An anchor that is HEARD but NOT LISTED gets NO slot: it stays off the
 * grid, and the Tag excludes it (it skips every anchor whose slot is
 * unknown).
 *==========================================================================*/
static void tdma_build_table(void)
{
    int i, j;

    for (i = 0; i < ANCHOR_MAX_SLOTS; i++) g_anchor.slot_owners[i] = 0;

    for (i = 0; i < (int)s_roster_n; i++) {
        uint16_t r = s_roster[i];
        uint16_t sl;
        if (r == 0) continue;
        sl = (i < (int)s_zone_slot_n) ? s_zone_slot_table[i] : 0xFFFFu;
        if (sl == 0xFFFFu || sl >= (uint16_t)ANCHOR_MAX_SLOTS) continue;
        /* One slot per anchor: if two roster entries claim the same slot,
         * the first one wins — a duplicated slot would put two anchors on
         * the same instant, which is a collision. */
        bool dup = false;
        for (j = 0; j < ANCHOR_MAX_SLOTS; j++) {
            if (g_anchor.slot_owners[j] == r) { dup = true; break; }
        }
        if (dup) continue;
        g_anchor.slot_owners[sl] = r;
    }

    /* My own slot: the one the gateway gave MY roster entry. */
    {
        uint8_t my_slot = 255;
        for (i = 0; i < (int)s_roster_n; i++) {
            if (s_roster[i] != g_anchor.rank) continue;
            if (i < (int)s_zone_slot_n) {
                uint16_t sl = s_zone_slot_table[i];
                if (sl != 0xFFFFu && sl < (uint16_t)ANCHOR_MAX_SLOTS) {
                    my_slot = (uint8_t)sl;
                }
            }
            break;
        }
        g_anchor.my_slot_idx = my_slot;
        s_net_slot_idx = my_slot;
    }
}

/*============================================================================
 * TDMA grid (P0-3) — ONE single time source for the whole scheduler
 *
 * The old code decided "is it my slot?" from HAL_GetTick() % 50 ms while the
 * actual transmission was scheduled on the DW3000 SYS_TIME axis (root_tx_ts +
 * slot × 10 ms — the slot was 10 ms back then, it is 6.25 ms now).
 * Those two clocks are unrelated, so the gate and the radio
 * disagreed: an anchor could pass the gate and then have its delayed TX land
 * outside its slot (or be silently dropped), which in the worst case meant an
 * entire cycle without any beacon from that anchor.  The Tag then paired
 * beacons from two different cycles and produced garbage TDOA.
 *
 * Everything below is derived from the DW3000 SYS_TIME counter:
 *   • the grid origin is the Root's beacon TX timestamp (the Root defines the
 *     cycle),
 *   • our slot instant is  origin + my_slot × 6.25 ms,
 *   • the Root's clock is mapped into OUR clock with the clock-sync model we
 *     maintain towards the Root (each DW3000's SYS_TIME starts at 0 on
 *     power-up, so the raw Root timestamp is NOT usable as a local target).
 *==========================================================================*/

/* Current SYS_TIME, extended to 64 bit (the 40-bit counter wraps every 17.21 s).
 *
 * The epoch (the number of wraps so far) is CARRIED OVER from the previous
 * call and only the low 40 bits are replaced by the new reading.  The old
 * code added 2^40 to the raw value in the single cycle in which the wrap
 * was detected and then stored that value — from the next call on the
 * epoch was gone again, so the "extended" clock silently fell back into the
 * raw 40-bit domain and only the wrap cycle itself was off by 2^40.  That
 * single cycle was enough to break everything that compares a local
 * instant with another one (the grid, the DS-TWR round trip, the TX-delay
 * calibration). */
static uint64_t now_sys_ext(void)
{
    uint64_t raw = get_sys_timestamp_u64() & 0xFFFFFFFFFFULL;
    uint64_t ext = s_sys_time_ext;
    if (ext != 0) {
        uint64_t last_raw = ext & 0xFFFFFFFFFFULL;
        uint64_t epoch    = ext & ~0xFFFFFFFFFFULL;
        if (raw < last_raw && (last_raw - raw) > (1ULL << 39)) {
            epoch += (1ULL << 40);      /* the counter wrapped */
        }
        ext = epoch | raw;
    } else {
        ext = raw;
    }
    s_sys_time_ext = ext;
    return ext;
}

/* Local RX timestamp, extended to the same 64-bit timeline as now_sys_ext().
 *
 * The DW3000's RX timestamp is a 40-bit counter that wraps every 17.21 s.
 * Every local instant that is compared with another local instant (the grid
 * arithmetic, the DS-TWR round trip, the clock-sync rate window) therefore
 * has to live in the EXTENDED timeline: mixing a raw 40-bit stamp with an
 * extended one breaks every comparison as soon as the first wrap happens
 * (the raw stamp restarts at 0 while the extended one keeps counting).
 *
 * The RX latch is read FIRST and SYS_TIME afterwards, so SYS_TIME is
 * guaranteed to be >= the RX instant.  The epoch of the result is taken
 * from SYS_TIME; an RX instant that still belongs to the previous epoch
 * (the wrap happened between the frame and the SYS_TIME read) is pulled
 * back by one wrap.  The 512-DTU tolerance covers the truncation of
 * SYS_TIME, whose low 8 bits are always zero (it is read as a 32-bit
 * register and shifted up by 8). */
static uint64_t rx_ts_ext(void)
{
    uint64_t raw = get_rx_timestamp_u64() & 0xFFFFFFFFFFULL;
    uint64_t now = now_sys_ext();          /* SYS_TIME read AFTER the latch */
    uint64_t ext = (now & ~0xFFFFFFFFFFULL) | raw;
    if (ext > now + 512ULL && ext >= (1ULL << 40)) ext -= (1ULL << 40);
    return ext;
}

/* Am I the reference anchor of my zone?
 *
 * The reference is DESIGNATED by the gateway (NETWORK_START), it is not
 * elected: it is the anchor whose clock defines the zone's common time
 * axis.  It carries no hierarchy — no parent, no children list, no slot
 * table of its own (the gateway hands that out). */
static bool am_zone_ref(void)
{
    return (s_zone_ref_rank != 0 && g_anchor.rank == s_zone_ref_rank);
}

/* Clock-sync model of this anchor towards the ZONE REFERENCE (if any).
 *
 * This is the edge that carries the zone's clock: the reference anchor's
 * programmed instants are the axis every member of the zone places its own
 * slot instants on.  It is an ordinary edge in the neighbour table — the
 * "no Root" architecture has no privileged link, it has one link that
 * happens to be the axis of THIS zone.
 *
 * M3: the reference is the one the GATEWAY named.  An anchor does NOT
 * pick a different one on its own: a unilateral switch would put this
 * anchor on a DIFFERENT time axis than the rest of the zone, and the
 * slot-compensated TDOA between them would be meaningless.  Re-designating
 * the reference is therefore a ZONE-wide event, driven by the host. */
static const AnchorClockSync *ref_sync(void)
{
    int i;
    if (g_anchor.zone_ref_rank == 0 || g_anchor.zone_ref_rank == 0xFFFFu) return NULL;
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        if (g_anchor.neighbors[i].initialized
            && g_anchor.neighbors[i].neighbor_rank == g_anchor.zone_ref_rank) {
            return &g_anchor.neighbors[i];
        }
    }
    return NULL;
}

/* Mutable variant of ref_sync() — used to book TX-side events (GTX freeze,
 * delayed-TX fallback) on the link towards the zone reference. */
static AnchorClockSync *ref_sync_mut(void)
{
    int i;
    if (g_anchor.zone_ref_rank == 0 || g_anchor.zone_ref_rank == 0xFFFFu) return NULL;
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        if (g_anchor.neighbors[i].initialized
            && g_anchor.neighbors[i].neighbor_rank == g_anchor.zone_ref_rank) {
            return &g_anchor.neighbors[i];
        }
    }
    return NULL;
}

/* Map an instant expressed in the zone reference's clock into this anchor's
 * clock.  The sync model is  local_rx ≈ factor * remote_tx + offset_dtu, i.e.
 *   local_clock = factor * remote_clock + offset_dtu.
 * Without a converged model we fall back to identity (assume identical
 * clocks) — the grid still works, only the absolute slot accuracy degrades.
 *
 * The stamp MUST be the RAW 40-bit stamp of the remote clock: the sync
 * model is anchored at a reference sample (P0-6), so only stamps of the
 * same 40-bit domain can be converted.  Passing the 64-bit extended stamp
 * would mix two domains and produce a meaningless number.
 *
 * NOTE: this form is only used for DIAGNOSTICS.  Its error is
 * factor_error * (ts - ref_tx), i.e. it is only accurate for stamps close
 * to the reference — far too coarse to place a beacon on the grid.  The
 * grid origin is taken from our own RX instant of the reference's beacon
 * instead (see anchor_rx_timesync()). */
static uint64_t zone_ref_clock_to_local(uint64_t ref_ts)
{
    const AnchorClockSync *s = ref_sync();
    if (!s || s->update_count < 3) return ref_ts;
    double v = s->factor * (double)ref_ts + (double)s->offset_dtu;
    if (v < 0.0) v = 0.0;
    return (uint64_t)v;
}

/* Compute the exact instant of our next slot on the ZONE grid.
 *
 *   *target_out : the instant (OUR clock) at which we must transmit
 *   *cycle_out  : TDMA cycle counter to stamp into the frame
 *
 * Returns false when no grid is known yet (no reference beacon heard).
 */
static bool tdma_grid_target(uint64_t *target_out, uint16_t *cycle_out)
{
    uint64_t period = (uint64_t)DL_TIMESYNC_PERIOD_UUS * UUS_TO_DWT_TIME;

    if (am_zone_ref()) {
        /* ── Reference: the grid origin is our own first beacon of this zone ── */
        if (s_zone_grid_base == 0) return false;
        uint64_t now = now_sys_ext();
        if (now < s_zone_grid_base) return false;
        uint64_t k    = (now - s_zone_grid_base) / period;
        uint64_t tgt = s_zone_grid_base + k * period;
        uint16_t cyc = (uint16_t)(k & 0xFFFFu);
        /* If this round's instant has already passed, take the next one.
         * The criterion is "the instant is gone", NOT "the instant is more
         * than LEAD in the past": with the latter the anchor kept an already
         * passed instant as its target after its own transmission, dropped
         * that round and then spun on the stale target until the lead had
         * elapsed — a whole round of silence plus a busy-wait. */
        if (tgt <= now) {
            tgt += period;
            cyc = (uint16_t)(cyc + 1u);
        }
        /* The reference owns the zone's grid: its cycle length IS the
         * nominal period. */
        s_grid_period = period;

        /* Reference-side grid diagnostic — the mirror of the member's GRID
         * line.  Without it the reference's grid would be invisible in the
         * log (a reference never receives its own beacon, so the member-side
         * diagnostic never runs on it).
         *
         * dlt sweeps 0..period by DESIGN here: the reference schedules the
         * NEXT grid instant, so the margin grows until that instant passes
         * and then jumps back to a full period.  The cycle index k is the
         * quantity to watch — it must advance by one per cycle. */
        {
            static uint32_t s_last_diag_ms;
            uint32_t now_ms = HAL_GetTick();
            if (now_ms - s_last_diag_ms > 2000u) {
                s_last_diag_ms = now_ms;
                long dlt_us = (long)(((int64_t)tgt - (int64_t)now)
                                     / (int64_t)UUS_TO_DWT_TIME);
                char dbg[64];
                /* D7: the prefix "GRID_REF" was used by TWO diagnostics with
                 * different meanings.  This one reports the grid reference
                 * instant (k, cycle, time to the next instant) → GRID_TS.
                 * The DS-TWR correction residual below is TWR_RESID. */
                sprintf(dbg, "GRID_TS k=%lu cyc=%u dlt_us=%ld\r\n",
                        (unsigned long)k, (unsigned)cyc, dlt_us);
                DBG_PRINT(dbg);
            }
        }
        *target_out = tgt;
        *cycle_out  = cyc;
        return true;
    }

    /* ── Member: origin = the reference's beacon TX instant, in our clock ── */
    if (!g_tdma_ref.have_ref) return false;
    if (g_anchor.my_slot_idx == 255) return false;   /* not admitted yet */

    /* The sync model is  local = factor * remote + offset_dtu, i.e. `factor`
     * is OUR clock rate relative to the reference's.  An interval measured in
     * the reference's clock is therefore factor × longer in ours.  The old code
     * divided instead of multiplying — invisible while the factor estimate
     * was stuck at 1.0, but at 200 ppm it displaced the slot instant by
     * slot × 6.25 ms × 200 ppm = 1.25 µs per slot (875 ns ≈ 262 m of path
     * at slot 7), far above the 0.67 ns the 20 cm target needs. */
    double f = 1.0;
    const AnchorClockSync *s = ref_sync();
    if (s && s->update_count >= 3) f = s->factor;
    if (!(f > 0.5 && f < 2.0)) f = 1.0;
    uint64_t period_local = (uint64_t)((double)period * f);
    if (period_local == 0) period_local = period;

    /* A member's grid cycle is measured in ITS OWN clock: one reference cycle
     * lasts period_local here, not period.  Publish it so the one-TX-per-cycle
     * guard and the next-cycle wake-up estimate work in the same domain as
     * the target instant they compare against. */
    s_grid_period = period_local;

    uint64_t now = now_sys_ext();
    if (now < g_tdma_ref.base_local_time) return false;
    /* Cycles elapsed since the reference beacon (the reference is refreshed
     * on every reference beacon, so this stays within ±1 cycle). */
    uint64_t k    = (now - g_tdma_ref.base_local_time) / period_local;
    uint64_t slot_off = (uint64_t)((double)((uint64_t)g_anchor.my_slot_idx
                                             * ANCHOR_SLOT_DTU_US * UUS_TO_DWT_TIME) * f);
    uint64_t tgt  = g_tdma_ref.base_origin + k * period_local + slot_off;

    /* DS-TWR: the reference→member propagation delay is already removed from
     * base_origin (it is the instant the reference's beacon was TRANSMITTED,
     * not the instant it arrived), so no further shift is needed here.  The
     * correction s_twr_corr_dtu is applied where base_origin is built. */

    uint16_t cyc  = (uint16_t)(g_tdma_ref.ref_cycle_id + (uint16_t)k);
    /* Same rule as on the Root: the instant has passed → take the next one. */
    if (tgt <= now) {
        tgt += period_local;
        cyc = (uint16_t)(cyc + 1u);
    }
    *target_out = tgt;
    *cycle_out  = cyc;
    return true;
}

/* Check if it is safe to transmit right now based on the TDMA schedule.
 *
 * P0-3: the gate and the transmission now share the SAME time source — the
 * function hands the caller the exact instant to transmit at, and it also
 * guarantees at most ONE transmission per TDMA round (never two in the same
 * slot, and never a whole round skipped because the gate and the radio
 * disagreed).
 *
 * Returns true if TX is permitted; *target_out / *cycle_out are then valid.
 */
static bool tdma_may_tx(uint64_t *target_out, uint16_t *cycle_out)
{
    /* Not in a zone yet → silent.  There is no ALOHA and no confirmation
     * handshake any more: the gateway's NETWORK_START carries the slot
     * table, so the anchor knows its slot the moment the command arrives. */
    if (s_net_state != NET_RUNNING) return false;

    /* ── The zone reference is the axis ────────────────────────────────────
     * A member that has not heard the reference for DL_REF_STALE_MS cannot
     * know its slot instant any more: it leaves the grid instead of
     * transmitting at a guessed instant (a mis-timed beacon poisons the
     * TDOA of every other anchor in that cycle).
     *
     * The reference itself keeps beaconing — it owns the zone's grid, and a
     * one-way link must not silence the zone. */
    if (!am_zone_ref()) {
        if (!g_tdma_ref.have_ref) return false;
        uint32_t age_ms = HAL_GetTick() - g_tdma_ref.ref_rx_ms;
        if (age_ms > (uint32_t)DL_REF_STALE_MS) return false;
    }

    if (!tdma_grid_target(target_out, cycle_out)) return false;

    /* At most one transmission per TDMA round: the grid instant of the round
     * we already used must not be reused.  The threshold is HALF of the
     * ACTUAL grid period (s_grid_period), not of the nominal one: a member's
     * cycle is period x factor in its own clock, and comparing against a
     * period taken from another clock domain is exactly the kind of silent
     * mismatch that later turns into "two beacons in one cycle". */
    uint64_t period = s_grid_period ? s_grid_period
                   : (uint64_t)DL_TIMESYNC_PERIOD_UUS * UUS_TO_DWT_TIME;
    if (s_last_tx_target != 0 && *target_out <= s_last_tx_target + period / 2u) {
        return false;   /* this round was already transmitted */
    }
    return true;
}

/*============================================================================
 * OUR OWN TDMA SLOT — the window in which our own beacon goes out.
 *
 * The TWTT exchange puts TWO extra frames on the air: the ping (which we
 * send ourselves, one millisecond behind our own beacon) and the answer
 * (which a peer asks us for, and which we send 0.7 ms after the request
 * arrived — at an arbitrary instant of our timeline).  Both of them have to
 * stay clear of OUR OWN beacon: the beacon and the extra frame share one
 * TX buffer and one delayed-TX register, so a frame programmed into the
 * beacon's slot OVERWRITES the beacon and the anchor misses its slot for
 * the whole round.
 *
 * This helper is the ONE place that knows where our own slot is, so the
 * three users (the TDMA gate, the answer, the ping) cannot disagree:
 *
 *   tdma_may_tx()    — the slot instant this returns IS the beacon's
 *   twtt_handle_req() — refuse to answer inside our own slot
 *   twtt_ping_round() — the ping must FIT inside our own slot
 *
 * Everything is on OUR clock (the same axis the delayed TX is programmed
 * on).
 *==========================================================================*/
typedef struct {
    uint64_t start;   /* the instant our own beacon goes out          */
    uint64_t len;     /* the length of our slot                       */
    uint64_t period;  /* the distance between two of our own slots    */
} TdmaSlot;

static bool tdma_slot_get(TdmaSlot *sl)
{
    uint64_t period    = (uint64_t)DL_TIMESYNC_PERIOD_UUS * UUS_TO_DWT_TIME;
    uint64_t slot_len  = (uint64_t)ANCHOR_SLOT_DTU_US * UUS_TO_DWT_TIME;
    uint64_t now;

    if (am_zone_ref()) {
        /* The reference owns the grid: its slot is the grid instant. */
        if (s_zone_grid_base == 0) return false;
        now = now_sys_ext();
        if (now < s_zone_grid_base) return false;
        uint64_t k = (now - s_zone_grid_base) / period;
        sl->start  = s_zone_grid_base + k * period;
        sl->len    = slot_len;
        sl->period = period;
    } else {
        /* A member: the slot offset comes from the zone's slot table, and
         * the cycle is measured in OUR clock (the model's factor).  The
         * formula is the one of tdma_grid_target(), so the slot this
         * returns is the slot the beacon really goes out in. */
        double f = 1.0;
        const AnchorClockSync *s = ref_sync();
        if (!g_tdma_ref.have_ref) return false;
        if (g_anchor.my_slot_idx == 255) return false;
        if (s && s->update_count >= 3) f = s->factor;
        if (!(f > 0.5 && f < 2.0)) f = 1.0;
        uint64_t period_local = (uint64_t)((double)period * f);
        if (period_local == 0) period_local = period;
        uint64_t slot_off = (uint64_t)((double)((uint64_t)g_anchor.my_slot_idx
                                                 * ANCHOR_SLOT_DTU_US
                                                 * UUS_TO_DWT_TIME) * f);
        now = now_sys_ext();
        if (now < g_tdma_ref.base_local_time) return false;
        uint64_t k = (now - g_tdma_ref.base_local_time) / period_local;
        sl->start  = g_tdma_ref.base_origin + k * period_local + slot_off;
        sl->len    = (uint64_t)((double)slot_len * f);
        sl->period = period_local;
    }
    /* If the slot we are in is already over, the next one is the one that
     * matters (the beacon of this round has gone out). */
    if (now >= sl->start + sl->len) sl->start += sl->period;
    return true;
}

/* Does the instant `t` fall inside OUR OWN slot (the slot itself plus the
 * `margin`)?  The margin is what has to stay free too: the frame that
 * goes out at `t` is still on the air for a while. */
static bool tdma_in_own_slot(uint64_t t, uint64_t margin)
{
    TdmaSlot sl;
    int64_t d, p;

    if (!tdma_slot_get(&sl)) return false;
    if (sl.period == 0) return false;
    d = (int64_t)(t - sl.start);
    p = (int64_t)sl.period;
    d = d % p;
    if (d < 0) d += p;
    return (d < (int64_t)(sl.len + margin));
}

/*============================================================================
 * TimeSync TX — one beacon per TDMA cycle, at our slot instant
 *
 * scheduled_tx : the exact instant (our DW3000 clock) to transmit at.
 *                0 → transmit immediately (the zone reference's bootstrap).
 * cycle_id     : TDMA cycle counter to stamp into the frame (P0-4).
 *============================================================================*/
static void anchor_tx_timesync(uint64_t scheduled_tx, uint16_t cycle_id)
{
    uint8_t pkt[96];
    memset(pkt, 0, sizeof(pkt));   /* zero-initialize: clears TS_UPPER zone (buf[15..17]) */

    /* IEEE 802.15.4 header */
    pkt[0] = 0x41; pkt[1] = 0x88;
    pkt[2] = (uint8_t)(g_anchor.seq & 0xFF);
    pkt[3] = 0xCA; pkt[4] = 0xDE;
    pkt[5] = 0xFF; pkt[6] = 0xFF;
    pkt[7] = (uint8_t)(g_anchor.rank & 0xFF);
    pkt[8] = (uint8_t)((g_anchor.rank >> 8) & 0xFF);
    pkt[9] = FUNC_DOWNLINK_BEACON;

    /* ── P0-2: THIS frame's TX instant, not the previous frame's ──────────
     * The frame used to carry prev_tx_ts_ext while every receiver paired it
     * with THIS frame's rx_local — a whole TDMA round (50 ms) plus the
     * propagation delay leaked into the clock offset estimate, so the filter
     * learned a wrong quantity and the child's grid placement inherited the
     * Root's per-cycle TX jitter.
     *
     * For a delayed (on-grid) frame the TX instant IS the programmed target
     * of dwt_setdelayedtrxtime() — known exactly before the frame is built
     * and accurate to the 8-DTU (125 ps) hardware granularity — so the
     * PRECISE flag is set.
     * For an immediate frame (the reference's bootstrap) the real TX instant can only
     * be read after the transmission, so we put the current SYS_TIME (an
     * estimate, off by the SPI write + starttx latency ≈ 30 µs) and CLEAR the
     * PRECISE flag: receivers must not use imprecise timestamps for the
     * clock model or for the grid origin. */
    if (scheduled_tx != 0 && s_tx_delay_valid) {
        /* The advertised TX instant is the instant the preamble actually
         * reaches the antenna: the PROGRAMMED instant (the grid instant
         * floored to the DX_TIME granularity of 256 DTU) PLUS the
         * calibrated device TX delay.  That is the only instant every
         * receiver can compare against (clock model, DS-TWR round trip,
         * Tag's TDOA).  Without the +δ the anchor's own TX latency shows up
         * as a constant TDOA bias of δ (≈ 30 cm per ns); without the
         * truncation correction the stamp is up to 255 DTU (1.2 m of path)
         * off, because the DX_TIME register simply cannot express the
         * remainder of the grid instant. */
        pack_40bit_ts(&pkt[DL_TS_TX_TS_IDX],
                      dx_time_programmed(scheduled_tx) + (uint64_t)s_tx_delay_dtu);
        pkt[DL_TS_FLAGS_IDX] |= DL_TS_FLAG_TX_TS_PRECISE;
    } else if (scheduled_tx != 0) {
        /* Calibration not yet available (first frames after boot): advertise
         * the programmed instant but do NOT claim it is precise — a δ-biased
         * stamp must not enter the clock model. */
        pack_40bit_ts(&pkt[DL_TS_TX_TS_IDX], dx_time_programmed(scheduled_tx));
    } else {
        pack_40bit_ts(&pkt[DL_TS_TX_TS_IDX], now_sys_ext());
    }

    /* ── tx_err: this frame's DEPARTURE ERROR ─────────────────────────────
     * The instant the beacon leaves the antenna is not the instant the
     * anchor aimed at:
     *   • the DX_TIME register can only express multiples of 256 DTU, so
     *     the programmed instant is the grid instant FLOORED — the beacon
     *     leaves up to 255 DTU (1.2 m of path) EARLY;
     *   • the device TX delay δ adds the pipeline latency on top.
     * The receiver (the Tag) removes both from its TDOA observable, so
     * they have to be published PER FRAME: the truncation is different for
     * every frame and for every anchor.
     *
     * The Root publishes its δ as well, because the Root does NOT pull its
     * own grid target back by δ̂ (it schedules straight onto the grid), so
     * its whole departure error is measured against the grid instant.  A
     * child DOES pull its target back by δ̂, so its δ cancels inside its
     * own grid and only the truncation is left to publish.
     *
     * The published value is a DEVIATION from the sender's own grid, i.e.
     * a duration — not an instant — so it carries no clock-domain offset
     * and can be applied across anchors.  (That is the whole reason a
     * measured TX stamp cannot be published instead: a raw stamp is in
     * the sender's clock, whose offset absorbs the Root→child
     * propagation delay, so two anchors' stamps cannot be differenced.) */
    if (scheduled_tx != 0 && s_tx_delay_valid) {
        int32_t tx_err = dx_time_trunc_err(scheduled_tx);
        if (am_zone_ref()) tx_err += (int32_t)s_tx_delay_dtu;
        if (tx_err >= -32768 && tx_err <= 32767) {
            uint16_t u = (uint16_t)(int16_t)tx_err;
            pkt[DL_TS_TX_ERR_IDX]     = (uint8_t)(u & 0xFF);
            pkt[DL_TS_TX_ERR_IDX + 1] = (uint8_t)(u >> 8);
            pkt[DL_TS_FLAGS_IDX] |= DL_TS_FLAG_TX_ERR_VALID;
        } else {
            /* The value does not fit into an int16 (an int16 of DTU spans
             * only ±513 ns).  Publish nothing rather than a wrapped value:
             * the receiver then keeps the uncorrected frame, which is no
             * worse than before.  Report it once — it means the measured
             * device TX delay is far outside its expected range. */
            static uint8_t s_warned;
            if (!s_warned) {
                s_warned = 1;
                char dbg[64];
                sprintf(dbg, "TX_ERR overflow %ld dtu\r\n", (long)tx_err);
                DBG_PRINT(dbg);
            }
        }
    }
    if (scheduled_tx == 0) {
        /* Immediate frame (the reference's bootstrap): it does not go out
         * on the grid at all, so there is no grid departure error to
         * publish — and the receiver must not pair it into the TDOA. */
        pkt[DL_TS_FLAGS_IDX] |= DL_TS_FLAG_TX_OFFGRID;
    }
    /* P0-1: the role byte and the slot are two DIFFERENT bytes now.  They
     * used to share byte 18, so writing the slot destroyed the role and
     * every receiver saw a corrupted field.
     *
     * M3: the role byte no longer describes a hierarchy level — there is no
     * hierarchy any more.  It is the ZONE ROLE.
     *
     * M7/P0-1: the role byte now carries the SAME DL_ZONE_ROLE_* values as
     * the zone role at [67] (0 = a member, 1 = the zone's reference).  It
     * used to be the opposite polarity (0 = the reference), which the
     * ROLE_V2 flag in the flags byte now advertises.  The Tag reads this
     * byte to find the reference of the zone it is in (M4 buckets the
     * anchors per zone and pairs each zone's members with that zone's
     * reference). */
    pkt[DL_TS_ROLE_IDX] = am_zone_ref() ? DL_ZONE_ROLE_REF : DL_ZONE_ROLE_MEMBER;
    /* Tell every receiver which encoding this frame's role byte uses. */
    pkt[DL_TS_FLAGS_IDX] |= DL_TS_FLAG_ROLE_V2;

    /* The slot the TAG compensates this beacon with.
     *
     * Until the zone reference has closed the DS-TWR round trip with us, our
     * beacon sits ONE PROPAGATION DELAY off the axis (the one-way delay
     * cannot be separated from the clock offset).  Advertising our slot
     * then would let the Tag charge that delay to the TDOA as a real
     * difference of distance — so the slot stays 255 and the Tag skips us
     * completely (P1-3).
     *
     * We DO transmit on the grid all the same: that is exactly what lets the
     * reference hear us and close the round trip.  With the ALOHA of the old
     * design gone, this on-grid "unadmitted" beacon is the only thing that
     * can get the member onto the axis — without it the member would stay
     * silent forever and never be measured at all. */
    {
        uint8_t tx_slot = g_anchor.my_slot_idx;
        if (!am_zone_ref() && !(s_twr_corr_valid && !s_twr_corr_stale)) {
            tx_slot = 255;
        }
        pkt[DL_TS_SLOT_IDX] = tx_slot;   /* 255 = not admitted */
    }

    /* The parent EUI64 field [19-26] is DEAD in M3: the zone mesh has no
     * parent (no anchor belongs to another anchor).  P1-1 gives the bytes
     * to the TWTT block instead (the peer, the clock phase and the
     * one-way delay of the most recently measured edge) — see
     * twtt_publish_into() below.  Either way the layout of the older
     * fields does not move. */

    /* The zone's TX slot table (8 slots × 2 bytes = 16 bytes).
     * Layout: uint16_t rank per slot, 0 = empty.  The table is the one the
     * GATEWAY handed out; the reference merely echoes it so that a member
     * which joined late can check its mapping.  Nobody rebuilds it from
     * neighbours any more — that was the source of two disagreeing tables
     * for one grid. */
    {
        int si;
        for (si = 0; si < ANCHOR_MAX_SLOTS; si++) {
            uint16_t r = g_anchor.slot_owners[si];
            pkt[DL_TS_SLOT_TABLE_IDX + si * 2]     = (uint8_t)(r & 0xFF);
            pkt[DL_TS_SLOT_TABLE_IDX + si * 2 + 1] = (uint8_t)(r >> 8);
        }
    }

    /* Append anchor coordinates for Tag to use in TDOA solve */
    uint16_t x = (uint16_t)g_anchor.my_pos.x_cm;
    uint16_t y = (uint16_t)g_anchor.my_pos.y_cm;
    uint16_t z = (uint16_t)g_anchor.my_pos.z_cm;
    pkt[DL_TS_COORD_IDX + 0] = (uint8_t)(x & 0xFF);
    pkt[DL_TS_COORD_IDX + 1] = (uint8_t)(x >> 8);
    pkt[DL_TS_COORD_IDX + 2] = (uint8_t)(y & 0xFF);
    pkt[DL_TS_COORD_IDX + 3] = (uint8_t)(y >> 8);
    pkt[DL_TS_COORD_IDX + 4] = (uint8_t)(z & 0xFF);
    pkt[DL_TS_COORD_IDX + 5] = (uint8_t)(z >> 8);
    /* Say whether these coordinates are the CONFIGURED ones.  The Tag's
     * solve is a difference of distances, so an anchor without a coordinate
     * contributes the distance to the ORIGIN and drags the whole solution
     * towards (0,0) — the Tag must be able to tell that case apart. */
    if (s_coord_valid) pkt[DL_TS_FLAGS_IDX] |= DL_TS_FLAG_COORD_VALID;
    /* Legacy filler at [50-51].  It does NOT absorb anything: the FCS slot
     * is the LAST two bytes of the frame, which are now the
     * 0xCC 0xDD tail pad at [84-85]. */
    pkt[DL_TS_COORD_IDX + 6] = 0xCC;
    pkt[DL_TS_COORD_IDX + 7] = 0xDD;

    /* P0-4: TDMA cycle counter.  The Tag only pairs beacons that carry the
     * same cycle id — one round of skew is 50 ms, far beyond the TDOA
     * acceptance window. */
    pkt[DL_TS_CYCLE_IDX]     = (uint8_t)(cycle_id & 0xFF);
    pkt[DL_TS_CYCLE_IDX + 1] = (uint8_t)(cycle_id >> 8);

    /* ── DS-TWR: the clock reference this beacon was built on ─────────────
     * rx_ref_ts40 = the instant WE received the reference frame (our clock),
     * rx_ref_cycle = the cycle id that frame carried.
     * The Root closes the round trip with
     *     (r2 - T1) = prop_R->X + f * (T2 - r1) + prop_X->R
     * (r1 = rx_ref_ts40, T2 = our TX instant above, T1 = the Root's TX
     * instant of the frame with cycle id rx_ref_cycle, r2 = the Root's RX
     * instant) and solves the Root→Child propagation delay.  Without it the
     * child's beacon sits one propagation delay away from the Root's grid,
     * which shows up as a systematic per-anchor bias in the Tag's TDOA. */
    pack_40bit_ts(&pkt[DL_TS_RX_REF_TS_IDX], s_ref_rx_ts);
    pkt[DL_TS_RX_REF_CYCLE_IDX]     = (uint8_t)(s_ref_cycle & 0xFF);
    pkt[DL_TS_RX_REF_CYCLE_IDX + 1] = (uint8_t)(s_ref_cycle >> 8);

    /* ── Zone mesh fields (M2) ────────────────────────────────────────────
     * zone_id is the byte the Tag buckets by: anchors of different zones
     * are never differenced against each other, because their time axes
     * (and their slot grids) are different by construction.
     *
     * link_quality is the quality of MY OWN clock-reference edge.  It lets
     * the neighbours judge how much to trust my reference, and it is what
     * the M3 reference-anchor election compares.
     *
     * zone_ref_ts is my reference anchor's last TX instant, already mapped
     * onto the zone's time base.  Until the anchor has a reference edge
     * (M3 wires it up) the field stays 0 and the ZONE_REF_VALID flag
     * stays CLEAR, so a receiver knows the field is meaningless instead of
     * taking it for an instant. */
    pkt[DL_TS_ZONE_IDX]         = g_anchor.zone_id;
    pkt[DL_TS_LINK_QUALITY_IDX] = g_anchor.zone_link_quality;
    pkt[DL_TS_ZONE_ROLE_IDX]    = am_zone_ref() ? DL_ZONE_ROLE_REF
                                                : DL_ZONE_ROLE_MEMBER;
    /* The zone reference's last TX instant — the anchor's own stamp of the
     * axis it lives on.  A member publishes the reference's stamp as it
     * heard it, the reference publishes its own previous stamp: in both
     * cases the value is in the REFERENCE's clock, i.e. on the zone's
     * common axis, so two beacons of the same zone carry comparable stamps
     * and two beacons of different zones do not.
     *
     * The flag says whether the stamp means anything: it is CLEAR until the
     * reference has been heard (or until the reference itself has sent its
     * first beacon), so a receiver never mistakes a zero for an instant. */
    if (g_anchor.zone_ref_ts_valid) {
        pack_40bit_ts(&pkt[DL_TS_ZONE_REF_TS_IDX], g_anchor.zone_ref_ts);
        pkt[DL_TS_FLAGS_IDX] |= DL_TS_FLAG_ZONE_REF_VALID;
    } else {
        pkt[DL_TS_FLAGS_IDX] &= (uint8_t)~DL_TS_FLAG_ZONE_REF_VALID;
    }

    /* The tail pad — the LAST two bytes of a frame are the FCS slot: the
     * DW3210 computes the IEEE 802.15.4 CRC-16 and writes it over them,
     * so the two bytes we write there never reach the air (see
     * downlink_protocol.h, "THE FCS SLOT").  That is why rx_ref_cycle
     * stays at [61-62] and the pad sits at the very end of the frame: the
     * frame is DL_TIMESYNC_LEN bytes long, and every live field (the
     * reception counters and the TWTT status included) is in front of the
     * absorber.  With the old 63-byte frame the cycle id itself was in
     * the FCS slot and the Root's DS-TWR could never close.
     *
     * R4: when the frame grew (the counters at [73-80] and the TWTT
     * status at [81]), the pad MOVED with it — the rule is
     * DL_TS_TAIL_PAD_IDX + 2 == DL_TIMESYNC_LEN, not a fixed index. */
    pkt[DL_TS_TAIL_PAD_IDX]     = 0xCC;
    pkt[DL_TS_TAIL_PAD_IDX + 1] = 0xDD;

    /* P1-1: presence bitmap over the participant roster.  Bit N is set
     * when the SENDER has heard roster member N.
     *
     * P1-6: "heard" has to mean heard RECENTLY.  The bitmap used to be
     * built from the neighbour list, which only ever grows — an anchor
     * that fell off the grid stayed in the bitmap for ever, the gateway
     * never saw the mask change and the host went on believing the
     * network was complete.  Now a member counts as present only while it
     * has been heard within DL_PRESENCE_TIMEOUT_MS (500 ms = ten rounds).
     *
     * P0-1 (stability plan): EVERY member fills this bitmap, not only the
     * zone reference.  The bitmap used to come from the axis anchor alone,
     * so when the axis anchor went quiet the presence view froze at its
     * last value — the host went on believing the network was complete
     * while a third of the zone was missing.  The gateway now takes the
     * UNION over all the reporters, which is the right semantic for a zone
     * without a master station: an anchor is present as long as ANY member
     * of the zone can hear it.
     *
     * Every anchor receives the SAME ordered roster (NETWORK_START), so
     * bit N means the same anchor in every bitmap. */
    {
        uint16_t mask = 0;
        uint32_t now_ms = HAL_GetTick();
        int i;
        for (i = 0; i < s_roster_n; i++) {
            uint16_t r = s_roster[i];
            bool heard = (r == g_anchor.rank);
            if (!heard) {
                int j;
                for (j = 0; j < ANCHOR_MAX_NEIGHBORS; j++) {
                    if (g_anchor.neighbors[j].initialized
                        && g_anchor.neighbors[j].neighbor_rank == r
                        && (int32_t)(now_ms - g_anchor.last_heard_ms[j])
                           <= (int32_t)DL_PRESENCE_TIMEOUT_MS) {
                        heard = true;
                        break;
                    }
                }
            }
            if (heard) mask |= (uint16_t)(1u << i);
        }
        pkt[DL_TS_PRESENT_IDX]     = (uint8_t)(mask & 0xFF);
        pkt[DL_TS_PRESENT_IDX + 1] = (uint8_t)(mask >> 8);

        /* R4-4: the RECEPTION COUNTERS, indexed by roster index exactly
         * like the bitmap above.
         *
         * The bitmap says "heard at least once within the last 500 ms" —
         * a bit, not a count.  A rate read off it is systematically wrong:
         * a link heard once every 2 s reads "present" for the whole dwell
         * and therefore looks like a 100 % link, while a link heard every
         * 100 ms looks exactly the same.  The gateway needs a rate to
         * tell a healthy link from a marginal one, and the only honest
         * source is a count of receptions.
         *
         * The counter is the cumulative number of beacons received from
         * that member, published MODULO 256.  The gateway keeps the
         * previous value and takes the difference (modulo 256) over its
         * own sampling period, so the resolution is 1 reception per
         * window — at the 20 Hz beacon rate and a 1 s poll that is 20
         * counts out of 256, comfortably unambiguous.
         *
         * Members outside the roster (or beyond the 8 counter slots) get
         * 0, which is the same "nothing to report" as an unknown member. */
        for (i = 0; i < (int)DL_TS_RXCNT_LEN; i++) {
            pkt[DL_TS_RXCNT_IDX + i] = 0;
        }
        for (i = 0; i < s_roster_n && i < (int)DL_TS_RXCNT_LEN; i++) {
            uint16_t r = s_roster[i];
            int j;
            for (j = 0; j < ANCHOR_MAX_NEIGHBORS; j++) {
                if (g_anchor.neighbors[j].initialized
                    && g_anchor.neighbors[j].neighbor_rank == r) {
                    pkt[DL_TS_RXCNT_IDX + i] =
                        (uint8_t)(g_anchor.neighbors[j].rx_beacons & 0xFFu);
                    break;
                }
            }
        }
    }

    /* P1-1: publish the most recent TWTT edge (the peer, the clock phase
     * and the one-way delay of that edge).  The bytes [19-26] were the
     * dead parent-EUI64 field, so this costs no air time and does not
     * move any other field. */
    twtt_publish_into(pkt);

    /* Quiet radio before TX: mask IRQ + force IDLE to avoid EXTI canceling DTX */
    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    dwt_writetxdata(DL_TIMESYNC_LEN, pkt, 0);
    dwt_writetxfctrl(DL_TIMESYNC_LEN, 0, 0);

    /* SPI jitter test: dwt_starttx() command time, measured with SYS_TIME hi32.
     * Separated for IMMEDIATE vs DELAYED modes (different jitter characteristics).
     * Also separately track fallback events and freeze events. */
    static uint32_t jitter_imm_max, jitter_imm_sum, jitter_imm_cnt;
    static uint32_t jitter_dly_max, jitter_dly_sum, jitter_dly_cnt;
    static uint32_t jitter_fallback_cnt;
    static uint32_t freeze_cnt;

    uint32_t ts_before, ts_after, delta, jitter_dtu;
    uint8_t  tx_freeze = 0, tx_dly_fail = 0;

    if (scheduled_tx == 0) {
        /* Frame 1 (the zone reference's bootstrap): immediate TX */
        ts_before = dwt_readsystimestamphi32();
        dwt_starttx(DWT_START_TX_IMMEDIATE);
        ts_after = dwt_readsystimestamphi32();
        delta = (ts_after >= ts_before) ? (ts_after - ts_before) : 0;
        jitter_dtu = delta * 256;
        if (delta == 0) { freeze_cnt++; tx_freeze = 1; }
        jitter_imm_sum += jitter_dtu;
        jitter_imm_cnt++;
        if (jitter_dtu > jitter_imm_max) jitter_imm_max = jitter_dtu;
    } else {
        /* Delayed TX at the exact grid instant.
         *
         * P0-2: dwt_setdelayedtrxtime() takes the 32-bit DX_TIME register,
         * which holds device time bits [39:8].  scheduled_tx is a 64-bit
         * extended timestamp, so shifting it down by 8 and truncating to
         * 32 bits silently threw away the upper 8 bits — after one 40-bit
         * wrap (17.2 s) the programmed instant was off by 2^32 DTU = 67 ms,
         * which is larger than the whole TDMA slot.  Mask to 40 bits first
         * (the device time counter is 40 bit), then shift. */
        dwt_setdelayedtrxtime((uint32_t)((scheduled_tx & 0xFFFFFFFFFFULL) >> 8));
        ts_before = dwt_readsystimestamphi32();
        int ret = dwt_starttx(DWT_START_TX_DELAYED);
        ts_after = dwt_readsystimestamphi32();
        delta = (ts_after >= ts_before) ? (ts_after - ts_before) : 0;
        jitter_dtu = delta * 256;
        if (delta == 0) { freeze_cnt++; tx_freeze = 1; }
        jitter_dly_sum += jitter_dtu;
        jitter_dly_cnt++;
        if (jitter_dtu > jitter_dly_max) jitter_dly_max = jitter_dtu;
        if (ret != DWT_SUCCESS) {
            /* Fallback to immediate — the cycle is lost, but the NEXT cycle
             * still uses the grid (the grid itself is not affected).
             *
             * The frame now goes out OFF-GRID, so everything it says about
             * its own TX instant is wrong: the advertised stamp, the
             * departure error and the "precise" claim.  The frame has NOT
             * been transmitted yet, so it can still be rewritten in the TX
             * buffer — do that, otherwise the receiver would apply a
             * departure error that belongs to a frame that never happened
             * and would poison its average. */
            jitter_fallback_cnt++;
            tx_dly_fail = 1;
            pkt[DL_TS_FLAGS_IDX] &= (uint8_t)~(DL_TS_FLAG_TX_ERR_VALID
                                              | DL_TS_FLAG_TX_TS_PRECISE);
            pkt[DL_TS_FLAGS_IDX] |= DL_TS_FLAG_TX_OFFGRID;
            pack_40bit_ts(&pkt[DL_TS_TX_TS_IDX], now_sys_ext());
            dwt_writetxdata(DL_TIMESYNC_LEN, pkt, 0);
            dwt_starttx(DWT_START_TX_IMMEDIATE);
        }
    }

    /* Book the TX-side events on the link towards the Root (P1-6: these
     * counters used to be dead fields). */
    clock_sync_note_tx_event(ref_sync_mut(), tx_freeze, tx_dly_fail);
    /* Remember the grid instant we used (one TX per cycle, P0-3) */
    if (scheduled_tx != 0) s_last_tx_target = scheduled_tx;
    g_anchor.prev_scheduled_tx = scheduled_tx;

    /* Wait for TX complete (fixed ~143 μs frame duration — not jitter) */
    uint32_t tx_dl = HAL_GetTick() + DL_TIMESYNC_PERIOD_MS + 20u;
    while ((dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK) == 0) {
        if (HAL_GetTick() > tx_dl) break;
    }

    /* [P1] Read TX timestamp BEFORE clearing TXFRS */
    uint64_t ts_raw = get_tx_timestamp_u64();

    /* Clear both TXFRS and HPDWARN */
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
    port_EnableEXT_IRQ();

    /* Extended-timestamp update with 40-bit wrap detection.
     *
     * The TX stamp and SYS_TIME are the SAME counter, so the TX stamp is
     * put on the epoch of the SYS clock — that keeps the two timelines in
     * step by construction.  (The old code kept a separate wrap counter
     * and added 2^40 to the raw value: that only ever reached epoch 1, so
     * from the second wrap on the TX clock was one epoch behind the SYS
     * clock and every difference ts_raw - scheduled_tx was 2^40.)
     *
     * The TX instant lies in the PAST, so it normally comes out below
     * `now`; the only case in which it comes out above is the wrap that
     * happened between the transmission and the SYS_TIME read — then it is
     * pulled back by one wrap. */
    {
        uint64_t now = now_sys_ext();
        uint64_t ext = (now & ~0xFFFFFFFFFFULL) | (ts_raw & 0xFFFFFFFFFFULL);
        if (ext > now + 512ULL && ext >= (1ULL << 40)) ext -= (1ULL << 40);
        ts_raw = ext;
    }
    g_anchor.prev_tx_ts_ext = ts_raw;

    /* ── K_dev: measure the device TX delay ───────────────────────────────
     * ts_raw is the instant the preamble actually left the antenna,
     * scheduled_tx the instant we programmed.  Both are on the same 64-bit
     * extended timeline ✓.  The difference is the fixed pipeline delay
     * (plus the constant DX_TIME truncation offset, see the note above).
     *
     * The bound below is a safety net: the two stamps come from two
     * different wrap counters, and a difference of 2^40 (a whole epoch)
     * would poison the average of the calibration for good — the average
     * would then be ~2^40/TX_DELAY_SAMPLES and every advertised TX stamp
     * would be nonsense.  A real device TX delay is a few hundred ns
     * (< 100 000 DTU), so anything above that is an anomaly, not a delay. */
    if (scheduled_tx != 0) {
        /* The sample is taken against the PROGRAMMED instant, NOT against
         * the grid instant: the DX_TIME truncation is not part of the
         * device TX delay.  Letting it into the average would bias δ by
         * up to ±128 DTU (a different, arbitrary value for every anchor,
         * because the truncation step of a child is an arbitrary phase)
         * and every grid placement derived from δ̂ would inherit it. */
        uint64_t prog = dx_time_programmed(scheduled_tx);
        if (ts_raw > prog && (ts_raw - prog) < TX_DELAY_MAX_DTU) {
            tx_delay_note(ts_raw - prog);
        }
    }

    /* Reference side: remember the ACTUAL TX instant of this cycle — the
     * DS-TWR round trip uses it as T1 (the nominal grid instant would leak
     * the grid placement error into the solved propagation delay).
     *
     * The reference also publishes its own last TX instant as the zone's
     * axis stamp (zone_ref_ts) — its members copy that stamp into their
     * beacons, so the whole zone carries one comparable time stamp. */
    if (am_zone_ref()) {
        s_zone_ref_tx_ts[s_zone_ref_tx_idx]    = ts_raw;
        s_zone_ref_tx_cycle[s_zone_ref_tx_idx] = cycle_id;
        s_zone_ref_tx_idx = (uint8_t)((s_zone_ref_tx_idx + 1u) % ZONE_REF_TX_HIST);
        g_anchor.zone_ref_ts = ts_raw & 0xFFFFFFFFFFULL;
        g_anchor.zone_ref_ts_valid = 1;
    }

    /* Grid accuracy check: the two parts of the departure error.
     *   delay = actual departure − PROGRAMMED instant  (must be stable:
     *          δ̂ is what the grid placement is built on)
     *   trunc = the DX_TIME truncation of THIS frame (published per frame
     *          in tx_err, so it does not have to be small — but it does
     *          have to be exactly predictable, and it is)
     * A CONSTANT offset is common-mode — every anchor has it, so it
     * cancels in the TDOA difference.  A varying one is per-anchor and
     * does not cancel, so the spread is what matters. */
    if (scheduled_tx != 0) {
        static int64_t s_tx_min, s_tx_max;
        static uint32_t s_tx_n;
        int64_t d = (int64_t)(ts_raw - dx_time_programmed(scheduled_tx));
        int32_t tr = dx_time_trunc_err(scheduled_tx);
        /* A difference of a whole epoch (2^40) is not a grid error — it is
         * a wrap, and it would poison the min/max statistics for good. */
        if (d >= 0 && (uint64_t)d < TX_DELAY_MAX_DTU) {
            if (s_tx_n == 0) { s_tx_min = s_tx_max = d; }
            else { if (d < s_tx_min) s_tx_min = d; if (d > s_tx_max) s_tx_max = d; }
            s_tx_n++;
        }
        if ((s_tx_n % 25) == 0 && s_tx_n > 0) {
            char dbg[128];
            sprintf(dbg, "TX_GRID delay=%ld dtu (%.2f cm) spread=%ld dtu trunc=%ld dtu\r\n",
                    (long)d, (double)d * CM_PER_DTU_F,
                    (long)(s_tx_max - s_tx_min), (long)tr);
            DBG_PRINT(dbg);
        }
    }

    /* The zone reference defines the TDMA grid: its very first beacon of
     * this zone becomes the cycle origin every member schedules against. */
    if (am_zone_ref() && s_zone_grid_base == 0) {
        /* Put the raw 40-bit TX timestamp onto the same 64-bit timeline as
         * now_sys_ext().  Without this an anchor that has been running for
         * more than one SYS_TIME wrap (17.2 s) would see the grid origin
         * jump by 2^40 and the cycle counter start at a random value. */
        uint64_t base = (s_sys_time_ext & ~0xFFFFFFFFFFULL) | (ts_raw & 0xFFFFFFFFFFULL);
        if (s_sys_time_ext != 0 && base > s_sys_time_ext) base -= (1ULL << 40);
        s_zone_grid_base = base;
        { char dbg[48]; sprintf(dbg, "GRID_BASE set ts=%llu\r\n",
            (unsigned long long)ts_raw); DBG_PRINT(dbg); }
    }

    /* Print jitter stats every 200 frames (guard against div-by-zero) */
    if ((g_anchor.seq % 200) == 0 && (jitter_imm_cnt > 0 || jitter_dly_cnt > 0)) {
        char dbg[128];
        int len = 0;
        if (jitter_imm_cnt > 0) {
            len = sprintf(dbg, "TX_JITTER IMM:avg=%lu max=%lu DTU\r\n",
                (unsigned long)(jitter_imm_sum / jitter_imm_cnt),
                (unsigned long)jitter_imm_max);
        }
        if (jitter_dly_cnt > 0) {
            len += sprintf(dbg + len, "TX_JITTER DLY:avg=%lu max=%lu DTU\r\n",
                (unsigned long)(jitter_dly_sum / jitter_dly_cnt),
                (unsigned long)jitter_dly_max);
        }
        if (jitter_fallback_cnt > 0) {
            len += sprintf(dbg + len, "TX_JITTER FALLBACKS=%lu\r\n",
                (unsigned long)jitter_fallback_cnt);
        }
        if (freeze_cnt > 0) {
            len += sprintf(dbg + len, "TX_JITTER FREEZE=%lu\r\n",
                (unsigned long)freeze_cnt);
        }
        DBG_PRINT(dbg);
        /* Reset */
        jitter_imm_sum = jitter_imm_cnt = jitter_imm_max = 0;
        jitter_dly_sum = jitter_dly_cnt = jitter_dly_max = 0;
        jitter_fallback_cnt = 0;
        freeze_cnt = 0;
    }

    g_anchor.seq++;
    g_anchor.tx_count++;
}

/* The zone reference's current TDMA cycle id (the one stamped into its
 * beacon). */
static uint16_t zone_ref_current_cycle(void)
{
    if (s_zone_grid_base == 0) return 0;
    uint64_t period = (uint64_t)DL_TIMESYNC_PERIOD_UUS * UUS_TO_DWT_TIME;
    uint64_t now = now_sys_ext();
    if (now < s_zone_grid_base) return 0;
    return (uint16_t)(((now - s_zone_grid_base) / period) & 0xFFFFu);
}

/*============================================================================
 * DS-TWR correction batch — Root -> broadcast
 *
 * Carries the one-way propagation delay Root->Child that the Root measured
 * from the round trip.  The child subtracts it from its own slot instant, so
 * its beacon lands exactly on the Root's grid instead of one propagation
 * delay late.  Without this every anchor contributes a systematic, distance
 * dependent bias to the Tag's TDOA solution.
 *
 * Frame (12 + 4*N bytes):
 *   [0..1]  frame type 0x41 0x88
 *   [2]     sequence
 *   [3..4]  source EUI64 tag 0xCA 0xDE
 *   [5..6]  destination (0xFFFF broadcast)
 *   [7..8]  source rank (Root)
 *   [9]     FUNC_TWR_CORR
 *   [10]    entry count N (1..8)
 *   [11]    quality: age of the OLDEST entry, in TDMA cycles
 *   [12..]  N entries of 4 bytes:
 *            target rank (uint16 LE)
 *            propagation delay, DTU (uint16 LE, in the CHILD's clock)
 *
 * P1-3: ALL children are served in ONE frame, once per TDMA cycle.  The old
 * scheme (one unicast per cycle, round robin over the children) delayed a
 * child's correction by up to N cycles — 0.64 s with 8 anchors — so the
 * path delay was long stale before it reached the child and a "2 cycle"
 * freshness limit could not be enforced at all.
 *============================================================================*/
static void anchor_twr_corr_poll(void)
{
    if (!am_zone_ref()) return;                      /* the reference only */
    if (s_zone_grid_base == 0) return;

    uint32_t now_ms = HAL_GetTick();
    /* One batch per TDMA cycle. */
    if ((now_ms - s_twr_last_tx_ms) < (DL_TIMESYNC_PERIOD_MS - 15u)) return;

    uint8_t pkt[DL_TWR_CORR_MAX_LEN];
    memset(pkt, 0, sizeof(pkt));

    pkt[0] = 0x41; pkt[1] = 0x88;
    pkt[2] = (uint8_t)(g_anchor.seq & 0xFF);
    pkt[3] = 0xCA; pkt[4] = 0xDE;
    pkt[5] = 0xFF; pkt[6] = 0xFF;                    /* broadcast */
    pkt[7] = (uint8_t)(g_anchor.rank & 0xFF);
    pkt[8] = (uint8_t)(g_anchor.rank >> 8);
    pkt[9] = FUNC_TWR_CORR;

    uint16_t cur_cycle = zone_ref_current_cycle();
    uint8_t  n = 0;
    uint8_t  max_age = 0;
    int i;
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS && n < DL_TWR_CORR_MAX_ENTRIES; i++) {
        TwrLinkState *L = &s_twr_link[i];
        if (!L->have || !L->corr_valid) continue;
        if (!g_anchor.neighbors[i].initialized) continue;
        uint16_t rank = g_anchor.neighbors[i].neighbor_rank;
        if (rank == 0xFFFFu) continue;
        uint32_t d = L->corr_dtu;
        if (d < DL_TWR_CORR_MIN_DTU || d > DL_TWR_CORR_MAX_DTU) continue;

        uint8_t *e = &pkt[DL_TWR_CORR_ENTRY_IDX
                          + n * DL_TWR_CORR_ENTRY_LEN];
        e[0] = (uint8_t)(rank & 0xFF);
        e[1] = (uint8_t)(rank >> 8);
        e[2] = (uint8_t)(d & 0xFF);
        e[3] = (uint8_t)((d >> 8) & 0xFF);

        /* Age of this link's measurement, in TDMA cycles — the child uses
         * the same number to judge whether its own entry is still fresh. */
        uint8_t age = (uint8_t)((cur_cycle - L->ref_cycle) & 0xFFFFu);
        if (age > max_age) max_age = age;
        n++;
    }
    if (n == 0) return;

    pkt[DL_TWR_CORR_COUNT_IDX] = n;
    pkt[DL_TWR_CORR_QUAL_IDX]  = max_age;
    uint32_t len = DL_TWR_CORR_ENTRY_IDX + (uint32_t)n * DL_TWR_CORR_ENTRY_LEN;

    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    dwt_writetxdata(len, pkt, 0);
    dwt_writetxfctrl(len, 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    { uint32_t dl = HAL_GetTick() + 10u;
      while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
        if (HAL_GetTick() > dl) break;
      } }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
    port_EnableEXT_IRQ();

    g_anchor.seq++;
    g_anchor.tx_count++;
    s_twr_last_tx_ms = now_ms;
    { char dbg[64];
      sprintf(dbg, "TWR_CORR TX n=%u age=%u\r\n",
              (unsigned)n, (unsigned)max_age);
      DBG_PRINT(dbg); }
}

/*============================================================================
 * DS-TWR correction received from the Root (child side)
 *
 * The Root ships the corrections of ALL children in one broadcast frame
 * (P1-3); we pick the entry addressed to our own rank.
 *============================================================================*/
static void anchor_handle_twr_corr(const uint8_t *rx_buf, uint32_t frame_len)
{
    if (frame_len < DL_TWR_CORR_HDR_LEN) return;

    uint16_t dst = (uint16_t)rx_buf[5] | ((uint16_t)rx_buf[6] << 8);
    if (dst != 0xFFFF && dst != g_anchor.rank) return;   /* not for us */

    uint8_t n = rx_buf[DL_TWR_CORR_COUNT_IDX];
    if (n == 0 || n > DL_TWR_CORR_MAX_ENTRIES) return;
    if (frame_len < (uint32_t)(DL_TWR_CORR_ENTRY_IDX
                               + n * DL_TWR_CORR_ENTRY_LEN)) return;

    /* Pick our own entry out of the batch (P1-3). */
    uint8_t k;
    for (k = 0; k < n; k++) {
        const uint8_t *e = rx_buf + DL_TWR_CORR_ENTRY_IDX
                           + k * DL_TWR_CORR_ENTRY_LEN;
        uint16_t tgt = (uint16_t)e[0] | ((uint16_t)e[1] << 8);
        if (tgt != g_anchor.rank) continue;

        uint32_t corr = (uint32_t)e[2] | ((uint32_t)e[3] << 8);

        /* Sanity: 0.2 m .. 100 m, in DTU (1 m = 213.20 DTU) */
        if (corr < DL_TWR_CORR_MIN_DTU || corr > DL_TWR_CORR_MAX_DTU) {
            char dbg[48];
            sprintf(dbg, "TWR_CORR bad prop=%lu dtu\r\n", (unsigned long)corr);
            DBG_PRINT(dbg);
            return;
        }

        /* The delay is already expressed in OUR clock units — the Root
         * divides the solved path by f_root before sending it. */
        uint32_t prop = corr;

        if (!s_twr_corr_valid) {
            s_twr_corr_dtu = prop;
            s_twr_corr_valid = 1;
        } else {
            /* IIR smoothing, same filter the Root uses on its own
             * measurement. */
            s_twr_corr_dtu = (s_twr_corr_dtu * 3u + prop) / 4u;
        }
        /* Freshness bookkeeping (P1-3): the Root cycle this correction
         * belongs to. */
        s_twr_corr_cycle = g_tdma_ref.ref_cycle_id;
        if (s_twr_corr_stale) {
            s_twr_corr_stale = 0;
            { char dbg[48];
              sprintf(dbg, "TWR_CORR FRESH (re-joined grid)\r\n");
              DBG_PRINT(dbg); }
        }
        { char dbg[72];
          sprintf(dbg, "TWR_CORR RX prop=%lu dtu (%.1f cm) age=%u\r\n",
                  (unsigned long)prop, (double)prop * CM_PER_DTU_F,
                  (unsigned)rx_buf[DL_TWR_CORR_QUAL_IDX]);
          DBG_PRINT(dbg); }
        return;
    }
}

/*============================================================================
 * Handle NETWORK_START command from Gateway
 *============================================================================*/
static void anchor_handle_network_start(const uint8_t *rx_buf, uint32_t frame_len)
{
    /* A NETWORK_START shorter than its header is malformed.  The roster,
     * the zone id and the slot table are all read BY INDEX below, so a
     * truncated frame would read past the end of the buffer. */
    if (frame_len < (uint32_t)(DL_TS_NET_ZONE_IDX + 1u)) {
        DBG_PRINT("NETSTART too short\r\n");
        return;
    }

    uint16_t designated_root = (uint16_t)rx_buf[DL_TS_NET_ROOT_IDX]
                            | ((uint16_t)rx_buf[DL_TS_NET_ROOT_IDX + 1] << 8);
    uint8_t flags = rx_buf[DL_TS_NET_FLAGS_IDX];

    /* The zone this frame is about (M5).
     *
     * NETWORK_START is a BROADCAST, so EVERY anchor in the room receives
     * EVERY zone's frame.  Without a zone check the second zone's frame
     * would reset the first zone's anchors (the frame carries
     * NET_FLAG_FORCE_RESET) and silence them — the anchors of zone A
     * would end up in NET_IDLE because they are not in zone B's roster.
     * One zone at a time was all the host could express, so this never
     * showed; with a zone management UI it would break the other zone
     * every single time. */
    uint8_t frame_zone = (frame_len >= DL_TS_NET_ZONE_IDX + 1u)
                        ? rx_buf[DL_TS_NET_ZONE_IDX]
                        : (uint8_t)DL_ZONE_ID_NONE;

    /* ── The roster of THIS frame (needed before the zone decision) ────────
     * P1-1: participant roster.  Every anchor receives the SAME ordered list,
     * so bit N of the Root's presence bitmap always means the same anchor. */
    uint16_t roster[NET_MAX_PARTICIPANTS];
    int roster_n = 0;
    {
        uint8_t n = rx_buf[DL_TS_NET_NPART_IDX];
        int i;
        if (n > NET_MAX_PARTICIPANTS) n = NET_MAX_PARTICIPANTS;
        /* Only trust the roster entries that are actually present in the frame */
        if ((uint32_t)(DL_TS_NET_ROSTER_IDX + (int)n * 2) > frame_len) {
            n = (uint8_t)((frame_len > DL_TS_NET_ROSTER_IDX)
                          ? (frame_len - DL_TS_NET_ROSTER_IDX) / 2u : 0u);
        }
        for (i = 0; i < (int)n; i++) {
            int off = DL_TS_NET_ROSTER_IDX + i * 2;
            roster[i] = (uint16_t)(rx_buf[off] | ((uint16_t)rx_buf[off + 1] << 8));
        }
        roster_n = n;
    }
    int in_roster = 0;
    {
        int i;
        for (i = 0; i < roster_n; i++)
            if (roster[i] == g_anchor.rank) { in_roster = 1; break; }
    }
    /* The membership of THIS frame — set before the dedup shortcut below,
     * because the caller decides whether to answer the ACK from it. */
    s_roster_member = (uint8_t)in_roster;

    /* ── Does this frame concern me? (M5) ──────────────────────────────────
     * Three cases:
     *
     * 1. The frame has NO zone (an old gateway, or the single-network
     *    flow): it is a GLOBAL command and applies to everybody.  This is
     *    the legacy behaviour and it is how the operator dissolves the
     *    zones again.
     * 2. The frame names MY zone: it applies to me — including when the
     *    roster no longer contains me (the operator shrank the zone, so I
     *    have to leave it).
     * 3. The frame names ANOTHER zone: it does not apply to me.  I keep
     *    my grid, my slot and my state; I do NOT answer the ACK, because
     *    answering would tell the gateway "I am in that roster".
     *
     * An anchor that has no zone yet adopts the zone of the first frame
     * it is a MEMBER of — that is how an anchor joins a zone at all. */
    if (frame_zone != (uint8_t)DL_ZONE_ID_NONE &&
        frame_zone != g_anchor.zone_id &&
        !(g_anchor.zone_id == (uint8_t)DL_ZONE_ID_NONE && in_roster)) {
        /* Another zone's frame: ignore it COMPLETELY. */
        s_roster_member = 0;
        { char dbg[64]; sprintf(dbg, "NETSTART z=%u ignored (I am z=%u)\r\n",
            (unsigned)frame_zone, (unsigned)g_anchor.zone_id); DBG_PRINT(dbg); }
        return;
    }

    /* ── The zone's clock reference (M3) ───────────────────────────────────
     * The reference is DESIGNATED, not elected.  The gateway hands it down
     * (DL_TS_NET_ZREF_IDX) — it took it from the host's choice — so the
     * choice is a configuration and not the outcome of a boot-time race
     * between anchors that may not even hear each other.
     *
     * A frame from the older gateway (which had no such field) falls back
     * to the root rank: the same anchor, but now it is the reference of ONE
     * zone instead of the master of the whole network. */
    uint16_t zone_ref = designated_root;
    if (frame_len >= DL_TS_NET_ZREF_IDX + 2u) {
        uint16_t z = (uint16_t)(rx_buf[DL_TS_NET_ZREF_IDX]
                        | ((uint16_t)rx_buf[DL_TS_NET_ZREF_IDX + 1] << 8));
        if (z != 0) zone_ref = z;
    }

    /* The gateway broadcasts NETWORK_START in a burst (30 × ~10 ms).
     * Re-applying it on every frame would reset the neighbour table and the
     * grid state over and over, so the anchor would never settle.  Treat
     * repeats of the SAME reference within the dedup window as the same
     * command: keep the current state (the caller still re-sends the ACK).
     * A genuine re-run (same reference, later than the window, or a
     * different one) falls through and does a full reset. */
    {
        uint32_t now_ms = HAL_GetTick();
        if (s_net_state != NET_IDLE && s_zone_ref_rank == zone_ref &&
            g_anchor.zone_id == frame_zone &&
            (int32_t)(now_ms - s_last_start_ms) < NET_START_DEDUP_MS) {
            s_last_start_ms = now_ms;
            return;
        }
        s_last_start_ms = now_ms;
    }

    /* Force reset: clear neighbor table and reset state */
    if (flags & NET_FLAG_FORCE_RESET) {
        s_net_state = NET_IDLE;
        g_anchor.run_state = STATE_IDLE;
        anchor_clear_slot("NET_FORCE_RESET");
        int ni;
        for (ni = 0; ni < ANCHOR_MAX_NEIGHBORS; ni++) {
            g_anchor.neighbors[ni].initialized = false;
            g_anchor.last_heard_ms[ni] = 0;
        }
        for (ni = 0; ni < ANCHOR_MAX_SLOTS; ni++) {
            g_anchor.slot_owners[ni] = 0;
        }
        /* R2: the TWTT edges belonged to the network that just went away —
         * their counters and verdicts must not survive it. */
        twtt_init();
    }

    /* P1-1: participant roster.  Every anchor receives the SAME ordered list,
     * so bit N of the Root's presence bitmap always means the same anchor.
     * (Parsed at the top of this function — the zone decision needs it.) */
    s_roster_n = 0;
    {
        int i;
        for (i = 0; i < roster_n && i < (int)NET_MAX_PARTICIPANTS; i++)
            s_roster[i] = roster[i];
        s_roster_n = (uint8_t)roster_n;
    }

    s_zone_ref_rank = zone_ref;
    /* The reference edge I take my clock from.  It is the anchor the
     * gateway designated: an anchor does NOT pick one on its own, because a
     * unilateral switch would put it on a different time axis than the rest
     * of the zone.  Re-designating the reference is a zone-wide event that
     * the host drives through the gateway. */
    g_anchor.zone_ref_rank = zone_ref;

    /* ── Zone mesh (M2): the zone this network is, its slot table and its
     * time base.  All three come from the GATEWAY — one source of truth for
     * the whole zone.
     *
     * The slot table is indexed by ROSTER index: entry i is the TDMA slot of
     * roster[i].  It is the replacement for the Root's broadcast table AND
     * for the per-anchor table built from whatever neighbours an anchor
     * happened to hear (tdma_build_table_from_neighbors()) — two tables for
     * one grid is how anchors end up disagreeing about whose turn it is.
     *
     * The zone_time_base is the zone's common time origin in DTU.  Every
     * member places its slot instants on that axis, which is what makes the
     * tag's slot-compensated TDOA comparable between the members.
     *
     * A NETWORK_START from the old 16-byte gateway carries none of this: the
     * zone stays "none", the table stays empty and the time base stays
     * invalid, and the anchor behaves exactly as before. */
    {
        uint8_t zone = DL_ZONE_ID_NONE;
        if (frame_len >= DL_TS_NET_ZONE_IDX + 1) {
            zone = rx_buf[DL_TS_NET_ZONE_IDX];
        }
        g_anchor.zone_id = zone;
        g_anchor.zone_role = DL_ZONE_ROLE_MEMBER;
        g_anchor.zone_link_quality = 0;
        /* The axis stamp: the reference's last TX instant.  It is unknown
         * until the reference has been heard (or, for the reference itself,
         * until it has sent its first beacon). */
        g_anchor.zone_ref_ts = 0;
        g_anchor.zone_ref_ts_valid = 0;

        s_zone_slot_n = 0;
        {
            int i;
            for (i = 0; i < DL_ZONE_MAX_MEMBERS; i++) {
                s_zone_slot_table[i] = 0xFFFFu;
            }
            if (frame_len >= DL_TS_NET_SLOT_TBL_IDX + DL_TS_NET_SLOT_TBL_LEN) {
                uint8_t n_slots = rx_buf[DL_TS_NET_NSLOT_IDX];
                if (n_slots > DL_ZONE_MAX_MEMBERS) n_slots = DL_ZONE_MAX_MEMBERS;
                for (i = 0; i < (int)n_slots; i++) {
                    int off = DL_TS_NET_SLOT_TBL_IDX + i * 2;
                    s_zone_slot_table[i] =
                        (uint16_t)(rx_buf[off] | ((uint16_t)rx_buf[off + 1] << 8));
                }
                s_zone_slot_n = n_slots;
            }
        }

        g_anchor.zone_time_base = 0;
        g_anchor.zone_time_base_valid = 0;
        /* The time base is only meaningful when the gateway says it has
         * one.  The gateway has no clock in the anchors' domain, so it
         * leaves the field at zero and the flag CLEAR until a member has
         * published a reference (M3).  Reading a zero base as a real time
         * axis would put every slot instant on the wrong origin. */
        if ((flags & NET_FLAG_ZTBASE_VALID) &&
            frame_len >= DL_TS_NET_ZTBASE_IDX + 5) {
            g_anchor.zone_time_base =
                unpack_40bit_ts(&rx_buf[DL_TS_NET_ZTBASE_IDX]);
            g_anchor.zone_time_base_valid = 1;
        }
        { char dbg[80]; sprintf(dbg, "ZONE id=%u slots=%u ztb=%lu\r\n",
            (unsigned)g_anchor.zone_id, (unsigned)s_zone_slot_n,
            (unsigned long)g_anchor.zone_time_base); DBG_PRINT(dbg); }
    }

    /* Restart the TDMA grid from scratch (P0-3): the reference's beacon
     * defines the cycle origin, so a fresh zone needs a fresh origin. */
    s_zone_grid_base = 0;
    s_last_tx_target = 0;
    s_grid_period = 0;
    g_tdma_ref.have_ref = false;
    g_tdma_ref.ref_cycle_id = 0;
    g_tdma_ref.ref_tx_ts = 0;
    g_tdma_ref.ref_local_ts = 0;
    g_tdma_ref.base_origin = 0;
    g_tdma_ref.base_local_time = 0;
    /* The DS-TWR correction belongs to the old round trip: a fresh zone
     * means a fresh measurement.  Keeping it would put the anchor on the
     * grid with a propagation delay that was measured against a reference
     * that is no longer there. */
    s_twr_corr_valid = 0;
    s_twr_corr_stale = 0;
    s_twr_corr_dtu = 0;

    /* The slot table: the roster plus the gateway's slot table.  ONE table
     * for the zone — nobody rebuilds it from the neighbours any more. */
    tdma_build_table();

    if (!s_roster_member) {
        /* ── NOT one of the picked participants ────────────────────────────
         * The operator did not tick this anchor in the host dialog, so it
         * must not join the grid.  It gets NO slot, so it transmits no
         * beacon at all: the Tag would otherwise include it in the TDOA
         * with the coordinates (0,0,0) it never had, and one such anchor
         * is enough to pull the whole solution towards the origin.
         *
         * It stays visible as an online device through its DISCOVERY frame
         * (0xEC, every NET_DISCOVERY_PERIOD_MS), which is what the gateway
         * registers it by — no off-grid beacon and no ALOHA are needed.
         *
         * It also does NOT answer the NETWORK_ACK: the gateway counts the
         * answers to report "who is still missing", and an anchor that was
         * never asked for must not appear there. */
        anchor_clear_slot("NOT_IN_ROSTER");
        s_net_slot_idx = 255;
        s_net_state = NET_IDLE;      /* silent on the grid */
        g_anchor.run_state = STATE_IDLE;
        { char dbg[80]; sprintf(dbg, "NET_START→OFFGRID (not picked, roster=%u)\r\n",
            (unsigned)s_roster_n); DBG_PRINT(dbg); }
        return;
    }

    /* ── I am a member of the zone ─────────────────────────────────────────
     * The reference and the members are on the SAME grid; they differ only
     * in what they contribute:
     *   • the reference defines the cycle origin and closes the DS-TWR
     *     round trips of the members,
     *   • the members place their slot instants on the reference's axis.
     * There is no hierarchy, no parent, and no admission handshake: the
     * slot table came with this very command. */
    g_anchor.zone_role = am_zone_ref() ? DL_ZONE_ROLE_REF : DL_ZONE_ROLE_MEMBER;
    s_net_state = NET_RUNNING;
    s_net_start_ms = HAL_GetTick();
    g_anchor.run_state = STATE_SYNC;
    { char dbg[96]; sprintf(dbg, "NET_START→ZONE id=%u ref=R%u slot=%u n=%u\r\n",
        (unsigned)g_anchor.zone_id, (unsigned)s_zone_ref_rank,
        (unsigned)g_anchor.my_slot_idx, (unsigned)s_roster_n); DBG_PRINT(dbg); }
}

/*============================================================================
 * Send NETWORK_ACK to Gateway (unicast to rank 0)
 *============================================================================*/
static void anchor_send_network_ack(void)
{
    uint8_t ack[FUNC_NETWORK_ACK_LEN];
    memset(ack, 0, sizeof(ack));

    ack[0] = 0x41; ack[1] = 0x88;
    ack[2] = (uint8_t)(g_anchor.seq & 0xFF);
    ack[3] = 0xCA; ack[4] = 0xDE;
    /* dest = Gateway short address (GW_MASTER_ADDR) */
    ack[5] = (uint8_t)(GW_MASTER_ADDR & 0xFF);
    ack[6] = (uint8_t)(GW_MASTER_ADDR >> 8);
    /* src = my rank */
    ack[7] = (uint8_t)(g_anchor.rank & 0xFF);
    ack[8] = (uint8_t)(g_anchor.rank >> 8);
    ack[9] = FUNC_NETWORK_ACK;
    /* the zone's clock reference, confirmed */
    ack[DL_TS_NETACK_ROOT_IDX]   = (uint8_t)(s_zone_ref_rank & 0xFF);
    ack[DL_TS_NETACK_ROOT_IDX+1] = (uint8_t)(s_zone_ref_rank >> 8);
    /* role (M7/P0-1: DL_ZONE_ROLE_* — 0 = a member, 1 = the zone's
     * reference; the encoding used to be the opposite) and my slot */
    ack[DL_TS_NETACK_ROLE_IDX] = am_zone_ref() ? DL_ZONE_ROLE_REF : DL_ZONE_ROLE_MEMBER;
    ack[DL_TS_NETACK_SLOT_IDX]  = s_net_slot_idx;
    /* neighbor count */
    { uint8_t nn = 0; int ni;
      for (ni = 0; ni < ANCHOR_MAX_NEIGHBORS; ni++) {
          if (g_anchor.neighbors[ni].initialized) nn++;
      }
      ack[DL_TS_NETACK_NNEIGH_IDX] = nn;
    }
    /* Zone mesh (M2/M3): which zone I joined, and which anchor I use as my
     * clock reference.  The gateway collects these to build the zone's
     * health picture — it is the only place that sees every member's
     * answer.  In M3 the reference is the one the gateway designated, so
     * every member of a zone reports the SAME rank here: the gateway can
     * therefore see at a glance when a zone is split over two references. */
    ack[DL_TS_NETACK_ZONE_IDX] = g_anchor.zone_id;
    ack[DL_TS_NETACK_REF_RANK_IDX]     = (uint8_t)(g_anchor.zone_ref_rank & 0xFF);
    ack[DL_TS_NETACK_REF_RANK_IDX + 1] = (uint8_t)(g_anchor.zone_ref_rank >> 8);
    /* Tail pad — the last two bytes of a frame are the FCS slot (the
     * DW3210's CRC lands there), and the gateway reads this frame. */
    ack[DL_TS_NETACK_PAD_IDX]     = 0xCC;
    ack[DL_TS_NETACK_PAD_IDX + 1] = 0xDD;

    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    dwt_writetxdata(FUNC_NETWORK_ACK_LEN, ack, 0);
    dwt_writetxfctrl(FUNC_NETWORK_ACK_LEN, 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);

    { uint32_t dl = HAL_GetTick() + 10u;
      while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
          if (HAL_GetTick() > dl) break;
      }
      dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
      port_EnableEXT_IRQ(); }

    { char dbg[32]; sprintf(dbg, "NET_ACK TX\r\n"); DBG_PRINT(dbg); }
}

/*============================================================================
 * Anchor Discovery TX — broadcast while not yet in a network
 *
 * Without this frame an anchor that has not been networked is completely
 * silent: the gateway never hears from it, the host never lists it, and the
 * operator has nothing to pick as Root  →  hard deadlock on manual network
 * formation.  Every anchor announces itself here with FUNC_ANCHOR_DISCOVERY
 * (0xEC) at NET_DISCOVERY_PERIOD_MS intervals while s_net_state == NET_IDLE.
 *
 * The frame is unicast-free (broadcast dst 0xFFFF) and carries the anchor
 * rank as SRC so the gateway can register it directly.
 *============================================================================*/
static void anchor_tx_discovery(void)
{
    uint8_t dsc[FUNC_ANCHOR_DISCOVERY_LEN];
    static uint8_t disc_seq = 0;

    memset(dsc, 0, sizeof(dsc));

    dsc[0] = 0x41; dsc[1] = 0x88;
    dsc[2] = disc_seq++;
    dsc[3] = 0xCA; dsc[4] = 0xDE;
    dsc[5] = 0xFF; dsc[6] = 0xFF;          /* broadcast */
    dsc[7] = (uint8_t)(g_anchor.rank & 0xFF);
    dsc[8] = (uint8_t)((g_anchor.rank >> 8) & 0xFF);
    dsc[9] = FUNC_ANCHOR_DISCOVERY;

    dsc[DL_TS_DISC_RANK_IDX]     = (uint8_t)(g_anchor.rank & 0xFF);
    dsc[DL_TS_DISC_RANK_IDX + 1] = (uint8_t)((g_anchor.rank >> 8) & 0xFF);
    dsc[DL_TS_DISC_FW_IDX]       = (uint8_t)(FW_VERSION_U16 & 0xFF);
    dsc[DL_TS_DISC_FW_IDX + 1]   = (uint8_t)((FW_VERSION_U16 >> 8) & 0xFF);
    dsc[DL_TS_DISC_STATE_IDX]    = (uint8_t)s_net_state;
    /* P1-4: UID fingerprint — lets the gateway detect two different anchors
     * that ended up with the same 16-bit rank. */
    pack_eui64_u64(&dsc[DL_TS_DISC_UID_IDX], uid_fingerprint64());

    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    dwt_writetxdata(FUNC_ANCHOR_DISCOVERY_LEN, dsc, 0);
    dwt_writetxfctrl(FUNC_ANCHOR_DISCOVERY_LEN, 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);

    { uint32_t dl = HAL_GetTick() + 10u;
      while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
          if (HAL_GetTick() > dl) break;
      }
      dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
      port_EnableEXT_IRQ(); }
}

/*============================================================================
 * TimeSync RX — listen for neighbor anchors' TimeSync frames
 *============================================================================*/
static void anchor_rx_timesync(uint8_t *rx_buf, uint32_t frame_len)
{
    /* [FIX4] Capture rx_local BEFORE parsing the buffer — minimizes ISR delay.
     * get_rx_timestamp_u64() reads the DW3000 hardware register directly,
     * not the buffer, so this is safe to do as soon as the frame is received.
     *
     * rx_ts_ext() puts the 40-bit hardware stamp onto the extended 64-bit
     * local timeline: the raw stamp wraps every 17.21 s and must not be
     * compared with the extended instants (the grid base, the Root's TX
     * stamps) — after the first wrap every such comparison is wrong. */
    uint64_t rx_local = rx_ts_ext();

    /* Lower bound, so a beacon from an old (63-byte) firmware is still
     * accepted — its rx_ref_cycle is simply garbage and the DS-TWR drops
     * that link. */
    if (frame_len < DL_TIMESYNC_MIN_LEN) return;

    uint16_t src_rank = (uint16_t)rx_buf[7] | ((uint16_t)rx_buf[8] << 8);
    uint8_t func = rx_buf[9];

    if (src_rank == 0 || src_rank == g_anchor.rank) return;  /* skip self and duplicates */
    /* Note: ANCHOR_MAX_NEIGHBORS limits how many neighbors we track simultaneously
     * (LRU eviction if > 8), but does NOT restrict which rank values are accepted.
     * Rank 633/643 > 254 is perfectly valid and must be processed. */

    /* The remote's TX stamp is the RAW 40-bit value of the remote's clock —
     * that is what the clock model is anchored on (see clock_sync.h). */
    uint64_t tx_remote  = unpack_40bit_ts(&rx_buf[DL_TS_TX_TS_IDX]);

    /* P0-2: only a frame whose TX timestamp is EXACT may be used for the
     * clock model or as the grid origin.  An immediate frame carries an
     * estimate that is off by the SPI-write + starttx latency (≈ 30 µs),
     * which is 1000× the propagation delay we are trying to measure. */
    uint8_t  ts_flags   = rx_buf[DL_TS_FLAGS_IDX];
    bool     ts_precise = (ts_flags & DL_TS_FLAG_TX_TS_PRECISE) ? true : false;

    /* The sender's departure error for THIS frame: how much earlier than
     * the grid instant it aimed at its beacon really left the antenna
     * (the DX_TIME truncation) plus its device TX delay.  It is a
     * DEVIATION, not an instant, so it can be applied across anchors.
     * Only the new 67-byte frame carries it, and only when the sender
     * says the value is usable. */
    int32_t ts_tx_err = 0;
    bool    ts_tx_err_valid = false;
    if (frame_len >= DL_TIMESYNC_V2_LEN
        && (ts_flags & DL_TS_FLAG_TX_ERR_VALID)) {
        ts_tx_err = (int32_t)(int16_t)((uint16_t)rx_buf[DL_TS_TX_ERR_IDX]
                        | ((uint16_t)rx_buf[DL_TS_TX_ERR_IDX + 1] << 8));
        ts_tx_err_valid = true;
    }
    /* The frame did not go out on the grid (an immediate bootstrap frame, or the
     * delayed TX failed and fell back to immediate).  Such a frame never
     * carries the PRECISE flag — its advertised TX stamp is an estimate —
     * so the clock model and the DS-TWR already skip it (see the
     * "!ts_precise" bail-out below).  The flag exists for the TAG, which
     * would otherwise pair an off-grid frame into its TDOA average. */

    /* Update / allocate Kalman slot */
    int prev_slot = find_neighbor_slot_by_rank(src_rank);
    int slot = (prev_slot >= 0) ? prev_slot : find_or_alloc_neighbor_slot(src_rank);

    /* R4-4: count the RECEPTION.
     *
     * This is not the clock model's update_count: a frame the model later
     * rejects (a bad timestamp pair, a frozen factor) is still a frame we
     * HEARD, and the link rate is about receptions.  The counter is what
     * the beacon publishes (DL_TS_RXCNT_IDX) so that the gateway can
     * compute a rate from counts instead of from the presence bitmap —
     * the bitmap is a bit with a 500 ms dwell, not a count, and a rate
     * read off it is systematically too high. */
    if (slot >= 0 && slot < ANCHOR_MAX_NEIGHBORS) {
        g_anchor.neighbors[slot].rx_beacons++;
    }
    /* M3: the slot table is NOT rebuilt on every RX.  It comes from the
     * gateway and it does not change while the zone runs — rebuilding it
     * from the neighbours is exactly what made two anchors disagree about
     * the grid. */

    /* ── Zone mesh (M2): which zone is the sender in? ──────────────────────
     * A neighbour in another zone lives on a DIFFERENT time axis and a
     * different slot grid, so it can never be this anchor's clock reference
     * and its beacon must never be differenced against ours.
     *
     * A beacon from the 67-byte firmware has no zone byte at all: it is
     * treated as "no zone", which is the conservative answer (it matches
     * nobody, so it is not usable as a reference). */
    {
        uint8_t peer_zone = DL_ZONE_ID_NONE;
        if (frame_len >= DL_TS_ZONE_IDX + 1) {
            peer_zone = rx_buf[DL_TS_ZONE_IDX];
        }
        if (slot >= 0 && slot < ANCHOR_MAX_NEIGHBORS) {
            s_neighbor_zone[slot] = peer_zone;
        }
    }

    /* ── The zone reference (M3) ───────────────────────────────────────────
     * There is no election and no admission handshake any more.  The zone's
     * clock reference is the anchor the GATEWAY designated (s_zone_ref_rank);
     * the only thing the radio has to tell us is whether we can still HEAR
     * it, and how well.
     *
     * The reference's TX instant is the zone's axis stamp: every member
     * publishes it in its own beacon, so the Tag can check that the anchors
     * it buckets together really do share ONE axis.  Two anchors of
     * different zones carry different stamps — which is exactly the
     * cross-zone mixing the zone split exists to prevent. */
    uint8_t sender_role = rx_buf[DL_TS_ROLE_IDX];
    bool sender_is_ref = (src_rank == s_zone_ref_rank);

    /* The sender's own role byte has to agree with the designation.
     *
     * M7/P0-1: the role byte's ENCODING depends on the sender's firmware:
     * with ROLE_V2 it is the DL_ZONE_ROLE_* encoding (1 = the zone's
     * reference), without it the old polarity (0 = the zone's reference).
     * The anchor reads BOTH, so a half-flashed network still works here —
     * only the Tag refuses an old-format beacon (it would otherwise build
     * its TDOA baseline on the wrong anchor). */
    bool sender_says_ref = (ts_flags & DL_TS_FLAG_ROLE_V2)
                           ? (sender_role == DL_ZONE_ROLE_REF)
                           : (sender_role == 0u);

    /* A sender that is designated as the reference but claims the member
     * role is running a different configuration — its beacon must not be
     * taken for the zone's axis.  Reported once, it is a configuration
     * error, not a link error. */
    if (sender_is_ref && !sender_says_ref) {
        static uint8_t s_role_warned;
        if (!s_role_warned) {
            s_role_warned = 1;
            DBG_PRINT("REF role mismatch (sender is not a reference)\r\n");
        }
        sender_is_ref = false;
    }

    if (sender_is_ref && s_net_state == NET_RUNNING) {
        g_anchor.zone_ref_ts = tx_remote & 0xFFFFFFFFFFULL;
        g_anchor.zone_ref_ts_valid = 1;
    }

    /* The zone's TX slot table, as published by the reference.
     *
     * It is NOT adopted: the GATEWAY's table is the authoritative one, and
     * adopting a broadcast copy would roll the assignment backwards (the
     * copy is one broadcast old).  It is only CHECKED — a mismatch means
     * the gateway and the anchors disagree about the grid, which is worth
     * knowing about, and it is reported once. */
    if (frame_len >= DL_TS_SLOT_TABLE_IDX + ANCHOR_MAX_SLOTS * 2u
        && sender_is_ref) {
        bool mismatch = false;
        int si;
        for (si = 0; si < ANCHOR_MAX_SLOTS; si++) {
            uint16_t pub = (uint16_t)(rx_buf[DL_TS_SLOT_TABLE_IDX + si * 2]
                        | ((uint16_t)rx_buf[DL_TS_SLOT_TABLE_IDX + si * 2 + 1] << 8));
            if (pub != g_anchor.slot_owners[si]) { mismatch = true; break; }
        }
        if (mismatch) {
            static uint8_t s_tbl_warned;
            if (!s_tbl_warned) {
                s_tbl_warned = 1;
                DBG_PRINT("SLOT_TABLE differs from the gateway's\r\n");
            }
        }
        g_anchor.last_schedule_rx_ms = HAL_GetTick();
    }

    /* TDMA reference update: if this is the zone reference (role=0) beacon,
     * capture its TX timestamp so child anchors can schedule delayed TX.
     *
     * P0-3: the Root's timestamp lives in the ROOT's clock domain, ours lives
     * in ours — the two are NOT the same (each DW3000's SYS_TIME starts at 0
     * on power-up).  The Root's cycle origin is therefore mapped into our
     * clock with the sync model we maintain towards the Root before it is
     * used as a scheduling base. */
    if (sender_is_ref && ts_precise) {
        uint64_t now_local = now_sys_ext();

        /* Extend the Root's 40-bit timestamp to 64 bit (it wraps every
         * ~17.2 s).
         *
         * P1-5: the extension used to be derived from the PREVIOUS Root
         * frame (self-referential), so an outage longer than one wrap left
         * the high part wrong by a multiple of 2^40 and it could never
         * recover.  The wrap count is now taken from OUR clock: the two
         * crystals run at the same rate (the clock-sync factor is within
         * a few ppm), so the number of wraps the Root's counter went
         * through during an outage is known from the elapsed local time.
         * The absolute offset between the two clocks is unknown — and
         * irrelevant: only the RELATIVE progression is used. */
        uint64_t raw = tx_remote & 0xFFFFFFFFFFULL;
        uint64_t root_ext;
        if (!g_tdma_ref.have_ref) {
            /* First Root frame: the Root's counter starts at 0 when it is
             * powered on, so its epoch is simply the raw value. */
            root_ext = raw;
        } else {
            /* Estimate the Root's counter from OUR clock: both crystals
             * run at the same rate (within a few ppm), so the Root's
             * counter advanced by ~elapsed since the previous frame.  The
             * unknown constant offset between the two clocks cancels out,
             * only the progression is used. */
            uint64_t elapsed = now_local - g_tdma_ref.ref_local_ts;
            uint64_t expect = g_tdma_ref.ref_tx_ts + elapsed;
            root_ext = (expect & ~0xFFFFFFFFFFULL) | raw;
            /* Pick the wrap that puts the value closest to the estimate. */
            if (root_ext + (1ULL << 39) < expect) {
                root_ext += (1ULL << 40);
            } else if (root_ext > expect + (1ULL << 39)) {
                root_ext -= (1ULL << 40);
            }
        }
        g_tdma_ref.ref_tx_ts = root_ext;
        g_tdma_ref.ref_local_ts = now_local;
        g_tdma_ref.ref_rx_ms = HAL_GetTick();
        g_tdma_ref.ref_slot = 0;
        g_tdma_ref.have_ref = true;

        /* Cycle counter carried by the Root (P0-4) */
        if (frame_len >= DL_TS_CYCLE_IDX + 2) {
            g_tdma_ref.ref_cycle_id = (uint16_t)(rx_buf[DL_TS_CYCLE_IDX]
                                    | ((uint16_t)rx_buf[DL_TS_CYCLE_IDX + 1] << 8));
        }

        /* Freshness of our DS-TWR correction (P1-3).  The Root ships a
         * batch every cycle; if our own entry has not been refreshed for
         * more than DL_TWR_CORR_MAX_AGE_CYCLES cycles, the path delay we
         * hold is stale (we may have been moved) — so we drop it and leave
         * the grid until a fresh correction arrives.  Beaconing with a
         * stale correction would put us one propagation delay off the grid
         * and poison the Tag's TDOA. */
        if (s_twr_corr_valid && !s_twr_corr_stale) {
            uint16_t age = (uint16_t)((g_tdma_ref.ref_cycle_id
                                       - s_twr_corr_cycle) & 0xFFFFu);
            if (age > DL_TWR_CORR_MAX_AGE_CYCLES) {
                char dbg[64];
                sprintf(dbg, "TWR_CORR STALE age=%u cyc=%u\r\n",
                        (unsigned)age, (unsigned)s_twr_corr_cycle);
                DBG_PRINT(dbg);
                s_twr_corr_valid = 0;
                s_twr_corr_dtu   = 0;
                s_twr_corr_stale = 1;
                anchor_clear_slot("TWR_CORR_STALE");
            }
        }

        /* Grid reference: the Root's beacon instant, expressed in our clock,
         * plus the local time at which we received it.
         *
         * The origin is the instant WE received the Root's beacon, minus the
         * Root→Child propagation delay (which the DS-TWR round trip measures
         * and the Root unicasts back to us).  It is deliberately NOT computed
         * as factor * root_ts + offset: that form multiplies the factor
         * error by the absolute timestamp (1 ppm at 1e12 DTU = 15 µs = 4.7 m)
         * and it also carries the propagation delay inside the offset.
         *
         * Using our own RX instant keeps the factor error acting only on the
         * elapsed time since this reference (< one TDMA cycle), i.e. the grid
         * placement error is bounded by 40 ms × Δf ≈ 40 ns at 1 ppm. */
        g_tdma_ref.base_origin = rx_local;
        if (s_twr_corr_valid) {
            /* Guard the subtraction: right after a power-up the local stamp
             * can be smaller than the correction (which is bounded by the
             * 100 m maximum path), and an unsigned underflow would turn the
             * grid origin into an astronomically large instant — the anchor
             * would then wait for a TX target that is centuries away. */
            uint64_t corr = (uint64_t)s_twr_corr_dtu;
            if (corr < g_tdma_ref.base_origin) g_tdma_ref.base_origin -= corr;
        }
        /* Take the ROOT's own departure error off.
         *
         * rx_local − corr is the instant the Root's beacon left the
         * ANTENNA.  The grid we want to sit on, though, is the instant
         * the Root PROGRAMMED: its antenna departure is late by the
         * device delay δ_root and early by the DX_TIME truncation of that
         * frame.  The Root publishes both in tx_err, so we can take them
         * off and land exactly on the Root's grid.
         *
         * Without this the child inherits the Root's truncation, which
         * advances 32 DTU every cycle (a sawtooth with an 8-cycle period,
         * i.e. ±128 DTU = ±60 cm) into every TDOA the child takes part
         * in — the very error the new tx_err field exists to remove. */
        if (ts_tx_err_valid) {
            int64_t bo = (int64_t)g_tdma_ref.base_origin - (int64_t)ts_tx_err;
            if (bo > 0) g_tdma_ref.base_origin = (uint64_t)bo;
        }
        /* Subtract our OWN device TX delay as well.
         *
         * The grid instant is the instant the Root PROGRAMMED its beacon
         * (see the tx_err removal above); our own beacon has to leave the
         * antenna at that same instant, otherwise every anchor is late by
         * its own δ (≈ 30 cm per ns) and that bias lands straight in the
         * Tag's TDOA.  Our programmed instant is δ_child earlier than the
         * antenna instant, so the programmed instant has to be pulled back
         * by δ̂_child — the advertised TX stamp then adds δ̂_child back and
         * lands on the Root's grid instant (up to the calibration
         * residual). */
        if (s_tx_delay_valid) {
            uint64_t dtx = (uint64_t)s_tx_delay_dtu;
            if (dtx < g_tdma_ref.base_origin) g_tdma_ref.base_origin -= dtx;
        }
        /* The cycle counter MUST be counted from the same instant as the
         * target instant.
         *
         * base_origin is the grid instant (the reference's beacon instant
         * with the DS-TWR propagation delay, the reference's departure error
         * and our own device delay taken off) — it lives in the grid's time
         * domain.  The cycle index is computed as (now - base_local_time) /
         * period_local, so base_local_time has to live in the SAME domain:
         * using "the SYS_TIME at which we parsed the frame" (now_local) mixes
         * two different instants and shifts the cycle index by
         * (base_local_time - base_origin) — the DS-TWR propagation delay
         * (~2.1e6 DTU for a 100 m path) plus the parse latency.
         *
         * The shift is small (≈6.9e-4 of a cycle, ≈34 µs ≈ 7 mm of path) and
         * the "the instant has passed → take the next one" bump absorbs it, so
         * today the two are equivalent — but the mismatch is a semantic trap:
         * change the bump rule or turn one of the corrections into an addition
         * and it becomes a whole 50 ms cycle of misalignment, which destroys
         * every TDOA in the zone.  Same source, same domain. */
        g_tdma_ref.base_local_time = g_tdma_ref.base_origin;

        /* DS-TWR: remember the instant we received this frame and the cycle
         * id it carried — the Root needs both to close the round trip with
         * our next beacon. */
        s_ref_rx_ts = rx_local;
        s_ref_cycle = g_tdma_ref.ref_cycle_id;

        /* Diagnostic: how far the clock-offset model is from our own RX
         * instant.  The difference is (mostly) the Root→Child propagation
         * delay that the offset estimate absorbed — exactly what the DS-TWR
         * correction removes. */
        {
            static uint32_t s_last_diag_ms;
            uint32_t now_ms = HAL_GetTick();
            if (now_ms - s_last_diag_ms > 2000u) {
                s_last_diag_ms = now_ms;
                /* The sync model lives in the RAW 40-bit domain of both
                 * clocks — the 64-bit extended Root stamp must not be fed
                 * into it (P1-5 domain mix-up). */
                int64_t err = (int64_t)(zone_ref_clock_to_local(raw)
                                        - g_tdma_ref.base_origin);
                char dbg[64];
                /* D7: this is the DS-TWR correction RESIDUAL, not the grid
                 * reference instant — its own prefix (TWR_RESID) keeps the
                 * two apart in the log. */
                sprintf(dbg, "TWR_RESID err=%ld dtu (%.1f cm) corr=%lu\r\n",
                        (long)err, (double)err * CM_PER_DTU_F,
                        (unsigned long)(s_twr_corr_valid ? s_twr_corr_dtu : 0));
                DBG_PRINT(dbg);

                /* Grid epoch diagnostic (P1-D).
                 *
                 * k    = the cycle index derived from now.  Must increase
                 *        monotonically, one step per cycle (≈ 40 per 2 s at
                 *        20 cycles/s).
                 * dlt  = (target instant - now), in MICROSECONDS.  For a
                 *        member this is the margin to its own slot of the
                 *        current cycle; because the reference refreshes
                 *        base_origin on every beacon, it stays CONSTANT
                 *        (≈ the slot offset: 6.25 ms per slot) instead of
                 *        advancing a whole cycle per round.  If it jumps
                 *        between two values exactly one period (50 ms) apart,
                 *        the "instant has passed" bump is compensating a
                 *        cycle slip — look at the factor estimate.
                 * dom  = base_local_time - base_origin.  Since P1-D assigns
                 *        one from the other, it is 0 BY CONSTRUCTION: it only
                 *        proves the assignment ran.  Do NOT read it as a
                 *        drift detector — k's monotonicity and dlt's
                 *        stability are the real indicators.
                 *
                 * dlt is printed in microseconds, not in DTU: a slot-7
                 * member's margin is 2.8e9 DTU, which does NOT fit in
                 * armcc's 32-bit `long` (and would print with the sign
                 * flipped).  1 µs = UUS_TO_DWT_TIME DTU.
                 *
                 * gp and slot_off are both derived from the SAME live
                 * factor, so the printed margin is internally consistent
                 * even if s_grid_period (which the guard uses) was computed
                 * one call earlier with a slightly different factor. */
                {
                    double f_dbg = 1.0;
                    const AnchorClockSync *sd = ref_sync();
                    if (sd && sd->update_count >= 3) f_dbg = sd->factor;
                    if (!(f_dbg > 0.5 && f_dbg < 2.0)) f_dbg = 1.0;
                    uint64_t gp = (uint64_t)((double)((uint64_t)DL_TIMESYNC_PERIOD_UUS
                                                 * UUS_TO_DWT_TIME) * f_dbg);
                    if (gp == 0) gp = (uint64_t)DL_TIMESYNC_PERIOD_UUS * UUS_TO_DWT_TIME;
                    uint64_t now_dbg = now_sys_ext();
                    int64_t  dom_dbg = (int64_t)g_tdma_ref.base_local_time
                                     - (int64_t)g_tdma_ref.base_origin;
                    uint64_t k_dbg = 0;
                    if (now_dbg >= g_tdma_ref.base_local_time) {
                        k_dbg = (now_dbg - g_tdma_ref.base_local_time) / gp;
                    }
                    uint64_t slot_off_dbg = (uint64_t)((double)((uint64_t)g_anchor.my_slot_idx
                                             * ANCHOR_SLOT_DTU_US * UUS_TO_DWT_TIME) * f_dbg);
                    uint64_t tgt_dbg = g_tdma_ref.base_origin + k_dbg * gp + slot_off_dbg;
                    /* Signed 64-bit difference: both operands are < 2^63, so
                     * the subtraction is exact and the sign is right. */
                    int64_t dlt_dtu = (int64_t)tgt_dbg - (int64_t)now_dbg;
                    long dlt_us = (long)(dlt_dtu / (int64_t)UUS_TO_DWT_TIME);
                    char dbg2[96];
                    sprintf(dbg2, "GRID k=%lu dom=%ld dlt_us=%ld slot=%u\r\n",
                            (unsigned long)k_dbg, (long)dom_dbg, dlt_us,
                            (unsigned)g_anchor.my_slot_idx);
                    DBG_PRINT(dbg2);
                }
            }
        }
    }

    /* Root diagnostic: print the neighbour table and the slot table.
     *
     * The table was printed on EVERY RX — 140 RX/s on a Root with 7
     * children, ~120 bytes each, i.e. ~17 kB/s of a 115200 baud link
     * (11.5 kB/s).  The blocking print also stalled the RX loop, and the
     * one-frame-deep DW3000 RX buffer then dropped beacons.
     *
     * The table only changes when a neighbour joins or leaves, so it is
     * printed ON CHANGE instead.  The buffer is 288 bytes: the worst case
     * (8 neighbours with 5-digit ranks + 8 slot owners) is ~220 bytes, so
     * the old 128-byte buffer could overflow it. */
    if (am_zone_ref()) {
        static char s_last_tbl[288];
        char dbg[288]; int pos = 0;
        int n_neigh = 0; int ni;
        for (ni = 0; ni < ANCHOR_MAX_NEIGHBORS; ni++) {
            if (g_anchor.neighbors[ni].initialized) n_neigh++;
        }
        pos += sprintf(dbg + pos, "NEIGHBORS count=%d", n_neigh);
        for (ni = 0; ni < ANCHOR_MAX_NEIGHBORS; ni++) {
            if (!g_anchor.neighbors[ni].initialized) continue;
            pos += sprintf(dbg + pos, " [%d]R%u",
                ni, (unsigned)g_anchor.neighbors[ni].neighbor_rank);
        }
        pos += sprintf(dbg + pos, " TABLE:");
        int si;
        for (si = 0; si < ANCHOR_MAX_SLOTS; si++) {
            if (g_anchor.slot_owners[si] == 0) continue;
            pos += sprintf(dbg + pos, " sl%d=R%u", si, (unsigned)g_anchor.slot_owners[si]);
        }
        pos += sprintf(dbg + pos, "\r\n");
        if (strcmp(dbg, s_last_tbl) != 0) {
            strncpy(s_last_tbl, dbg, sizeof(s_last_tbl) - 1);
            s_last_tbl[sizeof(s_last_tbl) - 1] = '\0';
            DBG_PRINT(dbg);
        }
    }

    /* Delta-range check on RAW timestamps (no wrap correction here).
     * clock_sync_update() handles 40-bit wrap internally using its own
     * wrap-safe delta computation (stores raw, corrects inline).
     * Here we only guard against duplicate / absurdly small intervals.
     * NOTE: if delta_tx wraps (raw value goes negative when cast to int64_t),
     * clock_sync_update will reject it as outlier — this is the correct
     * graceful degradation for a rare multi-wrap gap. */
    uint64_t prev_tx = g_anchor.neighbors[slot].last_remote_tx_ts;
    if (prev_tx != 0) {
        int64_t raw_delta = (int64_t)(tx_remote - prev_tx);
        /* Reject duplicate / absurdly small intervals (including wrapped negatives) */
        if (raw_delta < (int64_t)(10 * 1000 * UUS_TO_DWT_TIME)) {
            /* Slide baseline forward so next beacon can form a valid delta */
            g_anchor.neighbors[slot].last_remote_tx_ts = tx_remote;
            g_anchor.neighbors[slot].last_local_rx_ts  = rx_local;
            g_anchor.last_heard_ms[slot] = HAL_GetTick();
            return;
        }
        /* Reject absurdly large gaps (> 3 s) — could be multi-wrap gap or
         * out-of-order beacon; slide baseline to resync from here. */
        if (raw_delta > (int64_t)(3000ULL * 1000 * UUS_TO_DWT_TIME)) {
            /* Resync: just update baseline and wait for next frame */
            g_anchor.neighbors[slot].last_remote_tx_ts = tx_remote;
            g_anchor.neighbors[slot].last_local_rx_ts  = rx_local;
            g_anchor.last_heard_ms[slot] = HAL_GetTick();
            return;
        }
    }

    int16_t cfo_raw = dwt_readclockoffset();

    /* P0-2: an imprecise TX timestamp would put a ~30 µs error into the
     * clock offset — a thousand times the propagation delay we want to
     * resolve.  Such frames are still used for the neighbour table, but not
     * for the clock model. */
    if (!ts_precise) {
        g_anchor.last_heard_ms[slot] = HAL_GetTick();
        g_anchor.rx_count++;
        return;
    }

    /* Pass RAW tx_remote — clock_sync_update() does wrap-safe delta internally.
     * rx_local is captured at the top of this function (FIX4).
     * now_ms = HAL_GetTick(): the filter derives its own dt internally. */
    bool ok = clock_sync_update(&g_anchor.neighbors[slot], cfo_raw,
                      rx_local, tx_remote, HAL_GetTick());
    g_anchor.last_heard_ms[slot] = HAL_GetTick();
    g_anchor.rx_count++;

    /* The quality of MY reference edge (M3).
     *
     * This is the number the host watches: it says how well this anchor
     * hears the axis it lives on.  Below DL_REF_QUALITY_MIN the edge is
     * considered unusable, and above it the zone is in good shape.  The
     * reference itself has no reference edge — it IS the axis — and reports
     * 100. */
    if (sender_is_ref) {
        uint8_t q = (uint8_t)(g_anchor.neighbors[slot].quality * 100.0f);
        if (q > 100u) q = 100u;
        g_anchor.zone_link_quality = q;
    }

    {
        static uint32_t s_rx_diag_ctr;
        char dbg[48];
        const AnchorClockSync *s = &g_anchor.neighbors[slot];
        if ((s_rx_diag_ctr++ % ANCHOR_DIAG_EVERY) == 0) {
            sprintf(dbg, "RX[R=%03u] Q=%02u%% F=%.9f (%+.1f ppm)\r\n",
                src_rank,
                (unsigned int)(s->quality * 100),
                s->factor,
                (double)(s->factor - 1.0) * 1e6);
            DBG_PRINT(dbg);
        }
    }

    /* ── DS-TWR: close the round trip (Root side) ─────────────────────────
     * The child's beacon carries
     *   T2      = its TX instant (this frame's precise timestamp)
     *   r1      = the instant it received the Root frame it used as clock
     *             reference  (rx_ref_ts40)
     *   refc    = the cycle id of that Root frame (rx_ref_cycle)
     * and we know
     *   r2      = our own RX instant (rx_local)
     *   T1      = our ACTUAL TX instant of the frame with cycle id refc
     *             (recorded right after that transmission — the nominal
     *              grid instant would leak the grid error into the path)
     *
     *   (r2 - T1) = prop_R->X + f_root * (T2 - r1) + prop_X->R
     *   => 2 * prop = (r2 - T1) - f_root * (T2 - r1)
     *
     * f_root is our model of the child's clock rate relative to ours
     * (the clock_sync factor of this neighbour).
     *
     * Which errors enter this equation:
     *   - The CHILD's grid placement error does NOT enter: T2 is the TX
     *     instant the child actually advertised (programmed + its calibrated
     *     TX delay), so the round trip measures the physical round trip, not
     *     the child's idea of the grid.  (What does enter is the residual of
     *     the child's TX-delay calibration — see K_dev above.)
     *   - The ROOT's grid placement error DOES enter through T1, so T1 must
     *     be the Root's ACTUAL TX instant, not the nominal grid instant —
     *     otherwise the grid error (and δ_root) leaks straight into the
     *     solved propagation delay.  That is what zone_ref_tx_ts_for_cycle()
     *     provides.
     *
     * All four timestamps are 40-bit on the wire; the differences are small
     * compared to 2^40, so a plain subtraction with wrap handling is exact. */
    if (am_zone_ref() && s_zone_grid_base != 0 && rx_local >= s_zone_grid_base
        && !sender_is_ref && slot >= 0 && slot < ANCHOR_MAX_NEIGHBORS) {
        uint64_t t2 = tx_remote & 0xFFFFFFFFFFULL;              /* child clock */
        uint64_t r1 = unpack_40bit_ts(&rx_buf[DL_TS_RX_REF_TS_IDX]); /* child clock */
        uint16_t refc = (uint16_t)(rx_buf[DL_TS_RX_REF_CYCLE_IDX]
                        | ((uint16_t)rx_buf[DL_TS_RX_REF_CYCLE_IDX + 1] << 8));
        uint64_t period = (uint64_t)DL_TIMESYNC_PERIOD_UUS * UUS_TO_DWT_TIME;

        /* The Root's cycle id is 16 bit and wraps every 65536 cycles
         * (~87 min).  Reconstruct the absolute cycle of the reference frame
         * from our own current cycle: the reference is at most a couple of
         * cycles old (the child refreshes it on every Root beacon). */
        uint64_t cur_k = (rx_local - s_zone_grid_base) / period;
        uint32_t delta = (uint32_t)((cur_k - (uint64_t)refc) & 0xFFFFu);
        if (delta <= 3) {
            uint64_t k_ref = cur_k - delta;

            /* T1 = the Root's ACTUAL TX instant of that cycle (P0-5).  The
             * nominal grid instant is only a fallback; a measurement that
             * needs it is dropped, because the grid error would end up in
             * the propagation delay. */
            uint64_t t1 = zone_ref_tx_ts_for_cycle(refc);
            bool t1_exact = (t1 != 0);
            if (!t1_exact) t1 = s_zone_grid_base + k_ref * period;

            if (r1 != 0 && t1 != 0 && t1_exact) {
                /* The child's turnaround, in the child's clock.  Both stamps
                 * are 40 bit, so the difference is modular: the 40-bit wrap
                 * (every ~17 s) is handled by the mask.  The turnaround is
                 * < 1 s, so a value above 2^39 means a bogus reference. */
                uint64_t turn = (t2 - r1) & 0xFFFFFFFFFFULL;
                double f_root = g_anchor.neighbors[slot].factor;

                if (turn <= (1ULL << 39) && f_root > 0.5 && f_root < 2.0
                    && rx_local > t1) {
                    double rt = (double)(rx_local - t1) - f_root * (double)turn;
                    double p_root = rt * 0.5;      /* one-way delay, root clock */
                    /* Plausible path: 0.2 m .. 100 m
                     * (1 m = 213.20 DTU -> 0.2 m = 42.6 DTU, 100 m = 21,320 DTU) */
                    if (p_root > (double)DL_TWR_CORR_MIN_DTU
                        && p_root < (double)DL_TWR_CORR_MAX_DTU) {
                        /* Convert to the child's clock units: a duration D_root
                         * corresponds to D_root / f_root in the child's clock. */
                        double p_child = p_root / f_root;
                        TwrLinkState *L = &s_twr_link[slot];
                        if (!L->corr_valid) {
                            L->corr_dtu = (uint32_t)p_child;
                            L->corr_valid = 1;
                            L->corr_count = 1;
                        } else {
                            /* IIR smoothing: the path length changes slowly,
                             * the measurement is noisy (±cm from multipath). */
                            L->corr_dtu = (L->corr_dtu * 3u
                                           + (uint32_t)p_child) / 4u;
                            L->corr_count++;
                        }
                        L->child_tx = t2;
                        L->child_rx_ref = r1;
                        L->ref_cycle = refc;
                        L->have = 1;
                        { static uint32_t s_twr_diag_ctr;
                          char dbg[64];
                          if ((s_twr_diag_ctr++ % ANCHOR_DIAG_EVERY) == 0) {
                          sprintf(dbg, "TWR R=%u prop=%ucm\r\n",
                                  (unsigned)src_rank,
                                  (unsigned)((uint32_t)(p_root * CM_PER_DTU_F + 0.5)));
                          DBG_PRINT(dbg); } }
                    }
                }
            }
        }
    }

    /* ── F: the grid residual of this neighbour (Root side) ───────────────
     * See the comment on s_gr_resid[] above.  Only the Root owns a grid, so
     * only the Root can compute this. */
    if (am_zone_ref() && s_zone_grid_base != 0 && s_tx_delay_valid
        && rx_local >= s_zone_grid_base
        && !sender_is_ref && slot >= 0 && slot < ANCHOR_MAX_NEIGHBORS) {
        const TwrLinkState *L = &s_twr_link[slot];
        uint8_t  tslot = find_my_slot(src_rank);
        uint16_t cyc   = (uint16_t)(rx_buf[DL_TS_CYCLE_IDX]
                              | ((uint16_t)rx_buf[DL_TS_CYCLE_IDX + 1] << 8));
        /* The child's cycle id is in the Root's numbering (the child stamps
         * root_cycle_id + k), but it is only 16 bit while the Root counts
         * absolutely — rebuild the absolute cycle from our own.  The beacon
         * of a child arrives within the same cycle it was sent in (the slot
         * offset is < one period), so the difference must be 0 (or 1 when the
         * 16 bit id has just wrapped). */
        if (L->corr_valid && tslot != 255 && tslot != 0) {
            uint64_t period = (uint64_t)DL_TIMESYNC_PERIOD_UUS * UUS_TO_DWT_TIME;
            uint64_t k_est  = (rx_local - s_zone_grid_base) / period;
            uint32_t dlt    = (uint32_t)((k_est - (uint64_t)cyc) & 0xFFFFu);
            if (dlt <= 1u) {
                uint64_t cyc_abs = k_est - dlt;
                double   f_root  = g_anchor.neighbors[slot].factor;
                /* corr_dtu is in the CHILD's clock units -> back to ours. */
                double   p_root  = (double)L->corr_dtu * f_root;
                uint64_t nominal = s_zone_grid_base + cyc_abs * period
                                 + (uint64_t)s_tx_delay_dtu
                                 + (uint64_t)tslot * (uint64_t)ANCHOR_SLOT_DTU_US
                                   * UUS_TO_DWT_TIME;
                int64_t  resid   = (int64_t)rx_local - (int64_t)p_root
                                 - (int64_t)nominal;
                /* Sanity: +-100 m.  Anything beyond that is a broken model,
                 * not a measurement — dropping it keeps the average sane. */
                if (resid > -20000000LL && resid < 20000000LL) {
                    if (s_gr_count[slot] == 0) {
                        s_gr_resid[slot] = (int32_t)resid;
                    } else {
                        s_gr_resid[slot] = (s_gr_resid[slot] * 3
                                          + (int32_t)resid) / 4;
                    }
                    s_gr_count[slot]++;
                    s_gr_last_ms[slot] = HAL_GetTick();
                    s_gr_valid[slot]  = 1;
                }
            }
        }
    }
}

/*============================================================================
 * Coordinator frames (OTA + COORD_WRITE)
 *============================================================================*/

/* D3 (stability plan): the deployment envelope of a coordinate.
 *
 * The coordinate travels as a signed 16-bit centimetre value, so a value
 * beyond +-32767 cm has ALREADY wrapped when it reaches the anchor
 * (35000 cm → -30536 cm): the anchor would be placed at a mirrored
 * position and would silently destroy the TDOA solution of the whole zone.
 * A wrapped payload cannot be told apart from a legitimate negative
 * coordinate, so the anchor checks against a DEPLOYMENT ENVELOPE that is
 * far below the int16 range (300 m) and far above any real site.  The
 * gateway (GW_COORD_ABS_MAX_CM) and the host (COORD_ABS_MAX_M) use the
 * SAME limit, so all three layers agree on what is acceptable. */
#define ANCHOR_COORD_ABS_MAX_CM 30000

/* Tell the gateway that a coordinate write was refused.
 * The frame carries one reason byte; the usual 0xCC 0xDD pad closes it. */
static void anchor_send_coord_err(uint16_t dst_uid, uint8_t reason)
{
    uint8_t err[13];
    err[0] = 0x41; err[1] = 0x88; err[2] = 0;
    err[3] = 0xCA; err[4] = 0xDE;
    err[5] = (uint8_t)(dst_uid & 0xFF); err[6] = (uint8_t)(dst_uid >> 8);
    err[7] = (uint8_t)(g_anchor.rank & 0xFF); err[8] = (uint8_t)(g_anchor.rank >> 8);
    err[9] = FUNC_COORD_ERR;
    err[10] = reason;
    err[11] = 0xCC; err[12] = 0xDD;

    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    dwt_writetxdata(sizeof(err), err, 0);
    dwt_writetxfctrl(sizeof(err), 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    { uint32_t dl = HAL_GetTick() + 10u;
      while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK))
        { if (HAL_GetTick() > dl) break; } }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
    port_EnableEXT_IRQ();
}

static void anchor_handle_coord_write(uint16_t src_uid, const uint8_t *payload, uint32_t len)
{
    if (len < 8) return;
    int16_t x_cm = (int16_t)((uint16_t)payload[0] | ((uint16_t)payload[1] << 8));
    int16_t y_cm = (int16_t)((uint16_t)payload[2] | ((uint16_t)payload[3] << 8));
    int16_t z_cm = (int16_t)((uint16_t)payload[4] | ((uint16_t)payload[5] << 8));
    (void)payload[6]; (void)payload[7];   /* pad */

    /* D3: refuse an out-of-envelope coordinate instead of storing it. */
    if (x_cm > ANCHOR_COORD_ABS_MAX_CM || x_cm < -ANCHOR_COORD_ABS_MAX_CM ||
        y_cm > ANCHOR_COORD_ABS_MAX_CM || y_cm < -ANCHOR_COORD_ABS_MAX_CM ||
        z_cm > ANCHOR_COORD_ABS_MAX_CM || z_cm < -ANCHOR_COORD_ABS_MAX_CM) {
        char dbg[64];
        sprintf(dbg, "COORD_ERR RANGE x=%d y=%d z=%d\r\n",
                (int)x_cm, (int)y_cm, (int)z_cm);
        DBG_PRINT(dbg);
        anchor_send_coord_err(src_uid, GW_COORD_ERR_REASON_RANGE);
        return;
    }

    /* R7 / G: the rank → coordinate table is gone; the anchor's own
     * coordinate lives in g_anchor.my_pos (and, from R7 / C, in the
     * flash page below).  One copy, not two. */
    g_anchor.my_pos = (dl_anchor_entry_t){
        .id = g_anchor.rank, .x_cm = x_cm, .y_cm = y_cm, .z_cm = z_cm
    };
    /* The coordinate is now a CONFIGURED one — from here on the beacon may
     * claim it (COORD_VALID), and the Tag may use this anchor in its
     * solve.  The flag is NOT derived from the flash save: the RAM copy
     * IS valid for this session even if the flash write fails.  A failed
     * save is reported, because it means the coordinate is lost again at
     * the next power cycle. */
    s_coord_valid = 1;
    if (gateway_flash_save_coord(x_cm, y_cm, z_cm) != 0) {
        char dbg[40];
        sprintf(dbg, "COORD FLASH SAVE FAILED\r\n");
        DBG_PRINT(dbg);
    }

    /* ACK to gateway */
    uint8_t ack[13];
    ack[0] = 0x41; ack[1] = 0x88; ack[2] = 0;
    ack[3] = 0xCA; ack[4] = 0xDE;
    ack[5] = (uint8_t)(src_uid & 0xFF); ack[6] = (uint8_t)(src_uid >> 8);
    ack[7] = (uint8_t)(g_anchor.rank & 0xFF);
    ack[8] = (uint8_t)(g_anchor.rank >> 8);
    ack[9] = FUNC_COORD_ACK;
    ack[10] = 0xCC; ack[11] = 0xDD; ack[12] = 0xEE;

    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    dwt_writetxdata(sizeof(ack), ack, 0);
    dwt_writetxfctrl(sizeof(ack), 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    { uint32_t dl = HAL_GetTick() + 10u;
      while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK))
        { if (HAL_GetTick() > dl) break; } }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
    port_EnableEXT_IRQ();

    DBG_PRINT("+COORD_OK\r\n");
}

/* P1-2: answer a coordinate read from the gateway.
 *
 * The coordinate is the ONE thing the tag's TDOA solve depends on, and it
 * lives on the anchor — not on the gateway and not on the host.  So the
 * only honest way to check it is to ask the anchor itself.  (The gateway's
 * own flash was never written — the stub always failed — so the old
 * AT+COORD? answered every query with 0,0,0 and the host could not tell a
 * real (0,0,0) from a lost coordinate.) */
static void anchor_handle_coord_read(uint16_t src_uid)
{
    uint8_t rep[20];
    uint16_t x = (uint16_t)g_anchor.my_pos.x_cm;
    uint16_t y = (uint16_t)g_anchor.my_pos.y_cm;
    uint16_t z = (uint16_t)g_anchor.my_pos.z_cm;

    rep[0] = 0x41; rep[1] = 0x88; rep[2] = 0;
    rep[3] = 0xCA; rep[4] = 0xDE;
    rep[5] = (uint8_t)(src_uid & 0xFF); rep[6] = (uint8_t)(src_uid >> 8);
    rep[7] = (uint8_t)(g_anchor.rank & 0xFF);
    rep[8] = (uint8_t)(g_anchor.rank >> 8);
    rep[9] = FUNC_COORD_REPORT;
    rep[10] = (uint8_t)(x & 0xFF); rep[11] = (uint8_t)(x >> 8);
    rep[12] = (uint8_t)(y & 0xFF); rep[13] = (uint8_t)(y >> 8);
    rep[14] = (uint8_t)(z & 0xFF); rep[15] = (uint8_t)(z >> 8);
    /* P0-2: the flags byte says whether the coordinate was ever
     * CONFIGURED.  Without it a (0,0,0) answer is ambiguous: it could be
     * a real coordinate at the origin or an anchor that never received
     * one -- and an anchor without a coordinate contributes a (0,0) point
     * to the TDOA solve, which drags the answer towards the origin.
     *
     * The tail stays pad: the LAST TWO bytes of a frame are the FCS slot
     * (the DW3210's CRC lands there), so the absorber has to be the last
     * thing in it. */
    rep[16] = s_coord_valid ? GW_COORD_FLAG_VALID : 0x00;
    rep[17] = 0xEE;
    rep[18] = 0xCC; rep[19] = 0xDD;

    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    dwt_writetxdata(sizeof(rep), rep, 0);
    dwt_writetxfctrl(sizeof(rep), 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    { uint32_t dl = HAL_GetTick() + 10u;
      while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK))
        { if (HAL_GetTick() > dl) break; } }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
    port_EnableEXT_IRQ();

    DBG_PRINT("+COORD_REPORT\r\n");
}

/*============================================================================
 * Frame dispatch (RX → handlers)
 *============================================================================*/

/* FIND LED blink state — file scope so anchor_process_rx can arm it */
static uint32_t s_find_blink_until_ms;  /* 0 = no blink; non-zero = stop time */
static uint32_t s_find_blink_next_ms;   /* next toggle time during blink */

/*============================================================================
 * P1-1 — TWTT: two-way time transfer between two anchors
 *
 * WHY: the beacon-based clock model measures (propagation delay − clock
 * phase) of every edge it hears — the distance and the clock phase are
 * MIXED and cannot be separated.  Two consumers need them SEPARATED:
 *
 *   • the zone's abstract time axis (P2) needs the clock phase ALONE —
 *     a composition of edge offsets along a path;
 *   • the per-link ranging residual (P1-3) needs the propagation delay
 *     ALONE — the measured distance against the configured coordinates.
 *
 * One round trip separates them.  Four instants:
 *
 *      t1 = A's TX of the request   (A's clock, travels in the request)
 *      t2 = B's RX of the request   (B's clock, travels in the answer)
 *      t3 = B's TX of the answer    (B's clock, travels in the answer)
 *      t4 = A's RX of the answer    (A's clock, local)
 *
 *      Ω_AB = [(t2 + t3) − (t1 + t4)] / 2   the peer's clock − mine
 *      p_AB = [(t2 + t4) − (t1 + t3)] / 2   the one-way propagation delay
 *
 * ⚠️ P0-3 (corrected): the TWTT is READ-ONLY with respect to the clock
 * model.  Its phase (≈0.7 ns in a single shot) is NOT better than the
 * 16-point-filtered model (≈0.25 ns), and the two have opposite signs
 * (the TWTT gives peer − me, the model gives me − peer), so writing it
 * back would not improve the model — it would only blur it.  What the
 * TWTT is good for:
 *   • CROSS-CHECKING the model (R2-1: the residual between the model's
 *     implied delay and the measured one),
 *   • proving that a link is really BIDIRECTIONAL (R2-2: the request and
 *     answer counters — the presence bitmap only proves one direction),
 *   • the one-way delay, i.e. the ranging residual (P1-3).
 * Nothing in this file writes a TWTT result into the clock model.
 *
 * ⚠️ The stability plan wrote the offset as
 *      Δ_AB = [(t4 − t1) − (t3 − t2)] / 2
 * which is p_AB — the PROPAGATION DELAY: in that expression the two clock
 * offsets cancel.  The formulas above are the corrected ones (§3.17 of the
 * architecture document).
 *
 * THE EPOCH PROBLEM: the four instants live on two free-running counters,
 * each 40 bits wide, and every counter starts at 0 on power-up.  A
 * timestamp therefore pins its instant down only modulo 2^40, and the
 * halving in the formulas costs another factor 2 — both results are known
 * only MODULO 2^39.
 *
 *   • the DELAY is resolved by the physics: it is a length, so the
 *     representative that falls inside the deployment range is the right
 *     one (a wrong representative is 2^39 DTU = 8600 s long).
 *   • the OFFSET is resolved by CONTINUITY: the clock model already
 *     carries an estimate (its offset absorbs the propagation delay, so
 *     Ω_est = p − offset_model), and the offset of an edge changes by
 *     picoseconds between two measurements.  The representative of Ω
 *     modulo 2^39 that is closest to that estimate is the right one; if
 *     it is further away than the tolerance, the measurement is REJECTED
 *     instead of published.
 *
 * THE AIR TIME: one ping per TDMA round (50 ms), round-robin over the
 * neighbours, so every edge is refreshed about three times a second.  The
 * ping leaves 1 ms after our own beacon: no other beacon falls in that
 * window (the slots are 6.25 ms apart) and the peer is still listening
 * (it goes deaf only 4 ms before its own slot instant).  The answer
 * leaves 0.7 ms after the request's arrival.  Both frames use a DELAYED
 * TX, so the stamp they carry is exact — an immediate TX would be ~30 µs
 * late, which is 9 m of path.
 *==========================================================================*/

#define TWTT_PING_OFFSET_US      1000u
#define TWTT_RSP_DELAY_US         700u
/* The published delay field is 16 bit, so the accepted one-way delay is
 * 65000 DTU = 305 m — a zone is a room, not a campus. */
#define TWTT_MAX_DELAY_DTU       65000u
/* The estimate must be within 3.1 ms of the measured offset, otherwise
 * the measurement is not published (the model is not good enough yet). */
#define TWTT_OFFSET_TOL_DTU     200000u
/* A request whose answer never comes is dropped after this long. */
#define TWTT_REQ_TIMEOUT_MS        200u
/* The 40-bit device counter wraps every 2^40 DTU (17.2 s); the halving
 * in the formulas makes both results known only modulo 2^39. */
#define TWTT_MOD              (1LL << 39)
/* The peer rank of an UNUSED edge slot.  Rank 0 is the gateway, so it can
 * never be a TWTT peer — but an empty slot must not look like a peer at
 * all: the round-robin used to look the neighbour slot up BEFORE it
 * checked `used`, so an empty slot asked for rank 0 and got whatever the
 * gateway's slot happened to be. */
#define TWTT_PEER_NONE         0xFFFFu
/* R2-1: the tolerance of the model-vs-measurement residual.
 *
 * The clock model of an edge measures (propagation delay − clock phase);
 * the TWTT measures the two separately.  The delay the model IMPLIES is
 *
 *      p_model = offset_dtu + ω          (ω = the peer's clock − mine)
 *
 * so the residual r = p_model − p_twtt is zero as long as the two agree.
 * A persistent non-zero residual means the model on that edge has DRIFTED
 * and the edge must not be used as the zone's clock reference any more.
 *
 * The tolerance is 4260 DTU = 66.6 ns = 20 m of path (1 DTU = 15.649 ps,
 * 1 cm = 2132 DTU).  It is deliberately LOOSE: the residual has to catch a
 * model that is grossly broken (a wrong edge, a stale reference, a clock
 * that jumped), not the ordinary jitter of the filter — a tight threshold
 * would flag the edge over and over and kill a healthy reference. */
#define TWTT_RESID_TOL_DTU       4260
/* R2-2: the criterion of a TRULY BIDIRECTIONAL link.  The presence bitmap
 * says "I heard it in the last 500 ms" — that is one direction only and it
 * survives 10 rounds.  The TWTT counters say the opposite: this link really
 * completed a request/answer exchange, often enough. */
#define TWTT_BIDI_MIN_RSP           3u
#define TWTT_BIDI_MIN_PCT          80u
/* R2-5: how long a TWTT frame is on the air (the answer is 29 bytes, the
 * request 20) plus a little margin — the length of the window that must
 * stay free of our own beacon. */
#define TWTT_TX_DUR_US            600u
/* R2-1: the health of the clock model on an edge. */
#define TWTT_REF_UNKNOWN            0u
#define TWTT_REF_OK                 1u
#define TWTT_REF_BAD                2u

/* R4-8: the COLD START of an edge.
 *
 * The residual r = p_model − p_twtt compares the TWTT with the clock model,
 * but the model itself needs three good receptions before it means anything
 * at all (its own convergence criterion).  Judging the residual during that
 * window condemns an edge for the very reason it is still warming up.
 *
 * So for the first TWTT_COLD_OK good measurements:
 *   · the acceptance tolerance for ω is 10x the normal one, and
 *   · the residual is NOT counted as bad (it is still computed and
 *     published, so the operator can watch it converge).
 * After that the normal, tight tolerance applies and the residual starts
 * to decide the edge's health. */
#define TWTT_COLD_OK                  3u
#define TWTT_COLD_TOL_MULT            10

typedef struct {
    uint8_t  used;         /* the slot belongs to a peer */
    uint16_t peer_rank;
    uint8_t  req_open;     /* a request is waiting for its answer */
    uint16_t req_seq;
    uint64_t req_tx_ts;    /* the stamp we advertised in the request */
    uint32_t req_sent_ms;
    uint32_t last_ms;      /* the last time this edge was touched */
    /* R4-2: the moment of the last SUCCESSFUL MEASUREMENT.
     *
     * last_ms is bumped by every outgoing ping too, so it says "this edge
     * was touched", not "this edge was measured".  The published age has to
     * count from the measurement — otherwise a peer that stopped answering
     * would keep publishing a growing age that resets on every ping, which
     * is exactly the "frozen edge looked alive" lie the field exists to
     * prevent. */
    uint32_t meas_ms;     /* the last time a measurement was taken */
    uint8_t  have;         /* a usable result is available */
    int32_t  offset_dtu;   /* the peer's clock − mine (the PURE phase) */
    uint16_t delay_dtu;    /* the measured one-way delay */
    uint32_t n_ok;
    uint32_t n_err;
    /* ── R2: the health of this edge ─────────────────────────────────────
     * These are what turn the TWTT from a curiosity into a verdict: they
     * say whether the clock MODEL on this edge still agrees with the
     * measurement, and whether the link is really two-way. */
    uint32_t n_req;        /* the pings we sent on this edge        */
    uint32_t n_rsp;        /* the answers we got back on this edge   */
    int32_t  resid_dtu;    /* the last model-vs-measurement residual */
    uint32_t n_resid;      /* the residuals computed so far          */
    uint32_t resid_bad;    /* the residuals that were out of bounds */
    uint8_t  ref_ok;       /* TWTT_REF_* — the model's health        */
    uint8_t  bidir_ok;     /* the link answered often enough         */
    /* ── R4-8: the LOW-CONFIDENCE measurements ─────────────────────────────
     * An exchange whose one-way delay comes out outside the publishable
     * range is not an ERROR: the phase (ω) is still perfectly usable, only
     * the delay is not.  The old code dropped the whole measurement, which
     * threw away a good phase and — worse — never let the edge accumulate
     * the three good answers the bidirectional criterion needs, so a link
     * that works but is far away was reported as one-way.
     *
     * Such a measurement is counted separately (n_lowconf) and the edge
     * keeps the last CONFIDENT delay; the flag below tells the gateway
     * that the published delay is stale or missing. */
    uint32_t n_lowconf;     /* the measurements with an unusable delay */
    uint8_t  low_conf;      /* the last measurement was low-confidence */
    uint8_t  delay_valid;   /* a usable one-way delay has been measured  */
} TwttEdge;

static TwttEdge s_twtt[ANCHOR_MAX_NEIGHBORS];
static uint16_t s_twtt_seq = 0;    /* the request's number */
static uint8_t  s_twtt_rr  = 0;    /* the round-robin cursor */
static int8_t   s_twtt_pub = -1;   /* the edge published in the beacon */

/*============================================================================
 * R2-3: the reference-edge CANDIDATE table — SHADOW MODE.
 *
 * The plan's R2-3 asks for a table of the anchors that could serve as the
 * clock reference of this zone, and for a switch when the current one goes
 * bad.  A unilateral switch would put this anchor on a DIFFERENT time axis
 * than the rest of the zone, so the switch is NOT taken here: the table is
 * built, scored and PRINTED, and the operator compares "建议" against
 * "实际" for a day before anything is allowed to move.  (The phase a switch
 * would need is printed too — see phase_corr_dtu below.)
 *
 * The score is deliberately coarse: a drifted model scores ZERO, so a
 * broken edge can never be suggested, and a healthy one beats an unknown
 * one by a wide margin.
 *==========================================================================*/
typedef struct {
    uint16_t peer_rank;
    uint8_t  have;         /* the edge exists and has a measurement    */
    uint8_t  ref_ok;       /* the clock model on this edge is healthy  */
    uint8_t  bidir_ok;     /* the link really answers                  */
    uint8_t  is_current;   /* this is the edge the clock comes from    */
    uint32_t score;
    int32_t  phase_corr_dtu; /* the phase a switch to this edge needs  */
} TwttCand;

static TwttCand s_twtt_cand[ANCHOR_MAX_NEIGHBORS];

/* The phase a switch would have to apply: the difference between the
 * candidate edge's clock phase and the current reference edge's, both
 * measured by the TWTT.  It is a PURE PHASE — the propagation delay is
 * already separated out — and it is kept in its OWN field on purpose: the
 * clock model's offset_dtu means "the delay and the phase mixed", and
 * writing a pure phase into it would destroy that meaning. */
static int32_t s_twtt_phase_corr = 0;
static uint8_t s_twtt_phase_corr_valid = 0;

/* The instant the current listen window ends.  The TWTT answer has to go
 * out BEFORE it: the next beacon's TX would overwrite a frame that is
 * still waiting in the TX buffer. */
static uint64_t s_wake_at_ext = 0;

static int twtt_find(uint16_t peer)
{
    int i;
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        if (s_twtt[i].used && s_twtt[i].peer_rank == peer) return i;
    }
    return -1;
}

/* R2-4: put the edge table in its initial state.  The unused slots carry
 * the INVALID peer rank (0xFFFF), never 0: rank 0 is the gateway and an
 * empty slot that looks like a peer is exactly what the round-robin used
 * to pick up. */
static void twtt_init(void)
{
    int i;
    memset(s_twtt, 0, sizeof(s_twtt));
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        s_twtt[i].peer_rank = TWTT_PEER_NONE;
        s_twtt[i].ref_ok    = TWTT_REF_UNKNOWN;
    }
    memset(s_twtt_cand, 0, sizeof(s_twtt_cand));
    s_twtt_seq  = 0;
    s_twtt_rr   = 0;
    s_twtt_pub  = -1;
    s_twtt_phase_corr = 0;
    s_twtt_phase_corr_valid = 0;
}

/* Find the edge of a peer, or make room for one.  When every slot is
 * taken, the edge that has been idle the longest is recycled. */
static int twtt_alloc(uint16_t peer)
{
    int i, free_i = -1, oldest_i = -1;
    uint32_t oldest_ms = 0;
    uint32_t now_ms = HAL_GetTick();

    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        if (!s_twtt[i].used) {
            if (free_i < 0) free_i = i;
            continue;
        }
        if (s_twtt[i].peer_rank == peer) return i;
        if (oldest_i < 0
            || (int32_t)(s_twtt[i].last_ms - oldest_ms) < 0) {
            oldest_ms = s_twtt[i].last_ms;
            oldest_i = i;
        }
    }
    i = (free_i >= 0) ? free_i : oldest_i;
    if (i < 0) return -1;
    memset(&s_twtt[i], 0, sizeof(s_twtt[i]));
    s_twtt[i].used      = 1;
    s_twtt[i].peer_rank = peer;
    s_twtt[i].last_ms   = now_ms;
    s_twtt[i].meas_ms   = now_ms;
    s_twtt[i].ref_ok    = TWTT_REF_UNKNOWN;
    return i;
}

/* R2-2: is this link TRULY bidirectional?
 *
 * The presence bitmap answers a different question: "did I hear it in the
 * last 500 ms" — one direction, and it survives ten rounds after the
 * anchor is gone.  The TWTT counters answer the question the stability
 * plan actually asks: did this edge COMPLETE a request/answer exchange,
 * and how often?
 *
 * The criterion: at least TWTT_BIDI_MIN_RSP answers AND at least
 * TWTT_BIDI_MIN_PCT of the requests answered.  The counters are
 * cumulative, so a link that used to be good and then dies falls out of
 * the ratio on its own — slowly, but on its own. */
static bool twtt_bidir_ok(const TwttEdge *e)
{
    if (e->n_rsp < TWTT_BIDI_MIN_RSP) return false;
    if (e->n_req == 0) return false;
    return ((uint64_t)e->n_rsp * 100u)
         >= ((uint64_t)e->n_req * (uint64_t)TWTT_BIDI_MIN_PCT);
}

/* The TX stamp a frame carries: the instant the preamble reaches the
 * antenna = the programmed instant (floored to the DX_TIME granularity)
 * PLUS the calibrated device TX delay.  The same expression the beacon
 * publishes, so the two can be compared. */
static uint64_t twtt_stamp(uint64_t target)
{
    return dx_time_programmed(target)
         + (s_tx_delay_valid ? (uint64_t)s_tx_delay_dtu : 0ULL);
}

/* Send a frame at a PROGRAMMED instant and wait until it is over.
 * Returns false when the delayed TX did not arm — the frame is then NOT
 * sent at all: an immediate fallback would carry a stamp that is ~30 µs
 * wrong, and a wrong stamp is worse than no measurement. */
static bool twtt_tx_delayed(const uint8_t *pkt, uint32_t len, uint64_t target)
{
    uint64_t prog = dx_time_programmed(target);
    int ret;

    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    dwt_writetxdata((uint16_t)len, (uint8_t *)pkt, 0);
    dwt_writetxfctrl((uint16_t)len, 0, 0);
    dwt_setdelayedtrxtime((uint32_t)((prog & 0xFFFFFFFFFFULL) >> 8));
    ret = dwt_starttx(DWT_START_TX_DELAYED);
    if (ret != DWT_SUCCESS) {
        dwt_write32bitreg(SYS_STATUS_ID,
                          SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
        port_EnableEXT_IRQ();
        return false;
    }
    { uint32_t dl = HAL_GetTick() + 30u;
      while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
          if (HAL_GetTick() > dl) break;
      }
      dwt_write32bitreg(SYS_STATUS_ID,
                        SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK); }
    port_EnableEXT_IRQ();

    /* R4-5: put the RECEIVER back.
     *
     * The function above forces the RX off, because a frame must not be
     * received while it is being transmitted.  But it never turned it back
     * on, so after a TWTT transmission the radio stayed DEAF until the
     * main loop happened to re-enable it — and the main loop's next
     * rxenable() comes only after the rest of the loop body, which can
     * take milliseconds (the periodic diagnostic prints).
     *
     * That window matters: the peer's ANSWER to our ping arrives about
     * 0.7 ms after the ping reaches it, i.e. ~2 ms after our own beacon.
     * A deaf radio at that moment simply loses the answer — and the
     * bidirectional verdict then depends on luck.
     *
     * The RX is therefore re-enabled HERE, right after the transmission is
     * over: the deaf window is exactly the transmission itself, which is
     * what the hardware requires and nothing more. */
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    return true;
}

/*============================================================================
 * The request (A → B): one per TDMA round, round-robin over the peers
 *==========================================================================*/
static void twtt_ping_round(uint64_t beacon_target)
{
    uint8_t  pkt[FUNC_ZONE_SYNC_REQ_LEN];
    uint64_t target, stamp;
    uint32_t now_ms;
    uint16_t peer, seq;
    int i, idx = -1;

    if (s_net_state != NET_RUNNING) return;
    if (g_anchor.run_state != STATE_SYNC) return;
    /* No calibrated device TX delay → the stamp would be δ-biased. */
    if (!s_tx_delay_valid) return;

    now_ms = HAL_GetTick();

    /* Drop the requests whose answer never came. */
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        if (s_twtt[i].used && s_twtt[i].req_open
            && (int32_t)(now_ms - s_twtt[i].req_sent_ms) > (int32_t)TWTT_REQ_TIMEOUT_MS) {
            s_twtt[i].req_open = 0;
            s_twtt[i].n_err++;
        }
    }

    /* The next peer in the round-robin — one whose beacon we still hear.
     * R2-4: the `used` test comes FIRST.  The old order looked the
     * neighbour slot up before it knew whether the edge existed, so an
     * empty slot asked for the peer rank 0 — the gateway — and got a
     * neighbour slot that had nothing to do with it.
     *
     * R4-3: a first pass over the edges that have NEVER been measured
     * (n_ok == 0).  The round-robin alone is not fair enough: a new edge
     * that joins the table in the middle of the rotation has to wait for
     * its turn — up to seven rounds — before it gets its FIRST sample,
     * and the bidirectional verdict needs three samples.  With the plain
     * rotation the whole set of verdicts therefore arrives late and in a
     * burst, and the very edges that were just added are measured last.
     * The unmeasured edges are served first, so every edge reaches its
     * first measurement within one round of joining. */
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        int k  = (int)((s_twtt_rr + i) % ANCHOR_MAX_NEIGHBORS);
        int ns;
        if (!s_twtt[k].used) continue;
        if (s_twtt[k].n_ok != 0u) continue;      /* R4-3: only the fresh ones */
        ns = find_neighbor_slot_by_rank(s_twtt[k].peer_rank);
        if (ns < 0) continue;
        if ((int32_t)(now_ms - g_anchor.last_heard_ms[ns])
                > (int32_t)DL_PRESENCE_TIMEOUT_MS) continue;
        idx = k;
        break;
    }
    /* The plain round-robin, for the edges that already have a sample. */
    if (idx < 0) {
        for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
            int k  = (int)((s_twtt_rr + i) % ANCHOR_MAX_NEIGHBORS);
            int ns;
            if (!s_twtt[k].used) continue;
            ns = find_neighbor_slot_by_rank(s_twtt[k].peer_rank);
            if (ns < 0) continue;
            if ((int32_t)(now_ms - g_anchor.last_heard_ms[ns])
                    > (int32_t)DL_PRESENCE_TIMEOUT_MS) continue;
            idx = k;
            break;
        }
    }
    if (idx < 0) {
        /* No edge yet: seed the first one from the neighbour table. */
        int ns = -1;
        for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
            if (!g_anchor.neighbors[i].initialized) continue;
            if ((int32_t)(now_ms - g_anchor.last_heard_ms[i])
                    > (int32_t)DL_PRESENCE_TIMEOUT_MS) continue;
            ns = i;
            break;
        }
        if (ns < 0) return;
        idx = twtt_alloc(g_anchor.neighbors[ns].neighbor_rank);
        if (idx < 0) return;
    }
    s_twtt_rr = (uint8_t)((idx + 1) % ANCHOR_MAX_NEIGHBORS);

    /* The ping leaves 1 ms after our own beacon. */
    target = beacon_target + (uint64_t)TWTT_PING_OFFSET_US * UUS_TO_DWT_TIME;
    if (now_sys_ext() + ANCHOR_TX_PROGRAM_DTU > target) return;   /* too late to arm */

    /* R2-5: the ping has to FIT inside our own slot.
     *
     * Our beacon goes out at the slot instant and the ping one
     * millisecond later — the slot is 6.25 ms long, so the ping is well
     * inside it and no other anchor transmits in that window (the slots
     * are 6.25 ms apart).  What must be checked is that the frame does not
     * spill past the end of our slot into the next anchor's, and that the
     * ping is not programmed BEFORE our own beacon (which would overwrite
     * it in the TX buffer).
     *
     * If the slot cannot be determined, the ping is skipped: a lost TWTT
     * sample costs one round, a overwritten beacon costs the whole zone a
     * round. */
    {
        TdmaSlot sl;
        uint64_t dur = (uint64_t)TWTT_TX_DUR_US * UUS_TO_DWT_TIME;
        if (!tdma_slot_get(&sl)) return;
        if (target < sl.start) return;                      /* before our beacon */
        if (target + dur > sl.start + sl.len) return;      /* spills over */
    }

    peer = s_twtt[idx].peer_rank;
    seq  = s_twtt_seq;
    stamp = twtt_stamp(target);

    memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x41; pkt[1] = 0x88;
    pkt[2] = (uint8_t)(g_anchor.seq & 0xFF);
    pkt[3] = 0xCA; pkt[4] = 0xDE;
    pkt[5] = (uint8_t)(peer & 0xFF);
    pkt[6] = (uint8_t)((peer >> 8) & 0xFF);
    pkt[7] = (uint8_t)(g_anchor.rank & 0xFF);
    pkt[8] = (uint8_t)((g_anchor.rank >> 8) & 0xFF);
    pkt[9] = FUNC_ZONE_SYNC_REQ;
    pkt[DL_ZS_SEQ_IDX]     = (uint8_t)(seq & 0xFF);
    pkt[DL_ZS_SEQ_IDX + 1] = (uint8_t)((seq >> 8) & 0xFF);
    pack_40bit_ts(&pkt[DL_ZS_TXTS_IDX], stamp);
    pkt[DL_ZS_REQ_PAD_IDX]     = 0xCC;
    pkt[DL_ZS_REQ_PAD_IDX + 1] = 0xDD;

    if (!twtt_tx_delayed(pkt, FUNC_ZONE_SYNC_REQ_LEN, target)) return;

    s_twtt[idx].req_open    = 1;
    s_twtt[idx].req_seq     = seq;
    s_twtt[idx].req_tx_ts   = stamp & 0xFFFFFFFFFFULL;
    s_twtt[idx].req_sent_ms = now_ms;
    s_twtt[idx].last_ms     = now_ms;
    /* R2-2: the request counter.  Together with n_rsp it is the only
     * honest answer to "is this link really two-way?". */
    s_twtt[idx].n_req++;
    s_twtt[idx].bidir_ok   = twtt_bidir_ok(&s_twtt[idx]);
    s_twtt_seq++;
    g_anchor.seq++;
}

/*============================================================================
 * The answer (B → A): it carries t3 (B's TX), t2 (B's RX) and the echo
 * of t1 (A's TX), so that A can solve the four-instant system.
 *==========================================================================*/
static void twtt_handle_req(const uint8_t *rx, uint32_t len, uint64_t rx_local)
{
    uint8_t  pkt[FUNC_ZONE_SYNC_RSP_LEN];
    uint64_t peer_tx, target, stamp;
    uint16_t dst, src, seq;

    if (len < FUNC_ZONE_SYNC_REQ_LEN) return;
    dst = (uint16_t)rx[5] | ((uint16_t)rx[6] << 8);
    if (dst != g_anchor.rank) return;              /* not for me */
    src = (uint16_t)rx[7] | ((uint16_t)rx[8] << 8);
    if (src == 0 || src == g_anchor.rank) return;  /* self / invalid */
    seq = (uint16_t)rx[DL_ZS_SEQ_IDX]
        | (uint16_t)((uint16_t)rx[DL_ZS_SEQ_IDX + 1] << 8);
    peer_tx = unpack_40bit_ts(&rx[DL_ZS_TXTS_IDX]);
    if (peer_tx == 0) return;

    /* Without the calibrated TX delay the answer could not carry an exact
     * stamp — better no measurement than a wrong one. */
    if (!s_tx_delay_valid) return;

    target = rx_local + (uint64_t)TWTT_RSP_DELAY_US * UUS_TO_DWT_TIME;
    /* The answer has to go out before the listen window ends, and there
     * has to be enough time left to program it. */
    if (s_wake_at_ext != 0 && target + ANCHOR_TX_PROGRAM_DTU > s_wake_at_ext) return;
    if (now_sys_ext() + ANCHOR_TX_PROGRAM_DTU > target) return;

    /* R2-5: the answer must NOT go out inside our own TDMA slot.
     *
     * The answer is scheduled 0.7 ms after the request arrived — at an
     * arbitrary instant of our timeline.  If that instant falls into our
     * own slot, the answer and our own beacon want the same TX buffer and
     * the same delayed-TX register, and the one programmed last wins:
     * the beacon would be overwritten and the anchor would miss its slot
     * for the whole round.
     *
     * The window before our own slot is normally protected by the listen
     * window (it ends ANCHOR_TX_LEAD_DTU before the slot), but that
     * protection is gone in the rounds where no beacon is armed — so the
     * check is made explicitly here. */
    if (tdma_in_own_slot(target, (uint64_t)TWTT_TX_DUR_US * UUS_TO_DWT_TIME)) return;

    stamp = twtt_stamp(target);

    memset(pkt, 0, sizeof(pkt));
    pkt[0] = 0x41; pkt[1] = 0x88;
    pkt[2] = (uint8_t)(g_anchor.seq & 0xFF);
    pkt[3] = 0xCA; pkt[4] = 0xDE;
    pkt[5] = (uint8_t)(g_anchor.rank & 0xFF);
    pkt[6] = (uint8_t)((g_anchor.rank >> 8) & 0xFF);
    pkt[7] = (uint8_t)(src & 0xFF);
    pkt[8] = (uint8_t)((src >> 8) & 0xFF);
    pkt[9] = FUNC_ZONE_SYNC_RSP;
    pkt[DL_ZS_SEQ_IDX]     = (uint8_t)(seq & 0xFF);
    pkt[DL_ZS_SEQ_IDX + 1] = (uint8_t)((seq >> 8) & 0xFF);
    pack_40bit_ts(&pkt[DL_ZS_TXTS_IDX], stamp);                    /* t3 */
    pack_40bit_ts(&pkt[DL_ZS_RXTS_IDX], rx_local & 0xFFFFFFFFFFULL); /* t2 */
    pack_40bit_ts(&pkt[DL_ZS_ECHO_IDX], peer_tx);                  /* t1 */
    pkt[DL_ZS_RSP_PAD_IDX]     = 0xCC;
    pkt[DL_ZS_RSP_PAD_IDX + 1] = 0xDD;

    if (!twtt_tx_delayed(pkt, FUNC_ZONE_SYNC_RSP_LEN, target)) return;
    g_anchor.seq++;
}

/*============================================================================
 * The answer arriving at A: the measurement itself
 *==========================================================================*/
static void twtt_handle_rsp(const uint8_t *rx, uint32_t len, uint64_t rx_local)
{
    uint64_t t1, t2, t3, t4;
    int64_t  nsum, msum, omega_raw, p_raw, p, omega, est, k, tol;
    uint16_t dst, src, seq;
    int idx, ns;
    uint8_t  low_conf;

    if (len < FUNC_ZONE_SYNC_RSP_LEN) return;
    dst = (uint16_t)rx[5] | ((uint16_t)rx[6] << 8);
    if (dst != g_anchor.rank) return;
    src = (uint16_t)rx[7] | ((uint16_t)rx[8] << 8);
    if (src == 0 || src == g_anchor.rank) return;
    seq = (uint16_t)rx[DL_ZS_SEQ_IDX]
        | (uint16_t)((uint16_t)rx[DL_ZS_SEQ_IDX + 1] << 8);

    idx = twtt_find(src);
    if (idx < 0) return;
    if (!s_twtt[idx].req_open) return;
    if (s_twtt[idx].req_seq != seq) return;

    t3 = unpack_40bit_ts(&rx[DL_ZS_TXTS_IDX]);
    t2 = unpack_40bit_ts(&rx[DL_ZS_RXTS_IDX]);
    t1 = unpack_40bit_ts(&rx[DL_ZS_ECHO_IDX]);
    t4 = rx_local & 0xFFFFFFFFFFULL;
    /* The echo has to be MY stamp — otherwise the answer belongs to
     * somebody else's request. */
    if ((s_twtt[idx].req_tx_ts & 0xFFFFFFFFFFULL) != t1) return;

    s_twtt[idx].req_open = 0;

    /* The sums are formed on the RAW 40-bit values: the two counters are
     * free-running and their epochs are unknown, so both results are only
     * known modulo 2^39. */
    nsum = (int64_t)(t2 + t3) - (int64_t)(t1 + t4);
    msum = (int64_t)(t2 + t4) - (int64_t)(t1 + t3);
    omega_raw = nsum / 2;
    p_raw     = msum / 2;

    /* The delay is a length: the representative inside the deployment
     * range is the right one.
     *
     * R4-8: a delay OUTSIDE that range is not a reason to throw the whole
     * exchange away.  The exchange produced two numbers — the phase ω and
     * the delay p — and only the delay is unusable: the phase is a pure
     * clock difference and is still good.  The old code dropped the
     * measurement, which (a) threw away a good phase and (b) — worse —
     * never let the edge accumulate the answers the bidirectional verdict
     * needs, so a link that works but is far away was reported as one-way.
     *
     * So the measurement is kept as LOW-CONFIDENCE: the phase is accepted
     * (resolved by continuity with the PREVIOUS phase of this edge, since
     * the model estimate needs a usable delay), the delay keeps its old
     * value and the status byte says "the last delay was out of range". */
    p = p_raw % TWTT_MOD;
    if (p < 0) p += TWTT_MOD;
    low_conf = (p > (int64_t)TWTT_MAX_DELAY_DTU);

    /* The offset is resolved by continuity with the clock model: the
     * model's offset absorbs the propagation delay, so Ω_est = p − model. */
    ns = find_neighbor_slot_by_rank(src);
    if (ns < 0) {
        s_twtt[idx].n_err++;
        return;
    }
    if (low_conf) {
        /* No usable delay ⇒ no usable model estimate either.  The phase of
         * this edge changes by picoseconds between two measurements, so the
         * PREVIOUS measured phase is the continuity anchor.  Without one
         * there is nothing to anchor to and the measurement is dropped. */
        if (!s_twtt[idx].have) {
            s_twtt[idx].n_err++;
            s_twtt[idx].n_lowconf++;
            return;
        }
        est = (int64_t)s_twtt[idx].offset_dtu;
    } else {
        est = p - (int64_t)g_anchor.neighbors[ns].offset_dtu;
    }

    /* The representative of Ω modulo 2^39 that is closest to the estimate. */
    omega = omega_raw;
    k = (est - omega) / TWTT_MOD;
    omega += k * TWTT_MOD;
    while (omega - est >  (TWTT_MOD / 2)) omega -= TWTT_MOD;
    while (est - omega >  (TWTT_MOD / 2)) omega += TWTT_MOD;

    /* R4-8: during the COLD START the model is still converging, so the
     * tolerance is ten times the normal one — otherwise the very first
     * measurements of an edge are rejected for the very reason the edge
     * needs them.  After three good measurements the tight tolerance
     * applies again. */
    tol = (s_twtt[idx].n_ok < TWTT_COLD_OK)
              ? ((int64_t)TWTT_OFFSET_TOL_DTU * TWTT_COLD_TOL_MULT)
              : (int64_t)TWTT_OFFSET_TOL_DTU;

    if (omega - est >  tol
        || est - omega >  tol
        || omega >  2147483647LL || omega < -2147483648LL) {
        /* The model and the measurement disagree too much — the model is
         * not good enough yet (or the frame is not what it claims to
         * be).  Publish nothing rather than a wrong offset.
         *
         * R2-1: such a measurement is ALSO a model failure in itself, so
         * it counts as a bad residual.  Without that, a model that drifts
         * apart would go unnoticed: it would simply stop producing
         * measurements at all, and the edge would stay "not judged yet"
         * forever.
         *
         * R4-8: during the cold start this judgment is NOT made — the
         * model is not converged, so its disagreement says nothing about
         * the edge's health. */
        s_twtt[idx].n_resid++;
        if (s_twtt[idx].n_ok >= TWTT_COLD_OK) {
            s_twtt[idx].resid_bad++;
            s_twtt[idx].resid_dtu = (est > omega) ? (int32_t)TWTT_OFFSET_TOL_DTU
                                                  : -(int32_t)TWTT_OFFSET_TOL_DTU;
            if (s_twtt[idx].resid_bad >= 3u && s_twtt[idx].n_ok >= 3u) {
                s_twtt[idx].ref_ok = TWTT_REF_BAD;
            }
        }
        s_twtt[idx].n_err++;
        return;
    }

    s_twtt[idx].have       = 1;
    s_twtt[idx].offset_dtu = (int32_t)omega;
    /* R4-8: a low-confidence measurement keeps the PREVIOUS delay — it does
     * not overwrite it with an unusable one. */
    if (!low_conf) {
        s_twtt[idx].delay_dtu = (uint16_t)p;
        s_twtt[idx].delay_valid = 1u;
    }
    s_twtt[idx].low_conf   = low_conf ? 1u : 0u;
    if (low_conf) s_twtt[idx].n_lowconf++;
    s_twtt[idx].n_ok++;
    s_twtt[idx].last_ms    = HAL_GetTick();
    /* R4-2: the age of the published measurement counts from HERE, not from
     * the last ping. */
    s_twtt[idx].meas_ms    = s_twtt[idx].last_ms;
    /* R2-2: the answer counter. */
    s_twtt[idx].n_rsp++;
    s_twtt[idx].bidir_ok   = twtt_bidir_ok(&s_twtt[idx]);
    s_twtt_pub = (int8_t)idx;

    /* ── R2-1: the residual between the model and the measurement ────────
     *
     * The clock model of an edge fits  offset_dtu = rx_local − factor·tx,
     * and the propagation delay is not known to it — so the offset it ends
     * up with is  p − δ  (the one-way delay MINUS the clock phase).  The
     * TWTT knows both separately, so the delay the model IMPLIES is
     *
     *      p_model = offset_dtu + ω          (ω = the peer's clock − mine)
     *
     * and the residual  r = p_model − p_twtt  is zero as long as the two
     * agree.  A residual that stays out of bounds means the model on this
     * edge has DRIFTED: the edge can no longer carry the zone's clock.
     *
     * WHAT THE RESIDUAL REALLY MEASURES: Ω is only known modulo 2^39
     * (17.2 s), so the representative is picked with the model as the
     * tie-breaker — ω is the representative closest to (p − offset).  The
     * residual is therefore the SIZE of that correction: zero means the
     * model already predicted the measurement exactly, and a large one
     * means the model was that far off.  The acceptance tolerance
     * (TWTT_OFFSET_TOL_DTU = 200000 DTU = 3.1 ms) is the outer bound of
     * the correction; the residual tolerance (TWTT_RESID_TOL_DTU = 4260
     * DTU = 20 m of path) is the inner one — a model that needs more than
     * 20 m of correction is broken, and one that needs less is fine.
     *
     * The verdict needs three samples before it is allowed to condemn an
     * edge, and it never condemns one that has not been measured at all
     * (n_ok < 3). */
    if (!low_conf) {
        int64_t p_model = (int64_t)g_anchor.neighbors[ns].offset_dtu + omega;
        int64_t r       = p_model - p;
        if (r >  2147483647LL) r =  2147483647LL;
        if (r < -2147483648LL) r = -2147483648LL;
        s_twtt[idx].resid_dtu = (int32_t)r;
        s_twtt[idx].n_resid++;
        /* R4-8: during the cold start the residual is computed and
         * published (so the operator can watch it converge) but it is NOT
         * counted as bad — the model is not converged yet, so its
         * disagreement is not evidence of anything. */
        if (r >  (int64_t)TWTT_RESID_TOL_DTU
         || r < -(int64_t)TWTT_RESID_TOL_DTU) {
            if (s_twtt[idx].n_ok >= TWTT_COLD_OK) {
                s_twtt[idx].resid_bad++;
            }
        }
        if (s_twtt[idx].resid_bad >= 3u && s_twtt[idx].n_ok >= 3u) {
            s_twtt[idx].ref_ok = TWTT_REF_BAD;
        } else if (s_twtt[idx].n_resid >= 3u
                && s_twtt[idx].resid_bad == 0u) {
            s_twtt[idx].ref_ok = TWTT_REF_OK;
        }
    }
}

/*============================================================================
 * Publishing: the beacon carries the most recent edge, so the gateway
 * can collect the per-edge table without asking every anchor.
 *==========================================================================*/
static void twtt_publish_into(uint8_t *pkt)
{
    const TwttEdge *e;
    uint32_t off;
    uint16_t dly;
    uint32_t n_rsp, n_req;
    uint8_t  stat;

    if (s_twtt_pub < 0 || s_twtt_pub >= ANCHOR_MAX_NEIGHBORS) return;
    e = &s_twtt[s_twtt_pub];
    if (!e->used || !e->have) return;

    off = (uint32_t)e->offset_dtu;
    /* R4-8: a delay that was never measured (or is out of range) is
     * published as the saturated value, and the status byte says so — the
     * host must not read 0xFFFF as 65535 DTU of path. */
    dly = e->delay_valid ? e->delay_dtu : 0xFFFFu;

    pkt[DL_TS_TWTT_PEER_IDX]     = (uint8_t)(e->peer_rank & 0xFF);
    pkt[DL_TS_TWTT_PEER_IDX + 1] = (uint8_t)((e->peer_rank >> 8) & 0xFF);
    pkt[DL_TS_TWTT_OFFSET_IDX]     = (uint8_t)(off & 0xFF);
    pkt[DL_TS_TWTT_OFFSET_IDX + 1] = (uint8_t)((off >> 8) & 0xFF);
    pkt[DL_TS_TWTT_OFFSET_IDX + 2] = (uint8_t)((off >> 16) & 0xFF);
    pkt[DL_TS_TWTT_OFFSET_IDX + 3] = (uint8_t)((off >> 24) & 0xFF);
    pkt[DL_TS_TWTT_DELAY_IDX]     = (uint8_t)(dly & 0xFF);
    pkt[DL_TS_TWTT_DELAY_IDX + 1] = (uint8_t)((dly >> 8) & 0xFF);

    /* R2-2: the request/answer counters of this edge.  They are the
     * evidence that the link is really two-way — the presence bitmap only
     * says "I heard it".  The counters saturate at 255: the host only needs
     * to know whether the link answered a few times and how often. */
    n_rsp = (e->n_rsp > 255u) ? 255u : e->n_rsp;
    n_req = (e->n_req > 255u) ? 255u : e->n_req;
    pkt[DL_TS_TWTT_NRSP_IDX] = (uint8_t)n_rsp;
    pkt[DL_TS_TWTT_NREQ_IDX] = (uint8_t)n_req;

    /* R4-8: the status byte.  Two things the flags cannot express:
     *   · the last exchange measured a delay OUTSIDE the publishable
     *     range — the phase is still good, the delay is not;
     *   · the edge is still in its COLD START — fewer than three good
     *     measurements, so the model on this edge has not been judged and
     *     the residual must not be read as a verdict.
     * Both are facts about the measurement, not about the model, which is
     * why they get their own byte instead of another flag. */
    stat = 0u;
    if (e->low_conf || !e->delay_valid) {
        stat |= (uint8_t)DL_TS_TWTT_STAT_DELAY_RANGE;
    }
    if (e->n_ok < TWTT_COLD_OK) {
        stat |= (uint8_t)DL_TS_TWTT_STAT_COLDSTART;
    }
    pkt[DL_TS_TWTT_STAT_IDX] = stat;

    /* R4-2: the age of the measurement.
     *
     * The published edge is the one measured MOST RECENTLY, and the anchor
     * rotates through its neighbours — so the published measurement is not
     * necessarily fresh, and a peer that stopped answering keeps its last
     * measurement published for ever.  The receiver has to be able to see
     * that, so the age goes into the frame.
     *
     * It is measured from the moment the measurement was taken (e->meas_ms),
     * not from the moment it was published — otherwise the field would say
     * "0 ms" for a measurement that is ten seconds old, which is exactly the
     * lie this field exists to prevent. */
    {
        uint32_t age_ms = HAL_GetTick() - e->meas_ms;
        if (age_ms > 65535u) age_ms = 65535u;
        pkt[DL_TS_TWTT_AGE_IDX]     = (uint8_t)(age_ms & 0xFF);
        pkt[DL_TS_TWTT_AGE_IDX + 1] = (uint8_t)((age_ms >> 8) & 0xFF);
    }

    pkt[DL_TS_FLAGS_IDX] |= DL_TS_FLAG_TWTT_VALID;
    /* R2-1: the flag that tells the host the clock model on this edge has
     * drifted.  Only the BAD verdict is published: "not yet judged" and
     * "judged good" look the same on the wire, and the host tells them
     * apart by the counters (a verdict needs three answers). */
    if (e->ref_ok == TWTT_REF_BAD) pkt[DL_TS_FLAGS_IDX] |= DL_TS_FLAG_TWTT_REF_BAD;
}

/*============================================================================
 * R2-2 / R2-3: the TWTT diagnostic and the reference CANDIDATE table.
 *
 * Called once a second from the main loop.  It prints one line per edge
 * (the counters and the verdict) and one line with the candidate the
 * anchor WOULD switch to — in SHADOW MODE: nothing is switched, because a
 * unilateral switch would put this anchor on a different time axis than
 * the rest of the zone.  The operator compares "建议" with "实际" for a
 * day before the switch is allowed to move.
 *==========================================================================*/
static uint32_t twtt_edge_score(const TwttEdge *e)
{
    uint32_t s = 0;
    if (!e->have) return 0;
    /* A drifted model is worthless — it must never be suggested. */
    if (e->ref_ok == TWTT_REF_BAD) return 0;
    s += 1000u;                                 /* a usable measurement      */
    if (e->ref_ok == TWTT_REF_OK) s += 1000u;   /* the model agrees with it  */
    if (e->bidir_ok) s += 500u;                 /* the link really answers   */
    s += (e->n_rsp > 255u) ? 255u : e->n_rsp;   /* the tie-breaker           */
    return s;
}

static void twtt_diag_tick(void)
{
    int i;
    int best = -1;
    uint32_t best_score = 0;
    int cur_idx = -1;
    uint32_t cur_score = 0;
    int32_t cur_phase = 0;
    uint16_t cur_rank = g_anchor.zone_ref_rank;

    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        TwttEdge *e = &s_twtt[i];
        if (!e->used) continue;
        s_twtt_cand[i].peer_rank = e->peer_rank;
        s_twtt_cand[i].have      = e->have;
        s_twtt_cand[i].ref_ok    = e->ref_ok;
        s_twtt_cand[i].bidir_ok  = e->bidir_ok;
        s_twtt_cand[i].score     = twtt_edge_score(e);
        s_twtt_cand[i].is_current =
            ((cur_rank != 0xFFFFu && e->peer_rank == cur_rank) ? 1 : 0);
        if (s_twtt_cand[i].is_current) {
            cur_idx   = i;
            cur_score = s_twtt_cand[i].score;
            cur_phase = e->offset_dtu;
        }
        if (best < 0 || s_twtt_cand[i].score > best_score) {
            best      = i;
            best_score = s_twtt_cand[i].score;
        }
        { char dbg[160];
          sprintf(dbg, "TWTT E R%u req=%lu rsp=%lu ok=%lu err=%lu lc=%lu "
                       "resid=%ld bad=%lu ref=%u bidir=%u\r\n",
                  (unsigned)e->peer_rank,
                  (unsigned long)e->n_req, (unsigned long)e->n_rsp,
                  (unsigned long)e->n_ok, (unsigned long)e->n_err,
                  (unsigned long)e->n_lowconf,
                  (long)e->resid_dtu, (unsigned long)e->resid_bad,
                  (unsigned)e->ref_ok, (unsigned)e->bidir_ok);
          DBG_PRINT(dbg); }
    }

    /* The phase a switch would have to apply: the difference between the
     * candidate's clock phase and the current reference's, both measured
     * by the TWTT — a PURE phase, kept in its own field. */
    if (best >= 0 && cur_idx >= 0 && best != cur_idx) {
        s_twtt_phase_corr       = s_twtt[best].offset_dtu - cur_phase;
        s_twtt_phase_corr_valid = 1;
        s_twtt_cand[best].phase_corr_dtu = s_twtt_phase_corr;
    } else {
        s_twtt_phase_corr       = 0;
        s_twtt_phase_corr_valid = 0;
        if (best >= 0) s_twtt_cand[best].phase_corr_dtu = 0;
    }

    { char dbg[160];
      sprintf(dbg, "TWTT_CAND(shadow) cur=R%u sug=R%u cur_sc=%lu sug_sc=%lu "
                   "phase_corr=%ld\r\n",
              (cur_idx >= 0) ? (unsigned)s_twtt[cur_idx].peer_rank : 0u,
              (best  >= 0) ? (unsigned)s_twtt[best].peer_rank  : 0u,
              (unsigned long)cur_score, (unsigned long)best_score,
              (long)(s_twtt_phase_corr_valid ? s_twtt_phase_corr : 0));
      DBG_PRINT(dbg); }
}

static void anchor_process_rx(uint8_t *rx_buf, uint32_t frame_len)
{
    uint16_t src = (uint16_t)rx_buf[7] | ((uint16_t)rx_buf[8] << 8);
    uint8_t  func = rx_buf[9];
    /* P1-1: the RX latch, sampled BEFORE the buffer is parsed — the TWTT
     * answer has to carry the instant the request arrived, and the parsing
     * must not eat into it. */
    uint64_t rx_local = rx_ts_ext();

    /* OTA frames take priority and abort normal RX */
    if (func == FUNC_OTA_DATA && frame_len >= GW_HDR_LEN + 4) {
        gw_ota_handle_data(rx_buf, frame_len, g_anchor.rank);
        return;
    }
    if (func == FUNC_OTA_END)  { gw_ota_finish(g_anchor.rank); return; }
    if (func == FUNC_OTA_ABORT) { g_anchor.rank == 0 ? (void)0 : (void)0; /* stub */
                                  gw_ota_abort(); return; }
    if (func == FUNC_PREP_CMD && src == GW_MASTER_ADDR) {
        g_anchor.rank == 0 ? (void)0 : (void)0;
        return;
    }

    /* NETWORK_START from Gateway (rank 0) — variable length (roster), bypass
     * anchor_rx_timesync() length check (DL_TIMESYNC_MIN_LEN). */
    if (func == FUNC_NETWORK_START && src == GW_MASTER_ADDR) {
        anchor_handle_network_start(rx_buf, frame_len);
        /* Only the anchors the operator picked answer: the gateway counts
         * the answers to report who is still missing, so an anchor that was
         * never asked for must not show up there. */
        if (s_roster_member) anchor_send_network_ack();
        return;
    }

    if (func == FUNC_DOWNLINK_BEACON) {
        anchor_rx_timesync(rx_buf, frame_len);
        return;
    }

    /* P1-1: the TWTT request (a peer wants our clock) and the answer to
     * our own request. */
    if (func == FUNC_ZONE_SYNC_REQ) {
        twtt_handle_req(rx_buf, frame_len, rx_local);
        return;
    }
    if (func == FUNC_ZONE_SYNC_RSP) {
        twtt_handle_rsp(rx_buf, frame_len, rx_local);
        return;
    }

    /* DS-TWR correction from the Root (unicast to one child) */
    if (func == FUNC_TWR_CORR) {
        anchor_handle_twr_corr(rx_buf, frame_len);
        return;
    }

    if (func == FUNC_FIND_REQ) {
        uint16_t dst = (uint16_t)rx_buf[5] | ((uint16_t)rx_buf[6] << 8);
        if (dst != 0xFFFF && dst != g_anchor.rank) return;
        uint8_t on_off = rx_buf[GW_HDR_LEN];
        /* Trigger 3-second rapid flicker (50ms interval) when on_off=1 */
        if (on_off) {
            s_find_blink_until_ms = HAL_GetTick() + 3000;
            s_find_blink_next_ms  = HAL_GetTick() + 50;
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
        } else {
            s_find_blink_until_ms = 0;
            s_find_blink_next_ms  = 0;
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
        }

        uint8_t ack[13];
        ack[0] = 0x41; ack[1] = 0x88; ack[2] = 0;
        ack[3] = 0xCA; ack[4] = 0xDE;
        ack[5] = (uint8_t)(src & 0xFF); ack[6] = (uint8_t)(src >> 8);
        ack[7] = (uint8_t)(g_anchor.rank & 0xFF);
        ack[8] = (uint8_t)(g_anchor.rank >> 8);
        ack[9] = FUNC_FIND_ACK;
        ack[10] = on_off;
        ack[11] = 0xCC; ack[12] = 0xDD;

        port_DisableEXT_IRQ();
        dwt_forcetrxoff();
        dwt_writetxdata(sizeof(ack), ack, 0);
        dwt_writetxfctrl(sizeof(ack), 0, 0);
        dwt_starttx(DWT_START_TX_IMMEDIATE);
        { uint32_t dl = HAL_GetTick() + 10u;
          while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK))
            { if (HAL_GetTick() > dl) break; } }
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
        port_EnableEXT_IRQ();
        { char dbg[24]; sprintf(dbg, "FIND_ACK TX\r\n"); DBG_PRINT(dbg); }
        return;
    }

    if (func == FUNC_COORD_WRITE) {
        uint16_t dst = (uint16_t)rx_buf[5] | ((uint16_t)rx_buf[6] << 8);
        if (dst != 0xFFFF && dst != g_anchor.rank) return;
        anchor_handle_coord_write(src,
                                  &rx_buf[GW_HDR_LEN],
                                  frame_len - GW_HDR_LEN);
        return;
    }

    /* P1-2: read the coordinate back from the anchor. */
    if (func == FUNC_COORD_READ) {
        uint16_t dst = (uint16_t)rx_buf[5] | ((uint16_t)rx_buf[6] << 8);
        if (dst != 0xFFFF && dst != g_anchor.rank) return;
        anchor_handle_coord_read(src);
        return;
    }

    /* Unknown func — only reached if none of above matched */
    {
        char dbg[24];
        sprintf(dbg, "ARX_FUNC[R=%03u]f=0x%02X\r\n",
            g_anchor.rank, func);
        DBG_PRINT(dbg);
    }
}

/*============================================================================
 * Single unified anchor loop (BD8NCF — no master/slave distinction)
 *============================================================================*/
static void anchor_loop(void)
{
    uint32_t status;
    uint32_t frame_len;
    uint8_t  rx_buf[128];
    static uint32_t s_rx_err_ctr;
    static uint32_t s_rx_ok_ctr;
    static uint32_t s_rx_ignored_ctr;
    static uint32_t s_last_rtc_print_ms;

    /* Clock measurement complete — entering normal loop */
    {
        char dbg[48];
        sprintf(dbg, "CLK DONE\r\n");
        DBG_PRINT(dbg);
    }

    while (1) {
        uint32_t now_ms = HAL_GetTick();

        /* ── RTC clock accuracy check every 10s ──────────────────────────── */
        if ((int32_t)(now_ms - s_last_rtc_print_ms) >= 10000) {
            s_last_rtc_print_ms += 10000;
            uint32_t tr = RTC->TR;
            uint32_t dr = RTC->DR;
            uint8_t hour   = (uint8_t)((tr & (RTC_TR_HT | RTC_TR_HU)) >> RTC_TR_HU_Pos);
            uint8_t minute = (uint8_t)((tr & (RTC_TR_MNT | RTC_TR_MNU)) >> RTC_TR_MNU_Pos);
            uint8_t second = (uint8_t)((tr & (RTC_TR_ST | RTC_TR_SU)) >> RTC_TR_SU_Pos);
            uint8_t year   = (uint8_t)((dr & (RTC_DR_YT | RTC_DR_YU)) >> RTC_DR_YU_Pos);
            uint8_t month  = (uint8_t)((dr & (RTC_DR_MT | RTC_DR_MU)) >> RTC_DR_MU_Pos);
            uint8_t day    = (uint8_t)((dr & (RTC_DR_DT | RTC_DR_DU)) >> RTC_DR_DU_Pos);
            char dbg[48];
            sprintf(dbg, "RTC %02x:%02x:%02x 20%02x/%02x/%02x\r\n",
                    hour, minute, second, year, month, day);
            DBG_PRINT(dbg);
        }

        /* FIND LED flicker: 3s rapid blink (50ms interval) then OFF */
        if (s_find_blink_until_ms != 0) {
            if ((int32_t)(now_ms - s_find_blink_until_ms) >= 0) {
                s_find_blink_until_ms = 0;
                HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
            } else if ((int32_t)(now_ms - s_find_blink_next_ms) >= 0) {
                s_find_blink_next_ms += 50;
                HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
            }
        }

        /* ── Hierarchical state machine (manual: triggered by NETWORK_START) ─────── */
        /* ── Run state (M3) ────────────────────────────────────────────────
         * There is no hierarchy any more, so there is no state machine: an
         * anchor is either configured (on the zone's grid) or not.  The
         * configuration comes from the gateway's NETWORK_START and is
         * replaced by the next one. */
        if (g_anchor.run_state == STATE_IDLE && s_net_state == NET_RUNNING) {
            g_anchor.run_state = STATE_SYNC;
        }

        /* ── TX: only in NET_RUNNING state ─────────────────────────────────
         * P0-3: the slot instant is computed on the DW3000 SYS_TIME axis
         * (the same axis the delayed TX is programmed on), so the gate and
         * the radio can no longer disagree. */
        uint64_t tx_target = 0;
        uint16_t tx_cycle  = 0;
        bool     tx_armed  = false;
        if (s_net_state == NET_RUNNING
            && g_anchor.run_state == STATE_SYNC
            && !gw_ota_is_active()
            && tdma_may_tx(&tx_target, &tx_cycle)) {
            tx_armed = true;
        }

        /* ── Reference bootstrap beacon (P0-3) ──────────────────────────────
         * The zone reference's FIRST beacon defines the cycle origin of the
         * zone: every member schedules its own slot against that instant
         * (s_zone_grid_base).  Without a bootstrap the reference would have
         * no grid instant to schedule against — tdma_grid_target() returns
         * false while the base is zero — so it would never transmit at all
         * and the whole zone would stay silent.
         * The bootstrap goes out immediately; the first grid beacon follows
         * one period later. */
        if (s_net_state == NET_RUNNING && am_zone_ref()
            && s_zone_grid_base == 0 && !gw_ota_is_active()) {
            anchor_tx_timesync(0, 0);
        }

        /* ── Discovery beacon ──────────────────────────────────────────────
         * Keeps the anchor visible to the gateway/host so the operator can
         * select it (or another anchor) as Root.
         * P2-4: while the network is running the discovery frame is kept as a
         * LOW RATE heartbeat (2 s) — otherwise the anchor would vanish from
         * the host list as soon as it joined the network, because the 0xEE
         * beacon alone does not reach the gateway's device table on every
         * network.
         *
         * It is skipped when a grid transmission is armed: the immediate TX
         * of the discovery frame would push the delayed grid beacon past its
         * instant and cost the anchor a whole TDMA cycle. */
        if (!gw_ota_is_active() && !tx_armed) {
            static uint32_t s_discovery_ms = 0;
            uint32_t dnow = HAL_GetTick();
            uint32_t dperiod = (s_net_state == NET_IDLE)
                             ? NET_DISCOVERY_PERIOD_MS
                             : NET_RUNNING_DISCOVERY_MS;
            if (s_discovery_ms == 0 || (dnow - s_discovery_ms) >= dperiod) {
                s_discovery_ms = dnow;
                anchor_tx_discovery();
            }
        }

        /* Phase 2: listen window — grid-locked (P0-3).
         *
         * When a slot instant is armed, the window ends exactly at that
         * instant (minus the lead time) so the delayed TX fires on the grid
         * and the anchor is listening for the WHOLE cycle in between.  The
         * window length is therefore the cycle length minus our own slot, not
         * a fixed constant — the Root's beacon always falls inside it. */
        dwt_forcetrxoff();
        dwt_rxenable(DWT_START_RX_IMMEDIATE);

        uint64_t wake_at = now_sys_ext()
                         + (uint64_t)ANCHOR_RX_POLL_MS * 1000u * UUS_TO_DWT_TIME;
        if (tx_armed && tx_target > ANCHOR_TX_LEAD_DTU) {
            uint64_t t = tx_target - ANCHOR_TX_LEAD_DTU;
            if (t < wake_at) wake_at = t;
        } else if (!tx_armed && s_last_tx_target != 0) {
            /* No slot for this cycle — keep listening until the next grid
             * instant so we do not leave a hole in the cycle.  The cycle
             * length is the ACTUAL grid period of this anchor's clock
             * domain (see s_grid_period), not the nominal one. */
            uint64_t period = s_grid_period ? s_grid_period
                           : (uint64_t)DL_TIMESYNC_PERIOD_UUS * UUS_TO_DWT_TIME;
            uint64_t t = s_last_tx_target + period;
            if (t > ANCHOR_TX_LEAD_DTU && (t - ANCHOR_TX_LEAD_DTU) < wake_at) {
                wake_at = t - ANCHOR_TX_LEAD_DTU;
            }
        }

        /* P1-1: the TWTT answer has to go out before this window ends —
         * the next beacon's TX would overwrite a frame that is still
         * waiting in the TX buffer. */
        s_wake_at_ext = wake_at;

        while (now_sys_ext() < wake_at) {
            Sleep(1);
            status = dwt_read32bitreg(SYS_STATUS_ID);
            if (status & SYS_STATUS_ALL_RX_ERR) {
                s_rx_err_ctr++;
                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                continue;
            }
            if (!(status & SYS_STATUS_RXFCG_BIT_MASK)) continue;
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
            frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
            if (frame_len == 0 || frame_len > sizeof(rx_buf)) {
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                continue;
            }
            dwt_readrxdata(rx_buf, frame_len, 0);
            /* Dispatch by function code.
             * NOTE: 0xEE frames additionally require the full TimeSync header
             * pattern (dst=0xFFFF broadcast).  All other function codes are
             * dispatched purely by func byte — keep this switch exhaustive so
             * new protocols are not silently dropped. */
            {
                uint8_t func = rx_buf[9];
                int handled = 0;
                switch (func) {
                    case FUNC_DOWNLINK_BEACON:
                        handled = match_header(rx_buf, match_timesync, 10, 1, 0, 1);
                        break;
                    case FUNC_NETWORK_START:   /* GW → anchors: manual net formation */
                        handled = match_header(rx_buf, match_network_start, 10, 1, 0, 1);
                        break;
                    case FUNC_TWR_CORR:        /* ref → child: path correction */
                        handled = match_header(rx_buf, match_twr_corr, 10, 1, 1, 1);
                        break;
                    case FUNC_FIND_REQ:
                    case FUNC_COORD_WRITE:
                    case FUNC_OTA_DATA:
                    case FUNC_OTA_END:
                    case FUNC_OTA_ABORT:
                    case FUNC_ZONE_SYNC_REQ:   /* P1-1: TWTT request */
                    case FUNC_ZONE_SYNC_RSP:   /* P1-1: TWTT answer  */
                        handled = 1;
                        break;
                    default:
                        break;
                }
                if (handled) {
                    s_rx_ok_ctr++;
                    anchor_process_rx(rx_buf, frame_len);
                } else {
                    s_rx_ignored_ctr++;
                }
            }
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
        }

        /* ── Grid-locked transmission ──────────────────────────────────────
         * The delayed TX is armed for the exact grid instant computed above.
         * If we woke up too late to arm it in time, the instant is dropped
         * (the anchor simply misses this cycle) — sending a beacon at the
         * wrong instant would poison the TDOA of every other anchor in this
         * cycle, so silence is strictly better than a late beacon. */
        if (tx_armed) {
            uint64_t now = now_sys_ext();
            if (now + ANCHOR_TX_LEAD_DTU < tx_target) {
                /* not yet due — wait for the instant (should not happen:
                 * the listen window ends at tx_target - LEAD) */
                while (now_sys_ext() + ANCHOR_TX_LEAD_DTU < tx_target) { Sleep(1); }
                now = now_sys_ext();
            }
            /* Arm the delayed TX if there is still time to program it.
             *
             * The criterion is the PROGRAMMING margin (~300 µs), not the
             * lead: the lead only decides when the listen window ends, and
             * the wake-up overshoots that point by up to one Sleep(1) tick.
             * Testing "now + LEAD <= target" instead put the check exactly
             * on the wake-up boundary, so the anchor rejected every grid
             * beacon it was supposed to send and the whole TDMA stayed
             * silent.  With the 4 ms lead the wake-up still leaves ≥ 3 ms
             * of slack, so the beacon goes out on the grid every round. */
            if (now + ANCHOR_TX_PROGRAM_DTU <= tx_target) {
                anchor_tx_timesync(tx_target, tx_cycle);
                /* DS-TWR: the Root ships the measured path correction to one
                 * child per cycle.  We are in slot 0 right now, so the extra
                 * frame stays inside our own slot window and cannot collide
                 * with a child's beacon. */
                anchor_twr_corr_poll();
                /* P1-1: the TWTT ping goes out 1 ms after our own beacon.
                 * It is a DELAYED TX, so the stamp it carries is exact.
                 * The RX is off while it waits — no beacon falls in that
                 * window (the slots are 6.25 ms apart and we are 1 ms
                 * behind our own), and the answer that comes back is
                 * handled in the next listen window. */
                twtt_ping_round(tx_target);
            } else {
                { char dbg[48]; sprintf(dbg, "TX_SKIP late cycle=%u\r\n",
                    (unsigned)tx_cycle); DBG_PRINT(dbg); }
            }
        }

#ifndef GATEWAY_ROLE
        if (gw_ota_poll()) {
            /* OTA timed out — resume ranging */
        }
#endif

        /* SYNC summary: every 20 frames (~1 s at 20Hz) */
        static uint32_t s_sync_ctr;
        if (++s_sync_ctr >= 20) {
            s_sync_ctr = 0;

            /* Anchor state diagnostic: run_state, role, my_slot, num_neighbors */
            { char dbg[64];
              int n_neigh = 0;
              int ni;
              for (ni = 0; ni < ANCHOR_MAX_NEIGHBORS; ni++) {
                  if (g_anchor.neighbors[ni].initialized) n_neigh++;
              }
              sprintf(dbg, "A_STATE R=%u st=%u role=%u sl=%u n_neigh=%d "
                           "zone=%u ref=R%u q=%u have_ref=%u\r\n",
                  (unsigned)g_anchor.rank,
                  (unsigned)g_anchor.run_state,
                  (unsigned)(am_zone_ref() ? 0 : 1),
                  (unsigned)g_anchor.my_slot_idx,
                  n_neigh,
                  (unsigned)g_anchor.zone_id,
                  (unsigned)g_anchor.zone_ref_rank,
                  (unsigned)g_anchor.zone_link_quality,
                  g_tdma_ref.have_ref ? 1 : 0);
              DBG_PRINT(dbg);
            }

            /* R2-2 / R2-3: the TWTT edge table and the reference candidate
             * (shadow mode — nothing is switched). */
            twtt_diag_tick();

            int i;
            static uint32_t s_prev_upd[ANCHOR_MAX_NEIGHBORS];
            static uint32_t s_prev_heard[ANCHOR_MAX_NEIGHBORS];
            for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
                if (!g_anchor.neighbors[i].initialized) continue;
                const AnchorClockSync *s = &g_anchor.neighbors[i];
                uint32_t now_ms = HAL_GetTick();
                uint32_t elapsed_ms = (g_anchor.last_heard_ms[i] == 0)
                    ? 0 : (now_ms - g_anchor.last_heard_ms[i]);
                /* Loss over the last summary interval: how many beacons we
                 * should have heard vs. how many the filter actually used.
                 * (The old code compared the CUMULATIVE update_count with a
                 * per-interval expectation — always a bogus number.) */
                uint32_t d_upd = (s->update_count >= s_prev_upd[i])
                              ? (s->update_count - s_prev_upd[i]) : 0;
                uint32_t d_ms  = (now_ms >= s_prev_heard[i])
                              ? (now_ms - s_prev_heard[i]) : 0;
                uint32_t expected = (d_ms / DL_TIMESYNC_PERIOD_MS) + 1;
                uint32_t loss = (expected > d_upd) ? (expected - d_upd) : 0;
                uint32_t loss_pct = (expected > 0) ? (loss * 100u / expected) : 0;
                s_prev_upd[i]   = s->update_count;
                s_prev_heard[i] = now_ms;
                double factor_ppm = (s->factor - 1.0) * 1e6;
                char line[160];
                sprintf(line, "SYNC[R=%u,Z=%u→R=%u] F=%.10f(%.3fppm) Q=%03u%% upd=%05lu elaps=%05lums loss=%lu/%lu(%u%%) rx=%lu/%lu frz=%lu dly=%lu out=%lu\r\n",
                    (unsigned)g_anchor.rank,
                    (unsigned)g_anchor.zone_id,
                    g_anchor.neighbors[i].neighbor_rank,
                    s->factor,
                    (double)factor_ppm,
                    (unsigned int)(s->quality * 100),
                    (unsigned long)s->update_count,
                    (unsigned long)elapsed_ms,
                    (unsigned long)loss,
                    (unsigned long)expected,
                    (unsigned)loss_pct,
                    (unsigned long)s->rx_ok,
                    (unsigned long)s->rx_total,
                    (unsigned long)s->freeze_count,
                    (unsigned long)s->dly_fail_count,
                    (unsigned long)s->outlier_count);
                DBG_PRINT(line);

                /* F: the grid residual of this neighbour (Root side only) —
                 * how far its beacon really landed from the grid instant the
                 * Tag assumes.  This is the direct evidence for "is the slot
                 * order / the rate difference the cause of the centroid
                 * error?".  The neighbour's slot index is in the TABLE line
                 * that is printed whenever the slot table changes. */
                if (s_gr_valid[i]
                    && (HAL_GetTick() - s_gr_last_ms[i]) < 1000u) {
                    char gl[80];
                    sprintf(gl, "GR,%u,%.1f,%lu,%u\r\n",
                            (unsigned)s->neighbor_rank,
                            (double)s_gr_resid[i] * CM_PER_DTU_F,
                            (unsigned long)s->update_count,
                            (unsigned int)(s->quality * 100.0f));
                    DBG_PRINT(gl);
                }
            }

            /* P1-1: the TWTT edges — the clock phase and the one-way delay
             * of every edge we have measured.  This is the raw material of
             * the zone's time axis (P2) and of the per-link ranging
             * residual (P1-3). */
            {
                int ti;
                for (ti = 0; ti < ANCHOR_MAX_NEIGHBORS; ti++) {
                    char tl[112];
                    if (!s_twtt[ti].used) continue;
                    sprintf(tl, "TWTT[R=%u>R=%u] off=%lddtu(%.2fns) p=%udtu(%.2fm) "
                                "ok=%lu err=%lu\r\n",
                            (unsigned)g_anchor.rank,
                            (unsigned)s_twtt[ti].peer_rank,
                            (long)s_twtt[ti].offset_dtu,
                            (double)s_twtt[ti].offset_dtu * 0.015649,
                            (unsigned)s_twtt[ti].delay_dtu,
                            (double)s_twtt[ti].delay_dtu * CM_PER_DTU_F / 100.0,
                            (unsigned long)s_twtt[ti].n_ok,
                            (unsigned long)s_twtt[ti].n_err);
                    DBG_PRINT(tl);
                }
            }
        }

        /* RX summary: every 1000 frames (~50 s at 20Hz) */
        static uint32_t s_rx_ctr;
        if (++s_rx_ctr >= 1000) {
            s_rx_ctr = 0;
            char line2[64];
            sprintf(line2, "RX  err=%lu ign=%lu ok=%lu\r\n",
                (unsigned long)s_rx_err_ctr,
                (unsigned long)s_rx_ignored_ctr,
                (unsigned long)s_rx_ok_ctr);
            DBG_PRINT(line2);
        }
    }
}

/* Stub: AT+RATE command from gateway — not implemented in Phase 1.1
 * (fixed 50 ms round via DL_TIMESYNC_PERIOD_MS; one cycle = 2 rounds
 *  = 100 ms). */
void dl_set_beacon_interval(uint16_t ms)
{
    (void)ms;
}

/*============================================================================
 * Anchor init — one-time setup before anchor_loop()
 *============================================================================*/
static int anchor_init(void)
{
    uint32_t uid32 = compute_uid32();
    g_anchor.rank = compute_rank_from_uid();  /* CRC16 over the full 96-bit UID */
    g_anchor.my_eui64 = (uint64_t)uid32;
    g_anchor.seq = 0;
    g_anchor.tx_count = 0;
    g_anchor.rx_count = 0;
    g_anchor.prev_tx_ts = 0;
    g_anchor.prev_tx_ts_ext = 0;
    g_anchor.prev_scheduled_tx = 0;

    /* Zone mesh (M2): an anchor that has not been given a zone yet belongs
     * to none, and it has no clock reference edge.  The gateway assigns both
     * in NETWORK_START. */
    g_anchor.zone_id = DL_ZONE_ID_NONE;
    g_anchor.zone_role = DL_ZONE_ROLE_MEMBER;
    g_anchor.zone_ref_rank = 0xFFFFu;
    g_anchor.zone_link_quality = 0;
    g_anchor.zone_time_base = 0;
    g_anchor.zone_time_base_valid = 0;
    g_anchor.zone_ref_ts = 0;
    g_anchor.zone_ref_ts_valid = 0;
    {
        int zi;
        for (zi = 0; zi < DL_ZONE_MAX_MEMBERS; zi++) s_zone_slot_table[zi] = 0xFFFFu;
        s_zone_slot_n = 0;
        for (zi = 0; zi < ANCHOR_MAX_NEIGHBORS; zi++) s_neighbor_zone[zi] = DL_ZONE_ID_NONE;
    }

    /* M3: no hierarchy, no election, no parent.  The anchor starts IDLE —
     * silent, with no zone — until the gateway's NETWORK_START gives it
     * one. */
    g_anchor.run_state = STATE_IDLE;
    {
        int i;
        for (i = 0; i < ANCHOR_MAX_SLOTS; i++) g_anchor.slot_owners[i] = 0;
    }
    g_anchor.my_slot_idx = 255;       /* 255 = no slot assigned yet */
    g_anchor.last_schedule_rx_ms = 0;

    /* TDMA reference state: updated when we receive the zone reference's
     * beacon */
    g_tdma_ref.have_ref = false;
    g_tdma_ref.ref_slot = 0;
    g_tdma_ref.ref_tx_ts = 0;
    g_tdma_ref.ref_local_ts = 0;
    g_tdma_ref.ref_rx_ms = 0;
    g_tdma_ref.ref_cycle_id = 0;
    g_tdma_ref.base_origin = 0;
    g_tdma_ref.base_local_time = 0;
    s_last_tx_target = 0;
    s_grid_period = 0;
    s_zone_grid_base = 0;

    /* R2-4: the TWTT edge table starts empty, with the invalid peer rank
     * in every unused slot. */
    twtt_init();

    /* Manual network state: start in NET_IDLE (silent, waiting for Gateway command) */
    s_net_state = NET_IDLE;
    s_zone_ref_rank = 0;
    s_net_slot_idx = 255;
    s_net_start_ms = 0;

    g_anchor.my_pos = (dl_anchor_entry_t){
        .id = g_anchor.rank, .x_cm = 0, .y_cm = 0, .z_cm = 0
    };

    /* R7-C: restore the coordinate from the flash.  Without it the
     * anchor comes up at (0,0,0) and has to be re-configured after
     * every power cycle — and an anchor that is (0,0,0) without the
     * COORD_VALID flag drags the tag's solution towards the origin. */
    {
        int16_t fx = 0, fy = 0, fz = 0;
        if (gateway_flash_load_coord(&fx, &fy, &fz) == 0) {
            g_anchor.my_pos.x_cm = fx;
            g_anchor.my_pos.y_cm = fy;
            g_anchor.my_pos.z_cm = fz;
            s_coord_valid = 1;
            { char dbg[48];
              sprintf(dbg, "COORD FLASH x=%d y=%d z=%d\r\n",
                      (int)fx, (int)fy, (int)fz);
              DBG_PRINT(dbg); }
        }
    }

    /* Clear neighbor slots */
    int i;
    for (i = 0; i < ANCHOR_MAX_NEIGHBORS; i++) {
        g_anchor.last_heard_ms[i] = 0;
        g_anchor.neighbors[i].initialized = false;
    }

    /* Announce level and rank + UID details for debugging */
    {
        uint32_t uid0 = HAL_GetUIDw0();
        uint32_t uid1 = HAL_GetUIDw1();
        uint32_t uid2 = HAL_GetUIDw2();
        uint32_t uid32 = uid0 ^ uid1 ^ uid2;
        char dbg[96];
        sprintf(dbg, "BOOT RANK=%u NET_IDLE\r\n",
                (unsigned)g_anchor.rank);
        DBG_PRINT(dbg);
    }

    return 0;
}

/*============================================================================
 * Force PLL calibration and switch to IDLE_PLL state.
 *
 * UNUSED — kept for reference only.  The boot path relies on the PLL
 * auto-calibration that dwt_configure() performs (it clears CP_LOCK,
 * switches the chip to IDLE_PLL and waits for the lock bit); it does NOT
 * need an OTP-burned bias_tune.  The claim that "the DW3000 stays in
 * IDLE_RC after reset because OTP bias_tune is not burned" was wrong for
 * this path.
 *
 * The boot banner now prints whether the PLL actually locked, because a
 * chip left on FOSC drifts far outside the 20 ppm budget the slot
 * compensation assumes — that shows up as a position error, not as a
 * timing error, so it has to be visible.
 *============================================================================*/
static int ensure_pll_locked(void)
{
    uint32_t sys_status = dwt_read32bitreg(SYS_STATUS_ID);
    uint32_t clk_ctrl = dwt_read32bitreg(CLK_CTRL_ID);

    if ((clk_ctrl & 0x3) == 1 && ((sys_status >> 1) & 1)) {
        return 0;
    }

    /* Manual PLL calibration — may fail if OTP bias_tune not burned */
    dwt_write16bitoffsetreg(CLK_CTRL_ID, 0, 0x0003);
    dwt_modify32bitoffsetreg(SEQ_CTRL_ID, 0,
        (uint32_t)(~SEQ_CTRL_AINIT2IDLE_BIT_MASK),
        SEQ_CTRL_FORCE2INIT_BIT_MASK);
    Sleep(5);

    dwt_write16bitoffsetreg(PLL_CFG_ID, 0, 0x0F3C);
    dwt_write8bitoffsetreg(LDO_RLOAD_ID, 1, 0x14);
    dwt_write8bitoffsetreg(SYS_STATUS_ID, 0, 0x02);
    Sleep(1);
    dwt_write8bitoffsetreg(PLL_CAL_ID, 0, 0x81);

    dwt_modify32bitoffsetreg(SEQ_CTRL_ID, 0,
        (uint32_t)(~SEQ_CTRL_FORCE2INIT_BIT_MASK), 0);
    dwt_or8bitoffsetreg(SEQ_CTRL_ID, 0x01, 0x01);
    Sleep(5);
    dwt_write16bitoffsetreg(CLK_CTRL_ID, 0, 0x0000);
    Sleep(5);

    int i;
    for (i = 0; i < 200; i++) {
        sys_status = dwt_read32bitreg(SYS_STATUS_ID);
        clk_ctrl = dwt_read32bitreg(CLK_CTRL_ID);
        if ((sys_status & 0x02) && ((clk_ctrl & 0x3) == 1)) {
            return 0;
        }
        Sleep(1);
    }

    return -1;
}

/*============================================================================
 * Public entry — called from main.c
 *============================================================================*/
int fusion_anchor(void)
{
    DBG_PRINT("ANCHOR START\r\n");

    reset_DWIC();
    Sleep(50);

    /* Release PA6/PA7 — DW3210 controls RF switch via 0x70014 AUTO mode */
    port_rf_switch_disable();
    dwt_write32bitoffsetreg(0x70014, 0, 0x1C000000);

    while (!dwt_checkidlerc()) { }
    if (dwt_check_dev_id() != DWT_SUCCESS) {
        DBG_PRINT("DEV ERR\r\n");
        return -1;
    }
    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
        DBG_PRINT("INIT ERR\r\n");
        return -1;
    }

    /* dwt_configure() auto-calibrates the PLL itself (deca_device.c: it
     * clears CP_LOCK, switches to IDLE_PLL and waits for the lock bit),
     * so it does NOT need an OTP-burned bias_tune — the earlier comment
     * here claiming otherwise was wrong.
     *
     * Its return value was ignored, which meant a PLL that failed to
     * lock was silently left on FOSC.  A crystal running on FOSC drifts
     * far outside the 20 ppm budget that the slot compensation assumes,
     * and the resulting position error looks like a solver bug rather
     * than a clock bug.  So the state is now reported at boot: the
     * operator can see "PLL: NOT LOCKED" and know that the timing
     * numbers are not to be trusted. */
    int cfg_err = dwt_configure(&config);
    int pll_locked = (dwt_read8bitoffsetreg(SYS_STATUS_ID, 0)
                      & SYS_STATUS_CP_LOCK_BIT_MASK) ? 1 : 0;
    if (cfg_err != DWT_SUCCESS)
        DBG_PRINT("CFG ERR\r\n");
    DBG_PRINT(pll_locked ? "PLL: LOCKED\r\n" : "PLL: NOT LOCKED (FOSC)\r\n");

    /* Note: manual PLL calibration (ensure_pll_locked) requires OTP-burned
     * bias_tune which this chip lacks, so it is not used here.  The
     * auto-calibration inside dwt_configure() does not need it. */

    dwt_configuretxrf(&txconfig_options);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setleds(DWT_LEDS_ENABLE);

    if (anchor_init() != 0) {
        DBG_PRINT("INIT FAIL\r\n");
        return -1;
    }

    anchor_loop();
    return 0;
}

#endif /* TEST_FUSION_ANCHOR */

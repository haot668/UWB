/*! ----------------------------------------------------------------------------
 *  @file    fusion_tag.c
 *  @brief   BD8NCF-style tag — multi-anchor tracking + pairwise TDOA solve
 *
 *  Each super-cycle (100 ms = 2 TDMA rounds):
 *    1. Continuous RX for one super-cycle — track all visible anchors' beacons
 *    2. Per-anchor Kalman clock-sync state (clock_sync.h)
 *    3. Every ~50 ms: collect active trackers, compute pairwise TDOAs,
 *       solve 2D position with Gauss-Newton
 *    4. UART output: P,seq,X=...,Y=...,Z=...,Q=...
 *    5. TX 32-byte Position Report to gateway for +POS display
 *
 *  No TDMA, no slot sync, no DLY_RS calibration.
 *
 * @attention
 * Copyright 2015-2026 (c) UWB project authors.
 * --------------------------------------------------------------------------- */
#include <deca_device_api.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <deca_regs.h>
#include <deca_spi.h>
#include <port.h>
#include <string.h>
#include <shared_defines.h>
#include <shared_functions.h>
#include <example_selection.h>
#include "downlink_protocol.h"
/* tdoa_solve is provided by shared/downlink/tdoa_solver.c (compiled
 * separately); its prototype lives in downlink_protocol.h. */
#include "gateway_protocol.h"
#include "firmware_version.h"
#include "../gw_ota/gw_ota.h"
#include "clock_sync.h"
#include "tdoa_window.h"
#include "tdoa_motion.h"
#include "deca_device_api.h"

/* P3-11: the position report's field offsets are ABSOLUTE (counted from
 * the first byte of the frame), and they are safe because the tag's frame
 * header and the gateway's frame header have the same LENGTH.  The two
 * headers mean completely different things -- the position report borrows
 * the gateway's SHAPE so that one parser can read both -- but a change to
 * either length would shift every offset SILENTLY.
 *
 * So the two lengths are compared HERE, at compile time: change one of
 * them and the build FAILS instead of shipping a gateway that reads the
 * wrong bytes.
 *
 * armcc5 has no _Static_assert, so the check is a typedef whose array
 * size is negative when the condition does not hold. */
typedef char dl_pos_hdr_len_check[(DL_POS_HDR_LEN == GW_HDR_LEN) ? 1 : -1];

#if defined(TEST_FUSION_TAG)

extern void test_run_info(unsigned char *data);
extern dwt_txconfig_t txconfig_options;
#if !TAG_DEBUG_OUTPUT
extern UART_HandleTypeDef huart2;
#endif

#define APP_NAME "TAG V1.0"   /* BD8NCF migration */

/* Tag serial output mode: 1=debug text, 0=22B binary protocol */
#define TAG_DEBUG_OUTPUT  1

/* Diagnostics */
#define TAG_DIAG  0

/* Diagnostic output throttling.
 *
 * The debug UART is a BLOCKING resource: HAL_UART_Transmit() spins until
 * the last byte has left the shift register, so every printed line stalls
 * the RX loop for (bytes x 10 bits) / baud.  With 8 anchors the tag
 * receives 160 beacons/s (8 anchors x 20 rounds/s) and the DW3000 RX
 * buffer is ONE frame deep — a print that lasts longer than the 6.25 ms
 * slot spacing overruns it and the beacon is lost.  At 115200 baud the
 * two per-frame lines (RX_TS + CFO, ~90 bytes) blocked the loop for 8 ms
 * per frame, i.e. the tag was dropping beacons by construction.
 *
 * The per-frame diagnostics are therefore sampled.  The per-solve summary
 * (TSUM) and the product line (P,SEQ,...) stay at full rate: they
 * describe the solution and are what the bench actually needs.
 *
 * P2-5: sampling is not enough — a bench that wants ONE number does not
 * want the other forty lines either, and every one of them is a blocking
 * transmit that steals RX time from the beacon path.  So the diagnostics
 * are behind a level:
 *
 *   0  the product line only (P,SEQ,...) — the default
 *   1  + the per-solve state (TSUM, WAIT NET, TS_IMPRECISE, DESYNC, ...)
 *   2  + the per-frame detail (RX_TS, CFO, TDOA_DBG, TSUM_CYC, RX_RAW)
 *
 * The gate is around the TRANSMIT, not around the formatting: the sprintf
 * costs a couple of microseconds, the blocking transmit costs a
 * millisecond — and the counters keep running either way, so switching the
 * level does not change the sampling.
 */
/* The bench build needs level 2: with level 0 the tag prints nothing but the
 * P,... line, so "no beacons received", "beacons received but the TDOA is
 * zero" and "the solve never ran" all look the same on the bench.
 *
 * The level is guarded so that a release build can turn it off from the
 * compiler command line (-DTAG_DIAG_LEVEL=0) without editing the source. */
#ifndef TAG_DIAG_LEVEL
#define TAG_DIAG_LEVEL  2
#endif

#if TAG_DIAG_LEVEL >= 1
#define TAG_DIAG_SOLVE(buf)  test_run_info((unsigned char *)(buf))
#else
#define TAG_DIAG_SOLVE(buf)  do { (void)(buf); } while (0)
#endif

#if TAG_DIAG_LEVEL >= 2
#define TAG_DIAG_FRAME(buf)  test_run_info((unsigned char *)(buf))
#else
#define TAG_DIAG_FRAME(buf)  do { (void)(buf); } while (0)
#endif
#define TAG_DIAG_RX_EVERY      8u   /* RX_TS / CFO: 1 beacon in 8       */
#define TAG_DIAG_DETAIL_EVERY  4u   /* TDOA_DBG / TSUM_CYC: 1 solve in 4 */

/*============================================================================
 * Hardware config (same as before)
 *============================================================================*/
static dwt_config_t config = {
    UWB_CHANNEL, DWT_PLEN_128, DWT_PAC8,
    9, 9, 1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385
#define DL_TAG_ID  0x0010u

/* Frame match */
static const uint8_t match_timesync[] = {0x41, 0x88, 0,
                                         0xCA, 0xDE, 0xFF, 0xFF,
                                         0,    0,    0xEE};

/*============================================================================
 * TDOA averaging and noise (R3)
 *==========================================================================*/
/* The window itself -- its size, its noise floor, the 3-sigma gate -- lives
 * in tdoa_window.h, together with the arithmetic, so that the host test can
 * check it.  What is left here is the tuning of the QUALITY factor built
 * from the measured noise: a position that rests on TDOAs whose noise is
 * still 5 cm after averaging is excellent, one that rests on TDOAs of
 * 40 cm is worthless. */
#define TAG_SIGMA_GOOD_CM        5.0f
#define TAG_SIGMA_BAD_CM         40.0f

/*============================================================================
 * Per-anchor tracking state
 *============================================================================*/
typedef struct {
    uint16_t           rank;             /* 1..N-1 (rank 0 reserved for master) */
    dl_anchor_entry_t  pos;              /* Latest position from TimeSync */
    AnchorClockSync    sync;             /* Kalman clock filter */
    uint32_t           last_seen_ms;
    uint8_t            is_active;
    int16_t            cfo_raw_last;
    float              quality;
    uint16_t           cycle_id;         /* TDMA cycle id carried in the beacon (P0-4) */
    uint8_t            slot;             /* TDMA slot index (255=unknown) */
    uint64_t           last_rx_ts;       /* Raw RX local timestamp for TDOA */
    /* The sender's departure error for the last beacon: how much earlier
     * than the grid instant it aimed at its beacon really left the antenna
     * (the DX_TIME truncation) plus its device TX delay.  Subtracted from
     * the slot-compensated TOA, so the anchor's own transmission error
     * does not land in the TDOA.  It is a DEVIATION, not an instant, so it
     * is free of the sender's clock offset and can be applied to any
     * anchor. */
    int32_t            tx_err;           /* DTU, the sender's own clock         */
    uint8_t            tx_err_valid;     /* the beacon carried a usable value   */
    /* The anchor's coordinates are the CONFIGURED ones (the beacon said so
     * with COORD_VALID).  An anchor whose coordinate was never written has
     * (0,0,0), and the TDOA solve is a difference of distances — so such an
     * anchor would contribute the distance to the ORIGIN and drag the whole
     * solution towards (0,0).  It is therefore EXCLUDED from the solve. */
    uint8_t            coord_valid;
    uint32_t           clock_reject_count; /* clock updates refused as outliers */

    /* ── P1-2: multi-cycle average of the TDOA against the Root ─────────
     * The ABSOLUTE slot-compensated TOA cannot be averaged across cycles:
     * it contains the round origin, which advances by one round (50 ms) in
     * the tag's clock, so averaging it would smear the TDOA by the tag's
     * clock error (50 ppm x 0.4 s = 20 ns = 0.6 m!).  The DIFFERENCE
     * against the Root's beacon of the SAME round is comparable across
     * rounds — the origin cancels — and that difference is exactly what
     * the TDOA is.  So the average is taken on the difference. */
    int64_t            tdoa_now;         /* this cycle's TDOA against the Root   */
    uint8_t            tdoa_valid;       /* tdoa_now holds a value                */

    /* ── R3: the sliding window (its mean, its drift) and the NOISE it
     * carries.
     *
     * The window is a ring buffer: the newest sample overwrites the
     * oldest one, a running sum keeps the total and the mean is
     * therefore O(1).  Its noise is what the weight of this anchor in
     * the solve is built from.
     *
     * The window and its arithmetic live in tdoa_window.h, which the host
     * test checks -- the arithmetic that decides the weight of a
     * measurement must not be verified by the next bench run.
     *
     * Cost: 32 + 4 + 4 + 8 + 8 bytes per tracker, 8 trackers -> ~450 B of
     * IRAM.  The tag has 40 KB of IRAM, so this is affordable. */
    dl_tdoa_window_t   tdoa_win;

    /* ── P1-1: grid self-check ─────────────────────────────────────────
     * The beacon advertises the instant it was actually transmitted.  The
     * tag must receive it shortly after — the DIFFERENCE between the
     * arrival and the advertised instant must stay constant.  A change
     * means the anchor left the grid (its beacon moved) or the clock
     * model broke.  The absolute value of the difference is meaningless
     * (it contains the unknown tag<->anchor clock offset), so the check
     * is made against a baseline frame. */
    uint64_t           sc_rx0;           /* baseline RX instant                  */
    uint64_t           sc_tx0;           /* baseline advertised TX instant       */
    uint8_t            sc_valid;
    uint8_t            sc_n;             /* frames since the baseline            */
    uint32_t           desync_count;     /* consecutive self-check failures      */
    uint8_t            desynced;         /* the anchor left the grid             */

    /* ── Zone mesh (M2) ───────────────────────────────────────────────────
     * The zone this anchor belongs to (DL_ZONE_ID_NONE = unknown).
     *
     * A zone is ONE clock domain and ONE slot grid.  Anchors of different
     * zones live on different time axes, so their beacons must NEVER be
     * differenced against each other: the difference would be a TDOA of
     * tens of metres, which passes every sanity window and drags the
     * solution to a place the tag has never been.  The tag therefore
     * buckets the anchors by this field and solves each bucket on its own
     * (that bucketing is M4; M2 only carries the field). */
    uint8_t            zone_id;
} TagAnchorTracker;

/* P1-1 self-check tuning -------------------------------------------------
 * The check compares the arrival-vs-advertised difference against a
 * baseline frame, so it measures how much the anchor's beacon MOVED.
 * 2000 DTU = 94 cm: a real grid jump is far larger, a static deployment
 * never comes close (the residual is the path change plus the factor
 * error over the baseline span). */
#define TAG_SELFCHECK_BASELINE   16u   /* frames between re-baselining (0.8 s) */
#define TAG_DESYNC_DTU           2000LL
#define TAG_DESYNC_LIMIT         3u    /* consecutive failures before exclusion */
#define TAG_TRACKER_FRESH_MS     250u  /* drop an anchor after 5 silent rounds  */

static TagAnchorTracker s_trackers[DL_MAX_TRACKED_ANCHORS];

/*============================================================================
 * The TDOA window (R3)
 *
 * The window and its arithmetic live in tdoa_window.h (shared with the host
 * test).  What is left here is the tracker-level part: the value of this
 * cycle and the flag that says it is usable.
 *==========================================================================*/
static void tag_tdoa_clear(TagAnchorTracker *t)
{
    t->tdoa_now   = 0;
    t->tdoa_valid = 0;
    dl_tdoa_win_clear(&t->tdoa_win);
}

/* P0-4 diagnostics: how many beacons were paired and how many had to be
 * dropped because they belonged to a different TDMA cycle. */
static uint32_t s_n_pair = 0;             /* beacons used in a TDOA pair      */
static uint32_t s_n_cycle_mismatch = 0;   /* beacons dropped: wrong cycle id  */

/*============================================================================
 * Zone buckets (M4)
 *
 * A ZONE is one clock domain and one slot grid.  The TDOA between two
 * anchors of DIFFERENT zones is a distance difference of tens of metres
 * -- it passes every sanity window and drags the solution to a place the
 * tag has never been.  So the tag never differences across zones: it
 * buckets the anchors by their zone and solves each bucket on its own.
 *
 * Each bucket carries the state of ONE zone's clock reference (the anchor
 * with zone role = DL_ZONE_ROLE_REF, which owns slot 0 of that zone's grid):
 *
 *   ref_rank    which anchor is the reference of this zone
 *   rate        (our clock)/(reference's clock) -- the slot compensation
 *               needs the slot duration expressed in OUR clock
 *   ref_toa_eq  the reference's slot-compensated TOA of the cycle in
 *               flight -- the anchor TDOAs are differenced against
 *
 * P1-4: how many rate samples the median is taken over.
 *
 * M7: the rate is measured on its own channel, straight from the GRID:
 *
 *     rate = (our clock)/(reference's clock)
 *          = d_rx / (d_rounds * TAG_ZONE_PERIOD_DTU)
 *
 * The zone reference schedules its beacons on a grid of exactly
 * DL_TIMESYNC_PERIOD_UUS (the reference branch of tdma_grid_target() in
 * fusion_anchor.c uses the NOMINAL period, with no rate factor), and every
 * beacon carries the round number it belongs to (DL_TS_CYCLE_IDX).  So
 * between two reference beacons the zone axis advanced by exactly
 *
 *     d_rounds * TAG_ZONE_PERIOD_DTU
 *
 * -- no clock offset, no rate factor, nothing quantised.  Only the
 * NUMERATOR needs care:
 *
 *     d_rx = (rx_local - tx_err)[n] - (rx_local - tx_err)[n-1]
 *
 * The beacon does not leave the antenna at the grid instant: the DX_TIME
 * register can only express multiples of 256 DTU, so the frame leaves up to
 * 255 DTU (1.2 m of path) EARLY, and the anchor publishes that departure
 * error per frame in tx_err.  Subtracting it puts the arrival instant back
 * ON the grid, exactly.  Without that correction the truncation enters the
 * rate linearly -- up to 80 ppm of a single round, which at slot 7 is
 * 3.5 us of TDOA, i.e. a kilometre of path difference.
 *
 * (The ADVERTISED TX STAMP would have been immune to that particular
 * error: its truncation is common-mode with the RX instant of the very
 * same frame, so it cancels in the ratio.  But the stamp is exactly what
 * this channel is meant NOT to depend on -- it is quantised, and a single
 * corrupted stamp poisons the rate for a whole window.)
 *
 * The estimate is taken against the OLDEST entry of a sliding window of
 * TAG_RATE_WINDOW reference beacons (16 x 50 ms = 0.8 s): the RX timestamp
 * jitter of ONE sample (~1 ns) divided by a single 50 ms round would still
 * be 20 ppm -- 875 ns of TDOA at slot 7 -- while over 0.8 s it is 1.25
 * ppm.  The median over the last few estimates removes the outliers.
 * This channel is updated on EVERY reference frame -- accepted or rejected
 * by the clock filter -- because a frozen rate is exactly what the slot
 * compensation must not use. */
#define TAG_RATE_SAMPLES 5

/* M7: the zone grid's period in the REFERENCE's clock.  The reference
 * anchor schedules its beacons on a grid of exactly this period (the
 * reference branch of tdma_grid_target() uses the nominal period, without
 * any rate factor), so a difference of d_rounds grid rounds is exactly
 * d_rounds * this many DTU on the zone axis -- no truncation, no clock
 * offset, no rate factor. */
#define TAG_ZONE_PERIOD_DTU  ((uint64_t)DL_TIMESYNC_PERIOD_UUS * UUS_TO_DWT_TIME)

/* M7: how many reference beacons the rate baseline spans (16 x 50 ms =
 * 0.8 s).  Same order as the clock filter's own rate window
 * (CS_RATE_WINDOW_SAMPLES), so the two estimates have the same noise. */
#define TAG_RATE_WINDOW 16u

/* M7: the smallest round span an estimate may cover.  One sample's RX
 * timestamp jitter (~1 ns) over 8 rounds (0.4 s) is 2.5 ppm; over a
 * single round it would be 20 ppm -- 875 ns of TDOA at slot 7.  Until the
 * baseline is this long the clock filter's factor is used instead (it
 * needs 8 updates as well). */
#define TAG_RATE_MIN_ROUNDS 8u

/* M7: the largest round span one estimate may cover.  A gap this large
 * means the reference restarted (its round counter went back to zero) or
 * the tag lost it for minutes -- the window then belongs to a grid that no
 * longer exists and is dropped. */
#define TAG_RATE_MAX_ROUNDS 1024u

typedef struct {
    uint8_t  zone_id;
    uint16_t ref_rank;           /* the zone's clock reference             */
    uint8_t  ref_seen;
    uint32_t ref_rx_ms;          /* when the reference was heard last      */
    int64_t  ref_toa_eq;         /* slot-compensated TOA of the reference  */
    uint16_t ref_cycle;          /* the cycle that TOA belongs to         */
    uint8_t  ref_toa_valid;
    double   rate;               /* (our clock)/(reference's clock)        */
    uint8_t  rate_valid;
    double   rate_buf[TAG_RATE_SAMPLES];
    uint8_t  rate_n;             /* valid entries in the ring              */
    uint8_t  rate_idx;           /* next slot to write                     */
    /* M7: the sliding window of the reference's grid-corrected arrival
     * instants (rx_local - tx_err) and the grid round each belongs to.
     * The rate is measured against the OLDEST entry, so the baseline is
     * as long as the window allows. */
    uint64_t rate_win_inst[TAG_RATE_WINDOW];
    uint16_t rate_win_cyc[TAG_RATE_WINDOW];
    uint8_t  rate_win_head;
    uint8_t  rate_win_n;
    uint32_t last_rx_ms;         /* last frame of ANY anchor of the zone  */
    uint8_t  seen;
    /* P2-2: the seed of the TDOA solve, ONE PER ZONE.
     *
     * The solver starts its iteration at the previous solution of the SAME
     * network: the tag moves a few centimetres between two rounds, so that
     * point is a far better start than the centroid of the anchors.  With
     * one shared seed for the whole tag the solution of zone A became the
     * start of zone B -- the iteration started outside B's geometry and a
     * good fix was lost.  One seed per zone removes that coupling. */
    dl_tdoa_seed_t solve_seed;
    /* R7-M3 / P0-M3: the STATE of the height of this zone.
     *
     * The height is not a number that is measured every frame: it is a
     * number with a memory.  Without that memory the frame where the 3D
     * fit is refused publishes the plane of the anchors as the height and
     * the next frame publishes the measured height again -- a jump of up to
     * 1.4 m at 20 Hz on a tag that did not move.  The state keeps the last
     * measured height and holds it over the frames that cannot measure
     * one.  One state per zone, next to the seed: the height belongs to
     * the network, not to the tag. */
    dl_tdoa_track_t solve_track;
} TagZoneBucket;

static TagZoneBucket s_zones[DL_MAX_ZONES];

/* The zone whose reference drives the uplink grid (the guard window the
 * report goes out in).  It is sticky: the grid is only handed over to
 * another zone when this one's reference has gone silent -- otherwise the
 * report would jump between two grids at every boundary beacon. */
static uint8_t  s_uplink_zone   = DL_ZONE_ID_NONE;
static uint32_t s_uplink_ref_ms = 0;   /* when the uplink zone's ref was heard */

/* The last time ANY zone's reference was heard.  "No zone reference at
 * all" is the degraded state: the tag has no grid to place its report in
 * and no reference to difference its TDOAs against. */
static uint32_t s_ref_last_rx_ms = 0;
static uint8_t  s_ref_seen       = 0;

/* P1-3: the age of the last frame of ANY kind, next to the age of the
 * last zone reference.  "The reference is silent" and "the whole network
 * is silent" are two different faults, and the operator has to be able to
 * tell them apart -- so the two are tracked separately. */
static uint32_t s_any_last_rx_ms = 0;
static uint8_t  s_any_seen       = 0;

/* The bucket of a zone, or -1 if that zone has none. */
static int zone_bucket_find(uint8_t zone_id)
{
    int i;
    for (i = 0; i < DL_MAX_ZONES; i++)
        if (s_zones[i].seen && s_zones[i].zone_id == zone_id) return i;
    return -1;
}

/* The bucket of a zone, creating it if needed.  -1 when every bucket is
 * taken by another zone: the anchors of that zone are then tracked (the
 * operator can see them) but they cannot be solved, because the zone has
 * no reference and no clock ratio. */
static int zone_bucket_get(uint8_t zone_id)
{
    int i, free_i = -1;
    for (i = 0; i < DL_MAX_ZONES; i++) {
        if (s_zones[i].seen && s_zones[i].zone_id == zone_id) return i;
        if (!s_zones[i].seen && free_i < 0) free_i = i;
    }
    if (free_i < 0) return -1;
    memset(&s_zones[free_i], 0, sizeof(s_zones[free_i]));
    s_zones[free_i].zone_id = zone_id;
    s_zones[free_i].rate    = 1.0;
    return free_i;
}

/*============================================================================
 * The uplink grid (P1-1)
 *
 * The report has to go out in the guard time of slot 0 -- the interval
 * after the ROOT's beacon in which no anchor transmits, whatever the
 * anchor count is.  The report used to be triggered BY the Root's beacon,
 * so a single lost beacon silenced the tag for a whole round: on the
 * bench, a tag that drops one beacon is indistinguishable from a dead
 * tag.
 *
 * The tag therefore keeps its OWN round grid, phase-locked to the Root's
 * beacons: the beacon corrects the phase, and the grid fills the hole
 * when a beacon is lost.  The extrapolation runs in the tag's device-time
 * domain, so the rate error (20 ppm) over one round is 1 us -- nothing
 * next to the 6.25 ms slot.
 *
 *   s_guard_hw       the guard start (device time) the NEXT uplink uses
 *   s_uplink_ms      the local tick of the next uplink
 *   s_last_tick_ms the local tick of the last grid tick
 *==========================================================================*/
static uint64_t s_guard_hw       = 0;
static uint32_t s_uplink_ms      = 0;
static uint32_t s_last_tick_ms = 0;
static uint8_t  s_uplink_on      = 0;

/* The uplink tick fires 1 .. 2 ms after the Root's beacon: early enough
 * that the delayed TX can still be programmed (~300 us of SPI writes),
 * late enough that the beacon is already known. */
#define TAG_UPLINK_LEAD_MS       1u
/* One round in the tag's device-time domain (50 ms). */
#define TAG_UPLINK_ROUND_DEV     (50000ULL * UUS_TO_DWT_TIME)

/* How long the Root may stay silent before the tag calls it a failure, and
 * how often the degraded "I am alive but I have no position" report goes
 * out while the Root is down. */
#define TAG_ROOT_TIMEOUT_MS       2000u
#define TAG_DEGRADED_REPORT_MS     500u

/* P1-9: the LOCAL keepalive.
 *
 * The degraded report goes out right after a received beacon -- but if the
 * WHOLE network is silent there is no beacon at all, and the tag then goes
 * completely quiet.  The host cannot tell a tag that is switched off from
 * a tag whose whole anchor network died, and a live tag that has vanished
 * from the map is exactly the symptom this has to prevent.
 *
 * So the tag keeps its own timer: when NOTHING has gone out for this long,
 * one degraded report is sent anyway.  Nothing else is on the air in that
 * situation, so the TX cannot collide with a beacon. */
#define TAG_ALIVE_KEEPALIVE_MS    1000u

/*============================================================================
 * Position report — the tag's UWB uplink (see DL_POS_REPORT_LEN)
 *
 * The tag solves the TDOA itself and ships the RESULT to the gateway, so
 * the report frame carries x/y/z/q and not raw timestamps; the gateway only
 * relays it to the host.  The report goes out once per TDMA round (20 Hz),
 * in the guard time of slot 0.
 *==========================================================================*/
static uint16_t s_tag_id        = 0;    /* CRC16 over the 96-bit STM32 UID   */
static bool     s_solve_valid   = false;
static int16_t  s_solve_x_cm    = 0;
static int16_t  s_solve_y_cm    = 0;
static int16_t  s_solve_z_cm    = 0;
static uint16_t s_solve_q       = TAG_REPORT_QUALITY_NONE;
static uint16_t s_solve_rms_cm  = 0;
static uint8_t  s_solve_flags   = 0;
/* P2-4: the MOTION of the tag, published with the position.
 *
 * The position of a moving tag is not a measurement of where the tag is:
 * it is the solution of an older window carried forward by the fitted
 * velocity (P0-M1).  A consumer that cannot tell the two apart draws a
 * path the tag never walked -- so the report says which it is, and says
 * how fast the tag is going and how far the position was carried. */
static uint8_t  s_solve_flags2  = 0;    /* DL_POS2_FLAG_*                  */
static int16_t  s_solve_vx_cm_s = 0;    /* the velocity, cm/s              */
static int16_t  s_solve_vy_cm_s = 0;
/* P2-7: the age of the MEASUREMENT the published fix was solved from, in
 * ms.  It is NOT "how far the position was carried": the position is
 * carried by the velocity times this age, and it is carried only when the
 * velocity fit was accepted (the EXTRAPOLATED flag says whether it was).
 * The age itself always describes the measurement, so a consumer can tell
 * how old the fix is even on a frame the tag did not move. */
static uint16_t s_solve_age_ms  = 0;
/* The zone the published fix was solved in (M2).  DL_ZONE_ID_NONE means
 * "no valid zone" — the consumer must not draw the position.  M4 replaces
 * this with the real per-bucket solve; until then it says which zone the
 * whole anchor set belongs to, and NONE when the set straddles zones. */
static uint8_t  s_solve_zone    = DL_ZONE_ID_NONE;
static uint32_t s_solve_ms      = 0;
static uint8_t  s_report_seq    = 0;
/* P1-6: the published frame.
 *
 * ONE builder fills this buffer once per round, and BOTH outputs are
 * rendered from these bytes: the ASCII line on the local UART and the
 * frame that goes on the air.  The TX path builds nothing any more -- it
 * sends what was published.
 *
 * Until now the radio frame and the UART line carried two INDEPENDENT
 * sequence numbers (the frame took a counter that the builder
 * incremented, the line took the low byte of the millisecond tick), so
 * a jump in the radio sequence could not be told apart from the two
 * chains simply disagreeing with each other. */
static uint8_t  s_report_buf[DL_POS_REPORT_LEN];

/*============================================================================
 * The conversion into the report's 16-bit fields
 *
 * P2-6: the clamp lives in the PROTOCOL HEADER (dl_pos_i16 / dl_pos_u16),
 * not here: it is a property of the wire format -- every consumer of the
 * report has to agree on it -- and one definition means the tag, the
 * gateway and the host test cannot drift apart.
 *
 * Why it is needed at all: a float that does not fit an int16 does not
 * saturate in C -- it is undefined, and in practice it WRAPS: 40000 cm/s
 * becomes -25536 cm/s, a negative speed that the host would use to move
 * the tag BACKWARDS.  Today the fit's own ceiling (1000 cm/s) keeps the
 * value in range, but that ceiling is a CONSTANT, not a guarantee: change
 * it and the wrap comes back.
 *==========================================================================*/

/*============================================================================
 * tag_build_pos_report — THE position report, one format for both outputs
 *
 * P2-3: the tag used to send a 47-byte frame over its local UART and a
 * 22-byte frame over UWB.  The two shared the header but not the length,
 * and byte 2 meant different things (the UART frame carried the firmware
 * version, the UWB frame a sequence counter) — so a parser had to know
 * which link it was looking at, and the two could not be compared.
 *
 * Now ONE builder fills ONE 32-byte frame, and the very same bytes go out
 * over the air and over the wire.  (The local frame also used to send
 * z = 0 while the radio frame sent the real height.)
 *
 * The frame grew to 24 bytes so that the flags byte and the residual sit
 * BEFORE the two-byte tail pad, then to 26 for the zone (M2) and to 32 for
 * the motion (P2-4): the LAST two bytes of a frame are the FCS slot (the
 * DW3210's IEEE 802.15.4 CRC-16 lands there), so the pad has to stay at
 * the very end.  It is at [30-31] now.
 *==========================================================================*/
static void tag_build_pos_report(uint8_t *pkt)
{
    int16_t  x, y, z;
    uint16_t q;
    uint8_t  flags;
    uint8_t  rms_mm;
    /* P2-4: the motion of the tag (see s_solve_flags2). */
    uint8_t  flags2 = 0;
    int16_t  vx = 0, vy = 0;
    uint16_t age_ms = 0;

    /* The payload: the last solution, or the "no solution" marker. */
    x = s_solve_x_cm; y = s_solve_y_cm; z = s_solve_z_cm;
    q = s_solve_q;
    flags = s_solve_flags;
    rms_mm = 0;
    /* The zone the fix was solved in (M2).  It travels WITH the position:
     * the same (x,y) means different things in different zones, so a
     * consumer that ignores the zone can mix two coordinate systems. */
    uint8_t zone = s_solve_zone;
    {
        /* The residual byte is MILLIMETRES.  The protocol says so
         * (DL_POS_RMS_MM_MAX), the gateway forwards it as mm and the host
         * prints "残差: X mm".  The solver works in CENTIMETRES, so the
         * value has to be converted -- it used to be copied in unchanged,
         * which made every residual on the wire TEN TIMES TOO SMALL (a
         * 5 cm residual was published as "5 mm").  The multiplication is
         * done in 32 bits: the residual can be 150 m = 15000 cm, and
         * 15000 * 10 does not fit into a uint16. */
        uint32_t rms_mm_val = (uint32_t)s_solve_rms_cm * 10u;
        rms_mm = (rms_mm_val > 255u) ? 255u : (uint8_t)rms_mm_val;
    }

    /* All the zone references down means there is no solve any more: the
     * TDOA is referenced to a zone reference's beacon, so without any of
     * them the tag cannot produce a position.  The report says so right
     * away instead of repeating a stale fix for another 500 ms.
     *
     * The DEGRADED flag says "this report comes from a tag that is alive
     * but has no network".  The consumer must not read the gaps in the
     * sequence number as lost frames: while it is degraded the tag
     * deliberately slows down. */
    if (!s_ref_seen ||
        (HAL_GetTick() - s_ref_last_rx_ms) > TAG_ROOT_TIMEOUT_MS) {
        x = 0; y = 0; z = 0;
        q = TAG_REPORT_QUALITY_NONE;
        flags = DL_POS_FLAG_DEGRADED;
        rms_mm = 0;
        zone = DL_ZONE_ID_NONE;
        flags2 = 0; vx = 0; vy = 0; age_ms = 0;
    } else if (!s_solve_valid) {
        x = 0; y = 0; z = 0;
        q = TAG_REPORT_QUALITY_NONE;
        flags = 0;
        rms_mm = 0;
        zone = DL_ZONE_ID_NONE;
        flags2 = 0; vx = 0; vy = 0; age_ms = 0;
    } else if ((HAL_GetTick() - s_solve_ms) > 500u) {
        /* The solution is stale — the tag is alive but no longer solving. */
        q = TAG_REPORT_QUALITY_NONE;
        flags = 0;
        rms_mm = 0;
        zone = DL_ZONE_ID_NONE;
        flags2 = 0; vx = 0; vy = 0; age_ms = 0;
    } else {
        /* P2-4: the motion of the fix goes out with the fix. */
        flags2 = s_solve_flags2;
        vx    = s_solve_vx_cm_s;
        vy    = s_solve_vy_cm_s;
        age_ms = s_solve_age_ms;
    }

    memset(pkt, 0, DL_POS_REPORT_LEN);
    pkt[0] = 0x41; pkt[1] = 0x88;
    /* P1-6: the counter is incremented once per ROUND (in
     * tag_report_publish), NOT here -- the builder may run again without
     * a round having passed.  A gap in the sequence therefore means
     * "this round did not go out", which is exactly the loss that the
     * gateway counts. */
    pkt[2] = s_report_seq;
    pkt[3] = 0xCA; pkt[4] = 0xDE;
    pkt[5] = 0xFF; pkt[6] = 0xFF;                 /* broadcast */
    pkt[7] = (uint8_t)(s_tag_id & 0xFF);
    pkt[8] = (uint8_t)(s_tag_id >> 8);
    pkt[9] = FUNC_DL_POS_REPORT;
    pkt[10] = (uint8_t)((uint16_t)x & 0xFF);
    pkt[11] = (uint8_t)(((uint16_t)x >> 8) & 0xFF);
    pkt[12] = (uint8_t)((uint16_t)y & 0xFF);
    pkt[13] = (uint8_t)(((uint16_t)y >> 8) & 0xFF);
    pkt[14] = (uint8_t)((uint16_t)z & 0xFF);
    pkt[15] = (uint8_t)(((uint16_t)z >> 8) & 0xFF);
    pkt[16] = (uint8_t)(q & 0xFF);
    pkt[17] = (uint8_t)((q >> 8) & 0xFF);
    pkt[18] = (uint8_t)(FW_VERSION_U16 & 0xFF);
    pkt[19] = (uint8_t)((FW_VERSION_U16 >> 8) & 0xFF);
    pkt[20] = flags;
    pkt[21] = rms_mm;
    /* [22] zone — the zone this fix was solved in.  It travels WITH the
     * position because the same (x,y) means different things in different
     * zones; a consumer that ignores it mixes two coordinate systems. */
    pkt[DL_POS_ZONE_IDX] = zone;
    /* P2-4: the MOTION of the tag.  The position of a moving tag is
     * carried forward to the present (P0-M1), and a consumer that cannot
     * tell a carried-forward fix from a measured one draws a path the tag
     * never walked -- so the frame says which it is, how fast the tag is
     * going and how far the position was carried. */
    pkt[DL_POS_FLAGS2_IDX] = (uint8_t)((flags2 & DL_POS2_FLAG_CONTENT_MASK) |
                          (uint8_t)(DL_POS2_FORMAT_CURRENT << DL_POS2_FLAG_FORMAT_SHIFT));
    pkt[DL_POS_VX_IDX]     = (uint8_t)((uint16_t)vx & 0xFF);
    pkt[DL_POS_VX_IDX + 1] = (uint8_t)(((uint16_t)vx >> 8) & 0xFF);
    pkt[DL_POS_VY_IDX]     = (uint8_t)((uint16_t)vy & 0xFF);
    pkt[DL_POS_VY_IDX + 1] = (uint8_t)(((uint16_t)vy >> 8) & 0xFF);
    pkt[DL_POS_AGE_MS_IDX]     = (uint8_t)(age_ms & 0xFF);
    pkt[DL_POS_AGE_MS_IDX + 1] = (uint8_t)((age_ms >> 8) & 0xFF);
    /* [30..31] pad — the last two bytes of a frame are the FCS slot (the
     * DW3210's IEEE 802.15.4 CRC-16 lands there), so they carry nothing
     * but the absorber.  The pad MOVED with the growth of the frame
     * (P2-4): it has to be the last two bytes of the frame, and the frame
     * grew by six bytes. */
    pkt[DL_POS_TAIL_PAD_IDX]     = 0xCC;
    pkt[DL_POS_TAIL_PAD_IDX + 1] = 0xDD;
}
static uint32_t s_n_report_tx   = 0;    /* reports actually transmitted      */
static uint32_t s_n_report_skip = 0;    /* reports dropped (too late)        */
/* P1-9: the local tick of the last report that actually went OUT (normal
 * or degraded).  The keepalive uses it to see "nothing went out for a
 * whole second" -- the case in which the whole network is silent. */
static uint32_t s_last_uplink_ms = 0;

/* P1-4: how often a refused delayed TX is retried, and how much earlier
 * the retry goes out. */
#define TAG_TX_RETRIES        2
#define TAG_TX_RETRY_STEP_US  200u

/* The zone's clock ratio (our clock / the zone reference's clock) is
 * measured per zone, inside the zone bucket — see the bucket definition
 * above.  The rate estimator is NOT taken from the clock-sync filter's
 * factor: that factor is tied to the outlier gate, so a frame the filter
 * rejects does not update it and the rate freezes — and a frozen rate is
 * exactly what the slot compensation must not use. */

/* P1-2: the zone reference's slot-compensated TOA of the cycle currently
 * in flight.  The reference transmits in slot 0, so its beacon of a cycle
 * always arrives before the other anchors' beacons of the same cycle —
 * which is what makes the per-anchor TDOA against the reference computable
 * in the RX path.  Per zone: see the zone bucket above. */

/*============================================================================
 * Output and protocol helpers
 *============================================================================*/
static const char hex[] = "0123456789ABCDEF";

/* match_header helper — compare rx buffer against pattern, masking SN/DST/SRC */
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

/*============================================================================
 * Pairwise TDOA computation and solve trigger
 *============================================================================*/
/* P1-4: how many anchors with a KNOWN slot make the network "ready" for a
 * position.
 *
 * THREE is the geometric minimum — two TDOAs for two unknowns — and it is
 * what the host allows as well (NET_MIN_PARTICIPANTS = 3 in uwb_host.py).
 * The two thresholds have to agree: with the firmware asking for four and
 * the host letting three through, a three-anchor network would be accepted
 * by the operator and then never produce a position.
 *
 * A three-anchor network is EXACTLY DETERMINED (no redundancy), so the
 * solve is a 2D estimate and its quality is discounted — see the quality
 * factor below. */
#define TAG_NET_READY_ANCHORS 3

/*============================================================================
 * One zone's solve
 *
 * M4: the anchors are bucketed by zone and each bucket is solved on its
 * own.  Two anchors of DIFFERENT zones live on different grids and in
 * different clock domains, so their TDOA is a distance difference of tens
 * of metres -- it passes every sanity window and drags the solution to a
 * place the tag has never been.  A bucket is therefore a CLOSED set: the
 * reference, the slot compensation and the clock ratio all come from the
 * SAME zone.
 *==========================================================================*/
typedef struct {
    bool     valid;
    int16_t  x_cm, y_cm, z_cm;
    uint16_t rms_cm;
    uint16_t q;
    uint8_t  flags;
    uint8_t  zone;
    int      n_valid;
    /* P2-4: the motion of the tag (see s_solve_flags2). */
    uint8_t  flags2;
    int16_t  vx_cm_s, vy_cm_s;   /* the velocity, or -- when VEL_VALID is 0
                                  * (P2-8) -- the MAGNITUDE the refused fit
                                  * claimed in vx, with vy = 0 */
    uint16_t age_ms;             /* the age of the MEASUREMENT (P2-7)    */
} TagZoneFix;

/*============================================================================
 * The acceptance window for a TDOA difference.
 *
 * Light covers 1 m in 3.3356 ns = 213.20 DTU (1 DTU = 15.65 ps), so the
 * window has to cover the largest legitimate path difference of the site.
 * The dominant error source (a beacon from a different TDMA round, 50 ms
 * = 3.19 M DTU) is removed by the cycle-id pairing -- and by this window
 * as a second line of defence.
 *
 * P2-4: the unit was the truncated 213 and the cap 100 m -- both too
 * tight for a site whose anchors are more than 100 m apart.  The value
 * now comes from shared_defines.h (213.20 DTU/m, kept at 1/1000
 * resolution).
 *
 * P2-3: the cap is now DERIVED FROM THE GEOMETRY of the solve instead of
 * being a magic constant.  A TDOA is a path difference between the tag
 * and two anchors, so it can never exceed the distance between those two
 * anchors -- the largest separation of the set is the exact upper bound.
 * The old fixed 150 m was wrong in both directions: far too wide for a
 * 20 m site (a broken timestamp of +-3 km still passed and poisoned the
 * solve) and still a magic number that had to be re-tuned per deployment.
 * The absolute cap below stays as the last line of defence for a set
 * whose geometry is unknown. */
#define TDOA_DTU_PER_M_MILLI  ((int64_t)DTU_PER_M_MILLI)  /* shared_defines.h */
#define TDOA_MAX_PATH_M        150LL     /* absolute cap: +-150 m of path    */
#define TDOA_MAX_DTU           ((TDOA_MAX_PATH_M * TDOA_DTU_PER_M_MILLI) / 1000LL)

/* The largest path difference the given anchor set can produce, in DTU.
 *
 * The bound is the largest distance between two anchors of the set; 5 m
 * of room are added for the timing noise (the TX departure error is up to
 * 255 DTU = 1.2 m of path, plus the RX jitter and the clock-rate error of
 * the slot compensation).
 *
 * D1 (stability plan): the conversion factor must be the one of the
 * CENTIMETRE, not the one of the metre.  `worst_cm` is in centimetres and
 * `DTU_PER_CM_MILLI` = 2132 means "1 cm = 2.132 DTU" (the shared
 * constant `DTU_PER_M_MILLI` = 213200 means "1 m = 213.2 DTU", i.e. it
 * must be divided by 100 before it is applied to a cm value).  The old
 * code used the metre constant on a centimetre value, which inflated the
 * gate by a factor of 100 and let geometrically impossible TDOAs through.
 * `TDOA_MAX_DTU` above is unaffected: it is computed from metres.
 *
 * `worst_cm_out` (may be NULL) returns the geometric bound without the
 * noise margin, for the diagnostic. */
static int64_t tdoa_cap_from_anchors(const dl_anchor_entry_t *a, int n,
                                     double *worst_cm_out)
{
    double worst_cm = 0.0;
    int i, j;
    for (i = 0; i < n; i++) {
        for (j = i + 1; j < n; j++) {
            double dx = (double)a[i].x_cm - (double)a[j].x_cm;
            double dy = (double)a[i].y_cm - (double)a[j].y_cm;
            double dz = (double)a[i].z_cm - (double)a[j].z_cm;
            double d = sqrt(dx * dx + dy * dy + dz * dz);
            if (d > worst_cm) worst_cm = d;
        }
    }
    if (worst_cm_out) *worst_cm_out = worst_cm;
    return (int64_t)((worst_cm + 500.0) * (double)DTU_PER_CM_MILLI / 1000.0);
}

/* Solve one zone's anchor set.  Returns true when the zone produced a
 * usable fix; the fix is written into *out either way. */
static bool tag_solve_zone(int zb, const int *set, int n_set, TagZoneFix *out)
{
    int i;
    uint32_t now_ms = HAL_GetTick();
    TagZoneBucket *z = &s_zones[zb];

    memset(out, 0, sizeof(*out));
    out->zone = z->zone_id;

    /* Solve counter for the diagnostic decimation (TAG_DIAG_DETAIL_EVERY).
     * The solve itself runs at 20 Hz; the detailed TDOA dump is 1 in 4. */
    static uint32_t s_zone_diag_ctr;
    uint32_t solve_n = s_zone_diag_ctr++;
    bool detail = ((solve_n % TAG_DIAG_DETAIL_EVERY) == 0);

    /* Build packed arrays for tdoa_solve:
     * Slot-based TDOA: toa_equiv = rx - slot × 6.25ms
     * This normalizes all beacons to slot=0 (the zone reference's TX time).
     * No anchor clock sync needed: Tag's local clock is the common reference.
     *
     * DTU bookkeeping (P0-4): one DW3000 device time unit is 15.65 ps, so
     * 1 µs = 63,898 DTU and one 6.25 ms TDMA slot = 6250 × 63898 =
     * 399,362,500 DTU.  The old constant (192,000) belonged to a 38.4
     * DTU/µs clock and was 3328× too small: the slot compensation could
     * never cancel the 0..43.75 ms spread between the slots, every TDOA was
     * rejected and the solver collapsed onto the centroid of the anchors. */
    #define DTU_PER_SLOT  ((int64_t)DL_SLOT_DTU_US * (int64_t)UUS_TO_DWT_TIME)

    /* ── Slot spacing is defined in the zone reference's clock, not ours ────
     * The anchors place their beacons on the reference's grid: anchor k
     * transmits at  G + slot_k × 6.25 ms  where G and the 6.25 ms are the
     * REFERENCE's clock.  Our own crystal differs from the reference's by
     * up to ±20 ppm, so 6.25 ms is 6.25 ms × f in our clock, where f is the
     * rate ratio (our clock)/(reference's clock).  Subtracting the nominal
     * 6.25 ms instead would leave a per-anchor error of
     * slot × 6.25 ms × 20 ppm = up to 875 ns ≈ 262 m at slot 7 — far above
     * the 0.67 ns the 20 cm target needs.  f is measured from the
     * reference's own beacon (its in-frame TX timestamp vs. our RX
     * timestamp) — one ratio per zone, never shared between zones. */
    double slot_rate = z->rate;
    if (!(slot_rate > 0.5 && slot_rate < 2.0)) slot_rate = 1.0;
    const int64_t slot_dtu_eff = (int64_t)((double)DTU_PER_SLOT * slot_rate);

    uint64_t toa_dtu[DL_MAX_TRACKED_ANCHORS];
    dl_anchor_entry_t anchors[DL_MAX_TRACKED_ANCHORS];
    int valid_idx[DL_MAX_TRACKED_ANCHORS];  /* tracker index for each valid anchor */
    /* R3: the weight of every measurement -- the inverse of the square of
     * its measured noise.  Index 0 is the reference anchor and carries no
     * measurement, so its value is ignored by the solver. */
    float prior_w[DL_MAX_TRACKED_ANCHORS];
    for (i = 0; i < DL_MAX_TRACKED_ANCHORS; i++) prior_w[i] = 1.0f;

    /* Select the anchors that can take part in the solve: they need a known
     * slot (otherwise their beacon cannot be placed on the grid) AND a
     * CONFIGURED coordinate (otherwise they contribute the distance to the
     * ORIGIN and drag the solution towards (0,0)).
     *
     * An anchor that is excluded stays in the table — the operator has to
     * SEE which anchor is the one without a coordinate — it just does not
     * enter the geometry. */
    int sel_idx[DL_MAX_TRACKED_ANCHORS];
    int n_sel = 0;
    int n_nocoord = 0;
    for (i = 0; i < n_set; i++) {
        int idx = set[i];
        if (s_trackers[idx].slot == 255) continue;
        if (!s_trackers[idx].coord_valid) { n_nocoord++; continue; }
        sel_idx[n_sel++] = idx;
    }
    if (n_nocoord) {
        static uint32_t s_n_nocoord_ctr;
        if ((s_n_nocoord_ctr++ % 20u) == 0u) {
            char dbg[72];
            sprintf(dbg, "NO_COORD z=%u n=%d excluded from the solve\r\n",
                    z->zone_id, n_nocoord);
            TAG_DIAG_SOLVE(dbg);
        }
    }

    /* ── P0-4: pairing rule ───────────────────────────────────────────────
     * The slot-compensated TDOA
     *     toa = rx_local - slot × 6.25 ms
     * cancels the round origin only when both beacons belong to the same
     * round — one round of skew is 50 ms = 3.19 M DTU and would poison every
     * pair it enters.
     *
     * The zone-reference path (the normal case) does NOT need a cycle
     * filter on the anchor SET: the per-anchor tdoa_avg was built in the
     * RX path out of pairs of the SAME round (there an anchor is only
     * paired with its own zone reference's TOA of an identical cycle_id),
     * so every sample inside the average is a round-consistent difference.
     *
     * Filtering the set by the cycle of each anchor's LAST frame used to
     * throw away every anchor whose last frame is one round old.  At
     * 20 Hz that is roughly half of them at any moment — and worse, it
     * could filter the REFERENCE out, which pushed the solve onto the
     * absolute-TOA path where rounds ARE mixed and the geometry is
     * meaningless. */
    int i2, j2, k2;
    uint16_t best_cycle_all = 0;
    int best_cnt_all = 0;

    /* Is the zone's reference (slot 0) among the slot-known anchors?  Its
     * beacon defines the round origin, so it is the reference of the good
     * path. */
    int ref_idx = -1;
    for (i2 = 0; i2 < n_sel; i2++) {
        if (s_trackers[sel_idx[i2]].rank == z->ref_rank) {
            ref_idx = sel_idx[i2];
            break;
        }
    }

    /* The legacy paths (no reference in the set) still need the cycle
     * filter: there the absolute TOAs are differenced, and only beacons of
     * the same round may be differenced against each other. */
    uint16_t best_cycle_sel = 0;
    int best_cnt_sel = 0;
    if (ref_idx < 0) {
        for (i2 = 0; i2 < n_sel; i2++) {
            uint16_t c = s_trackers[sel_idx[i2]].cycle_id;
            int cnt = 0;
            for (j2 = 0; j2 < n_sel; j2++)
                if (s_trackers[sel_idx[j2]].cycle_id == c) cnt++;
            if (cnt > best_cnt_sel) { best_cnt_sel = cnt; best_cycle_sel = c; }
        }
        k2 = 0;
        for (i2 = 0; i2 < n_sel; i2++) {
            int idx = sel_idx[i2];
            if (s_trackers[idx].cycle_id == best_cycle_sel) {
                sel_idx[k2++] = idx;
            } else {
                s_n_cycle_mismatch++;
            }
        }
        n_sel = k2;
    }

    /* P2-3: the acceptance window of THIS solve, derived from its own
     * geometry.  Every anchor of the set has a configured coordinate (the
     * selection above dropped the ones without), so the largest distance
     * between two of them is the largest path difference the set can
     * possibly produce -- and therefore the exact bound of a sane TDOA.
     * The absolute cap stays as the backstop for a degenerate set. */
    int64_t tdoa_limit_dtu = TDOA_MAX_DTU;
    if (n_sel >= 2) {
        dl_anchor_entry_t geo[DL_MAX_TRACKED_ANCHORS];
        int n_geo = 0;
        double worst_cm = 0.0;
        for (i2 = 0; i2 < n_sel; i2++)
            geo[n_geo++] = s_trackers[sel_idx[i2]].pos;
        tdoa_limit_dtu = tdoa_cap_from_anchors(geo, n_geo, &worst_cm);
        if (tdoa_limit_dtu > TDOA_MAX_DTU) tdoa_limit_dtu = TDOA_MAX_DTU;
        if (tdoa_limit_dtu < 0) tdoa_limit_dtu = 0;
        /* D1 前置动作: print the gate and the geometric bound, so the
         * residual distribution can be measured on the hardware before
         * the 5 m margin is narrowed.
         *
         * Throttled to 1 Hz: the tag solves at 20 Hz, and a print that
         * outlasts the RX window overruns the DW3000's one-frame-deep
         * buffer (see the ANCHOR_DIAG_EVERY note in the anchor). */
        {
            static uint32_t s_last_cap_ms;
            uint32_t now_ms = HAL_GetTick();
            if (now_ms - s_last_cap_ms > 1000u) {
                char dbg[80];
                s_last_cap_ms = now_ms;
                sprintf(dbg, "TDOA_CAP n=%d worst_cm=%.0f lim=%ld dtu\r\n",
                        n_geo, worst_cm, (long)tdoa_limit_dtu);
                TAG_DIAG_SOLVE(dbg);
            }
        }
    }

    for (i2 = 0; i2 < n_set; i2++) {
        uint16_t c = s_trackers[set[i2]].cycle_id;
        int cnt = 0;
        for (j2 = 0; j2 < n_set; j2++)
            if (s_trackers[set[j2]].cycle_id == c) cnt++;
        if (cnt > best_cnt_all) { best_cnt_all = cnt; best_cycle_all = c; }
    }

    int n_valid;
    bool use_slot_compensation = (n_sel >= 3);
    /* P1-2: were the TDOA values taken from the multi-cycle average? */
    bool use_avg = false;

    if (use_slot_compensation) {
        /* ── Slot-compensated TDOA ────────────────────────────────────────
         * toa_equiv = rx - slot × 6.25 ms (normalizes all to slot=0)
         * Works when the anchors are in the zone reference's TDMA table. */

        /* Reference = the zone reference when it is in the set (its beacon
         * defines the round origin); otherwise the anchor with the lowest
         * slot. */
        bool ref_is_zoneref = (ref_idx >= 0);
        if (ref_is_zoneref) {
            /* The zone reference is DESIGNATED by the gateway and owns
             * slot 0 of the zone's grid -- the tag does not get to choose
             * it.  Its noise enters every TDOA of the zone in COMMON MODE
             * (each TDOA is a difference against it), which is exactly why
             * the noise of every anchor is measured against THAT origin
             * and why the common part is left in the weights below: it is
             * the same for all of them, so it does not distort their
             * relative weight, and taking it out would claim a quietness
             * the data does not support. */
            ref_idx = ref_idx;
        } else {
            ref_idx = sel_idx[0];
            for (i = 1; i < n_sel; i++) {
                if (s_trackers[sel_idx[i]].slot < s_trackers[ref_idx].slot) {
                    ref_idx = sel_idx[i];
                }
            }
            /* R3-4: the origin's own noise enters EVERY TDOA of the set in
             * common mode, so when the tag has the choice the QUIETEST
             * anchor becomes the origin -- the old rule (lowest slot) is
             * kept only for the anchors whose noise is unknown, which is
             * the case when the zone reference was never heard (there is
             * then no difference to measure the noise of).
             *
             * The noise estimates in question were measured against the
             * zone reference; the part the reference contributed is common
             * to all of them, so their ORDER is still the anchors' own
             * quietness. */
            {
                int   quiet = -1;
                float quiet_sigma = 0.0f;
                for (i = 0; i < n_sel; i++) {
                    int   idx = sel_idx[i];
                    float sg  = s_trackers[idx].tdoa_win.sigma_cm;
                    if (s_trackers[idx].tdoa_win.n < DL_TDOA_SIGMA_MIN_SAMPLES) continue;
                    if (!(sg > 0.0f)) continue;
                    if (quiet < 0 || sg < quiet_sigma) {
                        quiet = idx;
                        quiet_sigma = sg;
                    }
                }
                if (quiet >= 0) ref_idx = quiet;
            }
        }

        uint8_t ref_slot = s_trackers[ref_idx].slot;

        if (ref_is_zoneref) {
            /* Every value is a difference against the zone reference, so the
             * reference is the origin and the solver sees the same TDOAs as
             * before.
             *
             * The value used is the multi-round average (P1-2): each of its
             * samples was paired with the reference's TOA of the SAME round
             * in the RX path, so the average is round-consistent by
             * construction and needs no cycle filter — while it also
             * removes the per-frame RX jitter, which is the dominant noise
             * term at a 6.25 ms slot spacing. */
            use_avg = true;
            toa_dtu[0] = 0;
            anchors[0] = s_trackers[ref_idx].pos;
            valid_idx[0] = ref_idx;

            n_valid = 1;
            for (i = 0; i < n_sel; i++) {
                int idx = sel_idx[i];
                if (idx == ref_idx) continue;
                if (!s_trackers[idx].tdoa_valid) continue;

                int64_t tdoa_dtu = s_trackers[idx].tdoa_win.mean;
                if (tdoa_dtu > tdoa_limit_dtu || tdoa_dtu < -tdoa_limit_dtu) continue;
                s_n_pair++;

                toa_dtu[n_valid] = (uint64_t)(int64_t)tdoa_dtu;
                anchors[n_valid] = s_trackers[idx].pos;
                valid_idx[n_valid] = idx;
                /* R3: this measurement is worth 1/sigma^2 -- a quiet
                 * anchor pulls the solution, a noisy one only votes. */
                prior_w[n_valid] = dl_tdoa_win_weight(s_trackers[idx].tdoa_win.sigma_cm);
                n_valid++;
            }
        } else {
            /* The reference is not in the set: the absolute TOAs have to be
             * used (no averaging possible). */
            /* The departure error is taken off here as well, so that the
             * reference anchor and the others are on the same footing. */
            {
                int64_t ref_toa = (int64_t)s_trackers[ref_idx].last_rx_ts
                                - (int64_t)ref_slot * slot_dtu_eff;
                if (s_trackers[ref_idx].tx_err_valid) {
                    ref_toa -= (int64_t)s_trackers[ref_idx].tx_err;
                }
                toa_dtu[0] = (uint64_t)ref_toa;
            }
            anchors[0] = s_trackers[ref_idx].pos;
            valid_idx[0] = ref_idx;

            n_valid = 1;
            for (i = 0; i < n_sel; i++) {
                int idx = sel_idx[i];
                if (idx == ref_idx) continue;

                uint8_t k_slot = s_trackers[idx].slot;
                uint64_t rx_k = s_trackers[idx].last_rx_ts;
                int64_t toa_equiv = (int64_t)rx_k - (int64_t)k_slot * slot_dtu_eff;
                if (s_trackers[idx].tx_err_valid) {
                    toa_equiv -= (int64_t)s_trackers[idx].tx_err;
                }
                int64_t tdoa_dtu = toa_equiv - (int64_t)toa_dtu[0];

                if (tdoa_dtu > tdoa_limit_dtu || tdoa_dtu < -tdoa_limit_dtu) continue;
                s_n_pair++;

                toa_dtu[n_valid] = (uint64_t)toa_equiv;
                anchors[n_valid] = s_trackers[idx].pos;
                valid_idx[n_valid] = idx;
                n_valid++;
            }
        }
    } else {
        /* ── Fallback: raw RX TDOA (no slot compensation) ─────────────────
         * The anchors have no known slot (slot = 255 — the zone reference
         * has not closed the DS-TWR round trip with them yet), so the slot
         * offset cannot be subtracted.  The raw difference is only valid
         * within ONE cycle, so the same-cycle filter is applied here too. */
        if (best_cnt_all < 3) {
            /* Fewer than three anchors in one cycle — a solve would be
             * geometrically degenerate, so report and wait for the next
             * cycle instead of mixing cycles. */
            { char dbg[56];
              sprintf(dbg, "TDOA_CYCLE_WAIT z=%u n=%d\r\n", z->zone_id, best_cnt_all);
              TAG_DIAG_SOLVE(dbg); }
            return false;
        }

        /* P2-3: the raw fallback needs a window of its own -- the set it
         * works on is NOT the slot-known set, it is the off-grid anchors of
         * the dominant cycle.  It is derived from their coordinates, the
         * same way as above.
         *
         * An anchor WITHOUT a coordinate is dropped here as well: it would
         * enter the solve at the origin (0,0,0) and drag the whole
         * solution towards the origin.  The slot-compensated path has
         * always dropped those.
         *
         * D2 (stability plan): the gate must NEVER fall back to the
         * absolute 150 m cap.  The raw RX difference is only meaningful
         * inside ONE cycle and its real magnitude is a few metres, so the
         * +-150 m window is no gate at all: a cross-cycle difference of
         * ~1.4e9 DTU used to pass it and poison the solve.  When the
         * geometry cannot produce a gate (fewer than two anchors with a
         * coordinate, or one anchor without a coordinate) the round is
         * abandoned instead of solved with a meaningless window. */
        int64_t tdoa_limit_raw = TDOA_MAX_DTU;
        {
            dl_anchor_entry_t geo[DL_MAX_TRACKED_ANCHORS];
            int n_geo = 0;
            int n_nocoord_raw = 0;
            for (i = 0; i < n_set; i++) {
                int idx = set[i];
                if (s_trackers[idx].cycle_id != best_cycle_all) continue;
                if (!s_trackers[idx].coord_valid) { n_nocoord_raw++; continue; }
                geo[n_geo++] = s_trackers[idx].pos;
            }
            if (n_geo < 2) {
                { char dbg[64];
                  sprintf(dbg, "TDOA_CYCLE_WAIT z=%u raw geo=%d\r\n",
                          z->zone_id, n_geo);
                  TAG_DIAG_SOLVE(dbg); }
                return false;
            }
            if (n_nocoord_raw > 0) {
                { char dbg[64];
                  sprintf(dbg, "TDOA_CYCLE_WAIT z=%u raw nocoord=%d\r\n",
                          z->zone_id, n_nocoord_raw);
                  TAG_DIAG_SOLVE(dbg); }
                return false;
            }
            {
                double worst_cm = 0.0;
                tdoa_limit_raw = tdoa_cap_from_anchors(geo, n_geo, &worst_cm);
                if (tdoa_limit_raw > TDOA_MAX_DTU) tdoa_limit_raw = TDOA_MAX_DTU;
                if (tdoa_limit_raw < 0) tdoa_limit_raw = 0;
                { char dbg[80];
                  sprintf(dbg, "TDOA_CAP_RAW n=%d worst_cm=%.0f lim=%ld dtu\r\n",
                          n_geo, worst_cm, (long)tdoa_limit_raw);
                  TAG_DIAG_SOLVE(dbg); }
            }
        }

        ref_idx = -1;
        for (i = 0; i < n_set; i++) {
            int idx = set[i];
            if (s_trackers[idx].cycle_id == best_cycle_all
                && s_trackers[idx].slot == 255) {
                ref_idx = idx;
                break;
            }
        }
        if (ref_idx < 0) {
            /* No off-grid anchor in the dominant cycle — the raw fallback
             * would mix a slot-compensated anchor into the difference. */
            { char dbg[56];
              sprintf(dbg, "TDOA_CYCLE_WAIT z=%u n=%d\r\n", z->zone_id, best_cnt_all);
              TAG_DIAG_SOLVE(dbg); }
            return false;
        }
        if (!s_trackers[ref_idx].coord_valid) {
            /* The reference of the raw fallback has no coordinate: it would
             * enter the solve at the origin.  Say so instead of waiting
             * for a cycle that will not help. */
            { char dbg[64];
              sprintf(dbg, "NO_COORD ref z=%u R%d excluded from the solve\r\n",
                      z->zone_id, s_trackers[ref_idx].rank);
              TAG_DIAG_SOLVE(dbg); }
            return false;
        }
        toa_dtu[0] = s_trackers[ref_idx].last_rx_ts;
        anchors[0] = s_trackers[ref_idx].pos;
        valid_idx[0] = ref_idx;

        n_valid = 1;
        for (i = 0; i < n_set; i++) {
            int idx = set[i];
            if (idx == ref_idx) continue;
            if (s_trackers[idx].cycle_id != best_cycle_all) {
                s_n_cycle_mismatch++;
                continue;
            }
            /* Only OFF-GRID anchors may take part in the raw difference.
             *
             * The raw RX difference contains the TX departure error of BOTH
             * beacons (the reference's tx_err alone is up to 255 DTU = 1.2 m
             * of path), and the slot compensation is exactly what removes
             * it.  Mixing an on-grid anchor (the reference has slot 0) into
             * the difference therefore injects a pseudo TDOA of up to a
             * metre that passes the +-150 m window and poisons the solve. */
            if (s_trackers[idx].slot != 255) continue;
            /* No coordinate, no anchor: it would sit at the origin and
             * drag the solution towards (0,0). */
            if (!s_trackers[idx].coord_valid) continue;

            int64_t tdoa_dtu = (int64_t)(s_trackers[idx].last_rx_ts - toa_dtu[0]);
            if (tdoa_dtu > tdoa_limit_raw || tdoa_dtu < -tdoa_limit_raw) continue;
            s_n_pair++;

            toa_dtu[n_valid] = s_trackers[idx].last_rx_ts;
            anchors[n_valid] = s_trackers[idx].pos;
            valid_idx[n_valid] = idx;
            n_valid++;
        }
    }

    /* P1-7: the diagnostics are printed BEFORE the "not enough anchors"
     * early exit — a solve that is silently dropped looks exactly like a
     * solve that never ran, and there is no way to tell the two apart on
     * the bench. */
    /* Debug: print raw TDOA values (1 solve in TAG_DIAG_DETAIL_EVERY).
     * The buffer is 288 bytes: the worst case is 8 anchors x (" R" + 5-digit
     * id + "=" + 14-digit signed DTU difference) plus a 40-byte header, i.e.
     * ~220 bytes — the old 128-byte buffer could overflow it. */
    if (detail) {
      char dbg[288]; int pos = 0;
      pos += sprintf(dbg + pos, "TDOA_DBG Z=%u REF=R%d TOA=%llu",
          z->zone_id, s_trackers[ref_idx].rank, (unsigned long long)toa_dtu[0]);
      for (i = 1; i < n_valid; i++) {
          /* R3: the measured noise of this TDOA (in cm) travels with it --
           * it is what the weight was built from. */
          pos += sprintf(dbg + pos, " R%d=%lld s%.0f",
              anchors[i].id,
              (long long)((int64_t)toa_dtu[i] - (int64_t)toa_dtu[0]),
              (double)s_trackers[valid_idx[i]].tdoa_win.sigma_cm);
      }
      pos += sprintf(dbg + pos, "\r\n");
      TAG_DIAG_FRAME(dbg); }

    /* P0-4 summary: how many pairs were formed and how many beacons had to
     * be dropped because they belonged to a different TDMA cycle.  A rising
     * mismatch counter means the anchors are not on one common grid.
     *
     * R3: the noise of the zone travels with it — the worst anchor's sigma
     * (in cm) and the number of samples the 3-sigma gate threw away.  A
     * rising rejection counter means the link is noisy even though the
     * solve still looks clean. */
    { char dbg[176]; int pos = 0;
      float sig_worst = 0.0f;
      uint16_t rej_total = 0;
      for (i = 0; i < n_sel; i++) {
          int idx = sel_idx[i];
          if (s_trackers[idx].tdoa_win.sigma_cm > sig_worst) {
              sig_worst = s_trackers[idx].tdoa_win.sigma_cm;
          }
          rej_total += s_trackers[idx].tdoa_win.rej;
      }
      pos += sprintf(dbg + pos, "TSUM Z=%u n_act=%d n_sel=%d n=%d pair=%u mism=%u cyc=%u ref=R%d",
          z->zone_id, n_set, n_sel, n_valid, (unsigned)s_n_pair,
          (unsigned)s_n_cycle_mismatch,
          (unsigned)s_trackers[ref_idx].cycle_id,
          s_trackers[ref_idx].rank);
      if (n_nocoord) pos += sprintf(dbg + pos, " nocoord=%d", n_nocoord);
      pos += sprintf(dbg + pos, " avg=%d sig=%.0f rej=%u\r\n",
                     use_avg ? 1 : 0, (double)sig_worst, (unsigned)rej_total);
      TAG_DIAG_SOLVE(dbg); }

    /* Per-anchor cycle id of the selected set — the fastest way to see
     * which anchor is one round behind.  Sampled 1 solve in 4. */
    if (detail) {
      char dbg[128]; int pos = 0;
      pos += sprintf(dbg + pos, "TSUM_CYC Z=%u", z->zone_id);
      for (i = 0; i < n_sel && pos < 100; i++) {
          int idx = sel_idx[i];
          pos += sprintf(dbg + pos, " R%u:c%u",
              s_trackers[idx].rank, (unsigned)s_trackers[idx].cycle_id);
      }
      pos += sprintf(dbg + pos, "\r\n");
      TAG_DIAG_FRAME(dbg); }

    if (n_valid < 3) {
        { char dbg[72];
          sprintf(dbg, "TSUM Z=%u n=%d SKIP need 3 anchors\r\n", z->zone_id, n_valid);
          TAG_DIAG_SOLVE(dbg); }
        return false;
    }

    /* P1-4: the network is only "ready" when enough anchors are on the
     * grid with a KNOWN slot.  Until then the solve would collapse onto
     * the centroid of the anchors — that looks like a position on the map
     * but is not one, and it hides the real problem (the network is not
     * formed).  So say what is missing instead of publishing a number.
     *
     * The UWB report is NOT stopped: the tag keeps sending its 0xE3 frame
     * with the "no quality" marker (65535), so it stays visible on the
     * host as an online device that has no position yet. */
    if (n_sel < TAG_NET_READY_ANCHORS) {
        int wait_slot = 255;
        for (i2 = 0; i2 < n_sel; i2++) {
            int sl = s_trackers[sel_idx[i2]].slot;
            if (sl < wait_slot) wait_slot = sl;   /* the lowest slot = the reference */
        }
        { char dbg[88];
          sprintf(dbg, "WAIT NET Z=%u n=%d/%d slot=%d nocoord=%d\r\n",
                  z->zone_id, n_sel, TAG_NET_READY_ANCHORS, wait_slot, n_nocoord);
          TAG_DIAG_SOLVE(dbg); }
        return false;
    }

    float x_cm = 0, y_cm = 0, z_cm = 0, rms = 0;
    uint8_t n_inlier = 0;
    /* R7-M: which branch of the solver produced the answer.  It is the only
     * way the caller can tell "the height was never observable" from "the
     * 3D solve was refused" -- two very different things to see in the
     * field. */
    uint8_t solve_mode = DL_SOLVE_MODE_3D;
    /* R7-M3 / P0-M3: the outcome of the TRACKED solve -- the position as it
     * is published (the height may be a measured one, a held one or the
     * plane of the anchors) and the state of the height behind it. */
    dl_tdoa_result_t res;

    /* ── P1-4: one epoch for the whole frame ─────────────────────────────
     *
     * The anchors of one frame do NOT all measure the same instant: one
     * window may hold the rounds of the last 50 ms while another holds
     * the rounds of 200 ms ago (a missed round, a sample the 3-sigma gate
     * rejected, an anchor that came online late).  Their TDOAs therefore
     * describe DIFFERENT positions of the tag -- 100 ms of mismatch is
     * 25 cm of equivalent TDOA error at 2.5 m/s, as big as the noise.
     *
     * Every anchor's TDOA is therefore brought to the COMMON EPOCH -- the
     * epoch of the freshest full window -- before the solve:
     *
     *     TDOA_k(t_common) = mean_k + (û_k − û_ref) · v · (t_common − t_k)
     *
     * The velocity is the FITTED one (the same fit that decides whether
     * the position may be moved at all -- significance, residual,
     * geometry): the anchor's own drift would also carry whatever else
     * makes that series move (a TX delay that drifts, a multipath that
     * wanders), and extrapolating that would amplify the wander.  The
     * fitted velocity is ONE motion for all the anchors, so the
     * correction moves their TDOAs onto the same instant and nothing
     * else.
     *
     * The velocity needs the directions û, and the directions need the
     * position -- so the frame is solved TWICE: once with the raw TDOAs
     * (that solve is thrown away; it runs on a COPY of the seed and of
     * the height state, so the real state is untouched), and once with
     * the TDOAs that are all on the same epoch.  When the fit refuses
     * the velocity, nothing is moved: the TDOAs keep their own epochs and
     * the position stays where the measurements put it.
     *
     * The COMMON EPOCH is the one the age is measured from as well (see
     * the motion block below), so the position the solver returns belongs
     * to that instant and the extrapolation to the present starts there. */
    float epoch_common_ms = 0.0f;
    if (use_avg) {
        uint8_t n_best = 0u;
        for (i = 1; i < n_valid; i++) {
            int tidx = valid_idx[i];
            uint8_t wn = s_trackers[tidx].tdoa_win.n;
            float e = s_trackers[tidx].tdoa_win.epoch_ms;
            if (wn < 1u) continue;
            if (wn > n_best) { n_best = wn; epoch_common_ms = e; }
            else if (wn == n_best && e > epoch_common_ms) { epoch_common_ms = e; }
        }
    }
    if (use_avg && epoch_common_ms > 0.0f &&
        n_valid >= (int)DL_MOTION_MIN_EQUATIONS + 1) {
        dl_tdoa_result_t res1;
        dl_tdoa_seed_t  seed1 = z->solve_seed;
        dl_tdoa_track_t track1 = z->solve_track;
        dl_motion_t mv1;
        float ux1[DL_MAX_TRACKED_ANCHORS], uy1[DL_MAX_TRACKED_ANCHORS];
        float ax1[DL_MAX_TRACKED_ANCHORS], ay1[DL_MAX_TRACKED_ANCHORS];
        float az1[DL_MAX_TRACKED_ANCHORS];
        float dr1[DL_MAX_TRACKED_ANCHORS], ds1[DL_MAX_TRACKED_ANCHORS];
        uint8_t wn1[DL_MAX_TRACKED_ANCHORS];
        int r1 = tdoa_solve_tracked(anchors, toa_dtu, (uint8_t)n_valid,
                                    &seed1, prior_w, &track1, &res1);
        if (r1 >= 0) {
            for (i = 0; i < n_valid; i++) {
                int tidx = valid_idx[i];
                ax1[i] = (float)anchors[i].x_cm;
                ay1[i] = (float)anchors[i].y_cm;
                az1[i] = (float)anchors[i].z_cm;
                dr1[i] = s_trackers[tidx].tdoa_win.drift_cms;
                ds1[i] = s_trackers[tidx].tdoa_win.drift_sig_cms;
                wn1[i] = s_trackers[tidx].tdoa_win.n;
            }
            if (dl_motion_estimate(ax1, ay1, az1, dr1, ds1, wn1,
                                   (uint8_t)n_valid,
                                   res1.x_cm, res1.y_cm, res1.z_cm,
                                   res1.z_valid ? 1 : 0, &mv1, ux1, uy1)) {
                for (i = 1; i < n_valid; i++) {
                    int tidx = valid_idx[i];
                    float e = s_trackers[tidx].tdoa_win.epoch_ms;
                    float aligned = dl_motion_align_dtu(
                                        (float)(int64_t)toa_dtu[i],
                                        ux1[i], uy1[i], ux1[0], uy1[0],
                                        mv1.vx_cm_s, mv1.vy_cm_s,
                                        e, epoch_common_ms);
                    toa_dtu[i] = (uint64_t)(int64_t)lrintf(aligned);
                }
            }
        }
    }
    /* The seed belongs to THIS zone -- see TagZoneBucket.solve_seed.
     * R3: the solve is the NOISE-WEIGHTED one -- every measurement
     * carries the weight of its measured quietness.
     * R7-M3 / P0-M3: the solve is the TRACKED one -- it also keeps the
     * state of the height (see TagZoneBucket.solve_track). */
    int ret = tdoa_solve_tracked(anchors, toa_dtu, (uint8_t)n_valid,
                                 &z->solve_seed, prior_w,
                                 &z->solve_track, &res);
    if (ret < 0) return false;

    x_cm = res.x_cm; y_cm = res.y_cm; z_cm = res.z_cm;
    rms = res.rms_cm; n_inlier = res.n_inlier;
    solve_mode = res.mode;

    /* ── P0-M1: motion compensation ─────────────────────────────────────
     *
     * The TDOA the solver was given is the MEAN of a window of eight
     * rounds, so it describes the tag as it was 175 ms ago.  A tag on a
     * robot at 250 cm/s is therefore reported 44 cm behind where it
     * really is -- and that is not noise, it is a systematic lag that
     * grows with the speed.
     *
     * The window carries the drift of each TDOA series, as a RATE in
     * cm/s (P1-3: the samples are not one per round -- a round can be
     * missed and a sample can be rejected -- so the drift is divided by
     * the time that really passed), and the drift of a difference of
     * paths is a linear equation in the velocity of the tag:
     *
     *     d(TDOA_k)/dt = (û_k − û_ref) · v
     *
     * so with three anchors besides the reference the velocity is fitted
     * (tdoa_motion.h) and the position is moved forward to the present:
     *
     *     p_report = p_solve + v · age
     *
     * The age is the REAL distance between the epoch of the window's
     * mean and now -- the window's mean belongs to the MEAN of the epochs
     * of its samples, and the newest sample was pushed when its frame
     * arrived, which is up to a round before this solve.
     *
     * The HEIGHT is not moved: the vertical velocity is not observable
     * from a network whose anchors hang at similar heights, and a wrong z
     * is worse than a stale one.
     *
     * Only the windowed path has this lag (the absolute-TOA path and the
     * raw fallback use the current frame), so only that path is
     * compensated.  When the velocity cannot be fitted -- too few
     * anchors, a one-dimensional geometry, a residual that says the
     * model does not describe the data -- nothing is moved: a stale
     * position is better than a confidently wrong one. */
    float motion_vx = 0.0f, motion_vy = 0.0f, motion_age_ms = 0.0f;
    float motion_speed_cm_s = 0.0f;
    uint8_t motion_flags2 = 0;
    {
        float ax[DL_MAX_TRACKED_ANCHORS];
        float ay[DL_MAX_TRACKED_ANCHORS];
        float az[DL_MAX_TRACKED_ANCHORS];
        float   dr[DL_MAX_TRACKED_ANCHORS];   /* the drift, cm/s          */
        float   ds[DL_MAX_TRACKED_ANCHORS];   /* the noise of that drift  */
        uint8_t  wn[DL_MAX_TRACKED_ANCHORS];
        dl_motion_t mv;
        int k3;

        for (k3 = 0; k3 < n_valid; k3++) {
            int tidx = valid_idx[k3];
            ax[k3] = (float)anchors[k3].x_cm;
            ay[k3] = (float)anchors[k3].y_cm;
            az[k3] = (float)anchors[k3].z_cm;
            dr[k3] = s_trackers[tidx].tdoa_win.drift_cms;
            ds[k3] = s_trackers[tidx].tdoa_win.drift_sig_cms;
            wn[k3] = s_trackers[tidx].tdoa_win.n;
        }
        /* P2-4: the fit is asked for even when it is going to be refused,
         * because a refusal is worth REPORTING: a fit that says the tag
         * goes faster than a robot can is a fit that does not describe
         * the data, and the operator has to be able to see that it
         * happened (DL_POS2_FLAG_SPEED_CAPPED). */
        if (use_avg) {
            int fit_ok = dl_motion_estimate(ax, ay, az, dr, ds, wn,
                                            (uint8_t)n_valid,
                                            x_cm, y_cm, z_cm,
                                            res.z_valid ? 1 : 0, &mv,
                                            NULL, NULL);
            if (mv.overflow) motion_flags2 |= DL_POS2_FLAG_SPEED_CAPPED;
            /* P3-12: WHY the fit was refused (or not), in three bits of
             * the second flag byte.  NONE (0) while the fit is good, so a
             * good frame carries no extra bits. */
            motion_flags2 |= (uint8_t)((mv.reject & 0x07u)
                                       << DL_POS2_FLAG_REJECT_SHIFT);
            /* The age is ONE value (P1-4/P1-5): the epoch of the window
             * with the MOST samples -- the best-conditioned measurement
             * of the frame.  When several windows have the same number of
             * samples, the FRESHEST of them is used: that epoch is the
             * COMMON EPOCH every anchor's TDOA is brought to (P1-4), so
             * it is the instant the reported position is measured from.
             *
             * It is not the average of the ages -- an average is an
             * instant at which nothing was measured -- and it is not
             * "half a window" either: the age is the REAL distance
             * between the epoch and now, so it also contains the time
             * between the newest sample and the report (P1-5).
             *
             * The epoch itself was chosen above, where the TDOAs were
             * brought to it -- the two must be the SAME instant. */
            float ep_use = epoch_common_ms;
            int   age_n = 0;
            for (k3 = 1; k3 < n_valid; k3++) {
                if (wn[k3] < 1u) continue;
                age_n++;
            }
            /* P2-7: the age is the age of the MEASUREMENT, and it does not
             * depend on the velocity fit.
             *
             * It used to be computed INSIDE the "the fit was accepted"
             * branch, so a frame whose fit was refused reported age = 0 --
             * and the position of that frame is just as old as ever (it
             * was solved from the same window, it was simply not carried
             * forward).  A consumer that read age = 0 as "this position is
             * fresh" was told the opposite of the truth.
             *
             * So the age is measured first, on its own, and the fit only
             * decides whether the position is CARRIED FORWARD by it.  The
             * field therefore means one thing in every frame: "the age of
             * the measurement this position was solved from".  Whether the
             * position was also moved by it is the EXTRAPOLATED flag's
             * business, not the age's. */
            if (age_n > 0 && ep_use > 0.0f) {
                motion_age_ms = dl_motion_age_since(ep_use, HAL_GetTick());
            }
            /* P2-8: the MAGNITUDE of the fit, whether it was used or
             * refused.  It is the only thing that tells "the tag is quick"
             * from "the fit fell apart" -- see the note on the field in
             * downlink_protocol.h. */
            motion_speed_cm_s = mv.speed_cm_s;
            if (fit_ok && age_n > 0)
            {
                float carry_cm;
                motion_vx = mv.vx_cm_s;
                motion_vy = mv.vy_cm_s;
                x_cm += motion_vx * motion_age_ms / 1000.0f;
                y_cm += motion_vy * motion_age_ms / 1000.0f;
                /* P1-2: the velocity is a REAL fit -- say so, and say it
                 * independently of how far the position was moved.  A
                 * consumer may use the velocity (an arrow, a dead
                 * reckoning) without having to call the position an old
                 * fix. */
                motion_flags2 |= DL_POS2_FLAG_VEL_VALID;
                /* ... and the position was CARRIED FORWARD -- but only say
                 * so when the displacement is worth saying.  A point that
                 * moved a centimetre is not "an old fix pushed forward",
                 * and a flag that says so on every frame of every tag
                 * loses its diagnostic value. */
                carry_cm = sqrtf(motion_vx * motion_vx + motion_vy * motion_vy)
                           * motion_age_ms / 1000.0f;
                if (carry_cm > DL_POS2_EXTRAP_MIN_CM) {
                    motion_flags2 |= DL_POS2_FLAG_EXTRAPOLATED;
                }
            }
        }
    }

    /* R7-M: the mode goes into the log, ALWAYS and not only when it is
     * bad.  A 2D fix looks exactly like a 3D one in the report unless the
     * reader knows what to look at, and "the height is the anchor plane"
     * is a perfectly normal thing to see in a warehouse where the anchors
     * hang at the same height.  The one case that has to stand out is the
     * FALLBACK: the 3D solve was refused, so the network's geometry was
     * not fit for a 3D fix and no amount of waiting will change that. */
    {
        const char *mname;
        switch (solve_mode) {
            case DL_SOLVE_MODE_3D:          mname = "3D";          break;
            case DL_SOLVE_MODE_2D_COPLANAR: mname = "2D-COPLANAR"; break;
            case DL_SOLVE_MODE_2D_FEW:      mname = "2D-FEW";      break;
            default:                        mname = "2D-FALLBACK"; break;
        }
        /* (R7-M2 / P1-A) A 3D solve whose height was too uncertain to be
         * published as a measurement: the position is a 3D one, the height
         * is not a measurement.
         *
         * (R7-M3 / P0-M3) The height has a state of its own, and the log
         * says which one this frame is in:
         *   "3D"      the height was measured in this frame,
         *   "3D-z?"   the 3D fit ran but its height was too uncertain,
         *   "3D-z!"   the height is the last MEASURED one (held),
         *   "2D-z!"   the fit is horizontal and the height is held,
         *   "2D-z^"   the fit is horizontal and the height is the plane of
         *             the anchors -- no height has ever been measured. */
        if (res.z_held) {
            mname = (solve_mode == DL_SOLVE_MODE_3D) ? "3D-z!" : "2D-z!";
        } else if (res.z_uncertain) {
            mname = (solve_mode == DL_SOLVE_MODE_3D) ? "3D-z?" : "2D-z?";
        } else if (res.z_reference) {
            mname = "2D-z^";
        }
        { char dbg[160];
          sprintf(dbg, "TSLV Z=%u mode=%s n=%d inl=%d rms=%.1f x=%.0f y=%.0f z=%.0f nc=%u rj=%u/%.0f v=%.0f/%.0f a=%.0f\r\n",
                  z->zone_id, mname, n_valid, n_inlier, (double)rms,
                  (double)x_cm, (double)y_cm, (double)z_cm,
                  (unsigned)(res.no_converge ? 1u : 0u),
                  (unsigned)res.rej3, (double)res.rej3_rms_cm,
                  (double)motion_vx, (double)motion_vy,
                  (double)motion_age_ms);
          TAG_DIAG_SOLVE(dbg); }
    }

    /* THE QUALITY SCALE.
     *
     * The score is a PRODUCT of four factors, all on 0..1000:
     *
     *     q_residual = 1000 * clamp(1 - rms_cm/50, 0, 1)
     *     q_inliers  = 1000 * n_inlier / n_measurements
     *     q_redund   = 500 (2 measurements) / 750 (3) / 1000 (4 or more)
     *     q_noise    = the noise of the measurements (R3)
     *     q          = q_residual * q_inliers * q_redund * q_noise / 1e9
     *
     * so 1000 is the best possible fix and 0 is worthless.  A fix that is
     * geometrically tight but rests on two of six measurements does not
     * score well.
     *
     * Before this was pinned down the tag sent the residual in MILLIMETRES
     * under the name "quality", so a big number meant a BAD fix -- while
     * the host read the same number as "higher is better" and therefore
     * threw the good fixes away and kept the bad ones.  One scale, one
     * meaning, from here on.
     *
     * n_measurements = n_valid - 1: every anchor but the reference one
     * produces a TDOA measurement. */
    {
        float q_r, q_n, q_red, q_noise, q;
        int n_meas = (int)n_valid - 1;

        q_r = 1000.0f * (1.0f - rms / (float)DL_POS_RMS_ZERO_CM);
        if (q_r < 0.0f) q_r = 0.0f;
        if (q_r > 1000.0f) q_r = 1000.0f;

        if (n_meas > 0) {
            q_n = 1000.0f * (float)n_inlier / (float)n_meas;
        } else {
            q_n = 0.0f;
        }
        if (q_n > 1000.0f) q_n = 1000.0f;

        /* REDUNDANCY — the third factor.
         *
         * A three-anchor network is EXACTLY DETERMINED: two TDOAs for two
         * unknowns, with nothing left over to detect a bad measurement.  A
         * noisy TDOA is then fitted EXACTLY — the residual stays near zero
         * while the position is off by a metre (measured on the host
         * simulation: 5 cm of TDOA noise -> 94 cm of position error).  The
         * residual factor cannot see that, because the fit is exact.
         *
         * So the redundancy is scored on its own and the quality is scaled
         * down with it.  Two measurements = 500 (no redundancy at all),
         * three = 750 (one redundancy), four or more = 1000. */
        q_red = 1000.0f;
        if (n_meas <= 2)      q_red = 500.0f;
        else if (n_meas == 3) q_red = 750.0f;

        /* NOISE — the fourth factor (R3).
         *
         * The three factors above look at the FIT (how well the
         * measurements agree) and at the GEOMETRY (how many there are).
         * Neither of them sees the NOISE of the measurements: a set of
         * consistent but noisy TDOAs fits perfectly -- the residual stays
         * near zero -- while the position is off by tens of centimetres.
         * That is the same failure the redundancy factor was built for,
         * on the other axis, and it is the one the noise-weighted solve
         * cannot fix either: weighting a measurement down does not make
         * it any more correct, it only stops it from dragging the others
         * down with it.
         *
         * The noise of the solve is the 1/sigma^2-weighted RMS of the
         * anchors' noise, brought down by the averaging: a window of N
         * rounds takes the random part of the noise down by about
         * sqrt(N/2) -- half of what independent samples would give, because
         * the windows overlap.  A measurement whose noise is unknown (the
         * single-shot fallbacks) does not enter the factor at all: there
         * is nothing to punish and nothing to boast about. */
        q_noise = 1000.0f;
        {
            float w_sum = 0.0f, w2_sum = 0.0f, n_sum = 0.0f;
            int   n_noise = 0;
            int   k;
            for (k = 1; k < n_valid; k++) {
                float sg = s_trackers[valid_idx[k]].tdoa_win.sigma_cm;
                float ns = (float)s_trackers[valid_idx[k]].tdoa_win.n;
                if (!use_avg) continue;
                if (!(sg > 0.0f) || ns < (float)DL_TDOA_SIGMA_MIN_SAMPLES) continue;
                w_sum  += prior_w[k];
                w2_sum += prior_w[k] * sg * sg;
                n_sum  += ns;
                n_noise++;
            }
            if (n_noise > 0 && w_sum > 0.0f) {
                double sigma_eff = sqrt((double)(w2_sum / w_sum));
                double n_eff    = (double)n_sum / (double)n_noise;  /* rounds */
                double n_red    = (n_eff > 2.0) ? (n_eff / 2.0) : 1.0;
                double sigma_avg = sigma_eff / sqrt(n_red);
                double span = (double)(TAG_SIGMA_BAD_CM - TAG_SIGMA_GOOD_CM);
                double qn   = (double)TAG_SIGMA_BAD_CM - sigma_avg;
                if (qn < 0.0)     qn = 0.0;
                if (qn > span)    qn = span;
                q_noise = (float)(1000.0 * qn / span);
            }
        }

        q = q_r * q_n * q_red * q_noise / 1000000000.0f;
        if (q < 0.0f) q = 0.0f;
        if (q > 1000.0f) q = 1000.0f;

        out->q = (uint16_t)q;
    }

    /* P2-6: the conversion into the fields CLAMPS (dl_pos_i16) -- it used to
     * be a bare cast, which WRAPS when the value does not fit. */
    out->x_cm    = dl_pos_i16(x_cm);
    out->y_cm    = dl_pos_i16(y_cm);
    out->z_cm    = dl_pos_i16(z_cm);
    out->rms_cm  = dl_pos_u16(rms);
    out->n_valid = n_valid;
    /* P2-4: the motion goes with the position.  The velocity is rounded
     * to whole cm/s and CLAMPED to what the field can hold (an int16
     * reaches 32767 cm/s; the ceiling of the fit is 1000 cm/s, so today
     * nothing gets near it -- but the clamp is what makes that a
     * guarantee instead of a coincidence, see dl_pos_i16). */
    out->flags2      = motion_flags2;
    /* P2-8: what the velocity field carries depends on ONE flag.
     *
     *   VEL_VALID = 1  the frame carries a REAL velocity: vx/vy are the
     *                  components, and the consumer may use them.
     *   VEL_VALID = 0  there is no usable velocity, and vx carries the
     *                  MAGNITUDE the fit claimed (vy is 0).  The fit was
     *                  refused -- but it did say something ("the tag goes
     *                  30000 cm/s"), and without this the consumer sees
     *                  "0 cm/s" and cannot tell "the tag is quick" from
     *                  "the fit fell apart".  The DIRECTION of a refused
     *                  fit is the direction of noise and is not published.
     *
     * The magnitude is not a velocity: a consumer must not move a tag
     * with it.  The rule is the flag, and the flag is in the frame. */
    if (motion_flags2 & DL_POS2_FLAG_VEL_VALID) {
        out->vx_cm_s     = dl_pos_i16(motion_vx);
        out->vy_cm_s     = dl_pos_i16(motion_vy);
    } else {
        out->vx_cm_s     = dl_pos_i16(motion_speed_cm_s);
        out->vy_cm_s     = 0;
    }
    /* P2-7: the age of the MEASUREMENT the position was solved from -- it
     * is reported whether or not the position was carried forward by it
     * (the EXTRAPOLATED flag says that). */
    out->age_ms      = dl_pos_u16(motion_age_ms);

    /* The flags say what the numbers mean.  Z_VALID is the honest answer
     * to "was the height measured, or is it just the plane of the
     * anchors?" -- with coplanar anchors it is the latter, and the flag
     * says so instead of the consumer having to guess.
     *
     * R7-M: a 2D fix is not always the same thing.  Coplanar anchors (or
     * too few of them) mean the height was never observable -- normal, and
     * the flag says so.  A FALLBACK means the 3D solve was refused: the
     * geometry was not fit for a 3D fix, which is worth a look. */
    out->flags = DL_POS_FLAG_SOLVE_VALID;
    /* (R7-M3 / P0-M3) The flags say what the numbers mean.
     *
     * The HEIGHT of this frame is one of four things, and the flags say
     * which:
     *   Z_VALID      it was measured in THIS frame (a 3D fit whose
     *                Cramer-Rao bound was small enough),
     *   Z_HELD       it is the last MEASURED height, kept because this
     *                frame could not measure one,
     *   Z_UNCERTAIN  the 3D fit ran but its own height was too uncertain
     *                to be published (R7-M2 / P1-A),
     *   Z_REFERENCE  it is the plane of the anchors: no height has ever
     *                been measured in this network.
     *
     * And the MODE of the frame:
     *   3D_SOLVED    the 3D solve ran (and produced this frame, or the
     *                state is still inside the 3D world -- the grace
     *                period of the hysteresis),
     *   2D_FALLBACK  the 3D solve was refused and the frame is really a
     *                horizontal one. */
    if (res.z_valid) {
        out->flags |= DL_POS_FLAG_Z_VALID | DL_POS_FLAG_3D_SOLVED;
    } else {
        if (res.z_held)          out->flags |= DL_POS_FLAG_Z_HELD;
        if (res.z_uncertain)     out->flags |= DL_POS_FLAG_Z_UNCERTAIN;
        if (res.z_reference)     out->flags |= DL_POS_FLAG_Z_REFERENCE;

        if (res.raw_mode == DL_SOLVE_MODE_3D || res.grace) {
            out->flags |= DL_POS_FLAG_3D_SOLVED;
        } else if (res.raw_mode == DL_SOLVE_MODE_2D_FALLBACK && !res.grace) {
            out->flags |= DL_POS_FLAG_2D_FALLBACK;
        }
    }
    /* (R7-M2 / P0-B) The diagnostic NO_CONVERGE has NO bit in this byte:
     * all eight of them are spoken for (DL_POS_FLAG_ALL = 0xFF), and the
     * frame is 26 bytes long with no room to grow.  The bit therefore
     * travels in the solver's result and shows up in the solve log
     * ("nc=1" in the TSLV line above), not in the report.  Putting it on
     * the air needs the frame to grow -- that is P1-D, where the frame
     * flags are over-subscribed as well. */
    out->valid = true;
    (void)now_ms;
    return true;
}

/*============================================================================
 * tag_solve — bucket the anchors by zone, solve each bucket on its own
 *
 * M4: the tag NEVER differences two zones against each other and NEVER
 * publishes a fix that is not anchored in a declared zone.  If no zone
 * yields a valid solve, the tag publishes NOTHING: no position, no
 * quality, no zone — never the centroid of the anchors (which looks like
 * a position on the map but is not one).
 *==========================================================================*/
static void tag_solve(void)
{
    int i, zi;
    uint32_t now_ms = HAL_GetTick();

    /* Collect the fresh, non-desynced trackers and bucket them by zone. */
    int zone_set[DL_MAX_ZONES][DL_MAX_TRACKED_ANCHORS];
    int zone_n[DL_MAX_ZONES];
    int n_active = 0;
    int n_desync = 0;
    int n_nozone = 0;

    for (zi = 0; zi < DL_MAX_ZONES; zi++) zone_n[zi] = 0;

    /* P2-5: drop the anchors that have gone silent.
     *
     * The tracker table used to keep an anchor FOREVER: is_active was set
     * when the anchor was heard once and never cleared.  The table holds
     * DL_MAX_TRACKED_ANCHORS entries, so the ghosts of the anchors that
     * were around when the tag was switched on filled it up — and every
     * newcomer then went through the eviction path, which throws out the
     * anchor with the LOWEST quality.  That threw out a perfectly good
     * anchor to make room for a ghost.
     *
     * An anchor that has not been heard for TAG_ROOT_TIMEOUT_MS (2 s) is
     * considered gone: it is dropped from the table and its slot is free
     * again.  The beacons come every 50 ms, so 2 s is 40 missed frames --
     * far beyond anything a healthy link can produce, and well past the
     * 250 ms after which the anchor is already excluded from the solve
     * (TAG_TRACKER_FRESH_MS). */
    for (i = 0; i < DL_MAX_TRACKED_ANCHORS; i++) {
        if (!s_trackers[i].is_active) continue;
        /* Unsigned arithmetic: the tick counter wraps, and the
 * difference is then still the right age. */
        uint32_t age_ms = now_ms - s_trackers[i].last_seen_ms;
        if (age_ms <= TAG_ROOT_TIMEOUT_MS) continue;
        s_trackers[i].is_active   = 0;
        /* R3: the whole window goes with it -- the ring, its running sum
         * and the noise estimate all describe the anchor that just went
         * silent. */
        tag_tdoa_clear(&s_trackers[i]);
        s_trackers[i].sc_valid    = 0;
        s_trackers[i].quality     = 0.0f;
        s_trackers[i].desynced    = 0;
        s_trackers[i].desync_count = 0;
        s_trackers[i].zone_id     = (uint8_t)DL_ZONE_ID_NONE;
        s_trackers[i].coord_valid = 0;
        s_trackers[i].slot        = 255;
        s_trackers[i].last_rx_ts  = 0;
        s_trackers[i].cycle_id    = 0;
    }

    for (i = 0; i < DL_MAX_TRACKED_ANCHORS; i++) {
        if (!s_trackers[i].is_active) continue;
        /* P1-1: an anchor that failed the grid self-check is EXCLUDED from
         * the solve — its beacon no longer sits on the grid, so its slot
         * compensation would shift the whole solution. */
        if (s_trackers[i].desynced) { n_desync++; continue; }
        uint32_t age_ms = (s_trackers[i].last_seen_ms == 0) ? 0
                          : (now_ms - s_trackers[i].last_seen_ms);
        if (age_ms > TAG_TRACKER_FRESH_MS) continue;  /* measurement too stale */
        n_active++;
        /* An anchor without a zone has no declared grid: it cannot be
         * placed on one, so it cannot take part in any solve. */
        int zb = zone_bucket_find(s_trackers[i].zone_id);
        if (zb < 0) { n_nozone++; continue; }
        if (zone_n[zb] < DL_MAX_TRACKED_ANCHORS) {
            zone_set[zb][zone_n[zb]++] = i;
        }
    }

    /* F4: NO ZONE REFERENCE IS SILENT.
     *
     * Everything the tag does hangs on a zone reference's beacon: the round
     * origin, the slot spacing, the reference of the TDOA and the guard
     * time the report goes out in.  When the reference stops sending, the
     * tag has nothing to say and — without this diagnostic — says NOTHING
     * AT ALL, which on the bench is indistinguishable from a dead tag.
     *
     * So say it: once a second, as long as the reference stays silent. */
    {
        /* P1-2 / P1-3: the age of the last reference beacon AND the age of
         * the last frame of any kind.
         *
         * The reference's age is reported even when it has NEVER been heard:
         * until now the diagnostic only appeared after a reference beacon
         * had been seen, so a tag that never joined the network said
         * nothing at all and looked exactly like a dead tag. */
        static uint32_t s_last_diag_ms;
        uint32_t ref_age = now_ms - s_ref_last_rx_ms;
        uint32_t any_age  = now_ms - s_any_last_rx_ms;
        if ((now_ms - s_last_diag_ms) >= 1000u) {
            s_last_diag_ms = now_ms;
            if (ref_age > TAG_ROOT_TIMEOUT_MS) {
                char dbg[80];
                sprintf(dbg, "NO ZONE REF age=%ums n_act=%d nozone=%d\r\n",
                        (unsigned)ref_age, n_active, n_nozone);
                TAG_DIAG_SOLVE(dbg);
            }
            if (s_any_seen && any_age > TAG_ROOT_TIMEOUT_MS) {
                char dbg[80];
                sprintf(dbg, "NO NETWORK FRAME age=%ums\r\n",
                        (unsigned)any_age);
                TAG_DIAG_SOLVE(dbg);
            }
        }
    }

    if (n_active < 3) {
        { char dbg[80]; int pos = 0;
          pos += sprintf(dbg + pos, "TSUM n_act=%d SKIP need 3 anchors", n_active);
          if (n_desync) pos += sprintf(dbg + pos, " desync=%d", n_desync);
          if (n_nozone) pos += sprintf(dbg + pos, " nozone=%d", n_nozone);
          pos += sprintf(dbg + pos, "\r\n");
          TAG_DIAG_SOLVE(dbg); }
        s_solve_valid = false;
        s_solve_zone  = DL_ZONE_ID_NONE;
        return;
    }

    /* Solve every zone on its own. */
    TagZoneFix fixes[DL_MAX_ZONES];
    bool fix_ok[DL_MAX_ZONES];
    for (zi = 0; zi < DL_MAX_ZONES; zi++) {
        fix_ok[zi] = false;
        memset(&fixes[zi], 0, sizeof(fixes[zi]));
        if (zone_n[zi] < 3) continue;
        fix_ok[zi] = tag_solve_zone(zi, zone_set[zi], zone_n[zi], &fixes[zi]);
    }

    /* Which zone's fix do we publish?
     *
     * 1. The zone we are already publishing, as long as it still solves.
     *    The tag is physically in ONE place; it is normally served by one
     *    zone, and switching back and forth at a zone boundary would make
     *    the position jump for no physical reason.
     * 2. Otherwise the zone with the MOST anchors in the solve (the zone
     *    that surrounds the tag), and on a tie the better quality. */
    int pick = -1;
    if (s_solve_valid && s_solve_zone != (uint8_t)DL_ZONE_ID_NONE) {
        for (zi = 0; zi < DL_MAX_ZONES; zi++) {
            if (fix_ok[zi] && fixes[zi].zone == s_solve_zone) { pick = zi; break; }
        }
    }
    if (pick < 0) {
        for (zi = 0; zi < DL_MAX_ZONES; zi++) {
            if (!fix_ok[zi]) continue;
            if (pick < 0) { pick = zi; continue; }
            if (fixes[zi].n_valid > fixes[pick].n_valid) {
                pick = zi;
            } else if (fixes[zi].n_valid == fixes[pick].n_valid
                       && fixes[zi].q > fixes[pick].q) {
                pick = zi;
            }
        }
    }

    if (pick < 0) {
        /* NO VALID ZONE => NO OUTPUT.
         *
         * The tag must not publish a position it cannot anchor to a
         * declared zone: a mixed-zone solve is a distance difference of
         * tens of metres, and a solve with too few anchors collapses onto
         * the centroid — which looks like a position on the map but is
         * not one.  The report goes out with the "no quality" marker, so
         * the tag stays visible on the host as an online device that has
         * no position. */
        s_solve_valid = false;
        s_solve_zone  = DL_ZONE_ID_NONE;
        s_solve_q     = TAG_REPORT_QUALITY_NONE;
        s_solve_flags = 0;
        /* P2-4: no position, no motion -- the flags of the last fix must
         * not travel with a report that carries no fix. */
        s_solve_flags2   = 0;
        s_solve_vx_cm_s  = 0;
        s_solve_vy_cm_s  = 0;
        s_solve_age_ms   = 0;
        s_solve_ms    = HAL_GetTick();
        { char dbg[88]; int pos = 0;
          pos += sprintf(dbg + pos, "TSUM NO_ZONE n_act=%d zones=", n_active);
          for (zi = 0; zi < DL_MAX_ZONES; zi++) {
              if (zone_n[zi]) pos += sprintf(dbg + pos, "%d:", zone_n[zi]);
          }
          if (n_nozone) pos += sprintf(dbg + pos, " nozone=%d", n_nozone);
          pos += sprintf(dbg + pos, "\r\n");
          TAG_DIAG_SOLVE(dbg); }
        return;
    }

    /* Hand the solution to the UWB uplink: the report goes out once per
     * TDMA round, in the guard time of slot 0. */
    s_solve_x_cm   = fixes[pick].x_cm;
    s_solve_y_cm   = fixes[pick].y_cm;
    s_solve_z_cm   = fixes[pick].z_cm;
    s_solve_rms_cm = fixes[pick].rms_cm;
    s_solve_q      = fixes[pick].q;
    s_solve_flags  = fixes[pick].flags;
    /* P2-4: the motion travels with the position. */
    s_solve_flags2   = fixes[pick].flags2;
    s_solve_vx_cm_s  = fixes[pick].vx_cm_s;
    s_solve_vy_cm_s  = fixes[pick].vy_cm_s;
    s_solve_age_ms   = fixes[pick].age_ms;
    /* The zone travels WITH the position: the same (x,y) means different
     * things in different zones, so a consumer that ignores the zone mixes
     * two coordinate systems. */
    s_solve_zone   = fixes[pick].zone;
    s_solve_valid  = true;
    s_solve_ms     = HAL_GetTick();
}

/*============================================================================
 * tag_report_publish — the report of this round, once
 *
 * P1-6: ONE sequence counter, ONE frame, TWO outputs.
 *
 * The counter is incremented here, the frame is built here, and the ASCII
 * line is rendered FROM that frame -- so the line the robot reads and the
 * frame the gateway relays carry the same bytes and the same sequence
 * number, and the two can be compared with each other for the first time.
 *
 * The counter counts ROUNDS, not transmissions.  A round in which the
 * frame could not be sent (the guard window was closed) leaves a gap in
 * the sequence -- and that gap is exactly the loss.
 *==========================================================================*/
static void tag_report_publish(void)
{
    s_report_seq++;
    tag_build_pos_report(s_report_buf);

#if TAG_DEBUG_OUTPUT
    /* ASCII debug: P,SEQ,X=m,Y=m,Z=m,Q=<0..1000>,ZV=<0|1>,R=<residual m>,M=<2D|3D>,ZN=<zone>,EX=<0|1>,V=<vx>/<vy> (or -/- when there is no usable velocity),SP=<cm/s>,A=<ms>,SC=<0|1>,RJ=<0..4>,FV=<format>
     *
     * Q is the SCORE (bigger is better), R is the residual in metres, ZV
     * says whether the height was measured at all and M says whether the
     * solve ran in 2D or in 3D.  Z must be ignored when ZV = 0 -- it is then
     * the height of the anchor plane.
     *
     * EX/V/A/SC are the MOTION (P2-4): EX=1 says the position was carried
     * forward to the present, V is the velocity in cm/s, A the age that was
     * carried in ms, and SC=1 that a velocity fit hit the speed ceiling and
     * was refused.
     *
     * Every field is read back OUT OF THE PUBLISHED FRAME, so the line and
     * the frame on the air can never tell different stories. */
    {
        char out[160]; int pos = 0;
        uint8_t  seq    = s_report_buf[2];
        int16_t  x_cm   = (int16_t)(uint16_t)(s_report_buf[10] |
                            ((uint16_t)s_report_buf[11] << 8));
        int16_t  y_cm   = (int16_t)(uint16_t)(s_report_buf[12] |
                            ((uint16_t)s_report_buf[13] << 8));
        int16_t  z_cm   = (int16_t)(uint16_t)(s_report_buf[14] |
                            ((uint16_t)s_report_buf[15] << 8));
        uint16_t q      = (uint16_t)(s_report_buf[16] |
                            ((uint16_t)s_report_buf[17] << 8));
        uint8_t  fl     = s_report_buf[20];
        uint8_t  rms_mm = s_report_buf[21];
        int p; char tmp[16];
        int k;

        out[pos++] = 'P'; out[pos++] = ',';
        out[pos++] = hex[(seq >> 4) & 0xF];
        out[pos++] = hex[seq & 0xF];
        out[pos++] = ','; out[pos++] = 'X'; out[pos++] = '=';
        p = sprintf(tmp, "%.2f", x_cm / 100.0f);
        for (k = 0; k < p; k++) out[pos++] = tmp[k];
        out[pos++] = ','; out[pos++] = 'Y'; out[pos++] = '=';
        p = sprintf(tmp, "%.2f", y_cm / 100.0f);
        for (k = 0; k < p; k++) out[pos++] = tmp[k];
        out[pos++] = ','; out[pos++] = 'Z'; out[pos++] = '=';
        p = sprintf(tmp, "%.2f", z_cm / 100.0f);
        for (k = 0; k < p; k++) out[pos++] = tmp[k];
        out[pos++] = ','; out[pos++] = 'Q'; out[pos++] = '=';
        p = sprintf(tmp, "%u", (unsigned)q);
        for (k = 0; k < p; k++) out[pos++] = tmp[k];
        out[pos++] = ','; out[pos++] = 'Z'; out[pos++] = 'V'; out[pos++] = '=';
        out[pos++] = (fl & DL_POS_FLAG_Z_VALID) ? '1' : '0';
        out[pos++] = ','; out[pos++] = 'R'; out[pos++] = '=';
        p = sprintf(tmp, "%.3f", rms_mm / 1000.0f);
        for (k = 0; k < p; k++) out[pos++] = tmp[k];
        /* M: the mode of the estimate.  "2D" means the height carries no
         * information (coplanar anchors, or too few anchors for a 3D fit)
         * -- the Z above is then the height of the anchor plane, NOT a
         * measurement, and ZV=0 says the same thing.  With three anchors the
         * solve is always 2D and exactly determined, so the quality is
         * discounted accordingly.
         *
         * "2F" (R7-M) is the one that deserves a look: the 3D solve was
         * tried and REFUSED (the normal matrix was singular or badly
         * conditioned), so the fix fell back to the horizontal plane.  It
         * is the same height as in the "2D" case, but the reason is the
         * GEOMETRY and not the deployment. */
        out[pos++] = ','; out[pos++] = 'M'; out[pos++] = '=';
        if (fl & DL_POS_FLAG_3D_SOLVED) {
            out[pos++] = '3'; out[pos++] = 'D';
        } else if (fl & DL_POS_FLAG_2D_FALLBACK) {
            out[pos++] = '2'; out[pos++] = 'F';
        } else {
            out[pos++] = '2'; out[pos++] = 'D';
        }
        /* M2: the zone the fix was solved in.  255 = "solved in no zone".
         * The same (x,y) means different things in two zones, so the zone
         * is part of the position, not a decoration. */
        out[pos++] = ','; out[pos++] = 'Z'; out[pos++] = 'N'; out[pos++] = '=';
        p = sprintf(tmp, "%u", (unsigned)s_report_buf[DL_POS_ZONE_IDX]);
        for (k = 0; k < p; k++) out[pos++] = tmp[k];
        /* P2-4: the MOTION of the tag.  "EX=1" means the position was
         * CARRIED FORWARD to the present (the solution of an older window
         * plus the fitted velocity times the age) -- it is not a
         * measurement of where the tag is right now.  "V=" is the velocity
         * in cm/s and "A=" the age in ms of the measurement the fix was
         * solved from (P2-7: the age of the measurement, not of the carry
         * -- the EXTRAPOLATED flag says whether it was carried).
         * "SC=1" means a
         * velocity fit was refused because it said the tag goes faster than
         * a robot can; "RJ=" says WHY a fit was refused at all (P3-12):
         * 0 = it was used, 1 = the geometry, 2 = the residual, 3 = the
         * velocity was not significant, 4 = over the speed ceiling.
         * "SP=" (P2-8) is the MAGNITUDE the fit claimed, in cm/s -- it is
         * printed even when the fit was refused, because that number is
         * what tells "the tag is quick" from "the fit fell apart".  When
         * the fit was used it is the length of V=, so the two agree. */
        {
            uint8_t fl2 = s_report_buf[DL_POS_FLAGS2_IDX];
            int16_t vx = (int16_t)(uint16_t)(s_report_buf[DL_POS_VX_IDX] |
                                ((uint16_t)s_report_buf[DL_POS_VX_IDX + 1] << 8));
            int16_t vy = (int16_t)(uint16_t)(s_report_buf[DL_POS_VY_IDX] |
                                ((uint16_t)s_report_buf[DL_POS_VY_IDX + 1] << 8));
            uint16_t age = (uint16_t)(s_report_buf[DL_POS_AGE_MS_IDX] |
                                ((uint16_t)s_report_buf[DL_POS_AGE_MS_IDX + 1] << 8));
            int32_t spd;
            out[pos++] = ','; out[pos++] = 'E'; out[pos++] = 'X'; out[pos++] = '=';
            out[pos++] = (fl2 & DL_POS2_FLAG_EXTRAPOLATED) ? '1' : '0';
            out[pos++] = ','; out[pos++] = 'V'; out[pos++] = '=';
            if (fl2 & DL_POS2_FLAG_VEL_VALID) {
                p = sprintf(tmp, "%d/%d", (int)vx, (int)vy);
            } else {
                /* No usable velocity: V= is empty rather than a number
                 * that is not a velocity.  The magnitude is in SP=. */
                p = sprintf(tmp, "-/-");
            }
            for (k = 0; k < p; k++) out[pos++] = tmp[k];
            /* P2-8: the magnitude of the fit, used or refused. */
            if (fl2 & DL_POS2_FLAG_VEL_VALID) {
                /* the fit was used: the magnitude is the length of V= */
                float fx = (float)vx;
                float fy = (float)vy;
                spd = (int32_t)sqrtf(fx * fx + fy * fy);
            } else {
                spd = (int32_t)vx;      /* vx IS the magnitude here */
            }
            out[pos++] = ','; out[pos++] = 'S'; out[pos++] = 'P'; out[pos++] = '=';
            p = sprintf(tmp, "%d", (int)spd);
            for (k = 0; k < p; k++) out[pos++] = tmp[k];
            out[pos++] = ','; out[pos++] = 'A'; out[pos++] = '=';
            p = sprintf(tmp, "%u", (unsigned)age);
            for (k = 0; k < p; k++) out[pos++] = tmp[k];
            out[pos++] = ','; out[pos++] = 'S'; out[pos++] = 'C'; out[pos++] = '=';
            out[pos++] = (fl2 & DL_POS2_FLAG_SPEED_CAPPED) ? '1' : '0';
            /* P3-12: WHY the velocity fit was refused (0 = it was used):
             * 1 geometry, 2 residual, 3 not significant, 4 over the speed
             * ceiling.  "SC=1" alone cannot tell "the robot is fast" from
             * "the fit fell apart" -- this can. */
            out[pos++] = ','; out[pos++] = 'R'; out[pos++] = 'J'; out[pos++] = '=';
            out[pos++] = (char)('0' + ((fl2 >> DL_POS2_FLAG_REJECT_SHIFT) & 0x07u));
            /* P3: the FORMAT of the frame (0 = the old 26-byte report,
             * 1 = the 32-byte one of today).  It says which layout the
             * consumer is looking at -- a consumer that does not know it
             * must not read the fields above out of an unknown frame. */
            out[pos++] = ','; out[pos++] = 'F'; out[pos++] = 'V'; out[pos++] = '=';
            out[pos++] = (char)('0' + ((fl2 >> DL_POS2_FLAG_FORMAT_SHIFT) &
                                       DL_POS2_FORMAT_MASK));
        }
        out[pos++] = '\r'; out[pos++] = '\n'; out[pos] = 0;
        test_run_info((unsigned char *)out);
    }
#else
    /* P2-3: the local UART carries the SAME report as the radio.
     * One format, one parser -- and the height is no longer dropped.
     * (P2-4 made the report 32 bytes: it carries the motion now too.) */
    HAL_UART_Transmit(&huart2, s_report_buf, DL_POS_REPORT_LEN, 10);
#endif
}

/*============================================================================
 * tag_solve_and_report — solve, then publish
 *
 * The publication is OUTSIDE the solve on purpose: a round in which the
 * solve could not run at all (not enough anchors yet) still publishes a
 * frame -- one that carries the "no solution" marker.  The tag stays
 * visible, and the sequence counter keeps counting rounds.
 *==========================================================================*/
static void tag_solve_and_report(void)
{
    tag_solve();
    tag_report_publish();
}

/*============================================================================
 * TimeSync RX handler
 *============================================================================*/
static int find_tracker_slot(uint16_t rank)
{
    int i;
    for (i = 0; i < DL_MAX_TRACKED_ANCHORS; i++) {
        if (s_trackers[i].rank == rank) return i;
    }
    return -1;
}

static int alloc_tracker_slot(uint16_t rank)
{
    int i;
    /* Find an empty slot.
     *
     * P2-8: the old test was `!is_active && rank == 0`.  Once a slot had
     * been used its rank was non-zero forever, so it could never be
     * reused — the "find empty" loop always ran to the end and every new
     * anchor went straight to the eviction path.  With 8 anchors and 8
     * tracker slots that only bites at the ninth anchor, but the eviction
     * path then picked the tracker with the LOWEST quality, and the Root's
     * tracker is a perfectly valid candidate: the Root owns the grid the
     * other anchors are placed on and the TDOA solve is referenced to its
     * beacon, so evicting it collapses the whole estimate.
     */
    for (i = 0; i < DL_MAX_TRACKED_ANCHORS; i++) {
        if (!s_trackers[i].is_active) {
            s_trackers[i].rank = rank;
            s_trackers[i].slot = 255;      /* unknown until beacon received */
            s_trackers[i].last_rx_ts = 0;
            s_trackers[i].cycle_id = 0;    /* P0-4: TDMA cycle id (0 = unknown) */
            s_trackers[i].last_seen_ms = 0;
            s_trackers[i].quality = 0.0f;
            s_trackers[i].tdoa_valid = 0;
            s_trackers[i].coord_valid = 0;
            s_trackers[i].desynced = 0;
            s_trackers[i].zone_id = (uint8_t)DL_ZONE_ID_NONE;
            s_trackers[i].desync_count = 0;
            clock_sync_init(&s_trackers[i].sync, 1.0, 0.0, 0.0, 0.0, 0.0);
            return i;
        }
    }
    /* Every slot is taken: evict the WEAKEST anchor — but never the Root.
     * The Root sits in slot 0 of the TDMA grid and is the reference of the
     * slot-compensated TDOA; the reference anchor is chosen by quality
     * (see tag_solve_and_report), so the Root has to stay in the table. */
    int worst = -1;
    float worst_q = 0.0f;
    for (i = 0; i < DL_MAX_TRACKED_ANCHORS; i++) {
        if (s_trackers[i].slot == 0) continue;   /* the Root — keep it */
        if (worst < 0 || s_trackers[i].quality < worst_q) {
            worst_q = s_trackers[i].quality;
            worst = i;
        }
    }
    if (worst < 0) worst = 0;   /* only the Root is present — cannot happen */
    s_trackers[worst].rank = rank;
    s_trackers[worst].slot = 255;
    s_trackers[worst].last_rx_ts = 0;
    s_trackers[worst].cycle_id = 0;      /* P0-4 */
    s_trackers[worst].last_seen_ms = 0;
    s_trackers[worst].quality = 0.0f;
    s_trackers[worst].tdoa_now   = 0;
    s_trackers[worst].tdoa_valid = 0;
    s_trackers[worst].coord_valid = 0;
    s_trackers[worst].zone_id = (uint8_t)DL_ZONE_ID_NONE;
    /* R3: the window (ring, sum, noise) goes with it. */
    tag_tdoa_clear(&s_trackers[worst]);
    s_trackers[worst].sc_valid   = 0;
    s_trackers[worst].sc_n       = 0;
    s_trackers[worst].desync_count = 0;
    s_trackers[worst].desynced   = 0;
    clock_sync_init(&s_trackers[worst].sync, 1.0, 0.0, 0.0, 0.0, 0.0);
    return worst;
}

/*============================================================================
 * Local clock — 40-bit extended to 64 bit
 *
 * The DW3000's timestamps are a 40-bit counter that wraps every 17.21 s.
 * The tag compares the RX instants of DIFFERENT anchors with each other
 * (that is the whole TDOA), and the TDOA window is only a few tens of
 * microseconds wide — so as soon as one anchor's beacon is received before
 * the wrap and another's after it, the raw 40-bit difference is 2^40 instead
 * of the real few hundred DTU, and the pair is thrown away.  The same
 * happens in the clock-sync rate window.
 *
 * All local instants are therefore kept on an extended 64-bit timeline
 * that never wraps: the raw stamp is combined with the epoch of SYS_TIME.
 *==========================================================================*/
static uint64_t s_tag_sys_time_ext = 0;

/* Current SYS_TIME, extended to 64 bit.
 *
 * The epoch (the number of wraps so far) is carried over from the previous
 * call and only the low 40 bits are replaced by the new reading — otherwise
 * the "extended" clock falls back into the raw 40-bit domain one call after
 * every wrap, and the stamps of the different anchors stop being
 * comparable exactly when they have to be. */
static uint64_t tag_now_sys_ext(void)
{
    uint64_t raw = get_sys_timestamp_u64() & 0xFFFFFFFFFFULL;
    uint64_t ext = s_tag_sys_time_ext;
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
    s_tag_sys_time_ext = ext;
    return ext;
}

/* Local RX timestamp, extended to the 64-bit timeline.
 *
 * The RX latch is read FIRST and SYS_TIME afterwards, so SYS_TIME is
 * guaranteed to be >= the RX instant; the epoch comes from SYS_TIME and an
 * RX instant that still belongs to the previous epoch is pulled back by one
 * wrap.  The 512-DTU tolerance covers the truncation of SYS_TIME, whose low
 * 8 bits are always zero (it is read as a 32-bit register and shifted up
 * by 8). */
static uint64_t tag_rx_ts_ext(void)
{
    uint64_t raw = get_rx_timestamp_u64() & 0xFFFFFFFFFFULL;
    uint64_t now = tag_now_sys_ext();
    uint64_t ext = (now & ~0xFFFFFFFFFFULL) | raw;
    if (ext > now + 512ULL && ext >= (1ULL << 40)) ext -= (1ULL << 40);
    return ext;
}

static void tag_rx_timesync(uint8_t *rx_buf, uint32_t frame_len, uint64_t rx_hw_ts)
{
    /* Lower bound, not the exact length: a beacon from an old (63-byte)
     * firmware is still accepted.  The Tag never reads the tail pad. */
    if (frame_len < DL_TIMESYNC_MIN_LEN) return;

    uint16_t src_rank = (uint16_t)rx_buf[7] | ((uint16_t)rx_buf[8] << 8);
    if (src_rank == 0) return;

    uint64_t tx_remote = unpack_40bit_ts(&rx_buf[DL_TS_TX_TS_IDX]);
    uint64_t rx_local  = rx_hw_ts;

    /* P0-2 (tag side): only a beacon whose TX instant is known exactly may
     * enter the TDOA solve.  An imprecise frame (bootstrap / ALOHA) was
     * transmitted at an unknown instant — off the grid by up to 30 µs — so
     * its slot compensation is meaningless. */
    uint8_t ts_flags   = (frame_len >= DL_TS_FLAGS_IDX + 1)
                       ? rx_buf[DL_TS_FLAGS_IDX] : 0;
    uint8_t ts_precise = (ts_flags & DL_TS_FLAG_TX_TS_PRECISE) ? 1 : 0;
    /* The frame did not go out on the grid (immediate/ALOHA frame, or the
     * delayed TX failed and fell back to immediate).  Its departure error
     * is meaningless and it must not be paired into the TDOA.  Such a frame
     * normally has no PRECISE flag either — this is the belt to that
     * braces. */
    uint8_t ts_offgrid = (ts_flags & DL_TS_FLAG_TX_OFFGRID) ? 1 : 0;
    if (!ts_precise || ts_offgrid) {
        static uint32_t s_n_imprecise;
        if ((s_n_imprecise++ % 20) == 0) {
            char dbg[56];
            sprintf(dbg, "TS_IMPRECISE R=%u dropped%s\r\n", src_rank,
                    ts_offgrid ? " (offgrid)" : "");
            TAG_DIAG_SOLVE(dbg);
        }
        return;
    }

    /* M7/P0-1: the role byte's ENCODING changed — byte [27] used to say
     * "0 = the zone's reference" and now says "1 = the zone's reference",
     * to match the zone role at [67].  A beacon WITHOUT the ROLE_V2 bit
     * comes from a firmware that still uses the old polarity, so its role
     * byte cannot be read with the new encoding: reading it would take a
     * MEMBER for the reference and build the TDOA baseline on the wrong
     * anchor (silently wrong positions).
     *
     * The Tag therefore REFUSES such a frame and says so.  (The anchor
     * and the gateway read both encodings — only the Tag's TDOA baseline
     * is irrecoverable.)  A half-flashed network has to be reflashed
     * completely; this bit makes that visible instead of mysterious. */
    if (!(ts_flags & DL_TS_FLAG_ROLE_V2)) {
        static uint32_t s_n_old_role;
        if ((s_n_old_role++ % 20) == 0) {
            char dbg[64];
            sprintf(dbg, "TS_ROLEV1 R=%u refused (old role encoding)\r\n",
                    src_rank);
            TAG_DIAG_SOLVE(dbg);
        }
        return;
    }

    /* The sender's departure error for THIS frame (int16, sender's DTU).
     * Only the new 67-byte frame carries it, and only when the sender says
     * the value is usable. */
    int32_t ts_tx_err = 0;
    uint8_t ts_tx_err_valid = 0;
    if (frame_len >= DL_TIMESYNC_V2_LEN
        && (ts_flags & DL_TS_FLAG_TX_ERR_VALID)) {
        ts_tx_err = (int32_t)(int16_t)((uint16_t)rx_buf[DL_TS_TX_ERR_IDX]
                        | ((uint16_t)rx_buf[DL_TS_TX_ERR_IDX + 1] << 8));
        ts_tx_err_valid = 1;
    }

    /* Diagnostic: print RX timestamp diff between consecutive frames.
     * If all anchors report identical rx_local, RX timestamp latch is broken.
     *
     * Sampled (TAG_DIAG_RX_EVERY): this runs on EVERY received beacon
     * (160/s with 8 anchors) and the print blocks the RX loop.  The diff
     * itself is still updated on every frame, so a stall of the RX latch
     * shows up in the sampled line as well. */
    {
        static uint64_t s_last_rx;
        static uint32_t s_rx_diag_ctr;
        char dbg[96];
        if ((s_rx_diag_ctr++ % TAG_DIAG_RX_EVERY) == 0) {
            sprintf(dbg, "RX_TS R=%u tx=%llu rx=%llu diff=%lld\r\n",
                src_rank,
                (unsigned long long)tx_remote,
                (unsigned long long)rx_local,
                (long long)(rx_local - s_last_rx));
            TAG_DIAG_FRAME(dbg);
        }
        s_last_rx = rx_local;
    }

    int tracker_slot = find_tracker_slot(src_rank);
    if (tracker_slot < 0) tracker_slot = alloc_tracker_slot(src_rank);

    /* Track which TDMA cycle this RX belongs to.  The authoritative value is
     * the cycle id carried in the beacon (P0-4) — every anchor of the same
     * grid cycle stamps the same id, so the Tag can pair beacons that truly
     * belong to the same cycle.  It is always present in a valid frame
     * (DL_TS_CYCLE_IDX + 2 <= DL_TIMESYNC_LEN), so no local fallback
     * counter is needed (P1-11). */
    /* Record raw RX timestamp for TDOA */
    s_trackers[tracker_slot].last_rx_ts = rx_local;
    /* … and the sender's departure error, which is subtracted from the
     * slot-compensated TOA (see the TDOA block below). */
    s_trackers[tracker_slot].tx_err       = ts_tx_err;
    s_trackers[tracker_slot].tx_err_valid = ts_tx_err_valid;
    /* Parse TDMA slot index from beacon */
    s_trackers[tracker_slot].slot = rx_buf[DL_TS_SLOT_IDX];
    /* Does the anchor have a CONFIGURED coordinate?  The anchor says so with
     * a flag bit; an anchor without one is kept in the table (it is a real
     * anchor, and the operator has to SEE that it is the one that has no
     * coordinate) but it is EXCLUDED from the solve. */
    s_trackers[tracker_slot].coord_valid =
        (ts_flags & DL_TS_FLAG_COORD_VALID) ? 1 : 0;
    /* P0-4: TDMA cycle id of this beacon */
    s_trackers[tracker_slot].cycle_id = (uint16_t)(rx_buf[DL_TS_CYCLE_IDX]
                                | ((uint16_t)rx_buf[DL_TS_CYCLE_IDX + 1] << 8));
    /* Zone mesh (M2/M4): which zone the sender is in.  A beacon from the old
     * 67-byte firmware carries no zone byte — it counts as "no zone".
     *
     * M4: "no zone" is NOT a bucket.  An anchor without a zone has no
     * known grid, so it cannot be placed on one and cannot take part in a
     * solve — the tag refuses to publish a position that is not anchored
     * to a declared zone.  The anchor is still tracked (the operator sees
     * it in the summary) and it is still counted in the diagnostics. */
    if (s_trackers[tracker_slot].zone_id !=
        ((frame_len >= DL_TS_ZONE_IDX + 1) ? rx_buf[DL_TS_ZONE_IDX]
                                           : (uint8_t)DL_ZONE_ID_NONE)) {
        /* The anchor changed its zone (or the tracker slot was recycled for
         * a different anchor).  Its averaged TDOA was measured against the
         * OLD zone's reference, so it is meaningless now — drop it rather
         * than feed a TDOA from one clock domain into another zone's
         * solve. */
        /* R3: the window (ring, sum, noise) belongs to the OLD zone's
         * reference and goes with it. */
        tag_tdoa_clear(&s_trackers[tracker_slot]);
    }
    s_trackers[tracker_slot].zone_id =
        (frame_len >= DL_TS_ZONE_IDX + 1) ? rx_buf[DL_TS_ZONE_IDX]
                                          : (uint8_t)DL_ZONE_ID_NONE;

    /* The bucket this beacon's zone belongs to (-1 = no bucket: the zone is
     * unknown, or every bucket is taken by other zones). */
    int zb = -1;
    if (s_trackers[tracker_slot].zone_id != (uint8_t)DL_ZONE_ID_NONE) {
        zb = zone_bucket_get(s_trackers[tracker_slot].zone_id);
        if (zb < 0) {
            static uint32_t s_zone_full_ctr;
            if ((s_zone_full_ctr++ % 50u) == 0u) {
                char dbg[64];
                sprintf(dbg, "ZONE_FULL z=%u buckets=%u\r\n",
                        s_trackers[tracker_slot].zone_id,
                        (unsigned)DL_MAX_ZONES);
                TAG_DIAG_SOLVE(dbg);
            }
        }
    }

    int16_t cfo_raw = dwt_readclockoffset();

    /* Diagnostic: show the raw CFO value and the rate it implies.
     * The DW3000 register is s[-15:-26] fixed point → the divisor is 2^26
     * (67,108,864), NOT 2^16.  With the old 65536 divisor the printed
     * "factor" was off by a factor of 1024 and hid the real behaviour. */
    {
        static int16_t s_last_cfo;
        static uint32_t s_cfo_diag_ctr;
        char dbg2[64];
        if ((s_cfo_diag_ctr++ % TAG_DIAG_RX_EVERY) == 0) {
            sprintf(dbg2, "CFO cfo_raw=%d factor_meas=%.9f\r\n",
                cfo_raw, 1.0 + (double)cfo_raw / 67108864.0);
            if (cfo_raw != s_last_cfo || s_last_cfo == 0) {
                TAG_DIAG_FRAME(dbg2);
                s_last_cfo = cfo_raw;
            }
        }
    }

    /* Force-accept first 5 updates so Kalman filter can converge */
    bool force_accept = (s_trackers[tracker_slot].sync.update_count < 5);

    bool ok = clock_sync_update(&s_trackers[tracker_slot].sync, cfo_raw,
                                rx_local, tx_remote, HAL_GetTick());
    /* P0-4: a refused clock update (outlier) does NOT invalidate the
     * beacon — only the clock model.  Returning here used to make a live
     * anchor disappear from the solve for one bad frame: no position
     * update, no last_seen, no is_active → the TDOA solver lost an anchor
     * and the whole position estimate collapsed onto the remaining ones.
     * The update is simply not applied; the anchor keeps its place and is
     * de-weighted through the quality instead. */
    if (!ok && !force_accept) {
        s_trackers[tracker_slot].clock_reject_count++;
    }

    /* Debug: print raw RX data + Kalman state for first 10 frames per tracker */
    {
        static uint8_t s_print_count[DL_MAX_TRACKED_ANCHORS];
        if (s_print_count[tracker_slot] < 10) {
            s_print_count[tracker_slot]++;
            AnchorClockSync *s = &s_trackers[tracker_slot].sync;
            /* The worst case of this line is ~115 bytes: a 64-bit
             * timestamp (20 digits), a 64-bit offset (13 digits + sign)
             * and the fixed parts.  The old 96-byte buffer overflowed it
             * once the tag had been running for a while. */
            char dbg[160];
            int len = snprintf(dbg, sizeof(dbg),
                "RX_RAW R=%u tx=%llu rx=%llu f=%.9f fppm=%.1f ofs=%.0f q=%.0f\r\n",
                (unsigned int)src_rank,
                (unsigned long long)tx_remote,
                (unsigned long long)rx_local,
                (double)s->factor,
                (double)(s->factor - 1.0) * 1e6,
                s->offset_dtu,
                (double)s->quality);
            if (len > 0) TAG_DIAG_FRAME(dbg);
        }
    }

    /* Update tracker position from Timesync frame (coordinates appended after standard TS payload) */
    int16_t x = 0, y = 0, z = 0;
    if (frame_len >= DL_TS_COORD_IDX + 6) {
        x = (int16_t)((uint16_t)rx_buf[DL_TS_COORD_IDX + 0] | ((uint16_t)rx_buf[DL_TS_COORD_IDX + 1] << 8));
        y = (int16_t)((uint16_t)rx_buf[DL_TS_COORD_IDX + 2] | ((uint16_t)rx_buf[DL_TS_COORD_IDX + 3] << 8));
        z = (int16_t)((uint16_t)rx_buf[DL_TS_COORD_IDX + 4] | ((uint16_t)rx_buf[DL_TS_COORD_IDX + 5] << 8));
        s_trackers[tracker_slot].pos.id = src_rank;
        s_trackers[tracker_slot].pos.x_cm = x;
        s_trackers[tracker_slot].pos.y_cm = y;
        s_trackers[tracker_slot].pos.z_cm = z;

        /* Debug: dump anchor coordinates, rate-limited to 1 per 5 s per anchor */
        {
            static uint32_t s_last_coord_print[DL_MAX_TRACKED_ANCHORS];
            uint32_t now = HAL_GetTick();
            if ((now - s_last_coord_print[tracker_slot]) > 5000) {
                s_last_coord_print[tracker_slot] = now;
                char dbg[64]; sprintf(dbg, "ANCHOR_COORD R=%u X=%d Y=%d Z=%d\r\n", src_rank, x, y, z);
                TAG_DIAG_SOLVE(dbg);
            }
        }
    }

    /* Update tracker metadata */
    s_trackers[tracker_slot].cfo_raw_last      = cfo_raw;
    s_trackers[tracker_slot].quality           = s_trackers[tracker_slot].sync.quality;
    s_trackers[tracker_slot].last_seen_ms      = HAL_GetTick();
    s_trackers[tracker_slot].is_active         = 1;

    /* P0-4: de-weight an anchor whose clock update was refused, instead of
     * dropping it.  The quality feeds the reference-anchor selection, so a
     * single outlier lowers the anchor's influence without removing it. */
    if (!ok && !force_accept) {
        s_trackers[tracker_slot].quality *= 0.5f;
    }

    /* The zone reference (zone role = DL_ZONE_ROLE_REF) owns the grid the
     * other anchors are placed on, so its clock is the reference for the
     * slot spacing.  Our clock_sync factor towards the reference is the
     * rate ratio (our clock)/(reference's clock) that the slot compensation
     * needs (see the TDOA block). */
    /* ── M4: the zone's clock reference and its clock ratio ───────────────
     * DL_ZONE_ROLE_REF marks the REFERENCE of the sender's zone (M3 renamed
     * the byte: it is the zone role, not a level in a tree; M7/P0-1 aligned
     * its encoding with the zone role at [67]).  The reference owns slot 0
     * of the zone's grid, so its beacon defines the round origin and the
     * slot spacing of that zone.
     *
     * Everything about it is kept PER ZONE: two zones are two grids with
     * two clock ratios, and using one zone's ratio for the other zone's
     * beacons would put their TDOAs off by a multiple of the slot
     * duration. */
    {
        TagZoneBucket *z = (zb >= 0) ? &s_zones[zb] : NULL;
        bool is_ref = (frame_len >= DL_TS_ROLE_IDX + 1
                       && rx_buf[DL_TS_ROLE_IDX] == DL_ZONE_ROLE_REF);
        uint8_t ti;
        if (z) {
            z->last_rx_ms = HAL_GetTick();
            z->seen = 1;
        }
        if (z && is_ref) {
            /* M7: a different reference anchor means a different grid, a
             * different round counter and a different clock -- the rate
             * history belongs to the OLD reference and must not be carried
             * over (the first sample after the switch would otherwise
             * divide an interval of the wrong grid). */
            if (z->ref_seen && z->ref_rank != src_rank) {
                z->rate_win_n = 0;
                z->rate_win_head = 0;
                z->rate_n = 0;
                z->rate_idx = 0;
                z->rate_valid = 0;

                /* R3-4: EVERY TDOA of this zone is a difference against the
                 * OLD reference.  A new reference means a new grid, a new
                 * round counter and a new clock, so the old differences are
                 * meaningless: the sliding window of every anchor of this
                 * zone goes with them.  Without this the zone would solve
                 * against a mixture of two references -- a TDOA of metres.
                 *
                 * The reference's own TOA is invalidated as well: until the
                 * NEW reference's beacon arrives, the one on record belongs
                 * to the old anchor and must not serve as the origin of a
                 * difference. */
                z->ref_toa_valid = 0;
                for (ti = 0; ti < DL_MAX_TRACKED_ANCHORS; ti++) {
                    if (s_trackers[ti].zone_id == z->zone_id) {
                        tag_tdoa_clear(&s_trackers[ti]);
                    }
                }
            }
            z->ref_rank = src_rank;
            z->ref_seen = 1;
            z->ref_rx_ms = HAL_GetTick();
            /* Some zone's reference is alive — this is what the degraded
             * state is measured against. */
            s_ref_last_rx_ms = HAL_GetTick();
            s_ref_seen = 1;

            /* P1-4: the zone's clock ratio on its own channel.  Updated on
             * every reference frame, outlier or not.
             *
             * M7: the rate comes from the GRID, not from the advertised TX
             * stamp.  The zone reference schedules its beacons on a grid of
             * exactly DL_TIMESYNC_PERIOD_UUS (the reference branch of
             * tdma_grid_target() uses the nominal period, with no rate
             * factor), and every beacon carries the round number it
             * belongs to.  So the zone axis advanced by exactly
             *
             *     d_rounds * TAG_ZONE_PERIOD_DTU
             *
             * between two reference beacons, and
             *
             *     rate = (our clock)/(reference's clock)
             *          = d_rx / (d_rounds * TAG_ZONE_PERIOD_DTU)
             *
             * The NUMERATOR is the grid-corrected arrival instant
             * (rx_local - tx_err): the beacon leaves the antenna up to
             * 255 DTU early (the DX_TIME register cannot express the
             * remainder of the grid instant) and the anchor publishes that
             * departure error per frame, so subtracting it puts the
             * arrival instant back ON the grid exactly.  Without the
             * correction the truncation enters the rate linearly -- up to
             * 80 ppm of a single round, i.e. 3.5 us of TDOA at slot 7.
             *
             * The baseline is the OLDEST entry of the sliding window (see
             * TAG_RATE_WINDOW): the RX timestamp jitter of one sample
             * (~1 ns) over a single 50 ms round would still be 20 ppm,
             * over 0.8 s it is 1.25 ppm. */
            {
                uint16_t cyc = s_trackers[tracker_slot].cycle_id;
                /* The grid-corrected arrival instant of THIS beacon. */
                int64_t  inst = (int64_t)rx_local - (int64_t)ts_tx_err;
                /* The newest entry of the window. */
                uint8_t  last = (uint8_t)((z->rate_win_head + TAG_RATE_WINDOW - 1u)
                                          % TAG_RATE_WINDOW);
                /* The same round again -> a duplicated frame, not a new
                 * sample: it would not advance the baseline. */
                bool     dup  = (z->rate_win_n > 0u
                                  && (uint16_t)(cyc - z->rate_win_cyc[last]) == 0u);

                if (ts_tx_err_valid && !dup) {
                    if (z->rate_win_n > 0u) {
                        uint8_t  oldest = (uint8_t)((z->rate_win_head + TAG_RATE_WINDOW
                                                    - z->rate_win_n) % TAG_RATE_WINDOW);
                        uint16_t dcyc = (uint16_t)(cyc - z->rate_win_cyc[oldest]);
                        if (dcyc >= TAG_RATE_MIN_ROUNDS
                            && dcyc <= TAG_RATE_MAX_ROUNDS) {
                            uint64_t span = (uint64_t)dcyc * TAG_ZONE_PERIOD_DTU;
                            int64_t  d_rx = inst - (int64_t)z->rate_win_inst[oldest];
                            if (d_rx > 0 && (uint64_t)d_rx < (1ULL << 40)) {
                                double r = (double)d_rx / (double)span;
                                /* A clock ratio is within a few hundred ppm
                                 * of 1; anything outside 1 % is not a clock
                                 * ratio but a lost or corrupted frame. */
                                if (r > 0.99 && r < 1.01) {
                                    z->rate_buf[z->rate_idx] = r;
                                    z->rate_idx = (uint8_t)((z->rate_idx + 1u)
                                                           % TAG_RATE_SAMPLES);
                                    if (z->rate_n < TAG_RATE_SAMPLES) z->rate_n++;
                                } else {
                                    /* The baseline is broken (a corrupted
                                     * RX timestamp in it).  Drop the oldest
                                     * entry -- the next frame measures
                                     * against the next-oldest one, so a
                                     * single bad sample costs one frame
                                     * instead of poisoning the whole
                                     * window. */
                                    z->rate_win_n--;
                                }
                            }
                        } else if (dcyc > TAG_RATE_MAX_ROUNDS) {
                            /* The round counter jumped: the reference
                             * restarted and the window belongs to a grid
                             * that no longer exists. */
                            z->rate_win_n = 0;
                        }
                    }
                    /* The current sample joins the window. */
                    z->rate_win_inst[z->rate_win_head] = (uint64_t)inst;
                    z->rate_win_cyc[z->rate_win_head] = cyc;
                    z->rate_win_head = (uint8_t)((z->rate_win_head + 1u)
                                                % TAG_RATE_WINDOW);
                    if (z->rate_win_n < TAG_RATE_WINDOW) z->rate_win_n++;
                }
            }
            if (z->rate_n >= 3u) {
                /* Median of the last cycles (insertion sort, n <= 5). */
                double tmp[TAG_RATE_SAMPLES];
                uint8_t i, j;
                for (i = 0; i < z->rate_n; i++) tmp[i] = z->rate_buf[i];
                for (i = 1; i < z->rate_n; i++) {
                    double v = tmp[i];
                    for (j = i; j > 0u && tmp[j - 1u] > v; j--) tmp[j] = tmp[j - 1u];
                    tmp[j] = v;
                }
                z->rate = tmp[z->rate_n / 2u];
                z->rate_valid = 1;
            } else if (z->rate_n > 0u) {
                z->rate = z->rate_buf[0];
                z->rate_valid = 1;
            } else {
                /* Nothing measured yet — fall back to the clock filter's factor
                 * (which needs a few updates before it is trustworthy). */
                z->rate = s_trackers[tracker_slot].sync.factor;
                z->rate_valid = (s_trackers[tracker_slot].sync.update_count >= 8)
                                ? 1 : 0;
            }
        }

        /* ── P1-2: TDOA against the zone reference, averaged over cycles ──
         * toa_equiv = rx_local - slot x 6.25 ms removes the TDMA slot from
         * the arrival instant.  Against the reference's beacon of the SAME
         * cycle the cycle origin cancels as well, so the difference is the
         * pure TDOA — and, unlike the absolute TOA, it is comparable
         * across cycles and can therefore be averaged (which removes the
         * RX timestamp jitter and the per-frame grid jitter, the dominant
         * error terms).
         *
         * The reference's own beacon is stored separately; the other
         * anchors pair with it as long as the cycle id matches.  The
         * pairing is INSIDE the zone: an anchor is only ever differenced
         * against the reference of its own zone. */
        {
            TagAnchorTracker *t = &s_trackers[tracker_slot];
            if (z && t->slot != 255 && z->rate_valid) {
                int64_t slot_eff = (int64_t)((double)DTU_PER_SLOT * z->rate);
                int64_t toa_eq   = (int64_t)rx_local - (int64_t)t->slot * slot_eff;
                /* Remove the anchor's own departure error.
                 *
                 * The beacon did not leave the antenna at the grid instant the
                 * anchor aimed at: the DX_TIME register can only express
                 * multiples of 256 DTU, so the programmed instant is the grid
                 * instant FLOORED (the beacon leaves up to 255 DTU = 1.2 m of
                 * path early), and the device TX delay adds on top of that.
                 * The anchor publishes both in tx_err, per frame, and it is a
                 * DEVIATION from the sender's own grid — so it carries no
                 * clock offset and can be applied to any anchor.  (A raw TX
                 * timestamp could not be: it lives in the sender's clock, whose
                 * offset absorbs the reference→member propagation delay.)
                 *
                 * What this does NOT fix is the anchor's grid PLACEMENT error
                 * (how far its grid origin sits from the reference's) — that is
                 * a per-anchor constant and the reference's self-calibration
                 * deals with it. */
                if (t->tx_err_valid) toa_eq -= (int64_t)t->tx_err;
                if (is_ref) {
                    z->ref_toa_eq    = toa_eq;
                    z->ref_cycle     = t->cycle_id;
                    z->ref_toa_valid = 1;
                } else if (z->ref_toa_valid && z->ref_cycle == t->cycle_id) {
                    int64_t tdoa_dtu = toa_eq - z->ref_toa_eq;
                    /* The EPOCH of the sample (P1-3): the instant the
                     * measurement belongs to.  The slot was taken off the
                     * arrival instant above (that is what toa_eq is), so
                     * what is left is the grid instant of the round -- the
                     * same instant for every anchor of that round, which
                     * is what makes the epochs of two anchors comparable.
                     *
                     * Without it the window cannot tell a drift of ten DTU
                     * per round from a drift of ten DTU per sample: a
                     * missed round or a rejected sample makes the window
                     * span more rounds than it has samples, and the
                     * velocity that moves the reported position forward
                     * is fitted from exactly that number. */
                    double epoch_d = (double)HAL_GetTick()
                                   - (double)DL_SLOT_DTU_US / 1000.0
                                   * (double)z->rate * (double)t->slot;
                    uint32_t epoch_ms = (epoch_d > 0.0)
                                      ? (uint32_t)(epoch_d + 0.5) : 0u;
                    /* R3: the sample enters the SLIDING WINDOW only if it
                     * passes the 3-sigma gate.  A rejected sample is not
                     * lost: the window keeps its previous (consistent)
                     * average, and the rejection counter tells the operator
                     * that the link is noisy. */
                    if (dl_tdoa_win_push(&t->tdoa_win, tdoa_dtu, epoch_ms)) {
                        t->tdoa_now   = tdoa_dtu;
                        t->tdoa_valid = 1;
                    }
                }
            }
        }
    }

    /* ── P1-1: grid self-check ───────────────────────────────────────────
     * The beacon advertises the instant it actually left the antenna.  The
     * tag receives it a fraction of a microsecond later — the DIFFERENCE
     * between the arrival and the advertised instant must stay constant.
     * Its absolute value contains the unknown tag<->anchor clock offset
     * and is therefore meaningless, but a CHANGE of it means the anchor's
     * beacon moved (the anchor left the grid) or the clock model broke.
     *
     * The baseline is re-taken every TAG_SELFCHECK_BASELINE frames, so
     * the factor error (which multiplies the baseline span) stays small.
     * The check only runs once the clock model has settled. */
    {
        TagAnchorTracker *t = &s_trackers[tracker_slot];
        if (t->sync.update_count >= 8 && t->sync.quality > 0.5f) {
            if (!t->sc_valid || t->sc_n >= TAG_SELFCHECK_BASELINE) {
                t->sc_rx0 = rx_local;
                t->sc_tx0 = tx_remote;
                t->sc_valid = 1;
                t->sc_n = 0;
            } else {
                t->sc_n++;
                double f = t->sync.factor;
                uint64_t d_tx = (tx_remote - t->sc_tx0) & 0xFFFFFFFFFFULL;
                int64_t  d_res = (int64_t)((double)(rx_local - t->sc_rx0)
                               - f * (double)d_tx);
                if (d_res > TAG_DESYNC_DTU || d_res < -TAG_DESYNC_DTU) {
                    if (t->desync_count < TAG_DESYNC_LIMIT) t->desync_count++;
                    if (t->desync_count >= TAG_DESYNC_LIMIT && !t->desynced) {
                        t->desynced = 1;
                        { char dbg[72];
                          sprintf(dbg, "TAG_DESYNC R=%u d=%lld dtu (%.1f cm) EXCLUDED\r\n",
                                  t->rank, (long long)d_res,
                                  (double)d_res * CM_PER_DTU_F);
                          TAG_DIAG_SOLVE(dbg); }
                    }
                } else {
                    if (t->desynced) {
                        t->desynced = 0;
                        { char dbg[56];
                          sprintf(dbg, "TAG_DESYNC R=%u RECOVERED\r\n", t->rank);
                          TAG_DIAG_SOLVE(dbg); }
                    }
                    t->desync_count = 0;
                }
            }
        }
    }
}

/*============================================================================
 * Tag id — CRC16 over the full 96-bit STM32 UID, exactly like the anchors'
 * rank.  A constant id would collapse every tag in the room into a single
 * device in the host list.
 *==========================================================================*/
static uint16_t tag_compute_id(void)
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
    if (crc == 0) crc = 1;  /* 0 stays reserved for the gateway */
    return crc;
}

/*============================================================================
 * Report the solved position to the gateway over UWB.
 *
 * The report goes out in the guard time of slot 0 -- the one interval of
 * the round in which no anchor transmits, whatever the anchor count is.
 * The frame is transmitted with a DELAYED TX at
 *
 *     guard_hw + TAG_REPORT_DELAY_US + ALOHA jitter
 *
 * which lies inside slot 0's guard time (< 6.25 ms).  The jitter is an
 * ALOHA offset so that several tags do not always land on the same
 * microsecond.
 *
 * guard_hw is the guard start of the round the report belongs to: the
 * instant the Root's beacon arrived at the tag, or -- when that beacon
 * was lost -- the extrapolation of it (see the uplink grid below).
 *
 * The TX instant does NOT influence the accuracy of the reported position:
 * the tag has already solved the TDOA itself and ships the result.  The
 * delayed TX exists only to place the frame inside the guard window.
 *==========================================================================*/
static void tag_tx_pos_report(uint64_t guard_hw)
{
    uint64_t now, target, slot1;
    uint32_t delay_us;

    /* ALOHA offset — an LFSR seeded from the UID, so that two tags in the
     * room do not always report in the same microsecond. */
    static uint32_t s_jitter = 0;
    if (s_jitter == 0) {
        s_jitter = HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2();
        if (s_jitter == 0) s_jitter = 0xACE1u;
    }
    s_jitter = s_jitter * 1664525u + 1013904223u;
    delay_us = TAG_REPORT_DELAY_US + (s_jitter % TAG_REPORT_JITTER_US);

    now    = tag_now_sys_ext();
    target = guard_hw + (uint64_t)delay_us * UUS_TO_DWT_TIME;

    /* Slot 1's beacon arrives at root_rx + 6.25 ms.  A report after that
     * would land ON an anchor's transmission: it would spoil that anchor's
     * reception AND corrupt the tag's own TDOA for that anchor.  Losing one
     * report is far cheaper than corrupting a measurement, so the report is
     * simply skipped. */
    slot1 = guard_hw + (uint64_t)DL_SLOT_DTU_US * UUS_TO_DWT_TIME;
    if (now + (200ULL * UUS_TO_DWT_TIME) > slot1) {
        s_n_report_skip++;
        return;
    }

    /* Not enough time left to program the delayed TX (the SPI writes plus
     * the start command take ~300 us) — transmit right away instead, which
     * still lies inside the guard window (checked above). */
    if (target < now + (400ULL * UUS_TO_DWT_TIME)) {
        target = 0;
    }

    /* P1-6: the frame of this round was already built and published --
     * these are the same bytes the local UART line was rendered from. */

    /* Quiet the radio before the TX, exactly like the anchors do. */
    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    port_rf_switch_tx();
    dwt_writetxdata(DL_POS_REPORT_LEN, s_report_buf, 0);
    dwt_writetxfctrl(DL_POS_REPORT_LEN, 0, 0);

    bool tx_started = false;
    if (target != 0) {
        /* DX_TIME holds the device time bits [39:8] — mask to 40 bits first
         * (the device time counter is 40 bit) and then shift.
         *
         * P1-4: the delayed TX is refused when the instant is too close
         * (or when HPDWARN says the battery is low).  The window is 2.05 ms
         * wide now, so there is room for a retry with an EARLIER instant:
         * the frame then goes out a little sooner, which is still well
         * inside the guard time, and the ALOHA spread only shrinks by the
         * step. */
        uint64_t t = target;
        int attempt;
        for (attempt = 0; attempt < TAG_TX_RETRIES; attempt++) {
            dwt_setdelayedtrxtime((uint32_t)((t & 0xFFFFFFFFFFULL) >> 8));
            if (dwt_starttx(DWT_START_TX_DELAYED) == DWT_SUCCESS) {
                tx_started = true;
                break;
            }
            /* The next try goes out earlier -- and only while it can
             * still be programmed at all. */
            if (t <= (uint64_t)TAG_TX_RETRY_STEP_US * UUS_TO_DWT_TIME) break;
            t -= (uint64_t)TAG_TX_RETRY_STEP_US * UUS_TO_DWT_TIME;
            if (t < now + (400ULL * UUS_TO_DWT_TIME)) break;
        }
        if (!tx_started) {
            /* The delayed TX was refused -- fall back to an immediate TX,
             * but only while the guard window is still open; a report that
             * lands on slot 1's beacon would corrupt a measurement, which
             * is worse than a lost report. */
            uint64_t n2 = tag_now_sys_ext();
            if (n2 + (200ULL * UUS_TO_DWT_TIME) < slot1) {
                dwt_starttx(DWT_START_TX_IMMEDIATE);
                tx_started = true;
            } else {
                s_n_report_skip++;
            }
        }
    } else {
        dwt_starttx(DWT_START_TX_IMMEDIATE);
        tx_started = true;
    }

    if (tx_started) {
        /* Wait for the frame to leave the antenna.  The wait is bounded: the
         * receiver has to come back even if the transmitter misbehaves. */
        uint32_t dl = HAL_GetTick() + 10u;
        while ((dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK) == 0) {
            if (HAL_GetTick() > dl) break;
        }
        dwt_write32bitreg(SYS_STATUS_ID,
                          SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
        s_n_report_tx++;
        s_last_uplink_ms = HAL_GetTick();
    }

    port_rf_switch_rx();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    port_EnableEXT_IRQ();
}

/*============================================================================
 * The uplink grid — one report per round, zone reference or no zone
 *
 * tag_uplink_on_root_beacon() is called when a ZONE REFERENCE's beacon
 * arrives: the beacon is the ground truth of the grid, so it corrects the
 * phase and the guard start.  tag_uplink_poll() then fires the report once
 * per round, whether or not the beacon arrived.
 *
 * The guard start of the next uplink is s_guard_hw -- corrected by the
 * last reference beacon -- and it stays there until the next beacon
 * corrects it again.  The extrapolation of a lost beacon is the 50 ms
 * round of the tag's own clock.
 *
 * M4: THE UPLINK BELONGS TO ONE ZONE.
 *
 * The guard grid is the reference's grid, so a report sent on the grid of
 * zone A while the position comes from zone B lands on top of an anchor
 * of zone A -- spoiling that anchor's reception.  The uplink zone is
 * therefore STICKY: it is only handed over when the current zone's
 * reference has gone silent for more than TAG_ROOT_TIMEOUT_MS.  A tag that
 * sees the references of two zones at the zone boundary stays on the zone
 * it was publishing, and the handover happens once, cleanly, when the old
 * reference really is gone.
 *==========================================================================*/
static void tag_uplink_on_root_beacon(uint64_t hw_ts, uint8_t zone_id)
{
    uint32_t now = HAL_GetTick();

    /* Is the uplink zone still served by a live reference? */
    if (s_uplink_zone != (uint8_t)DL_ZONE_ID_NONE &&
        s_uplink_zone != zone_id) {
        if ((uint32_t)(now - s_uplink_ref_ms) <= TAG_ROOT_TIMEOUT_MS) {
            /* The current zone is still alive — keep it.  The other zone's
             * reference is heard but ignored for the uplink. */
            return;
        }
        /* The old zone's reference is gone: hand the uplink over. */
        s_uplink_zone = zone_id;
        s_uplink_on   = 0;   /* the grid restarts on the new reference */
    } else if (s_uplink_zone == (uint8_t)DL_ZONE_ID_NONE) {
        s_uplink_zone = zone_id;
    }
    s_uplink_ref_ms = now;

    if (!s_uplink_on) {
        /* The first reference beacon: the grid starts here. */
        s_uplink_on  = 1;
        s_guard_hw   = hw_ts;
        s_uplink_ms  = now + TAG_UPLINK_LEAD_MS;
        s_last_tick_ms = 0;
        return;
    }

    if ((uint32_t)(now - s_last_tick_ms) > (DL_SOLVE_INTERVAL_MS / 2u)) {
        /* The uplink of this round has NOT happened yet: this beacon is
         * the guard start of the round that the next uplink serves. */
        s_guard_hw  = hw_ts;
        s_uplink_ms = now + TAG_UPLINK_LEAD_MS;
    } else {
        /* The uplink of this round already happened: the next uplink
         * serves the NEXT round, so the guard moves on by a round.  The
         * tick keeps its phase (it is one round after the last uplink). */
        s_guard_hw  = hw_ts + TAG_UPLINK_ROUND_DEV;
        s_uplink_ms = s_last_tick_ms + DL_SOLVE_INTERVAL_MS;
    }
}

/* One uplink per round.  Returns immediately when it is not time yet. */
static void tag_uplink_poll(void)
{
    uint32_t now = HAL_GetTick();

    if (!s_uplink_on) return;
    if ((int32_t)(now - s_uplink_ms) < 0) return;

    s_uplink_ms      += DL_SOLVE_INTERVAL_MS;
    s_last_tick_ms  = now;

    /* The zone reference is the reference of the guard time.  Without it
     * the grid is an extrapolation of a grid that no longer exists: the
     * anchors fall back to their slot negotiation after a few seconds and
     * the extrapolation would drop the report on top of an anchor's
     * slot -- spoiling that anchor's reception.
     *
     * So the degraded path takes over: the report goes out right after a
     * received beacon, which is always in the gap between two slots.
     * The tag stays visible on the map without a position. */
    if (s_uplink_zone == (uint8_t)DL_ZONE_ID_NONE ||
        (uint32_t)(now - s_uplink_ref_ms) > TAG_ROOT_TIMEOUT_MS) {
        return;
    }

    tag_tx_pos_report(s_guard_hw);
}

/*============================================================================
 * The DEGRADED report — "I am alive, but I have no position"
 *
 * The normal report goes out in the guard time of slot 0, i.e. right after
 * the ROOT's beacon.  When the Root is down there is no guard time any
 * more: the tag sends a report right after any OTHER anchor's beacon, at a
 * low rate (TAG_DEGRADED_REPORT_MS).
 *
 * The frame carries the "no solution" marker (quality = 65535), so the host
 * shows the tag as an online device WITHOUT a position instead of dropping
 * it.  A tag that vanishes from the map cannot be told apart from a tag
 * that is switched off, and the operator has to see WHICH of the two it is.
 *
 * The report is sent right AFTER a beacon was received, so it does not
 * overlap the beacon that was just received, and the next anchor's beacon
 * is 6.25 ms away — far beyond the ~0.5 ms of air time.
 *==========================================================================*/
static void tag_tx_pos_report_degraded(void)
{
    /* P1-6: the published frame of this round.  The builder already
     * marked it "no solution" (the Root is down), so there is nothing to
     * build here any more. */
    port_DisableEXT_IRQ();
    dwt_forcetrxoff();
    port_rf_switch_tx();
    dwt_writetxdata(DL_POS_REPORT_LEN, s_report_buf, 0);
    dwt_writetxfctrl(DL_POS_REPORT_LEN, 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    { uint32_t dl = HAL_GetTick() + 10u;
      while ((dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK) == 0) {
          if (HAL_GetTick() > dl) break;
      }
      dwt_write32bitreg(SYS_STATUS_ID,
                        SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_HPDWARN_BIT_MASK);
    }
    s_n_report_tx++;
    s_last_uplink_ms = HAL_GetTick();

    port_rf_switch_rx();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    port_EnableEXT_IRQ();
}

/*============================================================================
 * The LOCAL keepalive (P1-9) — "I am alive, and the whole network is gone"
 *
 * The degraded report above is triggered by a RECEIVED beacon, so it only
 * works while some anchor is still talking.  When EVERY anchor is gone
 * there is no beacon to react to, and the tag goes completely silent: the
 * host then sees a tag that has disappeared, which is indistinguishable
 * from a tag that was switched off.
 *
 * So the tag watches its own output: if no report has gone out for
 * TAG_ALIVE_KEEPALIVE_MS, one degraded report is sent anyway.
 *
 * Two things keep this from interfering with anything:
 *
 *  - it only fires while the Root is silent (the degraded state).  With the
 *    Root alive the uplink grid sends a report every round and this never
 *    triggers;
 *  - in that state nothing else is transmitting, so the immediate TX cannot
 *    land on an anchor's beacon.
 *
 * The frame is the published one (the builder marks it "no solution" while
 * the Root is silent), so the gateway sees a DEGRADED report and does not
 * count the deliberate slow-down as a loss.
 *==========================================================================*/
static void tag_keepalive_poll(void)
{
    uint32_t now = HAL_GetTick();

    /* A zone reference is alive -> the uplink grid takes care of the reports. */
    if (s_uplink_zone != (uint8_t)DL_ZONE_ID_NONE &&
        (uint32_t)(now - s_uplink_ref_ms) <= TAG_ROOT_TIMEOUT_MS) return;

    /* Something went out recently -> the tag is visible already. */
    if ((uint32_t)(now - s_last_uplink_ms) < TAG_ALIVE_KEEPALIVE_MS) return;

    tag_tx_pos_report_degraded();
}

/*============================================================================
 * Tag main loop (continuous RX + periodic solve)
 *============================================================================*/
int fusion_tag(void)
{
    test_run_info((unsigned char *)APP_NAME "\r\n");
    test_run_info((unsigned char *)"IDLE OK\r\n");

    /* Hardware init (deca + port + LED) */
    test_run_info((unsigned char *)"INIT OK\r\n");
    reset_DWIC();
    Sleep(2);
    port_rf_switch_init();  /* Initialize PA6/PA7 for RF switch */
    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
        test_run_info((unsigned char *)"INIT FAIL\r\n");
        return -1;
    }
    /* dwt_configure() auto-calibrates the PLL itself (deca_device.c), so
     * it does not need an OTP-burned bias_tune.  Its return value used to
     * be ignored, which hid a PLL that never locked: the chip then runs
     * on FOSC, whose drift is far outside the 20 ppm budget the slot
     * compensation assumes, and the resulting error is easily mistaken
     * for a solver bug.  The state is reported at boot instead. */
    int cfg_err = dwt_configure(&config);
    int pll_locked = (dwt_read8bitoffsetreg(SYS_STATUS_ID, 0)
                      & SYS_STATUS_CP_LOCK_BIT_MASK) ? 1 : 0;
    if (cfg_err != DWT_SUCCESS)
        test_run_info((unsigned char *)"CFG ERR\r\n");
    test_run_info((unsigned char *)(pll_locked ? "PLL: LOCKED\r\n"
                                               : "PLL: NOT LOCKED (FOSC)\r\n"));
    dwt_configuretxrf(&txconfig_options);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setleds(DWT_LEDS_ENABLE);
    test_run_info((unsigned char *)"CONFIG OK\r\n");
    test_run_info((unsigned char *)"INIT DONE\r\n");

    /* Our own 16-bit id (CRC16 over the 96-bit UID) — the gateway uses it
     * as the source address of the position report. */
    s_tag_id = tag_compute_id();

    /* Init tracker slots */
    int i;
    for (i = 0; i < DL_MAX_TRACKED_ANCHORS; i++) {
        s_trackers[i].rank = 0;
        s_trackers[i].is_active = 0;
        s_trackers[i].last_seen_ms = 0;
        s_trackers[i].quality = 0;
        s_trackers[i].sync.initialized = false;
    }

    /* Solve cadence: one solve per TDMA round (DL_SOLVE_INTERVAL_MS = 50 ms
     * → 20 Hz).
     *
     * The deadline lives OUTSIDE the RX-window loop on purpose.  It used to
     * be re-armed with every window; since the window and the solve
     * interval had the same length, the timer could only ever fire ONCE
     * per window — the "20 Hz solve" was in fact 12.5 Hz (one solve per
     * 80 ms window).  An absolute deadline keeps the cadence at 20 Hz and
     * does not drift with the duration of the solve itself. */
    uint32_t last_solve_ms = HAL_GetTick();

    while (1) {
        /* Phase 1: Continuous RX for one super-cycle */
        dwt_forcetrxoff();
        port_rf_switch_rx();
        dwt_rxenable(DWT_START_RX_IMMEDIATE);

        uint32_t rx_start = HAL_GetTick();
        while ((HAL_GetTick() - rx_start) < DL_RX_WINDOW_MS) {
            Sleep(1);
            uint32_t now = HAL_GetTick();

            /* 20 Hz solve: fixed 50 ms interval on an absolute grid */
            if ((int32_t)(now - last_solve_ms) >= DL_SOLVE_INTERVAL_MS) {
                last_solve_ms += DL_SOLVE_INTERVAL_MS;
                tag_solve_and_report();
            }

            /* P1-1: the uplink grid -- one report per round, whether or
             * not the Root's beacon arrived.  Without this the report was
             * triggered by the beacon itself, and one lost beacon silenced
             * the tag for a whole round. */
            tag_uplink_poll();

            /* P1-9: the local keepalive.  When the WHOLE network is silent
             * there is no beacon to react to, so the degraded report would
             * never go out and the tag would vanish from the map.  This
             * timer is the last resort that keeps it visible. */
            tag_keepalive_poll();

            uint32_t status = dwt_read32bitreg(SYS_STATUS_ID);
            if (status & SYS_STATUS_ALL_RX_ERR) {
                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                continue;
            }
            if (!(status & SYS_STATUS_RXFCG_BIT_MASK)) continue;
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
            uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
            if (frame_len == 0 || frame_len > 128) {
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                continue;
            }
            uint8_t rx_buf[128];
            dwt_readrxdata(rx_buf, frame_len, 0);
            /* P1-3: the age of the last frame of ANY kind -- the tag has
             * to be able to tell "the Root is silent" from "the whole
             * network is silent". */
            s_any_last_rx_ms = HAL_GetTick();
            s_any_seen = 1;
            /* Read RX HW timestamp BEFORE re-enabling RX, while RX_TIME
             * latch still holds the timestamp for the received frame.
             * tag_rx_ts_ext() puts it on the extended 64-bit local timeline
             * (the raw 40-bit stamp wraps every 17.21 s). */
            uint64_t rx_hw_ts = tag_rx_ts_ext();
            if (!match_header(rx_buf, match_timesync, 10, 1, 0, 1)) {
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                continue;
            }
            if (rx_buf[9] == FUNC_DOWNLINK_BEACON) {
                tag_rx_timesync(rx_buf, frame_len, rx_hw_ts);

                /* The zone reference's beacon (slot 0, DL_ZONE_ROLE_REF)
                 * defines the
                 * round origin.  The tag reports its position in the guard
                 * time that follows it — the one interval of the round in
                 * which no anchor is transmitting, whatever the anchor
                 * count is. */
                uint8_t bzone = (frame_len >= DL_TS_ZONE_IDX + 1)
                                ? rx_buf[DL_TS_ZONE_IDX]
                                : (uint8_t)DL_ZONE_ID_NONE;
                if (frame_len >= DL_TIMESYNC_MIN_LEN
                    && rx_buf[DL_TS_SLOT_IDX] == 0
                    && rx_buf[DL_TS_ROLE_IDX] == DL_ZONE_ROLE_REF) {
                    /* The zone reference's beacon: the ground truth of the
                     * grid.
                     *
                     * P1-1: the report itself does NOT go out from here --
                     * it goes out from the uplink grid, so that one lost
                     * beacon does not silence the tag for a round.  The
                     * beacon only corrects the phase and the guard start.
                     *
                     * M4: the grid belongs to the beacon's ZONE, and the
                     * uplink zone is sticky (see tag_uplink_on_root_beacon).
                     * A beacon without a zone cannot define a grid: it is
                     * ignored here, and the tag falls back to the degraded
                     * path until a zoned reference shows up. */
                    if (bzone != (uint8_t)DL_ZONE_ID_NONE) {
                        tag_uplink_on_root_beacon(rx_hw_ts, bzone);
                    }
                } else {
                    /* F4: NO ZONE REFERENCE IS DOWN.
                     *
                     * The report normally rides in the guard time of slot
                     * 0; without a reference there is no grid to extrapolate
                     * (the anchors fall back to their slot negotiation
                     * after a few seconds).  So the degraded report goes
                     * out right AFTER a received beacon -- that interval
                     * is the gap between two anchor slots, so it is safe.
                     *
                     * The old code required a "seen the reference" flag: a
                     * tag that never heard the reference at all stayed
                     * COMPLETELY silent, and
                     * on the bench that is indistinguishable from a dead
                     * tag.  Now the degraded report goes out whenever the
                     * reference has been silent for too long -- including
                     * when it was never heard at all. */
                    uint32_t now2 = HAL_GetTick();
                    static uint32_t s_last_deg_ms = 0;
                    if ((!s_ref_seen ||
                         (now2 - s_ref_last_rx_ms) > TAG_ROOT_TIMEOUT_MS)
                        && (now2 - s_last_deg_ms) >= TAG_DEGRADED_REPORT_MS) {
                        s_last_deg_ms = now2;
                        tag_tx_pos_report_degraded();
                    }
                }
            }
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
        }

#ifndef GATEWAY_ROLE
        if (gw_ota_poll()) {
            /* OTA timeout — resume ranging */
        }
#endif

        /* Periodic tracker summary every ~5 s */
        static uint32_t s_summary_ctr;
        if (++s_summary_ctr >= 50) {
            s_summary_ctr = 0;
            /* The width of every field here depends on the runtime state:
             * the rank is a CRC16 (up to 5 digits), the age is a 32-bit
             * millisecond counter (up to 10 digits) and the report counters
             * are 32-bit as well.  The worst case is
             *   4 + 8 * 37 + 42 + 2 + 1 = 345 bytes
             * so the buffer is 384 -- and every append is BOUNDED, because
             * the old code used a bare sprintf() and smashed its 288-byte
             * stack buffer as soon as one anchor went quiet for more than
             * 100 s (an age of 6 digits is already 8 bytes over). */
            char out[384]; int pos = 0; int n;
            n = snprintf(out + pos, sizeof(out) - (size_t)pos, "TSUM");
            pos += (n > 0) ? n : 0;
            int i;
            for (i = 0; i < DL_MAX_TRACKED_ANCHORS; i++) {
                if (!s_trackers[i].is_active) continue;
                const AnchorClockSync *s = &s_trackers[i].sync;
                uint32_t age_ms = (s_trackers[i].last_seen_ms == 0) ? 0
                            : (HAL_GetTick() - s_trackers[i].last_seen_ms);
                if (pos >= (int)sizeof(out) - 48) break;   /* no room left */
                n = snprintf(out + pos, sizeof(out) - (size_t)pos,
                    " R%u:F=%+07ld:Q=%02u:A=%04u",
                    (unsigned int)s_trackers[i].rank,
                    (long)((s->factor - 1.0) * 1e6),
                    (unsigned int)(s->quality * 100),
                    (unsigned int)age_ms);
                if (n < 0) break;
                pos += n;
            }
            n = snprintf(out + pos, sizeof(out) - (size_t)pos,
                " RPT tx=%u skip=%u id=%04x",
                (unsigned)s_n_report_tx,
                (unsigned)s_n_report_skip,
                (unsigned)s_tag_id);
            if (n > 0) pos += n;
            if (pos < (int)sizeof(out) - 2) {
                out[pos++] = '\r'; out[pos++] = '\n'; out[pos] = 0;
            }
            TAG_DIAG_SOLVE(out);
        }
    }
    return 0;
}

#endif /* TEST_FUSION_TAG */

/*! ----------------------------------------------------------------------------
 * @file    gateway_cmd.c
 * @brief   Gateway AT command handler — UART RX ring buffer + command dispatch
 *
 *          Handles AT commands received from the PC over UART:
 *            AT+PING              → +PONG
 *            AT+LIST              → +ONLINE,UID,TYPE,RANK per device
 *            AT+FIND=<UID>,<0/1>  → forward FIND_REQ via UWB
 *            AT+COORD=<UID>,<X>,<Y>,<Z> → forward COORD_WRITE via UWB
 *            AT+COORD?=<UID>      → read coordinates
 *            AT+RESET=<UID>       → remote reboot
 *            AT+OTA_START=<UID>,<SIZE>
 *            AT+OTA_DATA=<UID>,<OFFSET>,<HEX>
 *            AT+OTA_END=<UID>
 * ---------------------------------------------------------------------------*/
#include <string.h>

#include <main.h>
#include <stm32l4xx_hal.h>
#include <deca_device_api.h>
#include <deca_regs.h>
#include <port.h>
#include <shared_defines.h>

#include "gateway_cmd.h"
#include <gateway_protocol.h>
#include <downlink_protocol.h>
#include <example_selection.h>
#include <firmware_version.h>

/* P3-11: the position report's field offsets are ABSOLUTE (counted from
 * the first byte of the frame).  They are safe because the tag's frame
 * header and the gateway's frame header have the same LENGTH -- the
 * position report borrows the gateway's frame SHAPE so that one parser
 * can read both.  Change either length and every offset would shift
 * SILENTLY, so the two are compared at compile time here (and in the
 * tag): change one and the build fails.
 *
 * armcc5 has no _Static_assert, so the check is a typedef whose array
 * size is negative when the condition does not hold. */
typedef char dl_pos_hdr_len_check[(DL_POS_HDR_LEN == GW_HDR_LEN) ? 1 : -1];

/* Stub implementations live near fusion_gateway() below */

extern void test_run_info(unsigned char *data);

/* Gateway mode: 0=config(IDLE/TX), 1=TDOA(RX sniff). Set by START/STOP ACK. */
int gw_tdoa_active = 0;

/*============================================================================
 * String formatting helpers (avoid printf dependency)
 *============================================================================*/
static const char gw_hex[] = "0123456789ABCDEF";

/* Forward declaration — called from command handlers defined before it */
static void gateway_rx_flush(void);

/* Forward declaration — the definition sits further down with the other
 * formatting helpers, but the NETSTART handler above already uses it.
 * Without the prototype the compiler takes the first use as an implicit
 * "extern int fmt_coord()" and the later "static" definition is a hard
 * error ("static declaration follows non-static declaration"). */
static int fmt_coord(char *buf, int val_cm);

/* D3/D5: the coordinate-error reporter is defined further down with the
 * other AT helpers, but the UWB dispatcher above needs it (an anchor may
 * refuse a coordinate at any time). */
static void coord_err_report_txt(const char *uid_txt, const char *why);
static void coord_err_report(uint16_t uid, const char *why);

/* Write 4-digit uppercase hex to buf, return bytes written */
static int fmt_hex4(char *buf, uint16_t val)
{
    buf[0] = gw_hex[(val >> 12) & 0xF];
    buf[1] = gw_hex[(val >>  8) & 0xF];
    buf[2] = gw_hex[(val >>  4) & 0xF];
    buf[3] = gw_hex[ val        & 0xF];
    return 4;
}

/* Write signed decimal to buf, return bytes written (no terminator) */
static int fmt_dec(char *buf, int val)
{
    int pos = 0;
    unsigned u;
    char tmp[12];
    int i = 0;

    if (val < 0) { buf[pos++] = '-'; u = (unsigned)(-val); }
    else         { u = (unsigned)val; }

    if (u == 0) { buf[pos++] = '0'; return pos; }

    while (u > 0) { tmp[i++] = '0' + (u % 10); u /= 10; }
    while (i > 0) { buf[pos++] = tmp[--i]; }
    return pos;
}

/* Copy string, return bytes written (no terminator) */
static int fmt_str(char *buf, const char *s)
{
    int i = 0;
    while (*s) buf[i++] = *s++;
    return i;
}

/* Copy string with a HARD limit, return bytes written (no terminator).
 *
 * The unbounded fmt_str() was used to copy the whole tail of an AT
 * command into a 32-byte buffer.  The UART line buffer holds up to
 * GW_CMD_MAX_LEN (600) characters, so a line like
 *     AT+RESET=AAAA....(500 chars)
 * wrote ~590 bytes into 32 bytes of stack -- a stack smash and a
 * HardFault, reachable with nothing but a noisy serial line. */
static int fmt_str_n(char *buf, int cap, const char *s)
{
    int i = 0;
    if (cap <= 0) return 0;
    while (*s && i < cap) buf[i++] = *s++;
    return i;
}

/*============================================================================
 * UART RX ring buffer
 *============================================================================*/
static volatile uint8_t rx_ring[GW_RX_BUF_SIZE];
static volatile int rx_head = 0;
static volatile int rx_tail = 0;

int gateway_uart_rx_pending(void)
{
    if (rx_head >= rx_tail) return rx_head - rx_tail;
    else return GW_RX_BUF_SIZE - rx_tail + rx_head;
}

void gateway_uart_rx_byte(uint8_t byte)
{
    int next = (rx_head + 1) % GW_RX_BUF_SIZE;
    if (next != rx_tail)  /* not full */
    {
        rx_ring[rx_head] = (uint8_t)byte;
        rx_head = next;
    }
    /* else: overflow — silently drop */
}

int uart_rx_line_available(char *buf, int maxlen)
{
    int i = 0;
    int tail = rx_tail;  /* snapshot — don't consume until \n found */
    while (tail != rx_head && i < maxlen - 1)
    {
        char c = (char)rx_ring[tail];
        if (c == '\n')
        {
            /* strip trailing \r */
            if (i > 0 && buf[i - 1] == '\r') i--;
            buf[i] = '\0';
            rx_tail = (tail + 1) % GW_RX_BUF_SIZE;  /* commit: consume up to \n */
            return 1;
        }
        buf[i++] = c;
        tail = (tail + 1) % GW_RX_BUF_SIZE;
    }
    /* line too long — discard by consuming up to next \n */
    if (i >= maxlen - 1)
    {
        tail = rx_tail;
        while (tail != rx_head)
        {
            if (rx_ring[tail] == '\n') {
                rx_tail = (tail + 1) % GW_RX_BUF_SIZE;
                buf[0] = '\0';
                return 0;
            }
            tail = (tail + 1) % GW_RX_BUF_SIZE;
        }
    }
    /* No complete line yet — don't consume anything, return 0 */
    return 0;
}

/*============================================================================
 * OTA firmware upgrade — SW-ARQ (Stop-and-Wait Automatic Repeat reQuest)
 *
 *   Flow:  Host → AT+OTA_DATA → Gateway → UWB OTA_DATA → Device
 *          Device → UWB OTA_ACK → Gateway → +OTA_PROGRESS → Host → next chunk
 *
 *   Gateway sends one chunk, waits ≤100ms for ACK, retries up to 3×.
 *   CRC failures on device are SILENT → Gateway timeout triggers retry.
 *============================================================================*/
#define OTA_ARQ_TIMEOUT_MS  50u    /* Flash write 1.2ms + TDMA 2-10ms + ACK TX 0.1ms ≈ 12ms max */
#define OTA_ARQ_TIMEOUT_BLK0_MS 1000u  /* Block-0: staging erase ~660ms + margin */
#define OTA_ARQ_MAX_RETRIES 20
#define OTA_ARQ_BACKOFF_BASE_MS 10u  /* exponential backoff: 10,20,40,80...ms */

typedef enum {
    OTA_ARQ_IDLE = 0,
    OTA_ARQ_WAIT_ACK
} ota_arq_state_t;

static ota_arq_state_t ota_arq_state = OTA_ARQ_IDLE;
static uint16_t ota_dst_uid;
static uint32_t ota_total_size;
static uint32_t ota_offset;        /* cumulative offset (for +OTA_PROGRESS) */
static uint16_t ota_arq_seq;       /* current block sequence number (16-bit: max 65536 chunks) */
static uint8_t  ota_arq_buf[253];     /* pending chunk: seq(2)+data+crc(2)+pad(2) */
static uint8_t  ota_arq_buf_len;     /* total bytes in buf                           */
static uint8_t  ota_arq_data_len;    /* actual firmware data bytes (excl. overhead)  */
static uint32_t ota_arq_deadline;    /* HAL_GetTick() deadline for ACK                 */
static int      ota_arq_retries;
static uint8_t  ota_active;          /* OTA session active (for AT+OTA_START/END)      */

/*=== Broadcast OTA types and state ===*/
#define BCAST_OTA_MAX_DEVICES  4u
#define BCAST_OTA_ACK_WINDOW_MS  300u   /* normal chunk: 300ms ACK window (tag blinks may fill RX buffer) */
#define BCAST_OTA_ACK_BLK0_MS   3000u   /* block 0: 3.0s (device erases 660ms flash + safety margin) */
#define BCAST_OTA_MAX_RETRIES     5u    /* keep total poll time <15s (host timeout) */

typedef enum {
    BCAST_OTA_IDLE = 0,
    BCAST_OTA_PREP,
    BCAST_OTA_ACTIVE,
    BCAST_OTA_DONE
} bcast_ota_state_t;

typedef struct {
    uint16_t uid;
    uint8_t  present;
    uint8_t  done;
} bcast_ota_dev_t;

static bcast_ota_state_t bcast_state = BCAST_OTA_IDLE;
static bcast_ota_dev_t   bcast_devs[BCAST_OTA_MAX_DEVICES];
static uint8_t           bcast_num_devs;
static uint16_t          bcast_arq_seq;
static uint8_t           bcast_arq_buf[253];
static uint8_t           bcast_arq_buf_len;
static uint8_t           bcast_arq_data_len;
static uint32_t          bcast_arq_deadline;
static int               bcast_arq_retries;
static uint32_t          bcast_total_size;

static uint16_t crc16_ccitt(const uint8_t *data, int len)
{
    uint16_t crc = 0xFFFF;
    int i, j;
    for (i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (j = 0; j < 8; j++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

/* Parse 2 hex chars → byte. Returns 0 on success, -1 on bad char. */
static int hex_byte(char hi, char lo, uint8_t *out)
{
    uint8_t val = 0;
    if      (hi >= '0' && hi <= '9') val = (uint8_t)((hi - '0') << 4);
    else if (hi >= 'a' && hi <= 'f') val = (uint8_t)((hi - 'a' + 10) << 4);
    else if (hi >= 'A' && hi <= 'F') val = (uint8_t)((hi - 'A' + 10) << 4);
    else return -1;

    if      (lo >= '0' && lo <= '9') val |= (uint8_t)(lo - '0');
    else if (lo >= 'a' && lo <= 'f') val |= (uint8_t)(lo - 'a' + 10);
    else if (lo >= 'A' && lo <= 'F') val |= (uint8_t)(lo - 'A' + 10);
    else return -1;

    *out = val;
    return 0;
}

/*============================================================================
 * Device tracking — maintained from slave reports and blink sequences
 *============================================================================*/
#define GW_MAX_DEVICES        48
#define GW_TIMEOUT_MS         15000  /* 15 s → offline */
#define GW_HEARTBEAT_MS        8000  /*  8 s heartbeat */
/* R4-1: the SECOND level of the online semantics.
 *
 * "Online" used to be one bit, and the 15 s timeout that produced it was
 * the only thing the operator could see.  That is far too coarse: an anchor
 * whose beacons stopped a second ago and one whose beacons stopped a minute
 * ago both looked "online" for 15 s, and a beacon that stopped for 900 ms
 * looked exactly as healthy as one that never stopped.  The failure the
 * whole stability plan is about — a link that quietly dies while the host
 * still believes the network is complete — was therefore invisible in the
 * most interesting time window.
 *
 * So there are now TWO levels:
 *   · GW_PRESENCE_MS (1 s) — the device has been heard RECENTLY;
 *   · GW_TIMEOUT_MS (15 s) — the device has been heard at all.
 *
 * The anchors beacon once per 50 ms round, so 1 s is 20 missed rounds: long
 * enough to survive a burst of losses, short enough that a dying anchor is
 * reported within a second instead of within fifteen.
 *
 * The state that goes on the wire (the 5th field of +ONLINE):
 *   0 = 离线   — nothing heard for 15 s (the +OFFLINE line says the same)
 *   1 = 陈旧   — heard, but not within the last second
 *   2 = 在线   — heard within the last second
 *
 * comm_ok is the internal form of "state == 2". */
#define GW_PRESENCE_MS         1000
#define GW_STATE_OFFLINE          0
#define GW_STATE_STALE            1
#define GW_STATE_LIVE             2
/* R1-3: how long the zone's reference anchor may stay silent before its
 * presence view is declared stale ("+NETAXIS,...,LOST").
 *
 * The axis anchor beacons once per TDMA round (50 ms), so 200 ms is four
 * missed rounds — long enough that a single lost frame does not raise the
 * alarm, short enough that the alarm is raised within 400 ms including the
 * 200 ms presence tick. */
#define GW_AXIS_STALE_MS        200
/* How often a type conflict may be reported for the same id.  A colliding
 * anchor/tag pair flips the type on every frame, so the report has to be
 * rate-limited or the serial link drowns in it. */
#define GW_DEVTYPE_PERIOD_MS   5000  /*  5 s */


typedef struct
{
    char     uid[8];
    char     type;    /* 'A'=Anchor, 'T'=Tag, 'G'=Gateway */
    uint16_t rank;    /* 16-bit anchor rank (short address) — may exceed 255 */
    uint8_t  online;
    uint8_t  seen_count; /* debounce: ≥2 sightings before reporting online */
    uint16_t fw_ver;  /* Packed firmware version (0x0001=V0.0.1) */
    uint32_t last_seen_ms;
    uint32_t last_heartbeat_ms;
    /* P1-4: UID fingerprint of the device.  The rank is a CRC16 of the
     * 96-bit UID, so two different anchors can share a rank — when the
     * fingerprint changes for the same rank we report +RANKCOLL. */
    uint64_t uid_fp;
    uint8_t  uid_fp_valid;
    uint8_t  net_state;   /* GW_NETSTATE_* — derived from the anchor's beacon */
    /* When +DEVTYPE was last reported for this id.  A type conflict
     * flips the type back and forth on every frame, so the report is
     * rate-limited to one per GW_DEVTYPE_PERIOD_MS. */
    uint32_t last_type_ms;
    /* P0-2: does this anchor HAVE a coordinate?
     *   coord_known = 0            -> nobody said yet (unknown)
     *   coord_known = 1, valid = 0 -> the anchor says it has NONE
     *   coord_known = 1, valid = 1 -> the anchor has one
     * The gateway learns this from the anchor's own beacon (the
     * COORD_VALID flag) and from the coordinate read-back. */
    uint8_t  coord_known;
    uint8_t  coord_valid;
    /* P1-7: the sequence of the position reports of a tag.
     * The tag counts the ROUNDS and publishes the number in byte 2 of the
     * report; a round whose report could not be sent leaves a hole in that
     * number, and the hole is exactly the loss. */
    uint8_t  pos_seq_last;
    uint8_t  pos_seq_valid;
    uint8_t  pos_degraded;   /* the previous report was a degraded one   */
    uint32_t pos_rx;         /* the reports received                     */
    uint32_t pos_lost;       /* the reports that never arrived           */
    /* M5: the zone this anchor belongs to and its slot in that zone —
     * both come from the anchor's own beacon, so the gateway knows the
     * zone layout without asking anybody. */
    uint8_t  zone_id;
    uint8_t  slot;
    /* M5: the beacon rate of this anchor (beacons per second).  The
     * gateway hears every beacon of every zone, so this is the only link
     * health number available without an extra uplink — and it is the one
     * that matters: an anchor whose beacons stop is an anchor the tag can
     * no longer hear. */
    uint16_t beacon_cnt;     /* beacons since the last report             */
    uint8_t  beacon_rate;    /* the last reported rate (per second)       */
    /* P1-1: the TWTT edge this anchor published in its last beacon —
     * the peer it measured, the clock phase (DTU) and the one-way delay
     * (DTU).  The anchor carries ONE edge per beacon and rotates through
     * the neighbours, so the gateway reports one line per anchor per
     * second and the HOST assembles the per-edge table. */
    uint16_t twtt_peer;
    int32_t  twtt_off;
    uint16_t twtt_delay;
    uint32_t twtt_ms;
    /* R4-2: the status byte and the age of the published TWTT measurement.
     * The age is what tells the host that the numbers it is looking at are
     * stale — the host's own "data age" only says how long ago the SERIAL
     * LINE arrived, not how long ago the measurement was taken. */
    uint8_t  twtt_stat;
    uint16_t twtt_age_ms;
    /* R4-1: the two-level online semantics.
     *   comm_ok — the device was heard within GW_PRESENCE_MS (1 s)
     *   state   — the last state reported to the host (0/1/2) */
    uint8_t  comm_ok;
    uint8_t  state;
    /* P5-1: the CONFIGURED coordinate of this anchor (cm), as the gateway
     * knows it.  It learns it from the anchor's own beacon (the beacon
     * carries the owner's coordinates — the very bytes the tag solves
     * with) and from the write commands it forwards.
     *
     * The gateway needs them for the ONE mistake that silently destroys
     * a zone: two anchors given (nearly) the same position.  Nothing
     * else in the system reports that — the network forms, the beacons
     * flow, the tag solves, and the answer is quietly wrong. */
    int16_t  cx, cy, cz;
    uint8_t  coord_xyz_valid;
    /* R7-B: what the anchor's OWN beacon says, next to what the gateway
     * believes.  The two are usually the same, and when they are not the
     * anchor has been moved or re-programmed behind the gateway's back
     * — which is exactly the state in which a network must not be
     * formed.  The beacon's value is kept separately so that the
     * gateway's belief is not silently overwritten by it (that would
     * hide the conflict instead of reporting it). */
    int16_t  bcx, bcy, bcz;
    uint8_t  bcoord_valid;
    uint8_t  coord_conflict;
    /* How many beacons in a row disagreed with the table.  Two are
     * needed before it is a conflict (one may still be a beacon that was
     * in the air when the anchor was written). */
    uint8_t  coord_conflict_cnt;
} gw_dev_t;

static gw_dev_t gw_devs[GW_MAX_DEVICES];
static int      gw_dev_count = 0;
static char     master_uid[9] = "0001";

/* G4: report a coordinate the gateway learned from a beacon.  Defined
 * down with the other AT helpers (it needs fmt_coord), but called from
 * the beacon dispatcher far above. */
static void gw_report_coord_learned(const gw_dev_t *d);
static void gw_report_coord_pair(const gw_dev_t *d);

/* R7-C: the gateway's coordinate table in the flash.  The implementation
 * sits at the bottom of the file, with the other flash helpers; these
 * prototypes are here because the device table and the beacon dispatcher
 * — far above — need them. */
static void gw_cfg_set(const char *uid, int16_t x, int16_t y, int16_t z);
static void gw_cfg_flush(void);
static int  gw_cfg_lookup(const char *uid, int16_t *x, int16_t *y, int16_t *z);
static void gw_cfg_load(void);

/* The table itself.  The layout is described at the bottom of the file,
 * where the code that reads and writes the page lives. */
#define GW_CFG_HDR_SIZE     16u
#define GW_CFG_REC_SIZE     16u
#define GW_CFG_MAX_RECS     GW_MAX_DEVICES

typedef struct {
    char    uid[4];
    int16_t x, y, z;
    uint8_t valid;
} gw_cfg_rec_t;

static gw_cfg_rec_t gw_cfg[GW_CFG_MAX_RECS];
static int          gw_cfg_count = 0;
static uint8_t      gw_cfg_dirty = 0;
static uint8_t      gw_cfg_fail = 0;
static uint8_t      gw_cfg_buf[GW_CFG_HDR_SIZE + GW_CFG_MAX_RECS * GW_CFG_REC_SIZE];

/* R7-C: a device slot that is (re)used starts with NO coordinate belief.
 *
 * The old code never touched cx/cy/cz/coord_xyz_valid when a slot was
 * taken, so an EVICTED device's coordinate stayed in the slot and leaked
 * into the device that took its place.  The R7-B conflict check would
 * then compare the new anchor's beacon against the OLD anchor's
 * coordinate and call it a conflict — a false one, caused by the table.
 *
 * Nothing is believed until it is learned again: either from the flash
 * (this anchor was here before the reboot) or from its own beacon. */
static void gw_dev_reset_coord(gw_dev_t *d)
{
    d->cx = 0; d->cy = 0; d->cz = 0;
    d->coord_xyz_valid = 0;
    d->bcx = 0; d->bcy = 0; d->bcz = 0;
    d->bcoord_valid = 0;
    d->coord_conflict = 0;
    d->coord_conflict_cnt = 0;
}

/* Put the stored belief back, if this anchor has one.  The beacon side
 * stays empty on purpose: the gateway must not "agree" with itself
 * before the anchor has said anything.  The first beacon then either
 * confirms the belief or starts the conflict count. */
static void gw_dev_restore_coord(gw_dev_t *d)
{
    int16_t x = 0, y = 0, z = 0;
    if (gw_cfg_lookup(d->uid, &x, &y, &z) != 0) return;
    d->cx = x; d->cy = y; d->cz = z;
    d->coord_xyz_valid = 1;
}

/* Network formation roster (P1-1).
 *
 * The gateway sends the participant list inside NETWORK_START, so every
 * anchor knows exactly how many members the network must have.  The Root
 * publishes a presence bitmap over the SAME ordered list in its TimeSync
 * beacon; the gateway keeps a copy of the list here so it can tell the host
 * which anchors never joined the network (a Root that only learns its
 * neighbours from what it happens to hear can never detect a one-way link).
 */
static uint16_t gw_net_roster[NET_MAX_PARTICIPANTS];
static int      gw_net_roster_n = 0;
static uint16_t gw_net_root = 0;
static uint16_t gw_net_present = 0;
static int      gw_net_present_valid = 0;

/* P0-1 (stability plan): the presence bitmap now comes from EVERY member,
 * not only from the zone's axis anchor.
 *
 * The old design had ONE source: the axis anchor's bitmap.  When the axis
 * anchor went quiet the bitmap froze at its last value and the host went
 * on believing the network was complete — the failure mode was invisible
 * exactly when it mattered.
 *
 * Now every member publishes the bitmap of the members it has heard, and
 * the gateway keeps ONE ENTRY PER REPORTER (with the time of its last
 * frame).  The union over the reporters that are still fresh is the
 * zone's presence: an anchor counts as present as long as ANY member of
 * the zone can hear it.  A reporter that stops sending expires after
 * DL_PRESENCE_TIMEOUT_MS, so its bits fall out of the union — that is how
 * a member that really left is detected.
 *
 * The axis anchor's OWN view is kept separately (gw_net_axis_present):
 * "the axis anchor cannot hear R5" is a different fact from "R5 is gone",
 * and the host needs both. */
typedef struct {
    uint16_t addr;
    uint16_t mask;
    uint32_t last_ms;
    uint8_t  used;
} gw_presence_src_t;

static gw_presence_src_t gw_presence[NET_MAX_PARTICIPANTS];
static uint16_t gw_net_axis_present = 0;
static int      gw_net_axis_present_valid = 0;

/* R1: the ageing of the two presence views.
 *
 * gw_net_axis_last_ms   — when the zone's reference anchor last sent a
 *                          frame.  +NETAXIS used to be refreshed ONLY by the
 *                          axis anchor itself, so when the axis anchor died
 *                          the data source disappeared for ever and the host
 *                          kept the last snapshot — which looks exactly like
 *                          "the axis is fine, it just cannot hear R5".
 * gw_net_root_last_ms   — same for the reference anchor as a whole.
 * gw_net_axis_lost_reported — the "the axis is gone" line already went out;
 *                          do not repeat it until the axis comes back. */
static uint32_t gw_net_axis_last_ms = 0;
static uint32_t gw_net_root_last_ms = 0;
static uint8_t  gw_net_axis_lost_reported = 0;
static uint8_t  gw_net_root_lost = 0;

/* P0-2: the link matrix (see below). */
static void gw_link_reset(void);

/* Record the presence bitmap of one reporter (P0-1). */
static void gw_presence_record(uint16_t addr, uint16_t mask)
{
    int i, free_slot = -1;
    uint32_t now_ms = HAL_GetTick();
    for (i = 0; i < NET_MAX_PARTICIPANTS; i++) {
        if (gw_presence[i].used && gw_presence[i].addr == addr) {
            gw_presence[i].mask = mask;
            gw_presence[i].last_ms = now_ms;
            return;
        }
        if (!gw_presence[i].used && free_slot < 0) free_slot = i;
    }
    if (free_slot >= 0) {
        gw_presence[free_slot].used = 1;
        gw_presence[free_slot].addr = addr;
        gw_presence[free_slot].mask = mask;
        gw_presence[free_slot].last_ms = now_ms;
    }
}

/* The zone's presence: the union over the reporters that are still fresh.
 * A reporter that has been quiet for longer than DL_PRESENCE_TIMEOUT_MS
 * no longer counts — that is how a member that really left disappears
 * from the union (and not before). */
static uint16_t gw_presence_union(void)
{
    uint16_t uni = 0;
    uint32_t now_ms = HAL_GetTick();
    int i;
    for (i = 0; i < NET_MAX_PARTICIPANTS; i++) {
        if (!gw_presence[i].used) continue;
        if ((int32_t)(now_ms - gw_presence[i].last_ms)
            > (int32_t)DL_PRESENCE_TIMEOUT_MS) {
            /* the reporter fell silent — drop its view */
            gw_presence[i].used = 0;
            continue;
        }
        uni |= gw_presence[i].mask;
    }
    return uni;
}

/* Forget every reporter (a new network starts with a clean slate). */
static void gw_presence_reset(void)
{
    int i;
    for (i = 0; i < NET_MAX_PARTICIPANTS; i++) gw_presence[i].used = 0;
    gw_net_present_valid = 0;
    gw_net_present = 0;
    gw_net_axis_present_valid = 0;
    gw_net_axis_present = 0;
    gw_net_axis_lost_reported = 0;
    gw_net_root_lost = 0;
    gw_net_axis_last_ms = HAL_GetTick();
    gw_net_root_last_ms = HAL_GetTick();
    gw_link_reset();
}

/* ---------------------------------------------------------------------------
 * R1: the presence reports.
 *
 * R1-1: the zone's presence union goes out as +NETMISS.
 *
 * "These roster members are missing" = NOBODY in the zone can hear them.
 *
 * The line is emitted only when the union CHANGES — with one exception:
 * the FIRST time always goes out.  A gateway that has just been given a
 * roster must say "nobody is there yet" instead of staying silent; the
 * silence is what the host cannot distinguish from "everything is fine".
 *
 * Before there is a roster there is no network to report on, so the line is
 * suppressed entirely (a "+NETMISS,0,0" would look like a zone whose
 * reference anchor is R0). */
static void gw_emit_netmiss(uint16_t uni)
{
    uint16_t missing[NET_MAX_PARTICIPANTS];
    int miss_n = 0, i2;
    char out[128];
    int pos = 0;

    if (gw_net_roster_n <= 0) return;
    if (gw_net_present_valid && uni == gw_net_present) return;
    gw_net_present = uni;
    gw_net_present_valid = 1;

    for (i2 = 0; i2 < gw_net_roster_n; i2++) {
        if ((uni & (uint16_t)(1u << i2)) == 0)
            missing[miss_n++] = gw_net_roster[i2];
    }

    out[pos++]='+'; out[pos++]='N'; out[pos++]='E'; out[pos++]='T';
    out[pos++]='M'; out[pos++]='I'; out[pos++]='S'; out[pos++]='S';
    out[pos++]=',';
    pos += fmt_dec(&out[pos], (int)gw_net_root);
    out[pos++]=',';
    pos += fmt_dec(&out[pos], miss_n);
    for (i2 = 0; i2 < miss_n; i2++) {
        out[pos++]=',';
        pos += fmt_dec(&out[pos], (int)missing[i2]);
    }
    out[pos]='\0';
    test_run_info((unsigned char *)out);
}

/* R1-3: the axis anchor's own view.
 *
 * Two meanings share this line now:
 *
 *   +NETAXIS,<axis>,<cnt>,<rank>...        the axis anchor is ALIVE; these
 *                                          are the roster members it cannot
 *                                          hear
 *   +NETAXIS,<axis>,<cnt>,<rank>...,LOST   the AXIS ANCHOR ITSELF is gone,
 *                                          so its view is stale and says
 *                                          nothing about who is there
 *
 * The ",LOST" tail is appended at the END on purpose: a host that reads the
 * count in parts[2] and the ranks right after it still parses the line
 * correctly, and only a new host looks at the last field. */
static void gw_emit_netaxis(uint16_t mask, int lost)
{
    uint16_t amiss[NET_MAX_PARTICIPANTS];
    int amiss_n = 0, i2;
    char out[128];
    int pos = 0;

    for (i2 = 0; i2 < gw_net_roster_n; i2++) {
        if ((mask & (uint16_t)(1u << i2)) == 0)
            amiss[amiss_n++] = gw_net_roster[i2];
    }

    out[pos++]='+'; out[pos++]='N'; out[pos++]='E'; out[pos++]='T';
    out[pos++]='A'; out[pos++]='X'; out[pos++]='I'; out[pos++]='S';
    out[pos++]=',';
    pos += fmt_dec(&out[pos], (int)gw_net_root);
    out[pos++]=',';
    pos += fmt_dec(&out[pos], amiss_n);
    for (i2 = 0; i2 < amiss_n; i2++) {
        out[pos++]=',';
        pos += fmt_dec(&out[pos], (int)amiss[i2]);
    }
    if (lost) {
        out[pos++]=','; out[pos++]='L'; out[pos++]='O'; out[pos++]='S'; out[pos++]='T';
    }
    out[pos]='\0';
    test_run_info((unsigned char *)out);
}

/* R1-3: the axis anchor's view ages.
 *
 * The view is only worth something while the axis anchor keeps talking.
 * Once it has been silent for GW_AXIS_STALE_MS the view is stale: it says
 * nothing about who is in the zone any more, and the host has to be told
 * so — otherwise it keeps the last snapshot for ever. */
static void gw_axis_presence_check(uint32_t now)
{
    if (!gw_net_axis_present_valid) return;
    if (gw_net_axis_lost_reported) return;
    if ((uint32_t)(now - gw_net_axis_last_ms) <= GW_AXIS_STALE_MS) return;

    gw_net_axis_lost_reported = 1;
    /* The view is stale: report it as unusable (mask 0 = nobody known). */
    gw_emit_netaxis(0, 1);
}

/* R1-4: the zone's reference anchor has gone silent for longer than the
 * device timeout ⇒ the zone's reference is gone.
 *
 * The gateway does NOT forget WHICH anchor was the reference: the zone
 * table on the anchors still names it, and if it comes back the whole
 * zone heals itself (the beacon path picks it up again and the host
 * sees it running once more).  What the gateway does is tell the host
 * that the anchor is no longer running — the +NETSTATE line carries the
 * anchor's uid, so the host can grey it out.
 *
 * (The zone-level statement — "the axis anchor itself is gone" — is the
 * +NETAXIS,...,LOST line, which goes out much earlier, after
 * GW_AXIS_STALE_MS.) */
static void gw_root_check(uint32_t now)
{
    uint16_t root;
    int i;

    if (gw_net_root == 0) return;
    if (gw_net_root_lost) return;
    if ((uint32_t)(now - gw_net_root_last_ms) <= GW_TIMEOUT_MS) return;

    gw_net_root_lost = 1;
    root = gw_net_root;

    for (i = 0; i < gw_dev_count; i++) {
        char out[32];
        int pos = 0;
        if (gw_devs[i].rank != root) continue;
        if (gw_devs[i].net_state == GW_NETSTATE_IDLE) break;
        gw_devs[i].net_state = GW_NETSTATE_IDLE;
        out[pos++]='+'; out[pos++]='N'; out[pos++]='E'; out[pos++]='T';
        out[pos++]='S'; out[pos++]='T'; out[pos++]='A'; out[pos++]='T';
        out[pos++]='E'; out[pos++]=',';
        pos += fmt_str(&out[pos], gw_devs[i].uid);
        out[pos++]=',';
        out[pos++]='0';
        out[pos]='\0';
        test_run_info((unsigned char *)out);
        break;
    }
}

/* R1-2: the periodic presence task.
 *
 * The union used to be recomputed ONLY when a UWB frame arrived.  When the
 * whole zone went silent that code path was never reached again — and the
 * union is exactly what says "this member has left".  So the departure of
 * the LAST member could never be reported: the host kept the union of the
 * moment before the silence.
 *
 * The task runs every 200 ms, twice as fast as DL_PRESENCE_TIMEOUT_MS
 * (500 ms), so a member that stops answering is noticed within one
 * timeout plus one tick. */
static void gw_presence_tick(uint32_t now)
{
    gw_emit_netmiss(gw_presence_union());
    gw_axis_presence_check(now);
    gw_root_check(now);
}

/* ---------------------------------------------------------------------------
 * P0-2 (stability plan): the link matrix.
 *
 * Every member publishes the bitmap of the members it has heard (P0-1), so
 * the gateway already sees, for every reporter, WHICH members that reporter
 * hears.  That is the reception side of the matrix — the plan's rx_from[8]
 * and last_rx_ms[8] — and it comes for free with the presence bitmap, so
 * no new frame type and no anchor-side change is needed.
 *
 * The other direction is the same fact seen from the other end: "member m
 * hears reporter r" is the reception rate of r AT m.  A link whose two
 * directions differ is a ONE-WAY link: the anchor can hear the zone, but
 * the zone cannot hear it.  That asymmetry is exactly the failure the
 * stability plan is about, and it was invisible until now.
 *
 * The counters form a one-second sliding window: every report resets the
 * window, so a rate is "of the last second".
 *
 * Indexing: both the reporter and the member are addressed by their ROSTER
 * index (bit N of the bitmap == roster[N]), which is the same numbering
 * the presence bitmap uses on every anchor. */
static uint16_t gw_link_seen[NET_MAX_PARTICIPANTS];
static uint16_t gw_link_hit[NET_MAX_PARTICIPANTS][NET_MAX_PARTICIPANTS];
static uint32_t gw_link_last[NET_MAX_PARTICIPANTS][NET_MAX_PARTICIPANTS];

/* R4-4: the RECEPTION COUNTERS — the rate the bitmap cannot express.
 *
 * The presence bitmap is a BIT: it says "I have heard this member within
 * the last 500 ms".  A rate derived from it can therefore only ever be 0%
 * or 100% — it cannot say "I hear this member nine times out of ten",
 * which is exactly the number that tells the operator that a link is
 * DEGRADING instead of already dead.  The bitmap-based rate was therefore
 * useless for the one thing it was supposed to warn about.
 *
 * The anchors publish, per roster member, the NUMBER of beacons they have
 * received from it (mod 256).  The gateway keeps the last value it saw for
 * each (reporter, member) pair, turns the difference between two successive
 * values into a count (the counter is modulo 256, so the difference is
 * modulo 256 as well — with one beacon per 50 ms round the difference is a
 * handful, never a wrap), and divides it by the number of beacons the
 * reporter sent in the same window: a real rate.
 *
 * The counters are indexed by the ROSTER INDEX, exactly like the bitmap —
 * the same numbering on every anchor and in the gateway's own roster. */
static uint8_t  gw_link_cnt[NET_MAX_PARTICIPANTS][NET_MAX_PARTICIPANTS];
static uint8_t  gw_link_cnt_ok[NET_MAX_PARTICIPANTS][NET_MAX_PARTICIPANTS];
static uint16_t gw_link_rx[NET_MAX_PARTICIPANTS][NET_MAX_PARTICIPANTS];

static void gw_link_reset(void)
{
    int i, j;
    for (i = 0; i < NET_MAX_PARTICIPANTS; i++) {
        gw_link_seen[i] = 0;
        for (j = 0; j < NET_MAX_PARTICIPANTS; j++) {
            gw_link_hit[i][j] = 0;
            gw_link_last[i][j] = 0;
            gw_link_cnt[i][j] = 0;
            gw_link_cnt_ok[i][j] = 0;
            gw_link_rx[i][j] = 0;
        }
    }
}

/* One bitmap of one reporter: count it and count its members. */
static void gw_link_record(int ridx, uint16_t mask)
{
    uint32_t now_ms = HAL_GetTick();
    int m;
    if (ridx < 0 || ridx >= NET_MAX_PARTICIPANTS) return;
    gw_link_seen[ridx]++;
    for (m = 0; m < gw_net_roster_n && m < NET_MAX_PARTICIPANTS; m++) {
        if (mask & (uint16_t)(1u << m)) {
            gw_link_hit[ridx][m]++;
            gw_link_last[ridx][m] = now_ms;
        }
    }
}

/* R4-4: the counters of one reporter — the reception side of the matrix,
 * measured in COUNT rather than in bits.
 *
 * The counters are sampled from every beacon of the reporter, so the
 * difference between two successive samples is the number of beacons the
 * reporter has received from that member in between. */
static void gw_link_counters(int ridx, const uint8_t *frame, uint16_t len)
{
    int m;
    if (ridx < 0 || ridx >= NET_MAX_PARTICIPANTS) return;
    if (len < (uint16_t)(DL_TS_RXCNT_IDX + DL_TS_RXCNT_LEN)) return;
    for (m = 0; m < (int)DL_TS_RXCNT_LEN && m < gw_net_roster_n; m++) {
        uint8_t v = frame[DL_TS_RXCNT_IDX + m];
        if (gw_link_cnt_ok[ridx][m]) {
            uint8_t d = (uint8_t)(v - gw_link_cnt[ridx][m]);
            gw_link_rx[ridx][m] = (uint16_t)(gw_link_rx[ridx][m] + d);
        }
        gw_link_cnt[ridx][m]    = v;
        gw_link_cnt_ok[ridx][m] = 1;
    }
}

/* The 1 Hz report: one line per unordered pair.
 *
 *   +LINKM,<a>,<b>,<a<-b>,<b<-a>,<age_ms>
 *
 * ("+LINKM", not "+LINK" — "+LINK" is already the beacon-rate line of a
 * single anchor.)
 *
 * <a<-b> is the percentage of a's beacons in which a HEARD b (so 100 means
 * "a always hears b"); <b<-a> is the same the other way round.  <age_ms> is
 * how long ago the last frame was heard in EITHER direction (999999 = never).
 *
 * P1-2 appends a 7th field: the bidirectional gate.  0 = the edge is good
 * enough to carry the zone's time axis, 1 = it is NOT.  An edge only
 * qualifies when BOTH directions carry at least DL_LINK_BI_RATE_MIN_PCT
 * (85%) of the frames — a one-way link cannot be part of a clock
 * composition, and that is exactly the failure the whole stability plan is
 * about.
 */
static void gw_link_report(void)
{
    int a, b;
    uint32_t now_ms = HAL_GetTick();
    if (gw_net_roster_n <= 1) return;
    for (a = 0; a < gw_net_roster_n; a++) {
        for (b = a + 1; b < gw_net_roster_n; b++) {
            int ab = 0, ba = 0, synced;
            uint32_t la, lb, last, age;
            char out[72];
            int pos = 0;
            if (gw_link_seen[a] == 0 && gw_link_seen[b] == 0) continue;
            /* R4-4: the rate comes from the RECEPTION COUNTERS when the
             * reporter has published them (new firmware) and from the
             * presence bitmap otherwise (old firmware).
             *
             * The counter path needs two frames of the reporter to have a
             * difference at all — with fewer, the bitmap is used, because a
             * rate of 0% would be a lie: the link has not been MEASURED,
             * not measured as dead. */
            if (gw_link_seen[a] >= 2 && gw_link_cnt_ok[a][b]) {
                ab = (int)((uint32_t)gw_link_rx[a][b] * 100u / gw_link_seen[a]);
            } else if (gw_link_seen[a] > 0) {
                ab = (int)((uint32_t)gw_link_hit[a][b] * 100u / gw_link_seen[a]);
            }
            if (gw_link_seen[b] >= 2 && gw_link_cnt_ok[b][a]) {
                ba = (int)((uint32_t)gw_link_rx[b][a] * 100u / gw_link_seen[b]);
            } else if (gw_link_seen[b] > 0) {
                ba = (int)((uint32_t)gw_link_hit[b][a] * 100u / gw_link_seen[b]);
            }
            la = gw_link_last[a][b];
            lb = gw_link_last[b][a];
            last = (la > lb) ? la : lb;
            age = last ? (uint32_t)(now_ms - last) : 999999u;
            synced = (ab >= (int)DL_LINK_BI_RATE_MIN_PCT
                      && ba >= (int)DL_LINK_BI_RATE_MIN_PCT) ? 0 : 1;
            out[pos++]='+'; out[pos++]='L'; out[pos++]='I'; out[pos++]='N';
            out[pos++]='K'; out[pos++]='M'; out[pos++]=',';
            pos += fmt_dec(&out[pos], (int)gw_net_roster[a]);
            out[pos++]=',';
            pos += fmt_dec(&out[pos], (int)gw_net_roster[b]);
            out[pos++]=',';
            pos += fmt_dec(&out[pos], ab);
            out[pos++]=',';
            pos += fmt_dec(&out[pos], ba);
            out[pos++]=',';
            pos += fmt_dec(&out[pos], (int)age);
            out[pos++]=',';
            pos += fmt_dec(&out[pos], synced);
            out[pos]='\0';
            test_run_info((unsigned char *)out);
        }
    }
    /* the window is over — start a new one */
    for (a = 0; a < NET_MAX_PARTICIPANTS; a++) {
        gw_link_seen[a] = 0;
        for (b = 0; b < NET_MAX_PARTICIPANTS; b++) {
            gw_link_hit[a][b] = 0;
            /* R4-4: the accumulated reception counts belong to the window;
             * the LAST VALUE of the counters does not — it is a running
             * value and must survive the reset, otherwise every window
             * would start from zero and no difference could ever be
             * measured. */
            gw_link_rx[a][b] = 0;
        }
    }
}

/* The roster members that are really ON THE GRID, as a bitmap over the
 * roster order (bit N = roster[N]).
 *
 * "On the grid" means: the anchor's own beacon says it has a slot
 * (slot != 255) or that it IS the zone's reference (DL_ZONE_ROLE_REF).
 * That is the only
 * honest criterion -- the slot in the NETWORK_ACK is a BOOTSTRAP estimate
 * that the anchor computes from the rank distance, and it is reported
 * before the Root has confirmed the anchor, so it cannot be used to claim
 * that the network is formed.
 *
 * The gateway hears every beacon of the grid, so it knows this without
 * any extra uplink.  The count is reported to the host as +NETGRID. */
static uint16_t gw_net_on_grid = 0;

/* Zone mesh (M2): the zone this gateway serves.
 *
 * The gateway is the ONE source of truth for the zone's slot table.  In the
 * old design every anchor built its own table out of whatever neighbours it
 * happened to hear, so two anchors could disagree about whose turn it was --
 * and a beacon that arrives late then lands in the wrong slot, which the tag
 * charges to the TDOA as a real time difference.
 *
 * The gateway hands the whole table out in the NETWORK_START frame, and every
 * member places its slot instants on the zone's common time axis.
 *
 * The zone id comes from the host (AT+ZONE=<id>); until the host says
 * otherwise the gateway is not zoned and says so in the frame. */
static uint8_t  gw_zone_id = DL_ZONE_ID_NONE;

/* P1-7: the biggest hole in the tag's round counter that is still counted
 * as lost reports.  The counter is 8 bit, so a hole of 64 rounds (3.2 s)
 * is already implausible as a burst of losses -- it means the tag
 * RESTARTED (its counter starts over) and nothing was lost. */
#define GW_POS_MAX_GAP  64

/*============================================================================
 * NETSTART broadcast — NON-BLOCKING state machine (P0-1)
 *===========================================================================*/
/* The old implementation ran the NETWORK_START burst INSIDE the AT command
 * handler: 100 rounds of "send one frame, poll the radio for 20 ms" — about
 * 2 s during which the gateway did nothing else at all.  Two things broke:
 *
 *   1) Every frame that was not a FUNC_NETWORK_ACK was read from the radio
 *      and THROWN AWAY by that loop.  The tag's position reports arrive
 *      exactly in that window, so every time the operator formed a network
 *      the tag lost ~2 s of positions (100 reports at 50 Hz).
 *   2) The UART was not served for those 2 s, so the host's commands
 *      queued up behind the burst.
 *
 * The burst is now a state machine that lives in the main loop:
 *   - the AT handler only ARMS it and returns immediately,
 *   - the main loop sends one frame every 20 ms and goes back to serving
 *     the radio and the UART in between,
 *   - the ACKs arrive through the ORDINARY receive path
 *     (gateway_handle_uwb_rx), so nothing is discarded any more.
 */
#define GW_NETSTART_BURST_MS    2000u   /* how long the burst runs        */
#define GW_NETSTART_PERIOD_MS   20u     /* one broadcast every 20 ms     */

static struct {
    int      active;                          /* burst running?              */
    uint32_t t0_ms;                           /* when it was armed           */
    uint32_t last_tx_ms;                      /* last broadcast              */
    uint8_t  payload[FUNC_NETWORK_START_MAX];
    uint8_t  plen;
    uint16_t ack_ranks[GW_MAX_DEVICES];       /* who answered (unique)       */
    int      ack_count;
} gw_ns;

/* Record a NETWORK_ACK.  Returns 1 if this anchor was not counted before. */
static int gw_ns_add_ack(uint16_t rank)
{
    int k;
    for (k = 0; k < gw_ns.ack_count; k++)
        if (gw_ns.ack_ranks[k] == rank) return 0;
    if (gw_ns.ack_count < GW_MAX_DEVICES)
        gw_ns.ack_ranks[gw_ns.ack_count++] = rank;
    return 1;
}

/*============================================================================
 * The link diagnostic — how many beacons each anchor sends per second
 *
 * The gateway hears EVERY beacon of EVERY zone.  That makes the beacon
 * rate the one link-health number that needs no extra uplink: an anchor
 * whose beacons stop is an anchor the tag can no longer hear, and the tag
 * cannot tell that from a geometric problem.
 *
 * The line is +LINK,<uid>,<beacons per second> and is sent only when the
 * rate CHANGES, so a healthy grid is silent on the UART.  An anchor that
 * is on the grid sends 20 beacons per second (one per 50 ms round).
 *==========================================================================*/
#define GW_LINK_REPORT_MS 1000u
static void gateway_link_poll(void)
{
    static uint32_t last_ms = 0;
    uint32_t now = HAL_GetTick();
    int i;

    if (now - last_ms < GW_LINK_REPORT_MS) return;
    last_ms = now;

    for (i = 0; i < gw_dev_count; i++) {
        gw_dev_t *d = &gw_devs[i];
        uint8_t rate;
        if (d->type != 'A') { d->beacon_cnt = 0; continue; }
        rate = (uint8_t)(d->beacon_cnt > 255u ? 255u : d->beacon_cnt);
        d->beacon_cnt = 0;
        if (rate == d->beacon_rate) continue;
        d->beacon_rate = rate;
        {
            char out[40]; int p = 0;
            out[p++]='+'; out[p++]='L'; out[p++]='I'; out[p++]='N';
            out[p++]='K'; out[p++]=',';
            p += fmt_str(&out[p], d->uid);
            out[p++]=',';
            p += fmt_dec(&out[p], (int)rate);
            out[p]='\0';
            test_run_info((unsigned char *)out);
        }
    }
}

/* Send the broadcast frames of an armed NETSTART and, when the burst window
 * is over, report the result.  Called from the gateway main loop -- never
 * from the AT handler, so the burst blocks nothing. */
void gateway_netstart_poll(void)
{
    uint32_t now;

    if (!gw_ns.active) return;
    now = HAL_GetTick();

    /* One broadcast every GW_NETSTART_PERIOD_MS. */
    if (now - gw_ns.last_tx_ms >= GW_NETSTART_PERIOD_MS) {
        gw_ns.last_tx_ms = now;
        gateway_send_uwb_ack(0xFFFFu, FUNC_NETWORK_START, gw_ns.payload, gw_ns.plen);
    }

    /* The burst window is over -> report the result. */
    if (now - gw_ns.t0_ms < GW_NETSTART_BURST_MS) return;

    gw_ns.active = 0;
    {
        int ack_count = gw_ns.ack_count;
        uint16_t *ack_ranks = gw_ns.ack_ranks;
        char out[128]; int pos = 0;

        if (ack_count == 0) {
            /* Nobody answered at all: the host must be able to tell
             * "command sent but no anchor heard it" from "success". */
            out[pos++]='+'; out[pos++]='N'; out[pos++]='E'; out[pos++]='T';
            out[pos++]='S'; out[pos++]='T'; out[pos++]='A'; out[pos++]='R';
            out[pos++]='T'; out[pos++]='_'; out[pos++]='E'; out[pos++]='R';
            out[pos++]='R';
            out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
        } else {
            uint16_t missing[NET_MAX_PARTICIPANTS];
            int miss_n = 0, i2, j2;
            for (i2 = 0; i2 < gw_net_roster_n; i2++) {
                int acked = 0;
                for (j2 = 0; j2 < ack_count; j2++)
                    if (ack_ranks[j2] == gw_net_roster[i2]) { acked = 1; break; }
                if (!acked) missing[miss_n++] = gw_net_roster[i2];
            }
            out[pos++]='+'; out[pos++]='N'; out[pos++]='E'; out[pos++]='T';
            out[pos++]='S'; out[pos++]='T'; out[pos++]='A'; out[pos++]='R';
            out[pos++]='T'; out[pos++]='_'; out[pos++]='O'; out[pos++]='K';
            out[pos++]=',';
            pos += fmt_dec(&out[pos], ack_count);
            out[pos++]=',';
            pos += fmt_dec(&out[pos], (int)gw_net_root);
            out[pos++]=',';
            pos += fmt_dec(&out[pos], miss_n);
            for (i2 = 0; i2 < miss_n; i2++) {
                out[pos++]=',';
                pos += fmt_dec(&out[pos], (int)missing[i2]);
            }
            out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
        }
        test_run_info((unsigned char *)out);

        /* P0-2: warn about the roster members that are KNOWN to have no
         * coordinate.  They do not break the solve -- the tag drops them
         * from the TDOA set on its own, using the same flag -- but the
         * operator has to know that the network runs with fewer anchors
         * than the roster says. */
        {
            char nc[64]; int np = 0, k2, q, any = 0;
            for (k2 = 0; k2 < gw_net_roster_n; k2++) {
                for (q = 0; q < gw_dev_count; q++) {
                    if (gw_devs[q].type == 'A' &&
                        gw_devs[q].rank == gw_net_roster[k2] &&
                        gw_devs[q].coord_known && !gw_devs[q].coord_valid) {
                        if (!any) {
                            nc[np++]='+'; nc[np++]='N'; nc[np++]='O';
                            nc[np++]='C'; nc[np++]='O'; nc[np++]='O';
                            nc[np++]='R'; nc[np++]='D'; nc[np++]=',';
                            any = 1;
                        }
                        if (np < (int)sizeof(nc) - 8) {
                            np += fmt_dec(&nc[np], (int)gw_net_roster[k2]);
                            nc[np++] = ',';
                        }
                        break;
                    }
                }
            }
            if (any) {
                if (np > 0 && nc[np-1] == ',') np--;
                nc[np++]='\r'; nc[np++]='\n'; nc[np]='\0';
                test_run_info((unsigned char *)nc);
            }
        }

        /* The grid state right now.  The ACK count above says who HEARD
         * the broadcast; this says who is actually ON THE GRID.  Right
         * after the burst that is normally nobody -- the anchors still
         * have to get their slot confirmed by the Root -- and the host must
         * not read that as a formed network.  The line is repeated
         * whenever the count changes (from the beacons). */
        {
            char g0[32]; int gp = 0, k, up = 0;
            for (k = 0; k < gw_net_roster_n; k++)
                if (gw_net_on_grid & (uint16_t)(1u << k)) up++;
            g0[gp++]='+'; g0[gp++]='N'; g0[gp++]='E'; g0[gp++]='T';
            g0[gp++]='G'; g0[gp++]='R'; g0[gp++]='I'; g0[gp++]='D';
            g0[gp++]=',';
            gp += fmt_dec(&g0[gp], up);
            g0[gp++]=',';
            gp += fmt_dec(&g0[gp], gw_net_roster_n);
            g0[gp++]='\r'; g0[gp++]='\n'; g0[gp]='\0';
            test_run_info((unsigned char *)g0);
        }
    }
}

/* The index of a rank in the roster, or -1. */
static int gw_net_roster_index(uint16_t rank)
{
    int i;
    for (i = 0; i < gw_net_roster_n; i++)
        if (gw_net_roster[i] == rank) return i;
    return -1;
}

/* Find a device by its uid string.  Returns NULL if it is not known. */
static gw_dev_t *gw_find_dev(const char *uid)
{
    int i;
    for (i = 0; i < gw_dev_count; i++) {
        if (strcmp(gw_devs[i].uid, uid) == 0) return &gw_devs[i];
    }
    return NULL;
}

/* P0-2: record the coordinate state of an anchor and tell the host when it
 * changes.  "no coordinate" is exactly the condition the operator has to
 * see before forming a network: an anchor without a coordinate is left out
 * of the TDOA solve (the tag drops it on its own, using the same flag),
 * so the network runs with fewer anchors than the roster says. */
static void gw_set_coord_state(uint16_t rank, int valid)
{
    char uid[8];
    gw_dev_t *d;

    uid[0] = gw_hex[(rank >> 12) & 0xF];
    uid[1] = gw_hex[(rank >>  8) & 0xF];
    uid[2] = gw_hex[(rank >>  4) & 0xF];
    uid[3] = gw_hex[ rank        & 0xF];
    uid[4] = '\0';

    d = gw_find_dev(uid);
    if (!d) return;
    if (d->coord_known && d->coord_valid == (uint8_t)valid) return;
    d->coord_known = 1;
    d->coord_valid = (uint8_t)valid;
    {
        char out[24]; int p2 = 0;
        out[p2++]='+'; out[p2++]='C'; out[p2++]='O'; out[p2++]='O';
        out[p2++]='R'; out[p2++]='D'; out[p2++]='S'; out[p2++]='T';
        out[p2++]='A'; out[p2++]='T'; out[p2++]=',';
        p2 += fmt_hex4(&out[p2], rank);
        out[p2++]=',';
        out[p2++] = valid ? '1' : '0';
        out[p2]='\0';
        test_run_info((unsigned char *)out);
    }
}

void gateway_set_master_uid(const char *uid)
{
    int i;
    for (i = 0; i < 8 && uid[i]; i++) master_uid[i] = uid[i];
    master_uid[i] = '\0';
}

/* R4-1: the ONE place where the +ONLINE line is formatted.
 *
 * The line used to be formatted in two places — the first sighting and the
 * 8 s heartbeat — and the two copies had already drifted apart (one of them
 * printed the rank of the CALLER, the other the rank stored in the table).
 * With a fifth field added the copies would have drifted further, so the
 * formatting lives here now.
 *
 *   +ONLINE,<uid>,<TYPE>,<rank>,<state>
 *
 * The state is the two-level online semantics (see GW_STATE_*): 2 = heard
 * within the last second, 1 = heard but stale, 0 = offline.  The field is
 * OPTIONAL on the wire — an older host ignores the extra field, and an
 * older gateway simply never sends it. */
static void gw_emit_online(const gw_dev_t *d, uint8_t state)
{
    char out[64];
    int  pos = 0;
    int  dev_rank = (int)d->rank;
    char dev_type = d->type;

    out[pos++]='+'; out[pos++]='O'; out[pos++]='N'; out[pos++]='L';
    out[pos++]='I'; out[pos++]='N'; out[pos++]='E'; out[pos++]=',';
    pos += fmt_str(&out[pos], d->uid);
    out[pos++] = ',';
    if (dev_type == 'T')
    { out[pos++] = 'T'; out[pos++] = 'A'; out[pos++] = 'G'; }
    else if (dev_type == 'G')
    { out[pos++] = 'G'; out[pos++] = 'A'; out[pos++] = 'T'; out[pos++] = 'E'; out[pos++] = 'W'; out[pos++] = 'A'; out[pos++] = 'Y'; }
    else
    { out[pos++] = 'A'; out[pos++] = 'N'; out[pos++] = 'C'; out[pos++] = 'H'; out[pos++] = 'O'; out[pos++] = 'R'; }
    out[pos++] = ',';
    if (dev_rank < 10) { out[pos++] = '0' + dev_rank; }
    else { pos += fmt_dec(&out[pos], dev_rank); }
    out[pos++] = ',';
    pos += fmt_dec(&out[pos], (int)state);
    out[pos] = '\0';
    test_run_info((unsigned char *)out);
}

void gateway_device_seen(const char *uid, const char *type, uint16_t rank)
{
    uint32_t now = HAL_GetTick();
    int i;
    char new_type = (type && type[0] == 'T') ? 'T'
                  : (type && type[0] == 'G') ? 'G' : 'A';
    for (i = 0; i < gw_dev_count; i++)
    {
        if (strcmp(gw_devs[i].uid, uid) == 0)
        {
            int was_offline = !gw_devs[i].online;
            /* A TYPE CONFLICT: the same id shows up with a different
             * identity.  Anchors and tags share the id space (both are a
             * CRC16 over the 96-bit STM32 UID, rendered as 4 hex digits),
             * so a tag can collide with an anchor.
             *
             * The gateway knows the true identity of a frame -- the frame
             * type says whether it came from an anchor or from a tag -- so
             * this is not a guess: it is a real conflict.  The old code
             * simply kept the FIRST type it saw and merged the two devices
             * silently.  The type is corrected and the conflict reported. */
            if (gw_devs[i].type != new_type) {
                char sout[24];
                int sp = 0;
                if ((now - gw_devs[i].last_type_ms) >= GW_DEVTYPE_PERIOD_MS) {
                    gw_devs[i].last_type_ms = now;
                    sout[sp++]='+'; sout[sp++]='D'; sout[sp++]='E';
                    sout[sp++]='V'; sout[sp++]='T'; sout[sp++]='Y';
                    sout[sp++]='P'; sout[sp++]='E'; sout[sp++]=',';
                    { int k; for (k = 0; k < 4 && uid[k]; k++) sout[sp++] = uid[k]; }
                    sout[sp++]=',';
                    sout[sp++]= gw_devs[i].type;
                    sout[sp++]=',';
                    sout[sp++]= new_type;
                    sout[sp]='\0';
                    test_run_info((unsigned char *)sout);
                }
                gw_devs[i].type = new_type;
            }
            /* Always refresh rank — it may have been truncated/stale on a
             * previous sighting (e.g. device re-registered with a new rank). */
            gw_devs[i].rank = rank;
            gw_devs[i].last_seen_ms = now;
            /* Increment debounce counter (saturating at 255) */
            if (gw_devs[i].seen_count < 255)
                gw_devs[i].seen_count++;
            /* Require ≥2 sightings before marking online (phantom filter) */
            if (gw_devs[i].seen_count < 2)
                return;
            gw_devs[i].online = 1;
            /* R4-1: we have just heard the device, so it is LIVE.  The
             * state is reported when it CHANGES — that is the news the
             * operator needs — and the 8 s heartbeat keeps the line alive
             * otherwise. */
            {
                uint8_t prev_state = gw_devs[i].state;
                gw_devs[i].comm_ok = 1;
                gw_devs[i].state   = GW_STATE_LIVE;
                if (prev_state != GW_STATE_LIVE) {
                    /* The state changed (offline → live, or stale → live):
                     * that is worth a line even when the heartbeat is not
                     * due. */
                    gw_devs[i].last_heartbeat_ms = now;
                    gw_emit_online(&gw_devs[i], GW_STATE_LIVE);
                    return;
                }
            }
            /* Only send +ONLINE if was offline or heartbeat due (every 5s),
             * not on every frame (avoids host UI flicker). */
            if (!was_offline && (now - gw_devs[i].last_heartbeat_ms) < GW_HEARTBEAT_MS)
                return;
            gw_devs[i].last_heartbeat_ms = now;
            goto send_online;
        }
    }
    if (gw_dev_count < GW_MAX_DEVICES)
    {
        gw_dev_t *d = &gw_devs[gw_dev_count++];
        strncpy(d->uid, uid, sizeof(d->uid) - 1);
        d->uid[sizeof(d->uid) - 1] = '\0';
        d->type      = (type && type[0] == 'T') ? 'T' : (type && type[0] == 'G') ? 'G' : 'A';
        d->rank      = rank;
        d->fw_ver    = 0;
        d->online    = 0;       /* stay offline until debounce satisfied */
        d->seen_count = 1;      /* first sighting */
        d->last_seen_ms = now;
        d->last_heartbeat_ms = now;
        d->uid_fp = 0;
        d->uid_fp_valid = 0;
        d->net_state = GW_NETSTATE_IDLE;
        d->last_type_ms = 0;
        d->zone_id = DL_ZONE_ID_NONE;
        d->slot = 255u;
        d->beacon_cnt = 0;
        d->beacon_rate = 0;
        d->comm_ok   = 0;
        d->state     = GW_STATE_OFFLINE;
        /* R7-C: this slot may have held another device before (the table
         * is reused), so the coordinate belief is cleared and then
         * restored from the flash if this anchor has one. */
        gw_dev_reset_coord(d);
        gw_dev_restore_coord(d);
        /* Do NOT send +ONLINE yet — wait for 2nd sighting */
        return;
    }

    /* Table full and this is an unknown device → evict the LRU entry.
     * Prefer the oldest OFFLINE device (a genuinely departed one); if every
     * slot is still online, evict the oldest overall so a fresh device can
     * still register (the evicted one will re-register on its next sighting). */
    {
        int victim = -1;
        uint32_t oldest = 0xFFFFFFFFu;
        for (i = 0; i < gw_dev_count; i++) {
            if (!gw_devs[i].online && gw_devs[i].last_seen_ms < oldest) {
                oldest = gw_devs[i].last_seen_ms; victim = i;
            }
        }
        if (victim < 0) {
            oldest = 0xFFFFFFFFu;
            for (i = 0; i < gw_dev_count; i++) {
                if (gw_devs[i].last_seen_ms < oldest) {
                    oldest = gw_devs[i].last_seen_ms; victim = i;
                }
            }
        }
        if (victim < 0) return;   /* table empty — impossible */

        {
            gw_dev_t *d = &gw_devs[victim];
            strncpy(d->uid, uid, sizeof(d->uid) - 1);
            d->uid[sizeof(d->uid) - 1] = '\0';
            d->type       = (type && type[0] == 'T') ? 'T' : (type && type[0] == 'G') ? 'G' : 'A';
            d->rank       = rank;
            d->fw_ver     = 0;
            d->online     = 0;      /* stay offline until debounce satisfied */
            d->seen_count = 1;      /* first sighting */
            d->last_seen_ms = now;
            d->last_heartbeat_ms = now;
            d->uid_fp = 0;
            d->uid_fp_valid = 0;
            d->net_state = GW_NETSTATE_IDLE;
            d->last_type_ms = 0;
            d->zone_id = DL_ZONE_ID_NONE;
            d->slot = 255u;
            d->beacon_cnt = 0;
            d->beacon_rate = 0;
            d->comm_ok   = 0;
            d->state     = GW_STATE_OFFLINE;
            /* R7-C: the evicted device's coordinate must not stay in
             * the slot -- the new device would inherit it and the
             * conflict check would fire against the wrong anchor. */
            gw_dev_reset_coord(d);
            gw_dev_restore_coord(d);
        }
        /* Like a fresh registration: no +ONLINE until the 2nd sighting. */
        return;
    }

send_online:
    {
        /* R4-1: the state is LIVE — the device has just been heard. */
        gw_emit_online(&gw_devs[i], GW_STATE_LIVE);
    }
}

/* P1-4: rank collision detection.
 * The anchor rank is a CRC16 over the 96-bit STM32 UID, so two different
 * anchors can end up with the SAME 16-bit short address.  Both would then
 * be one and the same device in the host list (and one of them could steal
 * the other's TDMA slot).  The discovery frame carries a 64-bit fingerprint
 * of the UID; when it changes for a known rank we report the collision. */
void gateway_device_uid_fp(const char *uid, uint64_t fp)
{
    int i;
    for (i = 0; i < gw_dev_count; i++)
    {
        if (strcmp(gw_devs[i].uid, uid) != 0) continue;
        if (!gw_devs[i].uid_fp_valid) {
            gw_devs[i].uid_fp = fp;
            gw_devs[i].uid_fp_valid = 1;
            return;
        }
        if (gw_devs[i].uid_fp == fp) return;

        /* Different anchor behind the same rank — report once per pair. */
        {
            char out[80]; int pos = 0;
            out[pos++] = '+'; out[pos++] = 'R'; out[pos++] = 'A';
            out[pos++] = 'N'; out[pos++] = 'K'; out[pos++] = 'C';
            out[pos++] = 'O'; out[pos++] = 'L'; out[pos++] = 'L';
            out[pos++] = ',';
            pos += fmt_str(&out[pos], uid);
            out[pos++] = ',';
            pos += fmt_dec(&out[pos], (int)gw_devs[i].rank);
            out[pos++] = ',';
            out[pos++] = '1'; out[pos++] = '6';   /* 16-bit rank */
            out[pos] = '\0';
            test_run_info((unsigned char *)out);
        }
        /* Keep the newest fingerprint so the warning is not repeated. */
        gw_devs[i].uid_fp = fp;
    }
}

void gateway_device_version(const char *uid, uint16_t fw_ver)
{
    int i;
    char ver[9];
    for (i = 0; i < gw_dev_count; i++)
    {
        if (strcmp(gw_devs[i].uid, uid) == 0)
        {
            /* Only report when version changes (not on every blink) */
            if (gw_devs[i].fw_ver != fw_ver)
            {
                gw_devs[i].fw_ver = fw_ver;
                fw_version_str(ver, fw_ver);
                char out[48]; int pos;
                out[0] = '+'; out[1] = 'F'; out[2] = 'W'; out[3] = 'V'; out[4] = ',';
                out[5] = gw_devs[i].type; out[6] = ',';
                pos = 7;
                pos += fmt_str(&out[pos], uid);
                out[pos++] = ',';
                pos += fmt_str(&out[pos], ver);
                out[pos] = '\0';
                test_run_info((unsigned char *)out);
            }
            return;
        }
    }
    /* Unknown device — report once */
    fw_version_str(ver, fw_ver);
    {
        char out[48]; int pos;
        out[0] = '+'; out[1] = 'F'; out[2] = 'W'; out[3] = 'V'; out[4] = ',';
        out[5] = '?'; out[6] = ',';
        pos = 7;
        pos += fmt_str(&out[pos], uid);
        out[pos++] = ',';
        pos += fmt_str(&out[pos], ver);
        out[pos] = '\0';
        test_run_info((unsigned char *)out);
    }
}

void gateway_check_timeout(void)
{
    uint32_t now = HAL_GetTick();
    int i;

    /* P1-5: gateway self-heartbeat.  The gateway used to report its own
     * presence only inside AT+LIST, so the host had no way to tell "gateway
     * is alive but nothing else is talking" from "gateway is dead".  Emit
     * +ONLINE,GW01,GATEWAY,0 every 5 s from the main loop. */
    {
        static uint32_t last_gw_hb = 0;
        if ((uint32_t)(now - last_gw_hb) >= 5000u) {
            last_gw_hb = now;
            test_run_info((unsigned char *)"+ONLINE,GW01,GATEWAY,0,2");
        }
    }

    /* P0-2: the 1 Hz link matrix report.  One line per unordered pair of
     * roster members, with the reception rate in both directions. */
    {
        static uint32_t last_link_ms = 0;
        if ((uint32_t)(now - last_link_ms) >= 1000u) {
            last_link_ms = now;
            gw_link_report();
        }
    }

    /* R1-2: the presence tick.
     *
     * The presence union used to be computed only inside the UWB receive
     * path, so the "somebody has left" information could never be sent
     * when the zone went quiet — exactly when it matters most.  The tick
     * is 200 ms, half of DL_PRESENCE_TIMEOUT_MS (500 ms), so a member
     * that stops answering is noticed within one timeout plus one tick. */
    {
        static uint32_t last_presence_ms = 0;
        if ((uint32_t)(now - last_presence_ms) >= 200u) {
            last_presence_ms = now;
            gw_presence_tick(now);
        }
    }

    for (i = 0; i < gw_dev_count; i++)
    {
        uint32_t age_seen, age_hb;
        gw_dev_t *d = &gw_devs[i];
        if (!d->online) continue;

        age_seen = (uint32_t)(now - d->last_seen_ms);
        age_hb   = (uint32_t)(now - d->last_heartbeat_ms);

        if (age_seen > GW_TIMEOUT_MS)
        {
            d->online = 0;
            d->comm_ok = 0;
            d->state   = GW_STATE_OFFLINE;
            d->last_heartbeat_ms = now;  /* prevent immediate re-online */
            {
                char out[32];
                int pos;
                out[0] = '+'; out[1] = 'O'; out[2] = 'F'; out[3] = 'F'; out[4] = 'L';
                out[5] = 'I'; out[6] = 'N'; out[7] = 'E'; out[8] = ',';
                pos = 9;
                pos += fmt_str(&out[pos], d->uid);
                out[pos] = '\0';
                test_run_info((unsigned char *)out);
            }
            continue;
        }

        /* R4-1: the second level of the online semantics.
         *
         * The device has been heard within the last 15 s (it is still
         * "online"), but has it been heard within the last second?  That is
         * the question the operator actually asks: "is the link alive right
         * now?", not "was the link alive a quarter of a minute ago?".
         *
         * The transition is reported as it happens, because a link that
         * dies is the thing that has to be visible — the state that was
         * reported 8 s ago and never updated is exactly the failure the
         * whole stability plan is about. */
        {
            uint8_t st = (age_seen < (uint32_t)GW_PRESENCE_MS)
                       ? (uint8_t)GW_STATE_LIVE : (uint8_t)GW_STATE_STALE;
            d->comm_ok = (st == GW_STATE_LIVE) ? 1u : 0u;
            if (st != d->state) {
                d->state = st;
                gw_emit_online(d, st);
            }
        }

        if (age_hb > GW_HEARTBEAT_MS)
        {
            d->last_heartbeat_ms = now;
            gw_emit_online(d, d->state);
        }
    }
}

/*============================================================================
 * UWB frame TX helpers
 *============================================================================*/

/* P1-1: the retry spacing follows the TDMA slot.
 *
 * The grid is 8 slots of 6.25 ms.  A command that is repeated too soon
 * lands in the SAME slot as the previous attempt and therefore collides
 * with the same beacon again — the retry would be wasted on the very
 * same collision.  Waiting a whole slot between the attempts makes
 * consecutive attempts probe DIFFERENT slots, so the chance of hitting
 * an occupied slot drops with every retry.
 *
 * DL_SLOT_DTU_US is 6250 us; the wait is rounded UP because HAL_GetTick()
 * has a 1 ms resolution and a wait that is 1 us short would still land
 * in the same slot. */
#define GW_SLOT_PERIOD_MS   7

/* P1-1: the ACK window of a coordinate command.
 *
 * The anchor answers a COORD_WRITE / COORD_READ within a couple of
 * milliseconds — it only has to store (or read back) the value and send
 * a short answer.  So the window is SHORT: a long one would keep the
 * gateway from hearing the grid, and the grid is where the tag's
 * position reports come from.
 *
 * 12 attempts spaced by one slot cover ~320 ms, i.e. six whole rounds. */
#define GW_COORD_ACK_WINDOW_MS   20
#define GW_COORD_ACK_RETRIES     12

/* P1-1: print the func code and length of every frame that arrives
 * while we wait for an ACK.  Off by default: the grid produces 160
 * beacons per second and this print is the loudest thing on the UART
 * — it fills the receive ring and makes the host drop bytes. */
#define GW_DIAG_RX_VERBOSE   0

/* Send a UWB command and wait for the answer with a specific func code.
 * Returns 1 if the answer arrived, 0 if all retries were exhausted.
 * delay_ms:     per-attempt RX poll window
 * retries:      max TX attempts
 * retry_gap_ms: idle time between two attempts (P1-1: this is what
 *               makes the retries slot-aligned).  0 = retry at once.
 * ack_buf:      if not NULL, the answer frame is copied here
 * ack_max:      size of ack_buf */
static int gateway_cmd_tx_wait(uint16_t dst, uint8_t cmd_func,
                                uint8_t *payload, uint8_t payload_len,
                                uint8_t ack_func,
                                int delay_ms, int retries, int retry_gap_ms,
                                uint8_t *ack_buf, uint8_t ack_max)
{
    int _r, ack_ok = 0;
    for (_r = 0; _r < retries && !ack_ok; _r++) {
        /* P1-1: the gap between two attempts.  It comes FIRST so that the
         * retries probe different slots — see GW_SLOT_PERIOD_MS. */
        if (_r > 0 && retry_gap_ms > 0) Sleep((uint32_t)retry_gap_ms);
        gateway_send_uwb_ack(dst, cmd_func, payload, payload_len);
        {
            uint32_t dl = HAL_GetTick() + (uint32_t)delay_ms;
            /* Disable DW3000 EXTI IRQ during polling — the IRQ handler's
             * dwt_forcetrxoff() issues SPI commands that collide with our
             * own SPI reads (SYS_STATUS, RX_FINFO, rxdata), corrupting
             * frame data.  The polling loop handles all RX itself. */
            port_DisableEXT_IRQ();
            while (HAL_GetTick() < dl) {
                uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);

                /* Check for received frame FIRST. */
                if (st & SYS_STATUS_RXFCG_BIT_MASK) {
                    uint32_t fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
                    if (fl >= GW_HDR_LEN && fl <= GW_RX_MAX_FRAME_LEN) {
                        uint8_t rb[GW_RX_MAX_FRAME_LEN]; dwt_readrxdata(rb, fl, 0);
                        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
#if GW_DIAG_RX_VERBOSE
                        /* Diagnostic: print func code of every RX frame */
                        { char _rx[20]; int _rxp=0;
                          _rx[_rxp++]='R'; _rx[_rxp++]='X'; _rx[_rxp++]=':';
                          _rx[_rxp++]=gw_hex[(rb[9]>>4)&0xF]; _rx[_rxp++]=gw_hex[rb[9]&0xF];
                          _rx[_rxp++]=','; _rx[_rxp++]='L'; _rx[_rxp++]='=';
                          _rx[_rxp++]=gw_hex[(fl>>4)&0xF]; _rx[_rxp++]=gw_hex[fl&0xF];
                          _rx[_rxp++]='\r'; _rx[_rxp++]='\n'; _rx[_rxp]='\0';
                          test_run_info((unsigned char *)_rx); }
#endif
                        if (rb[9] == ack_func) {
                            ack_ok = 1;
                            if (ack_buf) {
                                uint8_t n = (fl < (uint32_t)ack_max) ? (uint8_t)fl : ack_max;
                                memcpy(ack_buf, rb, n);
                            }
                            break;
                        }
                        /* D3: the anchor REFUSED the coordinate (it was out
                         * of the deployment envelope).  That is a terminal
                         * answer, not a frame to be forwarded: retrying the
                         * same command would only be refused again.  It is
                         * handed to the caller like an ACK, and the caller
                         * checks the func code of the answer. */
                        if (rb[9] == FUNC_COORD_ERR && ack_func == FUNC_COORD_ACK) {
                            ack_ok = 1;
                            if (ack_buf) {
                                uint8_t n = (fl < (uint32_t)ack_max) ? (uint8_t)fl : ack_max;
                                memcpy(ack_buf, rb, n);
                            }
                            break;
                        }
                        /* P1-1: a frame that is NOT the answer we are waiting
                         * for is not thrown away.  The gateway is the only
                         * node that hears the whole grid, and the tag's
                         * position reports arrive 20 times a second —
                         * dropping them for the duration of an ACK wait
                         * would blank the host's map for a moment.  So the
                         * frame goes through the normal dispatcher, exactly
                         * as if it had arrived in the main loop. */
                        gateway_handle_uwb_rx(rb, (uint16_t)fl);
                    } else {
                        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                    }
                    /* MUST re-enable RX after consuming a frame: the EXTI
                     * IRQ handler calls dwt_forcetrxoff() which forces the
                     * DW3000 to IDLE — RXAUTR can't keep RX running. */
                    dwt_rxenable(DWT_START_RX_IMMEDIATE);
                }

                /* Clean RX errors AFTER handling any good frame. */
                if (st & SYS_STATUS_ALL_RX_ERR) {
                    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                    dwt_rxenable(DWT_START_RX_IMMEDIATE);
                }

                /* No unconditional dwt_rxenable() — prevents aborting
                 * incoming frames mid-preamble.  RX is maintained by the
                 * explicit dwt_rxenable() calls above (after frame/error). */
                Sleep(1);
            }
            /* Re-enable DW3000 EXTI IRQ after polling — the sniffer loop
             * (or next TX) needs IRQ for normal operation.  Clear stale
             * pending bit first so a frame received during the final ms
             * of polling doesn't trigger a spurious IRQ. */
            EXTI->PR1 = (1u << 12);
            port_EnableEXT_IRQ();
        }
    }
    return ack_ok;
}

/* Send a UWB command and wait for its ACK.  See gateway_cmd_tx_wait(). */
static int gateway_send_cmd_wait_ack(uint16_t dst, uint8_t cmd_func,
                                      uint8_t *payload, uint8_t payload_len,
                                      uint8_t ack_func, int delay_ms, int retries,
                                      int retry_gap_ms)
{
    return gateway_cmd_tx_wait(dst, cmd_func, payload, payload_len,
                               ack_func, delay_ms, retries, retry_gap_ms,
                               NULL, 0);
}

/* Build and send a UWB data frame immediately.
 * Assumes radio is idle (caller should be in Phase 7 or after forcetrxoff).
 * src_addr: IEEE 802.15.4 short source address of sender.
 *           Master uses GW_MASTER_ADDR (0x0001).
 *           Slave uses its own rank. */
void gateway_send_uwb_ack(uint16_t dst_addr, uint8_t func,
                          uint8_t *payload, uint8_t payload_len)
{
    uint16_t src_addr = GW_MASTER_ADDR;
    gateway_send_uwb_ack_ex(dst_addr, src_addr, func, payload, payload_len);
}

void gateway_send_uwb_ack_ex(uint16_t dst_addr, uint16_t src_addr, uint8_t func,
                              uint8_t *payload, uint8_t payload_len)
{
    uint8_t frame[127];
    int i;

    if (payload_len > 127 - GW_HDR_LEN - 2) return;  /* too long */

    /* IEEE 802.15.4 MAC header */
    frame[0] = 0x41;  /* FC[0]: frame type=data, src=short, dst=short */
    frame[1] = 0x88;  /* FC[1]: no security, no pending, no ACK req, PAN compression */
    frame[2] = 0;     /* SEQ */
    frame[3] = 0xCA;  /* PAN[0] */
    frame[4] = 0xDE;  /* PAN[1] */
    frame[5] = dst_addr & 0xFF;        /* DST[0] */
    frame[6] = (dst_addr >> 8) & 0xFF; /* DST[1] */
    frame[7] = src_addr & 0xFF;         /* SRC[0] */
    frame[8] = (src_addr >> 8) & 0xFF;  /* SRC[1] */
    frame[9] = func;

    for (i = 0; i < payload_len; i++)
        frame[GW_HDR_LEN + i] = payload[i];

    {
        uint16_t total = GW_HDR_LEN + payload_len;  /* DW3000 auto-appends FCS */
        int tx_ok = 0;

        /* Disable DW3000 IRQ during TX to prevent EXTI handler's
         * dwt_forcetrxoff() from aborting our transmission. */
        port_DisableEXT_IRQ();

        dwt_forcetrxoff();

        port_rf_switch_tx();  /* PA7=TX_EN=1, PA6=RX_EN=0 */

        dwt_writetxdata(total, frame, 0);
        dwt_writetxfctrl(total, 0, 0);
        if (dwt_starttx(DWT_START_TX_IMMEDIATE) == DWT_SUCCESS) {
            { uint32_t tx_dl = HAL_GetTick() + 10u;
              while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
                if (HAL_GetTick() > tx_dl) break;
              }
            }
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
            tx_ok = 1;
        }

        port_rf_switch_rx();  /* PA7=TX_EN=0, PA6=RX_EN=1 */
        dwt_forcetrxoff();

        /*=== Print TX confirm BEFORE re-enabling EXTI ===
         * UART TX takes ~1ms — if EXTI were enabled during this time,
         * a received frame would trigger IRQ → dwt_forcetrxoff() → DW3000=IDLE,
         * breaking any inline polling loop that follows.
         * Printing NOW (EXTI still disabled) eliminates this gap entirely. */
        if (func == FUNC_PREP_CMD    || func == FUNC_COORD_WRITE ||
            func == FUNC_OTA_PREPARE || func == FUNC_STOP_TDOA  ||
            func == FUNC_START_TDOA  || func == FUNC_OTA_END    ||
            func == FUNC_OTA_ABORT   || func == FUNC_OTA_DATA) {
            char _tx[24]; int _txp = 0;
            _tx[_txp++]='T'; _tx[_txp++]='X'; _tx[_txp++]=',';
            _tx[_txp++]='F'; _tx[_txp++]='=';
            _tx[_txp++]=gw_hex[(func>>4)&0xF]; _tx[_txp++]=gw_hex[func&0xF];
            _tx[_txp++]=',';
            if (tx_ok) {
                _tx[_txp++]='O';
            } else {
                _tx[_txp++]='E'; _tx[_txp++]='R'; _tx[_txp++]='R';
            }
            _tx[_txp++]='\r'; _tx[_txp++]='\n'; _tx[_txp]='\0';
            test_run_info((unsigned char *)_tx);
        }

        /* Clear any EXTI pending that may have been set during TX,
         * THEN re-enable IRQ — gap from here to caller's disable is
         * just a few instructions (function epilogue). */
        EXTI->PR1 = (1u << 12);
        port_EnableEXT_IRQ();

        dwt_rxenable(DWT_START_RX_IMMEDIATE);
    }
}

/*============================================================================
 * Gateway UWB response handler — called from Phase 1 RX
 *============================================================================*/
void gateway_handle_uwb_rx(uint8_t *frame, uint16_t len)
{
    uint8_t func = frame[9];
    uint16_t src_addr = (uint16_t)(frame[7] | (frame[8] << 8));
    char out[160];   /* P2-4: the +POS line grew (the motion fields) */
    int pos;
    (void)len;  /* unused — frame length checked by caller */

    if (func == FUNC_FIND_ACK)
    {
        uint8_t state = frame[GW_HDR_LEN];
        /* Register the device so it appears in the host device list. */
        {
            char uid[8];
            uid[0] = gw_hex[(src_addr >> 12) & 0xF]; uid[1] = gw_hex[(src_addr >>  8) & 0xF];
            uid[2] = gw_hex[(src_addr >>  4) & 0xF]; uid[3] = gw_hex[ src_addr        & 0xF];
            uid[4] = '\0';
            gateway_device_seen(uid, "ANCHOR", src_addr);
        }
        /* +FIND,<UID_HEX4>,<STATE> */
        out[0] = '+'; out[1] = 'F'; out[2] = 'I'; out[3] = 'N'; out[4] = 'D'; out[5] = ',';
        pos = 6;
        pos += fmt_hex4(&out[pos], src_addr);
        out[pos++] = ',';
        out[pos++] = state ? '1' : '0';
        out[pos] = '\0';
        test_run_info((unsigned char *)out);
    }
    else if (func == FUNC_ANCHOR_DISCOVERY)
    {
        /* Anchor discovery beacon (0xEC) — an anchor that is powered on but
         * not yet in a network is announcing itself.  Register it so the
         * operator can pick it (or another anchor) as Root.
         * src_addr = anchor rank (16-bit short address). */
        char uid[8];
        uid[0] = gw_hex[(src_addr >> 12) & 0xF]; uid[1] = gw_hex[(src_addr >>  8) & 0xF];
        uid[2] = gw_hex[(src_addr >>  4) & 0xF]; uid[3] = gw_hex[ src_addr        & 0xF];
        uid[4] = '\0';
        gateway_device_seen(uid, "ANCHOR", src_addr);
        /* Firmware version carried in the discovery payload [12..13] */
        if (len >= (uint16_t)(GW_HDR_LEN + 4)) {
            uint16_t fw = (uint16_t)(frame[GW_HDR_LEN+2] | (frame[GW_HDR_LEN+3] << 8));
            gateway_device_version(uid, fw);
        }
        /* P1-4: UID fingerprint — detect two different anchors that ended up
         * behind the same 16-bit rank (they would collapse into one device
         * in the host list and fight over one TDMA slot). */
        if (len >= (uint16_t)(DL_TS_DISC_UID_IDX + 8)) {
            uint64_t fp = 0;
            int k;
            for (k = 0; k < 8; k++)
                fp |= ((uint64_t)frame[DL_TS_DISC_UID_IDX + k]) << (k * 8);
            gateway_device_uid_fp(uid, fp);
        }
        /* P1-3: report the anchor's network state (0=idle, 1=starting,
         * 2=wait_confirm, 3=running) so the host can verify — 2..3 s after
         * NETSTART — that every roster member actually reached RUNNING.
         * The state byte lives at payload offset 4 (frame index 14). */
        if (len >= (uint16_t)(GW_HDR_LEN + 5) && frame[GW_HDR_LEN + 4] <= 3) {
            char sout[24];
            int sp = 0;
            sout[sp++]='+'; sout[sp++]='N'; sout[sp++]='E'; sout[sp++]='T';
            sout[sp++]='S'; sout[sp++]='T'; sout[sp++]='A'; sout[sp++]='T';
            sout[sp++]='E'; sout[sp++]=',';
            sp += fmt_hex4(&sout[sp], src_addr);
            sout[sp++]=',';
            sout[sp++] = (char)('0' + frame[GW_HDR_LEN + 4]);
            sout[sp]='\0';
            test_run_info((unsigned char *)sout);
        }
    }
    else if (func == FUNC_COORD_ERR)
    {
        /* D3: the anchor refused a coordinate write.  When it arrives
         * outside a waiting window (the gateway had already given up),
         * report it to the host all the same — a silent refusal would
         * leave the host believing in a coordinate that was never
         * stored. */
        coord_err_report(src_addr,
                         (len > (uint16_t)GW_HDR_LEN &&
                          frame[GW_HDR_LEN] == GW_COORD_ERR_REASON_FORMAT)
                             ? "FORMAT" : "RANGE");
    }
    else if (func == FUNC_DL_POS_REPORT)
    {
        char uid[8];
        int16_t x, y, z;
        uint16_t q;
        /* The flags and the residual live at bytes 20 and 21 of the report
         * (the two-byte tail pad of the CURRENT 32-byte format sits at
         * 30-31).  A report from an older tag is shorter, so both are only
         * read when the frame is long enough -- otherwise they stay
         * "unknown". */
        uint8_t  pos_flags = 0;
        uint8_t  pos_rms_mm = 0;
        /* The zone the fix was solved in (M2).  The same (x,y) means
         * different things in different zones, so the zone travels WITH the
         * position — a consumer that drops it mixes two coordinate
         * systems.  A report from an older tag does not carry it, and then
         * the zone stays "none". */
        uint8_t  pos_zone = DL_ZONE_ID_NONE;
        /* P2-4: the MOTION of the tag.  A position that was CARRIED FORWARD
         * to the present (P0-M1) is a different kind of number than one
         * that was measured where it stands, and the consumer has to be
         * able to tell them apart.  A report from an older tag does not
         * carry these fields, and then the motion is "none". */
        uint8_t  pos_flags2 = 0;
        int16_t  pos_vx_cm_s = 0;
        int16_t  pos_vy_cm_s = 0;
        uint16_t pos_age_ms  = 0;
        /* P3: WHICH FORMAT the report is.  The report has grown three times
         * and an old tag still sends the old layout, so the consumer has to
         * be told -- otherwise it reads the motion out of a frame that has
         * none (or, worse, out of a frame whose tail is the absorber). */
        uint8_t  pos_pv = DL_POS2_FORMAT_LEGACY;

        /* P0: the coordinates and the quality are read from bytes 10..17.
         * A truncated frame (the caller only guarantees the 10-byte
         * header) used to be read as "valid coordinates" out of whatever
         * was left in the RX buffer, and the host drew that ghost
         * position and smoothed towards it.  A report that does not carry
         * the full payload is DROPPED. */
        if (len < (uint16_t)(GW_HDR_LEN + 8)) return;

        x = (int16_t)(frame[GW_HDR_LEN]     | (frame[GW_HDR_LEN+1] << 8));
        y = (int16_t)(frame[GW_HDR_LEN+2]   | (frame[GW_HDR_LEN+3] << 8));
        z = (int16_t)(frame[GW_HDR_LEN+4]   | (frame[GW_HDR_LEN+5] << 8));
        q = (uint16_t)(frame[GW_HDR_LEN+6] | (frame[GW_HDR_LEN+7] << 8));
        if (len >= (uint16_t)(GW_HDR_LEN + 12)) {
            pos_flags  = frame[GW_HDR_LEN + 10];
            pos_rms_mm = frame[GW_HDR_LEN + 11];
        }
        /* P1-3 (batch 3): the zone may only be read from a frame that is
         * LONG ENOUGH to carry it with a clean absorber behind it.  In the
         * 24-byte format the absorber sat at [22-23] -- the very byte the
         * zone lives in -- and that pair IS the FCS slot (the DW3210's
         * IEEE 802.15.4 CRC-16 lands there), so a 23/24-byte frame
         * carried a RANDOM zone.  A random zone is
         * worse than no zone: the same (x,y) means different things in
         * different zones, so the tag's coordinates would be read in the
         * wrong coordinate system.  DL_POS_MIN_ZONE_LEN (26) is the first
         * format that carried the zone with a clean absorber behind it. */
        pos_zone = dl_pos_frame_zone(frame, len);
        /* P2-4: the motion fields live at the end of the (now 32-byte)
         * report.  The frame the gateway receives IS the tag's frame, so
         * the DL_POS_* offsets are absolute — the same way the zone above
         * is read.
         *
         * ONLY a FULL 32-byte frame may be parsed for the motion: in a
         * shorter one the tail of the age is missing, and the age would be
         * read as a random large number — which the consumer then
         * extrapolates by metres.  A tag that runs the old firmware sends
         * 26 bytes, and then the report carries no motion at all — which
         * is exactly what the missing bytes mean.
         *
         * P3: and the frame must also SAY that it is the current format.
         * A full frame whose version bits say 2 or 3 is a report of a
         * layout this firmware does not know: its bytes are NOT the motion
         * fields, so they must not be read as such — the gateway forwards
         * the version and lets the consumer refuse it. */
        pos_pv = dl_pos_frame_format(frame, len);
        if (pos_pv == DL_POS2_FORMAT_CURRENT) {
            pos_flags2 = dl_pos_frame_flags2(frame, len);
            pos_vx_cm_s = dl_pos_frame_vx(frame, len);
            pos_vy_cm_s = dl_pos_frame_vy(frame, len);
            pos_age_ms  = dl_pos_frame_age_ms(frame, len);
        }
        /* Mark tag online + extract firmware version */
        {
            uid[0] = gw_hex[(src_addr >> 12) & 0xF]; uid[1] = gw_hex[(src_addr >>  8) & 0xF];
            uid[2] = gw_hex[(src_addr >>  4) & 0xF]; uid[3] = gw_hex[ src_addr        & 0xF];
            uid[4] = '\0';
            /* The tag's source address IS its id (CRC16 over its UID), so
             * the host can tell two tags apart.  Rank 0 stays reserved for
             * the gateway. */
            gateway_device_seen(uid, "TAG", src_addr);
            /* Extract firmware version from position report (bytes 18-19) */
            if (len >= GW_HDR_LEN + 10) {
                uint16_t fw = (uint16_t)(frame[GW_HDR_LEN+8] | (frame[GW_HDR_LEN+9] << 8));
                gateway_device_version(uid, fw);
            }
        }
        /* +POS,<UID>,<X.XX>,<Y.YY>,<Z.ZZ>,<Q>[,<FLAGS>,<RMS_MM>]
         *
         * The coords are in meters and the quality is the 0..1000 SCORE
         * (bigger is better; 65535 means "no solution").  The flags and the
         * residual are APPENDED at the end, so a parser that only knows the
         * old six fields still reads the old line correctly.  So are the
         * round counter, the zone, the motion and (P3) the format version
         * "PV=" -- every one of them is appended, never inserted. */
        out[0] = '+'; out[1] = 'P'; out[2] = 'O'; out[3] = 'S'; out[4] = ',';
        pos = 5;
        pos += fmt_hex4(&out[pos], src_addr);
        out[pos++] = ',';
        pos += fmt_coord(&out[pos], (int)x);
        out[pos++] = ',';
        pos += fmt_coord(&out[pos], (int)y);
        out[pos++] = ',';
        pos += fmt_coord(&out[pos], (int)z);
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)q);
        /* The flags and the residual are ALWAYS appended, even when the
         * report is too short to carry them (an old 26-byte tag): the
         * sequence number is appended after them, so the host reads
         * fixed positions.  When the fields were omitted the host used to
         * read the sequence number as the flags -- a sequence of 1 looked
         * like "Z_VALID". */
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)pos_flags);
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)pos_rms_mm);
        /* P1-7: the round counter of the tag, APPENDED at the end so that
         * a parser that only knows the old fields still reads the old line
         * correctly. */
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)frame[2]);
        /* M2: the zone, appended after everything else for the same
         * reason.  DL_ZONE_ID_NONE (255) means "this fix was not solved in
         * any zone" — the old behaviour, and the value a tag that runs the
         * old firmware sends. */
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)pos_zone);
        /* P2-4: the MOTION, appended last for the same reason.  The
         * second flag byte says whether the position was CARRIED FORWARD
         * to the present (and whether a velocity fit hit the speed
         * ceiling); the velocity is in cm/s and the age in ms.  A tag
         * that runs the old firmware sends 0 here, which is right: it
         * never extrapolates. */
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)pos_flags2);
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)pos_vx_cm_s);
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)pos_vy_cm_s);
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)pos_age_ms);
        /* P3: the FORMAT of the report, appended last for the same reason.
         * 0 = the old 26-byte report (no motion at all), 1 = the current
         * 32-byte one, 2/3 = a layout this firmware does not know -- the
         * consumer must refuse it rather than read the fields above out of
         * it. */
        out[pos++] = ',';
        out[pos++] = 'P'; out[pos++] = 'V'; out[pos++] = '=';
        pos += fmt_dec(&out[pos], (int)pos_pv);
        out[pos] = '\0';
        test_run_info((unsigned char *)out);

        /* P1-7: the reports that never arrived.
         *
         * Byte 2 of the report carries the round counter of the tag (see
         * tag_build_pos_report).  A round in which the report could not be
         * sent leaves a hole in that counter -- and the hole is exactly the
         * loss the operator has to see.  Until now the gateway threw the
         * byte away, so a tag that was silently dropping half of its
         * reports looked exactly like one that worked.
         *
         * The counter is 8 bit and wraps, so the distance is taken modulo
         * 256.  Two cases are NOT losses:
         *
         *  - a DEGRADED report (the tag is alive but has no network): the
         *    tag slows down on purpose, so its holes are deliberate;
         *  - a hole bigger than GW_POS_MAX_GAP rounds: that is the tag
         *    restarting (its counter starts over), not a burst of losses.
         */
        {
            uint8_t  seq = frame[2];
            gw_dev_t *d  = gw_find_dev(uid);
            if (d) {
                int gap = 0;
                if (d->pos_seq_valid) {
                    gap = (int)(uint8_t)(seq - d->pos_seq_last);
                    if (gap == 0) {
                        /* the same frame twice — not a new round */
                        d->pos_degraded =
                            (pos_flags & DL_POS_FLAG_DEGRADED) ? 1 : 0;
                    }
                }
                if (!(d->pos_seq_valid && gap == 0)) {
                    d->pos_seq_valid = 1;
                    d->pos_seq_last  = seq;
                    d->pos_rx++;
                    if (gap > 1 && gap <= GW_POS_MAX_GAP
                        && !(pos_flags & DL_POS_FLAG_DEGRADED)
                        && !d->pos_degraded) {
                        d->pos_lost += (uint32_t)(gap - 1);
                        {
                            char mo[48]; int mp = 0;
                            mo[mp++]='+'; mo[mp++]='P'; mo[mp++]='O';
                            mo[mp++]='S'; mo[mp++]='M'; mo[mp++]='I';
                            mo[mp++]='S'; mo[mp++]='S'; mo[mp++]=',';
                            mp += fmt_hex4(&mo[mp], src_addr);
                            mo[mp++]=',';
                            mp += fmt_dec(&mo[mp], gap - 1);
                            mo[mp++]=',';
                            mp += fmt_dec(&mo[mp], (int)d->pos_lost);
                            mo[mp++]='\r'; mo[mp++]='\n'; mo[mp]='\0';
                            test_run_info((unsigned char *)mo);
                        }
                    }
                    d->pos_degraded =
                        (pos_flags & DL_POS_FLAG_DEGRADED) ? 1 : 0;
                }
            }
        }
    }
    else if (func == FUNC_NETWORK_ACK)
    {
        /* An anchor acknowledges the NETWORK_START broadcast.
         *
         * P0-1: this used to be handled INSIDE the blocking 2 s burst loop,
         * which discarded every other frame that arrived in the meantime --
         * including the tag's position reports.  It is now part of the
         * ordinary receive path, so nothing is lost any more.
         *
         * Parse: [10-11]=root_rank, [13]=slot_idx, [14]=n_neighbors,
         *         [15]=zone_id, [16-17]=ref_rank.
         * Byte 12 (the old hierarchy level) is NOT read any more: the
         * hierarchy is gone (M3), and the zone role the ACK now carries is
         * at [15]. */
        uint16_t ack_root;
        uint8_t  slot_idx;
        uint8_t  n_neigh;
        uint8_t  ack_zone = DL_ZONE_ID_NONE;
        uint16_t ack_ref  = 0xFFFFu;
        uint16_t src_rank;
        if (len < (uint16_t)(DL_TS_NETACK_NNEIGH_IDX + 1)) return;
        ack_root = (uint16_t)(frame[DL_TS_NETACK_ROOT_IDX] |
                   ((uint16_t)frame[DL_TS_NETACK_ROOT_IDX + 1] << 8));
        slot_idx = frame[DL_TS_NETACK_SLOT_IDX];
        n_neigh  = frame[DL_TS_NETACK_NNEIGH_IDX];
        /* The zone the anchor joined and the clock reference it picked.
         * An ACK from the old firmware is 15 bytes long and carries
         * neither, so both stay at their "unknown" values. */
        if (len >= (uint16_t)(DL_TS_NETACK_ZONE_IDX + 1)) {
            ack_zone = frame[DL_TS_NETACK_ZONE_IDX];
        }
        if (len >= (uint16_t)(DL_TS_NETACK_REF_RANK_IDX + 2)) {
            ack_ref = (uint16_t)(frame[DL_TS_NETACK_REF_RANK_IDX] |
                        ((uint16_t)frame[DL_TS_NETACK_REF_RANK_IDX + 1] << 8));
        }
        src_rank = (uint16_t)(frame[7] | ((uint16_t)frame[8] << 8));
        (void)ack_root; (void)slot_idx;

        /* Count each anchor only once, even though it ACKs on every
         * broadcast of the burst. */
        if (gw_ns.active && gw_ns_add_ack(src_rank)) {
            char auid[8];
            auid[0] = gw_hex[(src_rank >> 12) & 0xF];
            auid[1] = gw_hex[(src_rank >>  8) & 0xF];
            auid[2] = gw_hex[(src_rank >>  4) & 0xF];
            auid[3] = gw_hex[ src_rank        & 0xF];
            auid[4] = '\0';
            gateway_device_seen(auid, "ANCHOR", src_rank);
            /* P1-1: report how many anchors this one hears.  The Root's
             * neighbour count is its coverage -- a Root that hears almost
             * nobody cannot complete the network, so the host can suggest
             * a better Root.
             *
             * M2: the zone the anchor joined and the clock reference it
             * picked are appended (zone id, then the reference rank --
             * 65535 = "no reference yet").  They are appended at the END,
             * so a host that only knows the two old fields still reads the
             * old line correctly. */
            {
                char nout[48]; int np = 0;
                nout[np++]='+'; nout[np++]='N'; nout[np++]='E';
                nout[np++]='T'; nout[np++]='N'; nout[np++]='B';
                nout[np++]='R'; nout[np++]=',';
                np += fmt_dec(&nout[np], (int)src_rank);
                nout[np++]=',';
                np += fmt_dec(&nout[np], (int)n_neigh);
                nout[np++]=',';
                np += fmt_dec(&nout[np], (int)ack_zone);
                nout[np++]=',';
                np += fmt_dec(&nout[np], (int)ack_ref);
                nout[np]='\0';
                test_run_info((unsigned char *)nout);
            }
        }
    }
    else if (func == FUNC_OTA_ACK)
    {
        /* +OTA_ACK,<UID_HEX4>,<SEQ>,<STATUS>
         * seq    = frame[10..11] 16-bit echo of chunk sequence number
         * status = frame[12]     0=OK, 1=CRC error, 2=flash error */
        uint16_t seq    = (uint16_t)(frame[GW_HDR_LEN]) | ((uint16_t)(frame[GW_HDR_LEN + 1]) << 8);
        uint8_t  status = frame[GW_HDR_LEN + 2];

        /* Broadcast OTA: track multi-device ACKs.  If consumed by
         * broadcast handler, skip unicast ARQ processing below. */
        if (bcast_state == BCAST_OTA_ACTIVE) {
            gateway_bcast_ota_on_ack(seq, status, src_addr);
            /* Don't print per-device ACK in broadcast mode — host
             * gets summary via +OTA_PROGRESS. */
            return;
        }

        /* Feed into SW-ARQ state machine first (may print +OTA_PROGRESS).
         * Only print +OTA_ACK if this was the FIRST copy — suppress duplicates
         * from the device's 2× burst to avoid flooding the host UART parser. */
        if (gateway_ota_arq_on_ack(seq, status)) {
            out[0] = '+'; out[1] = 'O'; out[2] = 'T'; out[3] = 'A';
            out[4] = '_'; out[5] = 'A'; out[6] = 'C'; out[7] = 'K';
            out[8] = ','; pos = 9;
            pos += fmt_hex4(&out[pos], src_addr);
            out[pos++] = ',';
            out[pos++] = gw_hex[(seq >> 12) & 0xF];
            out[pos++] = gw_hex[(seq >> 8) & 0xF];
            out[pos++] = gw_hex[(seq >> 4) & 0xF];
            out[pos++] = gw_hex[seq & 0xF];
            out[pos++] = ',';
            out[pos++] = status == 0 ? '0'
                       : status == 1 ? '1'
                       : '2';
            out[pos] = '\0';
            test_run_info((unsigned char *)out);
        }
    }
    else if (func == FUNC_DOWNLINK_BEACON)
    {
        // Anchor TimeSync beacon (0xEE) — mark anchor online
        // src_addr = anchor's rank (short address from frame[7..8])
        char uid[8];
        uid[0] = gw_hex[(src_addr >> 12) & 0xF];
        uid[1] = gw_hex[(src_addr >>  8) & 0xF];
        uid[2] = gw_hex[(src_addr >>  4) & 0xF];
        uid[3] = gw_hex[ src_addr        & 0xF];
        uid[4] = '\0';
        gateway_device_seen(uid, "ANCHOR", src_addr);

        /* P0-2: the beacon's flags byte says whether this anchor HAS a
         * coordinate.  The gateway hears every beacon of the grid, so it
         * knows the coordinate state of every anchor without asking. */
        if (len >= (uint16_t)(DL_TS_FLAGS_IDX + 1))
            gw_set_coord_state(src_addr,
                (frame[DL_TS_FLAGS_IDX] & DL_TS_FLAG_COORD_VALID) ? 1 : 0);

        /* P5-1: the beacon carries the OWNER's configured coordinates — the
         * very bytes the tag solves with.  The gateway hears every beacon
         * of the grid, so it learns the layout of the zone just by
         * listening, and it can tell whether two anchors are standing on
         * the same spot (a degenerate TDOA pair that nothing else in the
         * system would ever report).
         *
         * The coordinates are signed centimetres; the frame carries them
         * as uint16, so they are read back the same way they were written. */
        if (len >= (uint16_t)(DL_TS_COORD_IDX + 6) &&
            (frame[DL_TS_FLAGS_IDX] & DL_TS_FLAG_COORD_VALID)) {
            gw_dev_t *d = gw_find_dev(uid);
            if (d) {
                int16_t nx = (int16_t)((uint16_t)frame[DL_TS_COORD_IDX] |
                              ((uint16_t)frame[DL_TS_COORD_IDX + 1] << 8));
                int16_t ny = (int16_t)((uint16_t)frame[DL_TS_COORD_IDX + 2] |
                              ((uint16_t)frame[DL_TS_COORD_IDX + 3] << 8));
                int16_t nz = (int16_t)((uint16_t)frame[DL_TS_COORD_IDX + 4] |
                              ((uint16_t)frame[DL_TS_COORD_IDX + 5] << 8));
                /* What the anchor says -- kept apart from what the
                 * gateway believes, so that a disagreement can be
                 * REPORTED instead of overwriting the belief (R7-B). */
                int bchanged = (!d->bcoord_valid ||
                                d->bcx != nx || d->bcy != ny || d->bcz != nz);
                d->bcx = nx; d->bcy = ny; d->bcz = nz;
                d->bcoord_valid = 1;

                if (!d->coord_xyz_valid) {
                    /* The gateway has no coordinate for this anchor yet:
                     * learn it from the beacon.  This is how the layout
                     * reaches the host when nobody wrote it down. */
                    d->cx = nx; d->cy = ny; d->cz = nz;
                    d->coord_xyz_valid = 1;
                    d->coord_conflict = 0;
                    /* R7-C: the learned coordinate becomes the gateway's
                     * belief and goes into the flash — otherwise the
                     * belief would be gone at the next power cycle and
                     * the conflict check would have nothing to compare
                     * the beacon against.  Only the flag is set here: the
                     * write itself happens in the main loop, because
                     * erasing a flash page takes the flash bus away for
                     * ~20 ms and the radio must keep running. */
                    gw_cfg_set(d->uid, nx, ny, nz);
                    /* Only on a CHANGE -- a beacon every slot would
                     * otherwise flood the UART. */
                    if (bchanged) gw_report_coord_learned(d);
                }
                else if (d->cx != nx || d->cy != ny || d->cz != nz) {
                    /* R7-B: THE GATEWAY AND THE ANCHOR DISAGREE.
                     *
                     * The table holds the last value the gateway was told
                     * (a write the anchor confirmed, or a read-back); the
                     * beacon holds what the anchor really has now.  The
                     * anchor has been moved or re-programmed behind the
                     * gateway's back -- and a network formed on that state
                     * solves against a coordinate nobody believes.
                     *
                     * The table is NOT overwritten: the belief stays, the
                     * disagreement is reported, and the host refuses to
                     * form the network.
                     *
                     * TWO beacons in a row have to disagree before it is
                     * called a conflict: a single beacon that was already
                     * in the air when the anchor was written still carries
                     * the old value, and that is not a conflict. */
                    if (d->coord_conflict_cnt < 255u) d->coord_conflict_cnt++;
                    if (d->coord_conflict_cnt >= 2u &&
                        (!d->coord_conflict || bchanged)) {
                        d->coord_conflict = 1;
                        gw_report_coord_pair(d);
                    }
                }
                else {
                    /* They agree again -- the conflict is over, and the
                     * host has to hear that too (otherwise it would keep
                     * refusing to form the network for ever). */
                    d->coord_conflict_cnt = 0;
                    if (d->coord_conflict) {
                        d->coord_conflict = 0;
                        gw_report_coord_pair(d);
                    }
                }
            }
        }

        /* M5: THE ZONE AND THE SLOT OF THIS ANCHOR.
         *
         * Both are in the anchor's own beacon, so the gateway learns the
         * zone layout just by listening — no extra uplink, and no answer
         * to interpret.  The host needs them to draw the zones and to tell
         * the operator which anchor is where.
         *
         * The line is +ZONE,<uid>,<zone>,<slot> and is sent only when
         * something CHANGES, so the UART stays quiet. */
        {
            gw_dev_t *d = gw_find_dev(uid);
            uint8_t  bz = DL_ZONE_ID_NONE;
            uint8_t  bs = 255u;
            if (len >= (uint16_t)(DL_TS_ZONE_IDX + 1)) bz = frame[DL_TS_ZONE_IDX];
            if (len >= (uint16_t)(DL_TS_SLOT_IDX + 1)) bs = frame[DL_TS_SLOT_IDX];
            if (d) {
                d->beacon_cnt++;
                if (d->zone_id != bz || d->slot != bs) {
                    char sout[40]; int sp = 0;
                    d->zone_id = bz;
                    d->slot    = bs;
                    sout[sp++]='+'; sout[sp++]='Z'; sout[sp++]='O';
                    sout[sp++]='N'; sout[sp++]='E'; sout[sp++]=',';
                    sp += fmt_str(&sout[sp], uid);
                    sout[sp++]=',';
                    sp += fmt_dec(&sout[sp], (int)bz);
                    sout[sp++]=',';
                    sp += fmt_dec(&sout[sp], (int)bs);
                    sout[sp]='\0';
                    test_run_info((unsigned char *)sout);
                }
            }
        }

        /* P1-5: derive the anchor's network state from the beacon it just
         * sent, and report it to the host.
         *
         * The gateway HEARS every beacon of the grid, so it knows which
         * anchors are really on it — no extra uplink is needed:
         *   the zone's reference     → running
         *   a member, slot != 255   → admitted to the grid, running
         *   a member, slot == 255   → still waiting for the zone to confirm
         *
         * Nothing ever emitted +NETSTATE before, so the host's post-
         * formation check reported EVERY member as "未上报" and the map
         * could not tell who was in the network.  The line is sent only
         * when the state CHANGES, so the UART stays quiet.
         */
        if (len >= (uint16_t)(DL_TS_ROLE_IDX + 1)) {
            uint8_t st = GW_NETSTATE_IDLE;
            uint8_t role = frame[DL_TS_ROLE_IDX];
            uint8_t slot = frame[DL_TS_SLOT_IDX];
            /* M7/P0-1: the role byte's ENCODING depends on the sender's
             * firmware — with the ROLE_V2 flag it is the DL_ZONE_ROLE_*
             * encoding (1 = the zone's reference), without it the old
             * polarity (0 = the zone's reference).  The gateway reads both
             * so a half-flashed network still reports a sensible state. */
            uint8_t bflags = (len >= (uint16_t)(DL_TS_FLAGS_IDX + 1))
                           ? frame[DL_TS_FLAGS_IDX] : 0;
            uint8_t is_ref = (bflags & DL_TS_FLAG_ROLE_V2)
                           ? (uint8_t)(role == DL_ZONE_ROLE_REF)
                           : (uint8_t)(role == 0u);
            gw_dev_t *d;

            if (is_ref)            st = GW_NETSTATE_RUNNING;
            else if (slot != 255u) st = GW_NETSTATE_RUNNING;
            else                   st = GW_NETSTATE_WAIT;

            d = gw_find_dev(uid);
            if (d && d->net_state != st) {
                char sout[32];
                int sp = 0;
                d->net_state = st;
                sout[sp++]='+'; sout[sp++]='N'; sout[sp++]='E'; sout[sp++]='T';
                sout[sp++]='S'; sout[sp++]='T'; sout[sp++]='A'; sout[sp++]='T';
                sout[sp++]='E'; sout[sp++]=',';
                sp += fmt_str(&sout[sp], uid);
                sout[sp++]=',';
                sout[sp++] = (char)('0' + st);
                sout[sp]='\0';
                test_run_info((unsigned char *)sout);
            }
        }

        /* P1-1: the TWTT edge this anchor measured last.
         *
         * The anchor publishes the edge it measured most recently in the
         * bytes [19-26] of its beacon, and it ROTATES through the
         * neighbours (one ping per TDMA round).  A line per beacon would
         * be 20 per anchor per second, so the gateway reports one line per
         * anchor per second and the HOST assembles the per-edge table.
         *
         * The line is
         *   +TWTT,<uid>,<peer>,<offset_dtu>,<delay_dtu>[,<n_rsp>,<n_req>,<ref>[,<stat>,<age_ms>]]:
         *   offset = the peer's clock − this anchor's clock (DTU)
         *   delay = the measured one-way propagation delay (DTU)
         *   n_rsp / n_req = the answer and request counters of that edge
         *     (R2-2) — the evidence that the link is really two-way
         *   ref = 0 not judged yet, 1 the clock model on that edge agrees
         *     with the measurement, 2 the model has DRIFTED (R2-1)
         *   stat = the status byte (R4-8): bit 0 the delay is out of range
         *     (or was never measured), bit 1 the edge is still in its cold
         *     start
         *   age_ms = how long ago the measurement was TAKEN (R4-2)
         * The extra fields are optional: an older anchor does not publish
         * them, and the host reads them only when they are there. */
        if (len >= (uint16_t)(DL_TS_TWTT_DELAY_IDX + 2)
            && len >= (uint16_t)(DL_TS_FLAGS_IDX + 1)
            && (frame[DL_TS_FLAGS_IDX] & DL_TS_FLAG_TWTT_VALID)) {
            gw_dev_t *d = gw_find_dev(uid);
            uint16_t peer = (uint16_t)frame[DL_TS_TWTT_PEER_IDX]
                          | (uint16_t)((uint16_t)frame[DL_TS_TWTT_PEER_IDX + 1] << 8);
            int32_t  off  = (int32_t)((uint32_t)frame[DL_TS_TWTT_OFFSET_IDX]
                          | ((uint32_t)frame[DL_TS_TWTT_OFFSET_IDX + 1] << 8)
                          | ((uint32_t)frame[DL_TS_TWTT_OFFSET_IDX + 2] << 16)
                          | ((uint32_t)frame[DL_TS_TWTT_OFFSET_IDX + 3] << 24));
            uint16_t dly  = (uint16_t)frame[DL_TS_TWTT_DELAY_IDX]
                          | (uint16_t)((uint16_t)frame[DL_TS_TWTT_DELAY_IDX + 1] << 8);
            /* R2: the counters and the model verdict of that edge. */
            uint16_t n_rsp = (len >= (uint16_t)(DL_TS_TWTT_NRSP_IDX + 1))
                           ? (uint16_t)frame[DL_TS_TWTT_NRSP_IDX] : 0u;
            uint16_t n_req = (len >= (uint16_t)(DL_TS_TWTT_NREQ_IDX + 1))
                           ? (uint16_t)frame[DL_TS_TWTT_NREQ_IDX] : 0u;
            uint8_t  ref  = (frame[DL_TS_FLAGS_IDX] & DL_TS_FLAG_TWTT_REF_BAD)
                           ? 2u : ((n_rsp >= 3u) ? 1u : 0u);
            /* R4-2: the status byte and the age of the measurement.
             *
             * The status says whether the delay in the frame is USABLE (the
             * last exchange measured a delay outside the publishable range,
             * or no delay has been measured at all) and whether the edge is
             * still in its cold start (fewer than three good measurements,
             * so the model on that edge has not been judged yet).
             *
             * The age says how long ago the measurement was TAKEN.  Without
             * it the host cannot tell a fresh measurement from one that is
             * ten seconds old and still being published — the anchor rotates
             * through its neighbours, so the published edge is not
             * necessarily the fresh one. */
            uint8_t  stat = (len >= (uint16_t)(DL_TS_TWTT_STAT_IDX + 1))
                           ? frame[DL_TS_TWTT_STAT_IDX] : 0u;
            uint16_t age_ms = (len >= (uint16_t)(DL_TS_TWTT_AGE_IDX + 2))
                           ? (uint16_t)(frame[DL_TS_TWTT_AGE_IDX]
                             | (uint16_t)((uint16_t)frame[DL_TS_TWTT_AGE_IDX + 1] << 8))
                           : 0u;
            /* R4-2: the report rate goes from 1 s to 200 ms.
             *
             * The anchor publishes ONE edge per beacon and rotates through
             * its neighbours, one ping per round — so at 1 Hz the host saw a
             * given edge only every few seconds, and the age of the
             * measurement was therefore usually large by the time it
             * arrived.  200 ms is five times more often; the cost is about
             * 2.4 kB/s on a 921600-baud link (2.6%), which is affordable. */
            if (d && (HAL_GetTick() - d->twtt_ms) >= 200u) {
                char sout[96]; int sp = 0;
                d->twtt_ms    = HAL_GetTick();
                d->twtt_peer  = peer;
                d->twtt_off   = off;
                d->twtt_delay = dly;
                d->twtt_stat  = stat;
                d->twtt_age_ms = age_ms;
                sout[sp++]='+'; sout[sp++]='T'; sout[sp++]='W';
                sout[sp++]='T'; sout[sp++]=',';
                sp += fmt_str(&sout[sp], uid);
                sout[sp++]=',';
                sp += fmt_dec(&sout[sp], (int)peer);
                sout[sp++]=',';
                sp += fmt_dec(&sout[sp], (int)off);
                sout[sp++]=',';
                sp += fmt_dec(&sout[sp], (int)dly);
                sout[sp++]=',';
                sp += fmt_dec(&sout[sp], (int)n_rsp);
                sout[sp++]=',';
                sp += fmt_dec(&sout[sp], (int)n_req);
                sout[sp++]=',';
                sp += fmt_dec(&sout[sp], (int)ref);
                /* R4-2: the status and the age (optional on the wire). */
                sout[sp++]=',';
                sp += fmt_dec(&sout[sp], (int)stat);
                sout[sp++]=',';
                sp += fmt_dec(&sout[sp], (int)age_ms);
                sout[sp]='\0';
                test_run_info((unsigned char *)sout);
            }
        }

        /* The roster members that are really ON THE GRID.
         *
         * The gateway hears every beacon of the grid, so it knows this
         * without any extra uplink.  The criterion is the anchor's own
         * beacon: it has a slot (slot != 255) or it IS the zone's
         * reference (DL_ZONE_ROLE_REF).
         *
         * The slot in the NETWORK_ACK would NOT do: the anchor computes a
         * BOOTSTRAP slot from the rank distance and reports it before the
         * Root has confirmed it, so an ACK count says "this anchor heard
         * the broadcast" and nothing more.  Claiming the network is formed
         * on that basis is exactly the bug this count exists to prevent.
         *
         * The line is +NETGRID,<on_grid>,<total>[,<rank>...] and is sent
         * only when the count changes. */
        if (gw_net_roster_n > 0 && len >= (uint16_t)(DL_TS_SLOT_IDX + 1)) {
            int idx = gw_net_roster_index(src_addr);
            if (idx >= 0) {
                /* M7/P0-1: the role byte's encoding depends on the sender
                 * (ROLE_V2 -> DL_ZONE_ROLE_*, otherwise the old polarity).
                 * The gateway reads both. */
                uint8_t bflags = (len >= (uint16_t)(DL_TS_FLAGS_IDX + 1))
                               ? frame[DL_TS_FLAGS_IDX] : 0;
                uint8_t rv = frame[DL_TS_ROLE_IDX];
                uint8_t is_ref = (bflags & DL_TS_FLAG_ROLE_V2)
                               ? (uint8_t)(rv == DL_ZONE_ROLE_REF)
                               : (uint8_t)(rv == 0u);
                uint8_t sl = frame[DL_TS_SLOT_IDX];
                int on  = (is_ref || sl != 255u);
                uint16_t bit = (uint16_t)(1u << idx);
                int was = (gw_net_on_grid & bit) ? 1 : 0;
                if (was != on) {
                    char gout[80];
                    int gp = 0, k, up = 0;
                    if (on) gw_net_on_grid |= bit;
                    else    gw_net_on_grid &= (uint16_t)(~bit);
                    for (k = 0; k < gw_net_roster_n; k++)
                        if (gw_net_on_grid & (uint16_t)(1u << k)) up++;
                    gout[gp++]='+'; gout[gp++]='N'; gout[gp++]='E'; gout[gp++]='T';
                    gout[gp++]='G'; gout[gp++]='R'; gout[gp++]='I'; gout[gp++]='D';
                    gout[gp++]=',';
                    gp += fmt_dec(&gout[gp], up);
                    gout[gp++]=',';
                    gp += fmt_dec(&gout[gp], gw_net_roster_n);
                    for (k = 0; k < gw_net_roster_n; k++) {
                        if (gw_net_on_grid & (uint16_t)(1u << k)) {
                            gout[gp++]=',';
                            gp += fmt_dec(&gout[gp], (int)gw_net_roster[k]);
                        }
                    }
                    gout[gp++]='\r'; gout[gp++]='\n'; gout[gp]='\0';
                    test_run_info((unsigned char *)gout);
                }
            }
        }

        /* P1-1 / P0-1: the presence bitmap over the roster.  EVERY member
         * publishes it now (not only the axis anchor), and the gateway
         * takes the UNION over the reporters that are still fresh.
         *
         * The union is what the host gets as +NETMISS: "these roster
         * members are missing" = nobody in the zone can hear them.
         *
         * The axis anchor's OWN view is reported separately as +NETAXIS:
         * "the axis anchor cannot hear R5" is a different fact from "R5 is
         * gone" — the first is a link problem around the axis, the second
         * is a real absence.  The host needs both to tell a degraded zone
         * from a broken one. */
        if (gw_net_roster_n > 0 && len >= (uint16_t)(DL_TS_PRESENT_IDX + 2))
        {
            uint16_t mask = (uint16_t)(frame[DL_TS_PRESENT_IDX] |
                        ((uint16_t)frame[DL_TS_PRESENT_IDX + 1] << 8));
            uint16_t uni;

            gw_presence_record(src_addr, mask);
            /* P0-2: the same bitmap is the reception side of the link
             * matrix — the gateway already hears it, so the matrix costs
             * no extra uplink. */
            gw_link_record(gw_net_roster_index(src_addr), mask);
            uni = gw_presence_union();

            /* R1-1: the union goes out from one place only — the periodic
             * task (gw_presence_tick) recomputes it every 200 ms, so a
             * member that leaves while the zone is otherwise silent is
             * still reported.  The line itself is emitted only when the
             * union changes. */
            gw_emit_netmiss(uni);

            /* The axis anchor's own view (P0-1). */
            if (src_addr == gw_net_root) {
                /* R1-3: the view ages — remember when the axis anchor was
                 * last heard, and let it come back to life if it returns. */
                gw_net_axis_last_ms = HAL_GetTick();
                gw_net_root_last_ms = gw_net_axis_last_ms;
                if (gw_net_root_lost) {
                    /* The reference anchor is back — the zone heals itself. */
                    gw_net_root_lost = 0;
                }
                if (gw_net_axis_lost_reported) {
                    /* The axis is back: the "LOST" line is stale, and the
                     * view has to be sent again even if it did not change
                     * (force the next frame to re-emit it). */
                    gw_net_axis_lost_reported = 0;
                    gw_net_axis_present_valid = 0;
                }
                if (!gw_net_axis_present_valid || mask != gw_net_axis_present) {
                    gw_net_axis_present = mask;
                    gw_net_axis_present_valid = 1;
                    gw_emit_netaxis(mask, 0);
                }
            }
        }

        /* R4-4: the reception counters of this beacon.
         *
         * The bitmap above is a BIT — "I have heard this member within the
         * last 500 ms" — and a rate cannot be computed from a bit.  The
         * counters that follow it are the same fact in COUNT form, and they
         * are what the link matrix is built from now. */
        gw_link_counters(gw_net_roster_index(src_addr), frame, len);
    }
}

/*============================================================================
 * AT command handlers
 *============================================================================*/

static uint16_t parse_uid(const char *s)
{
    uint16_t val = 0;
    while (*s)
    {
        char c = *s++;
        val <<= 4;
        if      (c >= '0' && c <= '9') val |= (uint16_t)(c - '0');
        else if (c >= 'a' && c <= 'f') val |= (uint16_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') val |= (uint16_t)(c - 'A' + 10);
    }
    return val;
}

/* Strict uid parser (D5, stability plan).
 *
 * parse_uid() above accepts ANY junk and returns 0 for it — a broken uid
 * in an AT command therefore produced an error report about device 0000,
 * which does not exist.  This one tells the caller whether the field was
 * a valid uid at all: 1..4 hex digits and nothing else. */
static int parse_uid_checked(const char *s, uint16_t *out)
{
    uint16_t val = 0;
    int n = 0;
    while (*s && *s != ',' && *s != ' ' && *s != '\r' && *s != '\n') {
        char c = *s++;
        uint16_t d;
        if      (c >= '0' && c <= '9') d = (uint16_t)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (uint16_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (uint16_t)(c - 'A' + 10);
        else return 0;                       /* not a hex digit at all */
        val = (uint16_t)((val << 4) | d);
        n++;
        if (n > 4) return 0;                 /* too long for a uid       */
    }
    if (n == 0) return 0;
    if (out) *out = val;
    return 1;
}

static int parse_int(const char *s)
{
    int val = 0, neg = 0;
    if (*s == '-') { neg = 1; s++; }
    while (*s >= '0' && *s <= '9') { val = val * 10 + (*s - '0'); s++; }
    return neg ? -val : val;
}

/* Coordinate limits.  The coordinate is shipped to the anchor as a signed
 * 16-bit value in centimetres, so anything beyond +-32767 cm would wrap
 * around (e.g. 40000 cm → -25536 cm) and silently move the anchor to the
 * wrong side of the site — poisoning the whole zone's TDOA solution.
 *
 * D3 (stability plan): the anchor now refuses an out-of-range coordinate
 * itself, and a wrapped payload cannot be told apart from a legitimate
 * negative one — so all three layers (host, gateway, anchor) use the SAME
 * deployment envelope: +-300 m.  It is far below the int16 range (so a
 * wrapped value is always caught) and far above any real site. */
#define GW_COORD_ABS_MAX_CM 30000

/* Parse coordinate — returns cm units.
 * Accepts optional decimal point with up to 2 fractional digits.
 *    "2.50" → 250    "1.0" → 100    "-3.5" → -350    "0" → 0
 * *ok is cleared when the field has no digits or the number is absurd —
 * the caller must then refuse the command instead of writing a wrapped
 * value into the anchor. */
static int parse_coord(const char *s, int *ok)
{
    long val = 0, frac = 0;
    int neg = 0, frac_digits = 0, digits = 0;

    if (ok) *ok = 1;
    if (*s == '-') { neg = 1; s++; }
    while (*s >= '0' && *s <= '9') {
        val = val * 10 + (*s - '0');
        s++;
        digits++;
        if (val > 100000L) { if (ok) *ok = 0; return 0; }
    }
    if (digits == 0) { if (ok) *ok = 0; return 0; }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9' && frac_digits < 2) {
            frac = frac * 10 + (*s - '0');
            frac_digits++;
            s++;
        }
        /* D4 (stability plan): more than two fractional digits is an
         * ERROR, not something to swallow.  "2.345" used to become 2.34
         * silently — the user believes the anchor was placed at 2.345 m
         * while it sits 5 mm away, and a coordinate frame that is off by
         * "a little" is exactly the fault this plan is about.  The
         * caller turns this into COORD_ERR,FORMAT. */
        if (*s >= '0' && *s <= '9') { if (ok) *ok = 0; return 0; }
    }
    /* Normalize: if only 1 fractional digit, scale to 2 digits */
    if (frac_digits == 1) frac *= 10;
    val = val * 100 + frac;
    return (int)(neg ? -val : val);
}

/* Report a coordinate-write rejection to the host.
 * Format: "+COORD_ERR,<uid>,<RANGE|FORMAT>" — the uid stays in field 1
 * so the existing host dispatcher keeps working.
 *
 * D5: when the uid of the command itself is broken there is no device to
 * point at, so the uid field carries a "-" placeholder and the host treats
 * the WHOLE command as invalid. */
static void coord_err_report_txt(const char *uid_txt, const char *why)
{
    char err[40];
    int pos = 0, i;
    err[pos++]='+'; err[pos++]='C'; err[pos++]='O'; err[pos++]='O'; err[pos++]='R'; err[pos++]='D';
    err[pos++]='_'; err[pos++]='E'; err[pos++]='R'; err[pos++]='R'; err[pos++]=',';
    for (i = 0; uid_txt[i] && i < 6; i++) err[pos++] = uid_txt[i];
    err[pos++]=',';
    for (i = 0; why[i] && i < 8; i++) err[pos++] = why[i];
    err[pos++]='\r'; err[pos++]='\n'; err[pos]='\0';
    test_run_info((unsigned char *)err);
}

static void coord_err_report(uint16_t uid, const char *why)
{
    char hex[6];
    fmt_hex4(hex, uid);
    hex[4] = '\0';
    coord_err_report_txt(hex, why);
}

/* P5-1: two anchors must not stand on the same spot.
 *
 * Two anchors with (nearly) the same coordinate are a DEGENERATE TDOA
 * pair: their distance difference is always zero, they sit in each
 * other's near field, and the tag hears one of them much louder than the
 * other.  Nothing in the system reports this — the network forms, the
 * beacons flow, the tag solves, and the answer is quietly wrong.
 *
 * The gateway knows the coordinate of every anchor of the zone (it is in
 * the anchor's own beacon), so the gateway is the last place where the
 * mistake can still be caught before it reaches the anchor.
 *
 * The limit is 0.5 m: at that distance the two antennas are in each
 * other's near field and the TDOA between them says nothing. */
#define GW_COORD_MIN_SEP_CM 50

/* The vertical window that defines "the same floor".
 *
 * Two anchors whose heights differ by more than this are on different
 * levels of the site and may legitimately stand at the same (x, y) --
 * a warehouse with a mezzanine, a silo with a gallery.  Inside the
 * window they are treated as being on one floor, and the HORIZONTAL
 * distance then decides whether they stand in the same spot. */
#define GW_COORD_SAME_FLOOR_CM 50

/* Find a device by its rank (the 16-bit short address). */
static gw_dev_t *gw_find_dev_by_rank(uint16_t rank)
{
    char uid[8];
    uid[0] = gw_hex[(rank >> 12) & 0xF];
    uid[1] = gw_hex[(rank >>  8) & 0xF];
    uid[2] = gw_hex[(rank >>  4) & 0xF];
    uid[3] = gw_hex[ rank        & 0xF];
    uid[4] = '\0';
    return gw_find_dev(uid);
}

/* Is the coordinate (x, y, z) [cm] too close to another anchor's?
 *
 * The rule is:  the two anchors must be on the SAME FLOOR (their
 * heights differ by less than GW_COORD_SAME_FLOOR_CM) AND their
 * horizontal distance must be at least GW_COORD_MIN_SEP_CM.
 *
 * Why two conditions and not a plain 3-D distance:  a plain distance
 * refuses two anchors on different floors that happen to share an
 * (x, y), and the operator has no way to get past the refusal.
 *
 * Why the zone is NOT what decides:  a coordinate is written BEFORE
 * the network is formed, so at that moment every anchor still has an
 * unknown zone.  A known-and-different zone is proof that the two are
 * in different parts of the site, so that case is skipped; an unknown
 * zone is no proof at all, and the floor test above is what keeps the
 * operator from being blocked. */
static int gw_coord_too_close(uint16_t dst_rank, int x, int y, int z)
{
    gw_dev_t *me = gw_find_dev_by_rank(dst_rank);
    int i;

    for (i = 0; i < gw_dev_count; i++) {
        gw_dev_t *o = &gw_devs[i];
        int dx, dy, dz;

        if (o->type != 'A' || !o->coord_xyz_valid) continue;
        if (o->rank == dst_rank) continue;

        /* Different levels -- they may share the same (x, y). */
        dz = z - (int)o->cz; if (dz < 0) dz = -dz;
        if (dz >= GW_COORD_SAME_FLOOR_CM) continue;

        /* Two different KNOWN zones are different parts of the site and
         * are allowed to overlap in space. */
        if (me && me->zone_id != DL_ZONE_ID_NONE &&
            o->zone_id != DL_ZONE_ID_NONE &&
            o->zone_id != me->zone_id) continue;

        dx = x - (int)o->cx; if (dx < 0) dx = -dx;
        dy = y - (int)o->cy; if (dy < 0) dy = -dy;

        /* One component already at the limit means the horizontal
         * distance is at the limit -- skip it, and keep the squared sum
         * inside 32 bits. */
        if (dx >= GW_COORD_MIN_SEP_CM ||
            dy >= GW_COORD_MIN_SEP_CM) continue;

        if (dx*dx + dy*dy < GW_COORD_MIN_SEP_CM * GW_COORD_MIN_SEP_CM)
            return 1;
    }
    return 0;
}

/* Remember the coordinate of an anchor (P5-1) so that the NEXT write can
 * be compared against it. */
static void gw_store_coord(uint16_t rank, int x, int y, int z)
{
    gw_dev_t *d = gw_find_dev_by_rank(rank);
    if (!d) {
        /* The write to the anchor SUCCEEDED, but the gateway could not
         * find the device record to remember it -- so the NEXT write of
         * a neighbouring anchor is compared against a table that is
         * missing this one, and the TOOCLOSE check silently loses its
         * reference.  Say so.
         *
         * G3: the prefix is deliberately NOT "+COORDERR" -- the host
         * reads that one as "the anchor did not answer a coordinate
         * query", which is a different thing and would mislead. */
        char e[32]; int p = 0;
        e[p++]='+'; e[p++]='C'; e[p++]='O'; e[p++]='O'; e[p++]='R';
        e[p++]='D'; e[p++]='_'; e[p++]='W'; e[p++]='R'; e[p++]='N';
        e[p++]=',';
        p += fmt_hex4(&e[p], rank);
        e[p++]='\r'; e[p++]='\n'; e[p]='\0';
        test_run_info((unsigned char *)e);
        return;
    }
    d->cx = (int16_t)x;
    d->cy = (int16_t)y;
    d->cz = (int16_t)z;
    d->coord_xyz_valid = 1;
    /* R7-B: a CONFIRMED value is the anchor's own value (either the
     * anchor acknowledged the write, or it answered a read-back), so the
     * beacon side is set to the same number.  Without this the beacon
     * that is still in flight with the PREVIOUS value would look like a
     * conflict right after a perfectly good write. */
    d->bcx = (int16_t)x;
    d->bcy = (int16_t)y;
    d->bcz = (int16_t)z;
    d->bcoord_valid = 1;
    d->coord_conflict = 0;
    d->coord_conflict_cnt = 0;
    /* R7-C: this is a CONFIRMED coordinate — the anchor acknowledged the
     * write or answered the read-back.  It is the gateway's belief from
     * now on, and it goes into the flash straight away: after a power
     * cycle the gateway must still know what it believes, otherwise the
     * conflict check (R7-B) has nothing to compare the beacon against. */
    gw_cfg_set(d->uid, (int16_t)x, (int16_t)y, (int16_t)z);
    gw_cfg_flush();
}

/* Format coordinate (cm) as meters string with 2 fractional digits.
 *   250 → "2.50"    100 → "1.00"    -350 → "-3.50"    0 → "0.00"   */
static int fmt_coord(char *buf, int val_cm)
{
    int pos = 0;
    unsigned u, int_part, frac_part;
    char tmp[12];
    int i;

    if (val_cm < 0) { buf[pos++] = '-'; u = (unsigned)(-val_cm); }
    else             { u = (unsigned)val_cm; }

    int_part = u / 100u;
    frac_part = u % 100u;

    /* integer part */
    if (int_part == 0) { buf[pos++] = '0'; }
    else {
        i = 0;
        while (int_part > 0) { tmp[i++] = '0' + (int_part % 10); int_part /= 10; }
        while (i > 0) { buf[pos++] = tmp[--i]; }
    }

    /* decimal point + 2 fractional digits */
    buf[pos++] = '.';
    buf[pos++] = '0' + (char)(frac_part / 10u);
    buf[pos++] = '0' + (char)(frac_part % 10u);

    return pos;
}

/* Report a coordinate the gateway LEARNED from a beacon to the host.
 *
 * Format: "+COORDLEARN,<uid>,<X.XX>,<Y.YY>,<Z.ZZ>"  (metres)
 *
 * This is the coordinate the anchor itself uses -- the very bytes the
 * tag solves with -- so it is the strongest evidence available, and it
 * reaches the host without the host having talked to the anchor at
 * all.  The host needs it because the "parameters synchronised"
 * indicator must not claim that the host knows the layout when in
 * fact only the gateway does. */
static void gw_report_coord_learned(const gw_dev_t *d)
{
    char out[48];
    int pos = 0, i;
    out[pos++]='+'; out[pos++]='C'; out[pos++]='O'; out[pos++]='O';
    out[pos++]='R'; out[pos++]='D'; out[pos++]='L'; out[pos++]='E';
    out[pos++]='A'; out[pos++]='R'; out[pos++]='N'; out[pos++]=',';
    for (i = 0; d->uid[i] && i < 6; i++) out[pos++] = d->uid[i];
    out[pos++]=',';
    pos += fmt_coord(&out[pos], d->cx);
    out[pos++]=',';
    pos += fmt_coord(&out[pos], d->cy);
    out[pos++]=',';
    pos += fmt_coord(&out[pos], d->cz);
    out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
    test_run_info((unsigned char *)out);
}

/* Report the pair "what the gateway believes" / "what the anchor says"
 * to the host (R7-B).
 *
 * Format: "+COORDCONFLICT,<uid>,<X.XX>,<Y.XX>,<Z.XX>,<X.XX>,<Y.XX>,<Z.XX>"
 *          (metres; the first triple is the gateway's belief, the second
 *           the anchor's own)
 *
 * The line is sent whenever the PAIR changes -- when the conflict
 * appears and when it goes away.  The host derives the state from the
 * two triples: equal means "in agreement", different means "conflict".
 * (Sending the same line for both states keeps the host's parser
 * trivial and keeps the "cleared" message from being lost.) */
static void gw_report_coord_pair(const gw_dev_t *d)
{
    char out[96];
    int pos = 0, i;
    out[pos++]='+'; out[pos++]='C'; out[pos++]='O'; out[pos++]='O';
    out[pos++]='R'; out[pos++]='D'; out[pos++]='C'; out[pos++]='O';
    out[pos++]='N'; out[pos++]='F'; out[pos++]='L'; out[pos++]='I';
    out[pos++]='C'; out[pos++]='T'; out[pos++]=',';
    for (i = 0; d->uid[i] && i < 6; i++) out[pos++] = d->uid[i];
    out[pos++]=',';
    pos += fmt_coord(&out[pos], d->cx);
    out[pos++]=',';
    pos += fmt_coord(&out[pos], d->cy);
    out[pos++]=',';
    pos += fmt_coord(&out[pos], d->cz);
    out[pos++]=',';
    pos += fmt_coord(&out[pos], d->bcx);
    out[pos++]=',';
    pos += fmt_coord(&out[pos], d->bcy);
    out[pos++]=',';
    pos += fmt_coord(&out[pos], d->bcz);
    out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
    test_run_info((unsigned char *)out);
}

/* Build "+FIND,<UID4>,<0/1>" and send on UART */
static void send_find_ack(uint16_t uid, int on_off)
{
    char ack[20];
    int pos;
    ack[0] = '+'; ack[1] = 'F'; ack[2] = 'I'; ack[3] = 'N'; ack[4] = 'D'; ack[5] = ',';
    pos = 6;
    pos += fmt_hex4(&ack[pos], uid);
    ack[pos++] = ',';
    ack[pos++] = on_off ? '1' : '0';
    ack[pos] = '\0';
    test_run_info((unsigned char *)ack);
}

extern uint32_t g_find_blink_until;  /* fusion_anchor.c */

/* AT+FIND=<UID>,<0/1> */
static void gateway_find(const char *cmd)
{
    const char *p = cmd;
    char uid_str[8];
    int on_off, i;

    if (*p != '=') return;
    p++;

    i = 0;
    while (*p && *p != ',' && i < (int)sizeof(uid_str) - 1)
        uid_str[i++] = *p++;
    uid_str[i] = '\0';

    if (*p != ',') return;
    p++;
    on_off = (*p == '1') ? 1 : 0;

    {
        uint16_t dst = parse_uid(uid_str);

        /* Forward FIND to anchor via UWB, wait for FIND_ACK (0xF3).
         * FIND_REQ is only 11B — the last two bytes of a frame are the
         * FCS slot (the DW3210's IEEE 802.15.4 CRC-16 lands there).
         * Pad 2 extra bytes (13B total) to move func+payload out of the
         * FCS slot. */
        {
            int _r, ack_ok = 0;
            uint8_t payload[3];
            payload[0] = (uint8_t)on_off;
            payload[1] = 0xCC;  /* padding — keeps the payload out of the FCS slot */
            payload[2] = 0xDD;  /* padding */
            for (_r = 0; _r < 3 && !ack_ok; _r++) {
                gateway_send_uwb_ack(dst, FUNC_FIND_REQ, payload, 3);
                { uint32_t dl = HAL_GetTick() + (_r < 2 ? 30u : 100u);
                  port_DisableEXT_IRQ();
                  while (HAL_GetTick() < dl) {
                    uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
                    if (st & SYS_STATUS_ALL_RX_ERR) {
                        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                        dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        Sleep(1); continue; }
                    if (st & SYS_STATUS_RXFCG_BIT_MASK) {
                        uint32_t fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
                        if (fl >= GW_HDR_LEN && fl <= GW_RX_MAX_FRAME_LEN) {
                            uint8_t rb[GW_RX_MAX_FRAME_LEN]; dwt_readrxdata(rb, fl, 0);
                            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                            if (rb[9] == FUNC_FIND_ACK) { ack_ok = 1; break; }
                        } else { dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK); }
                        /* IRQ handler calls dwt_forcetrxoff() → must re-enter RX */
                        dwt_rxenable(DWT_START_RX_IMMEDIATE);
                    }
                    Sleep(1);
                  }
                  EXTI->PR1 = (1u << 12);
                  port_EnableEXT_IRQ();
                }
            }
            if (ack_ok) send_find_ack(dst, on_off);
            else { char _e[24]; int _p=0; _e[_p++]='+'; _e[_p++]='F'; _e[_p++]='I'; _e[_p++]='N'; _e[_p++]='D';
                   _e[_p++]='_'; _e[_p++]='E'; _e[_p++]='R'; _e[_p++]='R'; _e[_p++]=',';
                   _p += fmt_hex4(&_e[_p], dst); _e[_p++]='\r'; _e[_p++]='\n'; _e[_p]='\0';
                   test_run_info((unsigned char *)_e); }
            gateway_rx_flush();  /* clean RX state after TX+ACK polling */
        }
    }
}

/* Build "+COORDAck,<UID4>,<X.XX>,<Y.YY>,<Z.ZZ>" and send on UART.
 * x/y/z are in cm. */
static void send_coord_ack(uint16_t uid, int x, int y, int z)
{
    char ack[48];
    int pos;
    ack[0] = '+'; ack[1] = 'C'; ack[2] = 'O'; ack[3] = 'O'; ack[4] = 'R'; ack[5] = 'D'; ack[6] = 'A';
    ack[7] = 'c'; ack[8] = 'k'; ack[9] = ',';
    pos = 10;
    pos += fmt_hex4(&ack[pos], uid);
    ack[pos++] = ',';
    pos += fmt_coord(&ack[pos], x);
    ack[pos++] = ',';
    pos += fmt_coord(&ack[pos], y);
    ack[pos++] = ',';
    pos += fmt_coord(&ack[pos], z);
    /* P0-2: the write ACK is only sent after the anchor confirmed the
     * write, so from here on the anchor HAS a coordinate.  The flag is
     * appended so that the host sees the same shape as in the read
     * response. */
    ack[pos++] = ',';
    ack[pos++] = '1';
    ack[pos] = '\0';
    gw_set_coord_state(uid, 1);
    test_run_info((unsigned char *)ack);
}

/* AT+COORD=<UID>,<X>,<Y>,<Z> — retry up to 3 times, wait for anchor ACK */
static void gateway_coord_write(const char *cmd)
{
    const char *p = cmd;
    char uid_str[8];
    int x, y, z, i;
    int okx, oky, okz;
    uint16_t dst;

    if (*p != '=') return;
    p++;

    i = 0;
    while (*p && *p != ',' && i < (int)sizeof(uid_str) - 1)
        uid_str[i++] = *p++;
    uid_str[i] = '\0';

    if (*p != ',') return; p++;
    x = parse_coord(p, &okx);
    while (*p && *p != ',') p++;
    if (*p != ',') return; p++;
    y = parse_coord(p, &oky);
    while (*p && *p != ',') p++;
    if (*p != ',') return; p++;
    z = parse_coord(p, &okz);

    /* D5 (stability plan): a broken uid must not be reported as device
     * 0000 — there is no such device and the host cannot tell which base
     * station the complaint is about.  The whole command is invalid, so
     * the uid field carries a "-" placeholder. */
    if (!parse_uid_checked(uid_str, &dst)) {
        coord_err_report_txt("-", "FORMAT");
        return;
    }

    /* Malformed field — refuse the write instead of pushing a garbage
     * coordinate into the anchor. */
    if (!okx || !oky || !okz) {
        coord_err_report(dst, "FORMAT");
        return;
    }
    /* Out of the int16 range the anchor understands — a wrapped value
     * would place the anchor at a mirrored position and destroy the
     * TDOA solution for the whole zone. */
    if (x > GW_COORD_ABS_MAX_CM || x < -GW_COORD_ABS_MAX_CM ||
        y > GW_COORD_ABS_MAX_CM || y < -GW_COORD_ABS_MAX_CM ||
        z > GW_COORD_ABS_MAX_CM || z < -GW_COORD_ABS_MAX_CM) {
        coord_err_report(dst, "RANGE");
        return;
    }

    /* P5-1: refuse a coordinate that lands on top of another anchor.
     * This is the one mistake that is never visible afterwards — the
     * network forms, the beacons flow, the tag solves, and the answer is
     * quietly wrong.  The gateway knows the coordinates of the other
     * anchors (from their beacons and from the coordinate read-back), so
     * this is the last place where it can be caught. */
    if (gw_coord_too_close(dst, x, y, z)) {
        coord_err_report(dst, "TOOCLOSE");
        return;
    }

    {
        uint8_t payload[8];
        uint8_t rbuf[32];
        int ack_ok = 0;
        int refused = 0;
        payload[0] = x & 0xFF;  payload[1] = (x >> 8) & 0xFF;
        payload[2] = y & 0xFF;  payload[3] = (y >> 8) & 0xFF;
        payload[4] = z & 0xFF;  payload[5] = (z >> 8) & 0xFF;
        payload[6] = 0xCC;       /* pad — keeps the payload out of the FCS slot */
        payload[7] = 0xDD;       /* pad */

        /* Write coordinate directly — do NOT send PREP_CMD first.
         * PREP_CMD put the Master into config mode (pausing TDMA) and was
         * never resumed, so after a coordinate write during TDOA every
         * slave dropped off the air.
         *
         * P1-1: the comment that used to sit here described a "RX phase of
         * ~470 ms of each 500 ms cycle".  That was the pre-TDMA timing and
         * it is long gone — and the truth is the opposite of what the
         * comment implied.  The anchor listens for the WHOLE round; it only
         * stops receiving while its OWN beacon is in the air.  So the
         * request is heard within a couple of milliseconds.
         *
         * What actually decides the outcome is whether the REQUEST
         * collides with a beacon of the grid — and that is what the
         * retries are for.  They are spaced by one slot now, so every
         * attempt lands in a different slot and cannot hit the same
         * collision twice (GW_SLOT_PERIOD_MS).
         *
         * The RX window is short on purpose: while the gateway waits, it
         * is deaf to the rest of the grid, and the tag's position reports
         * arrive 20 times a second.
         *
         * The host refuses to write a coordinate while the network is
         * running (P1-1, host side), so this path is used while the grid
         * is idle. */
        ack_ok = gateway_cmd_tx_wait(dst, FUNC_COORD_WRITE,
                                     payload, 8,
                                     FUNC_COORD_ACK,
                                     GW_COORD_ACK_WINDOW_MS,
                                     GW_COORD_ACK_RETRIES,
                                     GW_SLOT_PERIOD_MS,
                                     rbuf, (int)sizeof(rbuf));

        /* D3: the anchor may refuse the coordinate itself (its own range
         * check).  Report the refusal to the host instead of pretending
         * the write timed out. */
        if (ack_ok && rbuf[9] == FUNC_COORD_ERR) {
            refused = 1;
            coord_err_report(dst, (rbuf[GW_HDR_LEN] == GW_COORD_ERR_REASON_FORMAT)
                                   ? "FORMAT" : "RANGE");
        }
        else if (ack_ok) {
            send_coord_ack(dst, x, y, z);
            /* G2: the rank is a 16-bit short address — the cast to
             * uint8_t that used to sit here truncated every rank above
             * 255 to the wrong slot, silently.  The store also happens
             * AFTER the ACK: the gateway's own table must only learn a
             * coordinate the anchor has confirmed.
             *
             * R7 / F: this used to be a second call into
             * dl_set_anchor_coord() — the anchor-side coordinate TABLE.
             * That table is gone (R7 / G): it was write-only, every
             * reader had been deleted, and the gateway's own belief
             * table is gw_store_coord() (plus the flash copy, R7 / C).
             * Two tables of the same thing was one too many. */
            gw_store_coord(dst, x, y, z);
        }
        else { char err[24]; int pos = 0;
            err[pos++]='+'; err[pos++]='C'; err[pos++]='O'; err[pos++]='O'; err[pos++]='R'; err[pos++]='D';
            err[pos++]='_'; err[pos++]='E'; err[pos++]='R'; err[pos++]='R'; err[pos++]=',';
            pos += fmt_hex4(&err[pos], dst);
            err[pos++]='\r'; err[pos++]='\n'; err[pos]='\0';
            test_run_info((unsigned char *)err); }
        /* Diagnostic */
        {
            char _dx[80]; int _dxp = 0;
            _dxp += fmt_str(&_dx[_dxp], "TX,C=");
            _dxp += fmt_hex4(&_dx[_dxp], dst);
            _dxp += fmt_str(&_dx[_dxp], ",(");
            _dxp += fmt_coord(&_dx[_dxp], x);
            _dxp += fmt_str(&_dx[_dxp], ",");
            _dxp += fmt_coord(&_dx[_dxp], y);
            _dxp += fmt_str(&_dx[_dxp], ",");
            _dxp += fmt_coord(&_dx[_dxp], z);
            _dxp += fmt_str(&_dx[_dxp], "),");
            _dx[_dxp++] = (ack_ok && !refused) ? 'O' : 'F';
            _dx[_dxp++] = '\r'; _dx[_dxp++] = '\n'; _dx[_dxp] = '\0';
            test_run_info((unsigned char *)_dx);
        }
        gateway_rx_flush();
    }
}

/* AT+COORD?=<UID> — read the coordinate back FROM THE ANCHOR (P1-2).
 *
 * The coordinate is the one thing the TDOA solve depends on, and it lives
 * on the anchor.  The old implementation read the GATEWAY's flash — which
 * is never written (the stub always fails) — so every query answered
 * 0,0,0 and the host could not tell a real (0,0,0) from a coordinate the
 * anchor had lost.  Now the gateway asks the anchor over UWB and reports
 * what the anchor says; when the anchor does not answer it says so with
 * "+COORDERR,<uid>" instead of pretending the coordinate is zero. */
static void gateway_coord_read(const char *cmd)
{
    const char *p = cmd;
    char uid_str[8];
    int i;
    uint16_t dst;
    uint8_t payload[4];
    uint8_t resp[8];
    int ok = 0;
    int cvalid = 1;      /* P0-2: does the anchor have a coordinate? */
    uint16_t src_rank = 0;   /* the rank that answered (P5-1) */

    if (*p != '=') return;
    p++;
    i = 0;
    while (*p && *p != ',' && i < (int)sizeof(uid_str) - 1)
        uid_str[i++] = *p++;
    uid_str[i] = '\0';
    dst = parse_uid(uid_str);

    payload[0] = 0; payload[1] = 0; payload[2] = 0; payload[3] = 0;

    /* Ask the anchor and wait for its answer — the same shape as the write
     * path (a few tries, a short window each).
     *
     * P1-1: this used to be a hand-rolled copy of the write path with a
     * 200 ms window and three attempts, and it THREW AWAY every frame
     * that was not the answer.  The host reads back the coordinate of
     * every roster member before it starts a network, so with eight
     * anchors this path made the gateway deaf for up to 4.8 s — during
     * which the tag's position reports were simply lost.
     *
     * Now it goes through the same helper as the write: a short window,
     * the retries spaced by one slot, and every other frame handed to the
     * normal dispatcher instead of the bin. */
    {
        uint8_t ackbuf[32];
        if (gateway_cmd_tx_wait(dst, FUNC_COORD_READ, payload, 4,
                                FUNC_COORD_REPORT,
                                GW_COORD_ACK_WINDOW_MS,
                                GW_COORD_ACK_RETRIES,
                                GW_SLOT_PERIOD_MS,
                                ackbuf, (uint8_t)sizeof(ackbuf))) {
            src_rank = (uint16_t)(ackbuf[7] | ((uint16_t)ackbuf[8] << 8));
            if (src_rank == dst) {
                resp[0] = ackbuf[10]; resp[1] = ackbuf[11];
                resp[2] = ackbuf[12]; resp[3] = ackbuf[13];
                resp[4] = ackbuf[14]; resp[5] = ackbuf[15];
                /* P0-2: payload offset 6 (frame byte 16) is the flags
                 * byte: bit0 = "the coordinate was CONFIGURED".  A frame
                 * from an older firmware has 0xCC there instead of a flag
                 * byte -- for that one the answer is taken at face value
                 * (the behaviour before this flag existed). */
                if (ackbuf[16] == 0x00)      cvalid = 0;
                else                         cvalid = 1;
                gw_set_coord_state(src_rank, cvalid);
                ok = 1;
            }
        }
    }
    gateway_rx_flush();

    if (ok) {
        int16_t fx = (int16_t)((uint16_t)resp[0] | ((uint16_t)resp[1] << 8));
        int16_t fy = (int16_t)((uint16_t)resp[2] | ((uint16_t)resp[3] << 8));
        int16_t fz = (int16_t)((uint16_t)resp[4] | ((uint16_t)resp[5] << 8));
        /* P5-1: remember the layout, so that the NEXT write can be checked
         * against it.  The read-back is done for every roster member
         * before the network is formed, so the gateway knows the whole
         * zone even while the grid is idle. */
        if (cvalid) gw_store_coord(src_rank, fx, fy, fz);
        char ack[48];
        int pos = 0;
        ack[pos++] = '+'; ack[pos++] = 'C'; ack[pos++] = 'O'; ack[pos++] = 'O';
        ack[pos++] = 'R'; ack[pos++] = 'D'; ack[pos++] = ',';
        pos += fmt_str(&ack[pos], uid_str);
        ack[pos++] = ',';
        pos += fmt_coord(&ack[pos], fx);
        ack[pos++] = ',';
        pos += fmt_coord(&ack[pos], fy);
        ack[pos++] = ',';
        pos += fmt_coord(&ack[pos], fz);
        /* P0-2: the valid flag, APPENDED at the end so that a parser that
         * only knows the old five fields still reads the old line. */
        ack[pos++] = ',';
        ack[pos++] = cvalid ? '1' : '0';
        ack[pos] = '\0';
        test_run_info((unsigned char *)ack);
    } else {
        char err[32];
        int pos = 0;
        err[pos++] = '+'; err[pos++] = 'C'; err[pos++] = 'O'; err[pos++] = 'O';
        err[pos++] = 'R'; err[pos++] = 'D'; err[pos++] = 'E'; err[pos++] = 'R';
        err[pos++] = 'R'; err[pos++] = ',';
        pos += fmt_str(&err[pos], uid_str);
        err[pos] = '\0';
        test_run_info((unsigned char *)err);
    }
}

/* Emit one device line: "<head>,<uid>,<TYPE>,<rank>"
 * head is "+ONLINE" (confirmed device) or "+SEEN" (sighted once — the
 * debounce in gateway_device_seen() has not been satisfied yet). */
static void gateway_emit_dev_line(const char *head, gw_dev_t *d)
{
    char out[48];
    int pos = 0, i;

    for (i = 0; head[i]; i++) out[pos++] = head[i];
    out[pos++] = ',';
    pos += fmt_str(&out[pos], d->uid);
    out[pos++] = ',';
    if (d->type == 'T')
    { out[pos++] = 'T'; out[pos++] = 'A'; out[pos++] = 'G'; }
    else if (d->type == 'G')
    { out[pos++] = 'G'; out[pos++] = 'A'; out[pos++] = 'T'; out[pos++] = 'E'; out[pos++] = 'W'; out[pos++] = 'A'; out[pos++] = 'Y'; }
    else
    { out[pos++] = 'A'; out[pos++] = 'N'; out[pos++] = 'C'; out[pos++] = 'H'; out[pos++] = 'O'; out[pos++] = 'R'; }
    out[pos++] = ',';
    /* Full 16-bit rank in DECIMAL — the host sends this value back in
     * AT+NETSTART, so truncating it here breaks Root selection. */
    pos += fmt_dec(&out[pos], (int)d->rank);
    out[pos] = '\0';
    test_run_info((unsigned char *)out);
}

/* AT+LIST — output +ONLINE for each known device.
 * Gateway sniffs continuously, so device list is always current.
 * Always include Gateway itself first — the host needs this to show it online
 * on reconnect (the startup +ONLINE was already consumed).
 *
 * P2-3: devices that have been sighted ONCE but have not yet satisfied the
 * 2-sighting debounce are reported as "+SEEN".  Without this line a freshly
 * powered anchor stays invisible to the host until the second sighting
 * arrives, which is exactly the "上位机搜不到基站" symptom: the host polls
 * AT+LIST faster than the debounce can complete. */
static void gateway_send_list(void)
{
    int i;

    /* Gateway self-registration — must appear in every AT+LIST response */
    test_run_info((unsigned char *)"+ONLINE,GW01,GATEWAY,0");

    for (i = 0; i < gw_dev_count; i++)
    {
        if (gw_devs[i].online)
            gateway_emit_dev_line("+ONLINE", &gw_devs[i]);
        else if (gw_devs[i].seen_count >= 1)
            gateway_emit_dev_line("+SEEN", &gw_devs[i]);
    }
}

/*============================================================================
 * RX flush — force-clean DW3000 RX after TX+ACK sequence.
 * Prevents "stuck RX" state that causes the sniffer to miss frames.
 * Must be called after any handler that does TX + inline ACK polling
 * (COORD, FIND, START, STOP, NETWORK) before returning to sniffer loop.
 *============================================================================*/
static void gateway_rx_flush(void)
{
    int buf_idx;

    /* 1. Force DW3000 out of whatever state it's in → IDLE */
    dwt_forcetrxoff();

    /* 2. Drain both RX buffers (DW3000 has double-buffered RX).
     *    During ACK polling, non-ACK frames may have been received
     *    and left unread, corrupting the buffer state.
     *
     *    P2-5: frames that arrived WHILE the command was running are real
     *    traffic (anchor discovery beacons, TimeSync beacons) — dropping
     *    them blind meant an anchor that announced itself exactly during the
     *    command was lost for good ("上位机搜不到基站").  Parse them into the
     *    device table first, then flush. */
    port_DisableEXT_IRQ();
    for (buf_idx = 0; buf_idx < 2; buf_idx++)
    {
        uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
        if (st & SYS_STATUS_RXFCG_BIT_MASK)
        {
            uint32_t fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
            if (fl > 0 && fl <= 127)
            {
                uint8_t dummy[128];
                dwt_readrxdata(dummy, fl, 0);
                if (fl >= GW_HDR_LEN && fl <= 127)
                    gateway_handle_uwb_rx(dummy, (uint16_t)fl);
            }
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
        }
    }
    EXTI->PR1 = (1u << 12);
    port_EnableEXT_IRQ();

    /* 3. Clear all RX error / overflow flags accumulated during polling */
    dwt_write32bitreg(SYS_STATUS_ID,
        SYS_STATUS_ALL_RX_ERR | SYS_STATUS_RXFCG_BIT_MASK
        | SYS_STATUS_RXOVRR_BIT_MASK);

    /* 4. Clean IDLE→RX transition with settling time.
     *    PLL re-lock after TX takes ~150 µs; 2 ms is generous. */
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    Sleep(2);
}

/*============================================================================
 * OTA SW-ARQ — called from sniffer loop and UWB RX handler
 *============================================================================*/

/* Called every 1ms from the Gateway sniffer loop.
 * Checks if we're waiting for an ACK and whether the deadline has passed. */
void gateway_ota_arq_poll(void)
{
    if (ota_arq_state != OTA_ARQ_WAIT_ACK) return;

    if (HAL_GetTick() < ota_arq_deadline) return;  /* still waiting */

    /* Timeout — retry or abort */
    if (ota_arq_retries < OTA_ARQ_MAX_RETRIES) {
        ota_arq_retries++;
        gateway_send_uwb_ack(ota_dst_uid, FUNC_OTA_DATA,
                             ota_arq_buf, ota_arq_buf_len);
        ota_arq_deadline = HAL_GetTick()
            + (ota_arq_seq == 0 ? OTA_ARQ_TIMEOUT_BLK0_MS : OTA_ARQ_TIMEOUT_MS);
    } else {
        /* All retries exhausted for this chunk — skip it and advance.
         * The device writes at seq-based offset, so a gap in the middle
         * is harmless.  At OTA_END, gw_ota_finish() detects missing
         * chunks (OTA GAP) and the host can decide to retry or abort.
         * This is strictly better than aborting the entire session:
         * a single failed chunk doesn't kill the whole upgrade. */
        {
            char _skip[48]; int _skp = 0;
            _skp += fmt_str(&_skip[_skp], "+OTA_SKIP,");
            _skp += fmt_hex4(&_skip[_skp], ota_dst_uid);
            _skip[_skp++] = ','; _skp += fmt_hex4(&_skip[_skp], ota_arq_seq);
            _skip[_skp++] = '\r'; _skip[_skp++] = '\n'; _skip[_skp] = '\0';
            test_run_info((unsigned char *)_skip);
        }
        /* Advance offset and seq as-if-ACKed, so host continues */
        ota_offset += (uint32_t)ota_arq_data_len;
        ota_arq_seq++;
        ota_arq_state = OTA_ARQ_IDLE;
        /* Print +OTA_PROGRESS so host sends next chunk */
        {
            char out[48]; int pos;
            out[0]='+'; out[1]='O'; out[2]='T'; out[3]='A'; out[4]='_';
            out[5]='P'; out[6]='R'; out[7]='O'; out[8]='G'; out[9]='R';
            out[10]='E'; out[11]='S'; out[12]='S'; out[13]=',';
            pos = 14;
            { uint16_t u = ota_dst_uid;
              out[pos++]=gw_hex[(u>>12)&0xF]; out[pos++]=gw_hex[(u>>8)&0xF];
              out[pos++]=gw_hex[(u>>4)&0xF]; out[pos++]=gw_hex[u&0xF]; }
            out[pos++]=',';
            pos += fmt_dec(&out[pos], (int)ota_offset);
            out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
            test_run_info((unsigned char *)out);
        }
    }
}

/* Called from gateway_handle_uwb_rx when an OTA_ACK frame is received.
 * Returns 1 if this ACK was processed by the ARQ state machine (first copy),
 * 0 if it was a duplicate/stale ACK that should not trigger +OTA_ACK print. */
int gateway_ota_arq_on_ack(uint16_t seq, uint8_t status)
{
    if (ota_arq_state != OTA_ARQ_WAIT_ACK) return 0;
    if (seq != ota_arq_seq) return 0;  /* stale ACK for a different chunk */

    if (status == 0) {
        /* ACK OK — chunk successfully stored by device */
        ota_arq_state = OTA_ARQ_IDLE;

        /* Advance offset and print progress → host sends next chunk */
        ota_offset += (uint32_t)ota_arq_data_len;
        ota_arq_seq++;

        {
            char out[48]; int pos;
            out[0]='+'; out[1]='O'; out[2]='T'; out[3]='A'; out[4]='_';
            out[5]='P'; out[6]='R'; out[7]='O'; out[8]='G'; out[9]='R';
            out[10]='E'; out[11]='S'; out[12]='S'; out[13]=',';
            pos = 14;
            { uint16_t u = ota_dst_uid;
              out[pos++]=gw_hex[(u>>12)&0xF]; out[pos++]=gw_hex[(u>>8)&0xF];
              out[pos++]=gw_hex[(u>>4)&0xF]; out[pos++]=gw_hex[u&0xF]; }
            out[pos++]=',';
            pos += fmt_dec(&out[pos], (int)ota_offset);
            out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
            test_run_info((unsigned char *)out);
        }
    } else {
        /* NACK (flash error) — retry immediately */
        if (ota_arq_retries < OTA_ARQ_MAX_RETRIES) {
            ota_arq_retries++;
            gateway_send_uwb_ack(ota_dst_uid, FUNC_OTA_DATA,
                                 ota_arq_buf, ota_arq_buf_len);
            ota_arq_deadline = HAL_GetTick()
                + (ota_arq_seq == 0 ? OTA_ARQ_TIMEOUT_BLK0_MS : OTA_ARQ_TIMEOUT_MS);
        } else {
            /* All NACK retries exhausted — skip chunk and advance.
             * Device keeps reporting flash error → gap is better than abort. */
            {
                char _nsk[48]; int _nkp = 0;
                _nkp += fmt_str(&_nsk[_nkp], "+OTA_SKIP_NACK,");
                _nkp += fmt_hex4(&_nsk[_nkp], ota_dst_uid);
                _nsk[_nkp++] = ','; _nkp += fmt_hex4(&_nsk[_nkp], ota_arq_seq);
                _nsk[_nkp++] = '\r'; _nsk[_nkp++] = '\n'; _nsk[_nkp] = '\0';
                test_run_info((unsigned char *)_nsk);
            }
            ota_offset += (uint32_t)ota_arq_data_len;
            ota_arq_seq++;
            ota_arq_state = OTA_ARQ_IDLE;
            {
                char out[48]; int pos;
                out[0]='+'; out[1]='O'; out[2]='T'; out[3]='A'; out[4]='_';
                out[5]='P'; out[6]='R'; out[7]='O'; out[8]='G'; out[9]='R';
                out[10]='E'; out[11]='S'; out[12]='S'; out[13]=',';
                pos = 14;
                { uint16_t u = ota_dst_uid;
                  out[pos++]=gw_hex[(u>>12)&0xF]; out[pos++]=gw_hex[(u>>8)&0xF];
                  out[pos++]=gw_hex[(u>>4)&0xF]; out[pos++]=gw_hex[u&0xF]; }
                out[pos++]=',';
                pos += fmt_dec(&out[pos], (int)ota_offset);
                out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
                test_run_info((unsigned char *)out);
            }
        }
    }
    return 1;  /* ACK was processed by ARQ state machine */
}

/*============================================================================
 * Broadcast OTA — parallel upgrade of all anchors
 *
 * The Gateway sends every chunk once with DST=0xFFFF.  Each anchor ACKs
 * in a rank-based TDMA slot (rank × 5ms delay).  The Gateway collects
 * ACKs from all devices in a 50ms window before sending the next chunk.
 *============================================================================*/

/* Register a device for broadcast OTA (by UID).  Returns device index or -1. */
static int bcast_ota_register(uint16_t uid)
{
    uint8_t i;
    for (i = 0; i < bcast_num_devs; i++) {
        if (bcast_devs[i].uid == uid) return (int)i;
    }
    if (bcast_num_devs >= BCAST_OTA_MAX_DEVICES) return -1;
    bcast_devs[bcast_num_devs].uid     = uid;
    bcast_devs[bcast_num_devs].present = 0;
    bcast_devs[bcast_num_devs].done    = 0;
    bcast_num_devs++;
    return (int)(bcast_num_devs - 1);
}

/* Mark a device as having ACKed the current chunk. */
static void bcast_ota_mark_acked(uint16_t uid)
{
    uint8_t i;
    for (i = 0; i < bcast_num_devs; i++) {
        if (bcast_devs[i].uid == uid) {
            bcast_devs[i].present = 1;
            return;
        }
    }
}

/* Check if all registered devices have ACKed the current chunk. */
static int bcast_ota_all_acked(void)
{
    uint8_t i;
    for (i = 0; i < bcast_num_devs; i++) {
        if (!bcast_devs[i].present && !bcast_devs[i].done) return 0;
    }
    return 1;
}

/* Reset per-chunk ACK flags for next chunk. */
static void bcast_ota_reset_acks(void)
{
    uint8_t i;
    for (i = 0; i < bcast_num_devs; i++) {
        bcast_devs[i].present = 0;
    }
}

/* Handle FUNC_OTA_ACK in broadcast mode — check seq and mark device.
 * Returns 1 if this ACK was processed (seq match), 0 if stale. */
int gateway_bcast_ota_on_ack(uint16_t seq, uint8_t status, uint16_t src_addr)
{
    if (bcast_state != BCAST_OTA_ACTIVE) return 0;
    if (seq != bcast_arq_seq) return 0;  /* wrong chunk */
    if (status != 0) return 0;           /* NACK — will be handled by retry */
    bcast_ota_mark_acked(src_addr);
    return 1;
}

/* Poll broadcast OTA ARQ — called every 1ms from sniffer loop. */
void gateway_bcast_ota_poll(void)
{
    uint8_t i;

    if (bcast_state != BCAST_OTA_ACTIVE) return;
    if (HAL_GetTick() < bcast_arq_deadline) return;  /* still collecting */

    /* Timeout — check who didn't ACK */
    if (bcast_ota_all_acked()) {
        /* All ACKed — report progress and advance seq for next chunk */
        {
            char out[32]; int pos;
            out[0]='+'; out[1]='O'; out[2]='T'; out[3]='A'; out[4]='_';
            out[5]='P'; out[6]='R'; out[7]='O'; out[8]='G'; out[9]='R';
            out[10]='E'; out[11]='S'; out[12]='S'; out[13]=',';
            pos=14;
            pos += fmt_dec(&out[pos], (int)(bcast_arq_seq * 96u + (uint32_t)bcast_arq_data_len));
            out[pos++] = ','; out[pos++] = 'O'; out[pos++] = 'K';
            out[pos] = '\0';
            test_run_info((unsigned char *)out);
        }
        bcast_arq_seq++;
        bcast_state = BCAST_OTA_PREP;  /* ready for next AT+OTA_BCAST_DATA */
        return;
    }

    /* Some devices missed — retry or abort */
    if (bcast_arq_retries < BCAST_OTA_MAX_RETRIES) {
        bcast_arq_retries++;
        /* Diagnostic: print which device(s) missed the ACK */
        {
            char _d[48]; int _dp = 0;
            _d[_dp++]='R'; _d[_dp++]='E'; _d[_dp++]='T'; _d[_dp++]='R'; _d[_dp++]='Y';
            _d[_dp++]=' '; _d[_dp++]=gw_hex[(bcast_arq_seq>>4)&0xF]; _d[_dp++]=gw_hex[bcast_arq_seq&0xF];
            _d[_dp++]='/'; _d[_dp++]=bcast_arq_retries + '0';
            _d[_dp++]=' '; _d[_dp++]='M'; _d[_dp++]='I'; _d[_dp++]='S'; _d[_dp++]='S'; _d[_dp++]=':';
            for (i = 0; i < bcast_num_devs; i++) {
                if (!bcast_devs[i].present && !bcast_devs[i].done) {
                    _d[_dp++]=' ';
                    _d[_dp++]=gw_hex[(bcast_devs[i].uid>>12)&0xF];
                    _d[_dp++]=gw_hex[(bcast_devs[i].uid>>8)&0xF];
                    _d[_dp++]=gw_hex[(bcast_devs[i].uid>>4)&0xF];
                    _d[_dp++]=gw_hex[bcast_devs[i].uid&0xF];
                }
            }
            _d[_dp++]='\r'; _d[_dp++]='\n'; _d[_dp]='\0';
            test_run_info((unsigned char *)_d);
        }
        /* Retransmit to broadcast — devices that already got it will
         * re-ACK (duplicate), devices that missed it will process.
         *
         * Exponential backoff: each retry gets a longer ACK window
         * to reduce air collisions and give devices more time.
         *   Retry 1:  300ms    Retry 5: 1500ms
         *   Retry 2:  600ms    Retry 6: 2000ms
         *   Retry 3:  900ms    Retry 7: 2000ms
         *   Retry 4: 1200ms    Retry 8: 2000ms (cap) */
        bcast_ota_reset_acks();
        gateway_send_uwb_ack(0xFFFFu, FUNC_OTA_DATA,
                             bcast_arq_buf, bcast_arq_buf_len);
        {
            uint32_t backoff_ms;
            if (bcast_arq_seq == 0) {
                backoff_ms = BCAST_OTA_ACK_BLK0_MS;  /* block 0: fixed long window */
            } else if (bcast_arq_retries <= 1) {
                backoff_ms = 300u;
            } else {
                backoff_ms = 300u * (uint32_t)bcast_arq_retries;
                if (backoff_ms > 2000u) backoff_ms = 2000u;
            }
            bcast_arq_deadline = HAL_GetTick() + backoff_ms;
        }
    } else {
        /* Max retries exhausted — abort */
        uint8_t pad[3] = { 0xCC, 0xDD, 0xEE };
        for (i = 0; i < 3; i++) {
            gateway_send_uwb_ack(0xFFFFu, FUNC_OTA_ABORT, pad, 3);
            Sleep(20);
        }
        bcast_state = BCAST_OTA_IDLE;
        bcast_num_devs = 0;
        test_run_info((unsigned char *)"+OTA_BCAST_ERROR,Timeout\r\n");
    }
}

/*============================================================================
 * Main poll entry point — called from Phase 7
 *============================================================================*/
void gateway_poll_uart(void)
{
    char cmd[GW_CMD_MAX_LEN];

    gateway_check_timeout();

    if (!uart_rx_line_available(cmd, sizeof(cmd)))
        return;

    /* DEBUG: echo received command to diagnose COORD issue */
    {
        char _dbg[48]; int _d = 0, _i;
        _dbg[_d++]='C'; _dbg[_d++]='M'; _dbg[_d++]='D'; _dbg[_d++]=':';
        for (_i = 0; _i < 25 && cmd[_i]; _i++)
            _dbg[_d++] = cmd[_i];
        if (cmd[25]) { _dbg[_d++]='.'; _dbg[_d++]='.'; }
        _dbg[_d++]='\r'; _dbg[_d++]='\n'; _dbg[_d]='\0';
        test_run_info((unsigned char *)_dbg);
    }

    if (strncmp(cmd, "AT+PING", 7) == 0)
    {
        test_run_info((unsigned char *)"+PONG");
    }
    else if (strncmp(cmd, "AT+LIST", 7) == 0)
    {
        gateway_send_list();
    }
    else if (strncmp(cmd, "AT+FIND", 7) == 0)
    {
        gateway_find(cmd + 7);
    }
    else if (strncmp(cmd, "AT+COORD?=", 10) == 0)
    {
        gateway_coord_read(cmd + 9);
    }
    else if (strncmp(cmd, "AT+COORD=", 9) == 0)
    {
        gateway_coord_write(cmd + 8);
    }
    else if (strncmp(cmd, "AT+CALIB?", 9) == 0)
    {
        /* The quality thresholds — the ONE source of truth (R6/H7).
         *
         *     +CALIB,<good>,<ok>,<outlier>,<calib_id>,<jump_min>
         *
         * The numbers live in downlink_protocol.h and are the same ones
         * the host bands the quality score with; the host asks for them
         * instead of carrying a second copy that can drift.  The
         * calib_id is the version of the calibration set: a host that
         * expects a different one says so instead of silently using the
         * wrong bands.
         *
         * jump_min (R7-A) is the jump protection's own bar: "a fix that
         * moved too far is an outlier only when its quality is below
         * this".  It is a separate number from the outlier threshold on
         * purpose — with the outlier threshold at 1 the jump protection
         * degenerated into "the quality is 0" and never fired on its
         * own. */
        char out[48];
        int pos = 0;
        out[pos++] = '+'; out[pos++] = 'C'; out[pos++] = 'A'; out[pos++] = 'L';
        out[pos++] = 'I'; out[pos++] = 'B'; out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)DL_Q_GOOD);
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)DL_Q_OK);
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)DL_Q_OUTLIER);
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)DL_Q_CALIB_ID);
        out[pos++] = ',';
        pos += fmt_dec(&out[pos], (int)DL_Q_JUMP_MIN);
        out[pos++] = '\r'; out[pos++] = '\n';
        out[pos] = '\0';
        test_run_info((unsigned char *)out);
    }
    else if (strncmp(cmd, "AT+RATE=", 8) == 0)
    {
        int ms = parse_int(cmd + 8);
        if (ms >= 20 && ms <= 5000)
        {
            dl_set_beacon_interval((uint16_t)ms);
            {
                char out[24];
                int pos = 0;
                out[pos++] = '+'; out[pos++] = 'R'; out[pos++] = 'A'; out[pos++] = 'T'; out[pos++] = 'E';
                out[pos++] = '_'; out[pos++] = 'O'; out[pos++] = 'K'; out[pos++] = ',';
                pos += fmt_dec(&out[pos], ms);
                out[pos++] = '\r'; out[pos++] = '\n';
                out[pos] = '\0';
                test_run_info((unsigned char *)out);
            }
        }
        else
        {
            test_run_info((unsigned char *)"+RATE_ERR");
        }
    }
    else if (strncmp(cmd, "AT+RESET=", 9) == 0)
    {
        /* +RESET,<UID>,OK — reset acknowledged (actual UWB forward in future) */
        char ack[32];
        int pos;
        ack[0] = '+'; ack[1] = 'R'; ack[2] = 'E'; ack[3] = 'S'; ack[4] = 'E'; ack[5] = 'T'; ack[6] = ',';
        pos = 7;
        /* Bounded: the tail of the command can be up to 600 characters
         * while the buffer is 32.  Reserve the room for ",OK\0". */
        pos += fmt_str_n(&ack[pos], (int)sizeof(ack) - pos - 4, cmd + 9);
        ack[pos++] = ','; ack[pos++] = 'O'; ack[pos++] = 'K';
        ack[pos] = '\0';
        test_run_info((unsigned char *)ack);
    }
#if 0 /* === Broadcast OTA disabled — use sequential unicast instead === */
    else if (strncmp(cmd, "AT+OTA_BCAST=", 13) == 0)
    {
        /* AT+OTA_BCAST=<SIZE>
         * Broadcast OTA: send PREP_CMD to 0xFFFF, collect PREP_ACKs
         * from all anchors (TDMA: rank*5ms delay).  Returns device count. */
        const char *p = cmd + 13;
        uint32_t size = 0;
        while (*p >= '0' && *p <= '9')
            size = size * 10 + (uint32_t)(*p++ - '0');

        bcast_num_devs = 0;
        bcast_total_size = size;
        bcast_arq_seq = 0;
        bcast_state = BCAST_OTA_PREP;

        /* 30-burst broadcast PREP_CMD */
        {
            uint8_t prep_pay[3] = { 'F', 0xCC, 0xDD };
            int burst;
            for (burst = 0; burst < 30; burst++) {
                gateway_send_uwb_ack(0xFFFFu, FUNC_PREP_CMD, prep_pay, 3);
                {
                    uint32_t dl = HAL_GetTick() + 10u;
                    port_DisableEXT_IRQ();
                    while (HAL_GetTick() < dl) {
                        uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
                        if (st & SYS_STATUS_RXFCG_BIT_MASK) {
                            uint32_t fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
                            if (fl >= GW_HDR_LEN && fl <= GW_RX_MAX_FRAME_LEN) {
                                uint8_t rb[GW_RX_MAX_FRAME_LEN]; dwt_readrxdata(rb, fl, 0);
                                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                                if (rb[9] == FUNC_PREP_ACK) {
                                    uint16_t dev_uid = (uint16_t)(rb[7] | (rb[8] << 8));
                                    bcast_ota_register(dev_uid);
                                }
                            } else {
                                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                            }
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        }
                        if (st & SYS_STATUS_ALL_RX_ERR) {
                            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        }
                        Sleep(1);
                    }
                    EXTI->PR1 = (1u << 12);
                    port_EnableEXT_IRQ();
                }
            }
        }

        if (bcast_num_devs > 0) {
            char out[32]; int pos;
            out[0]='+'; out[1]='O'; out[2]='T'; out[3]='A'; out[4]='_'; out[5]='B';
            out[6]='C'; out[7]='A'; out[8]='S'; out[9]='T'; out[10]='_'; out[11]='R';
            out[12]='E'; out[13]='A'; out[14]='D'; out[15]='Y'; out[16]=',';
            pos=17; pos+=fmt_dec(&out[pos],(int)bcast_num_devs); out[pos]='\0';
            test_run_info((unsigned char *)out);
        } else {
            bcast_state = BCAST_OTA_IDLE;
            test_run_info((unsigned char *)"+OTA_BCAST_ERROR,No devices\r\n");
        }
        gateway_rx_flush();
    }
    else if (strncmp(cmd, "AT+OTA_BCAST_DATA=", 18) == 0)
    {
        /* AT+OTA_BCAST_DATA=<HEX_DATA> — send one chunk to all anchors.
         * Chunk format: hex-encoded firmware data (96 bytes = 192 hex chars). */
        if (bcast_state != BCAST_OTA_PREP) {
            /* Only accept data chunks when PREP is set (after AT+OTA_BCAST).
             * Reject if IDLE (session ended/aborted) or ACTIVE (shouldn't happen). */
            return;
        }
        {
            const char *p = cmd + 18;
            int hex_len = 0;
            while (*p && *p != '\r' && *p != '\n') { hex_len++; p++; }
            int data_len = hex_len / 2;
            if (data_len > 248) data_len = 248;
            p = cmd + 18;

            /* Build chunk buffer: seq(2B) + data(960B) + crc(2B) + pad(2B).
             * All chunks identical — total_size was already sent in PREP_CMD. */
            bcast_arq_buf[0] = bcast_arq_seq & 0xFF;
            bcast_arq_buf[1] = (bcast_arq_seq >> 8) & 0xFF;
            {
                int i;
                for (i = 0; i < data_len && i < 248; i++) {
                    uint8_t b;
                    if (hex_byte(p[i*2], p[i*2+1], &b) != 0) break;
                    bcast_arq_buf[2 + i] = b;
                }
                uint16_t crc = crc16_ccitt(&bcast_arq_buf[2], data_len);
                bcast_arq_buf[2 + data_len]     = crc & 0xFF;
                bcast_arq_buf[2 + data_len + 1] = (crc >> 8) & 0xFF;
                bcast_arq_buf[2 + data_len + 2] = 0xCC;
                bcast_arq_buf[2 + data_len + 3] = 0xDD;
            }
            bcast_arq_buf_len  = (uint8_t)(2 + data_len + 4);
            bcast_arq_data_len = (uint8_t)data_len;

            /*=== Inline polling: send + collect ACKs from all registered devices.
             * Replaces old fire-and-forget approach that relied on sniffer loop
             * timing — sniffer RX windows missed ACKs during flash erase gap.
             * Disables EXTI and polls DW3000 directly, same pattern as
             * gateway_send_cmd_wait_ack().  ACKs arrive after ~670ms (block 0)
             * or ~10ms (normal chunks). ===*/
            {
                int retry;
                int all_acked = 0;

                /* Initial send */
                bcast_ota_reset_acks();
                gateway_send_uwb_ack(0xFFFFu, FUNC_OTA_DATA,
                                     bcast_arq_buf, bcast_arq_buf_len);

                for (retry = 0; retry < (int)BCAST_OTA_MAX_RETRIES && !all_acked; retry++) {
                    uint32_t ack_window_ms;

                    if (retry > 0) {
                        /* Retry: print diagnostic, brief settle, re-send */
                        {
                            char _d[48]; int _dp = 0; uint8_t _j;
                            _d[_dp++]='R'; _d[_dp++]='E'; _d[_dp++]='T'; _d[_dp++]='R'; _d[_dp++]='Y';
                            _d[_dp++]=' '; _d[_dp++]=gw_hex[(bcast_arq_seq>>4)&0xF]; _d[_dp++]=gw_hex[bcast_arq_seq&0xF];
                            _d[_dp++]='/'; _d[_dp++]=retry + '0';
                            _d[_dp++]=' '; _d[_dp++]='M'; _d[_dp++]='I'; _d[_dp++]='S'; _d[_dp++]='S'; _d[_dp++]=':';
                            for (_j = 0; _j < bcast_num_devs; _j++) {
                                if (!bcast_devs[_j].present && !bcast_devs[_j].done) {
                                    _d[_dp++]=' ';
                                    _d[_dp++]=gw_hex[(bcast_devs[_j].uid>>12)&0xF];
                                    _d[_dp++]=gw_hex[(bcast_devs[_j].uid>>8)&0xF];
                                    _d[_dp++]=gw_hex[(bcast_devs[_j].uid>>4)&0xF];
                                    _d[_dp++]=gw_hex[bcast_devs[_j].uid&0xF];
                                }
                            }
                            _d[_dp++]='\r'; _d[_dp++]='\n'; _d[_dp]='\0';
                            test_run_info((unsigned char *)_d);
                        }
                        bcast_ota_reset_acks();
                        Sleep(50);
                        gateway_send_uwb_ack(0xFFFFu, FUNC_OTA_DATA,
                                             bcast_arq_buf, bcast_arq_buf_len);
                    }

                    /* Exponential backoff for ACK window.
                     * Block 0: 3000ms first try (flash erase ~660ms), 2000ms retries.
                     * Normal:  300ms first try, 300×retry cap 2000ms. */
                    if (bcast_arq_seq == 0 && retry == 0)
                        ack_window_ms = BCAST_OTA_ACK_BLK0_MS;
                    else if (bcast_arq_seq == 0)
                        ack_window_ms = 2000u;
                    else if (retry <= 1)
                        ack_window_ms = 300u;
                    else {
                        ack_window_ms = 300u * (uint32_t)retry;
                        if (ack_window_ms > 2000u) ack_window_ms = 2000u;
                    }

                    {
                        uint32_t deadline = HAL_GetTick() + ack_window_ms;

                        port_DisableEXT_IRQ();
                        while (HAL_GetTick() < deadline && !all_acked) {
                            uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);

                            if (st & SYS_STATUS_RXFCG_BIT_MASK) {
                                uint32_t fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
                                if (fl >= GW_HDR_LEN && fl <= GW_RX_MAX_FRAME_LEN) {
                                    uint8_t rb[GW_RX_MAX_FRAME_LEN]; dwt_readrxdata(rb, fl, 0);
                                    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                                    if (rb[9] == FUNC_OTA_ACK) {
                                        uint16_t aseq  = (uint16_t)(rb[GW_HDR_LEN]) | ((uint16_t)(rb[GW_HDR_LEN+1]) << 8);
                                        uint8_t  ast   = rb[GW_HDR_LEN + 2];
                                        uint16_t auid  = (uint16_t)(rb[7] | (rb[8] << 8));
                                        if (aseq == bcast_arq_seq && ast == 0) {
                                            bcast_ota_mark_acked(auid);
                                            if (bcast_ota_all_acked()) {
                                                all_acked = 1;
                                            }
                                        }
                                    }
                                } else {
                                    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                                }
                                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                            }

                            if (st & SYS_STATUS_ALL_RX_ERR) {
                                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                            }

                            Sleep(1);
                        }
                        EXTI->PR1 = (1u << 12);
                        port_EnableEXT_IRQ();
                    }
                }

                if (all_acked) {
                    /* All devices ACKed — report progress, advance seq */
                    {
                        char out[32]; int pos;
                        out[0]='+'; out[1]='O'; out[2]='T'; out[3]='A'; out[4]='_';
                        out[5]='P'; out[6]='R'; out[7]='O'; out[8]='G'; out[9]='R';
                        out[10]='E'; out[11]='S'; out[12]='S'; out[13]=',';
                        pos=14;
                        pos += fmt_dec(&out[pos], (int)(bcast_arq_seq * 96u + (uint32_t)bcast_arq_data_len));
                        out[pos++] = ','; out[pos++] = 'O'; out[pos++] = 'K';
                        out[pos] = '\0';
                        test_run_info((unsigned char *)out);
                    }
                    bcast_arq_seq++;
                    bcast_state = BCAST_OTA_PREP;  /* ready for next chunk */
                } else {
                    /* All retries exhausted — abort broadcast OTA */
                    {
                        uint8_t _pad[3] = { 0xCC, 0xDD, 0xEE };
                        int _z;
                        for (_z = 0; _z < 3; _z++) {
                            gateway_send_uwb_ack(0xFFFFu, FUNC_OTA_ABORT, _pad, 3);
                            Sleep(20);
                        }
                    }
                    bcast_num_devs = 0;
                    bcast_state = BCAST_OTA_IDLE;
                    test_run_info((unsigned char *)"+OTA_BCAST_ERROR,Timeout\r\n");
                }
                gateway_rx_flush();
            }
        }
    }
    else if (strncmp(cmd, "AT+OTA_BCAST_END", 16) == 0)
    {
        /* AT+OTA_BCAST_END — finish broadcast OTA.
         * Send OTA_END 5× to 0xFFFF, then resume Master TDMA. */
        uint8_t pad[3] = { 0xCC, 0xDD, 0xEE };
        int i;
        for (i = 0; i < 5; i++) {
            gateway_send_uwb_ack(0xFFFFu, FUNC_OTA_END, pad, 3);
            Sleep(100);
        }
        gateway_send_uwb_ack(0x0000u, FUNC_START_TDOA, pad, 3);
        bcast_state = BCAST_OTA_IDLE;
        bcast_num_devs = 0;
        test_run_info((unsigned char *)"+OTA_BCAST_DONE\r\n");
    }
#endif /* 0 — broadcast OTA disabled */
    else if (strncmp(cmd, "AT+OTA_START=", 13) == 0)
    {
        /* AT+OTA_START=<UID>,<SIZE>
         * Send OTA_PREPARE on Ch9 → device ACKs + stops ranging
         * OTA data/ACK on same Ch9 (no channel switch needed) */
        const char *p = cmd + 13;
        char uid_str[8];
        int i;
        i = 0;
        while (*p && *p != ',' && i < (int)sizeof(uid_str) - 1)
            uid_str[i++] = *p++;
        uid_str[i] = '\0';

        if (*p == ',') p++;
        ota_total_size = 0;
        while (*p >= '0' && *p <= '9')
            ota_total_size = ota_total_size * 10 + (uint32_t)(*p++ - '0');

        ota_dst_uid    = parse_uid(uid_str);
        ota_offset     = 0;
        ota_arq_seq    = 0;
        ota_active     = 1;
        ota_arq_state  = OTA_ARQ_IDLE;

        /* Send unified prepare command (0xF0) via 30-burst fire-and-poll.
         * Master responds with 0xF1 ACK.  30 rapid sends at 10ms intervals
         * (300ms total) guarantees at least one lands in an RX window.
         * Payload: total_size(4B LE) + pad(2B) = 6B.
         * The pad keeps the payload out of the FCS slot (the last two
         * bytes of a frame carry the DW3210's CRC-16) — without it the
         * upper 2 bytes of total_size land in the FCS slot. */
        {
            int ack_ok = 0, burst;
            uint8_t prep_pay[6];
            prep_pay[0] = (uint8_t)(ota_total_size & 0xFF);
            prep_pay[1] = (uint8_t)((ota_total_size >> 8) & 0xFF);
            prep_pay[2] = (uint8_t)((ota_total_size >> 16) & 0xFF);
            prep_pay[3] = (uint8_t)((ota_total_size >> 24) & 0xFF);
            prep_pay[4] = 0xCC;  /* pad — keeps the payload out of the FCS slot */
            prep_pay[5] = 0xDD;  /* pad */

            /* Diagnostic: print ota_total_size and prep_pay content */
            { char _d[32]; const char _h[] = "0123456789ABCDEF"; int _di = 0;
              _d[_di++]='P'; _d[_di++]='S'; _d[_di++]='=';
              _d[_di++]=_h[(ota_total_size>>28)&0xF]; _d[_di++]=_h[(ota_total_size>>24)&0xF];
              _d[_di++]=_h[(ota_total_size>>20)&0xF]; _d[_di++]=_h[(ota_total_size>>16)&0xF];
              _d[_di++]=_h[(ota_total_size>>12)&0xF]; _d[_di++]=_h[(ota_total_size>>8)&0xF];
              _d[_di++]=_h[(ota_total_size>>4)&0xF]; _d[_di++]=_h[ota_total_size&0xF];
              _d[_di++]=' '; _d[_di++]='P'; _d[_di++]='P'; _d[_di++]='=';
              _d[_di++]=_h[(prep_pay[3]>>4)&0xF]; _d[_di++]=_h[prep_pay[3]&0xF];
              _d[_di++]=_h[(prep_pay[2]>>4)&0xF]; _d[_di++]=_h[prep_pay[2]&0xF];
              _d[_di++]=_h[(prep_pay[1]>>4)&0xF]; _d[_di++]=_h[prep_pay[1]&0xF];
              _d[_di++]=_h[(prep_pay[0]>>4)&0xF]; _d[_di++]=_h[prep_pay[0]&0xF];
              _d[_di++]='\r'; _d[_di++]='\n'; _d[_di]='\0';
              test_run_info((unsigned char *)_d); }

            /* 30-burst PREP_CMD at 10ms intervals — 300ms firestorm */
            for (burst = 0; burst < 30 && !ack_ok; burst++) {
                gateway_send_uwb_ack(ota_dst_uid, FUNC_PREP_CMD, prep_pay, 6);
                {
                    uint32_t dl = HAL_GetTick() + 10u;
                    port_DisableEXT_IRQ();
                    while (HAL_GetTick() < dl) {
                        uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
                        if (st & SYS_STATUS_RXFCG_BIT_MASK) {
                            uint32_t fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
                            if (fl >= GW_HDR_LEN && fl <= GW_RX_MAX_FRAME_LEN) {
                                uint8_t rb[GW_RX_MAX_FRAME_LEN]; dwt_readrxdata(rb, fl, 0);
                                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                                /* Diagnostic: print func of every RX frame */
                                { char _rx[20]; int _rxp=0;
                                  _rx[_rxp++]='R'; _rx[_rxp++]='X'; _rx[_rxp++]=':';
                                  _rx[_rxp++]=gw_hex[(rb[9]>>4)&0xF]; _rx[_rxp++]=gw_hex[rb[9]&0xF];
                                  _rx[_rxp++]=','; _rx[_rxp++]='L'; _rx[_rxp++]='=';
                                  _rx[_rxp++]=gw_hex[(fl>>4)&0xF]; _rx[_rxp++]=gw_hex[fl&0xF];
                                  _rx[_rxp++]='\r'; _rx[_rxp++]='\n'; _rx[_rxp]='\0';
                                  test_run_info((unsigned char *)_rx); }
                                if (rb[9] == FUNC_PREP_ACK) { ack_ok = 1; break; }
                            } else {
                                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                            }
                            /* IRQ handler calls dwt_forcetrxoff() — re-enter RX */
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        }
                        if (st & SYS_STATUS_ALL_RX_ERR) {
                            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        }
                        Sleep(1);
                    }
                    EXTI->PR1 = (1u << 12);
                    port_EnableEXT_IRQ();
                }
            }

            if (ack_ok) {
                /* +OTA_READY,<UID> */
                { char out[32]; int pos;
                  out[0]='+'; out[1]='O'; out[2]='T'; out[3]='A'; out[4]='_'; out[5]='R';
                  out[6]='E'; out[7]='A'; out[8]='D'; out[9]='Y'; out[10]=',';
                  pos=11; pos+=fmt_str(&out[pos],uid_str); out[pos]='\0';
                  test_run_info((unsigned char *)out); }
            } else {
                ota_active = 0;
                test_run_info((unsigned char *)"+OTA_ERROR,PREPARE,No ACK\r\n");
            }
            /* Diagnostic */
            {
                char _dx[16]; int _dxp = 0;
                _dxp += fmt_str(&_dx[_dxp], "TX,P=");
                _dxp += fmt_hex4(&_dx[_dxp], ota_dst_uid);
                _dx[_dxp++] = ','; _dx[_dxp++] = ack_ok ? 'O' : 'F';
                _dx[_dxp++] = '\r'; _dx[_dxp++] = '\n'; _dx[_dxp] = '\0';
                test_run_info((unsigned char *)_dx);
            }
            gateway_rx_flush();
        }
    }
    else if (strncmp(cmd, "AT+OTA_DATA=", 12) == 0)
    {
        /* P0-3: Inline-polling unicast OTA_DATA handler.
         * Send chunk → poll DW3000 directly for ACK (EXTI disabled).
         * No dependency on sniffer loop timing.  Retries up to 15×.
         * Block 0: 3000ms window (device erases flash ~660ms).
         * Normal:  300ms window per attempt. */
        const char *p;
        char uid_str[8];
        int i, hex_len, data_len;

        if (!ota_active) {
            test_run_info((unsigned char *)"+OTA_ERROR,OTA,Not started");
            return;
        }

        /* Parse: AT+OTA_DATA=<UID>,<OFFSET>,<HEX> */
        p = cmd + 12;
        i = 0;
        while (*p && *p != ',' && i < (int)sizeof(uid_str) - 1) uid_str[i++] = *p++;
        uid_str[i] = '\0';
        if (*p == ',') p++;
        while (*p >= '0' && *p <= '9') p++;  /* skip offset */
        if (*p == ',') p++;
        hex_len = 0; { const char *hp = p; while (*hp && *hp != '\r' && *hp != '\n') { hex_len++; hp++; } }
        data_len = hex_len / 2;
        if (data_len > 248) data_len = 248;

        /* Build OTA_DATA payload — seq(2B) + data(960B) + crc(2B) + pad(2B).
         * total_size was already sent in PREP_CMD (0xF0); no per-chunk header needed. */
        ota_arq_buf[0] = ota_arq_seq & 0xFF;
        ota_arq_buf[1] = (ota_arq_seq >> 8) & 0xFF;
        for (i = 0; i < data_len; i++) { uint8_t b; if (hex_byte(p[i*2], p[i*2+1], &b) != 0) break; ota_arq_buf[2 + i] = b; }
        { uint16_t crc = crc16_ccitt(&ota_arq_buf[2], data_len);
          ota_arq_buf[2 + data_len] = crc & 0xFF; ota_arq_buf[2 + data_len + 1] = (crc >> 8) & 0xFF;
          ota_arq_buf[2 + data_len + 2] = 0xCC; ota_arq_buf[2 + data_len + 3] = 0xDD; }
        ota_arq_buf_len  = (uint8_t)(2 + data_len + 4);
        ota_arq_data_len = (uint8_t)data_len;

        /*=== Inline polling: send + wait for ACK ===*/
        {
            int _retry, _acked = 0;

            /* Initial send */
            gateway_send_uwb_ack(ota_dst_uid, FUNC_OTA_DATA, ota_arq_buf, ota_arq_buf_len);

            for (_retry = 0; _retry < (int)OTA_ARQ_MAX_RETRIES && !_acked; _retry++) {
                uint32_t _timeout;

                if (_retry > 0) {
                    /* Exponential backoff: 10,20,40,80...ms up to 2s.
                     * Gives UWB channel time to recover from deep fades.
                     * 20 retries × ~100ms avg ≈ 2s worst case. */
                    {
                        uint32_t _bo = OTA_ARQ_BACKOFF_BASE_MS << (uint32_t)(_retry - 1);
                        if (_bo > 2000u) _bo = 2000u;  /* cap at 2s */
                        Sleep(_bo);
                    }
                    gateway_send_uwb_ack(ota_dst_uid, FUNC_OTA_DATA, ota_arq_buf, ota_arq_buf_len);
                }

                /* ACK window: block 0 = 3000ms first try, 1000ms retries */
                if (ota_arq_seq == 0 && _retry == 0)
                    _timeout = OTA_ARQ_TIMEOUT_BLK0_MS;   /* 1000ms: staging erase ~660ms */
                else if (ota_arq_seq == 0)
                    _timeout = 500u;                       /* blk0 retry: 500ms */
                else
                    _timeout = OTA_ARQ_TIMEOUT_MS;         /* 50ms: flash write + ACK */

                {
                    uint32_t _dl = HAL_GetTick() + _timeout;
                    port_DisableEXT_IRQ();
                    dwt_rxenable(DWT_START_RX_IMMEDIATE);  /* MUST re-enter RX — EXTI may have killed it */
                    while (HAL_GetTick() < _dl && !_acked) {
                        uint32_t _st = dwt_read32bitreg(SYS_STATUS_ID);

                        if (_st & SYS_STATUS_RXFCG_BIT_MASK) {
                            uint32_t _fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
                            if (_fl >= GW_HDR_LEN && _fl <= GW_RX_MAX_FRAME_LEN) {
                                uint8_t _rb[GW_RX_MAX_FRAME_LEN]; dwt_readrxdata(_rb, _fl, 0);
                                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                                /* Diagnostic disabled for OTA speed — was printing <XX> per frame */
                                if (_rb[9] == FUNC_OTA_ACK) {
                                    uint16_t _aseq = (uint16_t)(_rb[GW_HDR_LEN]) | ((uint16_t)(_rb[GW_HDR_LEN+1]) << 8);
                                    uint8_t  _ast  = _rb[GW_HDR_LEN + 2];
                                    if (_aseq == ota_arq_seq && _ast == 0) { _acked = 1; }
                                    /* ACK rejected (wrong seq/status) — silent, ARQ will retry */
                                }
                            } else {
                                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                            }
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        }

                        if (_st & SYS_STATUS_ALL_RX_ERR) {
                            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        }

                        Sleep(1);
                    }
                    EXTI->PR1 = (1u << 12);
                    port_EnableEXT_IRQ();
                }
            }

            if (_acked) {
                ota_offset += (uint32_t)ota_arq_data_len;
                ota_arq_seq++;
                { char _out[48]; int _pos;
                  _out[0]='+'; _out[1]='O'; _out[2]='T'; _out[3]='A'; _out[4]='_'; _out[5]='P';
                  _out[6]='R'; _out[7]='O'; _out[8]='G'; _out[9]='R'; _out[10]='E'; _out[11]='S'; _out[12]='S'; _out[13]=',';
                  _pos=14; { uint16_t _u=ota_dst_uid; _out[_pos++]=gw_hex[(_u>>12)&0xF]; _out[_pos++]=gw_hex[(_u>>8)&0xF];
                  _out[_pos++]=gw_hex[(_u>>4)&0xF]; _out[_pos++]=gw_hex[_u&0xF]; }
                  _out[_pos++]=','; _pos+=fmt_dec(&_out[_pos],(int)ota_offset); _out[_pos++]='\r'; _out[_pos++]='\n'; _out[_pos]='\0';
                  test_run_info((unsigned char *)_out); }
            } else {
                /* All retries exhausted — ABORT, don't fake success.
                 * Skipping created staging gaps → gw_ota_finish GAP abort → "fake success". */
                ota_active = 0;
                test_run_info((unsigned char *)"+OTA_ERROR,ARQ,All 15 retries exhausted\r\n");
            }
            gateway_rx_flush();
        }
    }
    else if (strncmp(cmd, "AT+OTA_END=", 11) == 0)
    {
        /* AT+OTA_END=<UID> → send OTA_END via UWB 3×, then +OTA_DONE */
        uint16_t uid = parse_uid(cmd + 11);
        ota_active    = 0;
        ota_arq_state = OTA_ARQ_IDLE;

        /* Pad to 13B to keep the payload out of the FCS slot (func=byte9).
         * Send 3× with 100ms spacing — OTA_END has no ACK, must not be lost. */
        { int _r;
          for (_r = 0; _r < 3; _r++) {
            uint8_t pad[3] = {0xCC, 0xDD, 0xEE};
            gateway_send_uwb_ack(uid, FUNC_OTA_END, pad, 3);
            gateway_rx_flush();
            if (_r < 2) Sleep(100);
          }
        }

        /* Resume Master TDMA if it was paused before OTA */
        if (uid == 0x0000) {
            uint8_t start_pad[3] = {0xCC, 0xDD, 0xEE};
            gateway_send_cmd_wait_ack(uid, FUNC_START_TDOA,
                                      start_pad, 3, FUNC_START_ACK, 150, 5, 0);
        }

        {
            char out[32];
            int pos;
            out[0] = '+'; out[1] = 'O'; out[2] = 'T'; out[3] = 'A'; out[4] = '_'; out[5] = 'D';
            out[6] = 'O'; out[7] = 'N'; out[8] = 'E'; out[9] = ',';
            pos = 10;
            pos += fmt_str_n(&out[pos], (int)sizeof(out) - pos - 1, cmd + 11);
            out[pos] = '\0';
            test_run_info((unsigned char *)out);
        }
    }
    else if (strncmp(cmd, "AT+FWV", 6) == 0)
    {
        /* AT+FWV → +FWV,<type>,<uid>,<version> for gateway + all known devices */
        char out[48], ver[9];
        int pos, i;

        /* Gateway itself */
        fw_version_str(ver, FW_VERSION_U16);
        out[0] = '+'; out[1] = 'F'; out[2] = 'W'; out[3] = 'V'; out[4] = ',';
        out[5] = 'G'; out[6] = 'W'; out[7] = ',';
        out[8] = 'G'; out[9] = 'W'; out[10] = '0'; out[11] = '1'; out[12] = ',';
        pos = 13;
        pos += fmt_str(&out[pos], ver);
        out[pos] = '\0';
        test_run_info((unsigned char *)out);

        /* All known devices with version info */
        for (i = 0; i < gw_dev_count; i++)
        {
            if (gw_devs[i].fw_ver == 0) continue;  /* version not yet known */
            fw_version_str(ver, gw_devs[i].fw_ver);
            out[0] = '+'; out[1] = 'F'; out[2] = 'W'; out[3] = 'V'; out[4] = ',';
            out[5] = gw_devs[i].type; out[6] = ',';
            pos = 7;
            pos += fmt_str(&out[pos], gw_devs[i].uid);
            out[pos++] = ',';
            pos += fmt_str(&out[pos], ver);
            out[pos] = '\0';
            test_run_info((unsigned char *)out);
        }
    }
    else if (strncmp(cmd, "AT+NETWORK=", 11) == 0)
    {
        /* AT+NETWORK=<hex_mask> — set which anchors participate */
        unsigned int mask = 0;
        const char *hp = cmd + 11;
        while (*hp) {
            char c = *hp++;
            mask <<= 4;
            if (c >= '0' && c <= '9') mask |= (c - '0');
            else if (c >= 'A' && c <= 'F') mask |= (c - 'A' + 10);
            else if (c >= 'a' && c <= 'f') mask |= (c - 'a' + 10);
            else break;
        }
        {
            uint8_t payload[2]; int _r;
            payload[0] = mask & 0xFF;
            payload[1] = (mask >> 8) & 0xFF;
            /* NETWORK_CFG — send and wait for ACK */
            {
                int _r, ack_ok = 0;
                for (_r = 0; _r < 3 && !ack_ok; _r++) {
                    gateway_send_uwb_ack(0x0000, FUNC_NETWORK_CFG, payload, 2);
                    { uint32_t dl = HAL_GetTick() + (_r < 2 ? 30u : 100u);
                      port_DisableEXT_IRQ();
                      while (HAL_GetTick() < dl) {
                        uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
                        if (st & SYS_STATUS_ALL_RX_ERR) {
                            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                            Sleep(1); continue; }
                        if (st & SYS_STATUS_RXFCG_BIT_MASK) {
                            uint32_t fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
                            if (fl >= GW_HDR_LEN && fl <= GW_RX_MAX_FRAME_LEN) {
                                uint8_t rb[GW_RX_MAX_FRAME_LEN]; dwt_readrxdata(rb, fl, 0);
                                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                                if (rb[9] == FUNC_NETWORK_CFG_ACK) { ack_ok = 1; break; }
                            } else { dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK); }
                            dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        }
                        Sleep(1);
                      }
                      EXTI->PR1 = (1u << 12);
                      port_EnableEXT_IRQ();
                    }
                }
                if (ack_ok) {
                    char out[24]; int pos=0;
                    out[pos++]='+'; out[pos++]='N'; out[pos++]='E'; out[pos++]='T';
                    out[pos++]='_'; out[pos++]='O'; out[pos++]='K'; out[pos++]=',';
                    pos += fmt_hex4(&out[pos], (uint16_t)mask);
                    out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
                    test_run_info((unsigned char *)out);
                } else {
                    test_run_info((unsigned char *)"+NET_ERR\r\n");
                }
                gateway_rx_flush();  /* clean RX state after TX+ACK polling */
            }
        }
    }
    else if (strncmp(cmd, "AT+ZONE", 7) == 0)
    {
        /* AT+ZONE=<id>   — the zone the next NETWORK_START belongs to
         * AT+ZONE?        — read it back
         *
         * The zone id is the label every member of a group of anchors
         * carries.  It is what lets the tag bucket the anchors it hears by
         * zone and solve each zone on its own: the same (x,y) means
         * different things in two zones, so a position without its zone is
         * meaningless.
         *
         * The id is chosen by the host (M5 wires it to the zone dialog);
         * until then it stays DL_ZONE_ID_NONE ("not zoned") and the
         * anchors behave exactly as they did before. */
        if (cmd[7] == '?') {
            char out[24]; int pos = 0;
            out[pos++]='+'; out[pos++]='Z'; out[pos++]='O';
            out[pos++]='N'; out[pos++]='E'; out[pos++]=',';
            pos += fmt_dec(&out[pos], (int)gw_zone_id);
            out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
            test_run_info((unsigned char *)out);
        } else if (cmd[7] == '=') {
            const char *zp = cmd + 8;
            unsigned int z = 0;
            int got = 0;
            while (*zp >= '0' && *zp <= '9') { z = z * 10 + (unsigned int)(*zp++ - '0'); got = 1; }
            if (!got || z >= DL_MAX_ZONES) {
                /* DL_MAX_ZONES zones and no more: the id is what the tag
                 * buckets on, so a bounded set is what makes the bucket
                 * table a fixed size. */
                test_run_info((unsigned char *)"+ZONE_ERR,RANGE\r\n");
            } else {
                gw_zone_id = (uint8_t)z;
                { char out[24]; int pos = 0;
                  out[pos++]='+'; out[pos++]='Z'; out[pos++]='O';
                  out[pos++]='N'; out[pos++]='E'; out[pos++]=',';
                  pos += fmt_dec(&out[pos], (int)gw_zone_id);
                  out[pos++]='\r'; out[pos++]='\n'; out[pos]='\0';
                  test_run_info((unsigned char *)out); }
            }
        }
    }
    else if (strncmp(cmd, "AT+NETSTART=", 12) == 0)
    {
        /* AT+NETSTART=<root_rank>[,<r1>,<r2>,...]
         *
         * Broadcasts FUNC_NETWORK_START to all anchors.  The root rank is a
         * 16-bit value identifying the designated root anchor; anchors reply
         * with FUNC_NETWORK_ACK (0xE9) unicast to the gateway.
         *
         * The optional comma-separated list is the PARTICIPANT ROSTER (P1-1).
         * It is sent to every anchor inside the same frame, so all nodes
         * agree on the network membership, and bit N of the Root's presence
         * bitmap always refers to the same participant.  Without a roster a
         * Root can only learn its neighbours from the frames it happens to
         * hear, so a single one-way link makes network formation impossible
         * and undetectable.
         *
         * P2-12: when the host sends no roster the gateway does NOT fall back
         * to "every anchor it happens to know" any more — it refuses and
         * says why (see below).
         */
        const char *p = cmd + 12;
        unsigned int root_rank = 0;
        uint16_t roster[NET_MAX_PARTICIPANTS];
        int roster_n = 0;

        while (*p >= '0' && *p <= '9')
            root_rank = root_rank * 10 + (unsigned int)(*p++ - '0');
        if (root_rank > 0xFFFF) root_rank = 0xFFFF;

        /* --- optional explicit roster --- */
        if (*p == ',') {
            p++;
            while (*p && roster_n < (int)NET_MAX_PARTICIPANTS) {
                unsigned int r = 0;
                int got = 0;
                while (*p >= '0' && *p <= '9') { r = r * 10 + (unsigned int)(*p++ - '0'); got = 1; }
                if (got && r > 0 && r <= 0xFFFF) roster[roster_n++] = (uint16_t)r;
                if (*p == ',') p++;
                else break;
            }
        }

        {
            int i;
            /* P2-12: a roster is MANDATORY.
             *
             * The old fallback was "the Root plus every anchor the gateway
             * happens to know".  That silently put anchors into the network
             * that the operator never chose — and an anchor without a
             * coordinate contributes a (0,0) position to the TDOA solve,
             * which drags the answer towards the origin.  A network whose
             * membership is not the one that was asked for is worse than no
             * network at all, because it looks like it works.
             *
             * So: no roster → refuse, and say so. */
            if (roster_n == 0) {
                static const char no_roster[] = "+NETSTART_ERR,NOROSTER\r\n";
                test_run_info((unsigned char *)no_roster);
                gateway_rx_flush();
                return;
            }
            /* Keep our own copy so the presence mask can be decoded later */
            /* The zone's clock reference is always a member of the zone (it
             * owns slot 0), so make sure it is part of the roster even when
             * the host listed only the other participants.  The order must
             * stay identical to the order inside the frame — bit N of the
             * presence mask refers to roster[N] on every node. */
            {
                int has_root = 0;
                for (i = 0; i < roster_n; i++)
                    if (roster[i] == (uint16_t)root_rank) { has_root = 1; break; }
                if (!has_root && roster_n < (int)NET_MAX_PARTICIPANTS) {
                    for (i = roster_n; i > 0; i--) roster[i] = roster[i - 1];
                    roster[0] = (uint16_t)root_rank;
                    roster_n++;
                } else if (!has_root) {
                    /* The roster is full and the reference is not in it.
                     *
                     * The zone's clock reference has to be a MEMBER of the
                     * zone: it is the anchor whose clock the others put
                     * their slot instants on, and it is the anchor that
                     * closes their DS-TWR round trips.  A reference outside
                     * the roster would leave the zone with no time axis at
                     * all -- every member would sit outside the grid and
                     * the whole zone would go silent.
                     *
                     * Refuse rather than silently drop one of the members
                     * the operator picked. */
                    static const char no_ref[] = "+NETSTART_ERR,ROOTNOTINROSTER\r\n";
                    test_run_info((unsigned char *)no_ref);
                    gateway_rx_flush();
                    return;
                }
            }
            for (i = 0; i < roster_n; i++) gw_net_roster[i] = roster[i];
            gw_net_roster_n = roster_n;
            gw_net_root = (uint16_t)root_rank;
            gw_net_present_valid = 0;
            /* R1-4: the reference anchor's age counter starts NOW — the
             * gateway has been running for a while already, and a zero
             * here would make the root look "gone" the very next tick. */
            gw_net_root_last_ms = HAL_GetTick();
            gw_net_axis_last_ms = gw_net_root_last_ms;
            /* P0-1: a fresh network starts with no reporter at all — the
             * per-reporter presence table must not survive it. */
            gw_presence_reset();
            /* A fresh network starts with nobody on the grid.  The bitmap
             * is filled from the beacons that follow. */
            gw_net_on_grid = 0;

            /* Build NETWORK_START payload — a FIXED 43-byte payload (a
             * 53-byte frame):
             * [0-1]   root_rank        (uint16 LE)
             * [2]     flags            (bit[0]=1 force reset)
             * [3]     n_participants
             * [4]     zone_id          (DL_ZONE_ID_NONE = not zoned)
             * [5]     n_slots          (entries in the slot table)
             * [6..21] roster           (8 × uint16 LE, unused = 0xFFFF)
             * [22..37] zone slot table (8 × uint16 LE)
             * [38..42] zone_time_base  (5 bytes, 40-bit DTU)
             *
             * The offsets are taken from the protocol header instead of
             * being counted here: the header is the one place that knows
             * where every field lives, and a frame that is built from
             * offsets is immune to a field being added in the middle.
             *
             * The roster keeps the offset it had in the old variable-length
             * frame (payload byte 6), so an anchor that runs the OLD
             * firmware still reads the same members out of the new frame. */
            uint8_t payload[FUNC_NETWORK_START_MAX];
            int plen;
            int n_slots = (roster_n > (int)DL_ZONE_MAX_MEMBERS)
                        ? (int)DL_ZONE_MAX_MEMBERS : roster_n;
            memset(payload, 0, sizeof(payload));
#define GW_PAY_OFF(frame_idx) ((int)((frame_idx) - GW_HDR_LEN))
            payload[GW_PAY_OFF(DL_TS_NET_ROOT_IDX)]     = (uint8_t)(root_rank & 0xFF);
            payload[GW_PAY_OFF(DL_TS_NET_ROOT_IDX) + 1] = (uint8_t)((root_rank >> 8) & 0xFF);
            payload[GW_PAY_OFF(DL_TS_NET_FLAGS_IDX)]    = NET_FLAG_FORCE_RESET;
            payload[GW_PAY_OFF(DL_TS_NET_NPART_IDX)]    = (uint8_t)roster_n;
            payload[GW_PAY_OFF(DL_TS_NET_ZONE_IDX)]     = gw_zone_id;
            payload[GW_PAY_OFF(DL_TS_NET_NSLOT_IDX)]    = (uint8_t)n_slots;
            /* The roster region: the members the operator picked, padded to
             * NET_MAX_PARTICIPANTS so that the slot table behind it keeps a
             * fixed offset. */
            for (i = 0; i < (int)NET_MAX_PARTICIPANTS; i++) {
                int off = GW_PAY_OFF(DL_TS_NET_ROSTER_IDX) + i * 2;
                uint16_t r = (i < roster_n) ? roster[i] : 0xFFFFu;
                payload[off]     = (uint8_t)(r & 0xFF);
                payload[off + 1] = (uint8_t)((r >> 8) & 0xFF);
            }
            /* The zone slot table: entry i is the TDMA slot of roster[i].
             *
             * The old design gave slot 0 to the Root and let every anchor
             * GUESS the rest out of the neighbours it happened to hear
             * (tdma_build_table_from_neighbors).  Two anchors could end up
             * with two different tables for one grid -- and a beacon that
             * arrives late then lands in the wrong slot, which the tag
             * charges to the TDOA as a real time difference.  The gateway
             * hands the whole table out instead: one table, one zone.
             *
             * The zone's CLOCK REFERENCE is pinned to slot 0 -- always.
             * The Tag's uplink guard window is the interval right after
             * the reference's beacon, and the Tag recognises the reference
             * by (slot == 0 && level == 0).  Give the reference any other
             * slot and the Tag loses its grid origin and its report
             * window.  The remaining members take slots 1.. in roster
             * order. */
            {
                int ref_idx = -1;
                int next_slot = 1;
                for (i = 0; i < n_slots; i++) {
                    if (roster[i] == (uint16_t)root_rank) { ref_idx = i; break; }
                }
                for (i = 0; i < (int)DL_ZONE_MAX_MEMBERS; i++) {
                    int off = GW_PAY_OFF(DL_TS_NET_SLOT_TBL_IDX) + i * 2;
                    uint16_t sl;
                    if (i >= n_slots) {
                        sl = 0xFFFFu;                 /* not a member      */
                    } else if (i == ref_idx) {
                        sl = 0u;                     /* the reference     */
                    } else {
                        sl = (uint16_t)next_slot++;  /* members, in order */
                    }
                    payload[off]     = (uint8_t)(sl & 0xFF);
                    payload[off + 1] = (uint8_t)((sl >> 8) & 0xFF);
                }
            }
            /* The zone's common time origin.
             *
             * The gateway has no clock of its own in the anchors' domain —
             * every DW3000 counts from zero on power-up — so it cannot
             * invent a time base.  Until a member has published one (M3
             * gives the reference edge this job), the field stays zero and
             * the "time base valid" flag stays CLEAR, so the anchors know
             * the axis has not been established yet instead of trusting a
             * number that means nothing. */
            for (i = 0; i < 5; i++) payload[GW_PAY_OFF(DL_TS_NET_ZTBASE_IDX) + i] = 0;
            /* The zone's clock reference (M3).
             *
             * In the old design ONE anchor was the Root of the WHOLE
             * network, and its clock defined the one grid everybody shared.
             * Now every zone has its own reference: the anchor whose clock
             * the members of THIS zone place their slot instants on.  The
             * gateway passes it down, so the choice is the HOST's (the
             * host's "pick the Root" control becomes "pick the zone
             * reference"), and not the outcome of a boot-time election race
             * between anchors that may not even hear each other.
             *
             * For now the reference is the root rank the host named in
             * AT+NETSTART — the same anchor, but now it is the reference of
             * ONE zone instead of the master of the whole network. */
            payload[GW_PAY_OFF(DL_TS_NET_ZREF_IDX)]     = (uint8_t)(root_rank & 0xFF);
            payload[GW_PAY_OFF(DL_TS_NET_ZREF_IDX) + 1] = (uint8_t)((root_rank >> 8) & 0xFF);
            plen = (int)FUNC_NETWORK_START_LEN - GW_HDR_LEN;
#undef GW_PAY_OFF

            /* P0-1: ARM the broadcast instead of running it here.
             *
             * The burst used to be a blocking loop right here: 100 x 20 ms
             * of "TX one frame, poll the radio" during which the gateway
             * served neither the UART nor the tag's position reports --
             * every frame that was not a NETWORK_ACK was thrown away.
             * Now the handler only arms the state machine and returns; the
             * main loop sends the frames (one every 20 ms) and the ACKs
             * arrive through the ordinary receive path.
             *
             * P1-3: the burst must outlast the anchor-side timing -- the
             * anchor de-bounces repeated NETWORK_START for 800 ms, answers
             * with an ALOHA beacon every 500 ms and needs up to 3 s to
             * confirm its slot.  100 x 20 ms = 2 s covers all of it. */
            {
                int k;
                gw_ns.active     = 1;
                gw_ns.t0_ms      = HAL_GetTick();
                gw_ns.last_tx_ms = 0;      /* send the first one right now */
                gw_ns.plen       = (uint8_t)plen;
                gw_ns.ack_count  = 0;
                for (k = 0; k < (int)sizeof(payload); k++) gw_ns.payload[k] = payload[k];
            }
            gateway_netstart_poll();
            /* No gateway_rx_flush() here any more: the flush existed to
             * clean up after the inline ACK polling of the old blocking
             * burst.  The radio is left alone now -- the burst needs the
             * ACKs, and every other frame is wanted too. */
        }
    }
    else if (strncmp(cmd, "AT+STOP", 7) == 0)
    {
        /* Send STOP_TDOA to Master via UWB, wait for ACK */
        {
            uint8_t pad[3] = {0xCC, 0xDD, 0xEE}; int _r, ack_ok = 0;
            for (_r = 0; _r < 3 && !ack_ok; _r++) {
                gateway_send_uwb_ack(0x0000, FUNC_STOP_TDOA, pad, 3);
                { uint32_t dl = HAL_GetTick() + (_r < 2 ? 30u : 100u);
                  port_DisableEXT_IRQ();
                  while (HAL_GetTick() < dl) {
                    uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
                    if (st & SYS_STATUS_ALL_RX_ERR) {
                        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                        dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        Sleep(1); continue; }
                    if (st & SYS_STATUS_RXFCG_BIT_MASK) {
                        uint32_t fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
                        if (fl >= GW_HDR_LEN && fl <= GW_RX_MAX_FRAME_LEN) {
                            uint8_t rb[GW_RX_MAX_FRAME_LEN]; dwt_readrxdata(rb, fl, 0);
                            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                            if (rb[9] == FUNC_STOP_ACK) { ack_ok = 1; break; }
                        } else { dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK); }
                        dwt_rxenable(DWT_START_RX_IMMEDIATE);
                    }
                    Sleep(1);
                  }
                  EXTI->PR1 = (1u << 12);
                  port_EnableEXT_IRQ();
                }
            }
            if (ack_ok) {
                gw_tdoa_active = 0;
                test_run_info((unsigned char *)"+STOP_OK\r\n");
            } else {
                test_run_info((unsigned char *)"+STOP_ERR\r\n");
            }
            gateway_rx_flush();  /* clean RX state after TX+ACK polling */
        }
    }
    else if (strncmp(cmd, "AT+START", 8) == 0)
    {
        /* Send START_TDOA to Master via UWB, wait for ACK */
        {
            uint8_t pad[3] = {0xCC, 0xDD, 0xEE}; int _r, ack_ok = 0;
            for (_r = 0; _r < 3 && !ack_ok; _r++) {
                gateway_send_uwb_ack(0x0000, FUNC_START_TDOA, pad, 3);
                { uint32_t dl = HAL_GetTick() + (_r < 2 ? 30u : 100u);
                  port_DisableEXT_IRQ();
                  while (HAL_GetTick() < dl) {
                    uint32_t st = dwt_read32bitreg(SYS_STATUS_ID);
                    if (st & SYS_STATUS_ALL_RX_ERR) {
                        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
                        dwt_rxenable(DWT_START_RX_IMMEDIATE);
                        Sleep(1); continue; }
                    if (st & SYS_STATUS_RXFCG_BIT_MASK) {
                        uint32_t fl = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
                        if (fl >= GW_HDR_LEN && fl <= GW_RX_MAX_FRAME_LEN) {
                            uint8_t rb[GW_RX_MAX_FRAME_LEN]; dwt_readrxdata(rb, fl, 0);
                            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                            if (rb[9] == FUNC_START_ACK) { ack_ok = 1; break; }
                        } else { dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK); }
                        dwt_rxenable(DWT_START_RX_IMMEDIATE);
                    }
                    Sleep(1);
                  }
                  EXTI->PR1 = (1u << 12);
                  port_EnableEXT_IRQ();
                }
            }
            if (ack_ok) {
                gw_tdoa_active = 1;
                test_run_info((unsigned char *)"+START_OK\r\n");
            } else {
                test_run_info((unsigned char *)"+START_ERR\r\n");
            }
            gateway_rx_flush();  /* clean RX state after TX+ACK polling */
        }
    }
    /* Unknown command — silently ignore */
}

/*============================================================================
 * Gateway main entry — pure sniffer + AT command bridge
 *============================================================================*/
extern void reset_DWIC(void);
extern void Sleep(uint32_t ms);
extern void port_DisableEXT_IRQ(void);
extern void port_EnableEXT_IRQ(void);
extern dwt_txconfig_t txconfig_options;
#define RX_ANT_DLY 16385
#define TX_ANT_DLY 16385

/* DW3000 channel config — channel 9, 128 preamble, 6.8Mbps (matches Anchor/Tag) */
static dwt_config_t gw_config = {
    UWB_CHANNEL, DWT_PLEN_128, DWT_PAC8,
    9, 9, 1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

/* Stub implementation for linkage — the gateway changes nothing here.
 * R7 / F/G: dl_set_anchor_coord() is gone with the rank → coordinate
 * table it used to feed (a no-op stub that was called from a block that
 * had already been replaced by gw_store_coord()). */
void dl_set_beacon_interval(uint16_t ms)
{
    (void)ms;
}

int fusion_gateway(void)
{
    test_run_info((unsigned char *)"GATEWAY START\r\n");

    reset_DWIC();
    Sleep(50);

    while (!dwt_checkidlerc()) { }
    if (dwt_check_dev_id() != DWT_SUCCESS) {
        test_run_info((unsigned char *)"DEV ERR\r\n");
        return -1;
    }
    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
        test_run_info((unsigned char *)"INIT ERR\r\n");
        return -1;
    }

    /* dwt_configure() auto-calibrates the PLL itself, so the return value
     * says whether it actually locked.  It used to be ignored: a PLL that
     * never locked leaves the chip on FOSC, whose drift is far outside the
     * 20 ppm budget the slot compensation assumes, and the resulting
     * position error looks like a solver bug.  The state is reported at
     * boot so the operator can see it. */
    int cfg_err = dwt_configure(&gw_config);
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
    port_rf_switch_init();  /* Set RF switch to RX mode: PA6=RX_EN, PA7=TX_EN */

    test_run_info((unsigned char *)"CONFIG OK\r\n");

    /* R7-C: read the coordinate table back from the flash.  Without it the
     * gateway starts with an empty belief, learns every coordinate from
     * the first beacon and can therefore never see a conflict — the very
     * check that says "this anchor was moved behind the gateway's back"
     * would be blind after every power cycle. */
    gw_cfg_load();
    {
        char e[32]; int p = 0;
        char tmp[8]; int n = 0, m = 0, v = gw_cfg_count;
        e[p++]='+'; e[p++]='C'; e[p++]='F'; e[p++]='G';
        e[p++]=',';
        do { tmp[m++] = (char)('0' + (v % 10)); v /= 10; } while (v > 0 && m < 6);
        while (m > 0) e[p++] = tmp[--m];
        e[p++]='\r'; e[p++]='\n'; e[p]='\0';
        test_run_info((unsigned char *)e);
    }

    /* Heartbeat: toggle LED every second to confirm main loop is running */
    int led_state = 0;
    uint32_t loop_ctr = 0;

    /* Disable EXTI around RX start */
    port_DisableEXT_IRQ();
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
    EXTI->PR1 = (1u << 12);
    port_EnableEXT_IRQ();

    while (1) {
        uint32_t status;

        port_DisableEXT_IRQ();
        status = dwt_read32bitreg(SYS_STATUS_ID);
        if (status & SYS_STATUS_ALL_RX_ERR) {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
        }
        if (status & SYS_STATUS_RXFCG_BIT_MASK) {
            uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
            if (frame_len >= GW_HDR_LEN && frame_len <= 127) {
                uint8_t rx_buf[127];
                dwt_readrxdata(rx_buf, frame_len, 0);
                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                port_EnableEXT_IRQ();
                gateway_handle_uwb_rx(rx_buf, frame_len);
                port_DisableEXT_IRQ();
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                port_EnableEXT_IRQ();
                continue;
            } else {
                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
            }
        }
        port_EnableEXT_IRQ();

        gateway_poll_uart();
        gateway_ota_arq_poll();
        gateway_bcast_ota_poll();
        gateway_check_timeout();
        /* P0-1: the NETSTART broadcast runs here, not inside the AT
         * handler -- one frame every 20 ms, and the radio and the UART are
         * served in between. */
        gateway_netstart_poll();
        /* M5: the per-anchor link diagnostic (beacons per second). */
        gateway_link_poll();
        /* R7-C: write the coordinate table out if it changed.  This is
         * done here, and not in the radio handler, because erasing a
         * flash page takes the flash bus away for ~20 ms.  The function
         * itself skips the write while the grid is running. */
        gw_cfg_flush();

        /* Heartbeat: LED toggle every ~5s */
        if (++loop_ctr >= 5000) {
            loop_ctr = 0;
            led_state = !led_state;
            dwt_setleds(led_state ? 0x3 : 0x0);
        }

        Sleep(1);
    }
    return 0;
}

/*============================================================================
 * R7-C: the gateway's coordinate table in the flash
 *
 * STM32L412 page 63 @ 0x0801F800, 2 KB.  This is the page the project's
 * own flash map (shared/gw_ota/gw_ota.c) reserves as "Config"; the code
 * region stops below it (see DWS3000_Gateway.sct).
 *
 * WHAT IS STORED: the gateway's BELIEF about each anchor's coordinate.
 *
 * WHY: the conflict check (R7-B) compares "what the gateway believes"
 * with "what the anchor says in its own beacon".  Without a stored
 * belief the gateway starts every boot with an empty table, learns the
 * coordinate from the first beacon and can therefore NEVER see a
 * conflict — an anchor that was moved, or re-programmed, behind the
 * gateway's back would look perfectly normal.  The stored belief is
 * what makes the check work after a power cycle.
 *
 * LAYOUT (2 KB page):
 *   header, 16 bytes
 *     [0..3]   magic  AA 55 AA 55
 *     [4..5]   record count
 *     [6..7]   CRC-16/CCITT over bytes [0..5]
 *     [8..15]  reserved (0xFF)
 *   record, 16 bytes each, up to GW_MAX_DEVICES (48) of them
 *     [0..3]   uid, 4 ASCII hex digits
 *     [4]      flags: bit0 = the coordinate is valid
 *     [5..7]   reserved (0xFF)
 *     [8..9]   x, cm
 *     [10..11] y, cm
 *     [12..13] z, cm
 *     [14..15] CRC-16/CCITT over bytes [0..13]
 *
 * The page is erased and rewritten WHOLE.  A coordinate table is written
 * a handful of times in the life of a device, so there is nothing to gain
 * from wear levelling, and a whole-page write is the only way to keep the
 * "half-written page" case simple: the magic and the count carry their own
 * CRC, so a torn write is thrown away instead of being half-believed.
 * ==========================================================================*/
#define FLASH_CONFIG_ADDR   0x0801F800UL


/* A uid is exactly four hex digits.  Anything else is not stored — the
 * table is keyed by the uid, and a short one could collide with a
 * different anchor. */
static int gw_cfg_uid_ok(const char *uid)
{
    int i;
    if (!uid) return 0;
    for (i = 0; i < 4; i++) {
        if (uid[i] == '\0' || uid[i] == ' ') return 0;
    }
    return 1;
}

static int gw_cfg_find(const char *uid)
{
    int i;
    for (i = 0; i < gw_cfg_count; i++) {
        if (memcmp(gw_cfg[i].uid, uid, 4) == 0)
            return i;
    }
    return -1;
}

/* Remember the gateway's belief about one anchor.  The table is only
 * marked dirty when something really changed, so a beacon that repeats
 * the same coordinate does not cause a flash write. */
static void gw_cfg_set(const char *uid, int16_t x, int16_t y, int16_t z)
{
    int idx;

    if (!gw_cfg_uid_ok(uid)) return;

    idx = gw_cfg_find(uid);
    if (idx < 0) {
        if (gw_cfg_count >= GW_CFG_MAX_RECS) return;   /* table full */
        idx = gw_cfg_count++;
        memcpy(gw_cfg[idx].uid, uid, 4);
    }
    if (gw_cfg[idx].valid && gw_cfg[idx].x == x &&
        gw_cfg[idx].y == y && gw_cfg[idx].z == z)
        return;                       /* nothing changed */

    gw_cfg[idx].x = x;
    gw_cfg[idx].y = y;
    gw_cfg[idx].z = z;
    gw_cfg[idx].valid = 1;
    gw_cfg_dirty = 1;
}

/* Look up the stored belief.  Returns 0 when there is one. */
static int gw_cfg_lookup(const char *uid, int16_t *x, int16_t *y, int16_t *z)
{
    int idx = gw_cfg_find(uid);
    if (idx < 0) return -1;
    if (!gw_cfg[idx].valid) return -1;
    if (x) *x = gw_cfg[idx].x;
    if (y) *y = gw_cfg[idx].y;
    if (z) *z = gw_cfg[idx].z;
    return 0;
}

/* Write the table out.  The flash is erased and rewritten whole, and the
 * write is read back and compared by port_flash_write_block(). */
static int gw_cfg_save(void)
{
    uint32_t len;
    int i;

    memset(gw_cfg_buf, 0xFF, sizeof(gw_cfg_buf));

    gw_cfg_buf[0] = 0xAA; gw_cfg_buf[1] = 0x55;
    gw_cfg_buf[2] = 0xAA; gw_cfg_buf[3] = 0x55;
    gw_cfg_buf[4] = (uint8_t)(gw_cfg_count & 0xFF);
    gw_cfg_buf[5] = (uint8_t)((gw_cfg_count >> 8) & 0xFF);
    {
        uint16_t crc = port_crc16_ccitt(gw_cfg_buf, 6);
        gw_cfg_buf[6] = (uint8_t)(crc & 0xFF);
        gw_cfg_buf[7] = (uint8_t)((crc >> 8) & 0xFF);
    }

    for (i = 0; i < gw_cfg_count; i++) {
        uint8_t *r = &gw_cfg_buf[GW_CFG_HDR_SIZE + i * GW_CFG_REC_SIZE];
        uint16_t crc;
        r[0] = (uint8_t)gw_cfg[i].uid[0];
        r[1] = (uint8_t)gw_cfg[i].uid[1];
        r[2] = (uint8_t)gw_cfg[i].uid[2];
        r[3] = (uint8_t)gw_cfg[i].uid[3];
        r[4] = (uint8_t)(gw_cfg[i].valid ? 1 : 0);
        r[5] = 0xFF; r[6] = 0xFF; r[7] = 0xFF;
        r[8]  = (uint8_t)((uint16_t)gw_cfg[i].x & 0xFF);
        r[9]  = (uint8_t)(((uint16_t)gw_cfg[i].x >> 8) & 0xFF);
        r[10] = (uint8_t)((uint16_t)gw_cfg[i].y & 0xFF);
        r[11] = (uint8_t)(((uint16_t)gw_cfg[i].y >> 8) & 0xFF);
        r[12] = (uint8_t)((uint16_t)gw_cfg[i].z & 0xFF);
        r[13] = (uint8_t)(((uint16_t)gw_cfg[i].z >> 8) & 0xFF);
        crc = port_crc16_ccitt(r, 14);
        r[14] = (uint8_t)(crc & 0xFF);
        r[15] = (uint8_t)((crc >> 8) & 0xFF);
    }

    /* 16 + 16*n — always a whole number of double words. */
    len = GW_CFG_HDR_SIZE + (uint32_t)gw_cfg_count * GW_CFG_REC_SIZE;

    if (port_flash_erase_page(FLASH_CONFIG_ADDR) != 0)
        return -1;
    if (port_flash_write_block(FLASH_CONFIG_ADDR, gw_cfg_buf, len) != 0)
        return -1;

    gw_cfg_dirty = 0;
    gw_cfg_fail = 0;
    return 0;
}

/* Read the table back at boot.  A page that was never written, or that
 * was torn by a power failure, is simply an empty table — the gateway
 * then learns the coordinates from the beacons as before. */
static void gw_cfg_load(void)
{
    const uint8_t *h = (const uint8_t *)FLASH_CONFIG_ADDR;
    uint16_t crc_calc, crc_stored, count;
    int i;

    gw_cfg_count = 0;
    gw_cfg_dirty = 0;

    if (h[0] != 0xAA || h[1] != 0x55 || h[2] != 0xAA || h[3] != 0x55)
        return;                        /* never written (erased page) */

    crc_stored = (uint16_t)(h[6] | ((uint16_t)h[7] << 8));
    crc_calc   = port_crc16_ccitt(h, 6);
    if (crc_calc != crc_stored) return;    /* half-written */

    count = (uint16_t)(h[4] | ((uint16_t)h[5] << 8));
    if (count > GW_CFG_MAX_RECS) return;

    for (i = 0; i < (int)count; i++) {
        const uint8_t *r = h + GW_CFG_HDR_SIZE + i * GW_CFG_REC_SIZE;
        crc_stored = (uint16_t)(r[14] | ((uint16_t)r[15] << 8));
        crc_calc   = port_crc16_ccitt(r, 14);
        if (crc_calc != crc_stored)
            break;                     /* the rest of the table is unusable */
        memcpy(gw_cfg[gw_cfg_count].uid, r, 4);
        gw_cfg[gw_cfg_count].x = (int16_t)((uint16_t)r[8] | ((uint16_t)r[9] << 8));
        gw_cfg[gw_cfg_count].y = (int16_t)((uint16_t)r[10] | ((uint16_t)r[11] << 8));
        gw_cfg[gw_cfg_count].z = (int16_t)((uint16_t)r[12] | ((uint16_t)r[13] << 8));
        gw_cfg[gw_cfg_count].valid = (uint8_t)((r[4] & 0x01) ? 1 : 0);
        gw_cfg_count++;
    }
}

/* Write the table out, if it changed.
 *
 * The write is done from the MAIN LOOP and not from the radio handler:
 * erasing a page takes the flash bus away for ~20 ms, and the gateway
 * must keep serving the radio.  The beacon handler only sets the dirty
 * flag; the loop does the writing.
 *
 * THE NETWORK MUST BE DOWN.  The gateway serves the radio from its main
 * loop, so a 20 ms flash erase means 20 ms in which the frames that
 * arrive are lost.  While the grid is running that is not acceptable,
 * and it is not needed either: the host refuses to change a coordinate
 * while the network runs, and a belief that is only learned from the
 * beacons is learned again after the next power cycle.  The change stays
 * in RAM and is written when the network goes down.
 *
 * A failing flash is not fatal — the gateway keeps working with the
 * table in RAM — but it must not be silent, and it must not be retried
 * for ever: after three failures the gateway gives up on this change and
 * says so on the link. */
static void gw_cfg_flush(void)
{
    int i;

    if (!gw_cfg_dirty) return;

    for (i = 0; i < gw_dev_count; i++) {
        if (gw_devs[i].net_state == GW_NETSTATE_RUNNING ||
            gw_devs[i].net_state == GW_NETSTATE_STARTING)
            return;                   /* the grid is up — write later */
    }

    if (gw_cfg_save() == 0) return;

    if (gw_cfg_fail < 3u) {
        gw_cfg_fail++;
        return;                       /* try again on the next loop */
    }

    /* Three failures: stop trying, and say so. */
    gw_cfg_dirty = 0;
    {
        char e[24]; int p = 0;
        e[p++]='+'; e[p++]='C'; e[p++]='F'; e[p++]='G'; e[p++]='E';
        e[p++]='R'; e[p++]='R'; e[p++]=',';
        e[p++]='F'; e[p++]='L'; e[p++]='A'; e[p++]='S'; e[p++]='H';
        e[p++]='\r'; e[p++]='\n'; e[p]='\0';
        test_run_info((unsigned char *)e);
    }
}


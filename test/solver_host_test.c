/*! ----------------------------------------------------------------------------
 * @file    solver_host_test.c
 * @brief   Host-side test harness for the TDOA solver (shared/downlink/tdoa_solver.c)
 *
 * WHY THIS EXISTS
 * ---------------
 * The solver is pure computation — no HAL, no radio, no DW3000 — so it is the
 * ONE piece of the firmware that can be compiled AND RUN on the development
 * machine.  Everything else in this project has so far only been syntax
 * checked.  This harness is what turns "the solver should be right" into a
 * number.
 *
 * WHAT IT CHECKS
 * --------------
 * The reported symptom of this project is "the tag's position is always the
 * centroid of the anchors".  There are three plausible mechanisms:
 *
 *   (a) the anchor set is geometrically degenerate (the TDOA Jacobian is
 *       rank deficient → the least-squares step is a no-op → the solution
 *       stays exactly on its seed, and the centroid is one of the seeds);
 *   (b) the system is EXACTLY DETERMINED (2 measurements for 2 unknowns),
 *       so the residual is identically zero and cannot discriminate between
 *       the candidate seeds;
 *   (c) the measurements themselves are garbage.
 *
 * The harness reproduces all three and reports what the solver does, so the
 * fix can be written against a reproduction instead of a guess.
 *
 * BUILD (from the repository root, in WSL):
 *   gcc -std=c99 -Wall -I shared/shared_data -I shared/downlink \
 *       test/solver_host_test.c shared/downlink/tdoa_solver.c -lm -o /tmp/solver_test
 *   /tmp/solver_test
 *==========================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "downlink_protocol.h"
#include "gateway_protocol.h"
#include "tdoa_window.h"
#include "tdoa_motion.h"

#define MAXA  DL_MAX_ANCHORS

/* The solver's own conversion (mirrors tdoa_solver.c).
 * M1: it comes from shared_defines.h now — the test must not carry its
 * own copy of the number, or the test could "pass" against a constant the
 * firmware does not use. */
#define CM_PER_DTU CM_PER_DTU_F

/* The drift of a TDOA series is a RATE in cm/s (P1-3).  These two helpers
 * turn the "DTU per round" of the older test into the new form, so that
 * the numbers of the test are the ones that were checked before:
 *   DRIFT_FROM_DTU(d)        -- d DTU per round, as a rate in cm/s
 *   DRIFT_SIG_FROM_SIGMA(s,n) -- the noise of that rate, when the series
 *                                itself has a noise of s cm and the window
 *                                holds n samples */
#define DRIFT_FROM_DTU(d) \
    ((float)(d) * CM_PER_DTU_F / ((float)DL_TIMESYNC_PERIOD_MS / 1000.0f))
#define DRIFT_SIG_FROM_SIGMA(s, n) \
    (sqrtf(2.0f) * (float)(s) \
     / ((float)((n) - 1u) * ((float)DL_TIMESYNC_PERIOD_MS / 1000.0f)))

static int g_fail = 0;
static int g_checks = 0;

/* Distance in cm from the tag to an anchor. */
static float dist_cm(const dl_anchor_entry_t *a, float tx, float ty, float tz)
{
    float dx = tx - (float)a->x_cm;
    float dy = ty - (float)a->y_cm;
    float dz = tz - (float)a->z_cm;
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

/* The conditioning of the horizontal TDOA normal matrix at a given point.
 *
 * This mirrors what the solver judges internally (COND_MIN_RATIO): the
 * smallest eigenvalue's share of the trace of the 2x2 normal matrix.  It is
 * computed HERE at the TRUE tag position so that the geometry of each test
 * case can be compared independently of whether the solver accepted it. */
static float cond_ratio_at(const dl_anchor_entry_t *a, int n, float px, float py)
{
    float N00 = 0, N01 = 0, N11 = 0;
    float r0, j0, j1;
    int k;
    float dx = px - (float)a[0].x_cm, dy = py - (float)a[0].y_cm;
    r0 = sqrtf(dx * dx + dy * dy);
    if (r0 < 1.0f) r0 = 1.0f;
    j0 = dx / r0; j1 = dy / r0;

    for (k = 1; k < n; k++) {
        float ddx = px - (float)a[k].x_cm, ddy = py - (float)a[k].y_cm;
        float rk = sqrtf(ddx * ddx + ddy * ddy);
        float J0, J1;
        if (rk < 1.0f) rk = 1.0f;
        J0 = ddx / rk - j0;
        J1 = ddy / rk - j1;
        N00 += J0 * J0; N01 += J0 * J1; N11 += J1 * J1;
    }
    {
        float tr = N00 + N11;
        float det = N00 * N11 - N01 * N01;
        float disc = tr * tr - 4.0f * det;
        float lmin;
        if (disc < 0.0f) disc = 0.0f;
        lmin = 0.5f * (tr - sqrtf(disc));
        return (tr > 1e-12f) ? (lmin / tr) : 0.0f;
    }
}

/* The conditioning of the FULL 3x3 TDOA normal matrix at a given point
 * (R7-M).  This mirrors cond3_of() in the solver: the ratio between the
 * largest and the smallest pivot of the Cholesky factorisation.  It is
 * computed HERE at the TRUE tag position, so the geometry of each case can
 * be read independently of whether the solver accepted it. */
static float cond3_at(const dl_anchor_entry_t *a, int n, float px, float py, float pz)
{
    float H[3][3];
    float r0, j0, j1, j2;
    int k;
    float d1, l21, l31, d2, l32, d3, mx, mn;

    H[0][0] = H[0][1] = H[0][2] = 0;
    H[1][0] = H[1][1] = H[1][2] = 0;
    H[2][0] = H[2][1] = H[2][2] = 0;

    { float dx = px - (float)a[0].x_cm;
      float dy = py - (float)a[0].y_cm;
      float dz = pz - (float)a[0].z_cm;
      r0 = sqrtf(dx * dx + dy * dy + dz * dz);
      if (r0 < 1.0f) r0 = 1.0f;
      j0 = dx / r0; j1 = dy / r0; j2 = dz / r0; }

    for (k = 1; k < n; k++) {
        float ddx = px - (float)a[k].x_cm;
        float ddy = py - (float)a[k].y_cm;
        float ddz = pz - (float)a[k].z_cm;
        float rk = sqrtf(ddx * ddx + ddy * ddy + ddz * ddz);
        float J0, J1, J2;
        if (rk < 1.0f) rk = 1.0f;
        J0 = ddx / rk - j0;
        J1 = ddy / rk - j1;
        J2 = ddz / rk - j2;
        H[0][0] += J0 * J0; H[0][1] += J0 * J1; H[0][2] += J0 * J2;
        H[1][1] += J1 * J1; H[1][2] += J1 * J2; H[2][2] += J2 * J2;
    }
    H[1][0] = H[0][1]; H[2][0] = H[0][2]; H[2][1] = H[1][2];

    d1 = H[0][0];
    if (!(d1 > 0.0f)) return 1e30f;
    l21 = H[1][0] / d1;
    l31 = H[2][0] / d1;
    d2 = H[1][1] - l21 * l21 * d1;
    if (!(d2 > 0.0f)) return 1e30f;
    l32 = (H[2][1] - l31 * l21 * d1) / d2;
    d3 = H[2][2] - l31 * l31 * d1 - l32 * l32 * d2;
    if (!(d3 > 0.0f)) return 1e30f;

    mx = d1; if (d2 > mx) mx = d2; if (d3 > mx) mx = d3;
    mn = d1; if (d2 < mn) mn = d2; if (d3 < mn) mn = d3;
    return mx / mn;
}

/* The share of the 3x3 normal matrix that belongs to the vertical direction
 * (z_info) at a given point -- the measure the solver uses to decide
 * whether the height carried any information at all. */
static float zinfo_at(const dl_anchor_entry_t *a, int n, float px, float py, float pz)
{
    float H00 = 0, H01 = 0, H02 = 0, H11 = 0, H12 = 0, H22 = 0;
    float r0, j0, j1, j2;
    int k;
    float dx = px - (float)a[0].x_cm;
    float dy = py - (float)a[0].y_cm;
    float dz = pz - (float)a[0].z_cm;
    r0 = sqrtf(dx * dx + dy * dy + dz * dz);
    if (r0 < 1.0f) r0 = 1.0f;
    j0 = dx / r0; j1 = dy / r0; j2 = dz / r0;
    for (k = 1; k < n; k++) {
        float ddx = px - (float)a[k].x_cm;
        float ddy = py - (float)a[k].y_cm;
        float ddz = pz - (float)a[k].z_cm;
        float rk = sqrtf(ddx * ddx + ddy * ddy + ddz * ddz);
        float J0, J1, J2;
        if (rk < 1.0f) rk = 1.0f;
        J0 = ddx / rk - j0; J1 = ddy / rk - j1; J2 = ddz / rk - j2;
        H00 += J0 * J0; H01 += J0 * J1; H02 += J0 * J2;
        H11 += J1 * J1; H12 += J1 * J2; H22 += J2 * J2;
    }
    (void)H01; (void)H12;
    { float tr = H00 + H11 + H22;
      return (tr > 0.0f) ? (H22 / tr) : 0.0f; }
}

/* The Cramer-Rao bound of the HEIGHT at a given point (R7-M2 / P1-A).
 *
 * This mirrors sigma_z_of() in the solver: the observability matrix (the
 * sum of the outer products of the TDOA Jacobian rows, with the OUTLIER
 * weight only -- no noise weight) and
 *
 *       sigma_z = sigma * sqrt((H^-1)33)
 *
 * with sigma the nominal noise of one TDOA measurement.  It is computed
 * HERE at the TRUE tag position, so the geometry of each case can be read
 * independently of what the solver decided to publish.
 *
 * NOTE: the solver scales sigma with the residuals of its own fit when the
 * system has a degree of freedom to spare; this helper uses the nominal
 * noise, so the two agree exactly for an exactly determined network (four
 * anchors) and the helper is a lower bound in the noisy cases. */
static float sigma_z_at(const dl_anchor_entry_t *a, int n,
                        float px, float py, float pz)
{
    float H00 = 0, H01 = 0, H02 = 0, H11 = 0, H12 = 0, H22 = 0;
    float r0, j0, j1, j2;
    int k;
    float dx = px - (float)a[0].x_cm;
    float dy = py - (float)a[0].y_cm;
    float dz = pz - (float)a[0].z_cm;
    float det, minor;

    r0 = sqrtf(dx * dx + dy * dy + dz * dz);
    if (r0 < 1.0f) r0 = 1.0f;
    j0 = dx / r0; j1 = dy / r0; j2 = dz / r0;

    for (k = 1; k < n; k++) {
        float ddx = px - (float)a[k].x_cm;
        float ddy = py - (float)a[k].y_cm;
        float ddz = pz - (float)a[k].z_cm;
        float rk = sqrtf(ddx * ddx + ddy * ddy + ddz * ddz);
        float J0, J1, J2;
        if (rk < 1.0f) rk = 1.0f;
        J0 = ddx / rk - j0; J1 = ddy / rk - j1; J2 = ddz / rk - j2;
        H00 += J0 * J0; H01 += J0 * J1; H02 += J0 * J2;
        H11 += J1 * J1; H12 += J1 * J2; H22 += J2 * J2;
    }

    det = H00 * (H11 * H22 - H12 * H12)
        - H01 * (H01 * H22 - H12 * H02)
        + H02 * (H01 * H12 - H11 * H02);
    minor = H00 * H11 - H01 * H01;
    if (!(det > 1e-6f) || !(minor > 0.0f)) return 1e30f;
    return DL_TDOA_SIGMA_TDOA_CM * sqrtf(minor / det);
}

/* The name of a solve mode (R7-M), for the report of the harness. */
static const char *mode_name(uint8_t m)
{
    switch (m) {
        case DL_SOLVE_MODE_3D:          return "3D";
        case DL_SOLVE_MODE_2D_COPLANAR: return "2D-COPLANAR";
        case DL_SOLVE_MODE_2D_FEW:      return "2D-FEW";
        case DL_SOLVE_MODE_2D_FALLBACK: return "2D-FALLBACK";
        default:                        return "?";
    }
}

/* Build the exact TDOA set for a tag at (tx,ty,tz) and run the solver.
 *
 *   mode     : 0 = derive the TDOAs from the true tag position (perfect data)
 *              1 = replace the TDOAs by a fixed nonsense pattern
 *              2 = perfect data plus a per-anchor bias of k * bias_cm, i.e.
 *                  exactly the error the slot compensation injects when the
 *                  tag's rate estimate for the Root is off (the bias grows
 *                  with the slot index)
 *              3 = null measurements (all differences zero)
 *   bias_cm  : the size of one slot's worth of path error, in cm
 *
 * mode_out receives the DL_SOLVE_MODE_* of the branch that produced the
 * answer (R7-M); it may be NULL.  err3_out receives the 3D error (the
 * distance from the truth in all three directions) and may be NULL.
 *
 * Prints one line per case and returns the solver's return code. */
static int run_case(const char *name,
                    const dl_anchor_entry_t *anchors, int n,
                    float tx, float ty, float tz,
                    int mode, float bias_cm,
                    uint8_t *mode_out, float *err3_out)
{
    uint64_t toa[MAXA];
    dl_anchor_entry_t a[MAXA];
    float x = 0, y = 0, z = 0, rms = 0;
    uint8_t ninl = 0;
    uint8_t smode = DL_SOLVE_MODE_3D;
    float cx = 0, cy = 0, cz = 0;
    int i;

    memcpy(a, anchors, sizeof(dl_anchor_entry_t) * (size_t)n);

    for (i = 0; i < n; i++) {
        cx += (float)a[i].x_cm; cy += (float)a[i].y_cm; cz += (float)a[i].z_cm;
    }
    cx /= (float)n; cy /= (float)n; cz /= (float)n;

    toa[0] = 0;
    for (i = 1; i < n; i++) {
        if (mode == 1) {
            /* A pattern that is NOT what the geometry implies: the same
             * number for every anchor (as if every beacon had the same
             * arrival time) plus a per-anchor wobble. */
            float tdoa_cm = 40.0f * (float)i + 7.0f;
            toa[i] = (uint64_t)(int64_t)(tdoa_cm / CM_PER_DTU);
        } else if (mode == 3) {
            toa[i] = 0;                       /* null measurement */
        } else {
            float d = dist_cm(&a[i], tx, ty, tz) - dist_cm(&a[0], tx, ty, tz);
            if (mode == 2) d += bias_cm * (float)i;
            if (mode == 4) {
                /* A deterministic pseudo-random perturbation, uniform in
                 * [-bias_cm, +bias_cm].  The generator is seeded from the
                 * anchor index, so the same case always gets the same
                 * noise and the test stays reproducible. */
                uint32_t r = 1103515245u * (uint32_t)(i + 1) + 12345u;
                r = (r >> 16) & 0x7FFFu;
                d += bias_cm * (2.0f * ((float)r / 32767.0f) - 1.0f);
            }
            toa[i] = (uint64_t)(int64_t)(d / CM_PER_DTU);
        }
    }

    int ret = tdoa_solve(a, toa, (uint8_t)n, &x, &y, &z, &rms, &ninl, &smode);
    float err = sqrtf((x - tx) * (x - tx) + (y - ty) * (y - ty));
    float err3 = sqrtf(err * err + (z - tz) * (z - tz));
    float dcx = x - cx, dcy = y - cy;
    float dcen = sqrtf(dcx * dcx + dcy * dcy);

    printf("%-34s ret=%2d  pos=(%8.1f,%8.1f,%8.1f)  err=%8.1f cm  err3=%8.1f cm  rms=%7.2f cm"
           "  n_inl=%u  dist_to_centroid=%8.1f cm  cond=%.4f  cond3=%.1f  zinfo=%.4f  sigmaz=%8.1f  mode=%s",
           name, ret, x, y, z, err, err3, rms, (unsigned)ninl, dcen,
           cond_ratio_at(a, n, tx, ty), cond3_at(a, n, tx, ty, tz),
           zinfo_at(a, n, tx, ty, tz), sigma_z_at(a, n, tx, ty, tz),
           mode_name(smode));
    if (ret == 0 && dcen < 1.0f) printf("   <== IS THE CENTROID");
    printf("\n");
    if (mode_out) *mode_out = smode;
    if (err3_out) *err3_out = err3;
    return ret;
}

/* Assert that the solver does NOT return a position, or returns one that is
 * close to the truth.  A solve that is "close to the centroid" is the bug. */
static void expect(int ok, const char *what)
{
    g_checks++;
    if (!ok) { g_fail++; printf("  *** FAIL: %s\n", what); }
}

int main(void)
{
    dl_anchor_entry_t a[MAXA];

    printf("=== TDOA solver host test ===\n");
    printf("CM_PER_DTU = %.5f cm\n\n", (double)CM_PER_DTU);

    /* ── Case 1: four anchors on a square, tag inside ──────────────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2, 1000,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3, 1000, 1000,    0 };
        a[3] = (dl_anchor_entry_t){ 4,    0, 1000,    0 };
        printf("--- case 1: 4 anchors, square, tag inside, perfect data\n");
        int ret = run_case("square/inside", a, 4, 300, 400, 50, 0, 0, NULL, NULL);
        expect(ret == 0, "case 1 should solve");
    }

    /* ── Case 2: the tag AT the centroid (a legitimate fix!) ───────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2, 1000,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3, 1000, 1000,    0 };
        a[3] = (dl_anchor_entry_t){ 4,    0, 1000,    0 };
        printf("\n--- case 2: 4 anchors, tag EXACTLY at the centroid\n");
        printf("    (this is a LEGITIMATE fix — a centroid ban would break it)\n");
        int ret = run_case("square/tag-at-centroid", a, 4, 500, 500, 0, 0, 0, NULL, NULL);
        expect(ret == 0, "case 2 should solve");
    }

    /* ── Case 3: three anchors, EXACTLY determined ─────────────────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2, 1000,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3,  500,  800,    0 };
        printf("\n--- case 3: 3 anchors, exactly determined (2 TDOAs, 2 unknowns)\n");
        int ret = run_case("triangle/3-anchors", a, 3, 300, 400, 50, 0, 0, NULL, NULL);
        expect(ret == 0, "case 3 should solve");
    }

    /* ── Case 4: four anchors COLLINEAR, tag off the line ──────────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2,  500,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3, 1000,    0,    0 };
        a[3] = (dl_anchor_entry_t){ 4, 1500,    0,    0 };
        printf("\n--- case 4: 4 anchors COLLINEAR, tag off the line\n");
        run_case("collinear/tag-off-line", a, 4, 300, 400, 50, 0, 0, NULL, NULL);
    }

    /* ── Case 5: four anchors COLLINEAR, tag ON the line ───────────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2,  500,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3, 1000,    0,    0 };
        a[3] = (dl_anchor_entry_t){ 4, 1500,    0,    0 };
        printf("\n--- case 5: 4 anchors COLLINEAR, tag ON the line\n");
        printf("    (the TDOA Jacobian is rank deficient here)\n");
        run_case("collinear/tag-on-line", a, 4, 300, 0, 50, 0, 0, NULL, NULL);
    }

    /* ── Case 6: four anchors, garbage measurements ────────────────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2, 1000,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3, 1000, 1000,    0 };
        a[3] = (dl_anchor_entry_t){ 4,    0, 1000,    0 };
        printf("\n--- case 6: 4 anchors, GARBAGE measurements\n");
        run_case("square/garbage-tdoa", a, 4, 300, 400, 50, 1, 0, NULL, NULL);
    }

    /* ── Case 7: two anchors — underdetermined, must be refused ────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2, 1000,    0,    0 };
        printf("\n--- case 7: 2 anchors (underdetermined)\n");
        int ret = run_case("two-anchors", a, 2, 300, 400, 50, 0, 0, NULL, NULL);
        expect(ret != 0, "case 7 must be refused");
    }

    /* ── Case 8: six anchors in a ring, tag inside ─────────────────────── */
    {
        int i2;
        float R = 800.0f;
        for (i2 = 0; i2 < 6; i2++) {
            float ang = (float)(i2 * 60) * 3.14159265f / 180.0f;
            a[i2] = (dl_anchor_entry_t){ (uint16_t)(i2 + 1),
                       (int16_t)lrintf(R * cosf(ang)),
                       (int16_t)lrintf(R * sinf(ang)), 0 };
        }
        printf("\n--- case 8: 6 anchors in a ring, tag inside, perfect data\n");
        int ret = run_case("ring/6-anchors", a, 6, 250, -180, 40, 0, 0, NULL, NULL);
        expect(ret == 0, "case 8 should solve");
    }

    /* ── Case 9: all four anchors at the SAME position ──────────────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1, 0, 0, 0 };
        a[1] = (dl_anchor_entry_t){ 2, 0, 0, 0 };
        a[2] = (dl_anchor_entry_t){ 3, 0, 0, 0 };
        a[3] = (dl_anchor_entry_t){ 4, 0, 0, 0 };
        printf("\n--- case 9: all 4 anchors COINCIDENT (coordinates never set)\n");
        printf("    (this is what \"the anchors all sit at the origin\" looks like)\n");
        run_case("coincident/all-at-origin", a, 4, 300, 400, 50, 0, 0, NULL, NULL);
    }

    /* ── Case 10: three anchors coincident, one elsewhere ──────────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2,    0,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3,    0,    0,    0 };
        a[3] = (dl_anchor_entry_t){ 4, 1000,    0,    0 };
        printf("\n--- case 10: 3 anchors COINCIDENT + 1 elsewhere\n");
        run_case("coincident/3-at-one-point", a, 4, 300, 400, 50, 0, 0, NULL, NULL);
    }

    /* ── Case 11: perfectly good anchors, but NULL measurements ────────── */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2, 1000,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3, 1000, 1000,    0 };
        a[3] = (dl_anchor_entry_t){ 4,    0, 1000,    0 };
        printf("\n--- case 11: 4 anchors, NULL TDOAs (all differences zero)\n");
        printf("    (mathematically the only fit is the centroid — rms ~ 0)\n");
        run_case("square/null-tdoa", a, 4, 300, 400, 50, 3, 0, NULL, NULL);
    }

    /* ── Case 12/13: the slot-compensation error ─────────────────────────
     *
     * The tag removes the TDMA slot from every arrival instant:
     *     toa = rx_local - slot x 6.25 ms
     * The multiplication uses the tag's rate estimate for the Root, and a
     * rate estimate that is off by d ppm turns one slot into
     *     6.25 ms x d ppm  of path error
     * so the TDOA error grows with the SLOT INDEX: anchor k picks up
     * k x (the error of one slot).  The anchors are laid out here in slot
     * order (the host sorts them by distance to the Root by default), so
     * the error is a ramp along the array.
     *
     * 375 cm is one slot of path error at 20 ppm — the accuracy of the
     * tag's single-cycle rate estimate. */
    {
        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2, 1000,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3, 1000, 1000,    0 };
        a[3] = (dl_anchor_entry_t){ 4,    0, 1000,    0 };
        printf("\n--- case 12: slot error, 10 cm of path per slot index\n");
        run_case("slot-bias/10cm-per-slot", a, 4, 300, 400, 50, 2, 10.0f, NULL, NULL);

        printf("\n--- case 13: slot error, 375 cm of path per slot index\n");
        printf("    (one slot at 20 ppm — the tag's single-cycle rate error)\n");
        run_case("slot-bias/375cm-per-slot", a, 4, 300, 400, 50, 2, 375.0f, NULL, NULL);
    }

    /* ── Case 14: FOUR anchors at DIFFERENT heights, tag below them ─────
     *
     * R7-M: this is the deployment the user described -- the anchors hang
     * at different heights -- and it is the case the old rule threw away:
     * "if (n < 5) use_2d = 1" made the solve 2D, so the height was the
     * anchor plane (here 250 cm) instead of the measured 60 cm.
     *
     * Four anchors give three independent TDOAs for three unknowns: the
     * system is exactly determined, which is the price of the extra
     * height.  With perfect data the fit has to be exact. */
    {
        uint8_t m = 0;
        a[0] = (dl_anchor_entry_t){ 1,   0,   0, 250 };
        a[1] = (dl_anchor_entry_t){ 2, 400,   0, 200 };
        a[2] = (dl_anchor_entry_t){ 3, 400, 300, 280 };
        a[3] = (dl_anchor_entry_t){ 4,   0, 300, 220 };
        printf("\n--- case 14: 4 anchors at DIFFERENT heights, tag below\n");
        printf("    (the old rule forced this to 2D: the height was the plane)\n");
        int ret = run_case("3d/4-anchors-mixed-height", a, 4,
                           130, 80, 60, 0, 0, &m, NULL);
        expect(ret == 1, "case 14 should solve in 3D");
        expect(m == DL_SOLVE_MODE_3D, "case 14 should be a 3D solve");
    }

    /* ── Case 15: FIVE anchors at different heights ────────────────────── */
    {
        uint8_t m = 0;
        a[0] = (dl_anchor_entry_t){ 1,   0,   0, 250 };
        a[1] = (dl_anchor_entry_t){ 2, 400,   0, 200 };
        a[2] = (dl_anchor_entry_t){ 3, 400, 300, 280 };
        a[3] = (dl_anchor_entry_t){ 4,   0, 300, 220 };
        a[4] = (dl_anchor_entry_t){ 5, 200, 150, 260 };
        printf("\n--- case 15: 5 anchors at different heights, tag below\n");
        int ret = run_case("3d/5-anchors-mixed-height", a, 5,
                           130, 80, 60, 0, 0, &m, NULL);
        expect(ret == 1, "case 15 should solve in 3D");
        expect(m == DL_SOLVE_MODE_3D, "case 15 should be a 3D solve");
    }

    /* ── Case 16: COPLANAR anchors -- the height is a CONSTRAINT ────────
     *
     * Coplanar anchors cannot observe the height at all: the TDOA set of a
     * tag at z is the same as the one of a tag at 2*z_plane - z, so a 3D
     * solve would converge to one of the two mirror positions --
     * confidently, with a small residual, and wrong.  The height is
     * therefore constrained to the plane and the mode says so. */
    {
        uint8_t m = 0;
        a[0] = (dl_anchor_entry_t){ 1,   0,   0, 200 };
        a[1] = (dl_anchor_entry_t){ 2, 400,   0, 200 };
        a[2] = (dl_anchor_entry_t){ 3, 400, 300, 200 };
        a[3] = (dl_anchor_entry_t){ 4,   0, 300, 200 };
        printf("\n--- case 16: 4 COPLANAR anchors (all z = 200)\n");
        int ret = run_case("2d/coplanar", a, 4, 130, 80, 60, 0, 0, &m, NULL);
        expect(ret == 0, "case 16 should solve in the horizontal plane");
        expect(m == DL_SOLVE_MODE_2D_COPLANAR,
               "case 16 should be reported as coplanar");
    }

    /* ── Case 17: three distinct anchors -- 2D is all there is ─────────── */
    {
        uint8_t m = 0;
        a[0] = (dl_anchor_entry_t){ 1,   0,   0, 250 };
        a[1] = (dl_anchor_entry_t){ 2, 400,   0, 200 };
        a[2] = (dl_anchor_entry_t){ 3, 400, 300, 280 };
        printf("\n--- case 17: 3 anchors at different heights\n");
        printf("    (two TDOAs cannot place a tag in three dimensions)\n");
        int ret = run_case("2d/3-anchors", a, 3, 130, 80, 60, 0, 0, &m, NULL);
        expect(ret == 0, "case 17 should solve in the horizontal plane");
        expect(m == DL_SOLVE_MODE_2D_FEW,
               "case 17 should be reported as 'too few anchors'");
    }

    /* ── Case 18: nearly coplanar -- the 3D fit has to be REFUSED ────────
     *
     * The anchors are 15 cm apart in height, which is above the coplanar
     * threshold, but they stand in a ten-metre room: the vertical
     * direction of the fit is a hundred times weaker than the horizontal
     * ones, and a 3D solve would be fitting noise.  The condition gate
     * refuses it and the horizontal solve takes over -- and the mode says
     * FALLBACK, which is the one case the field has to be able to see. */
    {
        uint8_t m = 0;
        a[0] = (dl_anchor_entry_t){ 1,    0,    0, 200 };
        a[1] = (dl_anchor_entry_t){ 2, 1000,    0, 205 };
        a[2] = (dl_anchor_entry_t){ 3, 1000, 1000, 210 };
        a[3] = (dl_anchor_entry_t){ 4,    0, 1000, 215 };
        printf("\n--- case 18: 4 anchors, 15 cm of height spread in a 10 m room\n");
        int ret = run_case("3d/nearly-coplanar", a, 4, 300, 400, 60, 0, 0, &m, NULL);
        expect(ret == 0, "case 18 should still produce a position");
        expect(m == DL_SOLVE_MODE_2D_FALLBACK,
               "case 18 should fall back to the horizontal plane");
    }

    /* ── Case 19: what the change BUYS, measured ─────────────────────────
     *
     * The same five anchors, the same noise, the same tag -- once with the
     * heights the deployment has (the anchors hang at different heights)
     * and once with them flattened into one plane.  The flat run is what
     * the old code did with every network of fewer than five anchors: the
     * height was pinned to the plane of the anchors.
     *
     * The noise is the same in both runs (the generator is seeded from the
     * anchor index), so the two errors differ only in the geometry. */
    {
        float e3_3d = 0.0f, e3_flat = 0.0f;
        a[0] = (dl_anchor_entry_t){ 1,   0,   0, 250 };
        a[1] = (dl_anchor_entry_t){ 2, 400,   0, 200 };
        a[2] = (dl_anchor_entry_t){ 3, 400, 300, 280 };
        a[3] = (dl_anchor_entry_t){ 4,   0, 300, 220 };
        a[4] = (dl_anchor_entry_t){ 5, 200, 150, 260 };
        printf("\n--- case 19: the same network with and without height spread\n");
        printf("    (5 cm of TDOA noise, tag 190 cm below the anchors)\n");
        run_case("noise/3d-mixed-height", a, 5, 130, 80, 60, 4, 5.0f,
                 NULL, &e3_3d);
        a[0] = (dl_anchor_entry_t){ 1,   0,   0, 250 };
        a[1] = (dl_anchor_entry_t){ 2, 400,   0, 250 };
        a[2] = (dl_anchor_entry_t){ 3, 400, 300, 250 };
        a[3] = (dl_anchor_entry_t){ 4,   0, 300, 250 };
        a[4] = (dl_anchor_entry_t){ 5, 200, 150, 250 };
        run_case("noise/2d-flat-plane", a, 5, 130, 80, 60, 4, 5.0f,
                 NULL, &e3_flat);
        printf("    3D error %.1f cm  vs  the pinned plane %.1f cm\n",
               (double)e3_3d, (double)e3_flat);
        expect(e3_3d < e3_flat,
               "case 19: the 3D solve is closer than the pinned anchor plane");
    }

    /* ── Case 20: the height's own uncertainty decides what is PUBLISHED ──
     *
     * R7-M2 / P1-A.  The old judge (cond3, the ratio between the pivots of
     * the Cholesky factorisation) was not a measure of the height at all:
     * it is the product of the horizontal information and the VERTICAL
     * IGNORANCE, so it is LARGEST exactly where the horizontal geometry is
     * best.  It therefore refused the best positions of a network and
     * accepted the worst ones -- measured on the host simulation, the
     * four-anchor mixed-height network below lost 35 % of its accuracy
     * because of it.
     *
     * The criterion now is the Cramer-Rao bound of the height:
     *
     *       sigma_z = sigma * sqrt((H^-1)33)
     *
     * This network is a 4 x 3 m room whose four anchors hang 60 cm apart in
     * height: the height is there, but the vertical direction of the fit is
     * weak, so the height is known only to within a few tens of centimetres.
     * The 3D solve is still the better fit and its x/y are published; the
     * height is NOT published as a measurement, because its uncertainty is
     * larger than DL_TDOA_SIGMA_Z_MAX_CM. */
    {
        uint8_t m = 0;
        a[0] = (dl_anchor_entry_t){ 1,    0,   0, 200 };
        a[1] = (dl_anchor_entry_t){ 2,  400,   0, 220 };
        a[2] = (dl_anchor_entry_t){ 3,  400, 300, 180 };
        a[3] = (dl_anchor_entry_t){ 4,    0, 300, 240 };
        printf("\n--- case 20: 4 anchors 60 cm apart in height, tag below\n");
        printf("    (the height is uncertain: it is not published as a measurement)\n");
        int ret = run_case("3d/uncertain-height", a, 4, 130, 80, 60, 0, 0, &m, NULL);
        expect(m == DL_SOLVE_MODE_3D,
               "case 20 should be a 3D solve (the position is the 3D fit)");
        expect(ret == 0,
               "case 20 must NOT publish the height as a measurement");
    }

    /* ── Case 21: the same criterion on a network that DOES see the height ─
     *
     * The four anchors are 80 cm apart in height in a 4 x 3 m room: the
     * vertical direction is well observed, the height is known to a few
     * centimetres, and it is published as a measurement. */
    {
        uint8_t m = 0;
        a[0] = (dl_anchor_entry_t){ 1,    0,   0, 250 };
        a[1] = (dl_anchor_entry_t){ 2,  400,   0, 200 };
        a[2] = (dl_anchor_entry_t){ 3,  400, 300, 280 };
        a[3] = (dl_anchor_entry_t){ 4,    0, 300, 220 };
        printf("\n--- case 21: 4 anchors 80 cm apart in height, tag below\n");
        printf("    (the height is observed well enough to be published)\n");
        int ret = run_case("3d/observed-height", a, 4, 130, 80, 60, 0, 0, &m, NULL);
        expect(m == DL_SOLVE_MODE_3D, "case 21 should be a 3D solve");
        expect(ret == 1, "case 21 should publish the height");
    }

    /* ── Case 22: the state machine of the HEIGHT (R7-M3 / P0-M3) ─────
     *
     * The height is not a function of one frame: whether it is published
     * as a MEASUREMENT, a HELD one (the last measured height), a
     * REFERENCE one (the plane of the anchors) or an UNCERTAIN one (the
     * height of the fit, too poorly observed) depends on the frames
     * before it.  The transitions are hysteretic, and the mode that is
     * published is the mode of the STATE, not the mode of the solve --
     * inside the grace period a refused frame is still reported as a 3D
     * one.
     *
     * Network A (case 21): the height is observed well enough to be a
     * measurement.  Network B (case 18): the 3D fit is refused, so the
     * frame cannot measure a height -- and that frame used to publish
     * the plane of the anchors, a jump of 140 cm on a tag that did not
     * move.
     *
     * (R7-M2 / P0-A) Network B is the TEN-metre room of case 18, not the
     * four-metre one this case used before: with the cold start fixed
     * (P0-A) the 3D fit of the small room CONVERGES -- it finds the right
     * height, it is only that the height is not observable there, so the
     * frame is no longer a REFUSED one but an "uncertain height" one.
     * The refused frame is the nearly coplanar one in the big room, and
     * that is the frame the grace period is about.
     *
     * The seed is reset before every frame on purpose: the state machine
     * must not depend on the seed, and a seed carried over from the other
     * network would change the fit (and with it the mode) of the frame. */
    {
        dl_anchor_entry_t good[MAXA], bad[MAXA], flat[MAXA];
        dl_tdoa_seed_t seed = { 0.0f, 0.0f, 0.0f, 0u };
        dl_tdoa_track_t track;
        dl_tdoa_result_t res;
        uint64_t toa_good[MAXA], toa_bad[MAXA], toa_flat[MAXA];
        float z_meas = 0.0f;
        int i, ret;

        good[0] = (dl_anchor_entry_t){ 1,    0,   0, 250 };
        good[1] = (dl_anchor_entry_t){ 2,  400,   0, 200 };
        good[2] = (dl_anchor_entry_t){ 3,  400, 300, 280 };
        good[3] = (dl_anchor_entry_t){ 4,    0, 300, 220 };
        bad[0]  = (dl_anchor_entry_t){ 1,    0,    0, 215 };
        bad[1]  = (dl_anchor_entry_t){ 2, 1000,    0, 200 };
        bad[2]  = (dl_anchor_entry_t){ 3, 1000, 1000, 200 };
        bad[3]  = (dl_anchor_entry_t){ 4,    0, 1000, 200 };
        flat[0] = (dl_anchor_entry_t){ 1,    0,   0, 200 };
        flat[1] = (dl_anchor_entry_t){ 2,  400,   0, 200 };
        flat[2] = (dl_anchor_entry_t){ 3,  400, 300, 200 };
        flat[3] = (dl_anchor_entry_t){ 4,    0, 300, 200 };

        for (i = 0; i < 4; i++) {
            float d;
            d = dist_cm(&good[i], 130, 80, 60) - dist_cm(&good[0], 130, 80, 60);
            toa_good[i] = (uint64_t)(int64_t)(d / CM_PER_DTU);
            d = dist_cm(&bad[i], 300, 400, 60) - dist_cm(&bad[0], 300, 400, 60);
            toa_bad[i] = (uint64_t)(int64_t)(d / CM_PER_DTU);
            d = dist_cm(&flat[i], 130, 80, 60) - dist_cm(&flat[0], 130, 80, 60);
            toa_flat[i] = (uint64_t)(int64_t)(d / CM_PER_DTU);
        }

        printf("\n--- case 22: the state machine of the height\n");

        memset(&track, 0, sizeof(track));
        memset(&res, 0, sizeof(res));
        memset(&seed, 0, sizeof(seed));

        /* frame 1: the height is measured, and it is published at once */
        memset(&seed, 0, sizeof(seed));
        ret = tdoa_solve_tracked(good, toa_good, 4, &seed, NULL, &track, &res);
        printf("    frame 1: mode=%s raw=%s z=%.1f z_valid=%u z_held=%u\n",
               mode_name(res.mode), mode_name(res.raw_mode),
               (double)res.z_cm, (unsigned)res.z_valid, (unsigned)res.z_held);
        expect(ret >= 0, "case 22: the first frame should solve");
        expect(res.mode == DL_SOLVE_MODE_3D && res.z_valid == 1
               && res.z_held == 0,
               "case 22: the first measured height is published at once");
        z_meas = res.z_cm;

        /* frame 2: the 3D fit is refused -- the height is HELD, and the
         * mode stays 3D (the grace period) */
        memset(&seed, 0, sizeof(seed));
        ret = tdoa_solve_tracked(bad, toa_bad, 4, &seed, NULL, &track, &res);
        printf("    frame 2: mode=%s raw=%s z=%.1f z_valid=%u z_held=%u grace=%u\n",
               mode_name(res.mode), mode_name(res.raw_mode),
               (double)res.z_cm, (unsigned)res.z_valid, (unsigned)res.z_held,
               (unsigned)res.grace);
        expect(res.raw_mode == DL_SOLVE_MODE_2D_FALLBACK,
               "case 22: the frame is a refused 3D fit");
        expect(res.mode == DL_SOLVE_MODE_3D && res.grace == 1,
               "case 22: the mode stays 3D inside the grace period");
        expect(res.z_held == 1 && res.z_valid == 0
               && fabsf(res.z_cm - z_meas) < 0.01f,
               "case 22: the refused frame keeps the measured height");

        /* the state leaves MEASURED only after DL_TDOA_Z_EXIT_FRAMES */
        for (i = 1; i < (int)DL_TDOA_Z_EXIT_FRAMES - 1; i++) {
            memset(&seed, 0, sizeof(seed));
        ret = tdoa_solve_tracked(bad, toa_bad, 4, &seed, NULL, &track, &res);
            expect(ret >= 0, "case 22: the refused frames should solve");
        }
        expect(track.state == DL_TDOA_ZSTATE_MEASURED,
               "case 22: the state is still MEASURED before the exit count");
        printf("    after %u bad frames: state=%u (MEASURED=%u)\n",
               (unsigned)(DL_TDOA_Z_EXIT_FRAMES - 2u),
               (unsigned)track.state, (unsigned)DL_TDOA_ZSTATE_MEASURED);

        /* the frame that crosses the count: the raw mode is reported */
        memset(&seed, 0, sizeof(seed));
        ret = tdoa_solve_tracked(bad, toa_bad, 4, &seed, NULL, &track, &res);
        printf("    frame %u: mode=%s raw=%s z=%.1f z_held=%u grace=%u\n",
               (unsigned)DL_TDOA_Z_EXIT_FRAMES, mode_name(res.mode),
               mode_name(res.raw_mode), (double)res.z_cm,
               (unsigned)res.z_held, (unsigned)res.grace);
        expect(track.state == DL_TDOA_ZSTATE_DEGRADED,
               "case 22: the state leaves MEASURED after the exit count");
        expect(res.mode == DL_SOLVE_MODE_2D_FALLBACK && res.grace == 0,
               "case 22: outside the grace the raw mode is reported");
        expect(res.z_held == 1 && fabsf(res.z_cm - z_meas) < 0.01f,
               "case 22: the height is still held after the state left");

        /* one good frame is not a confirmation ... */
        memset(&seed, 0, sizeof(seed));
        ret = tdoa_solve_tracked(good, toa_good, 4, &seed, NULL, &track, &res);
        expect(ret >= 0, "case 22: the good frame should solve");
        expect(res.z_valid == 0 && res.z_held == 1,
               "case 22: one good frame does not bring the height back");

        /* ... the second one is */
        memset(&seed, 0, sizeof(seed));
        ret = tdoa_solve_tracked(good, toa_good, 4, &seed, NULL, &track, &res);
        expect(ret >= 0, "case 22: the good frame should solve");
        expect(res.z_valid == 1 && res.z_held == 0,
               "case 22: the second good frame measures the height again");
        expect(track.state == DL_TDOA_ZSTATE_MEASURED,
               "case 22: the state is MEASURED again");

        /* no height was ever measured: the plane of the anchors is the
         * honest answer, and it is flagged as a reference */
        memset(&track, 0, sizeof(track));
        memset(&seed, 0, sizeof(seed));
        ret = tdoa_solve_tracked(flat, toa_flat, 4, &seed, NULL, &track, &res);
        printf("    fresh track, coplanar network: z=%.1f z_reference=%u\n",
               (double)res.z_cm, (unsigned)res.z_reference);
        expect(res.z_reference == 1 && res.z_valid == 0
               && fabsf(res.z_cm - 200.0f) < 0.01f,
               "case 22: with no measured height the plane is the reference");
    }

    /* ── Case 23: the TDOA window's gate must not lock itself out ─────
     *
     * The gate throws away the samples that miss the prediction of the
     * next one -- that is its job.  But when the tag changes its motion
     * the window's drift estimate goes stale, the prediction goes wrong,
     * and then EVERY following sample misses it too: the gate locks
     * itself out, the window freezes on an old series, and the reported
     * position is the place where the tag was seconds ago.
     *
     * Two guards prevent that (R7-M4 / P0-M4):
     *   - the drift estimate FOLLOWS the rejected sample, and
     *   - after DL_TDOA_REJ_STREAK_MAX rejections in a row the sample
     *     goes into the window ANYWAY.
     *
     * Before the fix the second guard did not exist and the moving
     * scenarios lost the tag completely (176 cm of error in the
     * simulator, and the position frozen several seconds behind). */
    {
        dl_tdoa_window_t w;
        int r1, r2, n0;
        int32_t inc0;

        printf("\n--- case 23: the TDOA window's 3-sigma gate must not lock out\n");

        dl_tdoa_win_clear(&w);
        dl_tdoa_win_push(&w, 1000, 0u);
        dl_tdoa_win_push(&w, 1010, 50u);
        dl_tdoa_win_push(&w, 1020, 100u);
        inc0 = w.inc;
        expect(w.inc == 10,
               "case 23: the window's drift should be 10 DTU");

        /* a jump of 10000 DTU: the gate has to reject it ... */
        r1 = dl_tdoa_win_push(&w, 11020, 150u);
        expect(r1 == 0, "case 23: the gate must reject a jumping sample");
        expect(w.rej == 1, "case 23: the rejected sample must be counted");
        expect(w.rej_streak == 1, "case 23: one rejection in a row");
        expect(w.inc != inc0,
               "case 23: the drift must follow the rejected sample");

        /* ... but the second rejection in a row ends the lock-out */
        n0 = (int)w.n;
        r2 = dl_tdoa_win_push(&w, 12000, 200u);
        expect(r2 == 1,
               "case 23: the gate must give up after the streak limit");
        expect((int)w.n == n0 + 1,
               "case 23: the forced sample must enter the window");
        expect(w.rej_streak == 0,
               "case 23: the streak must be cleared after the forced sample");

        /* a normal sample is accepted and clears the counter */
        expect(dl_tdoa_win_push(&w,
                (int64_t)w.hist[(w.head + DL_TDOA_WIN_N - 1u) % DL_TDOA_WIN_N]
                + (int64_t)w.inc, 250u) == 1,
                "case 23: a normal sample must be accepted");
        expect(w.rej_streak == 0,
               "case 23: an accepted sample must clear the streak");

        /* the weight's clamps are still the firmware's ones (and the
         * function is used here so that the compiler does not warn) */
        expect(fabsf(dl_tdoa_win_weight(0.0f) - 1.0f) < 1e-6f,
               "case 23: an unknown noise must give the neutral weight");
        expect(fabsf(dl_tdoa_win_weight(1.0f) - 1.0f / 9.0f) < 1e-6f,
               "case 23: the noise floor must clamp the weight");
        expect(fabsf(dl_tdoa_win_weight(1000.0f) - 1.0f / 10000.0f) < 1e-9f,
               "case 23: the noise ceiling must clamp the weight");

        /* and clear() wipes everything */
        dl_tdoa_win_clear(&w);
        expect(w.rej_streak == 0 && w.rej == 0 && w.n == 0,
               "case 23: clear() must reset the window");
    }

    /* ── Case 24: the ABSOLUTE RESIDUAL GATE (R7-M2 / P0-B) ─────────────
     *
     * A 3D candidate whose residual is metres is the aftermath of a failed
     * iteration, whatever its geometry says.  Such a candidate must be
     * thrown away BEFORE the gain test compares it with the horizontal
     * reference: a gain test that compares a residual of 113 cm with a
     * residual of 168 cm is comparing two failures.
     *
     * The network is four anchors on the ground plus two raised ones, so a
     * 3D fit is possible at all.  The measurements carry a growing
     * per-anchor bias (bias * i), which is what a drifting clock or a
     * wrong calibration looks like.
     *
     * At bias = 64 cm the 3D candidate comes out with a residual of
     * ~113 cm -- and it WOULD have won the gain test
     * (113^2 <= 0.6 * 168^2 + 0.25), so only the absolute gate stops it.
     * The gate is therefore before the gain test, and the test below
     * checks exactly that. */
    {
        dl_tdoa_seed_t seed;
        dl_tdoa_track_t track;
        dl_tdoa_result_t res;
        uint64_t toa[MAXA];
        float r3, r2;
        int i, ret;

        printf("\n--- case 24: the absolute residual gate refuses the 3D candidate\n");

        a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
        a[1] = (dl_anchor_entry_t){ 2, 1200,    0,    0 };
        a[2] = (dl_anchor_entry_t){ 3, 1200, 1200,    0 };
        a[3] = (dl_anchor_entry_t){ 4,    0, 1200,    0 };
        a[4] = (dl_anchor_entry_t){ 5,  600,  600, 800 };
        a[5] = (dl_anchor_entry_t){ 6,  300,  900, 400 };

        toa[0] = 0;   /* the reference anchor: its own delay is the origin */
        for (i = 1; i < 6; i++)
        {
            float d = dist_cm(&a[i], 500, 500, 30) - dist_cm(&a[0], 500, 500, 30);
            d += 64.0f * (float)i;
            toa[i] = (uint64_t)(int64_t)(d / CM_PER_DTU);
        }
        memset(&seed, 0, sizeof(seed));
        memset(&track, 0, sizeof(track));
        memset(&res, 0, sizeof(res));
        ret = tdoa_solve_tracked(a, toa, 6, &seed, NULL, &track, &res);
        printf("    biased: ret=%d mode=%s rej3=%u rej3rms=%.2f rms=%.2f\n",
               ret, mode_name(res.mode), (unsigned)res.rej3,
               (double)res.rej3_rms_cm, (double)res.rms_cm);

        expect(ret == 0,
               "case 24: the frame is still published (by the horizontal candidate)");
        expect(res.rej3 == DL_TDOA_REJ_RMS,
               "case 24: the 3D candidate must be refused by the residual gate");
        expect(res.rej3_rms_cm > DL_TDOA_RMS_ABS_MAX_CM,
               "case 24: the refused 3D candidate must be over the absolute gate");
        expect(res.mode == DL_SOLVE_MODE_2D_FALLBACK,
               "case 24: the published mode must be the horizontal fallback");

        /* the refused candidate would have WON the gain test -- so the
         * gate, not the gain test, is what stopped it */
        r3 = res.rej3_rms_cm;
        r2 = res.rms_cm;
        expect((r3 * r3) <= (DL_TDOA_3D_GAIN_SQ * r2 * r2 + 0.25f),
               "case 24: the refused 3D candidate would have won the gain test");

        /* the same network WITHOUT the bias: the 3D candidate fits, it is
         * published, and nothing is refused */
        for (i = 1; i < 6; i++)
        {
            float d = dist_cm(&a[i], 500, 500, 30) - dist_cm(&a[0], 500, 500, 30);
            toa[i] = (uint64_t)(int64_t)(d / CM_PER_DTU);
        }
        memset(&seed, 0, sizeof(seed));
        memset(&track, 0, sizeof(track));
        memset(&res, 0, sizeof(res));
        ret = tdoa_solve_tracked(a, toa, 6, &seed, NULL, &track, &res);
        printf("    clean:  ret=%d mode=%s rej3=%u rej3rms=%.2f rms=%.2f\n",
               ret, mode_name(res.mode), (unsigned)res.rej3,
               (double)res.rej3_rms_cm, (double)res.rms_cm);

        expect(res.rej3 == DL_TDOA_REJ_NONE,
               "case 24: a good 3D fit must not be refused");
        expect(res.mode == DL_SOLVE_MODE_3D,
               "case 24: a good 3D fit must be published as 3D");
        expect(res.rms_cm <= DL_TDOA_RMS_ABS_MAX_CM,
               "case 24: a good 3D fit must be under the absolute gate");
    }

    /* ── case 25: the COLD START (R7-M2 / P0-A + P1-B) ─────────────────
     *
     * The first frame of a zone has no previous solution: the solve starts
     * at the centroid of the anchors, which can be ten metres away from the
     * tag.  With a FIXED step limit of 30 cm and twelve iterations the
     * iteration could travel 3.6 m at most, so it stopped in the middle of
     * the room and published a position that was hundreds of centimetres
     * off -- with a residual that passed every gate.
     *
     * The fix (P0-A): the trust region GROWS with the step that was actually
     * taken (up to DL_TDOA_TRUST_MAX_CM), the iteration budget went from 12
     * to 24, and the horizontal branch got the same step limit as the 3D one
     * (P1-B).
     *
     * The acceptance: eight anchors on a 7 m grid, a tag somewhere in a
     * 7 x 7 grid of points, NO seed at all -- and the first frame has to
     * land within 50 cm. */
    {
        dl_anchor_entry_t net[8];
        uint64_t toa[8];
        int i, j, k;
        int n_ok = 0, n_refused = 0;
        float sum = 0.0f, worst = 0.0f;
        float far_err = -1.0f;      /* the far corner (2100, 2100) */

        net[0] = (dl_anchor_entry_t){ 1,    0,    0, 200 };
        net[1] = (dl_anchor_entry_t){ 2,  700,    0, 200 };
        net[2] = (dl_anchor_entry_t){ 3, 1400,    0, 200 };
        net[3] = (dl_anchor_entry_t){ 4,    0,  700, 200 };
        net[4] = (dl_anchor_entry_t){ 5,  700,  700, 200 };
        net[5] = (dl_anchor_entry_t){ 6, 1400,  700, 200 };
        net[6] = (dl_anchor_entry_t){ 7,    0, 1400, 200 };
        net[7] = (dl_anchor_entry_t){ 8,  700, 1400, 200 };

        for (j = 0; j < 7; j++)
        {
            for (i = 0; i < 7; i++)
            {
                float tx = (float)i * 350.0f;
                float ty = (float)j * 350.0f;
                float x = 0.0f, y = 0.0f, z = 0.0f, rms = 0.0f;
                uint8_t ninl = 0, mode = 0;
                float err;
                int ret;

                toa[0] = 0;   /* the reference anchor: its delay is the origin */
                for (k = 1; k < 8; k++)
                {
                    float d = dist_cm(&net[k], tx, ty, 100.0f)
                            - dist_cm(&net[0], tx, ty, 100.0f);
                    toa[k] = (uint64_t)(int64_t)(d / CM_PER_DTU);
                }

                /* NO seed at all: this is the very first frame of a zone. */
                ret = tdoa_solve_seeded_w(net, toa, 8, NULL, NULL,
                                          &x, &y, &z, &rms, &ninl, &mode);
                if (ret < 0)
                {
                    n_refused++;
                    continue;
                }
                err = sqrtf((x - tx) * (x - tx) + (y - ty) * (y - ty));
                n_ok++;
                sum += err;
                if (err > worst) worst = err;
                if (i == 6 && j == 6) far_err = err;
            }
        }

        printf("\n--- case 25: the cold start (8 anchors, 7 x 7 grid, no seed)\n"
               "    solved %d / refused %d   mean xy err %.1f cm   worst %.1f cm"
               "   far corner %.1f cm\n",
               n_ok, n_refused,
               (n_ok > 0) ? sum / (float)n_ok : 0.0f,
               (double)worst, (double)far_err);

        expect(n_ok >= 47,
               "case 25: the cold start must solve at least 47 of the 49 points");
        expect(n_refused <= 2,
               "case 25: the cold start must not refuse more than 2 points");
        expect(far_err >= 0.0f && far_err < 50.0f,
               "case 25: the far corner of the grid must be within 50 cm");
        expect((n_ok > 0) && (sum / (float)n_ok) < 50.0f,
               "case 25: the mean error of the cold start must be under 50 cm");
        expect(worst < 60.0f,
               "case 25: the worst point of the cold start must be under 60 cm");
    }

    /* ── case 26: the MOTION ESTIMATOR (R7-M2 / P0-M1) ──────────────────
     *
     * The TDOA the solver is given is the MEAN of a window of eight rounds,
     * so it describes the tag as it was a while ago.  The window carries
     * the drift of every TDOA series -- as a RATE in cm/s, measured over
     * the time that really passed (P1-3) -- and the drift of a difference
     * of paths is a linear equation in the velocity of the tag:
     *
     *     d(TDOA_k)/dt = (û_k − û_ref) · v
     *
     * so the velocity can be fitted -- and then the position moved forward
     * to the present.
     *
     * The check here is on the FIT, with an exactly known velocity: the
     * estimator has to find the velocity it was given, and it has to
     * REFUSE to find one where there is nothing to find (a tag that stands
     * still, a network with too few anchors, a window with too few
     * samples).  A refusal is as important as an estimate: a noise that
     * moves the position is worse than a stale position. */
    {
        dl_anchor_entry_t net[5];
        float ax[5], ay[5], az[5];
        float dr[5];                          /* the drift, cm/s         */
        float ds[5];                          /* the noise of the drift   */
        uint8_t wn[5];
        dl_motion_t mv;
        float tx = 200.0f, ty = 150.0f, tz = 60.0f;
        float vx = 250.0f, vy = 60.0f;
        int k;
        int ok;

        net[0] = (dl_anchor_entry_t){ 1,    0,    0, 200 };
        net[1] = (dl_anchor_entry_t){ 2,  400,    0, 220 };
        net[2] = (dl_anchor_entry_t){ 3,  400,  300, 180 };
        net[3] = (dl_anchor_entry_t){ 4,    0,  300, 240 };
        net[4] = (dl_anchor_entry_t){ 5,  200,  150, 260 };

        for (k = 0; k < 5; k++) {
            ax[k] = (float)net[k].x_cm;
            ay[k] = (float)net[k].y_cm;
            az[k] = (float)net[k].z_cm;
            /* the noise of the drift of a window of eight samples whose
             * series has a noise of 5 cm */
            ds[k] = DRIFT_SIG_FROM_SIGMA(5.0f, 8u);
            wn[k] = 8u;                       /* a full window           */
            dr[k] = 0.0f;
        }
        /* the exact drift of every TDOA series, in cm/s */
        for (k = 1; k < 5; k++) {
            float dxr = tx - ax[0], dyr = ty - ay[0], dzr = tz - az[0];
            float dxk = tx - ax[k], dyk = ty - ay[k], dzk = tz - az[k];
            float lr = sqrtf(dxr * dxr + dyr * dyr + dzr * dzr);
            float lk = sqrtf(dxk * dxk + dyk * dyk + dzk * dzk);
            if (lr > 1.0f) { dxr /= lr; dyr /= lr; }
            if (lk > 1.0f) { dxk /= lk; dyk /= lk; }
            dr[k] = (dxk - dxr) * vx + (dyk - dyr) * vy;
        }

        printf("\n--- case 26: the motion estimator (P0-M1)\n");

        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, tz, 1, &mv, NULL, NULL);
        printf("    moving tag:  ok=%d  v=(%.1f, %.1f) cm/s  speed=%.1f"
               "  resid=%.2f cm/s  sigma=%.1f cm/s  n_used=%u\n",
               ok, (double)mv.vx_cm_s, (double)mv.vy_cm_s,
               (double)mv.speed_cm_s, (double)mv.resid_cm_s,
               (double)mv.sigma_spd, (unsigned)mv.n_used);
        expect(ok == 1, "case 26: a moving tag must give a velocity");
        /* The drift is a rate in cm/s now (P1-3): it is not truncated to a
         * whole number of DTU per round any more, so an exact fit has to
         * be an exact fit. */
        expect(fabsf(mv.vx_cm_s - vx) < 1.0f,
               "case 26: the x velocity must be recovered (250 cm/s)");
        expect(fabsf(mv.vy_cm_s - vy) < 1.0f,
               "case 26: the y velocity must be recovered (60 cm/s)");
        expect(mv.n_used == 4u,
               "case 26: four anchors besides the reference must be used");
        expect(mv.resid_cm_s < 1.0f,
               "case 26: an exact fit must have no residual left");
        /* P3-12: a good fit carries NO rejection reason -- the reason
         * field must be cleared, or a good frame would inherit the reason
         * of the last bad one. */
        expect(mv.reject == DL_POS2_REJECT_NONE,
               "case 26: a good fit must carry no rejection reason");

        /* the age of a measurement: the distance between its epoch and
         * now -- not "half a window" */
        expect(fabsf(dl_motion_age_since(1000.0f, 1175u) - 175.0f) < 0.01f,
               "case 26: the age is the distance to the epoch (175 ms)");
        expect(dl_motion_age_since(1000.0f, 900u) == 0.0f,
               "case 26: a measurement from the future is not old at all");

        /* a tag that stands still: there is nothing to find, and what the
         * fit returns is noise -- it must be refused */
        for (k = 0; k < 5; k++) dr[k] = 0.0f;
        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, tz, 1, &mv, NULL, NULL);
        printf("    standing tag: ok=%d\n", ok);
        expect(ok == 0,
               "case 26: a standing tag must NOT give a velocity");

        /* a slow drift (9 cm/s) is inside the noise of the drift: it must
         * be refused as well */
        for (k = 1; k < 5; k++) dr[k] = DRIFT_FROM_DTU(1);
        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, tz, 1, &mv, NULL, NULL);
        printf("    slow drift:   ok=%d\n", ok);
        expect(ok == 0,
               "case 26: a drift inside the noise must NOT give a velocity");

        /* too few anchors: three cannot fit two components with any
         * redundancy */
        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 3, tx, ty, tz, 1, &mv, NULL, NULL);
        expect(ok == 0,
               "case 26: three anchors must NOT give a velocity");

        /* a window that is not full has no trustworthy drift */
        for (k = 0; k < 5; k++) wn[k] = 2u;
        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, tz, 1, &mv, NULL, NULL);
        expect(ok == 0,
               "case 26: a window of two samples must NOT give a velocity");

        /* ── case 26b: the boundaries of the fit (P0-M1 review) ────────
         *
         * The four refusals below are the ones the review asked for: a
         * speed no robot reaches, a residual that says the model does not
         * describe the data, a geometry that cannot separate the two
         * components of the velocity, and a fit that is nothing but noise.
         *
         * The fifth check is the opposite one: a fit that a PLAIN residual
         * would refuse but that the WEIGHTED residual accepts, because
         * only one noisy anchor is out of line and the quiet ones agree.
         * A plain residual would let that one anchor veto the whole fit. */

        /* From here on the windows are full again: a window that is not
         * full has no trustworthy drift, and the fit would be refused
         * before it was even made. */
        for (k = 0; k < 5; k++) wn[k] = 8u;

        /* (0) the boundary of the equation count (P2-3): the reference
         * carries no equation, so four anchors give three equations --
         * enough -- and three anchors give two -- not enough. */
        for (k = 0; k < 5; k++) { dr[k] = 0.0f; }
        for (k = 1; k < 5; k++) {
            float dxr = tx - ax[0], dyr = ty - ay[0], dzr = tz - az[0];
            float dxk = tx - ax[k], dyk = ty - ay[k], dzk = tz - az[k];
            float lr = sqrtf(dxr * dxr + dyr * dyr + dzr * dzr);
            float lk = sqrtf(dxk * dxk + dyk * dyk + dzk * dzk);
            if (lr > 1.0f) { dxr /= lr; dyr /= lr; }
            if (lk > 1.0f) { dxk /= lk; dyk /= lk; }
            dr[k] = (dxk - dxr) * vx + (dyk - dyr) * vy;
        }
        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 4, tx, ty, tz, 1, &mv, NULL, NULL);
        expect(ok == 1,
               "case 26b: four anchors (three equations) must give a velocity");
        expect(mv.n_used == 3u,
               "case 26b: the reference carries no equation");
        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 3, tx, ty, tz, 1, &mv, NULL, NULL);
        expect(ok == 0,
               "case 26b: three anchors (two equations) must NOT give a velocity");

        /* (1) a speed that no robot reaches: the fit is REFUSED, not
         * scaled down.  Scaling it down would still drag the position by
         * (ceiling x lag) = 175 cm towards a place the tag never was.
         *
         * 4000 DTU per round is 37500 cm/s -- an absurd drift that no
         * robot on a warehouse floor produces. */
        for (k = 1; k < 5; k++) dr[k] = DRIFT_FROM_DTU(4000);
        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, tz, 1, &mv, NULL, NULL);
        printf("    absurd speed: ok=%d overflow=%u speed=%.0f cm/s\n",
               ok, (unsigned)mv.overflow, (double)mv.speed_cm_s);
        expect(ok == 0,
               "case 26b: a speed above the ceiling must NOT give a velocity");
        expect(mv.overflow == 1u,
               "case 26b: an absurd speed must be reported as an overflow");
        expect(mv.speed_cm_s > DL_MOTION_MAX_SPEED_CMS,
               "case 26b: the refused speed must still be reported");
        /* P3-12: the reason has to be the SPEED CAP here -- and it is the
         * LAST check, so a fit that was refused for the residual is NOT
         * reported as a speed problem. */
        expect(mv.reject == DL_POS2_REJECT_SPEED_CAP,
               "case 26b: an absurd speed must be reported as SPEED_CAP");

        /* (2) a residual that the model cannot explain.  The two anchors
         * are pulled apart in opposite directions, which no single
         * velocity can satisfy at the same time. */
        for (k = 0; k < 5; k++) wn[k] = 8u;
        for (k = 1; k < 5; k++) {
            float dxr = tx - ax[0], dyr = ty - ay[0], dzr = tz - az[0];
            float dxk = tx - ax[k], dyk = ty - ay[k], dzk = tz - az[k];
            float lr = sqrtf(dxr * dxr + dyr * dyr + dzr * dzr);
            float lk = sqrtf(dxk * dxk + dyk * dyk + dzk * dzk);
            if (lr > 1.0f) { dxr /= lr; dyr /= lr; }
            if (lk > 1.0f) { dxk /= lk; dyk /= lk; }
            dr[k] = (dxk - dxr) * vx + (dyk - dyr) * vy;
        }
        dr[1] += DRIFT_FROM_DTU(16);   /* the two are pulled apart  */
        dr[2] -= DRIFT_FROM_DTU(16);   /* by about 150 cm/s each   */
        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, tz, 1, &mv, NULL, NULL);
        printf("    bad residual: ok=%d resid=%.1f cm/s reject=%u speed=%.0f cm/s\n",
               ok, (double)mv.resid_cm_s, (unsigned)mv.reject,
               (double)mv.speed_cm_s);
        expect(ok == 0,
               "case 26b: a residual over the limit must NOT give a velocity");
        /* P3-12: the refusal has to say WHICH refusal it was.  This one is
         * the residual: the speed is well under the ceiling, so the
         * SPEED_CAPPED flag must NOT be raised -- an operator that sees
         * SPEED_CAPPED would go looking for a robot that moves too fast,
         * while the truth is that the fit fell apart. */
        expect(mv.reject == DL_POS2_REJECT_RESIDUAL,
               "case 26b: a residual over the limit must be reported as RESIDUAL");
        expect(mv.overflow == 0u,
               "case 26b: a residual refusal must NOT be reported as a speed overflow");

        /* (3) a geometry that cannot tell the two components apart: the
         * anchors are on one line with the tag, so the directions are
         * parallel and the determinant collapses. */
        {
            float lax[4], lay[4], laz[4];
            float ldr[4];
            float lds[4];
            uint8_t lwn[4];
            lax[0] =   0.0f; lay[0] = 0.0f; laz[0] = 0.0f;
            lax[1] = 100.0f; lay[1] = 0.0f; laz[1] = 0.0f;
            lax[2] = 200.0f; lay[2] = 0.0f; laz[2] = 0.0f;
            lax[3] = 300.0f; lay[3] = 0.0f; laz[3] = 0.0f;
            for (k = 0; k < 4; k++) {
                ldr[k] = DRIFT_FROM_DTU(40);
                lds[k] = DRIFT_SIG_FROM_SIGMA(5.0f, 8u);
                lwn[k] = 8u;
            }
            ok = dl_motion_estimate(lax, lay, laz, ldr, lds, lwn, 4,
                                    150.0f, 0.0f, 60.0f, 1, &mv, NULL, NULL);
            printf("    degenerate geometry: ok=%d reject=%u\n",
                   ok, (unsigned)mv.reject);
            expect(ok == 0,
                   "case 26b: a one-dimensional geometry must NOT give a velocity");
            /* P3-12: a geometry that cannot separate the components is
             * the GEOMETRY reason, not a residual or a speed problem. */
            expect(mv.reject == DL_POS2_REJECT_GEOM,
                   "case 26b: a degenerate geometry must be reported as GEOM");
        }

        /* (4) the significance of the fit: a standing tag gives a
         * velocity that is pure noise, and the noise level has to be
         * reported so that the caller can see WHY the fit was refused. */
        for (k = 1; k < 5; k++) dr[k] = 0.0f;
        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, tz, 1, &mv, NULL, NULL);
        expect(ok == 0,
               "case 26b: a standing tag must NOT give a velocity");
        expect(mv.sigma_spd > 0.0f,
               "case 26b: the speed that the noise alone gives must be reported");
        expect(mv.n_used == 4u,
               "case 26b: the equations that went into the fit must be counted");
        /* P3-12: a fit that is refused because the velocity is not
         * SIGNIFICANT has its own reason -- it is neither a bad geometry
         * nor a fast robot. */
        expect(mv.reject == DL_POS2_REJECT_NOT_SIGNIFICANT,
               "case 26b: a standing tag must be reported as NOT_SIGNIFICANT");
        expect(mv.overflow == 0u,
               "case 26b: a standing tag must NOT be reported as a speed overflow");

        /* (5) the WEIGHTED residual: one noisy anchor (sigma = 40 cm) is
         * out of line by 200 cm/s, the three quiet ones (sigma = 5 cm) are
         * exact.  A plain sum of squares would be 100 cm/s and would
         * throw the fit away; the weighted residual is 15 cm/s and the
         * fit is good. */
        {
            float nds[5];
            for (k = 1; k < 5; k++) {
                float dxr = tx - ax[0], dyr = ty - ay[0], dzr = tz - az[0];
                float dxk = tx - ax[k], dyk = ty - ay[k], dzk = tz - az[k];
                float lr = sqrtf(dxr * dxr + dyr * dyr + dzr * dzr);
                float lk = sqrtf(dxk * dxk + dyk * dyk + dzk * dzk);
                if (lr > 1.0f) { dxr /= lr; dyr /= lr; }
                if (lk > 1.0f) { dxk /= lk; dyk /= lk; }
                dr[k] = (dxk - dxr) * vx + (dyk - dyr) * vy;
            }
            dr[4] += DRIFT_FROM_DTU(43);   /* about 200 cm/s out of line */
            for (k = 0; k < 5; k++) nds[k] = DRIFT_SIG_FROM_SIGMA(5.0f, 8u);
            nds[4] = DRIFT_SIG_FROM_SIGMA(40.0f, 8u);  /* a noisy anchor */
            ok = dl_motion_estimate(ax, ay, az, dr, nds, wn, 5, tx, ty, tz, 1, &mv, NULL, NULL);
            printf("    one noisy anchor: ok=%d resid=%.1f cm/s"
                   "  v=(%.1f, %.1f) cm/s\n",
                   ok, (double)mv.resid_cm_s,
                   (double)mv.vx_cm_s, (double)mv.vy_cm_s);
            expect(ok == 1,
                   "case 26b: one noisy anchor must NOT veto the whole fit");
            expect(mv.resid_cm_s < DL_MOTION_MAX_RESID_CMS,
                   "case 26b: the weighted residual must stay under the limit");
            expect(fabsf(mv.vx_cm_s - vx) < 30.0f,
                   "case 26b: the x velocity must survive the noisy anchor");
            expect(fabsf(mv.vy_cm_s - vy) < 30.0f,
                   "case 26b: the y velocity must survive the noisy anchor");
        }
    }

    /* ── case 27: ONE EPOCH (P1-4) and the horizontal direction (P2-1) ──
     *
     * The anchors of one frame do NOT all measure the same instant: their
     * windows hold different rounds (a missed round, a sample the 3-sigma
     * gate rejected, an anchor that came online late), so their TDOAs
     * describe DIFFERENT positions of the tag -- 100 ms of mismatch is
     * 25 cm of equivalent TDOA error at 2.5 m/s, as big as the noise.
     *
     * The correction that brings a TDOA onto the common epoch is the
     * projection of the VELOCITY onto the direction of that TDOA:
     *
     *     TDOA_k(t_common) = mean_k + (û_k − û_ref) · v · (t_common − t_k)
     *
     * and it must NOT be the anchor's own drift: the drift also carries
     * everything else that makes that series move (a TX delay that
     * drifts, a multipath that wanders), and extrapolating that wander
     * was measured to make one scenario 40 % worse.
     *
     * P2-1: when the height is not a measurement of this frame (it was
     * held, or it is the plane of the anchors), the directions û must be
     * taken HORIZONTALLY -- a stale height must not tilt them. */
    {
        dl_anchor_entry_t net[5];
        float ax[5], ay[5], az[5];
        float dr[5], ds[5];
        uint8_t wn[5];
        float ux[5], uy[5];
        dl_motion_t mv, mv2;
        float tx = 200.0f, ty = 150.0f, tz = 60.0f;
        float vx = 250.0f, vy = 60.0f;
        int k, ok;

        net[0] = (dl_anchor_entry_t){ 1,    0,    0, 200 };
        net[1] = (dl_anchor_entry_t){ 2,  400,    0, 220 };
        net[2] = (dl_anchor_entry_t){ 3,  400,  300, 180 };
        net[3] = (dl_anchor_entry_t){ 4,    0,  300, 240 };
        net[4] = (dl_anchor_entry_t){ 5,  200,  150, 260 };

        for (k = 0; k < 5; k++) {
            ax[k] = (float)net[k].x_cm;
            ay[k] = (float)net[k].y_cm;
            az[k] = (float)net[k].z_cm;
            ds[k] = DRIFT_SIG_FROM_SIGMA(5.0f, 8u);
            wn[k] = 8u;
            dr[k] = 0.0f;
        }
        for (k = 1; k < 5; k++) {
            float dxr = tx - ax[0], dyr = ty - ay[0], dzr = tz - az[0];
            float dxk = tx - ax[k], dyk = ty - ay[k], dzk = tz - az[k];
            float lr = sqrtf(dxr * dxr + dyr * dyr + dzr * dzr);
            float lk = sqrtf(dxk * dxk + dyk * dyk + dzk * dzk);
            if (lr > 1.0f) { dxr /= lr; dyr /= lr; }
            if (lk > 1.0f) { dxk /= lk; dyk /= lk; }
            dr[k] = (dxk - dxr) * vx + (dyk - dyr) * vy;
        }

        printf("\n--- case 27: one epoch (P1-4) and the horizontal direction (P2-1)\n");

        ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, tz,
                                 1, &mv, ux, uy);
        expect(ok == 1, "case 27: the fit must give a velocity");

        /* (1) an anchor that is 100 ms behind the common epoch is moved
         * onto it by exactly the projection of the velocity. */
        {
            float ep_late = 1000.0f, ep_common = 1100.0f;
            float mean_dtu = 500.0f;
            float aligned = dl_motion_align_dtu(mean_dtu, ux[2], uy[2],
                                                 ux[0], uy[0],
                                                 mv.vx_cm_s, mv.vy_cm_s,
                                                 ep_late, ep_common);
            float want_cm = ((ux[2] - ux[0]) * mv.vx_cm_s +
                              (uy[2] - uy[0]) * mv.vy_cm_s) * 0.1f;
            float got_cm  = (aligned - mean_dtu) * CM_PER_DTU_F;
            printf("    a lagging anchor moves by %.2f cm (the projection"
                   " says %.2f cm)\n", (double)got_cm, (double)want_cm);
            expect(fabsf(got_cm - want_cm) < 0.5f,
                   "case 27: the lagging anchor must be moved onto the"
                   " common epoch by the projection of the velocity");
        }

        /* (2) an anchor that is already on the common epoch is not moved. */
        {
            float aligned = dl_motion_align_dtu(500.0f, ux[2], uy[2],
                                                 ux[0], uy[0],
                                                 mv.vx_cm_s, mv.vy_cm_s,
                                                 1000.0f, 1000.0f);
            expect(fabsf(aligned - 500.0f) < 1e-3f,
                   "case 27: an anchor on the common epoch must not be moved");
        }

        /* (3) P2-1: with a height that is NOT a measurement, the fit must
         * not depend on the height at all.  The review asks for the
         * velocity DIRECTION to move by less than 2° between the two
         * heights ("锚点平面高" and the true z); in the horizontal mode the
         * height does not enter at all, so the difference is exactly 0. */
        {
            float v_hi, vy_hi, v_lo, vy_lo;
            float ang_hi, ang_lo, dang;
            ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, 260.0f,
                                     0, &mv, NULL, NULL);
            v_hi = mv.vx_cm_s; vy_hi = mv.vy_cm_s;
            expect(ok == 1,
                   "case 27: the horizontal fit must give a velocity");
            ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, 60.0f,
                                     0, &mv2, NULL, NULL);
            v_lo = mv2.vx_cm_s; vy_lo = mv2.vy_cm_s;
            printf("    with a stale height: v=(%.2f, %.2f) / (%.2f, %.2f)\n",
                   (double)v_hi, (double)vy_hi,
                   (double)v_lo, (double)vy_lo);
            expect(fabsf(v_lo - v_hi) < 1e-3f && fabsf(vy_lo - vy_hi) < 1e-3f,
                   "case 27: a height that is not a measurement must NOT"
                   " change the fit");
            expect(mv.used_3d == 0u && mv2.used_3d == 0u,
                   "case 27: the horizontal fit must say that it used no 3D");
            ang_hi = atan2f(vy_hi, v_hi) * 57.29578f;
            ang_lo = atan2f(vy_lo, v_lo) * 57.29578f;
            dang = fabsf(ang_hi - ang_lo);
            printf("    the direction moves by %.3f° between the two"
                   " heights (the review asks for < 2°)\n", (double)dang);
            expect(dang < 2.0f,
                   "case 27: the velocity direction must not depend on a"
                   " height that is not a measurement (< 2°)");
        }

        /* (4) the guard: in 3D the stale height DOES change the fit -- so
         * that (3) is a real difference and not a coincidence.  And in 3D
         * with the TRUE height the fit recovers the truth exactly. */
        {
            float v3_hi, v3_lo, vy3_lo;
            float ang_true, ang_stale, dang;
            ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, 260.0f,
                                     1, &mv, NULL, NULL);
            v3_hi = mv.vx_cm_s;
            ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, 60.0f,
                                     1, &mv2, NULL, NULL);
            v3_lo = mv2.vx_cm_s; vy3_lo = mv2.vy_cm_s;
            printf("    in 3D the stale height moves vx by %.2f cm/s\n",
                   (double)(v3_hi - v3_lo));
            expect(fabsf(v3_hi - v3_lo) > 0.5f,
                   "case 27: in 3D a stale height must change the fit"
                   " (otherwise (3) proves nothing)");
            expect(mv.used_3d == 1u,
                   "case 27: the 3D fit must say that it used 3D");
            /* the true height: the direction has to be the true one */
            ang_true = atan2f(vy, vx) * 57.29578f;
            ang_stale = atan2f(vy3_lo, v3_lo) * 57.29578f;
            dang = fabsf(ang_true - ang_stale);
            printf("    with the true height the direction is off by"
                   " %.3f°\n", (double)dang);
            expect(dang < 2.0f,
                   "case 27: with a MEASURED height the velocity direction"
                   " must be the true one (< 2°)");
        }

        /* (5) an anchor that is exactly BELOW the tag has no direction in
         * the horizontal mode (its horizontal distance is zero) -- it must
         * be dropped, not fed to the fit as a direction of zero. */
        {
            uint8_t n3d = 0u, nhor = 0u;
            ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, 200.0f, 150.0f,
                                     60.0f, 1, &mv, NULL, NULL);
            n3d = mv.n_used;
            ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, 200.0f, 150.0f,
                                     60.0f, 0, &mv, NULL, NULL);
            nhor = mv.n_used;
            printf("    an anchor below the tag: %u equations in 3D,"
                   " %u in the horizontal mode\n",
                   (unsigned)n3d, (unsigned)nhor);
            expect(ok == 1 && nhor == n3d - 1u,
                   "case 27: an anchor without a direction must be dropped"
                   " from the fit");
        }
    }

    /* ── case 28: a report may only be read as far as it REACHES ────────
     *
     * The report has grown three times (22 -> 24 -> 26 -> 32 bytes) and the
     * LAST TWO bytes of a received frame are the FCS slot (the DW3210's
     * IEEE 802.15.4 CRC-16 lands there).  In the 24-byte format the
     * absorber sat at [22-23] -- the very byte the zone lives in -- so a
     * 23/24-byte frame carried a RANDOM zone, and a random zone is read
     * in the WRONG coordinate system.  The motion
     * fields are only read out of a FULL 32-byte frame: a shorter one is
     * missing the tail of the age, and the age would be read as a random
     * large number.
     *
     * These are the rules the gateway obeys, so they live in the header
     * and are tested HERE (the gateway itself cannot be compiled on the
     * host -- it pulls in the HAL). */
    {
        uint8_t  f[DL_POS_REPORT_LEN];
        uint16_t i;

        for (i = 0u; i < (uint16_t)DL_POS_REPORT_LEN; i++) {
            f[i] = 0x00u;
        }
        f[DL_POS_ZONE_IDX]         = 7u;
        f[DL_POS_FLAGS2_IDX]       = 0x35u;
        f[DL_POS_VX_IDX]           = (uint8_t)(0x85u);        /* -123 */
        f[DL_POS_VX_IDX + 1]       = (uint8_t)(0xFFu);
        f[DL_POS_VY_IDX]           = (uint8_t)(0xC8u);        /*  456 */
        f[DL_POS_VY_IDX + 1]       = (uint8_t)(0x01u);
        f[DL_POS_AGE_MS_IDX]       = (uint8_t)(0x15u);        /*  789 */
        f[DL_POS_AGE_MS_IDX + 1]   = (uint8_t)(0x03u);
        f[DL_POS_TAIL_PAD_IDX]     = 0xCCu;
        f[DL_POS_TAIL_PAD_IDX + 1] = 0xDDu;

        /* the full frame carries everything */
        expect(dl_pos_frame_zone(f, DL_POS_REPORT_LEN) == 7u,
               "case 28: the full frame must carry its zone");
        expect(dl_pos_frame_has_motion(DL_POS_REPORT_LEN) == 1,
               "case 28: the full frame must carry the motion");
        expect(dl_pos_frame_flags2(f, DL_POS_REPORT_LEN) == 0x35u,
               "case 28: the full frame must carry the second flag byte");
        expect(dl_pos_frame_vx(f, DL_POS_REPORT_LEN) == (int16_t)-123,
               "case 28: the full frame must carry vx");
        expect(dl_pos_frame_vy(f, DL_POS_REPORT_LEN) == (int16_t)456,
               "case 28: the full frame must carry vy");
        expect(dl_pos_frame_age_ms(f, DL_POS_REPORT_LEN) == 789u,
               "case 28: the full frame must carry the age");

        /* the 26-byte format carries the zone (its absorber was at
         * [24-25]) but no motion at all */
        expect(dl_pos_frame_zone(f, DL_POS_MIN_ZONE_LEN) == 7u,
               "case 28: a 26-byte frame must still carry its zone");
        expect(dl_pos_frame_has_motion(DL_POS_MIN_ZONE_LEN) == 0,
               "case 28: a 26-byte frame must NOT carry the motion");
        expect(dl_pos_frame_flags2(f, DL_POS_MIN_ZONE_LEN) == 0u,
               "case 28: a 26-byte frame must not report a flag byte");
        expect(dl_pos_frame_vx(f, DL_POS_MIN_ZONE_LEN) == 0,
               "case 28: a 26-byte frame must not report a velocity");
        expect(dl_pos_frame_age_ms(f, DL_POS_MIN_ZONE_LEN) == 0u,
               "case 28: a 26-byte frame must not report an age");

        /* the 23/24-byte formats: the zone byte IS in the FCS slot -- it
         * must not be believed */
        f[DL_POS_ZONE_IDX] = 3u;   /* what the FCS-slot byte may read */
        expect(dl_pos_frame_zone(f, 24u) == DL_ZONE_ID_NONE,
               "case 28: a 24-byte frame must not be believed about the zone");
        expect(dl_pos_frame_zone(f, 23u) == DL_ZONE_ID_NONE,
               "case 28: a 23-byte frame must not be believed about the zone");
        expect(dl_pos_frame_has_motion(24u) == 0,
               "case 28: a 24-byte frame must NOT carry the motion");
        expect(dl_pos_frame_age_ms(f, 24u) == 0u,
               "case 28: a 24-byte frame must not report an age");
        printf("    a 23/24-byte frame: the zone reads 'none', the motion"
               " reads zero (those bytes are the FCS slot)\n");
    }

    /* ── case 29: WHICH FORMAT is this report? (P3) ────────────────────
     *
     * The report has grown three times and a tag that runs an old firmware
     * still sends the old layout.  The OFFSETS are the same in every
     * layout, but the MEANING of the tail is not -- so a consumer cannot
     * tell the layouts apart by looking at the fields, and it must be
     * told.  The version is two bits in the second flag byte (bit 7~6):
     *
     *   0  LEGACY   the old 26-byte report: no motion fields at all
     *   1  CURRENT  the 32-byte report of today
     *   2, 3        RESERVED -- a consumer must refuse to interpret them
     *
     * A frame too short to carry the version is LEGACY by definition (that
     * is what the old firmware sends), and the frame says which layout it
     * is, so the gateway can pass it on and the host can refuse a version
     * it does not know. */
    {
        uint8_t  f[DL_POS_REPORT_LEN];
        uint8_t  content = 0x35u;   /* the motion flags + the reject reason */
        uint16_t i;

        for (i = 0u; i < (uint16_t)DL_POS_REPORT_LEN; i++) {
            f[i] = 0x00u;
        }
        /* what the tag writes: the content masked off, the version in */
        f[DL_POS_FLAGS2_IDX] = (uint8_t)((content & DL_POS2_FLAG_CONTENT_MASK) |
                          (uint8_t)(DL_POS2_FORMAT_CURRENT << DL_POS2_FLAG_FORMAT_SHIFT));

        expect(dl_pos_frame_format(f, DL_POS_REPORT_LEN) == DL_POS2_FORMAT_CURRENT,
               "case 29: a full frame must say it is the current format");
        expect((f[DL_POS_FLAGS2_IDX] & DL_POS2_FLAG_CONTENT_MASK) == content,
               "case 29: the content bits must survive the version");
        expect((f[DL_POS_FLAGS2_IDX] & ~DL_POS2_FLAG_CONTENT_MASK) ==
               (uint8_t)(DL_POS2_FORMAT_CURRENT << DL_POS2_FLAG_FORMAT_SHIFT),
               "case 29: the version must sit above the content bits");

        /* a short frame is the old format by definition */
        expect(dl_pos_frame_format(f, DL_POS_MIN_ZONE_LEN) == DL_POS2_FORMAT_LEGACY,
               "case 29: a 26-byte frame must be the old format");
        expect(dl_pos_frame_format(f, 24u) == DL_POS2_FORMAT_LEGACY,
               "case 29: a 24-byte frame must be the old format");

        /* a reserved version is read as it is -- the consumer decides */
        f[DL_POS_FLAGS2_IDX] = (uint8_t)((content & DL_POS2_FLAG_CONTENT_MASK) |
                          (uint8_t)(2u << DL_POS2_FLAG_FORMAT_SHIFT));
        expect(dl_pos_frame_format(f, DL_POS_REPORT_LEN) == 2u,
               "case 29: a reserved version must be reported as it is");
        f[DL_POS_FLAGS2_IDX] = (uint8_t)((content & DL_POS2_FLAG_CONTENT_MASK) |
                          (uint8_t)(3u << DL_POS2_FLAG_FORMAT_SHIFT));
        expect(dl_pos_frame_format(f, DL_POS_REPORT_LEN) == 3u,
               "case 29: the other reserved version must be reported as it is");

        /* a stray content bit must not be able to change the version */
        f[DL_POS_FLAGS2_IDX] = (uint8_t)(0xFFu &
                          (DL_POS2_FLAG_CONTENT_MASK |
                           (DL_POS2_FORMAT_CURRENT << DL_POS2_FLAG_FORMAT_SHIFT)));
        expect(dl_pos_frame_format(f, DL_POS_REPORT_LEN) == DL_POS2_FORMAT_CURRENT,
               "case 29: the content must not be able to change the version");

        printf("    the version rides in flags2 bit7~6: LEGACY=0 / CURRENT=1,"
               " the reserved ones are passed through\n");
    }

    /* ── case 30: 防御性加固与帧头约定（P2-6 / P2-8 / P3-11） ───────────
     *
     * Three things that are easy to break and hard to see:
     *
     *   P2-6  the value written into a 16-bit field is CLAMPED, never
     *         wrapped -- a bare cast turns 40000 cm/s into -25536 cm/s, a
     *         NEGATIVE speed that the host would use to move the tag
     *         BACKWARDS.  The clamp lives in the protocol header, so the
     *         tag, the gateway and this test share ONE definition.
     *   P2-8  a REFUSED fit still says how fast it wanted to go: the
     *         magnitude is recorded before any gate can refuse the fit.
     *         Without it the operator cannot tell "the tag is quick" from
     *         "the fit fell apart".
     *   P3-11 the position report rides on the gateway's frame header, and
     *         every offset in the protocol is counted from the FIRST byte
     *         of the frame -- so the two headers must have the same length.
     *         The firmware checks that at compile time; the check below
     *         fails HERE as well. */
    {
        /* P3-11: the compile-time assertion (a length mismatch is a
         * compile error, not a runtime surprise). */
        typedef char dl_pos_hdr_len_check_here[(DL_POS_HDR_LEN == GW_HDR_LEN) ? 1 : -1];

        expect(DL_POS_HDR_LEN == 10u,
               "case 30: the position report's header is 10 bytes");
        expect(DL_POS_HDR_LEN == GW_HDR_LEN,
               "case 30: the report's header and the gateway's header have "
               "the same length");

        /* P2-6: the clamp. */
        expect(dl_pos_i16(40000.0f) == 32767,
               "case 30: an int16 is clamped at the top, not wrapped");
        expect(dl_pos_i16(-40000.0f) == -32768,
               "case 30: an int16 is clamped at the bottom, not wrapped");
        expect(dl_pos_i16(1234.0f) == 1234,
               "case 30: a value that fits is left alone");
        expect(dl_pos_i16(NAN) == 0,
               "case 30: a NaN becomes 0");
        expect(dl_pos_u16(-5.0f) == 0,
               "case 30: a negative age becomes 0");
        expect(dl_pos_u16(70000.0f) == 65535,
               "case 30: an age is clamped at the top");
        expect(dl_pos_u16(175.0f) == 175,
               "case 30: an age that fits is left alone");
        /* the wrap that the clamp prevents -- shown here so that the
         * difference is a NUMBER and not a claim */
        expect((int16_t)40000 != (int16_t)dl_pos_i16(40000.0f),
               "case 30: the bare cast really does wrap (the clamp is not "
               "a no-op)");

        /* P2-8: a refused fit still reports its magnitude.  A drift that
         * says "30000 cm/s" is refused by the ceiling, but the number is
         * recorded -- and the reason says WHY it was refused. */
        {
            float ax[5], ay[5], az[5], dr[5], ds[5];
            uint8_t wn[5];
            dl_motion_t mv;
            int k;
            int ok;
            float tx = 130.0f, ty = 80.0f, tz = 60.0f;

            for (k = 0; k < 5; k++) {
                ax[k] = 0.0f;
                ay[k] = 0.0f;
                az[k] = 0.0f;
            }
            ax[1] = 400.0f; ay[1] = 0.0f;  az[1] = 220.0f;
            ax[2] = 400.0f; ay[2] = 300.0f; az[2] = 180.0f;
            ax[3] = 0.0f;  ay[3] = 300.0f; az[3] = 240.0f;
            ax[4] = 200.0f; ay[4] = 150.0f; az[4] = 200.0f;
            for (k = 0; k < 5; k++) {
                ds[k] = DRIFT_SIG_FROM_SIGMA(5.0f, 8u);
                wn[k] = 8u;
                dr[k] = 0.0f;
            }
            /* a tag that goes 30000 cm/s: the ceiling refuses the fit */
            for (k = 1; k < 5; k++) {
                float dxr = tx - ax[0], dyr = ty - ay[0], dzr = tz - az[0];
                float dxk = tx - ax[k], dyk = ty - ay[k], dzk = tz - az[k];
                float lr = sqrtf(dxr * dxr + dyr * dyr + dzr * dzr);
                float lk = sqrtf(dxk * dxk + dyk * dyk + dzk * dzk);
                if (lr > 1.0f) { dxr /= lr; dyr /= lr; dzr /= lr; }
                if (lk > 1.0f) { dxk /= lk; dyk /= lk; dzk /= lk; }
                dr[k] = (dxk - dxr) * 30000.0f + (dyk - dyr) * 0.0f;
            }
            ok = dl_motion_estimate(ax, ay, az, dr, ds, wn, 5, tx, ty, tz, 1,
                                    &mv, NULL, NULL);
            printf("    refused fit: ok=%d  speed=%.1f cm/s  reject=%u\n",
                   ok, (double)mv.speed_cm_s, (unsigned)mv.reject);
            expect(ok == 0,
                   "case 30: a fit over the ceiling must be refused");
            expect(mv.reject == DL_POS2_REJECT_SPEED_CAP,
                   "case 30: the refusal must say WHY it was refused");
            expect(mv.speed_cm_s > 1000.0f,
                   "case 30: a refused fit still reports its magnitude");
        }

        printf("    the clamp lives in the protocol header; a refused fit "
               "still reports its magnitude\n");
    }

    printf("\n=== %d checks, %d failed ===\n", g_checks, g_fail);    return (g_fail == 0) ? 0 : 1;
}

/*! ----------------------------------------------------------------------------
 * @file    tdoa_window_host_test.c
 * @brief   Host-side test for the TDOA window and the noise-weighted solve (R3)
 *
 * WHY THIS EXISTS
 * ---------------
 * The TDOA window (shared/shared_data/tdoa_window.h) decides two things that
 * the position depends on directly:
 *
 *   - the MEAN it hands to the solver, and
 *   - the NOISE (sigma) it measures, which becomes the weight of the
 *     measurement in the weighted solve.
 *
 * Both are pure arithmetic -- no HAL, no radio -- so they can be RUN here.
 * The arithmetic is easy to get subtly wrong (a ring buffer that walks its
 * indices off by one shows up as a sigma that is wrong by a factor of two,
 * which shows up in the field as a position that is quietly worse).
 *
 * WHAT IT CHECKS
 * --------------
 *   1  a constant series averages to itself and has no noise
 *   2  a LINEARLY DRIFTING series (a moving tag) has no noise either -- the
 *      drift is the tag's motion, not the link's
 *   3  white noise of a known size is measured to the right size
 *   4  an outlier is rejected by the 3-sigma gate and does not move the mean
 *   5  the window really SLIDES: the oldest sample leaves when the window is
 *      full
 *   6  the weight is 1/sigma^2, clamped at both ends
 *   7  the weighted solve pulls a broken anchor down, and the unweighted
 *      solve is unchanged by the new entry point
 *
 * BUILD (from the repository root, in WSL):
 *   gcc -std=c99 -Wall -I shared/shared_data -I shared/downlink \
 *       test/tdoa_window_host_test.c shared/downlink/tdoa_solver.c -lm \
 *       -o /tmp/tdoa_window_test
 *   /tmp/tdoa_window_test
 *==========================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "downlink_protocol.h"
#include "tdoa_window.h"

#define MAXA DL_MAX_ANCHORS

static int g_fail  = 0;
static int g_checks = 0;

static void expect(int ok, const char *what)
{
    g_checks++;
    if (!ok) {
        g_fail++;
        printf("  *** FAIL: %s\n", what);
    } else {
        printf("  ok: %s\n", what);
    }
}

/* A deterministic pseudo-random source: the test must give the same number
 * on every machine and every run. */
static uint32_t g_lcg = 123456789u;
static uint32_t lcg_next(void)
{
    g_lcg = g_lcg * 1664525u + 1013904223u;
    return g_lcg;
}
/* A value in [-1, 1].  The high bits are used: the low bits of an LCG have
 * very short periods. */
static double noise01(void)
{
    return ((double)(lcg_next() >> 8) / (double)(1u << 24)) * 2.0 - 1.0;
}

/* Distance in cm from the tag to an anchor. */
static float dist_cm(const dl_anchor_entry_t *a, float tx, float ty, float tz)
{
    float dx = tx - (float)a->x_cm;
    float dy = ty - (float)a->y_cm;
    float dz = tz - (float)a->z_cm;
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

/*==========================================================================
 * 1 + 2: a constant series and a drifting one
 *========================================================================*/
static void test_window_mean(void)
{
    dl_tdoa_window_t w;
    int i;

    printf("--- 1: a constant series\n");
    dl_tdoa_win_clear(&w);
    for (i = 0; i < 8; i++) dl_tdoa_win_push(&w, 1000);
    expect(w.n == 8, "the window holds 8 samples");
    expect(w.mean == 1000, "the mean of a constant series is the constant");
    expect(fabs((double)w.sigma_cm) < 0.01, "a constant series has no noise");

    printf("--- 2: a linearly drifting series (a moving tag)\n");
    dl_tdoa_win_clear(&w);
    for (i = 0; i < 8; i++) dl_tdoa_win_push(&w, 1000 + 10 * i);
    expect(w.mean == 1035, "the mean of a drifting series is its middle");
    expect(fabs((double)w.sigma_cm) < 0.01,
           "a linear drift is NOT noise");
    expect(w.inc == 10, "the drift itself is measured (10 DTU per round)");
}

/*==========================================================================
 * 3: white noise of a known size
 *========================================================================*/
static void test_window_sigma(void)
{
    dl_tdoa_window_t w;
    const double sigma_dtu = 20.0;          /* the SPREAD of the generator */
    double acc = 0.0, acc_n = 0.0;
    double sum = 0.0, sum2 = 0.0;
    double sigma_true_cm;
    int i;
    const int N = 300;

    printf("--- 3: white noise\n");
    dl_tdoa_win_clear(&w);
    for (i = 0; i < N; i++) {
        int64_t x = (int64_t)(100000.0 + sigma_dtu * noise01());
        double xd = (double)x;
        sum  += xd;
        sum2 += xd * xd;
        dl_tdoa_win_push(&w, x);
        if (i >= 200) {                 /* the last 100 windows */
            acc += (double)w.sigma_cm;
            acc_n += 1.0;
        }
    }
    /* The noise the series ACTUALLY has (the generator is uniform, so its
     * spread is not the number that was asked for -- the test measures it
     * instead of assuming it). */
    {
        double mean = sum / (double)N;
        double var  = (sum2 - (double)N * mean * mean) / (double)(N - 1);
        if (var < 0.0) var = 0.0;
        sigma_true_cm = sqrt(var) * (double)CM_PER_DTU_F;
    }
    double mean_sigma = acc / acc_n;
    printf("    measured sigma = %.2f cm (the series really has %.2f cm)\n",
           mean_sigma, sigma_true_cm);
    expect(fabs(mean_sigma - sigma_true_cm) < 0.20 * sigma_true_cm,
           "the noise of the series is measured to the right size");
}

/*==========================================================================
 * 4: the 3-sigma gate
 *========================================================================*/
static void test_window_gate(void)
{
    dl_tdoa_window_t w;
    int i, accepted = 0;
    int64_t mean_before;

    printf("--- 4: the 3-sigma gate\n");
    dl_tdoa_win_clear(&w);
    for (i = 0; i < 8; i++) dl_tdoa_win_push(&w, 1000);
    mean_before = w.mean;
    accepted = dl_tdoa_win_push(&w, 1000 + 5000);   /* 2.3 m off */
    expect(accepted == 0, "an outlier is rejected");
    expect(w.rej == 1, "the rejection is counted");
    expect(w.mean == mean_before, "a rejected sample does not move the mean");
    accepted = dl_tdoa_win_push(&w, 1005);          /* 2.3 cm off */
    expect(accepted == 1, "a normal sample is accepted");
    expect(w.rej == 1, "the rejection counter only counts rejections");
}

/*==========================================================================
 * 5: the window slides
 *========================================================================*/
static void test_window_slides(void)
{
    dl_tdoa_window_t w;
    int i;

    printf("--- 5: the window slides\n");
    dl_tdoa_win_clear(&w);
    for (i = 0; i < 8; i++) dl_tdoa_win_push(&w, 1000);
    expect(w.n == 8, "the window is full");
    expect(w.sum == 8000, "the running sum is the sum of the window");
    dl_tdoa_win_push(&w, 1010);
    expect(w.n == 8, "the window stays full");
    expect(w.sum == 8010, "the oldest sample left the window");
    expect(w.mean == 1001, "the mean followed the new sample");
}

/*==========================================================================
 * 6: the weight
 *========================================================================*/
static void test_weight(void)
{
    printf("--- 6: the weight of a measurement\n");
    expect(fabs((double)dl_tdoa_win_weight(10.0f) - 0.01) < 1e-6,
           "the weight is 1/sigma^2");
    expect(dl_tdoa_win_weight(0.0f) == 1.0f,
           "an unknown noise gives the neutral weight");
    expect(fabs((double)dl_tdoa_win_weight(1.0f)
                - 1.0 / (double)(DL_TDOA_SIGMA_FLOOR_CM
                                 * DL_TDOA_SIGMA_FLOOR_CM)) < 1e-6,
           "a noise below the floor is clamped to the floor");
    expect(fabs((double)dl_tdoa_win_weight(1000.0f)
                - 1.0 / (double)(DL_TDOA_SIGMA_MAX_CM
                                 * DL_TDOA_SIGMA_MAX_CM)) < 1e-9,
           "a noise above the ceiling is clamped to the ceiling");
}

/*==========================================================================
 * 7: the weighted solve
 *========================================================================*/
static void test_weighted_solve(void)
{
    dl_anchor_entry_t a[MAXA];
    uint64_t toa[MAXA];
    float w[MAXA];
    dl_tdoa_seed_t seed;
    float x = 0, y = 0, z = 0, rms = 0;
    uint8_t ninl = 0;
    const float tx = 300, ty = 400, tz = 50;
    int i, ret_w, ret_u;

    printf("--- 7: the weighted solve\n");
    a[0] = (dl_anchor_entry_t){ 1,    0,    0,    0 };
    a[1] = (dl_anchor_entry_t){ 2, 1000,    0,    0 };
    a[2] = (dl_anchor_entry_t){ 3, 1000, 1000,    0 };
    a[3] = (dl_anchor_entry_t){ 4,    0, 1000,    0 };

    /* The perfect TDOAs, and one anchor that is 2 m off. */
    toa[0] = 0;
    for (i = 1; i < 4; i++) {
        float d = dist_cm(&a[i], tx, ty, tz) - dist_cm(&a[0], tx, ty, tz);
        if (i == 2) d += 200.0f;      /* the broken anchor */
        toa[i] = (uint64_t)(int64_t)(d / CM_PER_DTU_F);
    }

    /* All the weights equal -> the same answer as the unweighted solve. */
    for (i = 0; i < 4; i++) w[i] = 1.0f;
    memset(&seed, 0, sizeof(seed));
    ret_w = tdoa_solve_seeded_w(a, toa, 4, &seed, w, &x, &y, &z, &rms, &ninl, NULL);
    float xw = x, yw = y;
    memset(&seed, 0, sizeof(seed));
    ret_u = tdoa_solve_seeded(a, toa, 4, &seed, &x, &y, &z, &rms, &ninl, NULL);
    expect(ret_w == ret_u, "the equal-weight solve returns the same code");
    expect(fabs(xw - x) < 0.5f && fabs(yw - y) < 0.5f,
           "the equal-weight solve returns the same position");

    /* Now the broken anchor is quietened: its noise is 100 cm, the others
     * are 3 cm. */
    {
        float x2 = 0, y2 = 0, z2 = 0, rms2 = 0;
        uint8_t ninl2 = 0;
        memset(&seed, 0, sizeof(seed));
        for (i = 0; i < 4; i++) w[i] = 1.0f;
        w[2] = dl_tdoa_win_weight(100.0f);      /* the broken one */
        w[1] = dl_tdoa_win_weight(3.0f);
        w[3] = dl_tdoa_win_weight(3.0f);
        ret_w = tdoa_solve_seeded_w(a, toa, 4, &seed, w,
                                    &x2, &y2, &z2, &rms2, &ninl2, NULL);
        float err_w = sqrtf((x2 - tx) * (x2 - tx) + (y2 - ty) * (y2 - ty));

        memset(&seed, 0, sizeof(seed));
        ret_u = tdoa_solve_seeded(a, toa, 4, &seed, &x, &y, &z, &rms, &ninl, NULL);
        float err_u = sqrtf((x - tx) * (x - tx) + (y - ty) * (y - ty));

        printf("    unweighted: (%.1f, %.1f) err=%.1f cm\n", x, y, err_u);
        printf("    weighted:   (%.1f, %.1f) err=%.1f cm\n", x2, y2, err_w);
        expect(ret_w == 0 && ret_u == 0, "both solves return a position");
        expect(err_w < err_u,
               "the weighted solve is closer to the truth than the "
               "unweighted one");
    }
}

int main(void)
{
    printf("=== TDOA window + weighted solve host test ===\n");
    printf("window = %u rounds, sigma floor %.1f cm, ceiling %.1f cm\n\n",
           (unsigned)DL_TDOA_WIN_N, (double)DL_TDOA_SIGMA_FLOOR_CM,
           (double)DL_TDOA_SIGMA_MAX_CM);

    test_window_mean();
    test_window_sigma();
    test_window_gate();
    test_window_slides();
    test_weight();
    test_weighted_solve();

    printf("\n=== %d checks, %d failed ===\n", g_checks, g_fail);
    return (g_fail == 0) ? 0 : 1;
}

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
 *   8  a window whose samples are NOT one per round (P1-3): the drift is
 *      still the true RATE, and the epoch of the mean is the real one --
 *      and the OLD way of counting (one increment per SAMPLE, and "half a
 *      window" for the age) fails this case on purpose, so that it cannot
 *      come back unnoticed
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
    for (i = 0; i < 8; i++) {
        dl_tdoa_win_push(&w, 1000, (uint32_t)(i * 50));
    }
    expect(w.n == 8, "the window holds 8 samples");
    expect(w.mean == 1000, "the mean of a constant series is the constant");
    expect(fabs((double)w.sigma_cm) < 0.01, "a constant series has no noise");

    printf("--- 2: a linearly drifting series (a moving tag)\n");
    dl_tdoa_win_clear(&w);
    for (i = 0; i < 8; i++) {
        dl_tdoa_win_push(&w, 1000 + 10 * i, (uint32_t)(i * 50));
    }
    expect(w.mean == 1035, "the mean of a drifting series is its middle");
    expect(fabs((double)w.sigma_cm) < 0.01,
           "a linear drift is NOT noise");
    expect(w.inc == 10, "the drift itself is measured (10 DTU per interval)");
    /* the same drift as a RATE: 10 DTU per round = 10 * 0.46907 cm per
     * 50 ms = 93.81 cm/s */
    expect(fabs((double)w.drift_cms
                - 10.0 * (double)CM_PER_DTU_F / 0.05) < 0.01,
           "the drift is also a rate in cm/s");
    /* the epoch of the mean: the mean of the epochs of the samples */
    expect(fabs((double)w.epoch_ms - 175.0) < 0.01,
           "the epoch of the mean is the mean of the epochs");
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
        dl_tdoa_win_push(&w, x, (uint32_t)(i * 50));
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
    for (i = 0; i < 8; i++) dl_tdoa_win_push(&w, 1000, (uint32_t)(i * 50));
    mean_before = w.mean;
    accepted = dl_tdoa_win_push(&w, 1000 + 5000, 400u);   /* 2.3 m off */
    expect(accepted == 0, "an outlier is rejected");
    expect(w.rej == 1, "the rejection is counted");
    expect(w.mean == mean_before, "a rejected sample does not move the mean");
    accepted = dl_tdoa_win_push(&w, 1005, 450u);          /* 2.3 cm off */
    expect(accepted == 1, "a normal sample is accepted");
    /* The counter counts BOTH rejections, and there are two: the outlier
     * itself, and the good sample that followed it -- because the gate
     * pulls the prediction a quarter of the way towards the rejected
     * sample, and a 2.3 m outlier drags the prediction so far that the
     * next good sample misses it too.  That second sample is not lost:
     * the gate's streak guard takes it in anyway.  (This check was
     * WRONG before P1-3 and it was failing: the counter never said 1.) */
    expect(w.rej == 2,
           "the counter counts every rejection, including the one the "
           "adapted prediction caused");
    expect(w.n == 8, "the forced sample is in the window all the same");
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
    for (i = 0; i < 8; i++) dl_tdoa_win_push(&w, 1000, (uint32_t)(i * 50));
    expect(w.n == 8, "the window is full");
    expect(w.sum == 8000, "the running sum is the sum of the window");
    dl_tdoa_win_push(&w, 1010, 400u);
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

/*==========================================================================
 * 8: a window whose samples are NOT one per round (P1-3)
 *
 * The samples of the window are pushed once per round -- but a round can
 * be missed (the beacon did not arrive) and a sample can be thrown away by
 * the gate, so the window can hold eight samples that cover NINE rounds.
 *
 * The old window had no idea of time: its "drift" was the mean of the
 * (n-1) differences, which is an increment per SAMPLE, and its age was
 * "(n-1)/2 rounds".  Both are wrong the moment the samples are not evenly
 * spaced -- and the velocity that moves the reported position forward is
 * fitted from exactly that drift.
 *
 * So this test builds a window with a missed round and asks three things:
 * the drift is the true RATE, the epoch of the mean is the real one, and
 * the OLD way of counting fails here (so that it cannot come back).
 *========================================================================*/
static void test_window_gaps(void)
{
    dl_tdoa_window_t w;
    /* ten DTU per round, but the round between the third and the fourth
     * sample was missed. */
    static const uint32_t ts[8] = { 0, 50, 100, 200, 250, 300, 350, 400 };
    double drift_true, drift_old, age_epoch, age_middle, age_old;
    int i;

    printf("--- 8: a window with a missed round (P1-3)\n");
    dl_tdoa_win_clear(&w);
    for (i = 0; i < 8; i++) {
        int64_t x = 1000 + (int64_t)((double)ts[i] / 50.0 * 10.0);
        dl_tdoa_win_push(&w, x, ts[i]);
    }

    /* the true rate: 10 DTU per 50 ms */
    drift_true = 10.0 * (double)CM_PER_DTU_F / 0.05;
    printf("    drift: %.2f cm/s (the truth is %.2f cm/s)\n",
           (double)w.drift_cms, drift_true);
    expect(fabs((double)w.drift_cms - drift_true) < 0.05 * drift_true,
           "the drift is the true rate even with a missed round");

    /* The gate's predictor is the average change from one sample to the
     * next -- the gate predicts the NEXT SAMPLE, and that arrives one
     * interval later.  With the missed round the intervals are not all of
     * the same length, so the average is 80/7 = 11 DTU. */
    expect(w.inc == 11,
           "the gate's predictor is the average change per interval (11 DTU)");

    /* The OLD way of counting: the window's per-interval increment read as
     * ONE INCREMENT PER ROUND, which is what the velocity fit used to do.
     * It has to be visibly wrong here, or the check above would not protect
     * anything. */
    drift_old = (double)w.inc * (double)CM_PER_DTU_F / 0.05;
    printf("    the old per-sample count: %.2f cm/s\n", drift_old);
    expect(fabs(drift_old - drift_true) > 0.05 * drift_true,
           "the old per-sample count must FAIL this case (the guard)");

    /* the epoch of the mean is the mean of the epochs of the samples */
    expect(fabs((double)w.epoch_ms - 206.25) < 0.01,
           "the epoch of the mean is the mean of the epochs");

    /* the age of the mean: the middle of the window is 200 ms, the mean of
     * the epochs is 206.25 ms (the samples are not symmetric around the
     * middle any more once a round is missing). */
    age_middle = 500.0 - 200.0;
    age_epoch  = 500.0 - (double)w.epoch_ms;
    age_old    = (double)(w.n - 1u) * 0.5 * 50.0;   /* "half a window" */
    printf("    age: %.2f ms (the real middle says %.2f ms)\n",
           age_epoch, age_middle);
    expect(fabs(age_epoch - age_middle) < 10.0,
           "the age of the mean is within 10 ms of the real middle");
    expect(fabs(age_old - age_middle) > 10.0,
           "the old 'half a window' age must FAIL this case (the guard)");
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
    test_window_gaps();

    printf("\n=== %d checks, %d failed ===\n", g_checks, g_fail);
    return (g_fail == 0) ? 0 : 1;
}

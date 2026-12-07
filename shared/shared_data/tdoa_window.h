/*============================================================================
 * tdoa_window.h — the TDOA sliding window and its noise estimate (R3)
 *
 * The tag measures, for every anchor, the TDOA against the zone reference
 * over the last few rounds.  Two things come out of that window:
 *
 *   - the MEAN, which is the TDOA the solver is given, and
 *   - the NOISE (sigma), which says how much that measurement is worth.
 *
 * The window is a RING BUFFER with a running sum: a true sliding average,
 * not an exponential one.  The exponential filter had an effective memory
 * of twice the window and a group delay of seven rounds -- a tag that
 * walks 1 m/s was reported 35 cm behind its real position, and the tag
 * does move (it rides on a robot).
 *
 * The noise is taken from the SUCCESSIVE DIFFERENCES of the window, not
 * from its spread around the mean: a moving tag makes the TDOA drift by
 * a few centimetres per round, and a plain standard deviation would
 * mistake that drift for noise -- and would then let the outlier gate
 * throw away perfectly good samples.  The differences of a linearly
 * drifting series are constant, so removing their mean leaves the random
 * part:
 *
 *     var(x) = var(d) / 2 ,   d[i] = x[i] - x[i-1]
 *
 * (the factor 2 is the usual relation between the variance of a series
 * and the variance of its differences).
 *
 * This header is shared by the tag and by the host test, so the arithmetic
 * that decides the weight of a measurement is checked by a test instead of
 * by the next bench run.
 *==========================================================================*/
#ifndef TDOA_WINDOW_H
#define TDOA_WINDOW_H

#include <stdint.h>
#include <math.h>
#include "shared_defines.h"

/* The window holds this many rounds (0.4 s at a 50 ms round). */
#define DL_TDOA_WIN_N             8u

/* The noise of one averaged TDOA.  Below the floor the estimate cannot be
 * trusted (the window is short and the tag's own motion is already worth
 * more than that); above the ceiling the anchor is not usable for a
 * position at all and its weight in the solve is the smallest one the
 * solver allows. */
#define DL_TDOA_SIGMA_FLOOR_CM    3.0f
#define DL_TDOA_SIGMA_MAX_CM      100.0f

/* The 3-sigma gate: a sample that misses the PREDICTION of the next one by
 * more than three sigmas is an outlier (a mis-paired frame, a beacon that
 * jumped) and does not enter the window. */
#define DL_TDOA_REJ_K             3.0f
#define DL_TDOA_SIGMA_MIN_SAMPLES 3u   /* samples needed before the gate arms */

/* The gate has to be able to give up.
 *
 * A sample that misses the prediction is normally a mis-paired frame.  But
 * when the tag changes its motion, the window's drift estimate goes stale,
 * the prediction goes wrong, and then EVERY following sample misses it too:
 * the gate locks itself out, the window freezes on an old series, and the
 * position is stuck there.  That is exactly what happened in the moving
 * scenarios (the tag walks, the TDOA drifts faster than the window's noise,
 * the first rejection makes the drift estimate even worse, and from then on
 * nothing is accepted any more -- the reported position then described the
 * place where the tag was several seconds ago).
 *
 * Two guards prevent the lock-out:
 *
 *   - the drift estimate FOLLOWS the rejected sample: the prediction is
 *     pulled a fraction DL_TDOA_INC_ADAPT_K of the error towards it, so a
 *     change of the motion is picked up instead of being argued with;
 *   - after DL_TDOA_REJ_STREAK_MAX rejections in a row the sample is taken
 *     into the window ANYWAY: a window that has rejected everything for
 *     several rounds knows nothing about the current motion, and a stale
 *     window is worse than one noisy sample.
 */
#define DL_TDOA_REJ_STREAK_MAX  2u     /* rejections in a row -> the sample goes in */
#define DL_TDOA_INC_ADAPT_K     0.25f  /* how much of the error the drift follows       */

typedef struct {
    int32_t hist[DL_TDOA_WIN_N];  /* the ring; hist_head is the next slot  */
    uint8_t n;                    /* samples in the window                 */
    uint8_t head;                 /* where the next sample goes            */
    int64_t sum;                  /* running sum of the window             */
    int64_t mean;                 /* the window's mean                      */
    int32_t inc;                  /* mean increment of the series (drift)  */
    float   sigma_cm;             /* the window's noise (1 sigma, cm)       */
    uint8_t rej;                  /* samples rejected by the 3-sigma gate  */
    uint8_t rej_streak;           /* rejections in a row (lock-out counter)  */
} dl_tdoa_window_t;

/* Drop everything the window knows. */
static void dl_tdoa_win_clear(dl_tdoa_window_t *w)
{
    uint8_t i;
    w->n         = 0;
    w->head      = 0;
    w->sum       = 0;
    w->mean      = 0;
    w->inc       = 0;
    w->sigma_cm  = 0.0f;
    w->rej       = 0;
    w->rej_streak = 0;
    for (i = 0; i < DL_TDOA_WIN_N; i++) w->hist[i] = 0;
}

/* Rebuild the window's mean, its drift and its noise.
 *
 * The window is a ring: head is where the NEXT sample goes, so the newest
 * one sits just before it and the oldest at head itself. */
static void dl_tdoa_win_update(dl_tdoa_window_t *w)
{
    uint8_t n = w->n;
    uint8_t i;
    int64_t d[DL_TDOA_WIN_N - 1];
    double dsum = 0.0, dvar = 0.0, dmean;

    if (n == 0) {
        w->mean      = 0;
        w->inc       = 0;
        w->sigma_cm  = 0.0f;
        return;
    }

    /* The mean of the window.  The rounding is away from zero, so a
     * negative mean does not drift towards zero by a fraction of a DTU per
     * round. */
    if (w->sum >= 0) {
        w->mean = (w->sum + (int64_t)n / 2) / (int64_t)n;
    } else {
        w->mean = (w->sum - (int64_t)n / 2) / (int64_t)n;
    }

    /* With fewer than three samples there is no variance to speak of: two
     * samples have no scatter around their own line. */
    if (n < 3) {
        w->inc       = 0;
        w->sigma_cm  = 0.0f;
        return;
    }

    /* The differences, in chronological order. */
    {
        uint8_t start = (uint8_t)((w->head + DL_TDOA_WIN_N - n) % DL_TDOA_WIN_N);
        int64_t prev = w->hist[start];
        for (i = 1; i < n; i++) {
            int64_t cur = w->hist[(start + i) % DL_TDOA_WIN_N];
            d[i - 1] = cur - prev;
            prev = cur;
        }
    }

    for (i = 0; i + 1 < n; i++) dsum += (double)d[i];
    dmean = dsum / (double)(n - 1);
    for (i = 0; i + 1 < n; i++) {
        double e = (double)d[i] - dmean;
        dvar += e * e;
    }
    /* The mean of the differences was removed, so the unbiased divisor is
     * (n-2): n-1 differences, one degree of freedom spent on their mean. */
    dvar /= (double)(n - 2);

    w->inc      = (int32_t)dmean;                            /* the drift */
    w->sigma_cm = (float)(sqrt(dvar / 2.0) * (double)CM_PER_DTU_F);
}

/* Push one TDOA sample into the window.
 *
 * The gate is a 3-sigma test against the PREDICTION of the next sample
 * (the last one plus the window's mean increment), not against the window
 * mean: the mean lags behind a moving tag, so a sample that is merely
 * "newer" would be thrown away by a mean-based gate.
 *
 * Returns 1 when the sample was accepted, 0 when it was rejected. */
static int dl_tdoa_win_push(dl_tdoa_window_t *w, int64_t x)
{
    int64_t pred;
    double  sigma_dtu;
    double  sigma_floor_dtu = (double)DL_TDOA_SIGMA_FLOOR_CM
                            / (double)CM_PER_DTU_F;

    /* The window stores int32.  A TDOA beyond +-2^30 DTU is +-500 km --
     * that is a mis-paired frame, not a measurement. */
    if (x > 1073741824LL || x < -1073741824LL) {
        w->rej++;
        w->rej_streak = 0;
        return 0;
    }

    if (w->n >= DL_TDOA_SIGMA_MIN_SAMPLES) {
        sigma_dtu = (double)w->sigma_cm / (double)CM_PER_DTU_F;
        if (sigma_dtu < sigma_floor_dtu) sigma_dtu = sigma_floor_dtu;
        pred = w->hist[(w->head + DL_TDOA_WIN_N - 1) % DL_TDOA_WIN_N]
             + (int64_t)w->inc;
        if (fabs((double)(x - pred)) > (double)DL_TDOA_REJ_K * sigma_dtu) {
            w->rej++;
            w->rej_streak++;
            /* The drift estimate is most probably stale -- the tag changed
             * its motion -- so the prediction is pulled towards the sample
             * instead of being argued with.  The window's own update()
             * recomputes the drift from the samples, so this only has to
             * carry the estimate over the rejection. */
            w->inc += (int32_t)((double)(x - pred)
                              * (double)DL_TDOA_INC_ADAPT_K);
            if (w->rej_streak < DL_TDOA_REJ_STREAK_MAX) {
                return 0;
            }
            /* The gate has locked itself out.  A window that has rejected
             * everything for several rounds knows nothing about the current
             * motion, and a stale window is worse than one noisy sample, so
             * the sample goes in anyway. */
            w->rej_streak = 0;
        } else {
            w->rej_streak = 0;
        }
    } else {
        w->rej_streak = 0;
    }

    /* The window is a ring: once it is full the oldest sample is
     * overwritten. */
    if (w->n >= DL_TDOA_WIN_N) {
        w->sum -= w->hist[w->head];
    } else {
        w->n++;
    }
    w->hist[w->head] = (int32_t)x;
    w->head = (uint8_t)((w->head + 1u) % DL_TDOA_WIN_N);
    w->sum += x;

    dl_tdoa_win_update(w);
    return 1;
}

/* The weight of one measurement in the solve: the inverse of the square of
 * its noise.  A weight of 1 is the neutral one (the solver normalises the
 * whole set to a mean of 1, so only the RATIOS matter).
 *
 * The noise is clamped: below the floor the estimate is not trustworthy,
 * and above the ceiling the anchor is worthless -- but it is not thrown
 * away, because a measurement that is dropped reduces the redundancy of the
 * fit, and the solver has its own outlier rejection for the measurements
 * that are really broken. */
static float dl_tdoa_win_weight(float sigma_cm)
{
    if (!(sigma_cm > 0.0f)) return 1.0f;      /* unknown noise -> neutral */
    if (sigma_cm < DL_TDOA_SIGMA_FLOOR_CM) sigma_cm = DL_TDOA_SIGMA_FLOOR_CM;
    if (sigma_cm > DL_TDOA_SIGMA_MAX_CM)   sigma_cm = DL_TDOA_SIGMA_MAX_CM;
    return 1.0f / (sigma_cm * sigma_cm);
}

#endif /* TDOA_WINDOW_H */

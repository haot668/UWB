/*============================================================================
 * tdoa_motion.h — the velocity of the tag, and the lag it makes (P0-M1)
 *
 * The TDOA the solver is given is NOT measured now.  It is the MEAN of a
 * sliding window of eight rounds (400 ms), so it describes the tag as it
 * was 175 ms ago (the middle of the window).  A tag that rides on a robot
 * at 250 cm/s is therefore reported 44 cm behind where it really is — and
 * the lag is not noise, it is a systematic error that grows with the
 * speed.
 *
 * The window already carries what is needed to undo it: `inc`, the mean
 * increment of the TDOA series of that anchor.  For anchor k the series is
 *
 *     TDOA_k = D_k − D_ref                        (a difference of paths)
 *
 * so its increment per round is the change of that difference:
 *
 *     d(TDOA_k)/dt = (û_k − û_ref) · v             (1)
 *
 * where û_k is the unit vector from anchor k to the tag and v is the
 * velocity of the tag.  Every anchor but the reference therefore gives one
 * LINEAR EQUATION in the two components of v, and with three anchors (plus
 * the reference) the velocity is over-determined and can be fitted by
 * least squares — and checked, because a fit that does not describe the
 * measurements is a fit that must not be used.
 *
 * Once v is known, the position that the solver returns (which belongs to
 * the epoch of the window's middle) is moved forward to now:
 *
 *     p_report = p_solve + v · age                 (2)
 *
 * The height is NOT extrapolated: the vertical velocity is not observable
 * from a network whose anchors hang at similar heights, and a wrong z is
 * worse than a stale one.
 *
 * This header is pure arithmetic and is shared by the tag and by the host
 * test, so the velocity that decides how far the reported position is moved
 * forward is checked by a test instead of by the next bench run.
 *==========================================================================*/
#ifndef TDOA_MOTION_H
#define TDOA_MOTION_H

#include <stdint.h>
#include <math.h>
#include "shared_defines.h"
#include "downlink_protocol.h"

/* How many EQUATIONS a velocity is fitted from.  The reference carries
 * no equation of its own (its TDOA is zero), so every other anchor gives
 * one equation; two of them would leave the fit with no redundancy at all,
 * and a two-equation fit is exactly determined — the first wrong
 * measurement would move the velocity without any residual to show it.
 *
 * (This is the same thing as "four anchors", one of which is the
 * reference; it is counted as equations because that is what the fit
 * actually uses.) */
#define DL_MOTION_MIN_EQUATIONS   3u

/* The window needs this many samples before its drift (its `inc`) says
 * anything about the motion: with fewer, the mean increment is computed
 * over one or two differences and is mostly quantisation. */
#define DL_MOTION_MIN_SAMPLES     4u

/* The ceiling on the speed.  A robot that rides on a warehouse floor does
 * not go faster than this; a fit that says it does is a fit that is
 * wrong, and a wrong speed is multiplied by the lag before it is used.
 *
 * A fit ABOVE the ceiling is REFUSED, not scaled down: scaling it down
 * would keep a velocity that the measurements do not support and would
 * still drag the position by (the clamped speed × the lag) — 175 cm at
 * the ceiling — which is a hard pull towards a place the tag never was. */
#define DL_MOTION_MAX_SPEED_CMS   1000.0f

/* The residual of the least-squares fit, in cm/s.  The model is linear
 * (the tag goes in a straight line); a tag that turns, or a geometry that
 * is nearly one-dimensional, does not fit it — and such a fit must not be
 * used to move the position.
 *
 * The residual is a WEIGHTED one (the same weights as the fit), because a
 * plain sum of squares would let one noisy anchor veto a fit that the
 * quiet anchors agree on: a noisy anchor has a large residual simply
 * because it is noisy. */
#define DL_MOTION_MAX_RESID_CMS   60.0f

/* The geometry has to be good enough to tell the two components of the
 * velocity apart.  The determinant of the normal matrix is compared with
 * this fraction of the product of its diagonal: when the directions of
 * the anchors are nearly parallel, the two components cannot be told
 * apart and the fit is refused. */
#define DL_MOTION_MIN_DET_FRAC    0.05f

/* The drift of a TDOA series is stored as an INTEGER number of DTU per
 * round, so the truncation of the drift alone is half a DTU per round --
 * 0.23 cm per round, 4.7 cm/s.
 *
 * The floor below is 3.0 cm/s: it is DELIBERATELY CONSERVATIVE (a little
 * below the 4.7 cm/s that the truncation alone would give) and it is the
 * floor of the noise of every drift, even of a perfectly quiet anchor --
 * it is what keeps a quiet anchor from claiming a velocity it cannot see.
 * A larger floor would damp the fit, a smaller one would let the fit
 * believe a quiet anchor more than it deserves.
 *
 * (When the window learns to normalise its drift by the REAL time that
 * passed -- which is what the timestamps in the window are for -- the
 * truncation spreads over the whole window and the true quantisation
 * falls to about 1 DTU per window, well below this floor.) */
#define DL_MOTION_DRIFT_QUANT_CMS 3.0f

/* The velocity has to be SIGNIFICANT: this many times the speed that the
 * noise alone would produce.  Under the hypothesis that the tag does not
 * move at all, the fit still returns a velocity, and its squared length
 * has the expectation tr(S^-1) -- the trace of the inverse of the
 * (weighted) normal matrix.  A speed that is not DL_MOTION_SIG_K times
 * that is not a motion but noise, and a noise must not move the
 * position. */
#define DL_MOTION_SIG_K           4.0f

typedef struct {
    float   vx_cm_s;      /* the velocity, horizontal                */
    float   vy_cm_s;
    float   speed_cm_s;   /* its length                              */
    float   resid_cm_s;   /* how well the model describes the data   */
    float   sigma_spd;    /* the speed that the noise alone gives    */
    uint8_t n_used;       /* the equations that went into the fit     */
    uint8_t ok;           /* 1 when the velocity may be used          */
    uint8_t overflow;     /* 1 when the fit said the tag goes faster
                           *   than physics allows -- the fit is refused
                           *   and the position is NOT moved           */
} dl_motion_t;

/* How old the middle of a window of n samples is, in rounds.
 *
 * The samples are pushed once per round, so the middle of the window is
 * (n−1)/2 rounds behind the newest sample.  With the full window of eight
 * samples that is 3.5 rounds = 175 ms — the lag that this whole file
 * exists to undo. */
static float dl_motion_age_rounds(uint8_t n)
{
    if (n <= 1u) return 0.0f;
    return (float)(n - 1u) * 0.5f;
}

/* The same age in milliseconds. */
static float dl_motion_age_ms(uint8_t n)
{
    return dl_motion_age_rounds(n) * (float)DL_TIMESYNC_PERIOD_MS;
}

/*============================================================================
 * dl_motion_estimate — the velocity of the tag from the drift of the TDOAs
 *
 *   ax, ay, az   the coordinates of the anchors, in cm.  Index 0 is the
 *                REFERENCE of the TDOA (the one every other measurement is
 *                a difference against); it carries no equation.
 *   inc_dtu      the drift of each anchor's TDOA series, in DTU per round
 *                (the window's `inc`).
 *   sig_cm       the noise of each anchor's TDOA (the window's
 *                `sigma_cm`).  It decides how much each anchor's equation
 *                counts: a quiet anchor says more than a noisy one.
 *   win_n        how many samples are in each window -- a window that is
 *                not full has no trustworthy drift.
 *   n            how many anchors there are.
 *   px, py, pz   where the tag is (the position the solver just returned);
 *                the directions û are taken from it.
 *   out          the result.  out->ok says whether the velocity may be
 *                used.
 *
 * The fit is a WEIGHTED least squares: the weight of an anchor is the
 * inverse variance of its drift, which follows from the noise of its
 * TDOA series (the mean of n-1 differences) and from the quantisation of
 * the integer drift.
 *
 * Returns 1 when a usable velocity was found.
 *==========================================================================*/
static int dl_motion_estimate(const float *ax,
                              const float *ay,
                              const float *az,
                              const int32_t *inc_dtu,
                              const float *sig_cm,
                              const uint8_t *win_n,
                              uint8_t n,
                              float px,
                              float py,
                              float pz,
                              dl_motion_t *out)
{
    float ux[DL_MAX_TRACKED_ANCHORS];
    float uy[DL_MAX_TRACKED_ANCHORS];
    float wv[DL_MAX_TRACKED_ANCHORS];   /* the weight of each equation */
    float saa = 0.0f, sab = 0.0f, sbb = 0.0f;
    float sag = 0.0f, sbg = 0.0f;
    float rsum = 0.0f, wsum = 0.0f;
    uint8_t used = 0;
    uint8_t k;
    float det, vx, vy, speed;
    const float round_s = (float)DL_TIMESYNC_PERIOD_MS / 1000.0f;

    out->ok          = 0;
    out->vx_cm_s     = 0.0f;
    out->vy_cm_s     = 0.0f;
    out->speed_cm_s  = 0.0f;
    out->resid_cm_s  = 0.0f;
    out->sigma_spd   = 0.0f;
    out->n_used      = 0;
    out->overflow    = 0;

    /* Two anchors are the smallest input that can be read at all (the
     * reference and one other); whether there are enough EQUATIONS for a
     * fit is decided below. */
    if (n < 2u) return 0;
    if (n > DL_MAX_TRACKED_ANCHORS) return 0;

    /* The direction from every anchor to the tag.  An anchor that is
     * exactly on the tag has no direction; its measurement is dropped
     * (it is a degenerate distance anyway).
     *
     * Only the HORIZONTAL part of the direction is used: the vertical
     * velocity of a tag that rides on a robot is not observable from a
     * network whose anchors hang at similar heights, and assuming it is
     * zero is both simpler and honest.  The length is the full 3D one,
     * so that the horizontal part stays a projection of a unit vector. */
    for (k = 0; k < n; k++) {
        float dx = px - ax[k];
        float dy = py - ay[k];
        float dz = pz - az[k];
        float len = sqrtf(dx * dx + dy * dy + dz * dz);
        if (!(len > 1.0f)) { ux[k] = 0.0f; uy[k] = 0.0f; }
        else { ux[k] = dx / len; uy[k] = dy / len; }
    }

    /* One equation per anchor but the reference.  A drift of zero is a
     * legitimate equation (that anchor does not see the motion), so it is
     * NOT skipped -- but a window that is not full has no trustworthy
     * drift and its anchor is left out. */
    for (k = 1; k < n; k++) {
        float a, b, g, w, sd, q, sg;
        if (win_n[k] < DL_MOTION_MIN_SAMPLES) continue;
        a = ux[k] - ux[0];
        b = uy[k] - uy[0];
        /* The drift of the TDOA in cm/s. */
        g = (float)inc_dtu[k] * CM_PER_DTU_F / round_s;
        /* The noise of that drift, in cm/s.  The drift is the mean of
         * (n-1) differences of the series (which telescope into the
         * difference of its ends), and the noise of a difference is
         * sqrt(2) times the noise of the series. */
        sd = sqrtf(2.0f) * sig_cm[k] / (float)(win_n[k] - 1u);   /* cm/round */
        q  = DL_MOTION_DRIFT_QUANT_CMS * round_s;                 /* cm/round */
        sg = sqrtf(sd * sd + q * q) / round_s;                   /* cm/s */
        w = 1.0f / (sg * sg);
        wv[k] = w;
        saa += w * a * a;
        sab += w * a * b;
        sbb += w * b * b;
        sag += w * a * g;
        sbg += w * b * g;
        used++;
    }
    if (used < DL_MOTION_MIN_EQUATIONS) return 0;
    /* How many equations the fit had -- reported also when the fit is
     * refused, because the caller wants to know why. */
    out->n_used = used;

    det = saa * sbb - sab * sab;
    if (!(det > 0.0f)) return 0;
    /* The geometry has to separate the two components. */
    if (det < DL_MOTION_MIN_DET_FRAC * saa * sbb) return 0;

    vx = (sag * sbb - sab * sbg) / det;
    vy = (saa * sbg - sab * sag) / det;
    speed = sqrtf(vx * vx + vy * vy);

    /* A speed that no robot on a warehouse floor reaches means that the
     * FIT is wrong, not that the tag is fast.  The flag is raised here,
     * where the speed is known, and the fit is refused at the end. */
    if (speed > DL_MOTION_MAX_SPEED_CMS) {
        out->overflow   = 1;
        out->speed_cm_s = speed;
    }

    /* The residual of the fit: how far the measured drifts are from what
     * the fitted velocity predicts.
     *
     * It is a WEIGHTED residual, with the same weights as the fit: a plain
     * sum of squares would let one noisy anchor veto a fit that the quiet
     * anchors agree on (a noisy anchor has a large residual simply
     * because it is noisy, and the plain residual would then exceed the
     * threshold and throw away a perfectly good velocity). */
    for (k = 1; k < n; k++) {
        float a, b, g, e;
        if (win_n[k] < DL_MOTION_MIN_SAMPLES) continue;
        a = ux[k] - ux[0];
        b = uy[k] - uy[0];
        g = (float)inc_dtu[k] * CM_PER_DTU_F / round_s;
        e = a * vx + b * vy - g;
        rsum += wv[k] * e * e;
        wsum += wv[k];
    }
    out->resid_cm_s = (wsum > 0.0f) ? sqrtf(rsum / wsum) : 0.0f;
    if (out->resid_cm_s > DL_MOTION_MAX_RESID_CMS) return 0;

    /* The velocity has to be SIGNIFICANT.  Under the hypothesis that the
     * tag does not move, the fit returns a velocity whose squared length
     * has the expectation tr(S^-1) = (saa+sbb)/det -- the speed that the
     * noise alone produces.  A speed that is not DL_MOTION_SIG_K times
     * that is noise, and noise must not move the position. */
    out->sigma_spd = sqrtf((saa + sbb) / det);
    if (speed < DL_MOTION_SIG_K * out->sigma_spd) return 0;

    /* An absurd speed is refused, whatever the rest of the fit says:
     * scaling it down to the ceiling would still drag the position by
     * (ceiling x the lag) = 175 cm, towards a place the tag never was. */
    if (out->overflow) return 0;

    out->vx_cm_s    = vx;
    out->vy_cm_s    = vy;
    out->speed_cm_s = speed;
    out->ok         = 1;
    return 1;
}

#endif /* TDOA_MOTION_H */

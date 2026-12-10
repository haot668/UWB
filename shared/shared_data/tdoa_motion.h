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
 * The window already carries what is needed to undo it: the DRIFT of the
 * TDOA series of that anchor, measured over the REAL time the window's
 * samples were taken in (P1-3: the samples are not one per round -- a
 * round can be missed and a sample can be rejected -- so a drift that is
 * not divided by the real time is not a rate).  For anchor k the series
 * is
 *
 *     TDOA_k = D_k − D_ref                        (a difference of paths)
 *
 * so its rate of change is the change of that difference:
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
 * The age is the REAL distance between the epoch of the window's mean and
 * the instant of the report -- the window's middle is not "now minus half
 * the window", because the newest sample was pushed when its frame
 * arrived and the report is sent later.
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

/* The floor of the noise of a drift, in cm/s.
 *
 * The drift is a float rate in cm/s (P1-3), measured between the ends of
 * the window, so the truncation of the TDOA values alone costs about one
 * DTU over the whole window: 0.47 cm over 350 ms is 1.3 cm/s.  What is
 * left is the quantisation of the INSTANTS (a millisecond of jitter over
 * a 350 ms span is 0.3 % of the rate).
 *
 * The floor below is 3.0 cm/s: it is DELIBERATELY CONSERVATIVE, and it is
 * the floor of the noise of every drift, even of a perfectly quiet anchor
 * -- it is what keeps a quiet anchor from claiming a velocity it cannot
 * see.  A larger floor would damp the fit, a smaller one would let the fit
 * believe a quiet anchor more than it deserves. */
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
    float   speed_cm_s;   /* its length.  P2-8: this is filled in even
                           *   when the fit is REFUSED -- it is then the
                           *   magnitude the fit claimed ("the fit said
                           *   30000 cm/s"), which is the only way to tell
                           *   "the tag is quick" from "the fit fell
                           *   apart".  vx/vy stay 0 on a refusal: the
                           *   DIRECTION of a refused fit means nothing. */
    float   resid_cm_s;   /* how well the model describes the data   */
    float   sigma_spd;    /* the speed that the noise alone gives    */
    uint8_t n_used;       /* the equations that went into the fit     */
    uint8_t ok;           /* 1 when the velocity may be used          */
    uint8_t overflow;     /* 1 when the fit said the tag goes faster
                           *   than physics allows -- the fit is refused
                           *   and the position is NOT moved           */
    uint8_t used_3d;      /* 1 when the directions û were taken in 3D
                           *   (the height was MEASURED in this frame),
                           *   0 when they were taken horizontally
                           *   (the height was held or is the anchor
                           *   plane -- a height that is not a measurement
                           *   must not distort a direction)            */
    uint8_t reject;       /* WHY the fit was refused (P3-12): one of the
                           *   DL_POS2_REJECT_* values.  NONE while the
                           *   fit is good.  It is the FIRST check that
                           *   refused it, in the order the checks run
                           *   below -- so a consumer is told the reason
                           *   and not just "something went wrong".      */
} dl_motion_t;

/* How old a measurement of a given epoch is, in milliseconds.
 *
 * `epoch_ms` is the instant the measurement belongs to (the window's mean
 * belongs to the MEAN of the epochs of its samples), `now_ms` the instant
 * of the report.  The difference is the lag that this whole file exists to
 * undo.
 *
 * It is NOT "half the window": the window's middle is half a window behind
 * the NEWEST sample, and the newest sample was pushed when its frame
 * arrived, which is up to a round before the report is made (P1-5). */
static float dl_motion_age_since(float epoch_ms, uint32_t now_ms)
{
    float age = (float)now_ms - epoch_ms;
    if (!(age > 0.0f)) return 0.0f;
    return age;
}

/*============================================================================
 * dl_motion_align_dtu — bring one anchor's TDOA to the common epoch (P1-4)
 *
 * The anchors of one frame do NOT all measure the same instant: one
 * window may hold the rounds of the last 50 ms while another holds the
 * rounds of 200 ms ago (a round that was missed, a sample that was
 * rejected, an anchor that came online late).  Their TDOAs therefore
 * describe DIFFERENT positions of the tag -- and 100 ms of mismatch is
 * 25 cm of equivalent TDOA error at 2.5 m/s, as big as the noise itself.
 *
 * The correction is the projection of the VELOCITY onto the direction of
 * that TDOA:
 *
 *     TDOA_k(t_common) = mean_k + (û_k − û_ref) · v · (t_common − t_k)
 *
 * The velocity is the FITTED one, not the anchor's own drift: the drift
 * of an anchor's TDOA series is the rate of that TDOA, but it also
 * carries everything else that makes that series move -- a TX delay that
 * drifts, a multipath that wanders.  Extrapolating the drift would
 * amplify that wander (and did: it made one scenario 40 % worse).  The
 * fitted velocity is one motion for all the anchors, so the correction
 * moves the anchors' TDOAs onto the same instant and nothing else.
 *
 *   mean_dtu     the TDOA the window holds, in DTU
 *   ux, uy       the horizontal unit direction from the anchor to the tag
 *   ux_ref, uy_ref the same for the reference of the TDOA
 *   vx, vy       the fitted velocity, in cm/s
 *   epoch_ms     the instant that TDOA belongs to
 *   ep_common_ms the instant everything is brought to
 *
 * Returns the TDOA in DTU.
 *==========================================================================*/
static float dl_motion_align_dtu(float mean_dtu,
                                  float ux, float uy,
                                  float ux_ref, float uy_ref,
                                  float vx, float vy,
                                  float epoch_ms, float ep_common_ms)
{
    float dt_s   = (ep_common_ms - epoch_ms) / 1000.0f;
    float corr_cm = ((ux - ux_ref) * vx + (uy - uy_ref) * vy) * dt_s;
    return mean_dtu + corr_cm / CM_PER_DTU_F;
}

/*============================================================================
 * dl_motion_estimate — the velocity of the tag from the drift of the TDOAs
 *
 *   ax, ay, az   the coordinates of the anchors, in cm.  Index 0 is the
 *                REFERENCE of the TDOA (the one every other measurement is
 *                a difference against); it carries no equation.
 *   drift_cms    the drift of each anchor's TDOA series, in cm/s (the
 *                window's `drift_cms`: the change of the series divided by
 *                the time that really passed).
 *   drift_sig_cms the noise of that drift, in cm/s (the window's
 *                `drift_sig_cms`).  It decides how much each anchor's
 *                equation counts: a quiet anchor says more than a noisy one.
 *   win_n        how many samples are in each window -- a window that is
 *                not full has no trustworthy drift.
 *   n            how many anchors there are.
 *   px, py, pz   where the tag is (the position the solver just returned);
 *                the directions û are taken from it.
 *   use_3d       1 when the height pz is a MEASUREMENT of this frame (the
 *                3D fit ran and its height was measured), 0 when it is not
 *                (the height was held from an earlier frame, or it is the
 *                plane of the anchors).  A height that is not a
 *                measurement must not distort the directions: with 0 the
 *                horizontal distance alone decides them (P2-1).
 *   out          the result.  out->ok says whether the velocity may be
 *                used.
 *   ux_out, uy_out  the horizontal unit directions that were used (they
 *                are needed to bring the TDOAs of the anchors to the
 *                common epoch -- see dl_motion_align_dtu).  Either may be
 *                NULL when the caller does not need them.
 *
 * The fit is a WEIGHTED least squares: the weight of an anchor is the
 * inverse variance of its drift, which follows from the noise of its
 * TDOA series and from the quantisation of the measurement.
 *
 * Returns 1 when a usable velocity was found.
 *==========================================================================*/
static int dl_motion_estimate(const float *ax,
                              const float *ay,
                              const float *az,
                              const float *drift_cms,
                              const float *drift_sig_cms,
                              const uint8_t *win_n,
                              uint8_t n,
                              float px,
                              float py,
                              float pz,
                              int use_3d,
                              dl_motion_t *out,
                              float *ux_out,
                              float *uy_out)
{
    float ux[DL_MAX_TRACKED_ANCHORS];
    float uy[DL_MAX_TRACKED_ANCHORS];
    float wv[DL_MAX_TRACKED_ANCHORS];   /* the weight of each equation */
    uint8_t dir_ok[DL_MAX_TRACKED_ANCHORS]; /* 1 when the anchor has a
                                             *   direction at all */
    float saa = 0.0f, sab = 0.0f, sbb = 0.0f;
    float sag = 0.0f, sbg = 0.0f;
    float rsum = 0.0f, wsum = 0.0f;
    uint8_t used = 0;
    uint8_t k;
    float det, vx, vy, speed;

    out->ok          = 0;
    out->vx_cm_s     = 0.0f;
    out->vy_cm_s     = 0.0f;
    out->speed_cm_s  = 0.0f;
    out->resid_cm_s  = 0.0f;
    out->sigma_spd   = 0.0f;
    out->n_used      = 0;
    out->overflow    = 0;
    out->used_3d     = use_3d ? 1u : 0u;
    out->reject      = DL_POS2_REJECT_NONE;

    /* Two anchors are the smallest input that can be read at all (the
     * reference and one other); whether there are enough EQUATIONS for a
     * fit is decided below. */
    if (n < 2u) { out->reject = DL_POS2_REJECT_GEOM; return 0; }
    if (n > DL_MAX_TRACKED_ANCHORS) { out->reject = DL_POS2_REJECT_GEOM; return 0; }

    /* The direction from every anchor to the tag.  An anchor that is
     * exactly on the tag has no direction; its measurement is dropped
     * (it is a degenerate distance anyway).
     *
     * Only the HORIZONTAL part of the direction is used: the vertical
     * velocity of a tag that rides on a robot is not observable from a
     * network whose anchors hang at similar heights, and assuming it is
     * zero is both simpler and honest.
     *
     * The LENGTH is the 3D one -- so that the horizontal part stays a
     * projection of a unit vector -- but only when the height is a
     * MEASUREMENT of this frame.  When the height was held from an
     * earlier frame, or is the plane of the anchors, the vertical part of
     * the direction is fiction, and a fiction distorts the direction:
     * the horizontal distance alone decides it (P2-1). */
    for (k = 0; k < n; k++) {
        float dx = px - ax[k];
        float dy = py - ay[k];
        float dz = pz - az[k];
        float len;
        if (use_3d) len = sqrtf(dx * dx + dy * dy + dz * dz);
        else        len = sqrtf(dx * dx + dy * dy);
        if (!(len > 1.0f)) {
            /* No direction: the anchor is on the tag, or (in the
             * horizontal mode) right below or above it.  Its measurement
             * is dropped -- it has no equation. */
            ux[k] = 0.0f; uy[k] = 0.0f; dir_ok[k] = 0u;
        } else {
            ux[k] = dx / len; uy[k] = dy / len; dir_ok[k] = 1u;
        }
    }
    /* Without a direction for the REFERENCE there is no equation at all:
     * every equation is a DIFFERENCE of two directions. */
    if (!dir_ok[0]) { out->reject = DL_POS2_REJECT_GEOM; return 0; }
    /* The directions are handed back: the caller needs them to bring the
     * TDOAs of the anchors to the common epoch (P1-4). */
    if (ux_out) for (k = 0; k < n; k++) ux_out[k] = ux[k];
    if (uy_out) for (k = 0; k < n; k++) uy_out[k] = uy[k];

    /* One equation per anchor but the reference.  A drift of zero is a
     * legitimate equation (that anchor does not see the motion), so it is
     * NOT skipped -- but a window that is not full has no trustworthy
     * drift and its anchor is left out. */
    for (k = 1; k < n; k++) {
        float a, b, g, w, sd, q, sg;
        if (win_n[k] < DL_MOTION_MIN_SAMPLES) continue;
        if (!dir_ok[k]) continue;   /* no direction: no equation */
        a = ux[k] - ux[0];
        b = uy[k] - uy[0];
        /* The drift of the TDOA, already in cm/s: the window measured it
         * over the time that really passed. */
        g = drift_cms[k];
        /* The noise of that drift, in cm/s, and the floor that stands for
         * the quantisation of the measurement itself. */
        sd = drift_sig_cms[k];
        q  = DL_MOTION_DRIFT_QUANT_CMS;
        sg = sqrtf(sd * sd + q * q);
        w = 1.0f / (sg * sg);
        wv[k] = w;
        saa += w * a * a;
        sab += w * a * b;
        sbb += w * b * b;
        sag += w * a * g;
        sbg += w * b * g;
        used++;
    }
    if (used < DL_MOTION_MIN_EQUATIONS) { out->reject = DL_POS2_REJECT_GEOM; return 0; }
    /* How many equations the fit had -- reported also when the fit is
     * refused, because the caller wants to know why. */
    out->n_used = used;

    det = saa * sbb - sab * sab;
    if (!(det > 0.0f)) { out->reject = DL_POS2_REJECT_GEOM; return 0; }
    /* The geometry has to separate the two components. */
    if (det < DL_MOTION_MIN_DET_FRAC * saa * sbb) {
        out->reject = DL_POS2_REJECT_GEOM;
        return 0;
    }

    vx = (sag * sbb - sab * sbg) / det;
    vy = (saa * sbg - sab * sag) / det;
    speed = sqrtf(vx * vx + vy * vy);

    /* P2-8: the MAGNITUDE is recorded before any gate can refuse the fit.
     *
     * A refusal says "do not use this velocity" -- it does not say "there
     * was no velocity".  The magnitude is what tells the two apart: a fit
     * that was refused for going over the ceiling may have said 1100 cm/s
     * (a tag that is merely quick) or 30000 cm/s (a fit that fell apart),
     * and without the number the operator sees "speed capped" and nothing
     * else.  The same holds for the residual and the significance gates:
     * "the fit said 400 cm/s and the residual was too big" is a diagnosis,
     * "0 cm/s" is not.
     *
     * Only the magnitude: the DIRECTION of a refused fit is the direction
     * of noise, and publishing it would invite somebody to use it. */
    out->speed_cm_s = speed;

    /* A speed that no robot on a warehouse floor reaches means that the
     * FIT is wrong, not that the tag is fast.  The flag is raised here,
     * where the speed is known, and the fit is refused at the end. */
    if (speed > DL_MOTION_MAX_SPEED_CMS) {
        out->overflow   = 1;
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
        if (!dir_ok[k]) continue;
        a = ux[k] - ux[0];
        b = uy[k] - uy[0];
        g = drift_cms[k];
        e = a * vx + b * vy - g;
        rsum += wv[k] * e * e;
        wsum += wv[k];
    }
    out->resid_cm_s = (wsum > 0.0f) ? sqrtf(rsum / wsum) : 0.0f;

    /* The velocity has to be SIGNIFICANT.  Under the hypothesis that the
     * tag does not move, the fit returns a velocity whose squared length
     * has the expectation tr(S^-1) = (saa+sbb)/det -- the speed that the
     * noise alone produces.  A speed that is not DL_MOTION_SIG_K times
     * that is noise, and noise must not move the position. */
    out->sigma_spd = sqrtf((saa + sbb) / det);

    /* P3-12: WHY the fit was refused.  The reason is the FIRST gate that
     * refused it, and the gates are read in this order:
     *
     *   SPEED_CAP -> RESIDUAL -> NOT_SIGNIFICANT
     *
     * The SPEED CAP comes FIRST because it is the most specific answer
     * there is: a fit that says the tag goes faster than a robot can is
     * not describing a fast tag, it is describing a broken fit.  It also
     * has to come first for the sake of the SPEED_CAPPED flag, which is
     * the ALIAS of SPEED_CAP: an operator that sees SPEED_CAPPED and then
     * reads the reason must not be told "RESIDUAL".  (A fit that is over
     * the ceiling usually has a big residual as well -- the absurd
     * velocity was never in the data -- so the order matters.)
     *
     * The geometry (DL_POS2_REJECT_GEOM) was decided above: there was no
     * fit at all. */
    if (out->overflow) {
        out->reject = DL_POS2_REJECT_SPEED_CAP;
        return 0;
    }
    if (out->resid_cm_s > DL_MOTION_MAX_RESID_CMS) {
        out->reject = DL_POS2_REJECT_RESIDUAL;
        return 0;
    }
    if (speed < DL_MOTION_SIG_K * out->sigma_spd) {
        out->reject = DL_POS2_REJECT_NOT_SIGNIFICANT;
        return 0;
    }

    out->vx_cm_s    = vx;
    out->vy_cm_s    = vy;
    out->ok         = 1;
    return 1;
}

#endif /* TDOA_MOTION_H */

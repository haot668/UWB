/*! ----------------------------------------------------------------------------
 * @file    tdoa_solver.c
 * @brief   TDOA multilateration solver — Gauss-Newton iterative least squares
 *
 *          Uses hardware FPU (float) on Cortex-M4. Solves for tag position
 *          given anchor positions (cm) and TDOA measurements (dtu).
 *
 *          toa[0] is the reference anchor (beacon = anchor 0).
 *          toa[i] (i=1..N-1) are the slave blink TOAs.
 *          tdoa[i] = toa[i] - toa[0]  (in DW3000 device time units)
 *
 *          cm per DWT time unit = CM_PER_DTU_F (shared_defines.h)
 *            = 0.46907 cm/dtu
 *
 *          ON THE "THE POSITION IS ALWAYS THE CENTROID" SYMPTOM
 *          ----------------------------------------------------
 *          The centroid of the anchors is one of the two seeds of the
 *          multi-start, so every failure of the iteration leaves the
 *          answer sitting exactly on it — and a fit that never moved has
 *          a small residual, so the quality score (which is computed
 *          from the residual) rated it as a GOOD fix.  The guards in this
 *          file (too few anchors, coincident anchors, a singular or badly
 *          conditioned normal matrix, a residual outside the physical
 *          range of the geometry) turn those failures into a REFUSED
 *          solve instead of a position.
 *
 *          What is NOT fixable here: if the measurements themselves carry
 *          no information (every TDOA difference is zero), the only fit is
 *          the equidistant point — which for a symmetric layout IS the
 *          centroid.  That input is indistinguishable from the perfectly
 *          legitimate case of a tag that really does stand at the
 *          centroid, so no test inside the solver can tell them apart.
 *          The discrimination has to be made where the provenance of the
 *          measurement is known — in the tag's TDOA assembly.
 *============================================================================*/
#include <math.h>
#include <stddef.h>
#include <shared_defines.h>
#include "downlink_protocol.h"

extern void test_run_info(unsigned char *data);

/* P2-9: the conversion constant is the one in shared_defines.h — the local
 * copy (SPEED_OF_LIGHT / 499.2 MHz / 128) had drifted from it by 0.006 %. */
#define CM_PER_DTU   CM_PER_DTU_F

/* R7-M2 / P0-A: the iteration budget.
 *
 *   12 was enough for a WARM start (the previous solution is a few
 *   centimetres away) and far too few for a COLD one: the iteration starts
 *   at the centroid of the anchors and converges LINEARLY, so it needs
 *   roughly 20 iterations to cross a room.  The budget only matters when
 *   the iteration does NOT settle, so raising it costs nothing in the
 *   steady state -- the early exit below ends a converged solve after two
 *   or three iterations. */
#define MAX_ITER         24
#define CONV_THRESH      0.10f    /* convergence: step length < 0.10 cm */
#define CONV_DIFF_THRESH 0.02f    /* early exit: RMS improvement < 0.02 cm */
#define SING_THRESH      1e-6f    /* singular matrix threshold */
#define DAMP_FACTOR      0.3f     /* damping when residual increases */
#define DAMP_DIVERGING   0.15f   /* stronger damping when diverging */
#define OUTLIER_THRESH   3.0f     /* outlier = |residual| > OUTLIER_THRESH * rms */
#define MIN_WEIGHT_KEEP  0.1f     /* minimum weight to keep anchor in solve */

/*============================================================================
 * The three guards below all serve one rule: 宁可不出，也不输出质心.
 *
 * "Never publish a position you cannot justify" — in particular never
 * publish the anchor centroid.  The centroid is one of the two seeds of
 * the multi-start, so ANY failure of the iteration leaves the answer
 * sitting exactly on it, and the residual of a degenerate fit is small
 * (a fit that never moved has no residual) — which means the quality
 * score, which is computed from the residual, happily rated it as a
 * GOOD fix.  That is how "the position is always the centroid" can
 * happen with a healthy-looking quality number.
 *
 * The three ways it can happen are closed here:
 *
 *   1. too few anchors        -> underdetermined, the step is arbitrary
 *   2. coincident anchors     -> duplicate equations, same as (1)
 *   3. a singular normal matrix -> the step vanishes, the answer stays
 *                                   on the seed
 *
 * All three now make the solve FAIL (-1) instead of returning a number.
 *==========================================================================*/

/* Two anchors closer than this to each other stand at the same spot: they
 * produce the same TDOA equation, so they add no information.  10 cm is far
 * below any sane anchor spacing (UWB anchors are metres apart) and far
 * above the 1 cm quantisation of the coordinate field. */
#define COINCIDENT_CM     10.0f

/* The smallest eigenvalue's share of the trace of the horizontal normal
 * matrix.  It measures how much of the fit the WEAKEST direction carries:
 * at a share of 0.01 the worst direction is amplified 100x over the best
 * one, i.e. the noise in that direction is multiplied by ten.
 *
 * Measured on the host test (test/solver_host_test.c), at the true tag
 * position:
 *   four anchors on a square, tag inside    -> 0.200  (well conditioned)
 *   four anchors on a square, tag at centre  -> 0.250
 *   six anchors in a ring, tag inside        -> 0.217
 *   three anchors in a triangle              -> 0.142
 *   four anchors in a LINE, tag off the line -> 0.020  (still usable: a
 *        corridor locates the tag across the line, and the fit was 4 cm
 *        off — the weak direction is the along-the-corridor one)
 *   four anchors in a LINE, tag ON the line  -> 0.000  (the two equations
 *        are parallel there: the fit was 65 cm off while claiming a 2.8 cm
 *        residual, i.e. a confident wrong answer)
 * The threshold sits between the last two. */
#define COND_MIN_RATIO    0.010f

/* P2-10: when every anchor stands at the same height the vertical direction
 * carries no information at all: the 3D normal equations are singular in z
 * and the solver would only be fitting noise.
 *
 * The old test was a HEIGHT SPREAD ("are all the anchors within 1 cm of the
 * same height?").  That test was meaningless: 1 cm of spread still leaves
 * the z column of the TDOA Jacobian almost empty, so the height error is
 * amplified by the ratio of the horizontal extent to the height spread --
 * with 1 cm of spread over 20 m that is a factor of 2000, and a 5 cm
 * residual would put the height kilometres away.  A spread threshold cannot
 * express that.
 *
 * The test used now is the GEOMETRIC ONE: how much of the information in
 * the normal matrix sits in the vertical direction.  z_info is the share
 * of the trace of H that belongs to the z column,
 *
 *      z_info = H[2][2] / (H[0][0] + H[1][1] + H[2][2])
 *
 * With coplanar anchors the z column collapses and z_info goes to zero.
 * With a metre of height spread over 20 m of floor it is still tiny, and
 * the height error is amplified by ~20 -- a 5 cm residual becomes 1 m of
 * height, which is useless.
 *
 * The threshold is the share below which the height stops being worth
 * anything: at z_info = 0.02 the vertical direction carries 1/50 of the
 * information, so the height error is ~50x the residual -- 5 cm of
 * residual, 2.5 m of height.  Below the threshold the network is solved
 * in the horizontal plane and the height is reported as NOT VALID, so the
 * caller can tell "the height is the anchor plane" from "the height was
 * measured". */
#define Z_INFO_MIN  0.02f

/*============================================================================
 * z_result_usable — may this 3D result be used?
 *
 * A 3D fit is only worth keeping when the vertical direction carries
 * enough information to be worth the error amplification it causes.  The
 * share of the normal matrix that sits in z is the measure of that; a
 * result below the threshold is discarded and the horizontal solve takes
 * over (the multi-start already has that attempt lined up).
 *==========================================================================*/
static int z_result_usable(int try_2d, float z_info)
{
    if (try_2d) return 1;
    return (z_info >= Z_INFO_MIN) ? 1 : 0;
}

/*============================================================================
 * sigma_z_of -- the Cramer-Rao bound of the HEIGHT (R7-M2 / P1-A)
 *
 * The two guards that used to end a solve (the singular step and
 * COND_MIN_RATIO) only look at the HORIZONTAL block of the normal matrix.
 * They cannot see a network whose anchors hardly differ in height: the
 * horizontal block of such a network is perfectly healthy, while the
 * vertical direction multiplies the noise by a hundred.  The fit then looks
 * good (a small residual) and is half a metre off.
 *
 * So the height needs a verdict of its own, and the verdict has to be a
 * physical quantity.  Hobs is the OBSERVABILITY matrix: the sum of the
 * outer products of the TDOA Jacobian rows with the OUTLIER weight only --
 * no noise weight.  It is the pure geometry of the network, and its
 * inverse says how many centimetres of height one centimetre of TDOA
 * noise costs:
 *
 *       sigma_z = sigma * sqrt((Hobs^-1)33)
 *
 * (Hobs^-1)33 is the top-left 2x2 minor over the determinant.  A matrix
 * that is not positive definite has no inverse in that sense: the vertical
 * direction is not determined at all, and the answer is an infinite
 * uncertainty.
 *
 * The noise scale sigma is the larger of
 *   - the noise the fit itself shows (its residuals), when the system has
 *     a degree of freedom to spare: three unknowns, so a fit of four or
 *     more measurements has one.  The residuals also carry the model
 *     error, which makes the estimate CONSERVATIVE.
 *   - the nominal noise of the system (DL_TDOA_SIGMA_TDOA_CM), which is
 *     all there is when the system is exactly determined: with three
 *     measurements the residual is zero whatever the noise is.
 *
 * This replaced cond3_of(), the ratio between the pivots of the Cholesky
 * factorisation of the normal matrix.  That number was not a measure of
 * the height at all: it is the product of the horizontal information and
 * the VERTICAL IGNORANCE, so it is LARGEST exactly where the horizontal
 * geometry is best -- the middle of the room -- and it refused the best
 * positions of a network and accepted the worst ones.
 *==========================================================================*/
static float sigma_z_of(const float Hobs[3][3], float rms, uint8_t used_count)
{
    float a = Hobs[0][0], b = Hobs[0][1], c = Hobs[0][2];
    float d = Hobs[1][0], e = Hobs[1][1], f = Hobs[1][2];
    float gh = Hobs[2][0], i = Hobs[2][1], h22 = Hobs[2][2];
    float det, minor, h33, sigma;

    det = a * (e * h22 - f * i) - b * (d * h22 - f * gh) + c * (d * i - e * gh);
    minor = a * e - b * d;
    if (!(det > SING_THRESH) || !(minor > 0.0f))
        return 1e30f;      /* the vertical direction is not determined */

    sigma = DL_TDOA_SIGMA_TDOA_CM;
    if (used_count > 3u && rms > 0.0f)
    {
        /* The residuals of the fit over the degrees of freedom it has
         * left: (used_count - 1) residuals for three unknowns. */
        float sumsq = rms * rms * (float)(used_count - 1u);
        float s = sqrtf(sumsq / (float)(used_count - 3u));
        if (s > sigma) sigma = s;
    }

    h33 = minor / det;
    if (!(h33 > 0.0f)) return 1e30f;
    return sigma * sqrtf(h33);
}

/*============================================================================
 * solve_3x3 — Cramer's rule for H * x = g  (H is 3x3, g and x are 3x1)
 * Returns 0 on success, -1 if near-singular.
 *============================================================================*/
static int solve_3x3(float H[3][3], const float g[3], float x[3])
{
    float det;
    float a, b, c, d, e, f, gh, i;

    a = H[0][0]; b = H[0][1]; c = H[0][2];
    d = H[1][0]; e = H[1][1]; f = H[1][2];
    { float _gh = H[2][0]; gh = _gh; }
    { float _i  = H[2][1]; i  = _i; }
    /* H[2][2] used directly below */

    det = a * (e * H[2][2] - f * i)
        - b * (d * H[2][2] - f * gh)
        + c * (d * i - e * gh);

    if (fabsf(det) < SING_THRESH)
        return -1;

    /* Cramer's rule: x_k = det(H_k) / det(H) where H_k replaces column k with g */
    {
        float inv = 1.0f / det;
        float h22 = H[2][2];

        x[0] = (g[0] * (e * h22 - f * i)
              + b * (f * g[2] - g[1] * h22)
              + c * (g[1] * i - e * g[2])) * inv;

        x[1] = (a * (g[1] * h22 - f * g[2])
              + g[0] * (f * gh - d * h22)
              + c * (d * g[2] - g[1] * gh)) * inv;

        x[2] = (a * (e * g[2] - g[1] * i)
              + b * (g[1] * gh - d * g[2])
              + g[0] * (d * i - e * gh)) * inv;
    }

    return 0;
}

/*============================================================================
 * gn_eval — the fit at ONE position
 *
 *   Fills the normal matrix, the gradient and the residuals of the TDOA
 *   measurements at the position (x, y, z), with the outlier weights and
 *   the noise priors as they are at this moment.
 *
 *   It is a function of its own because the VERDICT on the geometry has to
 *   be taken at the position that is PUBLISHED.  The matrix of the last
 *   step belongs to the position BEFORE that step, and a 3D iteration that
 *   took a wild step would otherwise be judged at a place it never
 *   reached.
 *============================================================================*/
static void gn_eval(const dl_anchor_entry_t *anchors,
                    const float *tdoa_cm,
                    uint8_t n,
                    const float *prior_w,
                    float *weight,
                    float x, float y, float z,
                    float H[3][3], float Hobs[3][3], float g[3],
                    float res[DL_MAX_ANCHORS],
                    float *rms_out, float *w_rms_out, uint8_t *used_out)
{
    float r[DL_MAX_ANCHORS];
    float rms = 0.0f, weighted_rms = 0.0f;
    uint8_t used_count = 0;
    int k;

    for (k = 0; k < 3; k++)
    {
        H[k][0] = H[k][1] = H[k][2] = 0.0f;
        Hobs[k][0] = Hobs[k][1] = Hobs[k][2] = 0.0f;
        g[k] = 0.0f;
    }
    for (k = 0; k < (int)DL_MAX_ANCHORS; k++) res[k] = 0.0f;

    /* the ranges */
    for (k = 0; k < (int)n; k++)
    {
        float dx = x - (float)anchors[k].x_cm;
        float dy = y - (float)anchors[k].y_cm;
        float dz = z - (float)anchors[k].z_cm;
        r[k] = sqrtf(dx * dx + dy * dy + dz * dz);
        if (r[k] < 1.0f) r[k] = 1.0f;
    }

    /* the residuals and the Jacobian (the measurements of weight 0 are
     * skipped) */
    for (k = 1; k < (int)n; k++)
    {
        float pred, pw, w, we;
        float dx0, dy0, dz0, dxk, dyk, dzk;
        float J0, J1, J2;

        if (weight[k] < 0.5f) continue;

        pred = r[k] - r[0];
        res[k] = pred - tdoa_cm[k];

        /* Two independent things carry a weight here:
         *
         *   weight[k]  -- the OUTLIER state of this iteration.  It is
         *                 demoted by the residual test and it is what the
         *                 inlier count reads.  It must stay a separate
         *                 array: it carries state between the iterations.
         *   prior_w[k] -- the NOISE WEIGHT the caller measured for this
         *                 measurement (R3).  It is constant across the
         *                 iterations and it says how much this TDOA is
         *                 worth, not whether it is an outlier.
         *
         * Folding the prior into weight[] would corrupt both: the
         * demotion "weight *= 0.5" would then also halve the prior, and
         * the inlier test "weight >= 0.999" would stop counting a
         * perfectly clean but noisy measurement as an inlier.
         *
         * The prior enters the NORMAL EQUATIONS only.  The residual
         * scale (w_rms) that the outlier test and the convergence test
         * read is left on its own scale, so a quiet anchor cannot make
         * the iteration stop early and a noisy one cannot widen the
         * outlier threshold until the outliers are accepted. */
        pw = prior_w ? prior_w[k] : 1.0f;
        if (!(pw > 0.0f)) pw = 0.0f;   /* also kills a NaN */
        /* A weight of zero means the caller dropped the measurement
         * outright (its noise was too large to be worth anything).  It is
         * dropped here too, and it is not counted as a used measurement --
         * counting it would let the residual of a dropped measurement
         * drag the fit around. */
        if (pw <= 0.0f) { weight[k] = 0.0f; continue; }
        w = weight[k];
        we = w * pw;
        rms += res[k] * res[k];
        /* The weighted RMS is the scale of the FIT.  It is built from the
         * outlier weight alone, not from the prior: the prior says how
         * much a measurement is worth, and a measurement that is worth
         * little must not be allowed to widen the outlier threshold until
         * the real outliers are accepted -- and a dominant anchor must
         * not be able to hide its own outlier behind its own weight.
         *
         * For the unweighted call (prior == NULL) this is bit-for-bit
         * the old behaviour. */
        weighted_rms += (res[k] * res[k]) * w;
        used_count++;

        /* Jacobian row for anchor k relative to anchor 0 */
        dx0 = (x - (float)anchors[0].x_cm) / r[0];
        dy0 = (y - (float)anchors[0].y_cm) / r[0];
        dz0 = (z - (float)anchors[0].z_cm) / r[0];
        dxk = (x - (float)anchors[k].x_cm) / r[k];
        dyk = (y - (float)anchors[k].y_cm) / r[k];
        dzk = (z - (float)anchors[k].z_cm) / r[k];

        J0 = dxk - dx0;
        J1 = dyk - dy0;
        J2 = dzk - dz0;

        H[0][0] += J0 * J0 * we;
        H[0][1] += J0 * J1 * we;
        H[0][2] += J0 * J2 * we;
        H[1][1] += J1 * J1 * we;
        H[1][2] += J1 * J2 * we;
        H[2][2] += J2 * J2 * we;
        /* The OBSERVABILITY matrix (R7-M2 / P1-A): the same Jacobian rows,
         * but with the OUTLIER weight only -- no noise weight.  It is the
         * pure geometry, so its inverse says how many centimetres of
         * height one centimetre of TDOA noise costs. */
        Hobs[0][0] += J0 * J0 * w;
        Hobs[0][1] += J0 * J1 * w;
        Hobs[0][2] += J0 * J2 * w;
        Hobs[1][1] += J1 * J1 * w;
        Hobs[1][2] += J1 * J2 * w;
        Hobs[2][2] += J2 * J2 * w;
        g[0] -= J0 * res[k] * we;
        g[1] -= J1 * res[k] * we;
        g[2] -= J2 * res[k] * we;
    }

    /* fill the lower triangle */
    H[1][0] = H[0][1];
    H[2][0] = H[0][2];
    H[2][1] = H[1][2];
    Hobs[1][0] = Hobs[0][1];
    Hobs[2][0] = Hobs[0][2];
    Hobs[2][1] = Hobs[1][2];

    {
        float denom = (float)(used_count > 0 ? used_count - 1 : 1);
        *rms_out = sqrtf(rms / denom);
        *w_rms_out = sqrtf(weighted_rms / denom);
    }
    *used_out = used_count;
}

/*============================================================================
 * gn_rms_at -- the scale of the fit at ONE position, and nothing else
 *
 *   The line search of the 3D branch needs the residual scale of a trial
 *   position, not its normal matrix: one evaluation of the ranges and of
 *   the residuals is enough, and it is much cheaper than a full gn_eval.
 *============================================================================*/
static float gn_rms_at(const dl_anchor_entry_t *anchors,
                        const float *tdoa_cm,
                        uint8_t n,
                        const float *prior_w,
                        const float *weight,
                        float x, float y, float z)
{
    float r[DL_MAX_ANCHORS];
    float weighted_rms = 0.0f;
    uint8_t used_count = 0;
    int k;

    for (k = 0; k < (int)n; k++)
    {
        float dx = x - (float)anchors[k].x_cm;
        float dy = y - (float)anchors[k].y_cm;
        float dz = z - (float)anchors[k].z_cm;
        r[k] = sqrtf(dx * dx + dy * dy + dz * dz);
        if (r[k] < 1.0f) r[k] = 1.0f;
    }

    for (k = 1; k < (int)n; k++)
    {
        float pw, w, res;
        if (weight[k] < 0.5f) continue;
        pw = prior_w ? prior_w[k] : 1.0f;
        if (!(pw > 0.0f)) pw = 0.0f;
        if (pw <= 0.0f) continue;
        w = weight[k];
        res = (r[k] - r[0]) - tdoa_cm[k];
        weighted_rms += (res * res) * w;
        used_count++;
    }

    {
        float denom = (float)(used_count > 0 ? used_count - 1 : 1);
        return sqrtf(weighted_rms / denom);
    }
}

/*============================================================================
 * gn_cap_step -- the TRUST REGION of the iteration
 *
 *   A single step may not carry the tag further than the radius of the
 *   trust region.  The vertical direction of a TDOA system is weak
 *   whenever the anchors hang at similar heights, and a weak direction
 *   turns the Gauss-Newton step into a wild excursion: the measured
 *   iteration went from z = 62 cm (the right answer) to 341 cm, then to
 *   -61 cm, then to 1486 cm -- and the fit got worse at every one of those
 *   steps.
 *
 *   R7-M2 / P1-B: the cap is applied to the HORIZONTAL branch as well.
 *   The horizontal step has no weak vertical direction to blame, but a COLD
 *   START is a long way from the tag: the iteration begins at the centroid
 *   of the anchors, and the first Gauss-Newton step out of the centroid can
 *   be metres long.
 *
 *   dim is the number of components that are actually moved: 2 for the
 *   horizontal solve (the height stays where it is), 3 for the full one.
 *
 *   Returns 1 when the cap actually shortened the step, 0 when the step
 *   was already short enough.  The horizontal branch uses that to decide
 *   whether the line search is needed (see gn_solve).
 *============================================================================*/
static int gn_cap_step(float *delta, int dim, float trust)
{
    float ln = 0.0f;
    int i;
    for (i = 0; i < dim; i++) ln += delta[i] * delta[i];
    ln = sqrtf(ln);
    if (ln > trust && ln > 0.0f)
    {
        float sc = trust / ln;
        for (i = 0; i < dim; i++) delta[i] *= sc;
        return 1;
    }
    return 0;
}

/*============================================================================
 * gn_trust_grow -- the trust region follows the step that was taken
 *
 *   R7-M2 / P0-A: a FIXED radius of 30 cm makes a cold start physically
 *   impossible.  The iteration begins at the centroid of the anchors, which
 *   can be 20 m away from the tag, and 30 cm x 12 iterations is 3.6 m of
 *   travel -- the iteration cannot get there, and it stops in the middle of
 *   the room with a residual of tens of centimetres (the measured error at
 *   the far corner of a 7 m grid was 392 cm).
 *
 *   So the region grows with the step that was actually taken: while the
 *   iteration is still far away the steps are long and the region has to
 *   let them through; near the solution the steps are short and the region
 *   shrinks back to DL_TDOA_STEP_MAX_CM on its own.  The LINE SEARCH is
 *   what keeps the growing region honest: a step that does not improve the
 *   fit is rejected and halved, so the region can only grow along a
 *   descent direction.
 *
 *   DL_TDOA_TRUST_MAX_CM is the ceiling: no step is ever longer than that,
 *   whatever the iteration believes.
 *============================================================================*/
static float gn_trust_grow(float trust, float used)
{
    if (used * 2.0f > trust) trust = used * 2.0f;
    if (trust > DL_TDOA_TRUST_MAX_CM) trust = DL_TDOA_TRUST_MAX_CM;
    return trust;
}

/*============================================================================
 * gn_backtrack -- the LINE SEARCH of the iteration
 *
 *   The step is only taken when it makes the fit better; a step that does
 *   not is halved and tried again, up to DL_TDOA_BACKTRACKS times.  When
 *   even the smallest step does not improve the fit, the iteration stands
 *   on a local minimum and stops there.  The fit therefore never gets worse
 *   than the seed it started from -- and that is what makes it safe to
 *   publish a position.
 *
 *   R7-M2 / P1-B: the HORIZONTAL branch uses this too.  The same argument
 *   applies there: a step that makes the fit worse is a step in the wrong
 *   direction, and taking it anyway is how a cold start walks away from the
 *   answer.
 *
 *   The trial position is (x + delta[0], y + delta[1], z + delta[2]).  In the
 *   horizontal solve delta[2] is zero, so the height stays where it is.
 *
 *   Returns 1 when the step (possibly shortened) may be taken, 0 when the
 *   iteration has reached a local minimum.
 *============================================================================*/
static int gn_backtrack(const dl_anchor_entry_t *anchors,
                        const float *tdoa_cm,
                        uint8_t n,
                        const float *prior_w,
                        const float *weight,
                        float *delta,
                        float x, float y, float z,
                        float w_rms)
{
    int bt;
    for (bt = 0; bt < (int)DL_TDOA_BACKTRACKS; bt++)
    {
        float trial = gn_rms_at(anchors, tdoa_cm, n, prior_w, weight,
                                x + delta[0], y + delta[1], z + delta[2]);
        if (trial <= w_rms) return 1;
        delta[0] *= 0.5f;
        delta[1] *= 0.5f;
        delta[2] *= 0.5f;
    }
    return 0;
}

/*============================================================================
 * gn_solve — ONE Gauss-Newton run, started from a given seed
 *
 *   anchors[]   : N anchor positions (id, x_cm, y_cm, z_cm)
 *   tdoa_cm[]   : N-1 TDOA values in cm, relative to anchor 0
 *   prior_w[]   : the noise weight of each measurement (R3), indexed like
 *                 anchors[]; NULL means "no noise information", every
 *                 measurement then counts exactly once.  It multiplies the
 *                 weight of the measurement in the normal equations; it is
 *                 NOT the outlier state, which lives in its own array.
 *   use_2d      : solve in the horizontal plane only (z is not solved for)
 *   x0/y0/z0    : the seed of the iteration
 *   n_used_out  : number of surviving TDOA measurements (may be NULL)
 *   z_info_out  : the share of the normal matrix that belongs to the
 *                 vertical direction, i.e. how much the height was
 *                 actually determined by the measurements (may be NULL)
 *   sigma_z_out : the Cramer-Rao bound of the HEIGHT at the published
 *                 position, in centimetres (may be NULL).  It is only
 *                 meaningful for a 3D solve: in the horizontal one the
 *                 height is not solved for at all.
 *   conv_out    : 1 when the iteration CONVERGED, 0 when it did not
 *                 (may be NULL).  R7-M2 / P0-B: the iteration converges
 *                 when it stops because it has nothing left to do (the
 *                 step became negligible, the residual stopped moving, or
 *                 it stood on a local minimum).  It does NOT converge when
 *                 it runs out of iterations while it is still moving --
 *                 that is the cold-start candidate of the review, which
 *                 stopped 3.9 m from the truth.
 *
 *   Returns 0 on success, -1 on a singular matrix.
 *============================================================================*/
static int gn_solve(const dl_anchor_entry_t *anchors,
                    const float *tdoa_cm,
                    uint8_t num_anchors,
                    const float *prior_w,
                    int use_2d,
                    float x0, float y0, float z0,
                    float *x_out, float *y_out, float *z_out,
                    float *rms_out,
                    uint8_t *n_used_out, float *z_info_out,
                    float *sigma_z_out,
                    uint8_t *conv_out)
{
    float x = x0, y = y0, z = z0;
    int iter, k;
    uint8_t n = num_anchors;

    /* Outlier tracking: each measurement's weight (0 = rejected) */
    float weight[DL_MAX_ANCHORS];
    for (k = 0; k < DL_MAX_ANCHORS; k++) weight[k] = 1.0f;

    float prev_rms = 1e9f;
    int diverge_count = 0;
    /* Was the last POSITION UPDATE made with a singular normal matrix? */
    int last_step_singular = 0;
    /* R7-M2 / P0-B: the length of the last position update, and whether
     * the iteration stopped because it had nothing left to do. */
    float last_step = 0.0f;
    int   settled = 0;
    /* R7-M2 / P0-A: the radius of the trust region.  It starts at
     * DL_TDOA_STEP_MAX_CM and grows with the step that was actually taken
     * (gn_trust_grow), so that a cold start can cross the room; near the
     * solution the steps are short and it shrinks back on its own. */
    float trust = DL_TDOA_STEP_MAX_CM;

    /* The normal matrix, the gradient and the residuals of the CURRENT
     * position. */
    float H[3][3], Hobs[3][3], g[3];
    float res[DL_MAX_ANCHORS];
    float rms = 0.0f, w_rms = 0.0f;
    uint8_t used_count = 0;

    /* The normal matrix of the FINAL position -- the position that is
     * actually published.  See the verdict at the end of the function. */
    float Hlast[3][3], Hlast_obs[3][3];
    float last_z_info = 0.0f;
    float cond_ratio = 0.0f;
    float sigma_z = 0.0f;

    /* 3. Gauss-Newton iteration with outlier rejection */
    for (iter = 0; iter < MAX_ITER; iter++)
    {
        /* 3a/3b/3c. The fit at the current position. */
        gn_eval(anchors, tdoa_cm, n, prior_w, weight, x, y, z,
                H, Hobs, g, res, &rms, &w_rms, &used_count);

        /* 3d. Outlier rejection: update weights based on residuals */
        if (iter > 0 && used_count >= 3)
        {
            for (k = 1; k < (int)n; k++)
            {
                if (weight[k] < 0.5f) continue;
                float thresh = OUTLIER_THRESH * w_rms;
                if (thresh < 1.0f) thresh = 1.0f;
                if (fabsf(res[k]) > thresh)
                {
                    weight[k] *= 0.5f;
                    if (weight[k] < MIN_WEIGHT_KEEP) weight[k] = 0.0f;
                }
            }
        }

        /* 3e. Adaptive damping: track diverging iterations */
        float damp = DAMP_FACTOR;
        if (rms > prev_rms && iter > 0)
        {
            diverge_count++;
            if (diverge_count >= 2) damp = DAMP_DIVERGING;
        }
        else
        {
            diverge_count = 0;
        }

        /* 3f. Early exit: RMS improvement below threshold */
        if (iter > 0 && fabsf(prev_rms - w_rms) < CONV_DIFF_THRESH)
        {
            /* The fit stopped moving: the iteration has settled. */
            settled = 1;
            break;
        }

        /* 3g. Solve */
        {
            float H2[3][3], g2[3];
            float det;
            uint8_t r1, c1;

            if (use_2d)
            {
                for (r1 = 0; r1 < 2; r1++)
                    for (c1 = 0; c1 < 2; c1++)
                        H2[r1][c1] = H[r1][c1];
                g2[0] = g[0]; g2[1] = g[1];

                det = H2[0][0] * H2[1][1] - H2[0][1] * H2[1][0];
                if (fabsf(det) < SING_THRESH)
                {
                    /* The normal matrix is singular: the measurements do not
                     * determine the position in one direction (the classic
                     * case is the tag standing on the line through the
                     * anchors, where the two TDOA equations have parallel
                     * gradients).
                     *
                     * The OLD code added 1e-3 to the diagonal and carried on.
                     * That turns the step into a tiny nudge, so the solution
                     * stays wherever the seed was — and one of the seeds is
                     * the anchor centroid.  The fit was then published as a
                     * position, with a small residual and a good quality
                     * score, while being up to a metre off.  The iteration
                     * is still kept alive below (a bad step can be
                     * recovered from), but the singularity is remembered and
                     * the run is FAILED if the last step still used one. */
                    last_step_singular = 1;
                    H2[0][0] += 1e-3f; H2[1][1] += 1e-3f;
                    det = H2[0][0] * H2[1][1] - H2[0][1] * H2[1][0];
                }
                else
                {
                    last_step_singular = 0;
                }

                float inv = 1.0f / det;
                float delta[3];
                int capped;
                delta[0] = (g2[0] * H2[1][1] - H2[0][1] * g2[1]) * inv;
                delta[1] = (H2[0][0] * g2[1] - g2[0] * H2[1][0]) * inv;
                delta[2] = 0.0f;   /* the horizontal solve does not move z */

                delta[0] *= damp;
                delta[1] *= damp;

                /* R7-M2 / P1-B: the horizontal branch gets the SAME trust
                 * region as the 3D one.  Until now only the 3D branch had
                 * it, so a cold start in the horizontal plane could take a
                 * step that was metres long -- and the far corner of a grid
                 * was hundreds of centimetres off because of it.
                 *
                 * The line search (gn_backtrack) is the shared helper too,
                 * but it is applied ONLY when the cap actually shortened the
                 * step -- that is, when the iteration is far away and the
                 * model wants a big move.  A short step (the iteration is
                 * near the minimum) is taken as it is: the line search
                 * would only slow the convergence down, and the measured
                 * cost of doing so was a worse tail in the scenarios with
                 * inconsistent data (the clock-drift scenario lost 4 % of
                 * its RMS error and 14 % of its worst error that way). */
                capped = gn_cap_step(delta, 2, trust);

                if (!last_step_singular && capped)
                {
                    if (!gn_backtrack(anchors, tdoa_cm, n, prior_w, weight,
                                      delta, x, y, z, w_rms))
                    {
                        /* A local minimum: the iteration has nothing left to
                         * try, so it has settled. */
                        settled = 1;
                        break;
                    }
                }
                /* When the normal matrix was SINGULAR the step is the
                 * regularised one, and the line search would only shrink it
                 * further.  It is taken as it is, so that a later iteration
                 * can recover from the singularity -- as the old code did. */

                x += delta[0];
                y += delta[1];

                last_step = sqrtf(delta[0] * delta[0] + delta[1] * delta[1]);
                trust = gn_trust_grow(trust, last_step);
                if (last_step < CONV_THRESH)
                {
                    settled = 1;
                    break;
                }
            }
            else
            {
                for (r1 = 0; r1 < 3; r1++)
                    for (c1 = 0; c1 < 3; c1++)
                        H2[r1][c1] = H[r1][c1];
                g2[0] = g[0]; g2[1] = g[1]; g2[2] = g[2];

                float delta[3];
                if (solve_3x3(H2, g2, delta) != 0)
                    return -1;

                delta[0] *= damp;
                delta[1] *= damp;
                delta[2] *= damp;

                /* R7-M: TRUST REGION.  A single step may not carry the tag
                 * further than DL_TDOA_STEP_MAX_CM.  The vertical
                 * direction of a TDOA system is weak whenever the anchors
                 * hang at similar heights, and a weak direction turns the
                 * Gauss-Newton step into a wild excursion: the measured
                 * iteration went from z = 62 cm (the right answer) to
                 * 341 cm, then to -61 cm, then to 1486 cm -- and the fit
                 * got worse at every one of those steps.
                 *
                 * R7-M2 / P1-B: the cap and the line search below are
                 * SHARED with the horizontal branch (gn_cap_step and
                 * gn_backtrack).  The horizontal branch applies the line
                 * search only when the cap shortened the step; the 3D
                 * branch always applies it, as it has since R7-M. */
                gn_cap_step(delta, 3, trust);

                /* R7-M: BACKTRACKING.  The step is only taken when it
                 * makes the fit better; a step that does not is halved and
                 * tried again.  When even the smallest step does not
                 * improve the fit, the iteration stands on a local minimum
                 * and stops there.  The fit therefore never gets worse
                 * than the seed it started from -- and that is what makes
                 * it safe to publish a HEIGHT. */
                if (!gn_backtrack(anchors, tdoa_cm, n, prior_w, weight,
                                  delta, x, y, z, w_rms))
                {
                    /* A local minimum: the iteration has nothing left to
                     * try, so it has settled. */
                    settled = 1;
                    break;   /* a local minimum: do not wander off it */
                }

                x += delta[0];
                y += delta[1];
                z += delta[2];

                last_step = sqrtf(delta[0]*delta[0] + delta[1]*delta[1]
                                  + delta[2]*delta[2]);
                trust = gn_trust_grow(trust, last_step);
                if (last_step < CONV_THRESH)
                {
                    settled = 1;
                    break;
                }
            }
        }

        prev_rms = w_rms;
    }

    /* ── The verdict on the geometry ──────────────────────────────────────
     *
     * The evaluation is repeated HERE, at the position that is actually
     * published.  The old code judged the normal matrix of the LAST STEP,
     * which is the matrix of the position BEFORE that step: a 3D iteration
     * that took a wild step therefore published a position that no verdict
     * had ever been taken on.  (That is how a height of 19 metres could
     * be published as a valid 3D fix.)
     *
     * Three things are checked here, and all of them end in the solve
     * FAILING rather than in a number being returned:
     *
     * 1. The last position update used a SINGULAR normal matrix.  That is
     *    the "the iteration had nothing to work with" case: the answer is
     *    the seed, and the seed is the anchor centroid.
     *
     * 2. The horizontal normal matrix is badly CONDITIONED: the weakest
     *    direction carries less than COND_MIN_RATIO of the information, so
     *    the noise in that direction is amplified far beyond what a
     *    position is worth.  The fit stays plausible-looking (a small
     *    residual) while being half a metre off.
     *
     * 3. (R7-M) The WHOLE matrix is badly conditioned.  The two checks
     *    above judge the horizontal block only, so they cannot see a
     *    network whose anchors stand nearly at the same height: the
     *    horizontal block is healthy there and the vertical direction
     *    multiplies the noise by a hundred all the same.
     *
     * The evaluation is repeated at the FINAL position first: the published
     * position is the one AFTER the last step, so the geometry has to be
     * judged there. */
    gn_eval(anchors, tdoa_cm, n, prior_w, weight, x, y, z,
            Hlast, Hlast_obs, g, res, &rms, &w_rms, &used_count);
    {
        float tr3 = Hlast[0][0] + Hlast[1][1] + Hlast[2][2];
        last_z_info = (tr3 > 0.0f) ? (Hlast[2][2] / tr3) : 0.0f;
    }
    {
        float tr  = Hlast[0][0] + Hlast[1][1];
        float det = Hlast[0][0] * Hlast[1][1] - Hlast[0][1] * Hlast[1][0];
        float disc = tr * tr - 4.0f * det;
        if (disc < 0.0f) disc = 0.0f;
        {
            float lmin = 0.5f * (tr - sqrtf(disc));
            cond_ratio = (tr > 1e-12f) ? (lmin / tr) : 0.0f;
        }
    }
    if (last_step_singular)
        return -1;
    if (cond_ratio < COND_MIN_RATIO)
        return -1;
    /* R7-M2 / P1-A: the height is judged by its OWN uncertainty -- the
     * Cramer-Rao bound of the height at the published position.  The old
     * judge (cond3_of) was the ratio between the pivots of the Cholesky
     * factorisation, which is the product of the horizontal information and
     * the VERTICAL IGNORANCE: it is largest exactly where the horizontal
     * geometry is best, so it refused the best positions of a network and
     * accepted the worst ones.
     *
     * Only the DEGENERATE case ends the attempt: an observability matrix
     * that is not positive definite means the vertical direction is not
     * determined at all, and the horizontal attempt takes over -- the
     * multi-start always has it lined up -- and the caller is told which
     * of the two produced the answer (DL_SOLVE_MODE_*).
     *
     * A height that is merely UNCERTAIN does not end the solve: the 3D
     * fit is still the better fit, and only its height is not published
     * (the caller decides that, from sigma_z). */
    if (!use_2d) {
        sigma_z = sigma_z_of(Hlast_obs, rms, used_count);
        if (sigma_z >= 1e29f)
            return -1;
    }

    *x_out = x;
    *y_out = y;
    *z_out = z;
    *rms_out  = w_rms;
    /* The count is the number of INLIER TDOA measurements (anchor k against
     * the reference anchor 0).  The reference itself produces no
     * measurement, so it is not counted -- the caller can compare this
     * against (num_anchors - 1) to get the inlier ratio.
     *
     * An anchor whose residual blew through the outlier threshold keeps a
     * weight of 0.5: it still contributes to the fit, but it is NOT an
     * inlier.  Counting it as one made the host's inlier ratio read 100%
     * while a measurement had just been flagged as an outlier, so the
     * quality score was optimistic exactly when it should not have been. */
    {
        uint8_t clean = 0;
        for (k = 1; k < (int)n; k++) {
            if (weight[k] >= 0.999f) clean++;
        }
        if (n_used_out)  *n_used_out  = clean;
    }
    if (z_info_out)  *z_info_out  = last_z_info;
    if (sigma_z_out) *sigma_z_out = sigma_z;
    /* R7-M2 / P0-B: the CONVERGENCE verdict.
     *
     * The iteration converged when it stopped because it had nothing left
     * to do: the step became negligible, the residual stopped moving, or
     * it stood on a local minimum.  It did NOT converge when it ran out
     * of its twelve iterations while it was still moving -- that is the
     * cold-start candidate of the review, which stopped 3.9 m from the
     * truth with a residual of 142 cm and passed every other gate.
     *
     * The step length is what tells the two apart: an iteration that ran
     * out of budget but whose last step was already negligible was
     * standing still (it had settled), one whose last step was still
     * large was on its way somewhere. */
    if (conv_out) {
        *conv_out = (settled || (last_step < DL_TDOA_CONV_STEP_CM)) ? 1u : 0u;
    }
    return 0;
}

/*============================================================================
 * tdoa_solve — multi-start Gauss-Newton
 *
 *   anchors[]   : N anchor positions (id, x_cm, y_cm, z_cm)
 *   toa_dtu[]   : N TOA timestamps in DWT time units (toa_dtu[0] = beacon)
 *   num_anchors : total anchors (N ≥ 3 for 2D, N ≥ 4 for 3D)
 *   x/y/z_cm_out: output position in cm
 *   rms_out     : final RMS residual in cm
 *   n_inlier_out: number of surviving TDOA measurements (may be NULL)
 *   mode_out    : which branch produced the answer (may be NULL) --
 *                 DL_SOLVE_MODE_3D, _2D_COPLANAR, _2D_FEW or
 *                 _2D_FALLBACK.  It is only written on success.
 *
 *   Returns  1 on success AND the height carries information,
 *            0 on success but the height carries NO information
 *              (coplanar anchors, or fewer than four distinct anchors),
 *           -1 on a geometry that cannot support a position (singular or
 *              badly conditioned normal matrix, coincident anchors, or a
 *              residual outside the physical range of the geometry),
 *           -2 on too few anchors.
 *
 *   The caller MUST NOT read the height as a measured one when the return
 *   value is 0 -- in that case the height is the plane of the anchors and
 *   is only a placeholder.
 *
 *   P2-11: the seed decides whether the iteration finds the right minimum.
 *   The tag moves a few centimetres between two rounds, so the PREVIOUS
 *   frame's solution is a far better seed than the centroid of the anchors
 *   — and the centroid is kept as a second start, so that one bad previous
 *   solution cannot trap the iteration in a local minimum for ever.  The
 *   start with the smaller residual wins.
 *============================================================================*/

/* The last solution, used as the seed of the next solve.
 *
 * This seed belongs to the SINGLE-NETWORK entry point tdoa_solve().  The
 * multi-zone tag must NOT use it: every zone is an independent anchor set
 * with its own coordinates, so the solution of zone A must never be the
 * starting point of zone B.  For that case the caller owns the seed and
 * calls tdoa_solve_seeded() with one seed per zone. */
static dl_tdoa_seed_t s_global_seed = { 0.0f, 0.0f, 0.0f, 0u };

/*============================================================================
 * tdoa_solve_seeded_w -- the noise-weighted entry point (R3)
 *
 *   prior_weight[] : one weight per measurement, indexed like anchors[]
 *                    (index 0 is the reference anchor and carries no
 *                    measurement, so its value is ignored).  A weight of
 *                    0 drops the measurement out of the fit; 1 is the
 *                    neutral weight; a larger value says the measurement is
 *                    worth more than the others.
 *
 *   The weights are NORMALISED to a mean of 1 over the measurements before
 *   they are used.  That keeps the scale of the fit unchanged: the residual
 *   and the outlier threshold are absolute numbers (centimetres), so a set
 *   of weights that all happened to be 0.001 would otherwise shrink every
 *   residual and make the iteration stop early on a bad fit.
 *
 *   The weights are also CLAMPED to [PRIOR_W_MIN, PRIOR_W_MAX] after the
 *   normalisation: one anchor with a very small sigma must not be able to
 *   carry the whole fit on its own, and one anchor with a very large sigma
 *   must not be able to be dragged along by the others.
 *============================================================================*/
#define PRIOR_W_MIN  0.05f
#define PRIOR_W_MAX 20.0f

/*============================================================================
 * solve_attempt -- ONE attempt of the multi-start, in one plane
 *
 *   try_2d : 0 = the 3D solve, 1 = the horizontal solve (the height is then
 *            FIXED at the plane of the anchors)
 *
 *   The attempt has two starts: the previous solution (when the caller has
 *   one) and the centroid of the anchors.  The start with the smaller
 *   residual wins.  A start whose result is not usable is dropped:
 *
 *     - the iteration failed (singular or badly conditioned),
 *     - the vertical direction carried too little information for a 3D
 *       result to be read as a measured height (Z_INFO_MIN),
 *     - (R7-M2 / P0-B) the iteration did not converge,
 *     - (R7-M2 / P0-B) the residual is over the absolute gate.
 *
 *   Returns 0 when an answer was found, -1 when the attempt produced none.
 *   rej_out says WHY the attempt produced none (DL_TDOA_REJ_*).
 *============================================================================*/
static int solve_attempt(const dl_anchor_entry_t *anchors,
                          const float *tdoa_cm,
                          uint8_t n,
                          const float *prior_n,
                          float rms_limit,
                          int try_2d,
                          int seed_valid,
                          float seed_x, float seed_y, float seed_z,
                          float cx, float cy, float cz,
                          float *x_out, float *y_out, float *z_out,
                          float *rms_out, uint8_t *n_used_out,
                          float *z_info_out, float *sigma_z_out,
                          uint8_t *rej_out, uint8_t *conv_out,
                          float *rej_rms_out)
{
    float best_rms = 0.0f;
    int have = 0;
    int s;
    /* R7-M2 / P0-B: the convergence verdict of the candidate that won. */
    uint8_t best_conv = 1;

    if (rej_out) *rej_out = DL_TDOA_REJ_NONE;
    if (conv_out) *conv_out = 1;
    if (rej_rms_out) *rej_rms_out = 0.0f;

    for (s = 0; s < 2; s++)
    {
        float sx, sy, sz;
        float tx, ty, tz, tr, tzi, tsz;
        uint8_t tu, tc;

        if (s == 0)
        {
            if (!seed_valid) continue;
            sx = seed_x; sy = seed_y;
            /* In the horizontal solve the height is FIXED at the anchor
             * plane, so it is seeded with cz and not with the previous
             * height: the residuals and the reported height then agree.
             * (Before this the solve ran with the seed's height and only
             * the REPORTED height was replaced afterwards, so the position
             * that came out did not satisfy the height that was published
             * with it.) */
            sz = try_2d ? cz : seed_z;
        }
        else
        {
            sx = cx; sy = cy; sz = cz;
        }

        if (gn_solve(anchors, tdoa_cm, n, prior_n, try_2d,
                     sx, sy, sz,
                     &tx, &ty, &tz, &tr, &tu, &tzi, &tsz, &tc) != 0)
            continue;
        if (!z_result_usable(try_2d, tzi))
            continue;

        if (!have || tr < best_rms)
        {
            best_rms = tr;
            best_conv = tc;
            have = 1;
            *x_out = tx; *y_out = ty; *z_out = tz;
            *rms_out = tr;
            *n_used_out = tu;
            *z_info_out = tzi;
            *sigma_z_out = tsz;
        }
    }

    if (!have)
    {
        if (rej_out) *rej_out = DL_TDOA_REJ_NONE;
        return -1;
    }

    /* R7-M2 / P0-B: the ABSOLUTE RESIDUAL GATE.  The residual of a fit
     * that is not a fit is the one thing that cannot be argued with: a
     * candidate whose residual is metres is the aftermath of a failed
     * iteration, whatever its geometry says.  It is thrown away HERE, so
     * that the gain test never gets to compare it with the horizontal
     * reference.
     *
     * The gate is for the 3D candidate only.  The horizontal fit has the
     * height FIXED at the plane of the anchors, so its residual carries
     * the height error of the tag: it is tens of centimetres even for a
     * perfectly good position (24.5 cm in the four-anchor network of the
     * host test), and a 30 cm bound would refuse half of the good
     * horizontal fixes. */
    if (!try_2d && !(best_rms <= rms_limit))
    {
        if (rej_out) *rej_out = DL_TDOA_REJ_RMS;
        if (rej_rms_out) *rej_rms_out = best_rms;
        return -1;
    }

    /* The convergence verdict of the candidate that won. */
    if (conv_out) *conv_out = best_conv;

    return 0;
}

/*============================================================================
 * solve_core -- the solve of ONE frame
 *
 * It is the body of tdoa_solve_seeded_w(), split out so that the tracked
 * solve (tdoa_solve_tracked, R7-M3 / P0-M3) can ask it for the Cramer-Rao
 * bound of the height as well: the state machine of the height needs the
 * number, not only the verdict.
 *
 *   sigma_z_out receives the bound of the height at the published position
 *   (0 for a horizontal fit, where the height is not observed at all).
 *==========================================================================*/
static int solve_core(const dl_anchor_entry_t *anchors,
                      const uint64_t *toa_dtu,
                      uint8_t num_anchors,
                      dl_tdoa_seed_t *seed,
                      const float *prior_weight,
                      float *x_cm_out, float *y_cm_out, float *z_cm_out,
                      float *rms_out,
                      uint8_t *n_inlier_out,
                      uint8_t *mode_out,
                      float *sigma_z_out,
                      uint8_t *no_converge_out,
                      uint8_t *rej3_out,
                      float *rej3_rms_out)
{
    float tdoa_cm[DL_MAX_ANCHORS];
    /* The normalised prior weights.  NULL means "no noise information" and
     * every measurement then counts exactly once. */
    float prior_n[DL_MAX_ANCHORS];
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float cx = 0.0f, cy = 0.0f, cz = 0.0f;
    /* The seed of the primary start.  A NULL seed means "no previous
     * solution" -- the solve then starts at the centroid, exactly like a
     * first-ever solve. */
    float seed_x = 0.0f, seed_y = 0.0f, seed_z = 0.0f;
    int   seed_valid = 0;
    int k, j;
    uint8_t n = num_anchors;
    int use_2d = 0;
    int z_valid = 0;
    /* The largest distance between two anchors: no TDOA can exceed it. */
    float spread = 0.0f;
    /* R7-M: the geometry of the vertical direction. */
    float dz_spread = 0.0f;   /* the height spread of the anchors */
    int   coplanar  = 0;      /* the anchors all stand at the same height */
    int   few_anchors = 0;    /* fewer than four distinct anchors */
    int   mode = DL_SOLVE_MODE_3D;
    /* R7-M2 / P0-B: the noise of the measurements and the bound of the
     * residual that follows from it. */
    float sigma_model = DL_TDOA_SIGMA_TDOA_CM;
    float rms_limit   = DL_TDOA_RMS_ABS_MAX_CM;
    /* The diagnostic: a candidate of this frame was refused because it
     * had not converged. */
    uint8_t no_converge = 0;
    /* R7-M2 / P0-B: the diagnostic of the 3D candidate that the ABSOLUTE
     * RESIDUAL GATE threw away -- why it was thrown away and how big its
     * residual was.  It is a diagnostic only: the frame itself is not
     * refused, the horizontal candidate takes over. */
    uint8_t rej3_reason = DL_TDOA_REJ_NONE;
    float   rej3_rms = 0.0f;

    if (mode_out) *mode_out = DL_SOLVE_MODE_3D;
    if (no_converge_out) *no_converge_out = 0;
    if (rej3_out) *rej3_out = DL_TDOA_REJ_NONE;
    if (rej3_rms_out) *rej3_rms_out = 0.0f;

    if (seed) {
        seed_x     = seed->x_cm;
        seed_y     = seed->y_cm;
        seed_z     = seed->z_cm;
        seed_valid = seed->valid ? 1 : 0;
    }

    /* Two anchors make ONE TDOA, and one TDOA cannot place a tag in a
     * plane.  The old guard was "n < 2", which let a two-anchor call
     * through: the system was underdetermined, the normal matrix was
     * singular, and the answer came back as a position with an infinite
     * residual.  (The tag never made such a call — it checks n_valid < 3
     * itself — but the solver is a public API and must not hand out a
     * position it cannot justify.) */
    if (n < 3)
        return -2;

    /* 0b. Normalise the caller's noise weights.
     *
     * The weights arrive as 1/sigma^2 in units of 1/cm^2, so their absolute
     * scale depends on the sigma the tag measured and carries no meaning of
     * its own.  What matters is their RATIO: a TDOA measured with a sigma
     * of 5 cm should count ten times as much as one with a sigma of 50 cm.
     *
     * The mean is therefore forced to 1.  Without it a set of weights that
     * all happen to be small would shrink every weighted residual, and the
     * convergence test ("the weighted RMS stopped moving") would stop the
     * iteration while the fit was still far from the answer -- the fit
     * would quietly get worse the quieter the network was.
     *
     * The clamp afterwards bounds how much a single anchor can dominate:
     * an anchor with a very small sigma is worth up to PRIOR_W_MAX times
     * the average one, but not more.  Without the clamp one lucky anchor
     * could carry the whole fit and the position would then be decided by
     * that anchor alone.
     */
    for (k = 0; k < DL_MAX_ANCHORS; k++) prior_n[k] = 1.0f;
    if (prior_weight) {
        float sum = 0.0f;
        int cnt = 0;
        for (k = 1; k < (int)n; k++) {
            float w = prior_weight[k];
            if (!(w > 0.0f)) w = 0.0f;   /* also kills a NaN */
            prior_n[k] = w;
            if (w > 0.0f) { sum += w; cnt++; }
        }
        if (cnt > 0 && sum > 0.0f) {
            float mean = sum / (float)cnt;
            for (k = 1; k < (int)n; k++) {
                if (prior_n[k] <= 0.0f) continue;
                float w = prior_n[k] / mean;
                if (w < PRIOR_W_MIN) w = PRIOR_W_MIN;
                if (w > PRIOR_W_MAX) w = PRIOR_W_MAX;
                prior_n[k] = w;
            }
        } else {
            /* Every measurement was dropped: there is nothing to fit. */
            for (k = 1; k < (int)n; k++) prior_n[k] = 0.0f;
        }
    }

    /* 0c. The noise the MEASUREMENTS carry, and the ABSOLUTE RESIDUAL GATE
     * (R7-M2 / P0-B).
     *
     * The normalisation above threw the absolute scale of the weights
     * away -- on purpose, because the fit only cares about their RATIO.
     * The gate needs the scale back: it is the noise of the measurements
     * that says how large a residual is still a fit.
     *
     * The weights are 1/sigma^2, so the effective sigma of the set is
     * sqrt(count / sum) -- the same number the tag computes for its
     * quality score (sigma_eff).  With no noise information at all the
     * nominal noise of one TDOA is used instead. */
    {
        float sum = 0.0f;
        int cnt = 0;
        if (prior_weight) {
            for (k = 1; k < (int)n; k++) {
                float w = prior_weight[k];
                if (!(w > 0.0f)) continue;
                sum += w; cnt++;
            }
        }
        if (cnt > 0 && sum > 0.0f)
            sigma_model = sqrtf((float)cnt / sum);
        else
            sigma_model = DL_TDOA_SIGMA_TDOA_CM;
    }
    /* rms <= max(DL_TDOA_RMS_ABS_MAX_CM, K * sigma_model) */
    rms_limit = DL_TDOA_RMS_ABS_MAX_CM;
    if (DL_TDOA_RMS_ABS_SIGMA_K * sigma_model > rms_limit)
        rms_limit = DL_TDOA_RMS_ABS_SIGMA_K * sigma_model;

    /* 1. Convert TDOA to cm */
    {
        uint64_t ref = toa_dtu[0];
        for (k = 1; k < (int)n; k++)
        {
            int64_t diff = (int64_t)(toa_dtu[k] - ref);
            tdoa_cm[k] = (float)diff * CM_PER_DTU;
        }
    }

    /* 2. Centroid of the anchors — the neutral seed */
    {
        float sx = 0, sy = 0, sz = 0;
        for (k = 0; k < (int)n; k++)
        {
            sx += (float)anchors[k].x_cm;
            sy += (float)anchors[k].y_cm;
            sz += (float)anchors[k].z_cm;
        }
        cx = sx / (float)n;
        cy = sy / (float)n;
        cz = sz / (float)n;
    }

    /* 2b. The geometry has to be able to carry a position.
     *
     * Two anchors that stand at the same spot produce the SAME TDOA
     * equation, so they carry no information that the first one did not
     * already carry.  A set of four anchors of which three stand together
     * is therefore a TWO-anchor system wearing a four-anchor hat: the
     * normal matrix is singular, the step vanishes, and the answer stays
     * on the seed — the anchor centroid.  The old code published that.
     *
     * So the number of DISTINCT positions is what counts, not the number
     * of anchors. */
    {
        int n_distinct = 0;
        for (k = 0; k < (int)n; k++)
        {
            int dup = 0;
            for (j = 0; j < k; j++)
            {
                float dx = (float)anchors[k].x_cm - (float)anchors[j].x_cm;
                float dy = (float)anchors[k].y_cm - (float)anchors[j].y_cm;
                float dz = (float)anchors[k].z_cm - (float)anchors[j].z_cm;
                if (dx * dx + dy * dy + dz * dz
                    < COINCIDENT_CM * COINCIDENT_CM) { dup = 1; break; }
            }
            if (!dup) n_distinct++;
        }
        /* Two independent TDOAs are the minimum for a horizontal fix. */
        if (n_distinct < 3)
            return -1;
        /* A 3D fit needs three independent equations, i.e. four distinct
         * anchors.  With fewer, the horizontal solve is the only one that
         * can work. */
        if (n_distinct < 4) {
            use_2d = 1;
            few_anchors = 1;
        }
    }

    /* 2c. The largest distance between two anchors.  It is the physical
     * bound of every TDOA, so it is also the bound of a meaningful
     * residual. */
    for (k = 0; k < (int)n; k++)
    {
        for (j = k + 1; j < (int)n; j++)
        {
            float dx = (float)anchors[k].x_cm - (float)anchors[j].x_cm;
            float dy = (float)anchors[k].y_cm - (float)anchors[j].y_cm;
            float dz = (float)anchors[k].z_cm - (float)anchors[j].z_cm;
            float d = sqrtf(dx * dx + dy * dy + dz * dz);
            if (d > spread) spread = d;
        }
    }

    /* 3. 2D or 3D?
     *
     *    R7-M: the solve is 3D by DEFAULT.  The old code forced the
     *    horizontal plane whenever fewer than five anchors took part
     *    ("if (n < 5) use_2d = 1"), and the deployment does not look like
     *    that: the anchors hang at DIFFERENT heights, so the height is
     *    real information that the old rule threw away.  With exactly four
     *    anchors the system is exactly determined, so a noisy TDOA is
     *    fitted exactly -- the residual stays near zero while the position
     *    is off (measured on the host simulation: 5 cm of TDOA noise ->
     *    94 cm of position error).  That is a price worth paying for a
     *    height that is MEASURED instead of pinned: the pinned height (the
     *    plane of the anchors) was off by the whole distance between the
     *    tag and that plane.
     *
     *    What is left of the old rule is the geometric NECESSITY: a 3D fit
     *    needs three independent equations, i.e. four distinct anchors
     *    (see 2b).  And a 3D fit needs the anchors not to be coplanar --
     *    see 3a below.
     *
     *    The vertical direction is NOT judged here by a height spread: a
     *    spread threshold cannot express "the height is observable" (see
     *    the comment on Z_INFO_MIN).  It is judged in three places instead:
     *    here, on the GEOMETRY (3a: are the anchors coplanar at all?),
     *    after the iteration, on the information the vertical direction
     *    actually carried (Z_INFO_MIN, z_result_usable), and -- since
     *    R7-M2 / P1-A -- on the UNCERTAINTY of the height itself
     *    (sigma_z_of: the Cramer-Rao bound of the height at the published
     *    position). */

    /* 3a. Are the anchors coplanar?
     *
     *     Coplanar anchors cannot observe the height AT ALL.  Every
     *     distance from the tag to a coplanar anchor depends on the height
     *     only through (z - z_plane)^2, so the whole set of TDOAs is the
     *     same for the tag at z and for the tag at 2*z_plane - z.  A 3D
     *     solve on such a network therefore converges to ONE of the two
     *     mirror positions -- confidently, with a small residual, and
     *     wrong.
     *
     *     The height is not measurable here, so it is CONSTRAINED: the
     *     horizontal solve (stable, the vertical column simply does not
     *     exist) gives x and y, and the height is the plane of the
     *     anchors.  That is what the 2D path already does.
     *
     *     The test is the spread of the anchor heights: a network whose
     *     anchors stand within DL_TDOA_COPLANAR_DZ_CM of each other in
     *     height is treated as coplanar.  The coordinates come from the
     *     anchors themselves -- the tag learns them from the beacons --
     *     so the solver needs no side channel for this. */
    {
        float zmin = 0.0f, zmax = 0.0f;
        for (k = 0; k < (int)n; k++)
        {
            float az = (float)anchors[k].z_cm;
            if (k == 0) { zmin = az; zmax = az; }
            else {
                if (az < zmin) zmin = az;
                if (az > zmax) zmax = az;
            }
        }
        dz_spread = zmax - zmin;
        coplanar = (dz_spread < DL_TDOA_COPLANAR_DZ_CM) ? 1 : 0;
    }
    if (coplanar)
        use_2d = 1;

    /* 4. Multi-start: the previous solution and the centroid.
     *
     *    When the 3D system turns out to be singular the whole solve is
     *    repeated in the horizontal plane.  That is not a rare corner:
     *    with a tag INSIDE the polygon of the anchors the rows of the
     *    TDOA Jacobian are nearly parallel, the normal matrix is
     *    ill-conditioned, and the old code returned -1 — the tag printed
     *    NO position at all for a four-anchor network.
     *
     *    R7-M: the same fallback now also carries the case "the 3D fit was
     *    badly conditioned" and the case "the vertical direction
     *    carried too little information" (z_result_usable).  The caller
     *    learns which of the two attempts produced the answer, so a
     *    fallback can be told apart from a network that never had a height
     *    to give.
     *
     *    R7-M2 / P1-A: the case "the height was observed, but not well
     *    enough to publish" (sigma_z_of) does NOT go through the fallback.
     *    The 3D fit is still the better fit, so the 3D position is kept and
     *    the height is simply not published as a measurement -- the caller
     *    is told through the return value (0) and the mode (3D). */
    {
        float bx = 0.0f, by = 0.0f, bz = 0.0f, br = 0.0f;
        int have = 0;
        int used_2d = use_2d;
        uint8_t bn = 0;
        float bzi = 0.0f, bsz = 0.0f;
        /* R7-M2 / P0-B: why a candidate was refused. */
        uint8_t rej2 = DL_TDOA_REJ_NONE, rej3 = DL_TDOA_REJ_NONE;
        /* R7-M2 / P0-B: the convergence verdict of each attempt
         * (a diagnostic, not a refusal). */
        uint8_t conv2 = 1, conv3 = 1;
        /* R7-M2 / P0-B: the residual of the 3D candidate that the gate
         * threw away (0 when no candidate was thrown away). */
        float rej3_rms_local = 0.0f;

        if (use_2d)
        {
            /* The geometry does not allow a 3D fit at all: the anchors are
             * coplanar, or there are fewer than four distinct ones. */
            if (solve_attempt(anchors, tdoa_cm, n, prior_n, rms_limit, 1,
                              seed_valid, seed_x, seed_y, seed_z,
                              cx, cy, cz,
                              &bx, &by, &bz, &br, &bn, &bzi, &bsz,
                              &rej2, &conv2, NULL) != 0)
                return -1;
            if (!conv2) no_converge = 1;
            have = 1;
            used_2d = 1;
        }
        else
        {
            float x3 = 0.0f, y3 = 0.0f, z3 = 0.0f, r3 = 0.0f;
            float zi3 = 0.0f, sz3 = 0.0f;
            uint8_t n3 = 0;
            float x2 = 0.0f, y2 = 0.0f, z2 = 0.0f, r2 = 0.0f;
            float zi2 = 0.0f, sz2 = 0.0f;
            uint8_t n2 = 0;
            int have3, have2;

            /* BOTH attempts are run: the 3D one and the horizontal
             * reference.  The height is only published when the 3D fit
             * explains the data clearly better than the hypothesis "the
             * height is the plane of the anchors" -- otherwise the height
             * was not OBSERVED, it was ASSUMED, and the assumption is
             * published as a fallback (DL_SOLVE_MODE_2D_FALLBACK).
             *
             * R7-M2 / P0-B: both attempts pass through the ABSOLUTE
             * RESIDUAL GATE and the CONVERGENCE GATE first (inside
             * solve_attempt), so the gain test below only ever compares
             * candidates that fit the data.  A 3D candidate with a
             * residual of 142 cm is not compared with the horizontal
             * reference -- it is thrown away, and the horizontal attempt
             * takes over. */
            have3 = (solve_attempt(anchors, tdoa_cm, n, prior_n, rms_limit, 0,
                                    seed_valid, seed_x, seed_y, seed_z,
                                    cx, cy, cz,
                                    &x3, &y3, &z3, &r3, &n3, &zi3, &sz3,
                                    &rej3, &conv3, &rej3_rms_local) == 0);
            have2 = (solve_attempt(anchors, tdoa_cm, n, prior_n, rms_limit, 1,
                                    seed_valid, seed_x, seed_y, seed_z,
                                    cx, cy, cz,
                                    &x2, &y2, &z2, &r2, &n2, &zi2, &sz2,
                                    &rej2, &conv2, NULL) == 0);
            /* R7-M2 / P0-B: the CONVERGENCE VERDICT IS A DIAGNOSTIC, NOT A
             * REFUSAL.  A candidate whose iteration did not settle inside
             * MAX_ITER is still a candidate: refusing it would break the
             * cold start, because the very first frame of a zone is
             * started from the centroid and needs ~15 iterations, while
             * MAX_ITER is 12.  Every frame would be refused, the seed
             * would never be established, and every later frame would be a
             * cold start as well.  The verdict is therefore reported
             * through the NO_CONVERGE diagnostic bit only. */
            if (have3 && !conv3) no_converge = 1;

            if (have3 && have2)
            {
                /* The GAIN TEST.  The constant DL_TDOA_3D_GAIN_SQ says how
                 * much better the 3D fit has to be before its height is
                 * read as a measurement. */
                if (r3 * r3 <= DL_TDOA_3D_GAIN_SQ * r2 * r2 + 0.25f)
                {
                    bx = x3; by = y3; bz = z3; br = r3; bn = n3;
                    bzi = zi3; bsz = sz3;
                    used_2d = 0;
                }
                else
                {
                    bx = x2; by = y2; bz = z2; br = r2; bn = n2;
                    bzi = zi2; bsz = sz2;
                    used_2d = 1;
                }
                have = 1;
            }
            else if (have3)
            {
                bx = x3; by = y3; bz = z3; br = r3; bn = n3;
                bzi = zi3; bsz = sz3;
                used_2d = 0;
                have = 1;
            }
            else if (have2)
            {
                bx = x2; by = y2; bz = z2; br = r2; bn = n2;
                bzi = zi2; bsz = sz2;
                used_2d = 1;
                have = 1;
            }
            /* The convergence of the PUBLISHED candidate is a diagnostic
             * as well (the sim mirror reports it the same way). */
            if (used_2d) {
                if (!conv2) no_converge = 1;
            } else {
                if (!conv3) no_converge = 1;
            }
            /* R7-M2 / P0-B: the 3D candidate that the ABSOLUTE RESIDUAL
             * GATE threw away, and how big its residual was.  It is
             * reported, not acted upon: the frame is published by the
             * horizontal candidate.  This is the number that says "the
             * 3D fit was thrown away BEFORE the gain test", and it is
             * what the host test checks. */
            if (!have3 && rej3 != DL_TDOA_REJ_NONE)
            {
                rej3_reason = rej3;
                rej3_rms = rej3_rms_local;
            }
        }
        if (!have)
            return -1;

        /* The residual has to be a number, and it has to be a plausible
         * one: no TDOA between two anchors can be larger than the
         * distance between them, so a residual beyond that spread is not
         * a fit to this network but the aftermath of a failed one.  (The
         * degenerate runs produced a residual of 1e9 cm — an infinite
         * one — and it was published as a position with a good-looking
         * quality score.)
         *
         * (R7-M2 / P0-B) This is the LOOSE bound: the spread is metres.
         * The bound that actually bites is the absolute gate of
         * solve_attempt (rms <= max(30 cm, 3 sigma_model)), which every
         * candidate has already passed to get here. */
        if (!(br >= 0.0f) || !(br <= spread))
            return -1;

        /* Which of the two produced the answer?  (R7-M)
         *
         *   use_2d is the DECISION (did the geometry allow a 3D fit at
         *   all?), used_2d is the OUTCOME (which attempt produced the
         *   answer).  The difference between the two is the FALLBACK: the
         *   3D attempt was made and refused, so the horizontal one took
         *   over.  That is the one case the field has to be able to
         *   recognise -- it says the network's geometry was not fit for a
         *   3D fix, which no amount of waiting will change. */
        if (!used_2d)
            mode = DL_SOLVE_MODE_3D;
        else if (!use_2d)
            mode = DL_SOLVE_MODE_2D_FALLBACK;
        else if (few_anchors)
            mode = DL_SOLVE_MODE_2D_FEW;
        else
            mode = DL_SOLVE_MODE_2D_COPLANAR;

        /* The height is meaningful only if the solve was a 3D one. */
        z_valid = used_2d ? 0 : 1;

        /* (R7-M2 / P1-A) The height is a MEASUREMENT only when its own
         * uncertainty is small enough.  The Cramer-Rao bound of the height
         * at the published position says how well the vertical direction
         * was observed; the old judge (the Cholesky pivot ratio) said
         * nothing of the sort and refused the best positions of a network.
         *
         * An uncertain height does NOT end the solve: the 3D fit is still
         * the better fit, so the 3D position AND the 3D height are kept --
         * only the height is not published as a measured one.  The mode
         * still says DL_SOLVE_MODE_3D, so the receiver can tell "the fit was
         * a 3D one whose height was too uncertain to publish" apart from
         * "the fit was a 2D one". */
        if (z_valid && bsz > DL_TDOA_SIGMA_Z_MAX_CM)
            z_valid = 0;

        x = bx; y = by; z = bz;

        /* Remember the solution as the seed of the next round -- in the
         * caller's seed, i.e. in the ONE that belongs to this network. */
        if (seed) {
            seed->x_cm = bx; seed->y_cm = by; seed->z_cm = bz;
            seed->valid = 1;
        }

        /* In the horizontal-plane solve the height carries no information:
         * the plane of the anchors.  The solve ran with that very height
         * as its seed, so the published x/y really do belong to it. */
        if (used_2d) z = cz;

        *rms_out = br;
        if (n_inlier_out) *n_inlier_out = bn;
        /* (R7-M3 / P0-M3) The bound of the height at the published
         * position: the state machine of the height needs the number. */
        if (sigma_z_out) *sigma_z_out = bsz;
    }

    *x_cm_out = x;
    *y_cm_out = y;
    *z_cm_out = z;
    if (mode_out) *mode_out = (uint8_t)mode;
    /* (R7-M2 / P0-B) The diagnostic of the frame: a candidate was refused
     * because its iteration had not converged. */
    if (no_converge_out) *no_converge_out = no_converge;
    /* (R7-M2 / P0-B) The diagnostic of the frame: the 3D candidate that the
     * absolute residual gate threw away, and how big its residual was. */
    if (rej3_out) *rej3_out = rej3_reason;
    if (rej3_rms_out) *rej3_rms_out = rej3_rms;
    /* 1 = solved and the height is meaningful, 0 = solved but the height
     * carries no information (coplanar anchors, or too few anchors for a
     * 3D fit) OR the height's own uncertainty was too large to publish it
     * as a measurement (R7-M2 / P1-A: sigma_z > DL_TDOA_SIGMA_Z_MAX_CM --
     * in that case the mode is still DL_SOLVE_MODE_3D, so the caller can
     * tell the two apart).  The caller must NOT read a height in the
     * second case as a measured one. */
    return z_valid ? 1 : 0;
}

/*============================================================================
 * tdoa_solve_seeded_w -- the noise-weighted solve of ONE frame
 *
 * The stateless solve: it knows the geometry and the measurements and
 * nothing else.  The tag uses tdoa_solve_tracked() (below), which is this
 * solve plus the state of the height; this entry point is kept for the
 * callers that do not care about the history (the host-side solver test)
 * and for the code that wants the plain, per-frame answer.
 *==========================================================================*/
int tdoa_solve_seeded_w(const dl_anchor_entry_t *anchors,
                        const uint64_t *toa_dtu,
                        uint8_t num_anchors,
                        dl_tdoa_seed_t *seed,
                        const float *prior_weight,
                        float *x_cm_out, float *y_cm_out, float *z_cm_out,
                        float *rms_out,
                        uint8_t *n_inlier_out,
                        uint8_t *mode_out)
{
    return solve_core(anchors, toa_dtu, num_anchors, seed, prior_weight,
                      x_cm_out, y_cm_out, z_cm_out, rms_out,
                      n_inlier_out, mode_out, NULL, NULL, NULL, NULL);
}

/*============================================================================
 * tdoa_solve_tracked -- the solve WITH the state of the height
 *
 * The plain solve is a function of ONE frame, and that is enough to answer
 * "where is the tag" -- but not "what does the height MEAN".  The
 * difference shows up as a jump: on the frame where the 3D fit is refused
 * the plain solve publishes the plane of the anchors as the height, and on
 * the next frame it publishes the measured height again.  In a warehouse
 * whose anchors hang at 245 cm and whose robot's tag is at 100 cm that is a
 * 145 cm jump at 20 Hz, on a tag that did not move at all, and the
 * consumer cannot tell it from the tag really moving.
 *
 * So the height gets a state of its own (dl_tdoa_track_t), owned by the
 * caller -- one per zone, next to the seed:
 *
 *   MEASURED   the height is measured, frame after frame,
 *   HELD       the height is the last MEASURED one: this frame could not
 *              measure it, and the last good height is much better than
 *              the plane of the anchors,
 *   REFERENCE  the height is the plane of the anchors: the honest answer
 *              when no height has ever been measured.
 *
 * The transitions are HYSTERETIC:
 *
 *   DL_TDOA_Z_ENTER_FRAMES good frames  ->  MEASURED
 *   DL_TDOA_Z_EXIT_FRAMES  bad frames   ->  out of MEASURED
 *
 * A single bad frame therefore does not throw the measured height away
 * (that is what made the jump), and a single good frame does not bring it
 * back (that is what made the mode flicker).
 *
 * The very first height that is ever measured is published at once: there
 * is nothing to hold, and the alternative is to publish the anchor plane
 * for a frame and then jump to the measurement.
 *
 * The MODE of the published frame is the mode of the state, not the mode of
 * the solve: inside the grace period (the 3D fit refused, but the state has
 * not flipped yet) the frame is still reported as a 3D one, with the height
 * flagged as HELD.  A single refused frame does not make the consumer see
 * a fallback that is not there.
 *==========================================================================*/
int tdoa_solve_tracked(const dl_anchor_entry_t *anchors,
                       const uint64_t *toa_dtu,
                       uint8_t num_anchors,
                       dl_tdoa_seed_t *seed,
                       const float *prior_weight,
                       dl_tdoa_track_t *track,
                       dl_tdoa_result_t *res)
{
    float x = 0.0f, y = 0.0f, z = 0.0f, rms = 0.0f, sigma_z = 0.0f;
    float rej3_rms = 0.0f;
    uint8_t n_inl = 0;
    uint8_t mode = DL_SOLVE_MODE_3D;
    uint8_t no_conv = 0;
    uint8_t rej3 = DL_TDOA_REJ_NONE;
    int ret;

    if (!track || !res) return -1;

    ret = solve_core(anchors, toa_dtu, num_anchors, seed, prior_weight,
                     &x, &y, &z, &rms, &n_inl, &mode, &sigma_z, &no_conv,
                     &rej3, &rej3_rms);
    if (ret < 0) return ret;

    res->x_cm = x;
    res->y_cm = y;
    res->rms_cm = rms;
    res->n_inlier = n_inl;
    res->sigma_z_cm = sigma_z;
    res->raw_mode = mode;
    res->mode = mode;
    res->z_valid = 0;
    res->z_held = 0;
    res->z_reference = 0;
    res->z_uncertain = 0;
    res->grace = 0;
    /* (R7-M2 / P0-B) The diagnostic: a candidate of this frame was refused
     * because its iteration had not converged. */
    res->no_converge = no_conv;
    /* (R7-M2 / P0-B) The diagnostic: the 3D candidate that the absolute
     * residual gate threw away (and how big its residual was). */
    res->rej3 = rej3;
    res->rej3_rms_cm = rej3_rms;

    {
        /* Is the height of THIS frame a measurement?
         *
         * (R7-M2 / P1-A) The 3D fit has to have run AND its Cramer-Rao
         * bound has to be small enough: a height that was observed badly is
         * not a measurement, however good the fit was. */
        int three_d    = (mode == DL_SOLVE_MODE_3D);
        int measurable = (three_d && sigma_z <= DL_TDOA_SIGMA_Z_MAX_CM);

        if (measurable) {
            if (track->good_run < 255u) track->good_run++;
            track->bad_run = 0;
        } else {
            if (track->bad_run < 255u) track->bad_run++;
            track->good_run = 0;
        }

        if (measurable) {
            if (track->z_hold_valid &&
                track->state != DL_TDOA_ZSTATE_MEASURED &&
                track->good_run < DL_TDOA_Z_ENTER_FRAMES) {
                /* The state is DEGRADED and this is the first good frame:
                 * one good frame is not a confirmation, so the height that
                 * was measured before is kept. */
                res->z_cm = track->z_hold_cm;
                res->z_held = 1;
            } else {
                /* A measured height: publish it and remember it. */
                track->state = DL_TDOA_ZSTATE_MEASURED;
                track->z_hold_cm = z;
                track->z_hold_valid = 1;
                res->z_cm = z;
                res->z_valid = 1;
            }
        } else {
            if (track->state == DL_TDOA_ZSTATE_MEASURED &&
                track->bad_run >= DL_TDOA_Z_EXIT_FRAMES) {
                track->state = DL_TDOA_ZSTATE_DEGRADED;
            }
            if (track->z_hold_valid) {
                /* (R7-M3 / P0-M3) The height was measured a moment ago and
                 * this frame cannot measure it: keep the measured height.
                 * This is the frame that used to jump to the plane of the
                 * anchors. */
                res->z_cm = track->z_hold_cm;
                res->z_held = 1;
                if (three_d) {
                    /* The 3D fit DID run, but its own height was too
                     * uncertain to be published: the flag says so next to
                     * the one that says what was published instead. */
                    res->z_uncertain = 1;
                }
            } else if (three_d) {
                /* (R7-M2 / P1-A) The 3D fit ran and its height is too
                 * uncertain to be published as a measurement.  There is no
                 * measured height to hold, so the height of the fit is
                 * published and the flag says what it is. */
                res->z_cm = z;
                res->z_uncertain = 1;
            } else {
                /* No height has ever been measured: the plane of the
                 * anchors is the honest answer. */
                res->z_cm = z;
                res->z_reference = 1;
            }

            /* The grace period: the 3D fit was refused (the gain test),
             * but the state has not flipped yet, so the frame is still
             * reported as a 3D one -- with the height flagged as HELD.
             * A fallback that lasts one frame is noise, not geometry. */
            if (mode == DL_SOLVE_MODE_2D_FALLBACK &&
                track->state == DL_TDOA_ZSTATE_MEASURED) {
                res->mode = DL_SOLVE_MODE_3D;
                res->grace = 1;
            }
        }
    }

    track->mode = res->mode;
    return 0;
}

/*============================================================================
 * tdoa_solve_seeded -- the plain entry point.
 *
 * It is the noise-weighted solve with no noise information: every
 * measurement counts exactly once, which is what the tag used to do
 * before the per-anchor sigma was measured (R3).  The signature is kept so
 * that the existing callers -- and the host-side solver test -- do not
 * change.
 *============================================================================*/
int tdoa_solve_seeded(const dl_anchor_entry_t *anchors,
                      const uint64_t *toa_dtu,
                      uint8_t num_anchors,
                      dl_tdoa_seed_t *seed,
                      float *x_cm_out, float *y_cm_out, float *z_cm_out,
                      float *rms_out,
                      uint8_t *n_inlier_out,
                      uint8_t *mode_out)
{
    return tdoa_solve_seeded_w(anchors, toa_dtu, num_anchors, seed, NULL,
                               x_cm_out, y_cm_out, z_cm_out, rms_out,
                               n_inlier_out, mode_out);
}

/*============================================================================
 * tdoa_solve -- the single-network entry point.
 *
 * It keeps the seed in a file-level static, which is what the tag used to
 * do for ALL of its zones at once.  The seed is now owned by the caller
 * (tdoa_solve_seeded); this wrapper exists for the single-network
 * callers and for the host-side solver test, whose signature must not
 * change.
 *============================================================================*/
int tdoa_solve(const dl_anchor_entry_t *anchors,
               const uint64_t *toa_dtu,
               uint8_t num_anchors,
               float *x_cm_out, float *y_cm_out, float *z_cm_out,
               float *rms_out,
               uint8_t *n_inlier_out,
               uint8_t *mode_out)
{
    return tdoa_solve_seeded(anchors, toa_dtu, num_anchors, &s_global_seed,
                             x_cm_out, y_cm_out, z_cm_out,
                             rms_out, n_inlier_out, mode_out);
}

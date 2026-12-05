/* F-16 fly-by-wire, functional reproduction of the Block 1-15 control laws.
 *
 * Longitudinal is a normal-acceleration command system, not a stick-to-
 * surface link: the stick asks for g, the loop delivers it, and an
 * angle-of-attack limiter takes authority away as alpha approaches the limit.
 *
 * THE LEAD TERM IS LOad-BEARING.  Limiting on alpha alone is stable in the
 * steady state and useless in a fast pull: the aircraft has enough pitch
 * inertia to sail 15 deg past the limit before the error signal grows enough
 * to stop it, ending up somewhere in the deep-stall region the tables do not
 * even cover.  Limiting on (alpha + T_LEAD * alphadot) starts the recovery
 * while alpha is still well short of the limit.  flight_test asserts a full
 * aft-stick snatch never exceeds 27 deg; delete the lead term and that test
 * fails at about 40 deg.
 */
#include "physics/fcs.h"
#include "core/config.h"
#include <math.h>

#define NZ_MAX        9.0
#define NZ_MIN       -3.0
#define ALPHA_LIM_CLEAN 25.2   /* deg, gear up */
#define ALPHA_LIM_GEAR  15.0   /* deg, gear down */
#define T_LEAD         0.60    /* s, AOA limiter lead */
#define K_AOA          2.0     /* g the ceiling drops per deg of exceedance */

/* Longitudinal gains.  Sized against the short-period dynamics at 250 m/s,
 * where the stabilator is worth about 15.9 deg/s^2 of pitch acceleration per
 * degree of deflection and the bare airframe sits at omega_sp = 1.3 rad/s,
 * zeta = 0.58.  Target is omega = 3 rad/s, zeta = 0.8.
 *
 * K_Q is the one to be careful with: the actuator pole is at 1/0.0495 =
 * 20 rad/s, so a rate loop gain much past ~5 /s starts chasing the actuator
 * instead of the airframe.  K_Q = 0.22 puts it at 3.5 /s.  An earlier value
 * of 2.4 gave a loop gain of 38 /s -- the aircraft tumbled to 180 deg alpha
 * on the first pull, which flight_test caught and eyeballing never would. */
#define K_NZ           1.6     /* deg of stabilator per g of error */
#define K_NZ_I         0.9
#define K_Q            0.22    /* deg of stabilator per deg/s of pitch rate */
#define NZ_INT_LIMIT   30.0

#define P_CMD_MAX    308.0     /* deg/s */
#define K_P            0.10    /* deg of aileron per deg/s of roll rate error */
/* Feedforward: aileron needed to sustain a commanded roll rate against roll
 * damping, Lp/Lda ~ 0.046 deg per deg/s.  Both terms scale with dynamic
 * pressure so the ratio holds up across the envelope.  Without it a
 * proportional-only loop droops to about 220 deg/s on a full-deflection
 * command instead of the 308 it was asked for. */
#define K_FF           0.046

#define K_R            0.85    /* yaw damper */
#define K_ARI          0.12    /* aileron-rudder interconnect */
#define K_BETA         1.10    /* sideslip suppression */
#define TAU_WASHOUT    1.0     /* s */

static double clampd(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void fcs_init(FcsState *s)
{
    s->nz_int = 0.0;
    s->alpha_prev = 0.0;
    s->alphadot = 0.0;
    s->r_washout = 0.0;
    s->initialised = 0;
}

void fcs_preload(FcsState *s, double de_trim, double alpha_deg)
{
    /* At trim the error and pitch rate are both zero, so the commanded
     * stabilator reduces to -(K_NZ_I * nz_int). */
    s->nz_int = -de_trim / K_NZ_I;
    s->nz_int = clampd(s->nz_int, -NZ_INT_LIMIT, NZ_INT_LIMIT);
    s->alpha_prev = alpha_deg;
    s->alphadot = 0.0;
    s->r_washout = 0.0;
    s->initialised = 1;
}

void fcs_update(FcsState *s, const FcsInput *in, double dt, FcsOutput *out)
{
    if (dt <= 0.0) dt = 1e-3;
    if (!s->initialised) { s->alpha_prev = in->alpha_deg; s->initialised = 1; }

    /* ---- alpha rate, low-pass filtered.  Raw differencing of alpha at the
     * physics rate is far too noisy to feed a limiter with K_AOA gain. */
    double raw = (in->alpha_deg - s->alpha_prev) / dt;
    double a_lp = dt / (0.05 + dt);
    s->alphadot += a_lp * (raw - s->alphadot);
    s->alpha_prev = in->alpha_deg;

    /* ---------------------------------------------------------- pitch axis */
    double nz_cmd = 1.0 + in->stick_pitch * (in->stick_pitch >= 0.0
                                             ? (NZ_MAX - 1.0)
                                             : (1.0 - NZ_MIN));
    nz_cmd = clampd(nz_cmd, NZ_MIN, NZ_MAX);

    double alim = in->gear_down ? ALPHA_LIM_GEAR : ALPHA_LIM_CLEAN;
    double alpha_eff = in->alpha_deg + T_LEAD * s->alphadot;
    out->limiter_active = 0;
    if (alpha_eff > alim) {
        /* Impose a CEILING on the command rather than subtracting from it.
         * Subtracting leaves the ceiling proportional to how hard the pilot
         * is pulling, so a full-aft-stick zoom settles into a stable stall at
         * whatever alpha makes (9 - K*excess) achievable -- about 29 deg here.
         * A ceiling that falls below 1 g forces an actual pushover no matter
         * what the stick is doing. */
        double ceiling = 1.0 - K_AOA * (alpha_eff - alim);
        if (ceiling < NZ_MIN) ceiling = NZ_MIN;
        if (nz_cmd > ceiling) nz_cmd = ceiling;
        out->limiter_active = 1;
    }

    double err = nz_cmd - in->nz;

    /* ---- GAIN SCHEDULING ON DYNAMIC PRESSURE.
     *
     * The longitudinal gains were sized for the short-period dynamics at
     * 250 m/s at sea level.  Control power scales with dynamic pressure, so at
     * 400 m/s down low the same gains drive a loop 2.5 times stiffer than the
     * one that was tuned, and a full aft-stick command overshoots its own 9 g
     * ceiling all the way to 12 -- which is the ultimate load factor, and the
     * aircraft comes apart in response to a demand the control laws had
     * already limited.
     *
     * The real aircraft schedules its gains for this reason and cannot be
     * overstressed by the stick inside the normal envelope.  Scheduled DOWNWARD
     * only: at or below the design point nothing changes, so every response
     * the handling suite pins stays exactly as tuned, and the schedule can only
     * ever make the loop less aggressive than it already was. */
    double q_ref = 0.5 * 1.225 * 250.0 * 250.0;
    double sched = 1.0;
    if (in->qbar > q_ref && in->qbar > 1.0) sched = q_ref / in->qbar;
    if (sched < 0.30) sched = 0.30;
    const double k_nz = K_NZ * sched, k_nz_i = K_NZ_I * sched, k_q = K_Q * sched;

    double q_deg = in->q * RAD_TO_DEG;
    double de;
    if (in->wow) {
        /* On the ground the g loop has nothing to hold -- nz is pinned near 1
         * by the struts, so the integrator would just wind up.  Run the stick
         * straight through to the stabilator so the pilot can rotate. */
        s->nz_int = 0.0;
        de = -in->stick_pitch * F16_DE_MAX + k_q * q_deg * 0.3;
    } else {
        /* SIGNS.  The two feedback paths pull opposite ways and must not
         * share a minus sign:
         *
         *   nz error  positive (wants more g) -> stabilator trailing edge UP
         *                                     -> NEGATIVE de
         *   pitch rate positive (nose rising) -> damping opposes it
         *                                     -> trailing edge DOWN
         *                                     -> POSITIVE de
         *
         * Folding K_Q inside the same negation turns the pitch damper into a
         * pitch DIVERGER.  It is not obvious in the trim state, where q is
         * zero, and it took a time history to see: the aircraft sat perfectly
         * still for twelve seconds and then wound itself up into a tumble. */
        double de_raw = -(k_nz * err + k_nz_i * s->nz_int) + k_q * q_deg;
        /* Anti-windup: keep integrating only while the surface is off its
         * stop, or while the error is trying to bring it back off. */
        int stuck = (de_raw <= -F16_DE_MAX && err > 0.0)
                 || (de_raw >=  F16_DE_MAX && err < 0.0);
        if (!stuck) {
            s->nz_int = clampd(s->nz_int + err * dt, -NZ_INT_LIMIT, NZ_INT_LIMIT);
        }
        de = -(k_nz * err + k_nz_i * s->nz_int) + k_q * q_deg;
    }
    out->de_cmd = clampd(de, -F16_DE_MAX, F16_DE_MAX);

    /* ----------------------------------------------------------- roll axis */
    double p_cmd = in->stick_roll * P_CMD_MAX;
    /* Roll authority tapers off at high alpha -- the real jet does this to
     * keep the aileron from driving departure. */
    if (in->alpha_deg > 15.0) {
        double f = 1.0 - (in->alpha_deg - 15.0) / 20.0;
        p_cmd *= clampd(f, 0.25, 1.0);
    }
    double perr = p_cmd - in->p * RAD_TO_DEG;
    /* dCl/d(aileron) is negative in the TP-1538 tables, so a positive roll
     * rate demand needs a negative aileron deflection. */
    double da = -(K_FF * p_cmd + K_P * perr);
    out->da_cmd = clampd(da, -F16_DA_MAX, F16_DA_MAX);

    /* ------------------------------------------------------------ yaw axis */
    /* Washout so the damper fights transient yaw rate but not a steady turn. */
    s->r_washout += (in->r * RAD_TO_DEG - s->r_washout) * (dt / TAU_WASHOUT);
    double r_hp = in->r * RAD_TO_DEG - s->r_washout;

    /* dCn/d(rudder) is negative, so positive rudder yaws left: damping a
     * positive (right) yaw rate calls for positive rudder.
     *
     * Sideslip feedback takes the opposite sign.  Positive beta means the
     * nose sits LEFT of the velocity vector, so nulling it needs a right yaw,
     * which is a NEGATIVE rudder.  Written as +K_BETA this is a positive
     * feedback loop -- survivable, because the airframe's own weathercock
     * stability is strong enough to cover for it, which is exactly why it
     * would never have been noticed in flight. */
    double dr = K_R * r_hp
              - in->pedal * F16_DR_MAX
              - K_BETA * in->beta_deg
              + K_ARI * out->da_cmd;
    out->dr_cmd = clampd(dr, -F16_DR_MAX, F16_DR_MAX);

    out->nz_cmd = nz_cmd;
    out->alpha_limit = alim;
}

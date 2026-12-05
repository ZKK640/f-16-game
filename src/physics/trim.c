/* Straight-and-level trim by Newton iteration on a numerical Jacobian.
 *
 * Three unknowns (alpha, stabilator, throttle) against three residuals
 * (udot, wdot, qdot).  The airframe is genuinely nonlinear -- the pitching
 * moment table has a pronounced flat spot near 15 deg alpha -- so the solver
 * damps its steps and gives up rather than wandering off the table.
 */
#include "physics/trim.h"
#include "core/config.h"
#include <math.h>
#include <string.h>

FlightState aircraft_derivative_openloop(const Aircraft *ac, const FlightState *s,
                                         double throttle, double brake, double steer);

static void build(FlightState *s, double alt, double V,
                  double alpha_deg, double de, double power, double fuel)
{
    memset(s, 0, sizeof *s);
    /* Carry the fuel load through: the memset above would otherwise trim the
     * aircraft at a weight it will never actually fly at. */
    s->fuel = fuel;
    double a = alpha_deg * DEG_TO_RAD;
    s->pos = v3(0.0, 0.0, -alt);
    s->vel = v3(V * cos(a), 0.0, V * sin(a));
    s->att = quat_from_euler(0.0, a, 0.0);   /* level flight path: theta = alpha */
    s->omega = v3(0, 0, 0);
    s->power = power;
    s->de = de;
    s->da = 0.0;
    s->dr = 0.0;
    s->gear = 0.0;
}

static void residuals(const Aircraft *ac, double alt, double V,
                      const double x[3], double f[3])
{
    double power = engine_power_command(x[2]);
    FlightState s;
    build(&s, alt, V, x[0], x[1], power, ac->s.fuel);
    FlightState d = aircraft_derivative_openloop(ac, &s, x[2], 0.0, 0.0);
    f[0] = d.vel.x;      /* axial acceleration   */
    f[1] = d.vel.z;      /* normal acceleration  */
    f[2] = d.omega.y;    /* pitching acceleration */
}

static int solve3(double A[3][3], double b[3], double out[3])
{
    /* Gaussian elimination with partial pivoting. */
    int p[3] = {0, 1, 2};
    for (int c = 0; c < 3; ++c) {
        int best = c; double bv = fabs(A[p[c]][c]);
        for (int r = c + 1; r < 3; ++r) {
            if (fabs(A[p[r]][c]) > bv) { bv = fabs(A[p[r]][c]); best = r; }
        }
        if (bv < 1e-14) return 0;
        int t = p[c]; p[c] = p[best]; p[best] = t;
        for (int r = c + 1; r < 3; ++r) {
            double m = A[p[r]][c] / A[p[c]][c];
            for (int k = c; k < 3; ++k) A[p[r]][k] -= m * A[p[c]][k];
            b[p[r]] -= m * b[p[c]];
        }
    }
    for (int r = 2; r >= 0; --r) {
        double sum = b[p[r]];
        for (int k = r + 1; k < 3; ++k) sum -= A[p[r]][k] * out[k];
        out[r] = sum / A[p[r]][r];
    }
    return 1;
}

int trim_level(Aircraft *ac, double alt_m, double vtrue_ms, TrimResult *out)
{
    const double fuel0 = ac->s.fuel;
    /* Scale the residuals so the three of them are comparable in magnitude:
     * accelerations in m/s^2 against an angular acceleration in rad/s^2. */
    const double w[3] = {1.0, 1.0, 30.0};
    double x[3] = {4.0, -2.0, 0.6};        /* alpha deg, de deg, throttle */
    double f[3];

    int ok = 0;
    for (int iter = 0; iter < 80; ++iter) {
        residuals(ac, alt_m, vtrue_ms, x, f);
        double err = 0.0;
        for (int i = 0; i < 3; ++i) err = fmax(err, fabs(f[i] * w[i]));
        if (err < 1e-7) { ok = 1; break; }

        double J[3][3];
        const double h[3] = {1e-4, 1e-4, 1e-5};
        for (int j = 0; j < 3; ++j) {
            double xp[3] = {x[0], x[1], x[2]};
            xp[j] += h[j];
            double fp[3];
            residuals(ac, alt_m, vtrue_ms, xp, fp);
            for (int i = 0; i < 3; ++i) J[i][j] = (fp[i] - f[i]) / h[j];
        }
        for (int i = 0; i < 3; ++i) { for (int j = 0; j < 3; ++j) J[i][j] *= w[i]; }

        double rhs[3] = {-f[0]*w[0], -f[1]*w[1], -f[2]*w[2]};
        double dx[3];
        if (!solve3(J, rhs, dx)) break;

        /* Damp the step: an undamped Newton step from a cold start likes to
         * throw alpha to 60 deg, where the tables are clamped and the
         * Jacobian goes to zero. */
        double lim[3] = {3.0, 4.0, 0.25};
        for (int i = 0; i < 3; ++i) {
            if (dx[i] >  lim[i]) dx[i] =  lim[i];
            if (dx[i] < -lim[i]) dx[i] = -lim[i];
            x[i] += dx[i];
        }
        if (x[0] < -9.0) x[0] = -9.0;
        if (x[0] > 44.0) x[0] = 44.0;
        if (x[1] < -F16_DE_MAX) x[1] = -F16_DE_MAX;
        if (x[1] >  F16_DE_MAX) x[1] =  F16_DE_MAX;
        if (x[2] < 0.0) x[2] = 0.0;
        if (x[2] > 1.0) x[2] = 1.0;
    }

    residuals(ac, alt_m, vtrue_ms, x, f);
    double err = 0.0;
    for (int i = 0; i < 3; ++i) err = fmax(err, fabs(f[i] * w[i]));

    out->alpha_deg = x[0];
    out->de_deg    = x[1];
    out->throttle  = x[2];
    out->residual  = err;
    out->converged = ok;

    if (ok) {
        build(&ac->s, alt_m, vtrue_ms, x[0], x[1], engine_power_command(x[2]), fuel0);
        fcs_init(&ac->fcs);
        /* Hand the control laws an integrator state that already holds the
         * trim stabilator, or the aircraft departs the moment it is released. */
        fcs_preload(&ac->fcs, x[1], x[0]);
        gear_init(&ac->gearstate);
        ac->wow = 0;
        PilotInput pi;
        memset(&pi, 0, sizeof pi);
        pi.throttle = x[2];
        aircraft_refresh_derived(ac, &pi);
    }
    return ok;
}

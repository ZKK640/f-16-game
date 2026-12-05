#include "physics/turbulence.h"
#include <math.h>
#include <string.h>

/* xorshift64*, so a run is reproducible without dragging in rand(). */
static uint64_t next_u64(uint64_t *s)
{
    uint64_t x = *s;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *s = x;
    return x * 2685821657736338717ULL;
}

static double uniform01(uint64_t *s)
{
    /* 53 significant bits, exactly like a double's mantissa. */
    return (double)(next_u64(s) >> 11) * (1.0 / 9007199254740992.0);
}

static double normal(Turbulence *t)
{
    if (t->has_spare) { t->has_spare = 0; return t->spare; }
    double u1, u2, r;
    do {
        u1 = uniform01(&t->rng) * 2.0 - 1.0;
        u2 = uniform01(&t->rng) * 2.0 - 1.0;
        r = u1 * u1 + u2 * u2;
    } while (r >= 1.0 || r == 0.0);
    double f = sqrt(-2.0 * log(r) / r);
    t->spare = u2 * f;
    t->has_spare = 1;
    return u1 * f;
}

double turb_sigma(TurbLevel level)
{
    switch (level) {
    case TURB_LIGHT:    return 1.5;
    case TURB_MODERATE: return 3.0;
    case TURB_SEVERE:   return 6.0;
    default:            return 0.0;
    }
}

void turb_init(Turbulence *t, uint64_t seed, TurbLevel level)
{
    memset(t, 0, sizeof *t);
    t->rng = seed ? seed : 0x9E3779B97F4A7C15ULL;
    t->level = level;
    /* Burn a few draws so different seeds decorrelate immediately. */
    for (int i = 0; i < 8; ++i) (void)next_u64(&t->rng);
}

/* Exact update for an OU process with time constant tau and stationary
 * standard deviation sigma.  Using the exact discrete form rather than an
 * Euler step means the variance is right at any step size -- an Euler
 * discretisation quietly scales the output with dt, so the turbulence would
 * change strength whenever the physics rate changed. */
static double ou_step(Turbulence *t, double x, double tau, double sigma, double dt)
{
    if (tau < 1e-3) tau = 1e-3;
    double a = exp(-dt / tau);
    double s = sigma * sqrt(1.0 - a * a);
    return x * a + s * normal(t);
}

V3 turb_update(Turbulence *t, double alt_agl, double V, double dt)
{
    if (t->level == TURB_OFF) return v3(0, 0, 0);
    if (V < 20.0) V = 20.0;
    if (alt_agl < 3.0) alt_agl = 3.0;

    double sigma = turb_sigma(t->level);

    /* Dryden scale lengths.  Above 600 m they settle at a constant; inside
     * the boundary layer the vertical scale collapses toward the height above
     * ground, which is what makes low-level turbulence feel sharper than the
     * same intensity at altitude. */
    double Lw, Luv;
    if (alt_agl >= 600.0) {
        Lw = Luv = 533.0;
    } else {
        double d = pow(0.177 + 0.000823 * alt_agl, 1.2);
        Lw  = alt_agl;
        Luv = alt_agl / d;
        if (Luv > 533.0) Luv = 533.0;
    }
    /* Vertical intensity drops off near the surface along with the scale. */
    double sw = (alt_agl >= 600.0) ? sigma
              : sigma * pow(0.177 + 0.000823 * alt_agl, 0.4);

    t->u = ou_step(t, t->u, Luv / V, sigma, dt);
    t->v = ou_step(t, t->v, Luv / V, sigma, dt);
    t->w = ou_step(t, t->w, Lw  / V, sw,    dt);

    /* NED: the w component is vertical, positive downward. */
    return v3(t->u, t->v, t->w);
}

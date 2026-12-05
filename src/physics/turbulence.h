#ifndef AB_TURBULENCE_H
#define AB_TURBULENCE_H

#include "physics/mathx.h"
#include <stdint.h>

/* Atmospheric turbulence, Dryden spectrum.
 *
 * Each gust component is generated as an Ornstein-Uhlenbeck process whose
 * time constant is the Dryden scale length divided by true airspeed.  That
 * reproduces the first-order Dryden shaping filter exactly and the
 * second-order lateral ones closely enough that nobody will tell the
 * difference from the cockpit, at a fraction of the state.
 *
 * The generator is seeded and deterministic: identical inputs give an
 * identical gust history, so a regression run is repeatable.
 */

typedef enum {
    TURB_OFF = 0,
    TURB_LIGHT,       /* sigma 1.5 m/s */
    TURB_MODERATE,    /* sigma 3.0 m/s */
    TURB_SEVERE,      /* sigma 6.0 m/s */
} TurbLevel;

typedef struct {
    uint64_t  rng;
    double    u, v, w;     /* current gust velocity, NED, m/s */
    TurbLevel level;
    double    spare;       /* cached second normal deviate */
    int       has_spare;
} Turbulence;

void turb_init(Turbulence *t, uint64_t seed, TurbLevel level);

/* Advance and return the wind velocity in NED.  Returns zero when off. */
V3   turb_update(Turbulence *t, double alt_agl_m, double V_ms, double dt);

double turb_sigma(TurbLevel level);

#endif

#ifndef AB_TRIM_H
#define AB_TRIM_H

#include "physics/flightmodel.h"

typedef struct {
    double alpha_deg;
    double de_deg;
    double throttle;
    double residual;   /* max |derivative| left over */
    int    converged;
} TrimResult;

/* Solve for straight-and-level unaccelerated flight: find the angle of
 * attack, stabilator setting and throttle that null udot, wdot and qdot at a
 * given altitude and true airspeed.  Returns 1 on convergence.
 *
 * On success the aircraft is left sitting at that trim point with its FCS
 * integrator preloaded, so it can be handed straight to aircraft_update. */
int trim_level(Aircraft *ac, double alt_m, double vtrue_ms, TrimResult *out);

#endif

#ifndef AB_GEAR_H
#define AB_GEAR_H

#include "physics/mathx.h"

typedef struct {
    double stroke[3];      /* strut compression, m: 0 = nose, 1 = left, 2 = right */
    int    contact[3];     /* this wheel is touching                              */
    double wow_timer;      /* debounce accumulator for weight-on-wheels           */
    int    wow;            /* latched weight-on-wheels                            */
} GearState;

typedef struct {
    V3 force;              /* body axes, N   */
    V3 moment;             /* body axes, N m */
} GearLoads;

void gear_init(GearState *g);

/* Fraction of the commanded nose-wheel steering angle that actually reaches
 * the wheel, as a function of groundspeed in m/s.  Exposed so the schedule can
 * be asserted directly: measuring it through the yawing moment cannot tell the
 * schedule apart from the tyre slip angle falling with speed on its own, and
 * the two look identical in a screenshot. */
double gear_nws_authority(double groundspeed);

/* Ground reaction for the three wheels.
 *   pos_ned/vel_body/att/omega  aircraft state
 *   ground_z_ned                terrain height as an NED z (negative up)
 *   extended                    0..1 gear extension fraction
 *   brake                       0..1 wheel brakes
 *   steer_rad                   nose wheel steering angle
 * Returns 1 if any wheel is in contact.
 */
int gear_loads(GearState *g, V3 pos_ned, V3 vel_body, Quat att, V3 omega,
               double ground_z_ned, double extended, double brake,
               double steer_rad, double dt, GearLoads *out);

#endif

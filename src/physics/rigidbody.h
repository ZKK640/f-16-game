#ifndef AB_RIGIDBODY_H
#define AB_RIGIDBODY_H

#include "physics/mathx.h"

/* Inertia tensor of a body with an x-z plane of symmetry:
 *
 *        [  Ixx   0   -Ixz ]
 *    I = [   0   Iyy   0   ]
 *        [ -Ixz   0    Izz ]
 *
 * The sign on Ixz is the aerospace convention (product of inertia defined as
 * +integral(xz dm), entering the tensor negated).  Getting it backwards leaves
 * symmetric flight untouched and only corrupts roll-yaw coupling, which is
 * why flight_test checks a rolling pull-up rather than straight flight.
 */
typedef struct { double Ixx, Iyy, Izz, Ixz; } Inertia;

/* I * w */
V3 rb_Iw(const Inertia *I, V3 w);

/* Solve I * wdot = M for wdot. */
V3 rb_solve(const Inertia *I, V3 M);

/* Quaternion rate for body rates w, given attitude q (body <- reference). */
Quat rb_qdot(Quat q, V3 w);

#endif

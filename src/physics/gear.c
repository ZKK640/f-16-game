/* Tricycle landing gear ground reaction.
 *
 * Each wheel is an oleo strut (spring + damper, compression only) plus a tyre
 * patch that rolls freely fore-aft, resists sideways with a cornering
 * stiffness, and brakes on command.  Nothing exotic, but two details matter:
 *
 *  - Weight-on-wheels is LATCHED with hysteresis.  A wheel that leaves the
 *    ground for 40 ms over a bump does not clear the flag.  Without this the
 *    takeoff roll produces a stutter of airborne/not-airborne transitions and
 *    anything gated on WOW -- gear retraction logic, the FCS gain set --
 *    flickers with it.
 *  - Struts are stiff enough that the ground reaction is the fastest thing in
 *    the simulation.  flight_test pins the static equilibrium so a future
 *    change to the integrator step cannot quietly destabilise it.
 */
#include "physics/gear.h"
#include "core/config.h"
#include <math.h>

/* Oleo: sized for ~0.14 m static compression on the mains at model weight. */
#define K_MAIN   290000.0    /* N/m  */
#define C_MAIN    42000.0    /* N s/m, ~0.6 critical */
#define K_NOSE   120000.0
#define C_NOSE    18000.0
#define STROKE_MAX 0.40

#define MU_ROLL   0.025      /* rolling resistance */
#define MU_BRAKE  0.55       /* dry concrete, anti-skid limited */
#define C_TYRE    9.0        /* side force per rad of slip, per newton of load */

#define WOW_DEBOUNCE 0.12    /* s of continuous no-contact before WOW clears */

/* Nose-wheel steering authority falls away with groundspeed.
 *
 * A constant gain is what makes a simulated aeroplane feel wrong on the
 * ground: the deflection that turns the aircraft neatly on the ramp is a
 * violent swerve at rotation speed, so the takeoff roll becomes a series of
 * over-corrections that no real pilot has to fly.  The aircraft schedules the
 * gain down instead, and above about a hundred knots directional control is
 * the rudder's job, with the nose wheel just following.
 *
 * NWS_HALF_SPEED is the groundspeed at which half the commanded steering angle
 * survives; the floor keeps a trickle of authority so the wheel is never
 * simply dead. */
#define NWS_HALF_SPEED  25.0   /* m/s, about 49 kt */
#define NWS_MIN_AUTH     0.16

double gear_nws_authority(double groundspeed)
{
    double gs = fabs(groundspeed);
    double a = 1.0 / (1.0 + gs / NWS_HALF_SPEED);
    return a < NWS_MIN_AUTH ? NWS_MIN_AUTH : a;
}

void gear_init(GearState *g)
{
    for (int i = 0; i < 3; ++i) { g->stroke[i] = 0.0; g->contact[i] = 0; }
    g->wow_timer = 0.0;
    g->wow = 0;
}

int gear_loads(GearState *g, V3 pos_ned, V3 vel_body, Quat att, V3 omega,
               double ground_z_ned, double extended, double brake,
               double steer_rad, double dt, GearLoads *out)
{
    out->force = v3(0, 0, 0);
    out->moment = v3(0, 0, 0);
    for (int i = 0; i < 3; ++i) g->contact[i] = 0;

    if (extended <= 0.01) {
        /* Retracted: no contact model at all.  A belly landing is out of
         * scope; the sim ends the flight instead. */
        g->wow_timer += dt;
        if (g->wow_timer > WOW_DEBOUNCE) g->wow = 0;
        return 0;
    }

    /* Contact points in body axes, CG-relative, x fwd / y right / z down.
     * Partial extension just shortens the strut. */
    double zc = GEAR_CONTACT_Z * extended;
    V3 wheel[3] = {
        v3(GEAR_NOSE_X, 0.0,           zc),
        v3(GEAR_MAIN_X, -GEAR_MAIN_Y,  zc),
        v3(GEAR_MAIN_X,  GEAR_MAIN_Y,  zc),
    };
    const double K[3] = {K_NOSE, K_MAIN, K_MAIN};
    const double C[3] = {C_NOSE, C_MAIN, C_MAIN};

    int any = 0;
    for (int i = 0; i < 3; ++i) {
        /* Wheel position and velocity in NED. */
        V3 r_ned = quat_rot_body2ref(att, wheel[i]);
        double z_ned = pos_ned.z + r_ned.z;

        /* z is DOWN: the wheel is below the ground when z exceeds ground_z. */
        double pen = z_ned - ground_z_ned;
        if (pen <= 0.0) { g->stroke[i] = 0.0; continue; }
        if (pen > STROKE_MAX) pen = STROKE_MAX;
        g->stroke[i] = pen;
        g->contact[i] = 1;
        any = 1;

        /* Contact point velocity, body axes then NED. */
        V3 v_body = v3add(vel_body, v3cross(omega, wheel[i]));
        V3 v_ned  = quat_rot_body2ref(att, v_body);

        double vz = v_ned.z;                       /* closing rate, + is down */
        double fn = K[i] * pen + C[i] * vz;
        if (fn < 0.0) fn = 0.0;                    /* struts cannot pull */

        /* Tyre forces act in the ground plane, expressed in body axes.  Take
         * the wheel heading from the body x axis projected onto the ground,
         * rotated by nose-wheel steering. */
        double steer = (i == 0) ? steer_rad * gear_nws_authority(v_body.x) : 0.0;
        double vx =  v_body.x * cos(steer) + v_body.y * sin(steer);
        double vy = -v_body.x * sin(steer) + v_body.y * cos(steer);

        /* Side force from tyre slip angle, saturated at the friction circle. */
        double speed = fabs(vx) + 1.0;
        double slip  = atan2(vy, speed);
        double fs    = -C_TYRE * fn * slip;
        double fs_max = 0.8 * fn;
        if (fs >  fs_max) fs =  fs_max;
        if (fs < -fs_max) fs = -fs_max;

        /* Rolling and braking drag oppose the rolling direction. */
        double mu = MU_ROLL + MU_BRAKE * brake;
        double fr = -mu * fn * ((vx > 0.0) ? 1.0 : (vx < 0.0 ? -1.0 : 0.0));

        /* Back out of the steered frame into body axes. */
        V3 f_body = v3(fr * cos(steer) - fs * sin(steer),
                       fr * sin(steer) + fs * cos(steer),
                       -fn);   /* normal force pushes UP, i.e. -z */

        out->force  = v3add(out->force, f_body);
        out->moment = v3add(out->moment, v3cross(wheel[i], f_body));
    }

    if (any) { g->wow = 1; g->wow_timer = 0.0; }
    else {
        g->wow_timer += dt;
        if (g->wow_timer > WOW_DEBOUNCE) g->wow = 0;
    }
    return any;
}

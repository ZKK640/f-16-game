#ifndef AB_FLIGHTMODEL_H
#define AB_FLIGHTMODEL_H

#include "physics/mathx.h"
#include "physics/rigidbody.h"
#include "physics/engine.h"
#include "physics/gear.h"
#include "physics/fcs.h"
#include "physics/atmosphere.h"
#include "physics/turbulence.h"

typedef enum {
    CRASH_NONE = 0,
    CRASH_TERRAIN,        /* airframe struck the ground              */
    CRASH_GEAR_UP,        /* touched down with the wheels retracted  */
    CRASH_HARD_LANDING,   /* sink rate beyond what the gear absorbs  */
    CRASH_OVERSTRESS,     /* exceeded the ultimate load factor       */
    CRASH_OVERSPEED,      /* exceeded the placarded speed limit      */
    CRASH_SHOT_DOWN,      /* took a missile or enough cannon fire     */
} CrashCause;

const char *crash_text(CrashCause c);

/* Continuous state, integrated with RK4.
 * Frames: NED for position (z is DOWN, so altitude = -pos.z), body axes
 * (x forward, y right, z down) for velocity and rates. */
typedef struct {
    V3     pos;          /* m, NED                       */
    V3     vel;          /* m/s, body (u, v, w)          */
    Quat   att;          /* body <- NED                  */
    V3     omega;        /* rad/s, body (p, q, r)        */
    double power;        /* engine power level, 0-100    */
    double de, da, dr;   /* actual surface positions, deg*/
    double gear;         /* extension, 0 = up, 1 = down  */
    double sb;           /* speed brake, 0 = closed, 1 = 60 deg */
    double fuel;         /* remaining fuel, kg           */
} FlightState;

/* ADDING A FIELD HERE IS A THREE-PLACE EDIT.  It has to be named in
 * state_axpy(), in the RK4 combine inside aircraft_update(), and given a
 * derivative in derivative().  Miss the combine and the field is read from
 * uninitialised stack memory -- which is how a NaN once travelled from the
 * fuel state into the mass, the angle of attack, an aero table index, and
 * finally a segfault in code that had nothing to do with any of it. */

typedef struct {
    double stick_pitch;  /* -1 .. +1 */
    double stick_roll;
    double pedal;
    double throttle;     /*  0 .. 1  */
    double brake;        /*  0 .. 1  */
    double steer;        /* nose wheel, -1 .. +1 */
    double speedbrake;   /*  0 .. 1, commanded  */
    int    gear_down;
} PilotInput;

typedef struct {
    FlightState s;
    FcsState    fcs;
    GearState   gearstate;
    Inertia     I;
    double      mass;
    Turbulence  turb;

    /* Terrain height under the aircraft, as an NED z (negative above sea
     * level).  The caller refreshes this from the world before each update. */
    double      ground_z;

    /* Refreshed every update, for the HUD, the tests and the renderer. */
    Atmosphere  atm;
    FcsOutput   fcs_out;
    double alpha_deg, beta_deg;
    double vtrue, cas, mach, qbar, alt;
    double nx, ny, nz;          /* load factors, body axes */
    double thrust_N;
    double fuel_flow;           /* kg/s                   */
    double agl;                 /* height above terrain, m*/
    double sink_rate;           /* m/s, positive downward */
    double touchdown_sink;      /* sink rate at the last touchdown, m/s */
    V3     wind_ned;            /* current gust vector    */
    V3     accel_body;          /* specific force, m/s^2  */
    int    wow;
    CrashCause crashed;
} Aircraft;

void aircraft_init(Aircraft *ac);

/* Place the aircraft in flight at a given altitude and speed, wings level.
 * Does not trim -- use trim_level() for that. */
void aircraft_set_flight(Aircraft *ac, double alt_m, double vtrue_ms,
                         double alpha_deg, double heading_deg);

void aircraft_update(Aircraft *ac, const PilotInput *in, double dt);

/* Recompute the reported quantities without advancing time. */
void aircraft_refresh_derived(Aircraft *ac, const PilotInput *in);

/* State derivative with the control laws bypassed and the surfaces frozen
 * where the state puts them.  The trim solver runs on this, and the tests use
 * it to check surface signs on the bare airframe -- through the closed loop a
 * reversed surface just gets an opposite command and looks fine. */
FlightState aircraft_derivative_openloop(const Aircraft *ac, const FlightState *s,
                                         double throttle, double brake, double steer);

#endif

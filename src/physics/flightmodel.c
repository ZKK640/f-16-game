/* 6-DOF rigid body flight model.
 *
 * State is integrated with classical RK4 at the caller's step.  The flight
 * control laws and the weight-on-wheels latch are discrete and run once per
 * step, held constant across the four RK4 stages -- that is what a real
 * digital FCS does, and it keeps the latch from being advanced four times per
 * step.
 */
#include "physics/flightmodel.h"
#include "physics/aero_f16.h"
#include "physics/aero_extra.h"
#include "core/config.h"
#include <math.h>
#include <string.h>

#define G0 9.80665

double engine_power_rate(double power, double cmd);   /* engine.c */

/* Airframe hard points in body axes, metres from the CG.  MEASURED off the
 * loaded mesh, not estimated: see tools/notes in the README.  Checking these
 * against the terrain is what makes a wingtip strike in a steep landing or a
 * tail strike on over-rotation fall out of the geometry instead of needing a
 * hand-written rule for each.
 *
 * The geometry it produces matches the real aircraft without any tuning:
 * 16.0 deg of rotation before the tail touches (the F-16 figure is about 15)
 * and 22.8 deg of bank before a wingtip does. */
static const double HARDPOINT[][3] = {
    { 9.41,  0.00, -0.02},   /* pitot boom / radome tip     */
    { 1.35,  0.00,  0.75},   /* forward belly               */
    {-1.50,  0.00,  1.17},   /* lowest point of the belly   */
    {-5.82,  0.00,  0.27},   /* aft fuselage, tail strike   */
    {-2.40, -4.96, -0.30},   /* left wingtip                */
    {-2.40,  4.96, -0.30},   /* right wingtip               */
    {-6.02,  0.00, -3.67},   /* fin tip, for inverted contact */
};
#define NHARDPOINT ((int)(sizeof HARDPOINT / sizeof HARDPOINT[0]))

const char *crash_text(CrashCause c)
{
    switch (c) {
    case CRASH_TERRAIN:      return "TERRAIN IMPACT";
    case CRASH_GEAR_UP:      return "GEAR UP LANDING";
    case CRASH_HARD_LANDING: return "GEAR COLLAPSE";
    case CRASH_OVERSTRESS:   return "STRUCTURAL FAILURE";
    case CRASH_OVERSPEED:    return "OVERSPEED";
    case CRASH_SHOT_DOWN:    return "SHOT DOWN";
    default:                 return "";
    }
}

/* Surface commands held constant over one integration step. */
typedef struct {
    double de_cmd, da_cmd, dr_cmd;
    double throttle, brake, steer;
    double gear_target;
    double sb_cmd;
} StepCmd;

/* ---- speed brake -------------------------------------------------------
 *
 * Four petals around the tailpipe, opening to 60 degrees in about two
 * seconds.  Drag increment at full deflection is 0.062 in CD on the 300 ft^2
 * reference area -- about 5 per cent of the aircraft's weight at approach
 * speed, which is roughly three degrees of glide path.  That is the whole
 * point of the device: without it the only way to lose energy is to fly a
 * longer pattern, and every approach ends up fast.
 *
 * The petals sit symmetrically above and below the waterline, so the net
 * pitching moment is small enough that the real aircraft's flight manual
 * describes the trim change as negligible.  It is modelled as zero rather
 * than invented.
 *
 * BLOWDOWN is real and is not a detail: the actuator cannot hold full
 * deflection against high dynamic pressure, and the aircraft limits opening
 * accordingly.  Without it the speed brake becomes a supersonic air brake
 * that no F-16 has ever had.
 */
#define SB_CD_MAX     0.062
#define SB_RATE       0.50     /* per second, so two seconds to full open */
#define SB_Q_FULL   20000.0    /* Pa: full travel available below this      */
#define SB_Q_MIN    75000.0    /* Pa: blown down to SB_BLOWDOWN_MIN by here */
#define SB_BLOWDOWN_MIN 0.42

static double sb_travel_limit(double qbar)
{
    if (qbar <= SB_Q_FULL) return 1.0;
    double t = (qbar - SB_Q_FULL) / (SB_Q_MIN - SB_Q_FULL);
    if (t > 1.0) t = 1.0;
    return 1.0 - (1.0 - SB_BLOWDOWN_MIN) * t;
}

/* ------------------------------------------------------------------ helpers */

/* Fuel is burned out of the state, so mass and inertia follow it.  The
 * inertia tensor belongs to the TP-1538 reference weight and is scaled with
 * mass -- crude, but far better than pretending a full aircraft rotates like
 * an empty one. */
static double state_mass(const FlightState *s)
{
    double f = s->fuel < 0.0 ? 0.0 : s->fuel;
    return F16_EMPTY_KG + f;
}

static Inertia state_inertia(const FlightState *s)
{
    double k = state_mass(s) / F16_MASS_KG;
    Inertia I = {F16_IXX * k, F16_IYY * k, F16_IZZ * k, F16_IXZ * k};
    return I;
}

/* Angle of attack and sideslip are properties of the flow over the wing, so
 * they are taken from the velocity RELATIVE TO THE AIR.  Feeding ground
 * velocity in instead makes turbulence and wind invisible to the aerodynamics
 * while still moving the aeroplane about, which is the wrong half. */
static void air_data(const FlightState *s, V3 wind_ned,
                     double *alpha_deg, double *beta_deg, double *V)
{
    V3 wind_body = quat_rot_ref2body(s->att, wind_ned);
    double u = s->vel.x - wind_body.x;
    double v = s->vel.y - wind_body.y;
    double w = s->vel.z - wind_body.z;
    double Vt = sqrt(u*u + v*v + w*w);
    *V = Vt;
    /* atan2 rather than atan(w/u): u goes negative in a tailslide and the
     * one-argument form silently folds alpha back into the wrong quadrant. */
    *alpha_deg = atan2(w, u) * RAD_TO_DEG;
    *beta_deg  = (Vt > 1e-6) ? asin(v / Vt) * RAD_TO_DEG : 0.0;
}

/* Non-gravitational specific force and the total moment, body axes. */
static void forces_moments(const Aircraft *ac, const FlightState *s,
                           const StepCmd *c, const Atmosphere *atm,
                           V3 *F_nongrav, V3 *M, double *thrust_out)
{
    double alpha, beta, V;
    air_data(s, ac->wind_ned, &alpha, &beta, &V);

    double qbar = 0.5 * atm->rho * V * V;
    double mach = V / atm->a;

    AeroInput ai;
    ai.alpha_deg = alpha;
    ai.beta_deg  = beta;
    ai.de_deg    = s->de;
    ai.da_deg    = s->da;
    ai.dr_deg    = s->dr;
    ai.p = s->omega.x; ai.q = s->omega.y; ai.r = s->omega.z;
    ai.V = V;
    ai.xcg = F16_XCG;

    AeroCoeffs cf;
    aero_f16_coeffs(&ai, &cf);

    /* ---- corrections that are not in the TP-1538 tables (see aero_extra.c) */
    double CX = cf.CX, CZ = cf.CZ;

    /* Transonic wave drag.  Without it the tables happily fly supersonic at
     * subsonic drag and the aircraft has no top speed to speak of. */
    CX -= aero_cd_wave(mach);

    /* Ground effect, keyed on the height of the wing above the terrain. */
    double agl = (-s->pos.z) - (-ac->ground_z);
    double cl_now = -CZ * cos(alpha * DEG_TO_RAD) + CX * sin(alpha * DEG_TO_RAD);
    double d_cx, f_cz;
    aero_ground_effect(agl, cl_now, &d_cx, &f_cz);
    CX += d_cx;
    CZ *= f_cz;

    double qS = qbar * F16_S_M2;
    V3 Fa = v3(CX * qS, cf.CY * qS, CZ * qS);
    V3 Ma = v3(cf.Cl * qS * F16_B_M,
               cf.Cm * qS * F16_CBAR_M,
               cf.Cn * qS * F16_B_M);

    /* Extra drag from the extended gear: roughly 0.025 in CD at this
     * reference area, acting along -x. */
    if (s->gear > 0.0) Fa.x -= 0.025 * s->gear * qS;

    /* Speed brake drag.  s->sb is the position the actuator has actually
     * reached; the blowdown limit is applied to the command, in derivative(). */
    if (s->sb > 0.0) Fa.x -= SB_CD_MAX * s->sb * qS;

    double alt = -s->pos.z;
    double thrust = engine_thrust_lbf(s->power, alt * M_TO_FT, mach) * LBF_TO_N;
    if (thrust_out) *thrust_out = thrust;
    Fa.x += thrust;

    /* Ground reaction.  A scratch copy of the latch state so the RK4 stages
     * cannot advance the debounce timer; the real latch is updated once per
     * step in aircraft_update. */
    if (s->gear > 0.01) {
        GearState scratch = ac->gearstate;
        GearLoads gl;
        gear_loads(&scratch, s->pos, s->vel, s->att, s->omega,
                   ac->ground_z, s->gear, c->brake,
                   c->steer * 30.0 * DEG_TO_RAD, 0.0, &gl);
        Fa = v3add(Fa, gl.force);
        Ma = v3add(Ma, gl.moment);
    }

    *F_nongrav = Fa;

    /* Euler's equation: I wdot = M - w x (I w + h_engine). */
    Inertia I = state_inertia(s);
    V3 h = v3(F16_HENG, 0.0, 0.0);
    V3 Iw = rb_Iw(&I, s->omega);
    *M = v3sub(Ma, v3cross(s->omega, v3add(Iw, h)));
}

/* ------------------------------------------------------------- derivatives */

static FlightState derivative(const Aircraft *ac, const FlightState *s,
                              const StepCmd *c)
{
    Atmosphere atm;
    atmosphere_at(-s->pos.z, &atm);

    V3 F, M;
    double thrust = 0.0;
    forces_moments(ac, s, c, &atm, &F, &M, &thrust);

    FlightState d;
    memset(&d, 0, sizeof d);

    double mass = state_mass(s);
    Inertia I = state_inertia(s);

    /* Fuel burn.  Negative because the tank is emptying; the integrator
     * carries it like any other state, so mass falls smoothly rather than in
     * per-frame steps. */
    d.fuel = (s->fuel > 0.0) ? -engine_fuel_flow(s->power, thrust) : 0.0;

    /* Position: body velocity rotated out into NED. */
    d.pos = quat_rot_body2ref(s->att, s->vel);

    /* Velocity: specific force plus gravity, minus the transport term.
     * Gravity is (0,0,+g) in NED; rotating it into body axes is what puts
     * the -g sin(theta) into udot. */
    V3 g_body = quat_rot_ref2body(s->att, v3(0.0, 0.0, G0));
    V3 a = v3add(v3scl(F, 1.0 / mass), g_body);
    d.vel = v3sub(a, v3cross(s->omega, s->vel));

    d.att   = rb_qdot(s->att, s->omega);
    d.omega = rb_solve(&I, M);

    d.power = engine_power_rate(s->power, engine_power_command(c->throttle));

    /* Actuators: first-order lag with a rate limit. */
    double dde = (c->de_cmd - s->de) / F16_ACT_TAU;
    double dda = (c->da_cmd - s->da) / F16_ACT_TAU;
    double ddr = (c->dr_cmd - s->dr) / F16_ACT_TAU;
    d.de = fmax(-F16_DE_RATE, fmin(F16_DE_RATE, dde));
    d.da = fmax(-F16_DA_RATE, fmin(F16_DA_RATE, dda));
    d.dr = fmax(-F16_DR_RATE, fmin(F16_DR_RATE, ddr));

    /* Gear transit takes about 6 seconds each way. */
    double gd = (c->gear_target - s->gear);
    d.gear = fmax(-1.0 / 6.0, fmin(1.0 / 6.0, gd * 4.0));

    /* Speed brake: constant-rate travel toward the commanded position, with
     * the opening capped by dynamic pressure.  Closing is never limited --
     * air load helps it shut. */
    {
        double al, be, Vt;
        air_data(s, ac->wind_ned, &al, &be, &Vt);
        double lim = sb_travel_limit(0.5 * atm.rho * Vt * Vt);
        double target = c->sb_cmd < lim ? c->sb_cmd : lim;
        double e = target - s->sb;
        d.sb = fmax(-SB_RATE, fmin(SB_RATE, e * 8.0));
    }

    return d;
}

static FlightState state_axpy(const FlightState *a, const FlightState *b, double k)
{
    FlightState r;
    r.pos   = v3add(a->pos,   v3scl(b->pos,   k));
    r.vel   = v3add(a->vel,   v3scl(b->vel,   k));
    r.omega = v3add(a->omega, v3scl(b->omega, k));
    r.att.w = a->att.w + k * b->att.w;
    r.att.x = a->att.x + k * b->att.x;
    r.att.y = a->att.y + k * b->att.y;
    r.att.z = a->att.z + k * b->att.z;
    r.power = a->power + k * b->power;
    r.de    = a->de    + k * b->de;
    r.da    = a->da    + k * b->da;
    r.dr    = a->dr    + k * b->dr;
    r.gear  = a->gear  + k * b->gear;
    r.sb    = a->sb    + k * b->sb;
    r.fuel  = a->fuel  + k * b->fuel;
    return r;
}

/* Open-loop derivative with the surfaces frozen where the state says they
 * are: no control laws, no actuator motion.  This is what the trim solver
 * needs, and it lets the tests probe the bare airframe. */
FlightState aircraft_derivative_openloop(const Aircraft *ac, const FlightState *s,
                                         double throttle, double brake, double steer)
{
    StepCmd c;
    c.de_cmd = s->de; c.da_cmd = s->da; c.dr_cmd = s->dr;
    c.throttle = throttle; c.brake = brake; c.steer = steer;
    c.gear_target = s->gear;
    c.sb_cmd = s->sb;
    return derivative(ac, s, &c);
}

/* ------------------------------------------------------------------- public */

void aircraft_init(Aircraft *ac)
{
    memset(ac, 0, sizeof *ac);
    ac->I.Ixx = F16_IXX; ac->I.Iyy = F16_IYY;
    ac->I.Izz = F16_IZZ; ac->I.Ixz = F16_IXZ;
    ac->mass  = F16_MASS_KG;
    ac->s.att = quat_ident();
    ac->s.power = 20.0;
    ac->s.gear = 1.0;
    /* Default load is exactly the TP-1538 reference weight, so the inertia
     * set and every published performance figure derived from it apply to
     * the starting condition. */
    ac->s.fuel = F16_FUEL_REF_KG;
    ac->ground_z = 0.0;
    ac->crashed = CRASH_NONE;
    fcs_init(&ac->fcs);
    gear_init(&ac->gearstate);
    turb_init(&ac->turb, 0x5EED1234ULL, TURB_LIGHT);
}

void aircraft_set_flight(Aircraft *ac, double alt_m, double vtrue_ms,
                         double alpha_deg, double heading_deg)
{
    double a = alpha_deg * DEG_TO_RAD;
    ac->s.pos = v3(0.0, 0.0, -alt_m);
    ac->s.vel = v3(vtrue_ms * cos(a), 0.0, vtrue_ms * sin(a));
    /* Level flight path: pitch attitude equals alpha. */
    ac->s.att = quat_from_euler(0.0, a, heading_deg * DEG_TO_RAD);
    ac->s.omega = v3(0, 0, 0);
    ac->s.gear = 0.0;
    ac->gearstate.wow = 0;
    fcs_init(&ac->fcs);
}

void aircraft_refresh_derived(Aircraft *ac, const PilotInput *in)
{
    atmosphere_at(-ac->s.pos.z, &ac->atm);
    air_data(&ac->s, ac->wind_ned, &ac->alpha_deg, &ac->beta_deg, &ac->vtrue);
    ac->alt  = -ac->s.pos.z;
    ac->mass = state_mass(&ac->s);
    ac->agl  = ac->alt - (-ac->ground_z);
    {
        V3 vned = quat_rot_body2ref(ac->s.att, ac->s.vel);
        ac->sink_rate = vned.z;      /* positive is descending */
    }
    ac->mach = ac->vtrue / ac->atm.a;
    ac->qbar = 0.5 * ac->atm.rho * ac->vtrue * ac->vtrue;
    ac->cas  = atmosphere_cas(ac->vtrue, &ac->atm);

    StepCmd c;
    c.de_cmd = ac->s.de; c.da_cmd = ac->s.da; c.dr_cmd = ac->s.dr;
    c.throttle = in ? in->throttle : 0.0;
    c.brake    = in ? in->brake : 0.0;
    c.steer    = in ? in->steer : 0.0;
    c.gear_target = ac->s.gear;
    c.sb_cmd   = in ? in->speedbrake : ac->s.sb;

    V3 F, M;
    forces_moments(ac, &ac->s, &c, &ac->atm, &F, &M, &ac->thrust_N);
    ac->accel_body = v3scl(F, 1.0 / ac->mass);
    ac->fuel_flow = (ac->s.fuel > 0.0)
                  ? engine_fuel_flow(ac->s.power, ac->thrust_N) : 0.0;

    /* Load factors are specific force over g, and nz carries a MINUS because
     * body z points down: lift is -z, so level flight must read +1. */
    ac->nx =  ac->accel_body.x / G0;
    ac->ny =  ac->accel_body.y / G0;
    ac->nz = -ac->accel_body.z / G0;
}

/* Which hard points count as belly structure, for telling a wheels-up
 * landing apart from flying into a hillside. */
static const int HARDPOINT_BELLY[NHARDPOINT] = {0, 1, 1, 0, 0, 0, 0};

static CrashCause check_crash(Aircraft *ac, int wow_before, double sink_before)
{
    if (fabs(ac->nz) > F16_NZ_ULTIMATE) return CRASH_OVERSTRESS;
    if (ac->cas / KT_TO_MS > F16_VNE_KCAS || ac->mach > F16_MACH_MAX)
        return CRASH_OVERSPEED;

    /* Any part of the airframe below the terrain ends the flight.  Nothing
     * here special-cases a wingtip or a tail strike: those come out of the
     * geometry on their own the moment the bank or the rotation gets far
     * enough, which is why the hard points were measured rather than
     * invented. */
    for (int i = 0; i < NHARDPOINT; ++i) {
        V3 p = v3(HARDPOINT[i][0], HARDPOINT[i][1], HARDPOINT[i][2]);
        V3 w = quat_rot_body2ref(ac->s.att, p);
        if (ac->s.pos.z + w.z > ac->ground_z)
            return (ac->s.gear < 0.5 && HARDPOINT_BELLY[i])
                 ? CRASH_GEAR_UP : CRASH_TERRAIN;
    }

    /* Touchdown: record the arrival, and fold the gear if it was too firm. */
    if (!wow_before && ac->wow) {
        ac->touchdown_sink = sink_before;
        if (sink_before > F16_GEAR_SINK_MAX) return CRASH_HARD_LANDING;
    }
    return CRASH_NONE;
}

void aircraft_update(Aircraft *ac, const PilotInput *in, double dt)
{
    if (dt <= 0.0) return;
    if (ac->crashed != CRASH_NONE) {
        /* Frozen.  Still refresh the reported values so the display holds the
         * numbers from the moment of impact instead of going stale. */
        aircraft_refresh_derived(ac, in);
        return;
    }

    /* Gusts are updated once per step and held across the RK4 stages: the
     * turbulence process has its own time constant and re-drawing it four
     * times inside one step would whiten the spectrum. */
    ac->wind_ned = turb_update(&ac->turb, ac->agl, ac->vtrue, dt);

    aircraft_refresh_derived(ac, in);
    int    wow_before  = ac->wow;
    double sink_before = ac->sink_rate;

    /* ---- discrete control laws, once per step */
    FcsInput fi;
    fi.stick_pitch = in->stick_pitch;
    fi.stick_roll  = in->stick_roll;
    fi.pedal       = in->pedal;
    fi.alpha_deg   = ac->alpha_deg;
    fi.beta_deg    = ac->beta_deg;
    fi.p = ac->s.omega.x; fi.q = ac->s.omega.y; fi.r = ac->s.omega.z;
    fi.nz = ac->nz;
    fi.V  = ac->vtrue;
    fi.qbar = ac->qbar;
    fi.wow = ac->gearstate.wow;
    fi.gear_down = in->gear_down;
    fcs_update(&ac->fcs, &fi, dt, &ac->fcs_out);

    StepCmd c;
    c.de_cmd = ac->fcs_out.de_cmd;
    c.da_cmd = ac->fcs_out.da_cmd;
    c.dr_cmd = ac->fcs_out.dr_cmd;
    c.throttle = in->throttle;
    c.brake    = in->brake;
    c.steer    = in->steer;
    c.gear_target = in->gear_down ? 1.0 : 0.0;
    c.sb_cmd   = in->speedbrake;

    /* ---- RK4 */
    FlightState k1 = derivative(ac, &ac->s, &c);
    FlightState s2 = state_axpy(&ac->s, &k1, dt * 0.5);
    FlightState k2 = derivative(ac, &s2, &c);
    FlightState s3 = state_axpy(&ac->s, &k2, dt * 0.5);
    FlightState k3 = derivative(ac, &s3, &c);
    FlightState s4 = state_axpy(&ac->s, &k3, dt);
    FlightState k4 = derivative(ac, &s4, &c);

    /* Zero first.  This combine names every field by hand, and a field that
     * gets added to FlightState later but forgotten here would otherwise be
     * uninitialised stack memory scaled by dt and added to the state.  That
     * is precisely how the fuel state arrived as a NaN, took the mass with
     * it, and turned an aerodynamic table index into an out-of-bounds read. */
    FlightState sum;
    memset(&sum, 0, sizeof sum);
    sum.fuel  = (k1.fuel + 2*k2.fuel + 2*k3.fuel + k4.fuel) / 6.0;
    sum.pos   = v3scl(v3add(v3add(k1.pos, v3scl(k2.pos, 2.0)),
                            v3add(v3scl(k3.pos, 2.0), k4.pos)), 1.0 / 6.0);
    sum.vel   = v3scl(v3add(v3add(k1.vel, v3scl(k2.vel, 2.0)),
                            v3add(v3scl(k3.vel, 2.0), k4.vel)), 1.0 / 6.0);
    sum.omega = v3scl(v3add(v3add(k1.omega, v3scl(k2.omega, 2.0)),
                            v3add(v3scl(k3.omega, 2.0), k4.omega)), 1.0 / 6.0);
    sum.att.w = (k1.att.w + 2*k2.att.w + 2*k3.att.w + k4.att.w) / 6.0;
    sum.att.x = (k1.att.x + 2*k2.att.x + 2*k3.att.x + k4.att.x) / 6.0;
    sum.att.y = (k1.att.y + 2*k2.att.y + 2*k3.att.y + k4.att.y) / 6.0;
    sum.att.z = (k1.att.z + 2*k2.att.z + 2*k3.att.z + k4.att.z) / 6.0;
    sum.power = (k1.power + 2*k2.power + 2*k3.power + k4.power) / 6.0;
    sum.de    = (k1.de + 2*k2.de + 2*k3.de + k4.de) / 6.0;
    sum.da    = (k1.da + 2*k2.da + 2*k3.da + k4.da) / 6.0;
    sum.dr    = (k1.dr + 2*k2.dr + 2*k3.dr + k4.dr) / 6.0;
    sum.gear  = (k1.gear + 2*k2.gear + 2*k3.gear + k4.gear) / 6.0;
    sum.sb    = (k1.sb + 2*k2.sb + 2*k3.sb + k4.sb) / 6.0;

    ac->s = state_axpy(&ac->s, &sum, dt);
    ac->s.att = quat_norm(ac->s.att);

    if (ac->s.power < 0.0)   ac->s.power = 0.0;
    if (ac->s.power > 100.0) ac->s.power = 100.0;
    if (ac->s.gear < 0.0) ac->s.gear = 0.0;
    if (ac->s.gear > 1.0) ac->s.gear = 1.0;
    if (ac->s.sb < 0.0) ac->s.sb = 0.0;
    if (ac->s.sb > 1.0) ac->s.sb = 1.0;
    /* The transit rate is proportional to the remaining travel, so the gear
     * approaches its stop asymptotically and never quite arrives.  Snap it,
     * or "is the gear up?" is never actually true. */
    if (fabs(ac->s.gear - c.gear_target) < 1e-3) ac->s.gear = c.gear_target;
    ac->s.de = fmax(-F16_DE_MAX, fmin(F16_DE_MAX, ac->s.de));
    ac->s.da = fmax(-F16_DA_MAX, fmin(F16_DA_MAX, ac->s.da));
    ac->s.dr = fmax(-F16_DR_MAX, fmin(F16_DR_MAX, ac->s.dr));

    /* ---- weight-on-wheels latch, advanced exactly once per step */
    GearLoads gl;
    gear_loads(&ac->gearstate, ac->s.pos, ac->s.vel, ac->s.att, ac->s.omega,
               ac->ground_z, ac->s.gear, in->brake,
               in->steer * 30.0 * DEG_TO_RAD, dt, &gl);
    ac->wow = ac->gearstate.wow;

    if (ac->s.fuel < 0.0) ac->s.fuel = 0.0;

    aircraft_refresh_derived(ac, in);
    ac->crashed = check_crash(ac, wow_before, sink_before);
}

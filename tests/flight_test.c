/* Numerical regression suite for the flight model.
 *
 * Everything in here exists because the corresponding class of bug is
 * INVISIBLE in the running simulator: no crash, no warning, and an aircraft
 * that still flies -- just wrongly.  Sign errors on a control surface, a unit
 * conversion off by 4.448, a load factor with the wrong sense, a thrust table
 * indexed on the wrong axis.  If you change anything under src/physics, this
 * must stay green.
 */
#include "physics/flightmodel.h"
#include "physics/trim.h"
#include "physics/aero_f16.h"
#include "physics/engine.h"
#include "physics/atmosphere.h"
#include "physics/aero_extra.h"
#include "physics/turbulence.h"
#include "world/heightfield.h"
#include "core/config.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

static int g_pass = 0, g_fail = 0;
static const char *g_group = "";

static void group(const char *n) { g_group = n; printf("\n== %s\n", n); }

static void ok(int cond, const char *what)
{
    if (cond) { g_pass++; printf("  ok   %s\n", what); }
    else      { g_fail++; printf("  FAIL %s   [%s]\n", what, g_group); }
}

static void near(double got, double want, double tol, const char *what)
{
    int c = fabs(got - want) <= tol;
    if (c) { g_pass++; printf("  ok   %-52s %12.5g\n", what, got); }
    else   { g_fail++; printf("  FAIL %-52s %12.5g (want %.5g +- %.3g)\n",
                             what, got, want, tol); }
}

static void range(double got, double lo, double hi, const char *what)
{
    int c = got >= lo && got <= hi;
    if (c) { g_pass++; printf("  ok   %-52s %12.5g\n", what, got); }
    else   { g_fail++; printf("  FAIL %-52s %12.5g (want %.4g..%.4g)\n",
                             what, got, lo, hi); }
}

/* ------------------------------------------------------------------ units */
static void test_units(void)
{
    group("unit conversions");
    near(FT_TO_M, 0.3048, 1e-12, "ft -> m");
    near(1.0 * M_TO_FT, 3.280839895, 1e-8, "m -> ft");
    near(LBF_TO_N, 4.4482216, 1e-6, "lbf -> N");
    near(SLUGFT2_TO_KGM2, 1.35581795, 1e-7, "slug ft^2 -> kg m^2");
    near(1.0 * DEG_TO_RAD * RAD_TO_DEG, 1.0, 1e-12, "deg/rad round trip");
    /* Reference geometry must come out at the published SI values. */
    near(F16_S_M2, 27.8709, 1e-3, "wing area, m^2");
    near(F16_B_M, 9.1440, 1e-4, "span, m");
    near(F16_CBAR_M, 3.4503, 1e-3, "mean aerodynamic chord, m");
    near(F16_MASS_KG, 9298.6, 1.0, "mass, kg");
    near(F16_IYY, 75673.6, 1.0, "Iyy, kg m^2");
}

/* ------------------------------------------------------------ atmosphere */
static void test_atmosphere(void)
{
    group("1976 standard atmosphere");
    Atmosphere a;
    atmosphere_at(0.0, &a);
    near(a.T, 288.15, 0.01, "sea level temperature, K");
    near(a.p, 101325.0, 1.0, "sea level pressure, Pa");
    near(a.rho, 1.2250, 1e-3, "sea level density, kg/m^3");
    near(a.a, 340.29, 0.05, "sea level speed of sound, m/s");

    atmosphere_at(11000.0, &a);
    near(a.T, 216.65, 0.05, "tropopause temperature, K");
    near(a.p, 22632.0, 20.0, "tropopause pressure, Pa");
    near(a.rho, 0.36392, 5e-4, "tropopause density, kg/m^3");

    atmosphere_at(5000.0, &a);
    near(a.rho, 0.73643, 2e-3, "density at 5 km");

    /* Monotonicity: this is the kind of thing that quietly breaks when
     * somebody rewrites the layer boundaries. */
    double prev = 1e9; int mono = 1;
    for (double h = 0; h <= 30000; h += 250) {
        atmosphere_at(h, &a);
        if (a.rho >= prev) mono = 0;
        prev = a.rho;
    }
    ok(mono, "density decreases monotonically to 30 km");

    atmosphere_at(0.0, &a);
    near(atmosphere_cas(200.0, &a), 200.0, 0.2, "CAS equals TAS at sea level");
    atmosphere_at(9000.0, &a);
    ok(atmosphere_cas(250.0, &a) < 250.0, "CAS below TAS at altitude");
}

/* ------------------------------------------------- aerodynamic table data */
static void test_aero_tables(void)
{
    group("TP-1538 aero tables");
    double d2[2], d4[4], d9[9];

    /* Grid points must reproduce the published numbers exactly.
     * alpha = -10 deg is index 0, alpha = 45 deg is index 11. */
    aero_f16_cxcm(-10.0, 0.0, d2);
    near(d2[0], -0.022, 1e-9, "CX(-10 deg, de=0)");
    near(d2[1], -0.046, 1e-9, "Cm(-10 deg, de=0)");
    aero_f16_cxcm(45.0, 24.0, d2);
    near(d2[0], 0.040, 1e-9, "CX(45 deg, de=+24)");
    near(d2[1], -0.005, 1e-9, "Cm(45 deg, de=+24)");
    aero_f16_cxcm(20.0, -12.0, d2);
    near(d2[0], 0.127, 1e-9, "CX(20 deg, de=-12)");
    near(d2[1], 0.127, 1e-9, "Cm(20 deg, de=-12)");

    /* Midpoint must be the mean of its neighbours -- catches an interpolator
     * that has quietly become nearest-neighbour. */
    aero_f16_cxcm(22.5, 0.0, d2);
    near(d2[0], 0.5 * (0.128 + 0.130), 1e-9, "CX interpolates at 22.5 deg");

    near(aero_f16_cz(0.0, 0.0, 0.0), -0.100, 1e-9, "CZ(0 deg)");
    near(aero_f16_cz(45.0, 0.0, 0.0), -2.229, 1e-9, "CZ(45 deg)");
    near(aero_f16_cz(0.0, 0.0, 25.0), -0.100 - 0.19, 1e-9, "CZ elevator term");

    aero_f16_damping(-10.0, d9);
    near(d9[0], -0.267, 1e-9, "CXq(-10 deg)");
    near(d9[6], -7.21, 1e-9, "Cmq(-10 deg)");
    aero_f16_damping(45.0, d9);
    near(d9[3], -35.3, 1e-9, "CZq(45 deg)");

    /* Pitch and roll damping must be negative across the whole envelope, or
     * the aircraft is a divergent oscillator that still looks fine parked. */
    int damped = 1;
    for (double al = -10; al <= 45; al += 0.5) {
        aero_f16_damping(al, d9);
        if (d9[6] >= 0.0 || d9[5] >= 0.0) damped = 0;
    }
    ok(damped, "Cmq and Clp negative over -10..45 deg");

    aero_f16_clcn(15.0, 10.0, d2);
    double cl_pos = d2[0], cn_pos = d2[1];
    aero_f16_clcn(15.0, -10.0, d2);
    near(d2[0], -cl_pos, 1e-12, "Cl is odd in beta");
    near(d2[1], -cn_pos, 1e-12, "Cn is odd in beta");
    ok(cn_pos > 0.0, "positive beta gives positive Cn (weathercock stable)");
    ok(cl_pos < 0.0, "positive beta gives negative Cl (dihedral effect)");

    aero_f16_clcn(15.0, 0.0, d2);
    near(d2[0], 0.0, 1e-12, "Cl vanishes at zero beta");
    near(d2[1], 0.0, 1e-12, "Cn vanishes at zero beta");

    /* Aileron rolling effectiveness is negative throughout in this data set;
     * the FCS depends on that sign. */
    int neg = 1;
    for (double al = -10; al <= 45; al += 1.0)
        for (double b = 0; b <= 30; b += 2.5) {
            aero_f16_ctrl_derivs(al, b, d4);
            if (d4[0] >= 0.0) neg = 0;
        }
    ok(neg, "dCl/d(aileron) negative over the whole table");

    /* Clamping, not extrapolating, outside the tabulated range. */
    near(aero_f16_cz(60.0, 0.0, 0.0), aero_f16_cz(45.0, 0.0, 0.0), 1e-12,
         "alpha clamps above 45 deg");
    near(aero_f16_cz(-30.0, 0.0, 0.0), aero_f16_cz(-10.0, 0.0, 0.0), 1e-12,
         "alpha clamps below -10 deg");
}

/* ---------------------------------------------------------------- engine */
static void test_engine(void)
{
    group("F100 thrust deck");
    near(engine_thrust_lbf(50.0, 0.0, 0.0), 12680.0, 1.0, "military, SL, M0 (lbf)");
    near(engine_thrust_lbf(100.0, 0.0, 0.0), 20000.0, 1.0, "maximum, SL, M0 (lbf)");
    near(engine_thrust_lbf(0.0, 0.0, 0.0), 1060.0, 1.0, "idle, SL, M0 (lbf)");
    near(engine_thrust_lbf(50.0, 50000.0, 0.0), 1400.0, 1.0, "military, 50k ft, M0");
    near(engine_thrust_lbf(100.0, 0.0, 1.0), 28886.0, 1.0, "maximum, SL, M1.0");

    /* THE table-transposition guard.  Indexed the wrong way round, military
     * thrust at sea level still reads 12680 lbf and takeoff looks perfect --
     * only the altitude behaviour gives it away. */
    double prev = 1e9; int lapse = 1;
    for (double h = 0; h <= 50000; h += 2500) {
        double t = engine_thrust_lbf(50.0, h, 0.0);
        if (t >= prev) lapse = 0;
        prev = t;
    }
    ok(lapse, "military thrust falls monotonically with altitude");

    /* At fixed altitude, augmented thrust rises with Mach (ram recovery). */
    ok(engine_thrust_lbf(100.0, 0.0, 1.0) > engine_thrust_lbf(100.0, 0.0, 0.0),
       "afterburner thrust rises with Mach at sea level");
    ok(engine_thrust_lbf(100.0, 20000.0, 0.5) > engine_thrust_lbf(50.0, 20000.0, 0.5),
       "maximum exceeds military at altitude");

    /* Throttle mapping: the augmentor detent sits at 0.77. */
    near(engine_power_command(0.0), 0.0, 1e-9, "throttle 0 -> power 0");
    near(engine_power_command(0.77), 50.0, 0.05, "detent -> military power");
    near(engine_power_command(1.0), 100.0, 0.05, "full throttle -> power 100");

    /* Spool: from idle, full throttle should reach military in a few seconds
     * and settle at 100 without overshoot. */
    EngineState e; engine_init(&e, 0.0);
    double t_to_mil = -1.0;
    double peak = 0.0;
    for (int i = 0; i < 3000; ++i) {
        engine_update(&e, 1.0, 1.0 / 120.0);
        if (t_to_mil < 0.0 && e.power >= 50.0) t_to_mil = i / 120.0;
        if (e.power > peak) peak = e.power;
    }
    range(t_to_mil, 0.5, 8.0, "idle to military spool time, s");
    near(e.power, 100.0, 0.5, "settles at full power");
    ok(peak <= 100.0001, "no overshoot past 100");
}

/* ---------------------------------------------------- frames and rotations */
static void test_frames(void)
{
    group("frames, quaternions, rigid body");

    /* Gravity resolved into body axes at 10 deg nose up must be
     * (-g sin10, 0, g cos10).  A sign error here inverts the whole model. */
    Quat q = quat_from_euler(0.0, 10.0 * DEG_TO_RAD, 0.0);
    V3 gb = quat_rot_ref2body(q, v3(0, 0, 9.80665));
    near(gb.x, -9.80665 * sin(10 * DEG_TO_RAD), 1e-9, "gravity x at 10 deg pitch");
    near(gb.y, 0.0, 1e-9, "gravity y");
    near(gb.z,  9.80665 * cos(10 * DEG_TO_RAD), 1e-9, "gravity z at 10 deg pitch");

    double r, p, y;
    q = quat_from_euler(0.3, -0.4, 2.0);
    quat_to_euler(q, &r, &p, &y);
    near(r,  0.3, 1e-9, "euler round trip: roll");
    near(p, -0.4, 1e-9, "euler round trip: pitch");
    near(y,  2.0, 1e-9, "euler round trip: yaw");

    /* body -> ref -> body is the identity. */
    V3 v = v3(1.0, -2.0, 3.0);
    V3 back = quat_rot_ref2body(q, quat_rot_body2ref(q, v));
    near(v3len(v3sub(back, v)), 0.0, 1e-12, "rotation round trip");

    /* Integrating a pure yaw rate must raise the yaw angle. */
    Quat qi = quat_ident();
    V3 w = v3(0.0, 0.0, 0.5);
    for (int i = 0; i < 100; ++i) {
        Quat d = rb_qdot(qi, w);
        qi.w += d.w * 0.001; qi.x += d.x * 0.001;
        qi.y += d.y * 0.001; qi.z += d.z * 0.001;
        qi = quat_norm(qi);
    }
    quat_to_euler(qi, &r, &p, &y);
    near(y, 0.05, 1e-5, "yaw rate integrates to yaw angle");

    /* THE DISCRIMINATING TEST for the rotation convention.
     *
     * From a NON-TRIVIAL attitude, a pure body rate must turn the aircraft
     * about its OWN axis.  Rolled ninety degrees, the body pitch axis points
     * straight down in the world, so pulling swings the nose round the
     * horizon: yaw changes and pitch does not.
     *
     * Wings level, applying a body rate in the body frame and applying it in
     * the world frame give exactly the same answer, so every test flown
     * upright passes either way.  This one does not. */
    Quat qb = quat_from_euler(90.0 * DEG_TO_RAD, 0.0, 0.0);
    V3 wq_body = v3(0.0, 0.2, 0.0);          /* pure body pitch rate */
    for (int i = 0; i < 5000; ++i) {
        Quat d = rb_qdot(qb, wq_body);
        qb.w += d.w * 2e-4; qb.x += d.x * 2e-4;
        qb.y += d.y * 2e-4; qb.z += d.z * 2e-4;
        qb = quat_norm(qb);
    }
    quat_to_euler(qb, &r, &p, &y);
    near(r * RAD_TO_DEG, 90.0, 0.05, "banked 90: roll unchanged by body pitch");
    near(p * RAD_TO_DEG,  0.0, 0.05, "banked 90: body pitch does NOT change pitch");
    near(y * RAD_TO_DEG, 11.459, 0.05, "banked 90: body pitch swings the YAW");

    /* And the mirror case: a pure body YAW rate at ninety degrees of bank
     * points its axis along the world horizontal, so it pitches the nose. */
    Quat qc = quat_from_euler(90.0 * DEG_TO_RAD, 0.0, 0.0);
    V3 wr_body = v3(0.0, 0.0, 0.2);
    for (int i = 0; i < 5000; ++i) {
        Quat d = rb_qdot(qc, wr_body);
        qc.w += d.w * 2e-4; qc.x += d.x * 2e-4;
        qc.y += d.y * 2e-4; qc.z += d.z * 2e-4;
        qc = quat_norm(qc);
    }
    quat_to_euler(qc, &r, &p, &y);
    near(p * RAD_TO_DEG, -11.459, 0.05, "banked 90: body yaw pitches the nose down");

    /* Inertia solve must invert the inertia multiply, including the Ixz
     * coupling that only shows up in rolling manoeuvres. */
    Inertia I = {F16_IXX, F16_IYY, F16_IZZ, F16_IXZ};
    V3 wtest = v3(0.7, -0.2, 0.4);
    V3 back2 = rb_solve(&I, rb_Iw(&I, wtest));
    near(v3len(v3sub(back2, wtest)), 0.0, 1e-9, "rb_solve inverts rb_Iw");
    ok(F16_IXZ > 0.0, "Ixz present (roll-yaw coupling modelled)");

    /* With no external moment, angular momentum magnitude is conserved. */
    V3 wf = v3(1.2, 0.5, -0.3);
    double h0 = v3len(rb_Iw(&I, wf));
    for (int i = 0; i < 20000; ++i) {
        V3 Iw = rb_Iw(&I, wf);
        V3 M = v3scl(v3cross(wf, Iw), -1.0);
        V3 wd = rb_solve(&I, M);
        wf = v3add(wf, v3scl(wd, 1e-4));
    }
    near(v3len(rb_Iw(&I, wf)) / h0, 1.0, 2e-3, "angular momentum conserved");
}

/* ------------------------------------------------------------------- trim */
static void test_trim(void)
{
    group("trim");
    Aircraft ac; aircraft_init(&ac);
    TrimResult t;

    struct { double alt, kcas_hint, v; } pts[] = {
        {   0.0, 0, 180.0 },
        {3000.0, 0, 220.0 },
        {6000.0, 0, 260.0 },
        {9000.0, 0, 280.0 },
    };
    for (unsigned i = 0; i < sizeof pts / sizeof pts[0]; ++i) {
        char buf[96];
        int conv = trim_level(&ac, pts[i].alt, pts[i].v, &t);
        snprintf(buf, sizeof buf, "converges at %.0f m / %.0f m/s", pts[i].alt, pts[i].v);
        ok(conv, buf);
        if (!conv) continue;
        snprintf(buf, sizeof buf, "  alpha at %.0f m, deg", pts[i].alt);
        range(t.alpha_deg, -2.0, 20.0, buf);
        snprintf(buf, sizeof buf, "  throttle at %.0f m", pts[i].alt);
        range(t.throttle, 0.05, 1.0, buf);
    }

    /* Trimmed and left alone, it must actually stay there. */
    ok(trim_level(&ac, 3000.0, 220.0, &t), "trim for hands-off check");
    PilotInput in; memset(&in, 0, sizeof in);
    in.throttle = t.throttle;
    double alt0 = ac.alt;
    for (int i = 0; i < 60 * 30; ++i) aircraft_update(&ac, &in, 1.0 / 60.0);
    near(ac.alt - alt0, 0.0, 120.0, "altitude held for 30 s hands-off, m");
    range(ac.vtrue, 200.0, 245.0, "airspeed held for 30 s, m/s");

    /* Slower flight needs more alpha.  If this inverts, the lift curve is
     * upside down and nothing else will make sense. */
    TrimResult slow, fast;
    ok(trim_level(&ac, 3000.0, 150.0, &slow), "trim slow");
    ok(trim_level(&ac, 3000.0, 300.0, &fast), "trim fast");
    ok(slow.alpha_deg > fast.alpha_deg, "slower flight trims at higher alpha");
}

/* ---------------------------------------------- load factor and its sign */
static void test_load_factor(void)
{
    group("load factor");
    Aircraft ac; aircraft_init(&ac);
    TrimResult t;
    ok(trim_level(&ac, 3000.0, 250.0, &t), "trim for nz check");

    /* THE classic sign bug: body z points down, so nz needs a minus sign and
     * level flight must read +1, not -1. */
    near(ac.nz, 1.0, 0.05, "level flight reads +1 g");
    near(ac.ny, 0.0, 0.02, "no lateral g in level flight");

    /* Pull: aft stick must give MORE than 1 g, not less. */
    PilotInput in; memset(&in, 0, sizeof in);
    in.throttle = t.throttle;
    in.stick_pitch = 0.5;
    double nz_peak = 0.0;
    for (int i = 0; i < 60 * 3; ++i) {
        aircraft_update(&ac, &in, 1.0 / 60.0);
        if (ac.nz > nz_peak) nz_peak = ac.nz;
    }
    ok(nz_peak > 2.0, "aft stick produces positive g");
    ok(ac.s.omega.y > 0.0, "aft stick produces nose-up pitch rate");
}

/* --------------------------------------------------- control surface signs */
static void test_control_signs(void)
{
    group("control surface signs");
    Aircraft ac; aircraft_init(&ac);
    TrimResult t;
    ok(trim_level(&ac, 3000.0, 250.0, &t), "trim for surface sign check");

    /* Probe the bare airframe open-loop, so the FCS cannot mask a reversed
     * surface by simply commanding the opposite deflection. */
    FlightState s = ac.s;

    s.de = ac.s.de - 5.0;                       /* stabilator trailing edge UP */
    FlightState d = aircraft_derivative_openloop(&ac, &s, t.throttle, 0, 0);
    ok(d.omega.y > 0.0, "stabilator trailing edge up pitches nose up");

    s = ac.s; s.de = ac.s.de + 5.0;
    d = aircraft_derivative_openloop(&ac, &s, t.throttle, 0, 0);
    ok(d.omega.y < 0.0, "stabilator trailing edge down pitches nose down");

    s = ac.s; s.da = -10.0;                     /* negative aileron per tables */
    d = aircraft_derivative_openloop(&ac, &s, t.throttle, 0, 0);
    ok(d.omega.x > 0.0, "negative aileron rolls right");

    s = ac.s; s.dr = -10.0;
    d = aircraft_derivative_openloop(&ac, &s, t.throttle, 0, 0);
    ok(d.omega.z > 0.0, "negative rudder yaws right");

    /* Static stability: displaced in alpha, the pitching moment must push
     * back toward trim. */
    s = ac.s;
    double V = v3len(s.vel);
    double a_trim = atan2(s.vel.z, s.vel.x);
    s.vel = v3(V * cos(a_trim + 0.05), 0.0, V * sin(a_trim + 0.05));
    d = aircraft_derivative_openloop(&ac, &s, t.throttle, 0, 0);
    ok(d.omega.y < 0.0, "increased alpha gives nose-down moment (statically stable)");

    /* Sideslip must be resisted. */
    s = ac.s;
    s.vel = v3(s.vel.x, 8.0, s.vel.z);
    d = aircraft_derivative_openloop(&ac, &s, t.throttle, 0, 0);
    ok(d.omega.z > 0.0, "right sideslip yaws right (weathercock)");
    ok(d.omega.x < 0.0, "right sideslip rolls left (dihedral)");
}

/* ------------------------------------------------- closed loop, FCS limits */
static void test_fcs_limits(void)
{
    group("flight control limiters");
    Aircraft ac; aircraft_init(&ac);
    TrimResult t;

    /* Full aft stick snatch.  WITHOUT the lead term in the AOA limiter this
     * sails past 40 deg into a region the tables do not model. */
    ok(trim_level(&ac, 6000.0, 200.0, &t), "trim for AOA limiter check");
    PilotInput in; memset(&in, 0, sizeof in);
    in.throttle = 1.0;
    in.stick_pitch = 1.0;
    double a_peak = -99.0;
    for (int i = 0; i < 60 * 12; ++i) {
        aircraft_update(&ac, &in, 1.0 / 60.0);
        if (ac.alpha_deg > a_peak) a_peak = ac.alpha_deg;
    }
    range(a_peak, 15.0, 27.0, "peak alpha under full aft stick, deg");

    /* g limiter. */
    ok(trim_level(&ac, 3000.0, 320.0, &t), "trim for g limiter check");
    memset(&in, 0, sizeof in);
    in.throttle = 1.0;
    in.stick_pitch = 1.0;
    double nz_peak = 0.0;
    for (int i = 0; i < 60 * 8; ++i) {
        aircraft_update(&ac, &in, 1.0 / 60.0);
        if (ac.nz > nz_peak) nz_peak = ac.nz;
    }
    range(nz_peak, 6.0, 10.0, "peak g under full aft stick");

    /* Roll rate command. */
    ok(trim_level(&ac, 3000.0, 250.0, &t), "trim for roll check");
    memset(&in, 0, sizeof in);
    in.throttle = t.throttle;
    in.stick_roll = 1.0;
    double p_peak = 0.0;
    for (int i = 0; i < 60 * 3; ++i) {
        aircraft_update(&ac, &in, 1.0 / 60.0);
        double p = ac.s.omega.x * RAD_TO_DEG;
        if (p > p_peak) p_peak = p;
    }
    range(p_peak, 90.0, 330.0, "peak roll rate to the right, deg/s");

    /* And the other way. */
    ok(trim_level(&ac, 3000.0, 250.0, &t), "trim for left roll check");
    memset(&in, 0, sizeof in);
    in.throttle = t.throttle;
    in.stick_roll = -1.0;
    double p_min = 0.0;
    for (int i = 0; i < 60 * 3; ++i) {
        aircraft_update(&ac, &in, 1.0 / 60.0);
        double p = ac.s.omega.x * RAD_TO_DEG;
        if (p < p_min) p_min = p;
    }
    ok(p_min < -90.0, "left stick rolls left");
}

/* ------------------------------------------------------- performance sanity */
static void test_performance(void)
{
    group("performance envelope");
    Aircraft ac; aircraft_init(&ac);
    TrimResult t;

    /* Thrust required in cruise should be a modest fraction of what is
     * available -- a fighter at 20 500 lb is not thrust limited at 250 m/s. */
    ok(trim_level(&ac, 6000.0, 250.0, &t), "trim at 6 km / 250 m/s");
    range(t.throttle, 0.1, 0.8, "cruise throttle fraction");

    /* Sustained climb at military power. */
    ok(trim_level(&ac, 1000.0, 200.0, &t), "trim for climb test");
    PilotInput in; memset(&in, 0, sizeof in);
    in.throttle = 0.77;
    in.stick_pitch = 0.06;
    double alt0 = ac.alt;
    for (int i = 0; i < 60 * 20; ++i) aircraft_update(&ac, &in, 1.0 / 60.0);
    double roc = (ac.alt - alt0) / 20.0;
    range(roc, 20.0, 400.0, "climb rate at military power, m/s");

    /* Thrust-to-weight at full augmentation, sea level static. */
    double tw = engine_thrust_lbf(100.0, 0.0, 0.0) * LBF_TO_N
              / (F16_MASS_KG * 9.80665);
    range(tw, 0.85, 1.15, "sea level static thrust to weight");

    /* Maximum usable lift coefficient at the FCS alpha limit. */
    double cz = aero_f16_cz(25.2, 0.0, 0.0);
    double d2[2]; aero_f16_cxcm(25.2, 0.0, d2);
    double a = 25.2 * DEG_TO_RAD;
    double clmax = -cz * cos(a) + d2[0] * sin(a);
    range(clmax, 1.2, 1.9, "CL at the 25.2 deg alpha limit");

    double vstall = sqrt(2.0 * F16_MASS_KG * 9.80665 / (1.225 * F16_S_M2 * clmax));
    range(vstall / KT_TO_MS, 100.0, 150.0, "1 g stall speed, kt");
}

/* ------------------------------------------------------------- speed brake */

/* A speed brake that does nothing is worse than none at all: the pilot flies
 * the approach believing the energy is being managed.  These pin the size of
 * the effect against the published increment, the transit time, and the
 * blowdown -- the last of which is the one nobody would notice was missing
 * until the aircraft was decelerating supersonically like a trainer. */
static void test_speedbrake(void)
{
    group("speed brake");
    Aircraft ac; aircraft_init(&ac);
    TrimResult t;
    ok(trim_level(&ac, 1500.0, 90.0, &t), "trim at 1.5 km / 90 m/s");

    PilotInput in; memset(&in, 0, sizeof in);
    in.throttle = t.throttle;
    turb_init(&ac.turb, 1u, TURB_OFF);

    /* Closed: the state must stay shut and stay shut. */
    near(ac.s.sb, 0.0, 1e-12, "starts closed");

    /* Transit.  Commanded fully open, it should be there in about two
     * seconds and not before one. */
    in.speedbrake = 1.0;
    double t_open = -1.0;
    for (int i = 0; i < 120 * 6; ++i) {
        aircraft_update(&ac, &in, 1.0 / 120.0);
        if (t_open < 0.0 && ac.s.sb > 0.99) t_open = i / 120.0;
    }
    range(t_open, 1.4, 3.0, "time to full deflection, s");
    near(ac.s.sb, 1.0, 1e-6, "reaches the stop and stops there");

    /* Drag increment.  Measured as the change in longitudinal specific force
     * with everything else frozen, which is the only way to see the brake on
     * its own -- flying the aircraft lets the speed change and the drag with
     * it. */
    Aircraft a2; aircraft_init(&a2);
    ok(trim_level(&a2, 1500.0, 200.0, &t), "trim at 1.5 km / 200 m/s");
    FlightState s_closed = a2.s;
    FlightState s_open = a2.s; s_open.sb = 1.0;
    FlightState d_closed = aircraft_derivative_openloop(&a2, &s_closed, t.throttle, 0, 0);
    FlightState d_open   = aircraft_derivative_openloop(&a2, &s_open,   t.throttle, 0, 0);
    double ddrag = (d_closed.vel.x - d_open.vel.x) * F16_MASS_KG;   /* newtons */
    ok(ddrag > 0.0, "open costs energy rather than adding it");
    /* 0.062 * qbar * S at 200 m/s, 1.5 km: rho = 1.058, qbar = 21 160 Pa. */
    double expect = 0.062 * 0.5 * 1.0581 * 200.0 * 200.0 * F16_S_M2;
    near(ddrag / expect, 1.0, 0.06, "drag increment matches 0.062 in CD");

    /* Blowdown: the same command must not produce the same deflection at
     * high dynamic pressure. */
    Aircraft a3; aircraft_init(&a3);
    aircraft_set_flight(&a3, 500.0, 300.0, 2.0, 0.0);
    turb_init(&a3.turb, 1u, TURB_OFF);
    PilotInput fast; memset(&fast, 0, sizeof fast);
    fast.throttle = 1.0; fast.speedbrake = 1.0;
    for (int i = 0; i < 120 * 5; ++i) aircraft_update(&a3, &fast, 1.0 / 120.0);
    ok(a3.s.sb < 0.85, "blown down by dynamic pressure at 300 m/s");
    ok(a3.s.sb > 0.30, "still worth something when blown down");

    /* And the deceleration it produces has to be usable: a fighter on
     * approach wants roughly half a metre per second per second out of it. */
    Aircraft a4; aircraft_init(&a4);
    ok(trim_level(&a4, 1500.0, 90.0, &t), "trim for the deceleration check");
    turb_init(&a4.turb, 1u, TURB_OFF);
    PilotInput ap; memset(&ap, 0, sizeof ap);
    ap.throttle = t.throttle; ap.speedbrake = 1.0;
    double v0 = a4.vtrue;
    for (int i = 0; i < 120 * 10; ++i) aircraft_update(&a4, &ap, 1.0 / 120.0);
    range((v0 - a4.vtrue) / 10.0, 0.3, 4.0, "deceleration on approach, m/s^2");
}

/* ------------------------------------------------------------ ground model */
static void test_ground(void)
{
    group("landing gear and ground reaction");
    Aircraft ac; aircraft_init(&ac);

    /* Drop it onto the runway and let it settle. */
    ac.s.pos = v3(0, 0, -(GEAR_CONTACT_Z + 0.05));
    ac.s.vel = v3(0, 0, 0);
    ac.s.att = quat_ident();
    ac.s.omega = v3(0, 0, 0);
    ac.s.gear = 1.0;
    ac.ground_z = 0.0;
    PilotInput in; memset(&in, 0, sizeof in);
    in.gear_down = 1; in.brake = 1.0;
    for (int i = 0; i < 60 * 20; ++i) aircraft_update(&ac, &in, 1.0 / 240.0);

    ok(ac.wow, "weight on wheels after settling");
    range(ac.alt, GEAR_CONTACT_Z - 0.35, GEAR_CONTACT_Z - 0.02,
          "resting CG height, m");
    near(v3len(ac.s.vel), 0.0, 0.5, "at rest, m/s");
    double roll, pitch, yaw;
    quat_to_euler(ac.s.att, &roll, &pitch, &yaw);
    near(pitch * RAD_TO_DEG, 0.0, 4.0, "sits near level, deg");
    near(roll * RAD_TO_DEG, 0.0, 1.0, "sits wings level, deg");

    /* Static load split: the nose leg should carry roughly 12% of the
     * weight, which is what the CG position was derived from. */
    double fn_nose = 120000.0 * ac.gearstate.stroke[0];
    double fn_main = 290000.0 * (ac.gearstate.stroke[1] + ac.gearstate.stroke[2]);
    double frac = fn_nose / (fn_nose + fn_main + 1e-9);
    range(frac, 0.05, 0.22, "nose gear share of static weight");

    /* Weight-on-wheels debounce: a short bounce must not clear the latch,
     * because gear and FCS logic hang off it. */
    GearState g; gear_init(&g);
    GearLoads gl;
    Quat lvl = quat_ident();
    gear_loads(&g, v3(0, 0, -(GEAR_CONTACT_Z - 0.1)), v3(0,0,0), lvl, v3(0,0,0),
               0.0, 1.0, 0.0, 0.0, 1.0 / 60.0, &gl);
    ok(g.wow, "latch sets on contact");
    for (int i = 0; i < 3; ++i)   /* 50 ms airborne */
        gear_loads(&g, v3(0, 0, -(GEAR_CONTACT_Z + 2.0)), v3(0,0,0), lvl, v3(0,0,0),
                   0.0, 1.0, 0.0, 0.0, 1.0 / 60.0, &gl);
    ok(g.wow, "latch survives a 50 ms bounce");
    for (int i = 0; i < 30; ++i)  /* half a second airborne */
        gear_loads(&g, v3(0, 0, -(GEAR_CONTACT_Z + 2.0)), v3(0,0,0), lvl, v3(0,0,0),
                   0.0, 1.0, 0.0, 0.0, 1.0 / 60.0, &gl);
    ok(!g.wow, "latch clears after a real liftoff");

    /* Nose-wheel steering authority against groundspeed.  The same commanded
     * angle has to produce a much smaller yawing moment at rotation speed
     * than on the ramp -- otherwise the deflection that turns onto the runway
     * is a swerve at 140 kt, which is the single thing that makes a simulated
     * takeoff roll feel like a video game.
     *
     * Measured as the yawing moment out of the gear model with the normal
     * load held identical at both speeds, so it is the steering schedule
     * being read and not the wing unloading the nose leg. */
    near(gear_nws_authority(0.0), 1.0, 1e-12, "full steering authority at rest");
    ok(gear_nws_authority(25.0) < 0.55, "half authority by 49 kt");
    ok(gear_nws_authority(70.0) < 0.35, "little authority at rotation speed");
    ok(gear_nws_authority(200.0) > 0.10, "the nose wheel never goes fully dead");
    ok(gear_nws_authority(10.0) > gear_nws_authority(40.0),
       "authority is monotonic in groundspeed");

    /* And the sign still comes out of the tyre model the right way round:
     * right steering has to yaw right.  Deliberately a small angle -- 20 deg
     * saturates the friction circle at both speeds, which hides the schedule
     * behind a clip and makes the comparison meaningless. */
    GearState g2; gear_init(&g2);
    GearLoads slow, fast;
    V3 rest = v3(0, 0, -(GEAR_CONTACT_Z - 0.14));
    double steer = 4.0 * DEG_TO_RAD;
    gear_loads(&g2, rest, v3( 5.0, 0, 0), lvl, v3(0,0,0),
               0.0, 1.0, 0.0, steer, 1.0 / 120.0, &slow);
    gear_loads(&g2, rest, v3(70.0, 0, 0), lvl, v3(0,0,0),
               0.0, 1.0, 0.0, steer, 1.0 / 120.0, &fast);
    ok(slow.moment.z > 0.0, "right steering yaws right at taxi speed");
    ok(fast.moment.z > 0.0, "still steers the same way at speed");
    ok(fabs(fast.moment.z) < 0.5 * fabs(slow.moment.z),
       "the same command is far gentler at speed");
}

/* ---------------------------------------------------- integrator stability */
static void test_integrator(void)
{
    group("integrator");
    Aircraft ac; aircraft_init(&ac);
    TrimResult t;
    ok(trim_level(&ac, 5000.0, 250.0, &t), "trim for integrator check");

    /* Same manoeuvre at two step sizes must land in nearly the same place.
     * A step-size-dependent result means something in here is not actually
     * being integrated. */
    Aircraft a1 = ac, a2 = ac;
    PilotInput in; memset(&in, 0, sizeof in);
    in.throttle = t.throttle; in.stick_pitch = 0.3; in.stick_roll = 0.2;
    for (int i = 0; i < 60 * 10; ++i)  aircraft_update(&a1, &in, 1.0 / 60.0);
    for (int i = 0; i < 240 * 10; ++i) aircraft_update(&a2, &in, 1.0 / 240.0);
    double dpos = v3len(v3sub(a1.s.pos, a2.s.pos));
    range(dpos, 0.0, 60.0, "60 Hz vs 240 Hz divergence after 10 s, m");

    /* Attitude quaternion must stay normalised. */
    double n = sqrt(a1.s.att.w*a1.s.att.w + a1.s.att.x*a1.s.att.x
                  + a1.s.att.y*a1.s.att.y + a1.s.att.z*a1.s.att.z);
    near(n, 1.0, 1e-9, "quaternion stays unit length");

    /* Nothing may go non-finite. */
    ok(isfinite(a1.s.pos.x) && isfinite(a1.s.vel.x) && isfinite(a1.s.omega.x)
       && isfinite(a1.nz), "state stays finite");
}

/* ---------------------------------------------------------------- terrain */
static void test_terrain(void)
{
    group("terrain heightfield");

    /* Noise distribution.  A hash written with floating point multiplies
     * overflows 2^53 and loses its low bits; the visible result is not
     * obvious artefacts but a distribution whose median slides away from 0.5,
     * which flattens the terrain into a plate.  Pin the shape of it. */
    double sum = 0.0, lo = 1e9, hi = -1e9;
    int n = 0, below = 0;
    const int N = 220;
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) {
            float v = hf_noise2(11, i * 0.37f + 0.11f, j * 0.41f + 0.07f);
            sum += v; n++;
            if (v < 0.5f) below++;
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
    near(sum / n, 0.5, 0.02, "noise mean");
    near((double)below / n, 0.5, 0.04, "fraction of samples below 0.5");
    range(lo, 0.0, 0.08, "noise minimum");
    range(hi, 0.92, 1.0, "noise maximum");

    /* Elevation must actually vary: a degenerate hash gives a constant. */
    double emin = 1e9, emax = -1e9, esum = 0.0; int en = 0;
    for (int i = -60; i <= 60; ++i)
        for (int j = -60; j <= 60; ++j) {
            float h = hf_height(i * 431.0f + 9000.0f, j * 397.0f + 9000.0f);
            if (h < emin) emin = h;
            if (h > emax) emax = h;
            esum += h; en++;
        }
    ok(emax - emin > 300.0, "terrain has more than 300 m of relief");
    range(esum / en, -50.0, 900.0, "mean elevation, m");

    /* The airfield must be dead flat, or the runway sits on a slope and the
     * gear model fights the terrain on every landing. */
    double amax = -1e9, amin = 1e9;
    for (int i = -14; i <= 14; ++i)
        for (int j = -4; j <= 4; ++j) {
            float h = hf_height(i * 100.0f, j * 5.0f);
            if (h > amax) amax = h;
            if (h < amin) amin = h;
        }
    near(amax, RUNWAY_ELEVATION, 0.01, "runway highest point");
    near(amin, RUNWAY_ELEVATION, 0.01, "runway lowest point");

    /* ---- landcover.
     *
     * hf_forest_density() has two consumers that must agree: scatter.c plants
     * billboard trees from it, and terrain.c bakes it into the texture the
     * ground shader paints forest with.  What can go wrong is not a crash but
     * a landscape where the dark green is in one place and the trees are in
     * another, so what is pinned here is the DISTRIBUTION -- a mask that has
     * quietly become all-forest or no-forest still renders, and still looks
     * like terrain, just with nothing distinct on it. */
    int wooded = 0, open_ground = 0, cells = 0, in_unit = 1;
    for (int i = -50; i <= 50; ++i)
        for (int j = -50; j <= 50; ++j) {
            float c = hf_forest_density(i * 480.0f, j * 480.0f);
            /* Everything downstream treats this as a probability, and a value
             * a few ULP outside [0,1] comes back as a negative blend weight
             * one subtraction later.  One assertion for the whole sweep: ten
             * thousand lines of "ok" is not a test report. */
            if (!(c >= 0.0f && c <= 1.0f)) in_unit = 0;
            if (c > 0.5f) wooded++;
            if (c < 0.05f) open_ground++;
            cells++;
        }
    ok(in_unit, "forest density stays inside [0,1] over the whole map");
    range((double)wooded / cells, 0.10, 0.55, "fraction of the map in forest");
    range((double)open_ground / cells, 0.25, 0.80, "fraction in open country");

    /* Nothing grows on the aerodrome.  Trees on the approach are an obstacle
     * in the flight model's hard-point check and a wall across the view on
     * short final. */
    near(hf_forest_density(0.0f, 0.0f), 0.0, 1e-6, "no forest on the runway");
    near(hf_forest_density(-1400.0f, 300.0f), 0.0, 1e-6, "none on the apron");
    near(hf_airfield(0.0f, 0.0f), 1.0, 1e-6, "airfield mask is 1 at the origin");
    near(hf_airfield(30000.0f, 30000.0f), 0.0, 1e-6, "and 0 out in the country");
    ok(hf_airfield(2000.0f, 0.0f) > hf_airfield(6000.0f, 0.0f),
       "airfield mask falls off with distance");

    /* Deterministic: the renderer bakes a texture from this while the flight
     * model calls it directly, and they have to agree. */
    ok(hf_height(1234.5f, -876.25f) == hf_height(1234.5f, -876.25f),
       "height function is deterministic");

    float nrm[3];
    hf_normal(0.0f, 0.0f, nrm);
    near(nrm[2], 1.0, 1e-4, "runway normal points straight up");

    /* THE APPROACH CORRIDOR.
     *
     * The runway lies along the north axis, so both approaches run through
     * y = 0.  Whatever the mountains do elsewhere, a straight-in from either
     * end has to stay clear of rock -- that is the difference between scenery
     * and a wall.  Pinned here because the placement table in heightfield.c is
     * exactly the sort of thing that gets nudged later. */
    double corridor_peak = 0.0;
    for (float x = -26000.0f; x <= 26000.0f; x += 250.0f)
        for (float y = -2000.0f; y <= 2000.0f; y += 125.0f) {
            double h = hf_height(x, y);
            if (h > corridor_peak) corridor_peak = h;
        }
    range(corridor_peak, 0.0, 260.0,
          "highest ground in the approach corridor, m");

    /* A 3 degree glideslope from 10 km out passes 524 m above the threshold;
     * nothing on the centreline may reach it. */
    int slope_clear = 1;
    for (float d = 1500.0f; d <= 22000.0f; d += 200.0f) {
        double glide = (d - RUNWAY_HALF_LENGTH) * 0.0524;   /* tan 3 deg */
        if (hf_height(-d, 0.0f) > glide) slope_clear = 0;
        if (hf_height( d, 0.0f) > glide) slope_clear = 0;
    }
    ok(slope_clear, "3 degree glideslope is clear at both ends");

    /* And the mountains have to actually be there. */
    double peak = 0.0;
    for (float x = -28000.0f; x <= 28000.0f; x += 400.0f)
        for (float y = -28000.0f; y <= 28000.0f; y += 400.0f) {
            double h = hf_height(x, y);
            if (h > peak) peak = h;
        }
    range(peak, 1500.0, 3000.0, "highest peak on the map, m");
}

/* ------------------------------------------------------- takeoff end to end */
static void test_takeoff(void)
{
    group("takeoff");
    Aircraft ac; aircraft_init(&ac);
    ac.s.pos = v3(-RUNWAY_HALF_LENGTH + 250.0, 0.0, -(GEAR_CONTACT_Z - 0.14));
    ac.s.vel = v3(0, 0, 0);
    ac.s.att = quat_from_euler(0, 0, 0);
    ac.s.omega = v3(0, 0, 0);
    ac.s.gear = 1.0;
    ac.s.power = 20.0;
    ac.ground_z = 0.0;
    fcs_init(&ac.fcs);
    gear_init(&ac.gearstate);

    PilotInput in; memset(&in, 0, sizeof in);
    in.gear_down = 1;
    in.throttle = 1.0;

    double x0 = ac.s.pos.x;
    double roll_dist = -1.0, t_airborne = -1.0;
    double max_track = 0.0;
    const double dt = 1.0 / 120.0;

    for (int i = 0; i < 120 * 90; ++i) {
        double t = i * dt;
        double kias = ac.cas / KT_TO_MS;

        /* Rotate at 145 kt, then fly a pitch attitude.  Holding a fixed
         * stick deflection instead would be commanding a constant 2.8 g,
         * which flies a very tidy loop and finishes pointing at the ground --
         * a property of the g-command control laws, not a bug. */
        if (kias > 145.0) {
            double rr, pp, yy;
            quat_to_euler(ac.s.att, &rr, &pp, &yy);
            double target = (t_airborne < 0.0) ? 10.0 : 14.0;
            double e = target - pp * RAD_TO_DEG;
            in.stick_pitch = fmax(-0.4, fmin(0.45, 0.045 * e));
        }
        if (t_airborne > 0.0 && t - t_airborne > 3.0) {
            in.gear_down = 0;
            in.throttle = 0.77;          /* back to military for the climb */
        }

        /* Keep it on the centreline.  Position feedback alone lags badly --
         * the aircraft has heading dynamics between the steering input and
         * the lateral position, so a pure position loop wanders in the gusts.
         * Correcting heading as well is what a real pilot does. */
        {
            double rr, pp, yy;
            quat_to_euler(ac.s.att, &rr, &pp, &yy);
            double cmd = -(0.020 * ac.s.pos.y + 0.90 * yy * RAD_TO_DEG);
            in.steer = fmax(-0.6, fmin(0.6, cmd));
        }

        aircraft_update(&ac, &in, dt);

        if (ac.wow && fabs(ac.s.pos.y) > max_track) max_track = fabs(ac.s.pos.y);
        if (!ac.wow && t_airborne < 0.0 && ac.alt > 3.0) {
            t_airborne = t;
            roll_dist = ac.s.pos.x - x0;
        }
    }

    ok(t_airborne > 0.0, "gets airborne");
    range(roll_dist, 300.0, 1500.0, "takeoff roll, m");
    range(t_airborne, 8.0, 40.0, "time to liftoff, s");
    range(max_track, 0.0, 12.0, "lateral deviation during the roll, m");
    ok(ac.alt > 400.0, "climbs away");
    near(ac.s.gear, 0.0, 0.01, "gear retracted");
    ok(ac.alpha_deg < 27.0, "stays inside the alpha limit throughout");
    ok(isfinite(ac.alt) && isfinite(ac.vtrue), "state finite after takeoff");
    printf("       (roll %.0f m, liftoff at %.1f s, %.0f m after 90 s)\n",
           roll_dist, t_airborne, ac.alt);
}

/* --------------------------------------------------- compressibility drag */

/* Largest true airspeed that can be trimmed at less than full throttle. */
static double max_level_speed(Aircraft *ac, double alt, double lo, double hi)
{
    TrimResult t;
    for (int i = 0; i < 42; ++i) {
        double mid = 0.5 * (lo + hi);
        if (trim_level(ac, alt, mid, &t) && t.throttle < 0.999) lo = mid;
        else hi = mid;
    }
    return lo;
}

static void test_wave_drag(void)
{
    group("transonic drag rise");
    near(aero_cd_wave(0.30), 0.0, 1e-12, "no wave drag at M 0.30");
    near(aero_cd_wave(0.85), 0.0, 1e-12, "no wave drag at the onset Mach");
    ok(aero_cd_wave(0.95) > 0.0, "drag rises through the transonic");
    ok(aero_cd_wave(1.10) > aero_cd_wave(0.95), "still rising at M 1.10");
    ok(aero_cd_wave(1.60) < aero_cd_wave(1.10), "falls away past the peak");

    int mono = 1;
    double prev = -1.0;
    for (double m = 0.5; m <= 1.10; m += 0.01) {
        double v = aero_cd_wave(m);
        if (v < prev - 1e-12) mono = 0;
        prev = v;
    }
    ok(mono, "onset is monotone");

    /* The magnitude is anchored on published performance, not invented: an
     * F-16 does roughly Mach 1.2 on the deck and Mach 2 in the tropopause.
     * Without any wave drag at all the sea level figure comes out past
     * Mach 1.6, which is how you notice the tables are subsonic. */
    Aircraft ac; aircraft_init(&ac);
    Atmosphere a;
    double v0 = max_level_speed(&ac, 0.0, 200.0, 700.0);
    atmosphere_at(0.0, &a);
    range(v0 / a.a, 1.05, 1.35, "maximum level Mach at sea level");

    double v11 = max_level_speed(&ac, 11000.0, 200.0, 900.0);
    atmosphere_at(11000.0, &a);
    range(v11 / a.a, 1.70, 2.20, "maximum level Mach at 11 km");
}

/* ------------------------------------------------------------------- fuel */
static void test_fuel(void)
{
    group("fuel and variable mass");

    /* The unit conversion on its own.  An earlier version of this project
     * dropped both the pound and the pound-force factor and burned fuel ten
     * times too fast, which reads as a short-legged aeroplane. */
    near(TSFC_IMP_TO_SI, 2.83248e-5, 1e-9, "lb/(lbf h) -> kg/(N s)");
    near(F16_EMPTY_KG + F16_FUEL_REF_KG, F16_MASS_KG, 1e-6,
         "empty plus reference fuel is the reference weight");

    double mil = engine_fuel_flow(50.0, 12680.0 * LBF_TO_N);
    near(mil, 1.182, 0.02, "military flow at sea level, kg/s");
    double ab = engine_fuel_flow(100.0, 20000.0 * LBF_TO_N);
    near(ab, 4.888, 0.05, "full afterburner flow at sea level, kg/s");
    ok(ab / mil > 3.5, "afterburner burns several times military");

    /* Full internal fuel at full augmentation lasts about ten minutes --
     * the number every F-16 pilot quotes. */
    range(F16_FUEL_MAX_KG / ab / 60.0, 8.0, 14.0,
          "full tank endurance at max AB, minutes");
    range(F16_FUEL_MAX_KG / mil / 60.0, 35.0, 60.0,
          "full tank endurance at military, minutes");

    /* And it actually comes out of the state. */
    Aircraft ac; aircraft_init(&ac);
    TrimResult t;
    ok(trim_level(&ac, 5000.0, 250.0, &t), "trim for fuel burn");
    near(ac.s.fuel, F16_FUEL_REF_KG, 1e-6, "trim preserves the fuel load");
    double f0 = ac.s.fuel, m0 = ac.mass;
    PilotInput in; memset(&in, 0, sizeof in);
    in.throttle = 1.0;
    for (int i = 0; i < 120 * 60; ++i) aircraft_update(&ac, &in, 1.0 / 120.0);
    ok(ac.s.fuel < f0, "fuel decreases");
    range(f0 - ac.s.fuel, 120.0, 340.0, "burnt in 60 s at full AB, kg");
    near(ac.mass, F16_EMPTY_KG + ac.s.fuel, 1e-6, "mass tracks the fuel");
    ok(ac.mass < m0, "aircraft gets lighter");
    ok(isfinite(ac.s.fuel) && isfinite(ac.mass), "fuel and mass stay finite");
}

/* ---------------------------------------------------------- ground effect */
static void test_ground_effect(void)
{
    group("ground effect");
    double dcx, fcz;

    aero_ground_effect(50.0, 0.5, &dcx, &fcz);
    near(dcx, 0.0, 1e-12, "inert well clear of the ground");
    near(fcz, 1.0, 1e-12, "no lift change well clear");

    aero_ground_effect(0.2, 0.5, &dcx, &fcz);
    ok(dcx > 0.0, "induced drag falls in ground effect");
    ok(fcz > 1.0, "lift rises in ground effect");
    range(fcz, 1.0, 1.10, "lift increase stays modest");

    double d_low, f_low, d_high, f_high;
    aero_ground_effect(0.5, 0.6, &d_low, &f_low);
    aero_ground_effect(4.0, 0.6, &d_high, &f_high);
    ok(d_low > d_high, "effect strengthens closer to the ground");

    /* It has to scale with lift: there is no induced drag to save at zero
     * lift, so a stationary aircraft gains nothing. */
    aero_ground_effect(0.3, 0.0, &dcx, &fcz);
    near(dcx, 0.0, 1e-12, "no drag saving at zero lift");
}

/* ------------------------------------------------------------- turbulence */
static void test_turbulence(void)
{
    group("turbulence");
    Turbulence t;

    turb_init(&t, 1, TURB_OFF);
    V3 w = turb_update(&t, 1000.0, 200.0, 1.0 / 60.0);
    near(v3len(w), 0.0, 1e-12, "off means off");

    /* Stationary RMS must equal the requested intensity. */
    turb_init(&t, 12345, TURB_MODERATE);
    for (int i = 0; i < 4000; ++i) turb_update(&t, 3000.0, 250.0, 1.0 / 60.0);
    double su = 0, sv = 0, n = 0;
    for (int i = 0; i < 300000; ++i) {
        V3 g = turb_update(&t, 3000.0, 250.0, 1.0 / 60.0);
        su += g.x * g.x; sv += g.y * g.y; n++;
    }
    near(sqrt(su / n), 3.0, 0.25, "along-track RMS matches sigma");
    near(sqrt(sv / n), 3.0, 0.25, "cross-track RMS matches sigma");

    /* THE step-size guard.  An Euler discretisation of the shaping filter
     * scales its output with dt, so the turbulence would silently change
     * strength whenever the physics rate changed -- and the physics rate is
     * exactly the sort of thing that gets adjusted later. */
    turb_init(&t, 999, TURB_MODERATE);
    for (int i = 0; i < 20000; ++i) turb_update(&t, 3000.0, 250.0, 1.0 / 240.0);
    double s2 = 0; n = 0;
    for (int i = 0; i < 400000; ++i) {
        V3 g = turb_update(&t, 3000.0, 250.0, 1.0 / 240.0);
        s2 += g.x * g.x; n++;
    }
    near(sqrt(s2 / n), 3.0, 0.25, "RMS is independent of the step size");

    /* Deterministic, so a regression run repeats exactly. */
    Turbulence a, b;
    turb_init(&a, 777, TURB_SEVERE);
    turb_init(&b, 777, TURB_SEVERE);
    int same = 1;
    for (int i = 0; i < 500; ++i) {
        V3 ga = turb_update(&a, 500.0, 180.0, 1.0 / 60.0);
        V3 gb = turb_update(&b, 500.0, 180.0, 1.0 / 60.0);
        if (v3len(v3sub(ga, gb)) > 0.0) same = 0;
    }
    ok(same, "same seed gives the same gust history");
    ok(turb_sigma(TURB_SEVERE) > turb_sigma(TURB_LIGHT), "severe exceeds light");
}

/* ------------------------------------------------------------------ crash */
static void set_on_ground(Aircraft *ac, double roll_deg, double pitch_deg,
                          double height, double gear)
{
    aircraft_init(ac);
    ac->s.pos = v3(0.0, 0.0, -height);
    ac->s.vel = v3(0, 0, 0);
    ac->s.att = quat_from_euler(roll_deg * DEG_TO_RAD, pitch_deg * DEG_TO_RAD, 0.0);
    ac->s.omega = v3(0, 0, 0);
    ac->s.gear = gear;
    ac->ground_z = 0.0;
    turb_init(&ac->turb, 1, TURB_OFF);
    fcs_init(&ac->fcs);
    gear_init(&ac->gearstate);
}

static void test_crash(void)
{
    group("crash detection");
    Aircraft ac;
    PilotInput in; memset(&in, 0, sizeof in);
    in.gear_down = 1;

    /* Parked normally: no crash, ever. */
    set_on_ground(&ac, 0, 0, GEAR_CONTACT_Z - 0.05, 1.0);
    for (int i = 0; i < 240 * 5; ++i) aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_NONE, "sitting on the wheels is not a crash");

    /* Wheels up on the same spot: the belly is through the ground. */
    memset(&in, 0, sizeof in);
    set_on_ground(&ac, 0, 0, 1.0, 0.0);
    aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_GEAR_UP, "belly contact with the gear up");

    /* Bank far enough and the wingtip finds the ground first.  Nothing in
     * the code tests for a wingtip: the hard point geometry does it. */
    in.gear_down = 1;
    set_on_ground(&ac, 15.0, 0, GEAR_CONTACT_Z - 0.05, 1.0);
    aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_NONE, "15 deg of bank still clears");
    set_on_ground(&ac, 30.0, 0, GEAR_CONTACT_Z - 0.05, 1.0);
    aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_TERRAIN, "30 deg of bank strikes a wingtip");

    /* Over-rotation drags the tail. */
    set_on_ground(&ac, 0, 12.0, GEAR_CONTACT_Z - 0.05, 1.0);
    aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_NONE, "12 deg of rotation clears the tail");
    set_on_ground(&ac, 0, 22.0, GEAR_CONTACT_Z - 0.05, 1.0);
    aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_TERRAIN, "22 deg of rotation strikes the tail");

    /* Arriving too fast folds the gear. */
    set_on_ground(&ac, 0, 0, GEAR_CONTACT_Z + 0.05, 1.0);
    ac.s.vel = v3(60.0, 0.0, 9.0);            /* about 9 m/s of sink */
    for (int i = 0; i < 240 && ac.crashed == CRASH_NONE; ++i)
        aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_HARD_LANDING, "9 m/s arrival collapses the gear");

    /* A normal touchdown does not. */
    set_on_ground(&ac, 0, 0, GEAR_CONTACT_Z + 0.05, 1.0);
    ac.s.vel = v3(65.0, 0.0, 1.5);
    for (int i = 0; i < 240 * 3; ++i) aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_NONE, "1.5 m/s arrival is a landing, not a crash");
    range(ac.touchdown_sink, 0.5, 3.0, "touchdown sink rate recorded, m/s");

    /* Structural limits. */
    aircraft_init(&ac);
    turb_init(&ac.turb, 1, TURB_OFF);
    aircraft_set_flight(&ac, 500.0, 400.0, 20.0, 0.0);
    ac.ground_z = 0.0;
    memset(&in, 0, sizeof in);
    aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_OVERSTRESS, "beyond ultimate load factor");

    aircraft_init(&ac);
    turb_init(&ac.turb, 1, TURB_OFF);
    aircraft_set_flight(&ac, 300.0, 470.0, 1.0, 0.0);
    ac.ground_z = 0.0;
    aircraft_update(&ac, &in, 1.0 / 240.0);
    ok(ac.crashed == CRASH_OVERSPEED, "beyond the placarded speed");

    /* Once crashed the state freezes rather than carrying on. */
    V3 p0 = ac.s.pos;
    for (int i = 0; i < 240; ++i) aircraft_update(&ac, &in, 1.0 / 240.0);
    near(v3len(v3sub(ac.s.pos, p0)), 0.0, 1e-12, "state frozen after a crash");
    ok(crash_text(ac.crashed)[0] != '\0', "crash has a description");
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    printf("AFTERBURNER flight model regression\n");
    test_units();
    test_atmosphere();
    test_aero_tables();
    test_engine();
    test_frames();
    test_trim();
    test_load_factor();
    test_control_signs();
    test_fcs_limits();
    test_performance();
    test_speedbrake();
    test_ground();
    test_integrator();
    test_terrain();
    test_wave_drag();
    test_fuel();
    test_ground_effect();
    test_turbulence();
    test_crash();
    test_takeoff();

    printf("\n---------------------------------------------\n");
    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

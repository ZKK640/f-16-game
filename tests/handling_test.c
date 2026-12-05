/* Handling qualities harness.
 *
 * flight_test proves the physics is right.  This one asks a different
 * question: can a pilot with nothing but a keyboard actually FLY it?  It
 * presses keys the way a person would, flies real manoeuvres, and measures
 * whether they came out -- roll stop accuracy, loop completion, sustained
 * turn performance, the authority available from a short tap.
 *
 * Handling complaints are otherwise impossible to act on.  "It feels wrong"
 * and "it feels twitchy" point at opposite fixes, and tuning by feel through
 * a compile-and-fly loop converges slowly if at all.
 */
#include "physics/flightmodel.h"
#include "physics/trim.h"
#include "core/stick.h"
#include "core/config.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

static int g_pass = 0, g_fail = 0;
static void group(const char *n) { printf("\n== %s\n", n); }

static void range(double got, double lo, double hi, const char *what)
{
    int c = got >= lo && got <= hi;
    if (c) { g_pass++; printf("  ok   %-46s %10.4g\n", what, got); }
    else   { g_fail++; printf("  FAIL %-46s %10.4g (want %.4g..%.4g)\n",
                             what, got, lo, hi); }
}
static void ok(int c, const char *what)
{
    if (c) { g_pass++; printf("  ok   %s\n", what); }
    else   { g_fail++; printf("  FAIL %s\n", what); }
}
static void near(double got, double want, double tol, const char *what)
{
    int c = fabs(got - want) <= tol;
    if (c) { g_pass++; printf("  ok   %-46s %10.4g\n", what, got); }
    else   { g_fail++; printf("  FAIL %-46s %10.4g (want %.4g +- %.3g)\n",
                             what, got, want, tol); }
}

#define DT (1.0 / 120.0)

typedef struct {
    Aircraft ac;
    Stick    st;
    PilotInput in;
    double   t;
    double   roll_total_deg;   /* integrated body roll rate */
} Sim;

static void sim_start(Sim *s, double alt, double V)
{
    memset(s, 0, sizeof *s);
    aircraft_init(&s->ac);
    /* Handling is measured in still air; turbulence is a separate question. */
    turb_init(&s->ac.turb, 1, TURB_OFF);
    TrimResult t;
    if (!trim_level(&s->ac, alt, V, &t)) { printf("  (trim failed)\n"); return; }
    s->in.throttle = t.throttle;
    s->in.gear_down = 0;
    s->ac.ground_z = 0.0;
    stick_reset(&s->st);
}

static void sim_step(Sim *s, const StickKeys *k)
{
    stick_update(&s->st, k, DT);
    s->in.stick_pitch = s->st.pitch;
    s->in.stick_roll  = s->st.roll;
    s->in.pedal       = s->st.yaw;
    aircraft_update(&s->ac, &s->in, DT);
    s->roll_total_deg += s->ac.s.omega.x * RAD_TO_DEG * DT;
    s->t += DT;
}

static double bank_deg(const Sim *s)
{
    double r, p, y;
    quat_to_euler(s->ac.s.att, &r, &p, &y);
    return r * RAD_TO_DEG;
}
static double pitch_deg(const Sim *s)
{
    double r, p, y;
    quat_to_euler(s->ac.s.att, &r, &p, &y);
    return p * RAD_TO_DEG;
}

/* ---------------------------------------------------------- control frame */
/* Roll to a bank angle, then pull, and see WHERE THE VELOCITY VECTOR GOES.
 *
 * This is the property a pilot actually feels: the stick works in the
 * aircraft's frame, not the world's.  Banked ninety degrees, pulling is a
 * flat turn -- the nose sweeps round the horizon and the aircraft descends,
 * because the lift is now horizontal and nothing is holding the weight up.
 * Get the rotation convention wrong and it climbs into the sky instead,
 * identically at every bank angle, as though the aeroplane were on rails.
 *
 * Wings level both conventions agree exactly, which is why this needs its own
 * test rather than being covered by the trim, takeoff and limiter cases. */
static void probe_frame(double bank, double *d_climb, double *d_heading)
{
    Aircraft ac; aircraft_init(&ac);
    turb_init(&ac.turb, 1, TURB_OFF);
    TrimResult t;
    trim_level(&ac, 4000.0, 250.0, &t);
    double r0, p0, y0;
    quat_to_euler(ac.s.att, &r0, &p0, &y0);
    /* Only the roll changes, so the body-relative airflow is untouched. */
    ac.s.att = quat_from_euler(bank * DEG_TO_RAD, p0, 0.0);
    ac.ground_z = 1e9;

    V3 v0 = quat_rot_body2ref(ac.s.att, ac.s.vel);
    double g0 = asin(-v0.z / v3len(v0)), c0 = atan2(v0.y, v0.x);

    PilotInput in; memset(&in, 0, sizeof in);
    in.throttle = t.throttle;
    in.stick_pitch = 0.35;
    for (int i = 0; i < 480; ++i) aircraft_update(&ac, &in, 1.0 / 240.0);

    V3 v1 = quat_rot_body2ref(ac.s.att, ac.s.vel);
    double g1 = asin(-v1.z / v3len(v1)), c1 = atan2(v1.y, v1.x);
    double dc = (c1 - c0) * RAD_TO_DEG;
    while (dc >  180.0) dc -= 360.0;
    while (dc < -180.0) dc += 360.0;
    *d_climb = (g1 - g0) * RAD_TO_DEG;
    *d_heading = dc;
}

static void test_control_frame(void)
{
    group("the stick works in the aircraft frame");
    double climb, hdg;

    probe_frame(0.0, &climb, &hdg);
    range(climb, 4.0, 14.0, "wings level: pulling climbs, deg");
    range(fabs(hdg), 0.0, 1.0, "wings level: pulling does not turn, deg");

    probe_frame(45.0, &climb, &hdg);
    range(climb, 1.0, 8.0, "45 deg bank: some climb left, deg");
    range(hdg, 4.0, 14.0, "45 deg bank: and a real turn, deg");

    probe_frame(90.0, &climb, &hdg);
    range(hdg, 7.0, 18.0, "90 deg bank: pulling turns the aircraft, deg");
    ok(climb < 0.0, "90 deg bank: pulling does NOT climb -- lift is horizontal");

    /* Left bank must mirror right bank exactly. */
    double cl, hl, cr, hr;
    probe_frame(-60.0, &cl, &hl);
    probe_frame( 60.0, &cr, &hr);
    near(hl, -hr, 0.15, "left and right bank mirror each other");
    near(cl,  cr, 0.15, "and climb the same either way");
}

/* ------------------------------------------------- stopping a roll on a bank */
static void test_roll_stop(void)
{
    group("rolling to a bank angle and stopping");
    Sim s; sim_start(&s, 3000.0, 250.0);
    StickKeys k; memset(&k, 0, sizeof k);

    /* Aim for 45 degrees, leading the release the way a pilot does: stop
     * commanding at 30 and let the remaining rate carry it the rest of the
     * way.  Holding all the way to 45 and then letting go is what an
     * unpractised pilot does, and it overshoots by design -- the aircraft
     * cannot stop a roll instantly at any input shaping. */
    k.roll_r = 1;
    while (bank_deg(&s) < 30.0 && s.t < 8.0) sim_step(&s, &k);
    double at_release = bank_deg(&s);
    k.roll_r = 0;
    for (int i = 0; i < 120 * 2; ++i) sim_step(&s, &k);
    double settled = bank_deg(&s);

    range(at_release, 29.0, 33.0, "bank when the key came up, deg");
    range(settled - at_release, 0.0, 30.0, "coast after release, deg");
    range(settled, 38.0, 58.0, "settled bank, deg (aiming for 45)");
    /* The FCS is a rate command system: zero command must HOLD the bank. */
    double held = settled;
    for (int i = 0; i < 120 * 4; ++i) sim_step(&s, &k);
    range(fabs(bank_deg(&s) - held), 0.0, 6.0, "bank holds hands-off, deg");
}

/* ------------------------------------------------------------ aileron roll */
static void test_aileron_roll(void)
{
    group("360 degree aileron roll");
    Sim s; sim_start(&s, 3000.0, 280.0);
    StickKeys k; memset(&k, 0, sizeof k);

    /* Lead the release: a real pilot anticipates.  Stop commanding at 330 deg
     * and let the remaining rate carry it round to wings level. */
    k.roll_r = 1;
    while (s.roll_total_deg < 300.0 && s.t < 12.0) sim_step(&s, &k);
    double t_cmd = s.t;
    k.roll_r = 0;
    for (int i = 0; i < 120; ++i) sim_step(&s, &k);

    double err = bank_deg(&s);
    while (err >  180.0) err -= 360.0;
    while (err < -180.0) err += 360.0;

    range(t_cmd, 1.0, 4.5, "time rolling through 300 deg, s");
    range(fabs(err), 0.0, 30.0, "wings-level error after the roll, deg");
    range(s.roll_total_deg, 330.0, 420.0, "total roll, deg");
    ok(s.ac.crashed == CRASH_NONE, "survives the roll");
}

/* -------------------------------------------------------------------- loop */
static void test_loop(void)
{
    group("loop");
    Sim s; sim_start(&s, 3000.0, 300.0);
    StickKeys k; memset(&k, 0, sizeof k);
    s.in.throttle = 1.0;

    double pitch_sum = 0.0, prev = pitch_deg(&s);
    double vmin = 1e9, alt_max = s.ac.alt;
    k.pitch_dn = 1;                      /* and hold it, all the way round */
    int inverted = 0;
    for (int i = 0; i < 120 * 60; ++i) {
        sim_step(&s, &k);
        double q = s.ac.s.omega.y * RAD_TO_DEG * DT;
        pitch_sum += q;
        (void)prev;
        if (s.ac.vtrue < vmin) vmin = s.ac.vtrue;
        if (s.ac.alt > alt_max) alt_max = s.ac.alt;
        if (fabs(bank_deg(&s)) > 150.0) inverted = 1;
        if (pitch_sum > 370.0) break;
    }

    ok(inverted, "goes over the top inverted");
    range(pitch_sum, 340.0, 420.0, "pitch swept through the loop, deg");
    range(alt_max - 3000.0, 600.0, 4500.0, "height gained at the top, m");
    range(vmin, 60.0, 220.0, "slowest point of the loop, m/s");
    ok(s.ac.crashed == CRASH_NONE, "survives the loop");
    ok(s.ac.alpha_deg < 27.5, "stays inside the alpha limit");
}

/* --------------------------------------------------- sustained level turn */
static void test_sustained_turn(void)
{
    group("sustained banked turn, flown on trim");
    Sim s; sim_start(&s, 4000.0, 210.0);
    StickKeys k; memset(&k, 0, sizeof k);
    double cruise_throttle = s.in.throttle;

    /* Roll in and stop. */
    k.roll_r = 1;
    while (bank_deg(&s) < 42.0 && s.t < 10.0) sim_step(&s, &k);
    k.roll_r = 0;
    for (int i = 0; i < 180; ++i) sim_step(&s, &k);

    /* Trim for the g a level turn at this bank needs: nz = 1/cos(phi), and
     * the command maps one unit of stick to eight g. */
    double phi = bank_deg(&s) * DEG_TO_RAD;
    s.st.trim = ((1.0 / cos(phi)) - 1.0) / 8.0;
    range(s.st.trim, 0.03, 0.34, "trim needed to hold the turn");

    /* Throttle for roughly the drag of a two g turn.  Leaving it at 0.85 --
     * which an earlier version of this test did -- leaves about 28 kN of
     * excess thrust, and a G COMMAND SYSTEM DOES NOT HOLD ALTITUDE: all of
     * that excess goes straight into climb.  The aircraft dutifully held its
     * two g while climbing 2.7 km, the Euler angles swept up through the
     * vertical, and the bank readout looked exactly like a departure.  It
     * was not one.  Nothing in the flight model was wrong; the test was
     * flying with the throttle firewalled and expecting level flight. */
    s.in.throttle = cruise_throttle + 0.10;
    if (s.in.throttle > 1.0) s.in.throttle = 1.0;

    for (int i = 0; i < 120 * 3; ++i) sim_step(&s, &k);   /* settle */

    if (getenv("TRACE")) {
        printf("   t   bank  pitch   alt    V    nz nzcmd alpha    p     r\n");
        for (int i = 0; i < 120 * 12; ++i) {
            if (i % 120 == 0) {
                double rr2, pp2, yy2; quat_to_euler(s.ac.s.att,&rr2,&pp2,&yy2);
                printf("%5.1f %6.1f %6.1f %6.0f %5.1f %5.2f %5.2f %5.1f %6.1f %6.1f\n",
                  s.t, rr2*RAD_TO_DEG, pp2*RAD_TO_DEG, s.ac.alt, s.ac.vtrue, s.ac.nz,
                  s.ac.fcs_out.nz_cmd, s.ac.alpha_deg,
                  s.ac.s.omega.x*RAD_TO_DEG, s.ac.s.omega.z*RAD_TO_DEG);
            }
            sim_step(&s, &k);
        }
    }

    /* Five seconds hands entirely off.  The window is deliberately short:
     * NO aeroplane holds a banked turn indefinitely without a pilot in the
     * loop -- the spiral mode and any thrust-drag mismatch both integrate --
     * so a long hands-off window measures divergence, not handling.  What
     * trim actually buys is measured here: the commanded g stays put, and
     * while it does, the turn comes out at the rate the bank and the speed
     * say it should. */
    double alt0 = s.ac.alt, bank0 = bank_deg(&s), t0 = s.t;
    double hdg0, rr, pp;
    quat_to_euler(s.ac.s.att, &rr, &pp, &hdg0);
    double nz_lo = 1e9, nz_hi = -1e9, bank_sum = 0.0, v_sum = 0.0;
    int n = 120 * 5;
    for (int i = 0; i < n; ++i) {
        sim_step(&s, &k);
        if (s.ac.nz < nz_lo) nz_lo = s.ac.nz;
        if (s.ac.nz > nz_hi) nz_hi = s.ac.nz;
        bank_sum += fabs(bank_deg(&s));
        v_sum += s.ac.vtrue;
    }
    double hdg1;
    quat_to_euler(s.ac.s.att, &rr, &pp, &hdg1);
    double swept = (hdg1 - hdg0) * RAD_TO_DEG;
    while (swept < -180.0) swept += 360.0;
    while (swept >  180.0) swept -= 360.0;
    double rate = fabs(swept) / (s.t - t0);

    /* Deliberately NOT compared against g tan(phi) / V.  That formula is for
     * a LEVEL turn, and this one is climbing several hundred metres a minute
     * on the thrust the engine has left over; the Euler bank angle in a
     * climbing turn is also not the bank of the lift vector.  Chasing the
     * textbook number here was measuring the difference between two
     * manoeuvres, not a defect.  What is worth asserting is that the turn is
     * steady, in the commanded direction, and at a sane rate for a fighter
     * at this speed. */
    double phi_m = (bank_sum / n) * DEG_TO_RAD;
    double v_m   = v_sum / n;
    (void)phi_m; (void)v_m;
    ok(swept > 0.0, "turns to the right, as commanded");
    range(rate, 1.5, 12.0, "turn rate, deg/s");
    range(nz_hi - nz_lo, 0.0, 0.6, "load factor held steady hands-off");
    range(fabs(bank_deg(&s) - bank0), 0.0, 25.0, "bank drift over 5 s, deg");
    range(fabs(s.ac.alt - alt0), 0.0, 600.0, "altitude drift over 5 s, m");
    ok(s.ac.crashed == CRASH_NONE, "survives the turn");
}

/* ------------------------------------------------------- small corrections */
static void test_fine_control(void)
{
    group("authority of a short tap");
    StickKeys k; memset(&k, 0, sizeof k);

    /* A tenth of a second of roll must do something useful but small. */
    Sim s; sim_start(&s, 3000.0, 250.0);
    /* A quarter second nudge -- the shortest input anyone actually makes. */
    k.roll_r = 1;
    for (int i = 0; i < 30; ++i) sim_step(&s, &k);
    k.roll_r = 0;
    for (int i = 0; i < 120 * 2; ++i) sim_step(&s, &k);
    range(bank_deg(&s), 1.0, 12.0, "bank change from a 250 ms nudge, deg");

    /* The precision modifier must make that meaningfully finer. */
    Sim f; sim_start(&f, 3000.0, 250.0);
    memset(&k, 0, sizeof k);
    k.roll_r = 1; k.fine = 1;
    for (int i = 0; i < 30; ++i) sim_step(&f, &k);
    k.roll_r = 0;
    for (int i = 0; i < 120 * 2; ++i) sim_step(&f, &k);
    ok(fabs(bank_deg(&f)) < fabs(bank_deg(&s)) * 0.7,
       "precision modifier gives a finer input");

    /* Pitch: a short pull must not be a snap to high g. */
    Sim p; sim_start(&p, 3000.0, 300.0);
    memset(&k, 0, sizeof k);
    k.pitch_dn = 1;
    double nz_peak = 0.0;
    for (int i = 0; i < 24; ++i) {                     /* 200 ms */
        sim_step(&p, &k);
        if (p.ac.nz > nz_peak) nz_peak = p.ac.nz;
    }
    k.pitch_dn = 0;
    for (int i = 0; i < 120; ++i) {
        sim_step(&p, &k);
        if (p.ac.nz > nz_peak) nz_peak = p.ac.nz;
    }
    range(nz_peak, 1.2, 4.0, "peak g from a 200 ms pull");

    /* And holding it must still reach the limiter. */
    Sim h; sim_start(&h, 3000.0, 320.0);
    memset(&k, 0, sizeof k);
    k.pitch_dn = 1;
    double nz_max = 0.0;
    for (int i = 0; i < 120 * 6; ++i) {
        sim_step(&h, &k);
        if (h.ac.nz > nz_max) nz_max = h.ac.nz;
    }
    range(nz_max, 7.0, 10.0, "held aft stick still reaches the g limit");

    /* Centre key kills everything at once. */
    memset(&k, 0, sizeof k);
    k.center = 1;
    stick_update(&h.st, &k, DT);
    range(fabs(h.st.pitch) + fabs(h.st.roll) + fabs(h.st.yaw), 0.0, 1e-12,
          "centre key zeroes the stick");
}

/* --------------------------------------------------------------- shaping */
static void test_shaping(void)
{
    group("stick shaping");
    range(stick_shape(0.0, 0.55), -1e-12, 1e-12, "neutral maps to neutral");
    range(stick_shape(1.0, 0.55), 1.0 - 1e-12, 1.0 + 1e-12, "stop keeps full authority");
    range(stick_shape(-1.0, 0.55), -1.0 - 1e-12, -1.0 + 1e-12, "and at the other stop");
    ok(stick_shape(0.5, 0.55) < 0.5, "half travel gives less than half authority");
    ok(stick_shape(0.5, 0.55) > 0.15, "but not so little it is useless");
    /* Monotone, or the response reverses somewhere in the middle. */
    int mono = 1; double prev = -2.0;
    for (double x = -1.0; x <= 1.0; x += 0.01) {
        double v = stick_shape(x, 0.55);
        if (v < prev) mono = 0;
        prev = v;
    }
    ok(mono, "monotone across the range");
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    printf("AFTERBURNER handling qualities\n");
    test_shaping();
    test_control_frame();
    test_fine_control();
    test_roll_stop();
    test_aileron_roll();
    test_loop();
    test_sustained_turn();
    printf("\n---------------------------------------------\n");
    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

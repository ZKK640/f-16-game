#include "core/stick.h"
#include <string.h>

/* Seconds from neutral to the stop while a key is held, and from the stop
 * back to neutral once it is released.  THESE ARE DELIBERATELY ASYMMETRIC:
 * slow out, fast back.
 *
 * Slow out is what gives a keyboard its missing middle.  The roll axis
 * commands rate, and full deflection is 308 deg/s -- a combat roll rate that
 * no one can stop on a chosen bank angle.  What a pilot needs most of the
 * time is 40 to 100 deg/s, and the only way a binary key produces that is if
 * a short press has not yet reached the stop.  With a 0.22 s ramp, measured
 * earlier, every press longer than a fifth of a second was full deflection:
 * aiming for 45 degrees of bank ended up at 137.
 *
 * Fast back is what lets the command stop when the pilot stops asking.  It is
 * not the same thing as twitchy -- twitchy comes from a steep response either
 * side of neutral, which is the expo curve's job, not the ramp's.
 *
 * The aircraft still has its own roll inertia, so some overshoot is real
 * physics and no amount of input shaping removes it.  Leading the release is
 * a skill, not a bug. */
/* OUT_ROLL is the number that decides whether a bank angle can be set at all,
 * and it has to be much larger than feels reasonable.  Working backwards:
 * stopping a roll takes about half a second, because the flaperon has to
 * swing from one stop to the other at its 80 deg/s rate limit, and the
 * aircraft keeps rolling the whole time.  Overshoot is therefore roughly half
 * the roll rate at the moment of release.  For a tolerable 25 degrees of
 * overshoot the rate at 50 degrees of bank has to be under about 100 deg/s,
 * and integrating the ramp backwards from that gives a two second sweep to
 * full deflection.
 *
 * At 0.8 s -- which felt perfectly responsive -- the rate at 50 degrees was
 * 190 deg/s and the aircraft rolled through 105 degrees before stopping.
 * Setting up a 60 degree banked turn was not merely awkward, it was
 * impossible: the bank blew past ninety and the turn inverted itself. */
#define OUT_PITCH  0.85
#define BACK_PITCH 0.28
#define OUT_ROLL   2.00
#define BACK_ROLL  0.08
#define OUT_YAW    0.45
#define BACK_YAW   0.15

#define FINE_SCALE 0.35   /* rate multiplier while the precision key is held */

double stick_shape(double x, double expo)
{
    /* Odd cubic blend: gentle either side of neutral, full authority at the
     * stops.  This is what keeps the aircraft calm in cruise, so the ramp
     * rates are free to be quick. */
    return expo * x * x * x + (1.0 - expo) * x;
}

double stick_curve(double v, double deadzone, double expo)
{
    double s = (v < 0.0) ? -1.0 : 1.0;
    double a = (v < 0.0) ? -v : v;
    if (a < deadzone) return 0.0;
    double n = (a - deadzone) / (1.0 - deadzone);
    if (n > 1.0) n = 1.0;
    return s * ((1.0 - expo) * n + expo * n * n * n);
}

static double axis_step(double v, int neg, int pos,
                        double t_out, double t_back, double scale, double dt)
{
    double target = (pos ? 1.0 : 0.0) - (neg ? 1.0 : 0.0);
    double rate;
    if (target == 0.0) {
        rate = 1.0 / t_back;
    } else if (v * target < 0.0) {
        /* Reversing across neutral: use the fast rate until the axis is back
         * through zero, so a correction in the opposite direction bites
         * immediately instead of crawling out of the old deflection. */
        rate = 1.0 / t_back;
    } else {
        rate = 1.0 / t_out;
    }
    rate *= scale;

    double d = target - v;
    double step = rate * dt;
    if (d >  step) d =  step;
    if (d < -step) d = -step;
    v += d;
    if (v >  1.0) v =  1.0;
    if (v < -1.0) v = -1.0;
    return v;
}

void stick_reset(Stick *s) { memset(s, 0, sizeof *s); }

void stick_update(Stick *s, const StickKeys *k, double dt)
{
    if (dt <= 0.0) return;
    if (k->center) { double t = s->trim; stick_reset(s); s->trim = t; }

    double scale = k->fine ? FINE_SCALE : 1.0;

    s->p_raw = axis_step(s->p_raw, k->pitch_up, k->pitch_dn,
                         OUT_PITCH, BACK_PITCH, scale, dt);
    s->r_raw = axis_step(s->r_raw, k->roll_l, k->roll_r,
                         OUT_ROLL, BACK_ROLL, scale, dt);
    s->y_raw = axis_step(s->y_raw, k->yaw_l, k->yaw_r,
                         OUT_YAW, BACK_YAW, scale, dt);

    /* Pitch trim.
     *
     * A self-centring pitch axis and a g-command flight control system are a
     * bad pair: releasing the key returns the command to one g, so holding a
     * sustained turn means tapping continuously, and what comes out is a
     * large bang-bang oscillation rather than a turn.  Measured over twenty
     * seconds of a 60 degree banked turn it produced a 580 m altitude
     * excursion and almost no heading change at all.
     *
     * Trim fixes it the way the real aircraft does: it moves the g the system
     * holds at zero stick.  Set two g of trim, roll to 60 degrees, and the
     * turn flies itself. */
    if (k->trim_zero) s->trim = 0.0;
    if (k->trim_up)   s->trim += STICK_TRIM_RATE * dt;   /* nose up  */
    if (k->trim_dn)   s->trim -= STICK_TRIM_RATE * dt;   /* nose down */
    if (s->trim >  STICK_TRIM_MAX) s->trim =  STICK_TRIM_MAX;
    if (s->trim < -STICK_TRIM_MAX) s->trim = -STICK_TRIM_MAX;

    s->pitch = stick_shape(s->p_raw, STICK_EXPO_PITCH);
    s->roll  = stick_shape(s->r_raw, STICK_EXPO_ROLL);
    s->yaw   = stick_shape(s->y_raw, STICK_EXPO_YAW);
    s->source = STICK_SRC_KEYS;

    /* The pointer takes the pitch and roll axes outright when it is enabled,
     * except while a key is actually being pressed -- so a keyboard input is
     * always available as an override without needing to switch modes. */
    int key_active = k->pitch_up || k->pitch_dn || k->roll_l || k->roll_r;
    if (k->mouse_mode && !key_active) {
        double mx = k->mouse_x * MOUSE_SENS;
        double my = k->mouse_y * MOUSE_SENS;
        if (mx >  1.0) mx =  1.0;
        if (mx < -1.0) mx = -1.0;
        if (my >  1.0) my =  1.0;
        if (my < -1.0) my = -1.0;
        s->roll  = stick_curve(mx, MOUSE_DEADZONE, MOUSE_EXPO) * scale;
        s->pitch = stick_curve(my, MOUSE_DEADZONE, MOUSE_EXPO) * scale;
        /* Keep the keyboard axes in step so releasing the pointer does not
         * snap the stick back to a stale position. */
        s->p_raw = s->pitch;
        s->r_raw = s->roll;
        s->source = STICK_SRC_MOUSE;
    }

    s->pitch += s->trim;
    if (s->pitch >  1.0) s->pitch =  1.0;
    if (s->pitch < -1.0) s->pitch = -1.0;
}

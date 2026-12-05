#ifndef AB_STICK_H
#define AB_STICK_H

/* Keyboard-to-stick shaping.  No SDL in here on purpose: this is the layer
 * that decides whether the aircraft is flyable, so it has to be drivable from
 * a test that flies actual manoeuvres and measures whether they came out.
 *
 * Each axis has an independent ramp-out and ramp-back rate.  They are NOT the
 * same number, and the difference is the whole point:
 *
 *   Roll is a RATE command.  Holding the key rolls, releasing it stops.  The
 *   return rate therefore decides how accurately a roll can be stopped on a
 *   chosen bank angle -- a slow return keeps commanding roll rate for a
 *   fraction of a second after the key is up, and the aircraft sails past.
 *
 *   Pitch is a G command.  Full deflection is nine g, so the ramp out is what
 *   provides the resolution between one g and nine, and it wants to be slower
 *   than roll rather than faster.
 */

typedef struct {
    int pitch_up;   /* stick forward, pushes */
    int pitch_dn;   /* stick aft, pulls      */
    int roll_l, roll_r;
    int yaw_l, yaw_r;
    int trim_up, trim_dn;   /* persistent pitch bias                        */
    int trim_zero;          /* clear the trim                               */
    int fine;       /* precision modifier: rates scaled down                */
    int center;     /* snap every axis to neutral immediately               */

    /* Absolute stick from the pointer.  THIS is the answer to flying
     * anything precise without a joystick, and it is not a matter of tuning:
     * a key is a switch, so the only stick positions a keyboard can hold are
     * the ones the ramp happens to be passing through.  A pointer holds 30
     * per cent of travel indefinitely and lets go of it exactly when asked,
     * which is what a rolling manoeuvre needs.  Keyboard axes stay live
     * alongside and take over the moment a key is pressed. */
    int    mouse_mode;
    double mouse_x, mouse_y;   /* cursor in the window, -1..1, y up */
} StickKeys;

typedef enum { STICK_SRC_KEYS = 0, STICK_SRC_MOUSE, STICK_SRC_PAD } StickSource;

typedef struct {
    double p_raw, r_raw, y_raw;   /* unshaped axis positions, -1..1 */
    double trim;                  /* persistent pitch bias, output units */
    double pitch, roll, yaw;      /* shaped outputs handed to the FCS */
    StickSource source;           /* what is actually flying, for the HUD */
} Stick;

/* Dead zone plus expo, the shared response curve for every analogue source. */
double stick_curve(double v, double deadzone, double expo);

#define MOUSE_SENS      1.15
#define MOUSE_DEADZONE  0.04
#define MOUSE_EXPO      0.45

void stick_reset(Stick *s);
void stick_update(Stick *s, const StickKeys *k, double dt);

/* Exposed so the tuning can be asserted rather than eyeballed. */
double stick_shape(double x, double expo);

#define STICK_EXPO_PITCH 0.55
#define STICK_EXPO_ROLL  0.35
#define STICK_EXPO_YAW   0.30

/* Trim authority, in output units.  0.35 of stick is a shade under 4 g, which
 * covers any sustained turn worth flying. */
#define STICK_TRIM_MAX   0.35
#define STICK_TRIM_RATE  0.22   /* per second while the key is held */

#endif

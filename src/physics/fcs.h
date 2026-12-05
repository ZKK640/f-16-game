#ifndef AB_FCS_H
#define AB_FCS_H

typedef struct {
    double nz_int;        /* g-command integrator          */
    double alpha_prev;    /* for the AOA-limiter lead term */
    double alphadot;      /* filtered, deg/s               */
    double r_washout;     /* yaw damper washout state      */
    int    initialised;
} FcsState;

typedef struct {
    double stick_pitch;   /* -1 (push) .. +1 (pull) */
    double stick_roll;    /* -1 (left) .. +1 (right) */
    double pedal;         /* -1 (left) .. +1 (right) */
    double alpha_deg, beta_deg;
    double p, q, r;       /* rad/s */
    double nz;            /* normal load factor, +1 in level flight */
    double V;
    double qbar;        /* Pa, for gain scheduling */             /* true airspeed, m/s */
    int    wow;           /* weight on wheels */
    int    gear_down;
} FcsInput;

typedef struct {
    double de_cmd, da_cmd, dr_cmd;   /* deg */
    double nz_cmd;                   /* for the HUD */
    double alpha_limit;              /* active AOA limit, deg */
    int    limiter_active;
} FcsOutput;

void fcs_init(FcsState *s);

/* Preload the pitch integrator so that, at 1 g and zero pitch rate, the loop
 * already commands the given stabilator position.
 *
 * Without this a freshly trimmed aircraft handed to the FCS is NOT in
 * equilibrium: the integrator starts at zero, the loop commands zero
 * stabilator instead of the trim setting, and the aircraft pitches away the
 * instant it is released.  It looks like a trim solver bug and is not one. */
void fcs_preload(FcsState *s, double de_trim, double alpha_deg);

void fcs_update(FcsState *s, const FcsInput *in, double dt, FcsOutput *out);

#endif

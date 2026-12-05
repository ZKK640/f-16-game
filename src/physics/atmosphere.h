#ifndef AB_ATMOSPHERE_H
#define AB_ATMOSPHERE_H

typedef struct {
    double rho;    /* density, kg/m^3        */
    double p;      /* static pressure, Pa    */
    double T;      /* temperature, K         */
    double a;      /* speed of sound, m/s    */
} Atmosphere;

/* 1976 U.S. Standard Atmosphere, troposphere + lower stratosphere.
 * Valid to 32 km geopotential; clamped outside. */
void atmosphere_at(double alt_m, Atmosphere *out);

/* Calibrated airspeed from true airspeed, for the HUD and the FCS gain
 * schedule.  Compressible (subsonic) form. */
double atmosphere_cas(double vtrue_ms, const Atmosphere *atm);

#endif

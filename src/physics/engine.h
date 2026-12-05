#ifndef AB_ENGINE_H
#define AB_ENGINE_H

/* Pratt & Whitney F100 installed-thrust model from NASA TP-1538 / Stevens &
 * Lewis: a commanded "power level" 0-100 with asymmetric spool dynamics
 * (the augmentor lights at 50), interpolated against idle / military /
 * maximum thrust tables in altitude and Mach. */

typedef struct {
    double power;   /* actual engine power level, 0-100 (50 = military) */
} EngineState;

void   engine_init(EngineState *e, double power0);

/* Commanded power level for a throttle lever position 0..1. */
double engine_power_command(double throttle);

/* Advance the spool.  dt in seconds. */
void   engine_update(EngineState *e, double throttle, double dt);

/* Installed net thrust, newtons.  alt in metres, mach dimensionless. */
double engine_thrust_N(const EngineState *e, double alt_m, double mach);

/* Table lookups in their native units, for the regression suite. */
double engine_thrust_lbf(double power, double alt_ft, double mach);

/* Fuel mass flow, kg/s, for a given power level and installed thrust.
 * Specific consumption is interpolated between the military and maximum
 * figures across the augmentor range. */
double engine_fuel_flow(double power, double thrust_N);

#endif

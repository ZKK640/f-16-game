#ifndef AB_AERO_F16_H
#define AB_AERO_F16_H

/* NASA TP-1538 F-16 aerodynamic model (the "low fidelity" tabulated set as
 * published in Stevens & Lewis, Aircraft Control and Simulation, App. A).
 *
 * All angles in DEGREES, all rates in rad/s, all outputs dimensionless.
 * Body axes: x forward, y right, z down.  Valid -10 <= alpha <= 45 deg,
 * |beta| <= 30 deg; outside that the tables are clamped, not extrapolated.
 */

typedef struct {
    double CX, CY, CZ;   /* force coefficients, body axes */
    double Cl, Cm, Cn;   /* rolling, pitching, yawing moment coefficients */
} AeroCoeffs;

typedef struct {
    double alpha_deg;
    double beta_deg;
    double de_deg;       /* stabilator, trailing edge down positive */
    double da_deg;       /* aileron  */
    double dr_deg;       /* rudder   */
    double p, q, r;      /* body rates, rad/s */
    double V;            /* true airspeed, m/s */
    double xcg;          /* CG station, fraction of cbar, positive aft */
} AeroInput;

void aero_f16_coeffs(const AeroInput *in, AeroCoeffs *out);

/* Individual table lookups, exposed so the regression suite can pin them
 * against the published values rather than only checking the assembled sum. */
void   aero_f16_damping(double alpha_deg, double d[9]);   /* CXq CYr CYp CZq Clr Clp Cmq Cnr Cnp */
void   aero_f16_ctrl_derivs(double alpha_deg, double beta_deg, double d[4]); /* dlda dldr dnda dndr */
void   aero_f16_clcn(double alpha_deg, double beta_deg, double d[2]);        /* Cl Cn */
void   aero_f16_cxcm(double alpha_deg, double de_deg, double d[2]);          /* CX Cm */
double aero_f16_cz(double alpha_deg, double beta_deg, double de_deg);

#endif

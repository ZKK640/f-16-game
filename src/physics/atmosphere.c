#include "physics/atmosphere.h"
#include <math.h>

#define T0   288.15      /* K       */
#define P0   101325.0    /* Pa      */
#define RHO0 1.225       /* kg/m^3  */
#define G0   9.80665
#define R_AIR 287.05287
#define GAMMA 1.4
#define LAPSE 0.0065     /* K/m, troposphere */
#define H_TROP 11000.0
#define T_TROP (T0 - LAPSE * H_TROP)          /* 216.65 K */
#define P_TROP (P0 * 0.22336110)              /* pressure at 11 km */

void atmosphere_at(double alt_m, Atmosphere *out)
{
    double h = alt_m;
    if (h < -1000.0) h = -1000.0;
    if (h > 32000.0) h = 32000.0;

    if (h <= H_TROP) {
        out->T = T0 - LAPSE * h;
        out->p = P0 * pow(out->T / T0, G0 / (LAPSE * R_AIR));
    } else {
        /* isothermal layer 11-20 km, then 1 K/km lapse to 32 km */
        double p11 = P0 * pow(T_TROP / T0, G0 / (LAPSE * R_AIR));
        if (h <= 20000.0) {
            out->T = T_TROP;
            out->p = p11 * exp(-G0 * (h - H_TROP) / (R_AIR * T_TROP));
        } else {
            double p20 = p11 * exp(-G0 * (20000.0 - H_TROP) / (R_AIR * T_TROP));
            double lam = -0.001;                 /* K/m, temperature rises */
            out->T = T_TROP - lam * (h - 20000.0);
            out->p = p20 * pow(out->T / T_TROP, G0 / (lam * R_AIR));
        }
    }
    out->rho = out->p / (R_AIR * out->T);
    out->a   = sqrt(GAMMA * R_AIR * out->T);
}

double atmosphere_cas(double vtrue_ms, const Atmosphere *atm)
{
    double a0 = sqrt(GAMMA * R_AIR * T0);
    double M  = vtrue_ms / atm->a;
    double k  = (GAMMA - 1.0) / 2.0;
    double e  = GAMMA / (GAMMA - 1.0);
    /* impact pressure from true conditions, then invert at sea level */
    double qc = atm->p * (pow(1.0 + k * M * M, e) - 1.0);
    double t  = pow(qc / P0 + 1.0, 1.0 / e) - 1.0;
    if (t < 0.0) t = 0.0;
    return a0 * sqrt(t / k);
}

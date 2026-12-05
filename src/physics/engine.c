/* F100 installed thrust deck, NASA TP-1538.
 *
 * Transcribed from the Caltech F-16 reference implementation
 * (cds.caltech.edu/~murray/projects/afosr95-vehicles/models/f16/f16_deq.f,
 * subroutines ENGINE_THRUST / TGEAR / PDOT / RTAU), which is the same deck
 * printed in Stevens & Lewis.
 *
 * INDEXING WARNING.  The Fortran declares A(0:5,0:5) and fills it with a DATA
 * statement, which is COLUMN-major: each printed row of six numbers is one
 * Mach number with altitude increasing across it, and the code then reads
 * A(I,M) = A(altitude, mach).  The tables below keep the printed layout, so
 * here the first index is MACH and the second is ALTITUDE.  Transposing them
 * is undetectable at sea level -- military thrust is 12680 lbf either way --
 * and only shows up as thrust behaving backwards with altitude.  flight_test
 * pins the altitude lapse for exactly this reason.
 *
 * These numbers are the -200 engine at the 20 500 lb TP-1538 reference
 * weight: 20 000 lbf maximum at sea level static, not the 23 830 lbf quoted
 * for later production F100s.  Do not "upgrade" it -- the aero tables and the
 * inertia set belong to the same airframe.
 *
 * Rows: Mach 0, 0.2, 0.4, 0.6, 0.8, 1.0
 * Cols: altitude 0, 10k, 20k, 30k, 40k, 50k ft
 * Units: pounds force.
 */
#include "physics/engine.h"
#include "core/config.h"
#include <math.h>

static const double T_IDLE[6][6] = {
{ 1060.,  670.,  880., 1140., 1500., 1860.},
{  635.,  425.,  690., 1010., 1330., 1700.},
{   60.,   25.,  345.,  755., 1130., 1525.},
{-1020., -710., -300.,  350.,  910., 1360.},
{-2700.,-1900.,-1300., -247.,  600., 1100.},
{-3600.,-1400., -595., -342., -200.,  700.}};

static const double T_MIL[6][6] = {
{12680., 9150., 6200., 3950., 2450., 1400.},
{12680., 9150., 6313., 4040., 2470., 1400.},
{12610., 9312., 6610., 4290., 2600., 1560.},
{12640., 9839., 7090., 4660., 2840., 1660.},
{12390.,10176., 7750., 5320., 3250., 1930.},
{11680., 9848., 8050., 6100., 3800., 2310.}};

static const double T_MAX[6][6] = {
{20000.,15000.,10800., 7000., 4000., 2500.},
{21420.,15700.,11225., 7323., 4435., 2600.},
{22700.,16860.,12250., 8154., 5000., 2835.},
{24240.,18910.,13760., 9285., 5700., 3215.},
{26070.,21075.,15975.,11115., 6860., 3950.},
{28886.,23319.,18300.,13484., 8642., 5057.}};

static void split(double x, int *i, double *f)
{
    if (x <= 0.0)      { *i = 0; *f = 0.0; return; }
    if (x >= 5.0)      { *i = 4; *f = 1.0; return; }
    *i = (int)floor(x);
    *f = x - (double)(*i);
}

static double lookup(const double t[6][6], int im, double fm, int ih, double fh)
{
    double s = t[im][ih]     * (1.0 - fh) + t[im][ih + 1]     * fh;
    double u = t[im + 1][ih] * (1.0 - fh) + t[im + 1][ih + 1] * fh;
    return s + (u - s) * fm;
}

/* Ram recovery above Mach 1.
 *
 * The deck stops at Mach 1.0, and a clamped lookup therefore claims the
 * engine produces no more thrust at Mach 2 than at Mach 1.  It does: inlet
 * ram compression raises the corrected airflow steeply, which is the entire
 * reason a Mach 2 dash is possible at all.  Without this the aircraft tops
 * out around Mach 1.4 and the published 2.05 is unreachable.
 *
 * Linear in Mach, with the slope set so maximum level speed in the
 * tropopause lands on the published figure.  Like the wave drag this is a
 * fitted model, not deck data -- hence the separate, obvious factor rather
 * than quietly extending the table with invented rows.
 */
#define RAM_SLOPE 0.62

double engine_thrust_lbf(double power, double alt_ft, double mach)
{
    int ih, im; double fh, fm;
    split(0.0001 * alt_ft, &ih, &fh);
    split(5.0 * mach,      &im, &fm);

    double tmil = lookup(T_MIL, im, fm, ih, fh);
    double t;
    if (power < 50.0) {
        double tidl = lookup(T_IDLE, im, fm, ih, fh);
        t = tidl + (tmil - tidl) * power / 50.0;
    } else {
        double tmax = lookup(T_MAX, im, fm, ih, fh);
        t = tmil + (tmax - tmil) * (power - 50.0) * 0.02;
    }
    if (mach > 1.0 && t > 0.0) t *= 1.0 + RAM_SLOPE * (mach - 1.0);
    return t;
}

double engine_thrust_N(const EngineState *e, double alt_m, double mach)
{
    return engine_thrust_lbf(e->power, alt_m * M_TO_FT, mach) * LBF_TO_N;
}

double engine_fuel_flow(double power, double thrust_N)
{
    if (thrust_N <= 0.0) return 0.0;
    /* Specific consumption is flat up to military and then climbs steeply
     * once the augmentor lights: burning roughly 2.6 times the fuel for
     * about 1.6 times the thrust is what makes afterburner so expensive. */
    double tsfc = (power <= 50.0)
                ? F16_TSFC_MIL
                : F16_TSFC_MIL + (F16_TSFC_AB - F16_TSFC_MIL) * (power - 50.0) * 0.02;
    return tsfc * TSFC_IMP_TO_SI * thrust_N;
}

void engine_init(EngineState *e, double power0) { e->power = power0; }

double engine_power_command(double throttle)
{
    if (throttle < 0.0) throttle = 0.0;
    if (throttle > 1.0) throttle = 1.0;
    /* The kink at 0.77 is the augmentor detent: below it the lever spans
     * idle to military, above it military to full afterburner. */
    return (throttle <= 0.77) ? 64.94 * throttle : 217.38 * throttle - 117.38;
}

/* Reciprocal time constant, 1/s. */
static double rtau(double dp)
{
    if (dp <= 25.0) return 1.0;
    if (dp >= 50.0) return 0.1;
    return 1.9 - 0.036 * dp;
}

double engine_power_rate(double power, double cmd);   /* used by the integrator */
double engine_power_rate(double power, double cmd)
{
    double tpow, t;
    if (cmd >= 50.0) {
        if (power >= 50.0) { tpow = cmd;  t = 5.0; }
        else               { tpow = 60.0; t = rtau(tpow - power); }
    } else {
        if (power >= 50.0) { tpow = 40.0; t = 5.0; }
        else               { tpow = cmd;  t = rtau(tpow - power); }
    }
    return t * (tpow - power);
}

void engine_update(EngineState *e, double throttle, double dt)
{
    double cmd = engine_power_command(throttle);
    /* RK2; the spool is stiff enough (t = 5 /s during augmentor transitions)
     * that plain Euler at 1/60 s visibly overshoots the detent. */
    double k1 = engine_power_rate(e->power, cmd);
    double k2 = engine_power_rate(e->power + 0.5 * dt * k1, cmd);
    e->power += dt * k2;
    if (e->power < 0.0)   e->power = 0.0;
    if (e->power > 100.0) e->power = 100.0;
}

/* NASA TP-1538 F-16 aerodynamic tables.
 *
 * Data transcribed from the reference C implementation of the model
 * (lofi_F16_AeroData.c, wcleithinking/F16-Simulation-C on GitHub), which in
 * turn reproduces Stevens & Lewis Appendix A / NASA TP-1538 Table 3.
 *
 * The reference implementation interpolates with a fix()/sign() index dance
 * inherited from the original Fortran.  We use ordinary clamped bilinear
 * interpolation on the same breakpoint grids instead: for in-range inputs the
 * two are algebraically identical, and this one does not misbehave at
 * negative alpha where fix() truncates toward zero.  flight_test pins several
 * grid points and midpoints against the published numbers.
 *
 * Breakpoints
 *   alpha    -10 .. 45 deg, step 5   (12 points, index = alpha/5 + 2)
 *   beta       0 .. 30 deg, step 5   ( 7 points, index = |beta|/5)
 *   elevator -24 .. 24 deg, step 12  ( 5 points, index = de/12 + 2)
 */
#include "physics/aero_f16.h"
#include "core/config.h"
#include <math.h>
#include <stddef.h>

#define NA 12   /* alpha breakpoints */
#define NB  7   /* beta breakpoints  */
#define NE  5   /* elevator breakpoints */

/* ---- damping derivatives, function of alpha only.
 * rows: CXq CYr CYp CZq Clr Clp Cmq Cnr Cnp */
static const double DAMP[9][NA] = {
{-.267,  .110,  .308,  1.34,  2.08,  2.91,  2.76,  2.05,   1.5,  1.49,  1.83,  1.21},
{ .882,  .852,  .876,  .958,  .962,  .974,  .819,  .483,  .590,  1.21, -.493, -1.04},
{-.108, -.108, -.188,  .110,  .258,  .226,  .344,  .362,  .611,  .529,  .298, -2.27},
{ -8.8, -25.8, -28.9, -31.4, -31.2, -30.7, -27.7, -28.2,  -29., -29.8, -38.3, -35.3},
{-.126, -.026,  .063,  .113,  .208,  .230,  .319,  .437,  .680,   .10,  .447, -.330},
{ -.36, -.359, -.443,  -.42, -.383, -.375, -.329, -.294,  -.23,  -.21,  -.12,   -.1},
{-7.21,  -.54, -5.23, -5.26, -6.11, -6.64, -5.69,   -6.,  -6.2,  -6.4,  -6.6,   -6.},
{ -.38, -.363, -.378, -.386,  -.37, -.453,  -.55, -.582, -.595, -.637, -1.02,  -.84},
{ .061,  .052,  .052, -.012, -.013, -.024,   .05,   .15,   .13,  .158,   .24,   .15}};

/* ---- aileron and rudder control derivatives, f(alpha, |beta|) */
static const double ALA[NB][NA] = {   /* dCl/d(aileron), per unit da/20deg */
{-.041, -.052, -.053, -.056, -.050, -.056, -.082, -.059, -.042, -.038, -.027, -.017},
{-.041, -.053, -.053, -.053, -.050, -.051, -.066, -.043, -.038, -.027, -.023, -.016},
{-.042, -.053, -.052, -.051, -.049, -.049, -.043, -.035, -.026, -.016, -.018, -.014},
{-.040, -.052, -.051, -.052, -.048, -.048, -.042, -.037, -.031, -.026, -.017, -.012},
{-.043, -.049, -.048, -.049, -.043, -.042, -.042, -.036, -.025, -.021, -.016, -.011},
{-.044, -.048, -.048, -.047, -.042, -.041, -.020, -.028, -.013, -.014, -.011, -.010},
{-.043, -.049, -.047, -.045, -.042, -.037, -.003, -.013, -.010, -.003, -.007, -.008}};

static const double ALR[NB][NA] = {   /* dCl/d(rudder), per unit dr/30deg */
{.005, .017, .014, .010, -.005, .009, .019, .005,   0.0, -.005, -.011, .008},
{.007, .016, .014, .014,  .013, .009, .012, .005,   0.0,  .004,  .009, .007},
{.013, .013, .011, .012,  .011, .009, .008, .005, -.002,  .005,  .003, .005},
{.018, .015, .015, .014,  .014, .014, .014, .015,  .013,  .011,  .006, .001},
{.015, .014, .013, .013,  .012, .011, .011, .010,  .008,  .008,  .007, .003},
{.021, .011, .010, .011,  .010, .009, .008, .010,  .006,  .005,   0.0, .001},
{.023, .010, .011, .011,  .011, .010, .008, .010,  .006,  .014,  .020,  0.0}};

static const double ANA[NB][NA] = {   /* dCn/d(aileron) */
{ .001, -.027, -.017, -.013, -.012, -.016,  .001,  .017,  .011, .017,  .008, .016},
{ .002, -.014, -.016, -.016, -.014, -.019, -.021,  .002,  .012, .016,  .015, .011},
{-.006, -.008, -.006, -.006, -.005, -.008, -.005,  .007,  .004, .007,  .006, .006},
{-.011, -.011, -.010, -.009, -.008, -.006,   0.0,  .004,  .007, .010,  .004, .010},
{-.015, -.015, -.014, -.012, -.011, -.008, -.002,  .002,  .006, .012,  .011, .011},
{-.024, -.010, -.004, -.002, -.001,  .003,  .014,  .006, -.001, .004,  .004, .006},
{-.022,  .002, -.003, -.005, -.003, -.001, -.009, -.009, -.001, .003, -.002, .001}};

static const double ANR[NB][NA] = {   /* dCn/d(rudder) */
{-.018, -.052, -.052, -.052, -.054, -.049, -.059, -.051, -.030, -.037, -.026, -.013},
{-.028, -.051, -.043, -.046, -.045, -.049, -.057, -.052, -.030, -.033, -.030, -.008},
{-.037, -.041, -.038, -.040, -.040, -.038, -.037, -.030, -.027, -.024, -.019, -.013},
{-.048, -.045, -.045, -.045, -.044, -.045, -.047, -.048, -.049, -.045, -.033, -.016},
{-.043, -.044, -.041, -.041, -.040, -.038, -.034, -.035, -.035, -.029, -.022, -.009},
{-.052, -.034, -.036, -.036, -.035, -.028, -.024, -.023, -.020, -.016, -.010, -.014},
{-.062, -.034, -.027, -.028, -.027, -.027, -.023, -.023, -.019, -.009, -.025, -.010}};

/* ---- static lateral-directional, f(alpha, |beta|); odd in beta */
static const double AL[NB][NA] = {    /* rolling moment */
{  0.0,   0.0,   0.0,   0.0,   0.0,   0.0,   0.0,   0.0,   0.0,   0.0,   0.0,   0.0},
{-.001, -.004, -.008, -.012, -.016, -.019, -.020, -.020, -.015, -.008, -.013, -.015},
{-.003, -.009, -.017, -.024, -.030, -.034, -.040, -.037, -.016, -.002, -.010, -.019},
{-.001, -.010, -.020, -.030, -.039, -.044, -.050, -.049, -.023, -.006, -.014, -.027},
{  0.0, -.010, -.022, -.034, -.047, -.046, -.059, -.061, -.033, -.036, -.035, -.035},
{ .007, -.010, -.023, -.034, -.049, -.046, -.068, -.071, -.060, -.058, -.062, -.059},
{ .009, -.011, -.023, -.037, -.050, -.047, -.074, -.079, -.091, -.076, -.077, -.076}};

static const double AN[NB][NA] = {    /* yawing moment */
{  0.0,  0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,   0.0},
{ .018, .019, .018, .019, .019, .018, .013, .007, .004, -.014, -.017, -.033},
{ .038, .042, .042, .042, .043, .039, .030, .017, .004, -.035, -.047, -.057},
{ .056, .057, .059, .058, .058, .053, .032, .012, .002, -.046, -.071, -.073},
{ .064, .077, .076, .074, .073, .057, .029, .007, .012, -.034, -.065, -.041},
{ .074, .086, .093, .089, .080, .062, .049, .022, .028, -.012, -.002, -.013},
{ .079, .090, .106, .106, .096, .080, .068, .030, .064,  .015,  .011, -.001}};

/* ---- longitudinal, f(alpha, elevator) */
static const double AX[NE][NA] = {    /* axial force */
{-.099, -.081, -.081, -.063, -.025, .044, .097, .113, .145, .167, .174, .166},
{-.048, -.038, -.040, -.021,  .016, .083, .127, .137, .162, .177, .179, .167},
{-.022, -.020, -.021, -.004,  .032, .094, .128, .130, .154, .161, .155, .138},
{-.040, -.038, -.039, -.025,  .006, .062, .087, .085, .100, .110, .104, .091},
{-.083, -.073, -.076, -.072, -.046, .012, .024, .025, .043, .053, .047, .040}};

static const double AM[NE][NA] = {    /* pitching moment */
{ .205,  .168,  .186,  .196,  .213,  .251,  .245,  .238,  .252,  .231,  .198,  .192},
{ .081,  .077,  .107,  .110,  .110,  .141,  .127,  .119,  .133,  .108,  .081,  .093},
{-.046, -.020, -.009, -.005, -.006,  .010,  .006, -.001,  .014,   0.0, -.013,  .032},
{-.174, -.145, -.121, -.127, -.129, -.102, -.097, -.113, -.087, -.084, -.069, -.006},
{-.259, -.202, -.184, -.193, -.199, -.150, -.160, -.167, -.104, -.076, -.041, -.005}};

/* ---- normal force, f(alpha) with analytic beta and elevator corrections */
static const double AZ[NA] = {
 .770, .241, -.100, -.416, -.731, -1.053, -1.366, -1.646, -1.917, -2.120, -2.248, -2.229};

/* ------------------------------------------------------------------ interp */

/* Split a continuous table index into a clamped integer base and a fraction.
 * Clamping (rather than extrapolating) is deliberate: the tables end where the
 * wind tunnel data ended, and linear extrapolation past alpha 45 deg produces
 * nonsense pitching moments that look like a plausible deep stall. */
static void split(double x, int n, int *i0, int *i1, double *f)
{
    /* A NaN compares false against everything, so without this it would fall
     * through to the floor() path and index the table with garbage -- an
     * out-of-bounds read that crashes somewhere unrelated and buries the
     * actual cause upstream. */
    if (!(x == x))         { *i0 = 0;     *i1 = 0;     *f = 0.0; return; }
    if (x <= 0.0)          { *i0 = 0;     *i1 = 0;     *f = 0.0; return; }
    if (x >= (double)(n-1)){ *i0 = n - 1; *i1 = n - 1; *f = 0.0; return; }
    int i = (int)floor(x);
    *i0 = i; *i1 = i + 1; *f = x - (double)i;
}

static double interp1(const double *t, int n, double x)
{
    int i0, i1; double f;
    split(x, n, &i0, &i1, &f);
    return t[i0] + f * (t[i1] - t[i0]);
}

/* tab[nr][NA]; r indexes rows (beta or elevator), a indexes alpha */
static double interp2(const double *tab, int nr, double r, double a)
{
    int r0, r1, a0, a1; double fr, fa;
    split(r, nr, &r0, &r1, &fr);
    split(a, NA, &a0, &a1, &fa);
    const double *R0 = tab + (size_t)r0 * NA;
    const double *R1 = tab + (size_t)r1 * NA;
    double v0 = R0[a0] + fa * (R0[a1] - R0[a0]);
    double v1 = R1[a0] + fa * (R1[a1] - R1[a0]);
    return v0 + fr * (v1 - v0);
}

static double ia_of(double alpha_deg) { return alpha_deg / 5.0 + 2.0; }
static double ib_of(double beta_deg)  { return fabs(beta_deg) / 5.0; }
static double ie_of(double de_deg)    { return de_deg / 12.0 + 2.0; }

/* ------------------------------------------------------------- public API */

void aero_f16_damping(double alpha_deg, double d[9])
{
    double a = ia_of(alpha_deg);
    for (int i = 0; i < 9; ++i) d[i] = interp1(DAMP[i], NA, a);
}

void aero_f16_ctrl_derivs(double alpha_deg, double beta_deg, double d[4])
{
    double a = ia_of(alpha_deg), b = ib_of(beta_deg);
    d[0] = interp2(&ALA[0][0], NB, b, a);
    d[1] = interp2(&ALR[0][0], NB, b, a);
    d[2] = interp2(&ANA[0][0], NB, b, a);
    d[3] = interp2(&ANR[0][0], NB, b, a);
}

void aero_f16_clcn(double alpha_deg, double beta_deg, double d[2])
{
    double a = ia_of(alpha_deg), b = ib_of(beta_deg);
    double s = (beta_deg < 0.0) ? -1.0 : 1.0;   /* tables hold |beta|, odd in beta */
    d[0] = s * interp2(&AL[0][0], NB, b, a);
    d[1] = s * interp2(&AN[0][0], NB, b, a);
}

void aero_f16_cxcm(double alpha_deg, double de_deg, double d[2])
{
    double a = ia_of(alpha_deg), e = ie_of(de_deg);
    d[0] = interp2(&AX[0][0], NE, e, a);
    d[1] = interp2(&AM[0][0], NE, e, a);
}

double aero_f16_cz(double alpha_deg, double beta_deg, double de_deg)
{
    double cz = interp1(AZ, NA, ia_of(alpha_deg));
    double br = beta_deg * DEG_TO_RAD;
    return cz * (1.0 - br * br) - 0.19 * de_deg / 25.0;
}

void aero_f16_coeffs(const AeroInput *in, AeroCoeffs *out)
{
    double damp[9], cd[4], clcn[2], cxcm[2];
    aero_f16_damping(in->alpha_deg, damp);
    aero_f16_ctrl_derivs(in->alpha_deg, in->beta_deg, cd);
    aero_f16_clcn(in->alpha_deg, in->beta_deg, clcn);
    aero_f16_cxcm(in->alpha_deg, in->de_deg, cxcm);
    double cz = aero_f16_cz(in->alpha_deg, in->beta_deg, in->de_deg);

    /* Normalised surface deflections.  Note these use the TABLE reference
     * travels (20 / 30 deg), not the airframe travel limits -- see config.h. */
    double dail = in->da_deg / F16_DA_REF;
    double drdr = in->dr_deg / F16_DR_REF;

    /* Non-dimensional rate terms.  Guard the low-speed singularity: below a
     * few m/s the b/(2V) factor blows up and the damping terms would dominate
     * everything, which matters on the runway at the start of the takeoff
     * roll. */
    double V = in->V < 10.0 ? 10.0 : in->V;
    double qc = F16_CBAR_M / (2.0 * V);
    double qb = F16_B_M    / (2.0 * V);

    double cy = -0.02 * in->beta_deg + 0.021 * dail + 0.086 * drdr;

    out->CX = cxcm[0] + damp[0] * qc * in->q;
    out->CY = cy      + damp[2] * qb * in->p + damp[1] * qb * in->r;
    out->CZ = cz      + damp[3] * qc * in->q;

    out->Cl = clcn[0] + cd[0] * dail + cd[1] * drdr
                      + damp[5] * qb * in->p + damp[4] * qb * in->r;
    out->Cm = cxcm[1] + damp[6] * qc * in->q
                      + out->CZ * (F16_XCGR - in->xcg);
    out->Cn = clcn[1] + cd[2] * dail + cd[3] * drdr
                      + damp[8] * qb * in->p + damp[7] * qb * in->r
                      - out->CY * (F16_XCGR - in->xcg) * (F16_CBAR_M / F16_B_M);
}

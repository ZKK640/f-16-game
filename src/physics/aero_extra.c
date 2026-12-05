#include "physics/aero_extra.h"
#include "core/config.h"
#include <math.h>

/* Peak wave drag increment, at the top of the transonic rise.  Tuned against
 * published level-flight maxima -- see the note in the header and the
 * assertions in flight_test. */
#define DCD_PEAK   0.0340
#define M_ONSET    0.85
#define M_PEAK     1.10

double aero_cd_wave(double mach)
{
    if (mach <= M_ONSET) return 0.0;
    if (mach < M_PEAK) {
        double t = (mach - M_ONSET) / (M_PEAK - M_ONSET);
        return DCD_PEAK * t * t * (3.0 - 2.0 * t);   /* smooth onset */
    }
    /* Supersonic: wave drag falls away slowly as the shock system settles. */
    double t = (mach - M_PEAK) / 0.90;
    if (t > 1.0) t = 1.0;
    return DCD_PEAK * (1.0 - 0.40 * t);
}

void aero_ground_effect(double agl_m, double cl, double *d_cx, double *f_cz)
{
    *d_cx = 0.0;
    *f_cz = 1.0;
    if (agl_m < 0.0) agl_m = 0.0;
    double hb = agl_m / F16_B_M;
    if (hb > 1.0) return;

    /* Classical image-vortex result: the fraction of induced drag that
     * survives near the ground. */
    double x = 16.0 * hb;
    double phi = (x * x) / (1.0 + x * x);
    double saved = 1.0 - phi;                 /* 0 far away, ~1 on the deck */

    /* Aspect ratio 3.0 with a span efficiency of 0.8 for this wing. */
    const double AR = (F16_B_M * F16_B_M) / F16_S_M2;
    double cdi = cl * cl / (3.14159265358979 * AR * 0.80);

    *d_cx = cdi * saved;                      /* +x is forward: less drag */
    *f_cz = 1.0 + 0.06 * saved;               /* a few per cent more lift */
}

#ifndef AB_AERO_EXTRA_H
#define AB_AERO_EXTRA_H

/* Corrections that are NOT part of the NASA TP-1538 data set.
 *
 * Kept in their own file so nobody has to wonder which numbers came out of a
 * wind tunnel and which are engineering models.  Everything in aero_f16.c is
 * measured; everything in here is fitted.
 */

/* Zero-lift drag increment from compressibility.
 *
 * The TP-1538 tables were taken subsonic and contain no Mach terms at all,
 * so without this the aircraft accelerates through Mach 1 as though the
 * transonic drag rise did not exist -- it will sit at Mach 1.6 on the deck at
 * military power.  The curve shape is the standard drag divergence: nothing
 * below M 0.85, a rise to a peak just past M 1.1, then a slow decay.
 *
 * The magnitude is not invented: it is set so the simulated maximum level
 * speeds land on the published F-16 figures, roughly Mach 1.2 at sea level
 * and Mach 2.0 in the tropopause.  flight_test pins both.
 */
double aero_cd_wave(double mach);

/* Ground effect, as a pair of multipliers applied to the table results.
 *
 *   agl_m   height of the wing above the ground, metres
 *   cl      current lift coefficient, used to size the induced drag saved
 *
 * `d_cx` is added to the axial force coefficient (positive is forward, so a
 * positive value means less drag) and `f_cz` multiplies the normal force.
 * Both go inert above one span of height.
 */
void aero_ground_effect(double agl_m, double cl, double *d_cx, double *f_cz);

#endif

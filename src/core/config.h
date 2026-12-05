/* Aircraft constants.
 *
 * Aerodynamic reference geometry, mass and inertia come from NASA TP-1538
 * (Nguyen et al., 1979) as tabulated in Stevens & Lewis, "Aircraft Control and
 * Simulation".  Those are the numbers the aero tables in aero_f16.c were
 * non-dimensionalised against, so they MUST NOT be "corrected" toward
 * brochure figures for the real F-16C -- the tables would stop meaning
 * anything.
 *
 * The visual-model constants at the bottom are a different thing entirely:
 * they map the downloaded glTF mesh onto this physical airframe.  They were
 * measured off the mesh, not guessed -- see tools/notes/model_calibration.md.
 */
#ifndef AB_CONFIG_H
#define AB_CONFIG_H

/* ---- unit conversions (single definition site; see flight_test unit cases) */
#define FT_TO_M        0.3048
#define M_TO_FT        (1.0 / FT_TO_M)
#define LBF_TO_N       4.4482216152605
#define SLUGFT2_TO_KGM2 1.3558179483314004
#define DEG_TO_RAD     0.017453292519943295
#define RAD_TO_DEG     57.29577951308232
#define KT_TO_MS       0.5144444444444445

/* ---- reference geometry (TP-1538) */
#define F16_S_FT2   300.0                       /* wing reference area   */
#define F16_B_FT    30.0                        /* reference span        */
#define F16_CBAR_FT 11.32                       /* mean aerodynamic chord*/
#define F16_S_M2    (F16_S_FT2 * FT_TO_M * FT_TO_M)   /* 27.8709 m^2 */
#define F16_B_M     (F16_B_FT * FT_TO_M)              /*  9.1440 m   */
#define F16_CBAR_M  (F16_CBAR_FT * FT_TO_M)           /*  3.4503 m   */

/* Aero moment data is referenced to 0.35 cbar; the model corrects to the
 * actual CG at F16_XCG.  Both are fractions of cbar, positive aft. */
#define F16_XCGR    0.35
#define F16_XCG     0.30

/* ---- mass properties (TP-1538 nominal, 20 500 lb) */
#define F16_MASS_KG (20500.0 * 0.45359237)      /* 9 298.14 kg */
#define F16_IXX     (9496.0  * SLUGFT2_TO_KGM2) /* 12 874.8 kg m^2 */
#define F16_IYY     (55814.0 * SLUGFT2_TO_KGM2) /* 75 673.6 */
#define F16_IZZ     (63100.0 * SLUGFT2_TO_KGM2) /* 85 552.1 */
#define F16_IXZ     (982.0   * SLUGFT2_TO_KGM2) /*  1 331.4 */
/* Engine rotor angular momentum about +x body axis (gyroscopic coupling). */
#define F16_HENG    (160.0 * SLUGFT2_TO_KGM2)   /* 216.9 kg m^2 / s */

/* ---- fuel and variable mass
 *
 * The TP-1538 reference weight of 20 500 lb is not an empty aeroplane: it is
 * a light combat load carrying roughly 4 000 lb of fuel.  Splitting it that
 * way means a full tank makes the aircraft heavier than the reference and a
 * dry one makes it lighter, with the DEFAULT load landing exactly on the
 * reference weight -- so the inertia set and every performance figure derived
 * from it stay valid at the starting condition.
 */
#define F16_FUEL_REF_KG  (4000.0 * 0.45359237)   /* 1 814.4 kg, in the reference weight */
#define F16_EMPTY_KG     (F16_MASS_KG - F16_FUEL_REF_KG)
#define F16_FUEL_MAX_KG  (7162.0 * 0.45359237)   /* 3 248.6 kg internal, F-16C */

/* Thrust specific fuel consumption, lb of fuel per lbf of thrust per hour.
 * Published F100 figures. */
#define F16_TSFC_MIL   0.74
#define F16_TSFC_AB    1.94
/* lb/(lbf h) -> kg/(N s).  Written out rather than folded into a magic
 * number: an earlier version of this project dropped the pound-to-kilogram
 * and pound-force-to-newton factors and burned fuel ten times too fast, which
 * looks exactly like a short-legged aeroplane rather than a bug. */
#define TSFC_IMP_TO_SI (0.45359237 / (4.4482216152605 * 3600.0))

/* ---- structural and envelope limits */
#define F16_NZ_ULTIMATE   12.0     /* g, beyond the 9 g design limit */
#define F16_VNE_KCAS     800.0     /* knots calibrated, F-16 placard  */
#define F16_MACH_MAX       2.20
#define F16_GEAR_SINK_MAX  6.0     /* m/s at touchdown before the gear folds */

/* ---- approach and landing references
 *
 * The F-16 is flown on ANGLE OF ATTACK on final, not on airspeed: 11 degrees,
 * whatever the aircraft weighs, because AOA already accounts for the weight.
 * At the TP-1538 reference weight this model trims 11.5 deg at 160 KCAS and
 * 13.1 deg at 150, which is the right neighbourhood for the real aircraft.
 *
 * These live here rather than in the HUD because the HUD, the approach
 * lighting and the tests all have to agree on what "on speed" and "on the
 * glide path" mean.
 */
#define F16_AOA_ONSPEED    11.0    /* deg, on final                        */
#define F16_AOA_BAND        1.0    /* deg either side counted as on speed  */
#define APPROACH_GLIDE_DEG  3.0    /* standard glide path                  */
/* The glide path is aimed to touch down this far past the threshold, which is
 * what puts it 15 m over the threshold itself and is where the aiming point
 * markings are painted. */
#define APPROACH_AIM_M    300.0

/* ---- control surface travel limits (deg) */
#define F16_DE_MAX  25.0   /* stabilator, trailing edge down positive */
#define F16_DA_MAX  21.5   /* aileron    */
#define F16_DR_MAX  30.0   /* rudder     */
/* Table normalisation divisors used by the TP-1538 lateral data.  These are
 * NOT the travel limits above -- the tables were built against 20 deg and
 * 30 deg references.  Mixing the two silently rescales roll authority. */
#define F16_DA_REF  20.0
#define F16_DR_REF  30.0

/* ---- surface actuator rate limits (deg/s) and first-order lags (s) */
#define F16_DE_RATE 60.0
#define F16_DA_RATE 80.0
#define F16_DR_RATE 120.0
#define F16_ACT_TAU 0.0495

/* ================= visual model <-> physics airframe mapping ================
 * assets/models/f16/scene.gltf, "F-16 Fighting Falcon - Fighter Jet - Free"
 * by bohmerang, CC-BY-NC-SA-4.0.  See CREDITS.md.
 *
 * Mesh axes after the file's own node transforms: +X nose, +Y up, +Z right.
 * Scale was fitted to two independent published dimensions and then checked
 * against two more that took no part in the fit:
 *
 *     fitted   span over launchers  93.94 u -> 9.910 m  (real 9.96, -0.5%)
 *     fitted   length excl. probe  143.30 u -> 15.118 m (real 15.06, +0.4%)
 *     checked  main gear track      21.62 u -> 2.281 m  (real 2.36,  -3.3%)
 *     checked  wheelbase            40.43 u -> 4.265 m  (real ~4.0,  +6%)
 *
 * model_gltf.c re-derives span and length from the loaded vertices and aborts
 * if they drift outside tolerance.  Do not delete that check: two separate
 * silent rescales got caught by exactly this kind of read-back before.
 */
#define MODEL_SCALE   0.1055    /* metres per mesh unit */
/* Mesh-space position of the CG, in metres, AFTER scaling.  Placed so static
 * nose-gear load is 12% of weight -- the standard tricycle design point. */
#define MODEL_CG_X    1.2855
#define MODEL_CG_Y   (-0.2000)
#define MODEL_CG_Z    0.0

/* Gear geometry in CG-relative body axes (x fwd, y right, z DOWN), metres.
 * Derived from the same mesh measurement. */
#define GEAR_NOSE_X   3.7525
#define GEAR_MAIN_X  (-0.5115)
#define GEAR_MAIN_Y   1.1405
#define GEAR_CONTACT_Z 1.7910   /* wheel contact below CG, gear extended */

#endif /* AB_CONFIG_H */

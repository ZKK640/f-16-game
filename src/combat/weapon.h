#ifndef AB_WEAPON_H
#define AB_WEAPON_H

#include "physics/mathx.h"

/* Air-to-air weapons.
 *
 * No OpenGL, no I/O, no SDL -- this links into the same library the flight
 * model does, so the test suite exercises byte-for-byte the missile the
 * simulator flies.  The reason that matters is the same one it matters for the
 * aircraft: a guidance law with a sign error still produces a missile that
 * flies, leaves a smoke trail and eventually explodes.  It just never hits
 * anything, and no screenshot will tell you why.
 */

/* ---------------------------------------------------------------- missile
 *
 * An AIM-9M-class infrared missile.  Figures are the published ones where
 * published ones exist: 2.87 m long, 0.127 m body diameter, 85.3 kg at launch,
 * about 30 g of manoeuvre available and a boost motor that adds roughly Mach 2
 * over the launch speed.
 *
 * Guidance is PROPORTIONAL NAVIGATION, which is what every missile of this
 * class actually uses and is not interchangeable with "fly at where the target
 * is".  Pure pursuit against a manoeuvring target ends in a tail chase the
 * missile loses; PN commands acceleration proportional to the ROTATION RATE OF
 * THE LINE OF SIGHT, which drives that rotation to zero, and a line of sight
 * that does not rotate is a collision.
 */
#define MSL_MASS_LAUNCH   85.3     /* kg                                     */
#define MSL_MASS_PROP     27.0     /* kg of propellant                       */
/* Motor.  Thrust times burn time is TOTAL IMPULSE, and that single number
 * decides the whole envelope: about 29 kN.s here, which is the published
 * neighbourhood for this class.  Twice that -- which is what an
 * eyeballed 11.5 kN for 4.5 s came to -- produces a missile that still has
 * energy to burn at fifteen kilometres, and a missile that cannot be defeated
 * at any range is not a weapon, it is a cutscene. */
#define MSL_THRUST      8000.0     /* N, boost                               */
#define MSL_BURN           3.6     /* s                                      */
#define MSL_DIAM         0.127     /* m                                      */
#define MSL_LENGTH        2.87     /* m                                      */
#define MSL_PRONAV         4.0     /* navigation constant                    */
#define MSL_MAX_G         30.0     /* lateral                                */
#define MSL_SEEKER_DEG    45.0     /* gimbal limit off the missile axis      */
#define MSL_FUZE_M         8.0     /* proximity fuze radius                  */
#define MSL_ARM_S          0.35    /* fuze arms this long after launch       */
#define MSL_TOF_MAX       60.0     /* s before self-destruct                 */
/* Below this it has no control authority left and stops guiding.  A missile
 * that keeps turning at 40 m/s is the single most common way a simulated one
 * becomes unavoidable. */
#define MSL_MIN_SPEED    180.0     /* m/s */
/* Body cross-section, and the normal-force coefficient referenced to it that a
 * cruciform missile can reach.  Together these set how much of the 30 g is
 * actually available: all of it low and fast, a fraction of it high and slow. */
#define MSL_S_REF   (3.14159265358979 * MSL_DIAM * MSL_DIAM / 4.0)
#define MSL_CN_MAX        12.0

/* Positions kept for the smoke trail.  Sampled on a timer rather than every
 * step so the trail covers a useful length without a huge buffer. */
#define MSL_TRAIL 48

typedef struct {
    int    live;
    int    hit;               /* set on the step it detonates on a target   */
    V3     pos, vel;          /* NED                                         */
    double t;                 /* time since launch                           */
    double mass;
    int    target;            /* index into the arena's aircraft list        */
    int    owner;             /* who fired it; -1 is the player              */
    int    decoy;             /* flare index it was seduced by, -1 if none   */
    double miss_dist;         /* closest approach achieved, for reporting    */

    /* Trail history, newest at `trail_head`. */
    V3     trail[MSL_TRAIL];
    int    trail_n, trail_head;
    double trail_timer;
} Missile;

/* Launch conditions the seeker will accept.  Checked before a missile is
 * created, and reported to the HUD so the pilot can see when the shot is
 * available rather than discovering it by wasting one. */
int  missile_can_lock(V3 shooter_pos, Quat shooter_att, V3 target_pos,
                      double *range_out, double *off_boresight_deg_out);

void missile_launch(Missile *m, V3 pos, V3 vel, Quat att, int target, int owner);

/* Advance one step.  `tgt_pos`/`tgt_vel` are where the target is now; pass the
 * target as dead by giving `tgt_valid` = 0, which makes the missile go
 * ballistic rather than steer at a corpse.  Returns 1 on the step it
 * detonates. */
int  missile_update(Missile *m, V3 tgt_pos, V3 tgt_vel, int tgt_valid,
                    double ground_z, double dt);

/* ------------------------------------------------------------------- gun
 *
 * M61A1: 20 mm, 6000 rounds a minute, 1036 m/s at the muzzle.  The rounds are
 * simulated individually because the whole difficulty of gunnery is that they
 * take time to arrive and drop while they do.
 */
#define GUN_MUZZLE_MS   1036.0
#define GUN_RPS          100.0     /* rounds per second                      */
#define GUN_ROUNDS       511       /* the F-16's magazine                    */
#define GUN_TOF_MAX        2.5     /* s                                      */
#define GUN_HIT_M          7.0     /* airframe hit radius                    */
#define MAX_BULLETS      256

typedef struct {
    int    live;
    V3     pos, vel;
    double t;
    int    owner;
} Bullet;

void bullet_fire(Bullet *b, V3 pos, V3 vel, Quat att, double spread, unsigned *seed,
                 int owner);
/* Returns 1 if the round expired this step. */
int  bullet_update(Bullet *b, double ground_z, double dt);

/* ------------------------------------------------------- launch envelope
 *
 * The dynamic launch zone: the numbers that answer "will this shot arrive?"
 * A binary SHOOT cue does not, and without them the only way to learn the
 * envelope is to waste missiles finding its edges.
 *
 *   RMAX  the furthest the missile can reach a target that keeps flying
 *         straight.  A shot at Rmax arrives with nothing left and any turn
 *         defeats it.
 *   RNE   the no-escape range: it still arrives even if the target turns tail
 *         and runs the moment the motor lights.  Inside this the shot is
 *         yours.
 *   RMIN  the fuze has to arm and the missile has to be able to turn onto a
 *         target that is already going past.
 *
 * These are not curve fits.  They are found by FLYING THE ACTUAL MISSILE
 * forward at a coarse step and bisecting on range, so the envelope is
 * whatever the weapon in this file can really do -- and it moves with the
 * geometry the way the real one does: head-on Rmax is several times the tail
 * chase figure, because the target is closing the distance for you.
 */
typedef struct {
    double rmax, rne, rmin;
    double range;        /* the geometry it was computed for */
    double tof;          /* time of flight from here, -1 if it will not arrive */
    int    in_zone;      /* rmin < range < rmax                                */
    int    no_escape;    /* range <= rne                                       */
} Dlz;

/* The whole envelope in one call.  Costs a millisecond or so -- fine for a
 * test, too much to drop onto a single frame. */
void missile_dlz(V3 shooter_pos, V3 shooter_vel, Quat shooter_att,
                 V3 tgt_pos, V3 tgt_vel, Dlz *out);

/* Half of it: pass 0 finds Rmax, Rmin and the time of flight, pass 1 finds
 * Rne.  Alternating them across refreshes halves the peak, which is what
 * matters -- a spike large enough to miss one vertical blank in twelve shows
 * up as a permanent 58 fps, not as an occasional hitch. */
void missile_dlz_pass(V3 shooter_pos, V3 shooter_vel, Quat shooter_att,
                      V3 tgt_pos, V3 tgt_vel, Dlz *io, int pass);

/* ------------------------------------------------------------------ flares
 *
 * An infrared decoy burns hotter than a tailpipe but has no engine, so it
 * falls away from the aircraft immediately.  That separation is the whole
 * mechanism: the seeker cannot resolve two sources a fraction of a degree
 * apart, and whichever one it settles on decides the shot.  Dispensing them
 * while flying straight hands the missile two targets in the same place and
 * changes nothing -- the flare has to be given somewhere else to be, which is
 * why the technique is flare AND BREAK and not flare.
 */
#define FLARE_BURN       4.5     /* s of usable output                      */
#define FLARE_MAG        60      /* ALE-47 magazine                         */
#define FLARE_SALVO       2      /* dispensed per press                     */
#define FLARE_INTERVAL   0.45    /* s between salvos while held             */
#define MAX_FLARES       64

typedef struct {
    int    live;
    V3     pos, vel;
    double t;
    int    owner;
} Flare;

void flare_drop(Flare *f, V3 pos, V3 vel, Quat att, unsigned *seed, int owner);
int  flare_update(Flare *f, double ground_z, double dt);

/* Shortest distance from a point to the segment a->b, and where along it.
 * Both weapons need it: at 120 Hz a 20 mm round moves eight metres a step and
 * a missile four, so testing only the end points lets them pass clean through
 * an aircraft between one step and the next. */
double seg_point_dist(V3 a, V3 b, V3 p, double *t_out);

#endif

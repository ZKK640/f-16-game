#include "combat/weapon.h"
#include "physics/atmosphere.h"
#include "core/config.h"
#include <math.h>
#include <string.h>

#define G0 9.80665

double seg_point_dist(V3 a, V3 b, V3 p, double *t_out)
{
    V3 ab = v3sub(b, a);
    double len2 = v3dot(ab, ab);
    double t = (len2 > 1e-12) ? v3dot(v3sub(p, a), ab) / len2 : 0.0;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    if (t_out) *t_out = t;
    V3 c = v3add(a, v3scl(ab, t));
    return v3len(v3sub(p, c));
}

/* ------------------------------------------------------------------ missile */

static double msl_cd0(double mach)
{
    /* Slender body with cruciform fins: low subsonic, a transonic hump, then
     * settling supersonic.  Shape matters more than the exact numbers -- what
     * it has to produce is a missile that arrives fast up close and is out of
     * energy a long way off, which is the whole geometry of an envelope. */
    if (mach < 0.8)  return 0.42;
    if (mach < 1.2)  return 0.42 + (mach - 0.8) / 0.4 * 0.55;
    if (mach < 2.0)  return 0.97 - (mach - 1.2) / 0.8 * 0.32;
    return 0.65;
}

int missile_can_lock(V3 shooter_pos, Quat shooter_att, V3 target_pos,
                     double *range_out, double *off_out)
{
    V3 los = v3sub(target_pos, shooter_pos);
    double r = v3len(los);
    if (range_out) *range_out = r;
    if (r < 1e-3) { if (off_out) *off_out = 0.0; return 0; }

    V3 nose = quat_rot_body2ref(shooter_att, v3(1, 0, 0));
    double c = v3dot(nose, v3scl(los, 1.0 / r));
    if (c > 1.0) c = 1.0;
    if (c < -1.0) c = -1.0;
    double off = acos(c) * RAD_TO_DEG;
    if (off_out) *off_out = off;

    /* The seeker has to see it, and there is a minimum range inside which the
     * fuze has not armed and the missile cannot turn onto a target that is
     * already going past. */
    if (off > MSL_SEEKER_DEG) return 0;
    if (r < 300.0 || r > 18000.0) return 0;
    return 1;
}

/* ---- launch envelope ---------------------------------------------------
 *
 * One trial shot, flown at 20 Hz.  Coarse on purpose: this runs a couple of
 * dozen times per envelope and the envelope is recomputed several times a
 * second, and the missile's own dynamics are smooth enough that the answer at
 * 20 Hz and at 120 Hz differ by metres out of kilometres.
 */
static int trial_shot(V3 pos, V3 vel, Quat att, V3 tgt_pos, V3 tgt_vel,
                      int evading, double *tof_out)
{
    Missile m;
    missile_launch(&m, pos, vel, att, 0, -1);
    const double h = 0.05;
    double t = 0.0;
    double tspeed = v3len(tgt_vel);
    V3 tv = tgt_vel;

    /* The evading case is the definition of the no-escape range: the target
     * turns directly away from the shooter and runs, starting the instant the
     * motor lights.  Anything less is a target that has not tried. */
    V3 away = v3sub(tgt_pos, pos);
    double al = v3len(away);
    if (al > 1e-6) away = v3scl(away, 1.0 / al);

    while (m.live && t < 30.0) {
        if (evading && tspeed > 1.0) {
            /* Rolls onto the escape heading over about three seconds, which is
             * roughly what a 7 g turn takes at fighter speeds. */
            double k = t / 3.0;
            if (k > 1.0) k = 1.0;
            V3 want = v3add(v3scl(v3scl(tgt_vel, 1.0 / tspeed), 1.0 - k),
                            v3scl(away, k));
            double wl = v3len(want);
            if (wl > 1e-6) tv = v3scl(want, tspeed / wl);
        }
        tgt_pos = v3add(tgt_pos, v3scl(tv, h));
        /* +1e6, not -1e6: NED z is DOWN, so "no ground anywhere near"
         * is a large POSITIVE z.  A negative one puts the ground above
         * the missile and every trial shot terminates on the first
         * step, which reads as an empty envelope at every aspect. */
        missile_update(&m, tgt_pos, tv, 1, 1e6, h);
        t += h;
    }
    if (tof_out) *tof_out = m.hit ? t : -1.0;
    return m.hit;
}

void missile_dlz_pass(V3 shooter_pos, V3 shooter_vel, Quat shooter_att,
                      V3 tgt_pos, V3 tgt_vel, Dlz *out, int only_pass)
{
    V3 los = v3sub(tgt_pos, shooter_pos);
    double r = v3len(los);
    out->range = r;
    out->rmin = 300.0;
    if (r < 1e-3) return;
    V3 lh = v3scl(los, 1.0 / r);

    /* THE ENVELOPE IS NOT AN INTERVAL, so it cannot be found by bisecting from
     * the bottom.  Against a fast crosser there is a hole at short range --
     * the missile simply cannot turn hard enough that close -- and treating a
     * failure at the minimum as "no envelope at all" reports an empty zone for
     * exactly the beam shots that are perfectly takeable at two kilometres.
     *
     * So: coarse scan first, then refine the outer edge.  The scan is
     * geometric because the interesting structure is at the short end. */
    const int NSCAN = 10;
    const double R_LO = 400.0, R_HI = 24000.0;
    for (int pass = 0; pass < 2; ++pass) {
        if (only_pass >= 0 && pass != only_pass) continue;
        double hit_lo = -1.0, hit_hi = -1.0, first_miss_above = R_HI;
        for (int i = 0; i < NSCAN; ++i) {
            double f = (double)i / (NSCAN - 1);
            double rr = R_LO * pow(R_HI / R_LO, f);
            V3 tp = v3add(shooter_pos, v3scl(lh, rr));
            if (trial_shot(shooter_pos, shooter_vel, shooter_att, tp, tgt_vel,
                           pass, NULL)) {
                if (hit_lo < 0.0) hit_lo = rr;
                hit_hi = rr;
            } else if (hit_hi > 0.0 && first_miss_above >= R_HI) {
                first_miss_above = rr;
            }
        }
        if (hit_hi < 0.0) { if (pass) out->rne = 0.0; else out->rmax = 0.0; continue; }

        /* Refine the outer edge between the last hit and the first miss. */
        double lo = hit_hi, hi = first_miss_above;
        for (int i = 0; i < 7; ++i) {
            double mid = 0.5 * (lo + hi);
            V3 tp = v3add(shooter_pos, v3scl(lh, mid));
            if (trial_shot(shooter_pos, shooter_vel, shooter_att, tp, tgt_vel,
                           pass, NULL)) lo = mid; else hi = mid;
        }
        if (pass) out->rne = lo;
        else { out->rmax = lo; if (hit_lo > out->rmin) out->rmin = hit_lo; }
    }

    /* Never advertise a range the seeker will not accept a shot at. */
    if (out->rmax > 18000.0) out->rmax = 18000.0;
    if (out->rne > out->rmax) out->rne = out->rmax;

    /* And the shot from where things actually are.  Only on the pass that owns
     * Rmax, so the two halves cost about the same. */
    if (only_pass != 1) {
        double tof = -1.0;
        trial_shot(shooter_pos, shooter_vel, shooter_att, tgt_pos, tgt_vel, 0, &tof);
        out->tof = tof;
    }
    out->in_zone = (r >= out->rmin && r <= out->rmax);
    out->no_escape = (r >= out->rmin && r <= out->rne);
}

void missile_launch(Missile *m, V3 pos, V3 vel, Quat att, int target, int owner)
{
    memset(m, 0, sizeof *m);
    m->live = 1;
    m->pos = pos;
    /* Leaves the rail with the aircraft's velocity plus a small ejection
     * push along the launcher, which is what keeps it clear of the wing. */
    V3 nose = quat_rot_body2ref(att, v3(1, 0, 0));
    m->vel = v3add(vel, v3scl(nose, 18.0));
    m->mass = MSL_MASS_LAUNCH;
    m->target = target;
    m->owner = owner;
    m->miss_dist = 1e9;
    m->decoy = -1;
    m->trail[0] = pos;
    m->trail_n = 1;
    m->trail_head = 0;
}

int missile_update(Missile *m, V3 tgt_pos, V3 tgt_vel, int tgt_valid,
                   double ground_z, double dt)
{
    if (!m->live) return 0;
    m->t += dt;

    V3 pos0 = m->pos;
    double speed = v3len(m->vel);
    V3 fwd = (speed > 1e-6) ? v3scl(m->vel, 1.0 / speed) : v3(1, 0, 0);

    Atmosphere atm;
    atmosphere_at(-m->pos.z, &atm);

    /* ---- guidance */
    V3 accel = v3(0, 0, 0);
    double lat_g = 0.0;
    if (tgt_valid && speed > MSL_MIN_SPEED) {
        V3 r = v3sub(tgt_pos, m->pos);
        double rng = v3len(r);
        if (rng > 1e-6) {
            V3 r_hat = v3scl(r, 1.0 / rng);
            /* Seeker gimbal: measured off the missile's own axis, which for a
             * missile flying at small incidence is its velocity vector.  Lose
             * the target off the edge of the gimbal and it stays lost -- that
             * is what a beam-and-break defence is exploiting. */
            double c = v3dot(fwd, r_hat);
            if (c > 1.0) c = 1.0;
            if (c < -1.0) c = -1.0;
            if (acos(c) * RAD_TO_DEG <= MSL_SEEKER_DEG) {
                V3 v_rel = v3sub(tgt_vel, m->vel);
                /* Line-of-sight rotation rate, as a vector: omega = r x v/|r|^2.
                 * Taking it as a vector rather than as two angles is what keeps
                 * the law correct through the vertical, where an
                 * elevation/azimuth formulation goes singular. */
                V3 omega = v3scl(v3cross(r, v_rel), 1.0 / (rng * rng));
                double closing = -v3dot(v_rel, r_hat);
                if (closing < 0.0) closing = 0.0;
                /* a = N * Vc * (omega x r_hat) -- perpendicular to the line of
                 * sight by construction. */
                accel = v3scl(v3cross(omega, r_hat), MSL_PRONAV * closing);

                /* GRAVITY BIAS, and it is not a refinement.
                 *
                 * Proportional navigation says what acceleration is needed to
                 * null the line-of-sight rate.  It does not know about gravity,
                 * so an autopilot that commands exactly that flies the PN
                 * solution MINUS one g the whole way, and the missile sags.
                 * Over a ten second shot that is nearly five hundred metres of
                 * altitude -- the trajectory arrives low, and if the seeker
                 * ever breaks lock the missile is already pointed at the
                 * ground and simply continues.  "My missiles fly into the
                 * dirt" is what a missing g-bias looks like from the cockpit.
                 *
                 * A real autopilot adds back the component of gravity across
                 * the flight path, so the fins hold the missile up and PN gets
                 * to fly the intercept it computed. */
                V3 g_vec = v3(0.0, 0.0, G0);
                V3 g_perp = v3sub(g_vec, v3scl(fwd, v3dot(g_vec, fwd)));
                accel = v3sub(accel, g_perp);

                /* An airframe can only turn perpendicular to where it is
                 * pointing; the component along the velocity is not something
                 * fins can produce. */
                accel = v3sub(accel, v3scl(fwd, v3dot(accel, fwd)));

                double amag = v3len(accel);
                double amax = MSL_MAX_G * G0;
                /* And only as much as the fins can generate in the air that
                 * is actually there.  Lateral force is q * S * CN, so the
                 * available turn falls with both altitude and speed: at 12 km
                 * this missile has about half the manoeuvre it has at sea
                 * level, and once it is slow it has almost none.  That is what
                 * makes a high shot a long shot and an end-game turning fight
                 * survivable. */
                double q = 0.5 * atm.rho * speed * speed;
                double a_aero = q * MSL_S_REF * MSL_CN_MAX / m->mass;
                if (a_aero < amax) amax = a_aero;
                if (amag > amax && amag > 1e-9) {
                    accel = v3scl(accel, amax / amag);
                    amag = amax;
                }
                lat_g = amag / G0;
            }
        }
    }

    /* ---- motor */
    double thrust = 0.0;
    if (m->t < MSL_BURN) {
        thrust = MSL_THRUST;
        m->mass -= (MSL_MASS_PROP / MSL_BURN) * dt;
        if (m->mass < MSL_MASS_LAUNCH - MSL_MASS_PROP)
            m->mass = MSL_MASS_LAUNCH - MSL_MASS_PROP;
    }

    /* ---- drag.  The induced term is what makes evasion work: every degree
     * the missile turns costs it energy it will not get back once the motor
     * has burned out, so a hard break at the right moment does not out-turn
     * the missile, it makes the missile too slow to finish the turn. */
    double mach = speed / atm.a;
    double cd = msl_cd0(mach) + 0.0022 * lat_g * lat_g;
    double drag = 0.5 * atm.rho * speed * speed * MSL_S_REF * cd;

    V3 a_total = accel;
    a_total = v3add(a_total, v3scl(fwd, (thrust - drag) / m->mass));
    a_total.z += G0;

    m->vel = v3add(m->vel, v3scl(a_total, dt));
    m->pos = v3add(m->pos, v3scl(m->vel, dt));

    /* ---- trail */
    m->trail_timer += dt;
    if (m->trail_timer >= 0.035) {
        m->trail_timer = 0.0;
        m->trail_head = (m->trail_head + 1) % MSL_TRAIL;
        m->trail[m->trail_head] = m->pos;
        if (m->trail_n < MSL_TRAIL) m->trail_n++;
    }

    /* ---- termination.  Closest approach is measured along the SEGMENT the
     * missile covered this step, not at its end points: at 700 m/s it moves
     * six metres a step and an eight metre fuze would otherwise be stepped
     * straight over. */
    if (tgt_valid && m->t > MSL_ARM_S) {
        double t_ca;
        double d = seg_point_dist(pos0, m->pos, tgt_pos, &t_ca);
        if (d < m->miss_dist) m->miss_dist = d;
        if (d < MSL_FUZE_M) {
            m->live = 0;
            m->hit = 1;
            m->pos = v3add(pos0, v3scl(v3sub(m->pos, pos0), t_ca));
            return 1;
        }
    }
    if (m->pos.z > ground_z) { m->live = 0; return 1; }   /* into the ground */
    if (m->t > MSL_TOF_MAX)  { m->live = 0; return 1; }
    return 0;
}

/* --------------------------------------------------------------------- gun */

void bullet_fire(Bullet *b, V3 pos, V3 vel, Quat att, double spread,
                 unsigned *seed, int owner)
{
    memset(b, 0, sizeof *b);
    b->live = 1;
    b->pos = pos;
    b->owner = owner;

    /* Dispersion.  A gun with none of it is a laser, and gunnery stops being
     * about putting a cone on the target and becomes about putting a point on
     * it. */
    double r1 = 0.0, r2 = 0.0;
    if (seed) {
        *seed = *seed * 1664525u + 1013904223u;
        r1 = ((*seed >> 9) & 0xFFFF) / 65535.0 * 2.0 - 1.0;
        *seed = *seed * 1664525u + 1013904223u;
        r2 = ((*seed >> 9) & 0xFFFF) / 65535.0 * 2.0 - 1.0;
    }
    V3 dir_b = v3(1.0, r1 * spread, r2 * spread);
    V3 dir = quat_rot_body2ref(att, dir_b);
    double l = v3len(dir);
    if (l > 1e-9) dir = v3scl(dir, 1.0 / l);

    b->vel = v3add(vel, v3scl(dir, GUN_MUZZLE_MS));
}

int bullet_update(Bullet *b, double ground_z, double dt)
{
    if (!b->live) return 0;
    b->t += dt;

    Atmosphere atm;
    atmosphere_at(-b->pos.z, &atm);

    double speed = v3len(b->vel);
    if (speed > 1e-6) {
        /* 20 mm HEI: 0.1 kg behind a 20 mm frontal area.  It decelerates
         * hard -- roughly a third of its muzzle speed gone in the first
         * kilometre -- which together with the drop is why a gun solution is
         * a lead problem and not an aiming problem. */
        const double mass = 0.102, S = 3.1416e-4, cd = 0.30;
        double drag = 0.5 * atm.rho * speed * speed * S * cd / mass;
        V3 fwd = v3scl(b->vel, 1.0 / speed);
        b->vel = v3add(b->vel, v3scl(fwd, -drag * dt));
    }
    b->vel.z += G0 * dt;
    b->pos = v3add(b->pos, v3scl(b->vel, dt));

    if (b->t > GUN_TOF_MAX || b->pos.z > ground_z) { b->live = 0; return 1; }
    return 0;
}

/* ------------------------------------------------------------------ flares */

void flare_drop(Flare *f, V3 pos, V3 vel, Quat att, unsigned *seed, int owner)
{
    memset(f, 0, sizeof *f);
    f->live = 1;
    f->pos = pos;
    f->owner = owner;
    /* Ejected down and slightly aft, with a little scatter so a salvo does not
     * come out as one point source. */
    double r1 = 0.0, r2 = 0.0;
    if (seed) {
        *seed = *seed * 1664525u + 1013904223u;
        r1 = ((*seed >> 9) & 0xFFFF) / 65535.0 * 2.0 - 1.0;
        *seed = *seed * 1664525u + 1013904223u;
        r2 = ((*seed >> 9) & 0xFFFF) / 65535.0 * 2.0 - 1.0;
    }
    V3 eject_b = v3(-6.0, r1 * 5.0, 14.0 + r2 * 3.0);   /* body: aft and DOWN */
    f->vel = v3add(vel, quat_rot_body2ref(att, eject_b));
}

int flare_update(Flare *f, double ground_z, double dt)
{
    if (!f->live) return 0;
    f->t += dt;

    /* Very high drag for its mass: a flare is a small light block and sheds
     * the aircraft's velocity in a couple of seconds.  That deceleration is
     * what opens the angle between it and the aeroplane, and therefore what
     * makes it work at all. */
    double speed = v3len(f->vel);
    if (speed > 1e-6) {
        double decel = 0.030 * speed * speed;      /* ~ m/s^2 */
        if (decel > speed / dt) decel = speed / dt;
        f->vel = v3add(f->vel, v3scl(v3scl(f->vel, 1.0 / speed), -decel * dt));
    }
    f->vel.z += G0 * dt;
    f->pos = v3add(f->pos, v3scl(f->vel, dt));

    if (f->t > FLARE_BURN || f->pos.z > ground_z) { f->live = 0; return 1; }
    return 0;
}

void missile_dlz(V3 shooter_pos, V3 shooter_vel, Quat shooter_att,
                 V3 tgt_pos, V3 tgt_vel, Dlz *out)
{
    memset(out, 0, sizeof *out);
    out->rmin = 300.0;
    missile_dlz_pass(shooter_pos, shooter_vel, shooter_att, tgt_pos, tgt_vel, out, 0);
    missile_dlz_pass(shooter_pos, shooter_vel, shooter_att, tgt_pos, tgt_vel, out, 1);
}

/* The opposing pilot: tactical situation in, stick and throttle out.
 *
 * ---------------------------------------------------------------------------
 * HOW IT FLIES
 *
 * The same way a person does, because the aeroplane leaves no other option.  A
 * fighter does not steer; it rolls until its lift vector points where it wants
 * to go and then pulls.  So every manoeuvre here reduces to two numbers:
 *
 *   1. a direction in the world it wants its velocity vector to end up in;
 *   2. how hard it is willing to pull to get there.
 *
 * The roll command comes from the angle between the current lift vector and
 * the plane containing that direction, and the pull is gated by the cosine of
 * that angle -- pulling before the lift vector is anywhere near the right
 * place just wastes energy going the wrong way, which is exactly the mistake
 * that makes a novice easy to beat.
 * ------------------------------------------------------------------------ */
#include "combat/ai.h"
#include "combat/weapon.h"
#include "core/config.h"
#include <math.h>
#include <string.h>

#define G0 9.80665

static double clampd(double v, double lo, double hi)
{ return v < lo ? lo : (v > hi ? hi : v); }

static double frand(unsigned *s)
{
    *s = *s * 1664525u + 1013904223u;
    return ((*s >> 9) & 0xFFFF) / 65535.0;
}

const char *ai_role_name(AiRole r)
{
    switch (r) {
    case AI_ROLE_ENERGY:  return "energy fighter";
    case AI_ROLE_WINGMAN: return "wingman";
    default:              return "aggressor";
    }
}

void ai_init(AiPilot *a, double skill, AiRole role, unsigned seed)
{
    memset(a, 0, sizeof *a);
    a->skill = clampd(skill, 0.0, 1.0);
    a->role = role;
    a->seed = seed ? seed : 1u;
    a->state = AI_ENGAGE;
    a->bracket_side = (frand(&a->seed) < 0.5) ? -1.0 : 1.0;
}

int  ai_wants_missile(const AiPilot *a) { return a->fire_cooldown < 0.0; }
int  ai_wants_gun(const AiPilot *a)     { return a->gun_burst > 0.0; }
void ai_missile_fired(AiPilot *a)
{
    /* The aggressor reloads its willingness fastest, the energy fighter is
     * the most patient with the two it has. */
    double base = (a->role == AI_ROLE_ENERGY) ? 11.0
                : (a->role == AI_ROLE_WINGMAN) ? 8.0 : 5.5;
    a->fire_cooldown = base + 6.0 * (1.0 - a->skill);
}

/* Roll onto the given world direction and pull.  This is the whole flying
 * model; everything else in the file decides what `want` should be. */
static void steer(const Aircraft *me, V3 want, double max_g,
                  PilotInput *out)
{
    V3 vned = quat_rot_body2ref(me->s.att, me->s.vel);
    double sp = v3len(vned);
    V3 fwd = (sp > 1.0) ? v3scl(vned, 1.0 / sp)
                        : quat_rot_body2ref(me->s.att, v3(1, 0, 0));

    double wl = v3len(want);
    if (wl < 1e-9) { out->stick_pitch = 0.0; out->stick_roll = 0.0; return; }
    want = v3scl(want, 1.0 / wl);

    /* Angle still to turn through, and the direction to turn in. */
    double cosang = clampd(v3dot(fwd, want), -1.0, 1.0);
    double ang = acos(cosang);
    V3 perp = v3sub(want, v3scl(fwd, cosang));
    double pl = v3len(perp);

    if (pl < 1e-6) {
        /* Already pointing there, or exactly behind.  Exactly behind is not a
         * fixed point to sit at -- break the tie or it flies away forever. */
        out->stick_roll = 0.0;
        out->stick_pitch = (ang > 3.0) ? 0.35 : 0.0;
        return;
    }
    perp = v3scl(perp, 1.0 / pl);

    /* A REVERSAL IS FLOWN LEVEL.  Near 180 degrees the perpendicular direction
     * is ill-conditioned: `want` and `fwd` are nearly antiparallel, so almost
     * all of what is left after removing the parallel part is whatever small
     * vertical component `want` happened to carry -- and a quarter of a unit
     * of "descend" is enough to decide that the entire turn plane is vertical.
     * The aeroplane then does exactly what it was asked: rolls inverted and
     * pulls, which is a split-S, and from six kilometres it arrives at the
     * ground still perfectly on course for the point it was turning towards. */
    if (ang > 2.10) {
        V3 up = v3(0, 0, -1);
        V3 side = v3cross(fwd, up);
        double sl = v3len(side);
        if (sl > 1e-6) {
            side = v3scl(side, 1.0 / sl);
            if (v3dot(side, want) < 0.0) side = v3scl(side, -1.0);
            perp = side;
        }
    }

    /* Where the lift vector has to end up, in body axes.  Lift is along body
     * -z, so the roll error is the angle from -z to the desired direction in
     * the body y-z plane. */
    V3 pb = quat_rot_ref2body(me->s.att, perp);
    double phi_err = atan2(pb.y, -pb.z);

    /* Roll rate command.  Proportional, with a cap: a fighter that rolls at
     * full deflection to fix two degrees looks like a machine. */
    out->stick_roll = clampd(phi_err * 1.4, -1.0, 1.0);

    /* Pull only once the lift vector is roughly pointing the right way.  The
     * cosine gate is what turns "roll and pull" into a manoeuvre rather than
     * into a corkscrew. */
    double gate = cos(phi_err);
    if (gate < 0.0) gate = 0.0;
    gate = gate * gate;

    /* g required to close the angle in a reasonable time, from the turn rate
     * a given g produces: omega = g_lat * G0 / V. */
    double want_rate = clampd(ang * 1.1, 0.0, 4.0);          /* rad/s */
    double g_need = 1.0 + want_rate * fmax(sp, 60.0) / G0;
    double g_cmd = clampd(g_need, 1.0, max_g) * gate;
    if (g_cmd < 1.0) g_cmd = 1.0;

    /* The pitch axis is a g command: full aft is 9 g, neutral is 1 g. */
    out->stick_pitch = clampd((g_cmd - 1.0) / 8.0, 0.0, 1.0);
}

/* Will it hit the ground if it keeps doing this?  Checked against the terrain
 * height under the aircraft rather than a flat plane, and with enough lead
 * time to actually recover from a hard pull. */
static int ground_rush(const Aircraft *me, double ground_z, double *urgency)
{
    V3 vned = quat_rot_body2ref(me->s.att, me->s.vel);
    double sink = vned.z;                       /* positive is descending */
    double agl = me->agl;
    (void)ground_z;
    if (agl > 4000.0) { *urgency = 0.0; return 0; }

    /* A HARD FLOOR, below which any descent at all is a problem.  The
     * time-to-impact test alone is not enough: mushing down at fifteen metres
     * a second from eighty metres up gives five seconds, which the arithmetic
     * calls comfortable and which is in fact the last five seconds of the
     * flight.  Fighters are lost this way in a shallow descent nobody was
     * worried about, not in the steep dive everybody watches. */
    if (agl < 250.0 && sink > 0.5) { *urgency = 3.0; return 1; }
    if (sink <= 5.0) { *urgency = 0.0; return 0; }

    /* Otherwise: time to impact at the present rate, against the time a 7 g
     * pull needs to arrest the descent, with a generous margin -- the roll to
     * get the lift vector pointing up happens before any of the pull does. */
    double t_impact = agl / sink;
    double t_recover = sink / (7.0 * G0) + 1.8;
    if (t_impact > t_recover * 3.0) { *urgency = 0.0; return 0; }
    *urgency = clampd(t_recover * 3.0 / fmax(t_impact, 0.05), 0.0, 3.0);
    return 1;
}

void ai_update(AiPilot *a, const Aircraft *me, const Aircraft *foe, int foe_alive,
               double threat_range, V3 threat_pos,
               double ground_z, PilotInput *out, double dt)
{
    memset(out, 0, sizeof *out);
    out->gear_down = 0;
    out->throttle = 1.0;

    a->fire_cooldown -= dt;
    a->gun_burst -= dt;
    a->state_timer += dt;

    /* ---- what it has noticed.  Refreshed on a reaction timer, so a hard
     * reversal is not matched inside one physics step. */
    double react_period = 0.12 + 0.38 * (1.0 - a->skill);
    a->react += dt;
    if (foe_alive && a->react >= react_period) {
        a->react = 0.0;
        a->seen_pos = foe->s.pos;
        a->seen_vel = quat_rot_body2ref(foe->s.att, foe->s.vel);
        a->have_seen = 1;
    }
    if (!foe_alive) a->have_seen = 0;

    V3 vned = quat_rot_body2ref(me->s.att, me->s.vel);
    double sp = v3len(vned);

    /* ---- ground avoidance overrides everything.  Losing to the terrain while
     * winning the fight is the classic way an air combat AI embarrasses
     * itself, and no tactical consideration outranks it. */
    double urgency = 0.0;
    if (ground_rush(me, ground_z, &urgency)) {
        /* Straight up, wings level: the shortest way out of a dive. */
        V3 up = v3(vned.x, vned.y, -fabs(sp) * 0.9);
        steer(me, up, 8.0, out);
        out->throttle = 1.0;
        out->speedbrake = 0.0;
        a->gun_burst = 0.0;
        return;
    }

    /* ---- keep it inside the world.  Beyond the baked terrain there is
     * nothing to fight over and the fight simply leaves. */
    double from_home = sqrt(me->s.pos.x * me->s.pos.x + me->s.pos.y * me->s.pos.y);
    if (from_home > 20000.0) {
        /* A LEVEL turn back.  Writing the vertical component as a difference
         * between a wanted altitude and pos.z looks right and is a dive: NED z
         * is negative upward, so at 6 km "-600 - pos.z" is +5400, and the
         * aircraft obediently points at the ground.  The turn back needs no
         * vertical component at all beyond a gentle correction. */
        V3 back = v3(-me->s.pos.x, -me->s.pos.y, 0.0);
        double bl = v3len(back);
        if (bl > 1e-6) back = v3scl(back, 1.0 / bl);
        double alt_err = (-me->s.pos.z) - 4000.0;      /* metres above 4 km */
        back.z = clampd(alt_err * 0.00025, -0.12, 0.12); /* + is descend */
        steer(me, back, 6.0, out);
        out->throttle = 1.0;
        return;
    }

    if (!a->have_seen) {
        /* Nothing to fight: hold a level orbit and rebuild energy. */
        V3 want = v3(vned.x, vned.y, 0.0);
        steer(me, want, 3.0, out);
        out->throttle = 0.85;
        return;
    }

    V3 to_foe = v3sub(a->seen_pos, me->s.pos);
    double range = v3len(to_foe);

    /* ---- state selection */
    if (threat_range < 5000.0 && a->skill > 0.25) {
        a->state = AI_DEFEND;
        a->state_timer = 0.0;
    } else if (a->state == AI_DEFEND && threat_range > 6000.0) {
        a->state = AI_ENGAGE;
        a->state_timer = 0.0;
    } else if (a->state != AI_EXTEND && sp < ((a->role == AI_ROLE_ENERGY) ? 165.0 : 130.0)
               && me->agl > 1500.0) {
        /* Out of energy.  Trade height for speed rather than mush around at
         * the edge of the limiter, which is where a slow fighter dies. */
        a->state = AI_EXTEND;
        a->state_timer = 0.0;
    } else if (a->state == AI_EXTEND && (sp > 210.0 || a->state_timer > 14.0)) {
        a->state = AI_ENGAGE;
        a->state_timer = 0.0;
    }

    switch (a->state) {
    case AI_DEFEND: {
        /* Put the missile on the beam and go down.  Both halves matter: the
         * beam maximises the line-of-sight rate the missile has to null, and
         * descending puts it into thicker air where its own drag hurts it more
         * than the extra manoeuvre helps. */
        V3 to_msl = v3sub(threat_pos, me->s.pos);
        double ml = v3len(to_msl);
        if (ml > 1e-6) to_msl = v3scl(to_msl, 1.0 / ml);
        V3 up = v3(0, 0, -1);
        V3 beam = v3cross(to_msl, up);
        double bl = v3len(beam);
        if (bl < 1e-6) beam = v3(1, 0, 0); else beam = v3scl(beam, 1.0 / bl);
        /* Break the way that needs the least turn. */
        if (v3dot(beam, vned) < 0.0) beam = v3scl(beam, -1.0);
        beam.z += 0.45;                        /* descending */
        steer(me, beam, 9.0, out);
        out->throttle = 1.0;
        a->gun_burst = 0.0;
        break;
    }
    case AI_EXTEND: {
        /* Nose down and away, level off once the speed is back. */
        V3 away = v3sub(me->s.pos, a->seen_pos);
        away.z = 0.0;
        double l = v3len(away);
        if (l > 1e-6) away = v3scl(away, 1.0 / l); else away = v3(1, 0, 0);
        away.z = 0.35;
        steer(me, away, 5.0, out);
        out->throttle = 1.0;
        break;
    }
    case AI_ENGAGE:
    default: {
        /* Lead pursuit: aim at where the target will be when a shot would
         * arrive, not at where it is.  Against a turning target pure pursuit
         * always trails, and the whole fight is spent never quite arriving. */
        double lead_t = clampd(range / 900.0, 0.0, 2.5) * (0.35 + 0.65 * a->skill);
        V3 aim = v3add(a->seen_pos, v3scl(a->seen_vel, lead_t));

        /* ---- the wingman does not go for the throat.  It flies to a
         * BRACKET -- wide and abeam -- and only converts once it is inside a
         * couple of kilometres or its leader has your attention.  Two aircraft
         * both pointing at you is one fight twice; a bracket is a different
         * problem, because turning to defeat one of them presents your tail to
         * the other. */
        if (a->role == AI_ROLE_WINGMAN && range > 2200.0) {
            V3 los = v3scl(v3sub(a->seen_pos, me->s.pos), 1.0 / fmax(range, 1.0));
            V3 side = v3cross(los, v3(0, 0, -1));
            double sl = v3len(side);
            if (sl > 1e-6) {
                side = v3scl(side, a->bracket_side / sl);
                double wide = clampd(range * 0.55, 600.0, 3500.0);
                aim = v3add(aim, v3scl(side, wide));
                aim.z -= 400.0;                     /* and a little above */
            }
        }

        V3 want = v3sub(aim, me->s.pos);

        /* ---- the energy fighter takes the vertical.  When it is fast and
         * badly angled it trades that speed for height instead of hauling the
         * nose round at nine g and arriving slow -- which is the mistake the
         * aggressor makes on purpose. */
        if (a->role == AI_ROLE_ENERGY && sp > 220.0) {
            double wl0 = v3len(want);
            if (wl0 > 1e-6) {
                double off_frac = 1.0 - clampd(v3dot(v3scl(want, 1.0 / wl0),
                                                     v3scl(vned, 1.0 / fmax(sp, 1.0))),
                                               0.0, 1.0);
                want.z -= wl0 * 0.45 * off_frac;
            }
        }

        /* Do not fly through it.  Inside a few hundred metres, aiming at the
         * target is aiming at a collision, so the aim point is pulled out to
         * the side -- which is also how an overshoot gets turned into the next
         * turn instead of into a merge. */
        if (range < 500.0) {
            V3 side = v3cross(v3scl(want, 1.0 / fmax(range, 1.0)), v3(0, 0, -1));
            double sl = v3len(side);
            if (sl > 1e-6) want = v3add(want, v3scl(side, 260.0 / sl));
        }

        /* Aiming error, so it does not track perfectly. */
        double err = (1.0 - a->skill) * 0.10;
        want.x += (frand(&a->seed) - 0.5) * err * range;
        want.y += (frand(&a->seed) - 0.5) * err * range;
        want.z += (frand(&a->seed) - 0.5) * err * range * 0.5;

        /* The aggressor will pull to the limiter; the energy fighter keeps a
         * corner of its envelope in hand. */
        double role_g = (a->role == AI_ROLE_ENERGY) ? 6.8
                      : (a->role == AI_ROLE_WINGMAN) ? 7.5 : 8.5;
        steer(me, want, role_g, out);

        /* Energy: back off the burner when fast and already turning hard, so
         * it stays in the corner of its own envelope rather than accelerating
         * out of it. */
        out->throttle = (sp > 280.0 && out->stick_pitch > 0.5) ? 0.80 : 1.0;

        /* ---- shooting.  The arena decides whether the shot is legal; this
         * only decides whether it wants to take it. */
        V3 nose = quat_rot_body2ref(me->s.att, v3(1, 0, 0));
        double off = 90.0;
        if (range > 1e-6)
            off = acos(clampd(v3dot(nose, v3scl(to_foe, 1.0 / range)), -1.0, 1.0))
                * RAD_TO_DEG;

        double off_gate = (a->role == AI_ROLE_ENERGY) ? 14.0
                        : (a->role == AI_ROLE_WINGMAN) ? 30.0 : 24.0;
        if (a->fire_cooldown <= 0.0 && range > 900.0 && range < 7000.0
            && off < off_gate * (0.5 + 0.5 * a->skill)) {
            a->fire_cooldown = -1.0;           /* the arena will see this */
        }
        /* Guns: close, on the nose, and only in bursts. */
        /* Only the aggressor really wants a guns fight. */
        double gun_rng = (a->role == AI_ROLE_AGGRESSOR) ? 1100.0 : 750.0;
        double gun_wait = (a->role == AI_ROLE_AGGRESSOR) ? -0.4 : -1.1;
        if (range < gun_rng && off < 2.5 && a->gun_burst <= gun_wait)
            a->gun_burst = 0.35 + 0.45 * a->skill;
        break;
    }
    }

    if (out->throttle < 0.0) out->throttle = 0.0;
    if (out->throttle > 1.0) out->throttle = 1.0;
}

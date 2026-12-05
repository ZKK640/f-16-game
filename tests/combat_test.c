/* Numerical regression suite for the weapons and the opposing pilot.
 *
 * Same reasoning as flight_test: everything in here exists because the
 * corresponding bug is INVISIBLE in the running simulator.  A guidance law
 * with a sign error still produces a missile that flies, trails smoke and
 * detonates on a timer.  A seeker with no gimbal limit still looks exactly
 * like a seeker.  An AI that quietly ignores its own energy still flies
 * around.  None of it shows up in a screenshot; all of it shows up here.
 */
#include "combat/weapon.h"
#include "combat/ai.h"
#include "combat/combat.h"
#include "physics/flightmodel.h"
#include "physics/trim.h"
#include "world/heightfield.h"
#include "core/config.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

static int g_pass = 0, g_fail = 0;
static const char *g_group = "";

static void group(const char *n) { g_group = n; printf("\n== %s\n", n); }

static void ok(int cond, const char *what)
{
    if (cond) { g_pass++; printf("  ok   %s\n", what); }
    else      { g_fail++; printf("  FAIL %s   [%s]\n", what, g_group); }
}

static void near(double got, double want, double tol, const char *what)
{
    int c = fabs(got - want) <= tol;
    if (c) { g_pass++; printf("  ok   %-52s %12.5g\n", what, got); }
    else   { g_fail++; printf("  FAIL %-52s %12.5g (want %.5g +- %.3g)\n",
                             what, got, want, tol); }
}

static void range_(double got, double lo, double hi, const char *what)
{
    int c = got >= lo && got <= hi;
    if (c) { g_pass++; printf("  ok   %-52s %12.5g\n", what, got); }
    else   { g_fail++; printf("  FAIL %-52s %12.5g (want %.4g..%.4g)\n",
                             what, got, lo, hi); }
}

#define DT (1.0 / 120.0)

/* --------------------------------------------------------- shot geometry */

/* Fly one missile against a target moving in a straight line.  Returns the
 * closest approach; `hit` says whether the fuze went off. */
static double shoot(V3 shooter, V3 shooter_vel, Quat att,
                    V3 tgt, V3 tgt_vel, double max_t, int *hit, double *tof,
                    double *end_speed)
{
    Missile m;
    missile_launch(&m, shooter, shooter_vel, att, 0, -1);
    double t = 0.0;
    while (m.live && t < max_t) {
        tgt = v3add(tgt, v3scl(tgt_vel, DT));
        missile_update(&m, tgt, tgt_vel, 1, 1e6, DT);
        t += DT;
    }
    if (hit) *hit = m.hit;
    if (tof) *tof = t;
    if (end_speed) *end_speed = v3len(m.vel);
    return m.miss_dist;
}

static void test_seeker(void)
{
    group("seeker and launch envelope");

    Quat north = quat_from_euler(0, 0, 0);       /* nose along +x */
    V3 me = v3(0, 0, -3000);
    double r, off;

    ok(missile_can_lock(me, north, v3(3000, 0, -3000), &r, &off),
       "locks a target on the nose at 3 km");
    near(off, 0.0, 0.5, "off-boresight dead ahead, deg");

    /* Just inside and just outside the gimbal.  The limit is what a defensive
     * turn is trying to exploit, so it has to actually exist. */
    double a = 40.0 * DEG_TO_RAD;
    ok(missile_can_lock(me, north, v3(3000*cos(a), 3000*sin(a), -3000), &r, &off),
       "locks 40 deg off boresight");
    a = 55.0 * DEG_TO_RAD;
    ok(!missile_can_lock(me, north, v3(3000*cos(a), 3000*sin(a), -3000), &r, &off),
       "will not lock 55 deg off boresight");
    ok(!missile_can_lock(me, north, v3(-3000, 0, -3000), &r, &off),
       "will not lock behind");

    ok(!missile_can_lock(me, north, v3(120, 0, -3000), &r, &off),
       "refuses a shot inside minimum range");
    ok(!missile_can_lock(me, north, v3(25000, 0, -3000), &r, &off),
       "refuses a shot beyond maximum range");
}

static void test_intercept(void)
{
    group("missile intercept");

    Quat north = quat_from_euler(0, 0, 0);
    int hit; double tof, vend;

    /* Tail chase, well inside the envelope.  If this misses, nothing else in
     * the file matters. */
    double miss = shoot(v3(0,0,-4000), v3(250,0,0), north,
                        v3(3000,0,-4000), v3(230,0,0), 30.0, &hit, &tof, &vend);
    ok(hit, "hits a non-manoeuvring target 3 km ahead");
    range_(miss, 0.0, MSL_FUZE_M, "miss distance, m");
    range_(tof, 2.0, 14.0, "time of flight, s");

    /* Head-on.  The closing speed is nearly double, so the geometry is
     * completely different and a law that only works in a tail chase fails
     * here. */
    miss = shoot(v3(0,0,-4000), v3(250,0,0), north,
                 v3(7000,0,-4000), v3(-250,0,0), 30.0, &hit, &tof, NULL);
    ok(hit, "hits head-on at 7 km");
    range_(tof, 2.0, 12.0, "head-on time of flight, s");

    /* Crossing.  Pure pursuit trails a crosser badly; proportional navigation
     * leads it.  This is the case that tells the two apart. */
    miss = shoot(v3(0,0,-4000), v3(250,0,0), north,
                 v3(4000,0,-4000), v3(0,280,0), 30.0, &hit, &tof, NULL);
    ok(hit, "hits a target crossing at 280 m/s");

    /* Descending shot at a lower target: the vertical plane has to work too. */
    miss = shoot(v3(0,0,-6000), v3(250,0,0),
                 quat_from_euler(0, -8.0*DEG_TO_RAD, 0),
                 v3(4000,0,-4500), v3(240,0,0), 30.0, &hit, NULL, NULL);
    ok(hit, "hits a target 1.5 km below");
}

static void test_energy(void)
{
    group("missile energy and its limits");

    Quat north = quat_from_euler(0, 0, 0);
    Missile m;
    missile_launch(&m, v3(0,0,-4000), v3(250,0,0), north, 0, -1);

    /* Boost, then coast.  A missile that never slows down has no envelope at
     * all, and every shot becomes a hit. */
    V3 tgt = v3(40000, 0, -4000), tv = v3(0,0,0);
    double v_at_burnout = 0.0, v_at_20s = 0.0;
    double t = 0.0;
    while (m.live && t < 20.0) {
        missile_update(&m, tgt, tv, 1, 1e6, DT);
        t += DT;
        if (fabs(t - MSL_BURN) < DT * 0.5) v_at_burnout = v3len(m.vel);
    }
    v_at_20s = v3len(m.vel);
    range_(v_at_burnout, 550.0, 800.0, "speed at burnout, m/s");
    ok(v_at_20s < v_at_burnout * 0.75, "has bled most of it 15 s later");

    /* Manoeuvre costs energy, and it is the induced term that does it.
     * Compared at a FIXED TIME, not at intercept: a turning shot often
     * intercepts sooner and therefore has had less time to bleed, so
     * comparing terminal speeds measures the geometry rather than the drag. */
    double v_straight = 0.0, v_turning = 0.0;
    for (int k = 0; k < 2; ++k) {
        Missile mm;
        missile_launch(&mm, v3(0,0,-4000), v3(250,0,0), north, 0, -1);
        V3 tp = v3(12000, 0, -4000);
        V3 tv = k ? v3(0, 400, 0) : v3(400, 0, 0);
        double tt = 0.0;
        while (mm.live && tt < 6.0) {
            tp = v3add(tp, v3scl(tv, DT));
            missile_update(&mm, tp, tv, 1, 1e6, DT);
            tt += DT;
        }
        if (k) v_turning = v3len(mm.vel); else v_straight = v3len(mm.vel);
    }
    ok(v_turning < v_straight,
       "six seconds of turning costs energy a straight run keeps");
    printf("       (straight %.0f m/s, turning %.0f m/s)\n", v_straight, v_turning);

    /* Altitude, in the ENDGAME.  Deliberately a SHORT shot at a hard crosser:
     * over a long shot the dominant effect of thin air is less drag, so a
     * high-altitude missile actually reaches further, and the manoeuvre limit
     * is buried under it.  Close in, energy is not the question and the only
     * thing that matters is how many g the fins can produce. */
    double miss_low  = shoot(v3(0,0,-1500), v3(250,0,0), north,
                             v3(2500,0,-1500), v3(0,400,0), 20.0, NULL, NULL, NULL);
    double miss_high = shoot(v3(0,0,-15000), v3(250,0,0), north,
                             v3(2500,0,-15000), v3(0,400,0), 20.0, NULL, NULL, NULL);
    ok(miss_high > miss_low,
       "the endgame turn is harder at 15 km than at 1.5 km");
    printf("       (low %.1f m, high %.1f m)\n", miss_low, miss_high);
}

static void test_defence(void)
{
    group("a missile can be defeated");

    Quat north = quat_from_euler(0, 0, 0);

    /* Long shot at a target that turns away and runs.  A missile that always
     * hits is not a weapon, it is a cutscene, and it makes the whole fight
     * pointless. */
    Missile m;
    missile_launch(&m, v3(0,0,-6000), v3(260,0,0), north, 0, -1);
    V3 tgt = v3(15000, 0, -6000);
    double t = 0.0;
    while (m.live && t < 60.0) {
        /* Beam then extend, descending -- the standard defence. */
        double ang = (t < 6.0) ? (t / 6.0) * 1.9 : 1.9;
        V3 tv = v3(cos(ang) * 300.0, sin(ang) * 300.0, 40.0);
        tgt = v3add(tgt, v3scl(tv, DT));
        missile_update(&m, tgt, tv, 1, 1e6, DT);
        t += DT;
    }
    ok(!m.hit, "a long shot defended in time is defeated");
    ok(m.miss_dist > MSL_FUZE_M, "and misses by more than the fuze radius");

    /* The same defence from close in should NOT work: inside the envelope the
     * missile still has the energy to finish the turn. */
    int hit;
    double miss = shoot(v3(0,0,-6000), v3(260,0,0), north,
                        v3(1800,0,-6000), v3(0,300,0), 30.0, &hit, NULL, NULL);
    ok(hit, "the same defence fails against a shot from 1.8 km");
    (void)miss;
}

/* -------------------------------------------------------------------- gun */

static void test_gun(void)
{
    group("gun ballistics");

    Quat north = quat_from_euler(0, 0, 0);
    Bullet b;
    unsigned seed = 1;
    bullet_fire(&b, v3(0,0,-3000), v3(250,0,0), north, 0.0, &seed, -1);
    near(v3len(b.vel), GUN_MUZZLE_MS + 250.0, 1.0, "muzzle speed plus own, m/s");

    /* One kilometre out: how much it has slowed and how far it has fallen.
     * Both are why gunnery is a lead problem. */
    double drop = 0.0, t_1km = 0.0, v_1km = 0.0;
    while (b.live) {
        bullet_update(&b, 1e6, DT);
        if (b.pos.x >= 1000.0) { drop = b.pos.z + 3000.0; t_1km = b.t; v_1km = v3len(b.vel); break; }
    }
    range_(t_1km, 0.6, 1.1, "time of flight to 1 km, s");
    range_(v_1km, 600.0, 1000.0, "speed at 1 km, m/s");
    range_(drop, 1.5, 8.0, "drop at 1 km, m");

    /* Time of flight is capped, so rounds do not accumulate forever. */
    bullet_fire(&b, v3(0,0,-3000), v3(0,0,0), north, 0.0, &seed, -1);
    double t = 0.0;
    while (b.live && t < 10.0) { bullet_update(&b, 1e6, DT); t += DT; }
    range_(t, 0.0, GUN_TOF_MAX + 0.05, "rounds expire, s");

    /* Dispersion exists and is small.  A gun with none is a laser. */
    double spread_max = 0.0;
    for (int i = 0; i < 200; ++i) {
        Bullet r;
        bullet_fire(&r, v3(0,0,-3000), v3(0,0,0), north, 0.004, &seed, -1);
        V3 d = v3scl(r.vel, 1.0 / v3len(r.vel));
        double off = sqrt(d.y*d.y + d.z*d.z);
        if (off > spread_max) spread_max = off;
    }
    range_(spread_max * 1000.0, 1.0, 12.0, "dispersion half-cone, milliradians");
}

static void test_swept_hit(void)
{
    group("swept hit testing");

    /* The reason this exists: at 120 Hz a round moves eight metres a step and
     * an aircraft is seven across, so testing only the end points lets rounds
     * pass clean through.  The segment test is what makes a hit a hit. */
    V3 a = v3(0, 0, 0), b = v3(16, 0, 0);
    double t;
    near(seg_point_dist(a, b, v3(8, 0, 0), &t), 0.0, 1e-9,
         "a point on the segment is at zero distance");
    near(t, 0.5, 1e-9, "and halfway along it");
    near(seg_point_dist(a, b, v3(8, 3, 0), NULL), 3.0, 1e-9,
         "offset from the middle of the segment");
    /* End-point-only testing would report 8.5 m here and miss. */
    near(seg_point_dist(a, b, v3(8, 3, 0), NULL), 3.0, 1e-9,
         "which end-point testing would have called a miss");
    near(seg_point_dist(a, b, v3(-5, 0, 0), NULL), 5.0, 1e-9,
         "clamps behind the start");
    near(seg_point_dist(a, b, v3(21, 0, 0), NULL), 5.0, 1e-9,
         "clamps beyond the end");
}

/* --------------------------------------------------------------------- AI */

static void setup_ai_jet(Aircraft *ac, double alt, double v, double yaw)
{
    TrimResult t;
    trim_level(ac, alt, v, &t);
    ac->s.att = quat_from_euler(0.0, t.alpha_deg * DEG_TO_RAD, yaw);
    turb_init(&ac->turb, 7u, TURB_OFF);
}

static void test_ai_ground(void)
{
    group("the AI does not fly into the ground");

    /* Pointed down, low, fast, with a target below it -- the exact set-up that
     * makes an air combat AI chase a bandit into the terrain. */
    Aircraft me;  aircraft_init(&me);
    Aircraft foe; aircraft_init(&foe);
    setup_ai_jet(&me, 1200.0, 250.0, 0.0);
    me.s.att = quat_from_euler(0.0, -35.0 * DEG_TO_RAD, 0.0);
    setup_ai_jet(&foe, 200.0, 240.0, 0.0);
    foe.s.pos = v3(2500, 0, -200);

    AiPilot ai; ai_init(&ai, 0.8, AI_ROLE_AGGRESSOR, 11u);
    PilotInput in;
    double min_agl = 1e9;
    for (int i = 0; i < 120 * 40; ++i) {
        me.ground_z = -hf_height((float)me.s.pos.x, (float)me.s.pos.y);
        ai_update(&ai, &me, &foe, 1, 1e9, v3(0,0,0), me.ground_z, &in, DT);
        aircraft_update(&me, &in, DT);
        /* The bandit it is chasing just flies straight and level. */
        foe.ground_z = -hf_height((float)foe.s.pos.x, (float)foe.s.pos.y);
        PilotInput fi; memset(&fi, 0, sizeof fi); fi.throttle = 0.6;
        aircraft_update(&foe, &fi, DT);
        if (me.agl < min_agl) min_agl = me.agl;
        if (me.crashed != CRASH_NONE) break;
    }
    ok(me.crashed == CRASH_NONE, "survives 40 s of a low chase");
    ok(min_agl > 20.0, "keeps some height in hand");
    printf("       (lowest %.0f m, ended at %.0f m)\n", min_agl, me.alt);
}

static void test_ai_pursuit(void)
{
    group("the AI can convert to a firing position");

    Aircraft me;  aircraft_init(&me);
    Aircraft foe; aircraft_init(&foe);
    /* Neutral: abeam, co-altitude, both fast. */
    setup_ai_jet(&me, 5000.0, 250.0, 0.0);
    setup_ai_jet(&foe, 5000.0, 250.0, 0.0);
    foe.s.pos = v3(0, 6000, -5000);

    AiPilot ai; ai_init(&ai, 1.0, AI_ROLE_AGGRESSOR, 3u);
    PilotInput in;
    double best_off = 180.0, best_range = 1e9;
    int got_shot = 0;
    for (int i = 0; i < 120 * 90; ++i) {
        me.ground_z = -hf_height((float)me.s.pos.x, (float)me.s.pos.y);
        ai_update(&ai, &me, &foe, 1, 1e9, v3(0,0,0), me.ground_z, &in, DT);
        aircraft_update(&me, &in, DT);

        foe.ground_z = -hf_height((float)foe.s.pos.x, (float)foe.s.pos.y);
        PilotInput fi; memset(&fi, 0, sizeof fi); fi.throttle = 0.7;
        aircraft_update(&foe, &fi, DT);

        V3 los = v3sub(foe.s.pos, me.s.pos);
        double r = v3len(los);
        V3 nose = quat_rot_body2ref(me.s.att, v3(1,0,0));
        double off = acos(fmax(-1.0, fmin(1.0, v3dot(nose, v3scl(los, 1.0/r)))))
                   * RAD_TO_DEG;
        if (off < best_off) best_off = off;
        if (r < best_range) best_range = r;
        double rr, oo;
        if (missile_can_lock(me.s.pos, me.s.att, foe.s.pos, &rr, &oo)) got_shot = 1;
        if (me.crashed != CRASH_NONE) break;
    }
    ok(me.crashed == CRASH_NONE, "survives the engagement");
    ok(got_shot, "achieves a valid missile shot within 90 s");
    range_(best_off, 0.0, 25.0, "best tracking angle achieved, deg");
    printf("       (closest %.0f m)\n", best_range);
}

static void test_ai_stays_home(void)
{
    group("the AI stays in the world");

    Aircraft me;  aircraft_init(&me);
    Aircraft foe; aircraft_init(&foe);
    setup_ai_jet(&me, 6000.0, 260.0, 0.0);
    me.s.pos = v3(22000, 0, -6000);
    setup_ai_jet(&foe, 6000.0, 260.0, 0.0);
    foe.s.pos = v3(40000, 0, -6000);      /* bait, well outside the map */

    AiPilot ai; ai_init(&ai, 0.9, AI_ROLE_AGGRESSOR, 5u);
    PilotInput in;
    double far_max = 0.0;
    for (int i = 0; i < 120 * 70; ++i) {
        me.ground_z = -hf_height((float)me.s.pos.x, (float)me.s.pos.y);
        ai_update(&ai, &me, &foe, 1, 1e9, v3(0,0,0), me.ground_z, &in, DT);
        aircraft_update(&me, &in, DT);
        double d = sqrt(me.s.pos.x*me.s.pos.x + me.s.pos.y*me.s.pos.y);
        if (d > far_max) far_max = d;
        if (me.crashed != CRASH_NONE) break;
    }
    ok(me.crashed == CRASH_NONE, "survives");
    range_(far_max, 0.0, 30000.0, "furthest it strays from the field, m");
}

/* ------------------------------------------------------------------ arena */

static void test_arena(void)
{
    group("the arena");

    Aircraft player; aircraft_init(&player);
    setup_ai_jet(&player, 5000.0, 250.0, 0.0);

    Combat c;
    combat_init(&c);
    combat_start(&c, &player, 1, 0.8, SETUP_NEUTRAL);
    ok(c.nbandit == 1, "one bandit spawned");
    ok(combat_bandit_alive(&c, 0), "and it is alive");
    near(c.player_hp, HP_FULL, 1e-9, "player starts undamaged");
    ok(c.player_missiles == PLAYER_MISSILES, "with a full missile load");

    /* The merge is neutral: it starts ahead, not behind. */
    V3 rel = v3sub(c.bandit[0].ac.s.pos, player.s.pos);
    V3 nose = quat_rot_body2ref(player.s.att, v3(1,0,0));
    ok(v3dot(rel, nose) > 0.0, "the bandit starts in front of the player");
    range_(v3len(rel), 6000.0, 10000.0, "merge separation, m");

    /* Damage arithmetic is shared: a missile kills outright, the gun takes a
     * burst.  Both sides go through the same function, which is the point. */
    ok(HP_MISSILE >= HP_FULL, "one missile is lethal");
    range_(HP_FULL / HP_ROUND, 8.0, 20.0, "cannon rounds needed for a kill");

    /* Run the arena for a while with the player flying straight: the AI should
     * engage, and nothing should blow up or go non-finite. */
    PilotInput pin; memset(&pin, 0, sizeof pin);
    pin.throttle = 0.8;
    int shots = 0;
    for (int i = 0; i < 120 * 60; ++i) {
        player.ground_z = -hf_height((float)player.s.pos.x, (float)player.s.pos.y);
        aircraft_update(&player, &pin, DT);
        combat_step(&c, &player, DT);
        for (int k = 0; k < MAX_MISSILES; ++k) if (c.missile[k].live) shots = 1;
        if (!isfinite(player.s.pos.x) || !isfinite(c.bandit[0].ac.s.pos.x)) break;
    }
    ok(isfinite(player.s.pos.x) && isfinite(player.s.pos.z), "player state finite");
    ok(isfinite(c.bandit[0].ac.s.pos.x), "bandit state finite");
    ok(shots || c.player_hp < HP_FULL || player.crashed != CRASH_NONE,
       "the AI actually prosecuted the attack");
    printf("       (player hp %.0f, bandit hp %.0f, kills %d)\n",
           c.player_hp, c.bandit[0].hp, c.kills);
}

/* ------------------------------------------------------------- gravity bias */

static void test_gravity_bias(void)
{
    group("gravity bias");

    /* A long co-altitude shot.  Proportional navigation says nothing about
     * gravity, so an autopilot that commands only the PN solution flies it one
     * g low the entire way: the trajectory sags, arrives low, and if the
     * seeker ever breaks lock the missile is already pointed at the ground.
     * The observable is simple -- the missile should stay near the altitude it
     * was launched at while the target does. */
    Quat north = quat_from_euler(0, 0, 0);
    Missile m;
    missile_launch(&m, v3(0, 0, -4000), v3(250, 0, 0), north, 0, -1);
    V3 tgt = v3(9000, 0, -4000), tv = v3(240, 0, 0);
    double worst = 0.0, t = 0.0;
    while (m.live && t < 12.0) {
        tgt = v3add(tgt, v3scl(tv, DT));
        missile_update(&m, tgt, tv, 1, 1e6, DT);
        double sag = (-4000.0) - m.pos.z;      /* positive = below launch */
        if (sag > worst) worst = sag;
        t += DT;
    }
    range_(worst, -50.0, 60.0, "worst sag below the launch altitude, m");

    /* And with the target gone it should not immediately dive: it goes
     * ballistic, which is a parabola, not a bee-line for the dirt. */
    Missile b;
    missile_launch(&b, v3(0, 0, -4000), v3(250, 0, 0), north, 0, -1);
    for (int i = 0; i < 120 * 3; ++i) missile_update(&b, v3(0,0,0), v3(0,0,0), 0, 1e6, DT);
    range_(-b.pos.z, 3900.0, 4010.0, "ballistic altitude after 3 s, m");
}

/* ----------------------------------------------------------------- flares */

/* Fly a shot against a target that may flare and may break, and report whether
 * the missile was decoyed.  Runs through the real arena so the seduction model
 * under test is the one the simulator uses. */
static int flare_trial(int do_flare, int do_break, int tail_aspect, unsigned seed)
{
    Aircraft player; aircraft_init(&player);
    TrimResult t;
    trim_level(&player, 5000.0, 260.0, &t);
    player.s.att = quat_from_euler(0.0, t.alpha_deg * DEG_TO_RAD, 0.0);
    turb_init(&player.turb, 3u, TURB_OFF);

    Combat c; combat_init(&c);
    c.seed = seed;
    c.nbandit = 0;
    c.active = 1;

    /* One missile, launched at the player from the chosen aspect. */
    V3 from = tail_aspect ? v3(-4000.0, 0.0, -5000.0) : v3(4000.0, 0.0, -5000.0);
    Quat att = quat_from_euler(0, 0, tail_aspect ? 0.0 : 3.14159265358979);
    missile_launch(&c.missile[0], from, v3(260.0 * (tail_aspect ? 1 : -1), 0, 0),
                   att, PLAYER_INDEX, 0);

    PilotInput in; memset(&in, 0, sizeof in);
    in.throttle = 1.0;
    for (int i = 0; i < 120 * 25; ++i) {
        in.stick_roll  = do_break ? 0.9 : 0.0;
        in.stick_pitch = do_break ? 0.75 : 0.0;
        c.player_wants_flare = do_flare;
        player.ground_z = -hf_height((float)player.s.pos.x, (float)player.s.pos.y);
        aircraft_update(&player, &in, DT);
        combat_step(&c, &player, DT);
        if (!c.missile[0].live) break;
        if (player.crashed != CRASH_NONE) break;
    }
    return c.missile[0].decoy >= 0;
}

static void test_flares(void)
{
    group("flares");

    /* Physics first: a flare has to LEAVE.  One that stays with the aeroplane
     * is in the same place as the target and decides nothing. */
    Flare f;
    unsigned seed = 5;
    Quat north = quat_from_euler(0, 0, 0);
    V3 ac_pos = v3(0, 0, -5000), ac_vel = v3(260, 0, 0);
    flare_drop(&f, ac_pos, ac_vel, north, &seed, -1);
    for (int i = 0; i < 120 * 2; ++i) {
        flare_update(&f, 1e6, DT);
        ac_pos = v3add(ac_pos, v3scl(ac_vel, DT));
    }
    double sep = v3len(v3sub(f.pos, ac_pos));
    range_(sep, 120.0, 600.0, "separation from the aircraft after 2 s, m");
    ok(f.pos.z > -5000.0, "and it has fallen below it");
    ok(f.live, "still burning at 2 s");
    for (int i = 0; i < 120 * 4; ++i) flare_update(&f, 1e6, DT);
    ok(!f.live, "burnt out by 6 s");

    /* Then the tactic.  Twenty trials of each so a single roll of the dice is
     * not what the assertion rests on. */
    int n_none = 0, n_flare = 0, n_both = 0, n_tail = 0;
    for (int k = 0; k < 20; ++k) {
        unsigned s = 1000u + (unsigned)k * 7919u;
        n_none  += flare_trial(0, 1, 0, s);
        n_flare += flare_trial(1, 0, 0, s);
        n_both  += flare_trial(1, 1, 0, s);
        /* Aspect is compared WITHOUT a break, deliberately.  Break in a tail
         * chase and it stops being a tail chase within a couple of seconds --
         * which is exactly why one breaks -- so a comparison that lets both
         * cases manoeuvre measures the turn, not the aspect. */
        n_tail  += flare_trial(1, 0, 1, s);
    }
    printf("       (no flares %d/20, flares only %d/20, flare+break %d/20,"
           " flares from astern %d/20)\n", n_none, n_flare, n_both, n_tail);
    ok(n_none == 0, "no flares, no seduction");
    ok(n_both > n_flare,
       "flare AND break beats flaring while flying straight");
    ok(n_both >= 8, "flare and break defeats a good share of shots");
    ok(n_both <= 19, "but never all of them");
    ok(n_tail < n_flare,
       "and a flare from directly astern is outshone by the tailpipe");
}

/* ------------------------------------------------------- launch envelope */

static void test_dlz(void)
{
    group("dynamic launch zone");

    Quat north = quat_from_euler(0, 0, 0);
    V3 me = v3(0, 0, -5000), mv = v3(260, 0, 0);
    Dlz head, tail, beam;
    missile_dlz(me, mv, north, v3(4000, 0, -5000), v3(-260, 0, 0), &head);
    missile_dlz(me, mv, north, v3(4000, 0, -5000), v3( 260, 0, 0), &tail);
    missile_dlz(me, mv, north, v3(4000, 0, -5000), v3( 0, 260, 0), &beam);
    printf("       (head-on %.1f/%.1f km, beam %.1f/%.1f, tail %.1f/%.1f"
           "  [Rmax/Rne])\n",
           head.rmax/1000, head.rne/1000, beam.rmax/1000, beam.rne/1000,
           tail.rmax/1000, tail.rne/1000);

    /* The single most important property: aspect decides the envelope.  A
     * launch zone that does not move with the geometry is a constant dressed
     * up as an instrument. */
    ok(head.rmax > tail.rmax * 2.0,
       "head-on Rmax is far larger than the tail chase figure");
    ok(beam.rmax > tail.rmax, "and the beam sits between them");
    ok(head.rne < head.rmax,
       "the no-escape range is well inside Rmax head-on");
    /* Against a target already running away there is nothing left to escape
     * with, so the two collapse together. */
    near(tail.rne, tail.rmax, 1.0,
         "in a tail chase Rne and Rmax are the same thing");
    ok(head.rmax <= 18000.0 + 1.0,
       "never advertises a range the seeker will not lock at");
    range_(head.rmin, 300.0, 900.0, "Rmin head-on, m");

    /* And it has to be TRUE.  A shot inside the no-escape range must arrive
     * even though the target turns and runs the moment it sees the motor. */
    {
        Missile m;
        double r = head.rne * 0.75;
        V3 tp = v3(r, 0, -5000);
        V3 tv = v3(-260, 0, 0);
        missile_launch(&m, me, mv, north, 0, -1);
        double t = 0.0, sp = 260.0;
        V3 away = v3(1, 0, 0);
        while (m.live && t < 30.0) {
            double k = t / 3.0; if (k > 1.0) k = 1.0;
            V3 wantv = v3add(v3scl(v3scl(tv, 1.0/v3len(tv)), 1.0-k), v3scl(away, k));
            V3 vv = v3scl(wantv, sp / v3len(wantv));
            tp = v3add(tp, v3scl(vv, DT));
            missile_update(&m, tp, vv, 1, 1e6, DT);
            t += DT;
        }
        ok(m.hit, "a shot inside Rne catches a target that runs");
    }
    /* And a shot beyond Rmax must not arrive even against a target that does
     * nothing at all -- otherwise the top of the scale means nothing. */
    {
        int hit;
        shoot(me, mv, north, v3(head.rmax * 1.35, 0, -5000), v3(-260,0,0),
              35.0, &hit, NULL, NULL);
        ok(!hit, "a shot well beyond Rmax does not arrive");
    }
}

/* ------------------------------------------------------------------ roles */

/* Fly one role against a non-manoeuvring target and report what it did.
 *
 * Measured over the APPROACH, not at the end.  Given seventy seconds against a
 * target that flies straight, every role eventually converts to the same tail
 * chase at the same speed -- so an endpoint measurement says all three are the
 * same pilot, which is exactly backwards.  What separates them is how they get
 * there: the floor the energy fighter refuses to go below, and where the
 * wingman points while the leader is doing the work. */
static void role_trial(AiRole role, double *min_speed, double *mean_off,
                       double *gun_time)
{
    Aircraft me;  aircraft_init(&me);
    Aircraft foe; aircraft_init(&foe);
    setup_ai_jet(&me, 5000.0, 250.0, 0.0);
    setup_ai_jet(&foe, 5000.0, 250.0, 0.0);
    foe.s.pos = v3(0, 5000, -5000);

    AiPilot ai; ai_init(&ai, 0.9, role, 17u);
    PilotInput in;
    double vmin = 1e9, offsum = 0.0, guns = 0.0;
    int offn = 0;
    for (int i = 0; i < 120 * 70; ++i) {
        me.ground_z = -hf_height((float)me.s.pos.x, (float)me.s.pos.y);
        ai_update(&ai, &me, &foe, 1, 1e9, v3(0,0,0), me.ground_z, &in, DT);
        aircraft_update(&me, &in, DT);
        foe.ground_z = -hf_height((float)foe.s.pos.x, (float)foe.s.pos.y);
        PilotInput fi; memset(&fi, 0, sizeof fi); fi.throttle = 0.7;
        aircraft_update(&foe, &fi, DT);

        if (me.vtrue < vmin) vmin = me.vtrue;
        if (ai_wants_gun(&ai)) guns += DT;
        /* Where it is pointing during the run-in. */
        if (i < 120 * 20) {
            V3 los = v3sub(foe.s.pos, me.s.pos);
            double r = v3len(los);
            V3 nose = quat_rot_body2ref(me.s.att, v3(1,0,0));
            offsum += acos(fmax(-1.0, fmin(1.0, v3dot(nose, v3scl(los, 1.0/r)))))
                    * RAD_TO_DEG;
            offn++;
        }
        if (me.crashed != CRASH_NONE) break;
    }
    *min_speed = vmin;
    *mean_off = offn ? offsum / offn : 0.0;
    *gun_time = guns;
}

static void test_roles(void)
{
    group("bandit roles");

    double v_agg, v_ene, v_win, o_agg, o_ene, o_win, g_agg, g_ene, g_win;
    role_trial(AI_ROLE_AGGRESSOR, &v_agg, &o_agg, &g_agg);
    role_trial(AI_ROLE_ENERGY,    &v_ene, &o_ene, &g_ene);
    role_trial(AI_ROLE_WINGMAN,   &v_win, &o_win, &g_win);
    printf("       (slowest / mean angle-off over the run-in / trigger time)\n"
           "       aggressor %.0f m/s  %.0f deg  %.1f s\n"
           "       energy    %.0f m/s  %.0f deg  %.1f s\n"
           "       wingman   %.0f m/s  %.0f deg  %.1f s\n",
           v_agg, o_agg, g_agg, v_ene, o_ene, g_ene, v_win, o_win, g_win);

    /* They have to be three pilots, not one pilot with three labels. */
    ok(v_ene > v_agg,
       "the energy fighter never gets as slow as the aggressor does");
    ok(g_agg > g_ene, "and the aggressor spends far more time on the trigger");
    ok(o_win > o_agg,
       "the wingman spends the run-in pointed somewhere other than at you");
    ok(v_agg > 80.0 && v_ene > 80.0 && v_win > 80.0,
       "none of them fly themselves to a standstill");
}

int main(void)
{
    printf("AFTERBURNER combat regression\n");
    test_seeker();
    test_intercept();
    test_energy();
    test_defence();
    test_gravity_bias();
    test_flares();
    test_dlz();
    test_roles();
    test_gun();
    test_swept_hit();
    test_ai_ground();
    test_ai_pursuit();
    test_ai_stays_home();
    test_arena();

    printf("\n---------------------------------------------\n");
    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

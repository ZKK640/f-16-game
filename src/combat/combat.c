#include "combat/combat.h"
#include "world/heightfield.h"
#include "core/config.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* How long the seeker needs to settle before it will take a hand-off. */
#define LOCK_SETTLE_S 0.7

static double clampd(double v, double lo, double hi)
{ return v < lo ? lo : (v > hi ? hi : v); }

void combat_init(Combat *c)
{
    memset(c, 0, sizeof *c);
    c->target = -1;
    c->designated = -1;
    c->threat_range = 1e9;
    c->seed = 0xC0FFEEu;
    c->player_hp = HP_FULL;
    c->player_missiles = PLAYER_MISSILES;
    c->player_rounds = GUN_ROUNDS;
    c->player_flares = FLARE_MAG;
    c->threat_tti = 1e9;
}

void combat_clear(Combat *c)
{
    /* Options and the running score survive a respawn -- otherwise a wave
     * would reset the very things that make waves a mode. */
    unsigned seed = c->seed;
    int waves = c->opt_waves, guns = c->opt_guns, n = c->opt_n, wave = c->wave;
    double skill = c->opt_skill;
    FightSetup setup = c->opt_setup;
    int kills = c->kills;
    combat_init(c);
    c->seed = seed;
    c->opt_waves = waves; c->opt_guns = guns; c->opt_n = n; c->wave = wave;
    c->opt_skill = skill; c->opt_setup = setup;
    c->kills = kills;
}

const char *setup_name(FightSetup s)
{
    switch (s) {
    case SETUP_OFFSET:    return "offset, turning";
    case SETUP_DEFENSIVE: return "DEFENSIVE -- he is behind you";
    case SETUP_OFFENSIVE: return "offensive -- you are behind him";
    default:              return "neutral merge";
    }
}

void combat_start(Combat *c, const Aircraft *player, int n, double skill,
                  FightSetup setup)
{
    combat_clear(c);
    if (n < 1) n = 1;
    if (n > MAX_BANDITS) n = MAX_BANDITS;
    c->nbandit = n;
    c->active = 1;
    c->opt_n = n;
    c->opt_skill = skill;
    c->opt_setup = setup;
    if (c->opt_guns) c->player_missiles = 0;

    double roll, pitch, yaw;
    quat_to_euler(player->s.att, &roll, &pitch, &yaw);

    for (int i = 0; i < n; ++i) {
        Bandit *b = &c->bandit[i];
        aircraft_init(&b->ac);
        /* The leader takes the fight to you; anybody with him brackets.  With
         * one bandit the role rotates by wave, so the same entry geometry is
         * still a different opponent. */
        AiRole role = (i == 0)
                    ? (AiRole)((c->wave + (int)setup) % 2)   /* aggressor / energy */
                    : AI_ROLE_WINGMAN;
        ai_init(&b->ai, skill, role, 0x51ED0000u + (unsigned)i * 7919u
                                     + (unsigned)c->wave * 104729u);
        b->alive = 1;
        b->hp = HP_FULL;
        b->missiles_left = c->opt_guns ? 0 : BANDIT_MISSILES;
        b->flares_left = FLARE_MAG;

        /* Placed in the player's own frame: `ahead` is along the player's
         * nose, `right` is abeam, `up` is positive upward.  Working in that
         * frame rather than in world axes is what lets one set of numbers
         * describe the same fight whichever way the player happens to be
         * pointing. */
        double lateral = ((double)i - (n - 1) * 0.5) * 900.0;
        double ahead = 8000.0, right = lateral, up = 0.0, face = 3.14159265358979;
        switch (setup) {
        case SETUP_OFFSET:
            ahead = 1500.0; right = 6000.0 + lateral; up = 300.0;
            face = -1.5707963;                 /* pointed across your nose */
            break;
        case SETUP_DEFENSIVE:
            ahead = -3000.0; right = lateral * 0.4; up = 500.0;
            face = 0.0;                        /* on your tail, co-heading */
            break;
        case SETUP_OFFENSIVE:
            ahead = 4000.0; right = lateral * 0.4; up = -800.0;
            face = 0.0;                        /* ahead of you, unaware */
            break;
        default: break;
        }
        double ch = cos(yaw), sh = sin(yaw);
        b->ac.s.pos = v3(player->s.pos.x + ch * ahead - sh * right,
                         player->s.pos.y + sh * ahead + ch * right,
                         player->s.pos.z - up);
        b->ac.s.att = quat_from_euler(0.0, 0.0, yaw + face);
        double v = fmax(v3len(player->s.vel), 220.0);
        b->ac.s.vel = v3(v, 0.0, 0.0);
        b->ac.s.gear = 0.0;
        b->ac.s.power = 85.0;
        b->ac.gearstate.wow = 0;
        b->ac.ground_z = -hf_height((float)b->ac.s.pos.x, (float)b->ac.s.pos.y);
        fcs_init(&b->ac.fcs);
        turb_init(&b->ac.turb, 0x5EED1234ULL + (unsigned)i, player->turb.level);
        memset(&b->in, 0, sizeof b->in);
        b->in.throttle = 0.9;
        aircraft_refresh_derived(&b->ac, &b->in);
    }
    printf("engagement: %d bandit%s, skill %.0f%% -- %s%s\n", n, n == 1 ? "" : "s",
           skill * 100.0, setup_name(setup), c->opt_guns ? " -- GUNS ONLY" : "");
    for (int i = 0; i < n; ++i)
        printf("  bandit %d: %s\n", i + 1, ai_role_name(c->bandit[i].ai.role));
}

int combat_bandit_alive(const Combat *c, int i)
{
    return i >= 0 && i < c->nbandit && c->bandit[i].alive;
}

/* ------------------------------------------------------------------ helpers */

/* Where an aircraft is, by index.  Returns 0 when that aircraft is gone, which
 * is what makes a missile go ballistic instead of chasing a corpse. */
static int actor(const Combat *c, const Aircraft *player, int idx,
                 V3 *pos, V3 *vel)
{
    if (idx == PLAYER_INDEX) {
        if (player->crashed != CRASH_NONE) return 0;
        *pos = player->s.pos;
        *vel = quat_rot_body2ref(player->s.att, player->s.vel);
        return 1;
    }
    if (idx < 0 || idx >= c->nbandit || !c->bandit[idx].alive) return 0;
    *pos = c->bandit[idx].ac.s.pos;
    *vel = quat_rot_body2ref(c->bandit[idx].ac.s.att, c->bandit[idx].ac.s.vel);
    return 1;
}

static void add_explosion(Combat *c, V3 p)
{
    for (int i = 0; i < MAX_EXPLOSIONS; ++i) {
        if (!c->boom[i].live) {
            c->boom[i].live = 1;
            c->boom[i].pos = p;
            c->boom[i].t = 0.0;
            return;
        }
    }
}

static void dispense(Combat *c, V3 pos, V3 vel, Quat att, int owner)
{
    for (int k = 0; k < FLARE_SALVO; ++k) {
        for (int i = 0; i < MAX_FLARES; ++i) {
            if (!c->flare[i].live) {
                flare_drop(&c->flare[i], pos, vel, att, &c->seed, owner);
                break;
            }
        }
    }
}

/* Will this missile take the decoy?
 *
 * A seeker cannot resolve two hot sources a fraction of a degree apart, so the
 * question is only ever geometric plus a roll of the dice.  Three things move
 * the odds, and all three are the reasons the technique is taught the way it
 * is:
 *
 *   - ASPECT.  Looking straight up the tailpipe the engine is far brighter
 *     than anything a cartridge can produce, so a flare from directly astern
 *     rarely takes.  From the beam or head-on the aircraft is a much weaker
 *     source and the odds swing.
 *   - THE BREAK.  A flare dropped while flying straight sits in the same place
 *     as the aeroplane and decides nothing.  It has to be given somewhere else
 *     to be, and that means turning.
 *   - TIME.  Inside a few hundred metres the endgame is over before a seeker
 *     could re-centre on anything.
 *
 * Evaluated as a RATE rather than as a one-off: a per-step probability derived
 * from a per-second rate is well behaved regardless of the step size, and does
 * not need per-pair bookkeeping to avoid being rolled a hundred times a
 * second.
 */
/* ONE ROLL PER STEP, AGAINST THE BEST-PLACED FLARE.
 *
 * Rolling separately for every burning flare is the obvious implementation and
 * it is wrong: a salvo every half second with a four and a half second burn
 * puts twenty of them in the air at once, twenty independent rolls a step
 * makes the effective rate twenty times the intended one, and every shot is
 * decoyed regardless of aspect or whether the target bothered to turn.  A
 * seeker does not see twenty chances.  It sees one cluster of sources and
 * settles on one of them, so more flares should improve the odds that ONE is
 * well placed -- not multiply the rate.
 */
#define SEDUCE_RATE      0.45    /* per second, best case                   */
#define SEDUCE_CONE_DEG  10.0    /* flare must be this close to the target  */

/* How strong a claim this flare has on the seeker, 0 to 1. */
static double flare_claim(const Missile *m, const Flare *f,
                          V3 tgt_pos, V3 tgt_vel, double tgt_nz)
{
    V3 to_t = v3sub(tgt_pos, m->pos);
    V3 to_f = v3sub(f->pos, m->pos);
    double rt = v3len(to_t), rf = v3len(to_f);
    if (rt < 1e-6 || rf < 1e-6) return 0.0;
    if (rt < 260.0) return 0.0;              /* the endgame is already decided */

    double ca = clampd(v3dot(to_t, to_f) / (rt * rf), -1.0, 1.0);
    if (acos(ca) * RAD_TO_DEG > SEDUCE_CONE_DEG) return 0.0;

    /* ASPECT.  Looking straight up the tailpipe, the engine is far brighter
     * than anything a cartridge produces and the flare rarely takes.  From the
     * beam or head-on the aircraft is a much weaker source. */
    double tvl = v3len(tgt_vel);
    double tail = 0.0;
    if (tvl > 1.0)
        tail = clampd(v3dot(v3scl(tgt_vel, 1.0 / tvl), v3scl(to_t, 1.0 / rt)), 0.0, 1.0);
    double aspect_f = 1.0 - 0.85 * tail;

    /* THE BREAK.  A flare dropped while flying straight is in the same place
     * as the aeroplane and decides nothing; it has to be given somewhere else
     * to be, and that means turning. */
    double break_f = 0.10 + 0.90 * clampd((fabs(tgt_nz) - 2.0) / 5.0, 0.0, 1.0);

    /* And it has to be given time to work. */
    double range_f = clampd((rt - 260.0) / 700.0, 0.0, 1.0);

    return aspect_f * break_f * range_f;
}

/* Returns the flare index that took the seeker, or -1. */
static int seduce_check(Combat *c, const Missile *m, int owner,
                        V3 tgt_pos, V3 tgt_vel, double tgt_nz, double dt)
{
    int best = -1;
    double best_claim = 0.0;
    for (int k = 0; k < MAX_FLARES; ++k) {
        if (!c->flare[k].live || c->flare[k].owner != owner) continue;
        double cl = flare_claim(m, &c->flare[k], tgt_pos, tgt_vel, tgt_nz);
        if (cl > best_claim) { best_claim = cl; best = k; }
    }
    if (best < 0) return -1;

    double p = SEDUCE_RATE * best_claim * dt;
    c->seed = c->seed * 1664525u + 1013904223u;
    double roll = ((c->seed >> 9) & 0xFFFF) / 65535.0;
    return (roll < p) ? best : -1;
}

static Missile *free_missile(Combat *c)
{
    for (int i = 0; i < MAX_MISSILES; ++i)
        if (!c->missile[i].live) return &c->missile[i];
    return NULL;
}

/* Damage, from either side, in one place so the player and the AI die by the
 * same arithmetic. */
static void damage(Combat *c, Aircraft *player, int idx, double amount, V3 at)
{
    if (idx == PLAYER_INDEX) {
        if (player->crashed != CRASH_NONE) return;
        c->player_hp -= amount;
        if (c->player_hp <= 0.0) {
            c->player_hp = 0.0;
            player->crashed = CRASH_SHOT_DOWN;
            add_explosion(c, at);
        }
        return;
    }
    if (idx < 0 || idx >= c->nbandit || !c->bandit[idx].alive) return;
    Bandit *b = &c->bandit[idx];
    b->hp -= amount;
    if (b->hp <= 0.0) {
        b->alive = 0;
        add_explosion(c, at);
        c->kills++;
        printf("splash %d\n", c->kills);
    }
}

/* ------------------------------------------------------------------ stepping */

static void fire_missile(Combat *c, V3 pos, V3 vel, Quat att, int target, int owner)
{
    Missile *m = free_missile(c);
    if (!m) return;
    missile_launch(m, pos, vel, att, target, owner);
}

static void fire_gun(Combat *c, V3 pos, V3 vel, Quat att, int owner)
{
    for (int i = 0; i < MAX_BULLETS; ++i) {
        if (!c->bullet[i].live) {
            /* About four milliradians of dispersion, which is the real gun's
             * 80 per cent cone at a thousand metres. */
            bullet_fire(&c->bullet[i], pos, vel, att, 0.004, &c->seed, owner);
            return;
        }
    }
}

/* Gun muzzle, in body axes: the F-16's cannon is in the left wing root, ahead
 * of and above the CG. */
static V3 muzzle_body(void) { return v3(3.6, -0.9, -0.35); }
/* Wingtip launch rail. */
static V3 rail_body(void)   { return v3(-2.2, 4.6, -0.15); }

void combat_step(Combat *c, Aircraft *player, double dt)
{
    if (!c->active) return;

    V3 ppos, pvel;
    int player_alive = actor(c, player, PLAYER_INDEX, &ppos, &pvel);

    /* ---- what is shooting at the player right now, for the HUD and for the
     * AI's own defensive logic. */
    c->threat_range = 1e9;
    c->threat_tti = 1e9;
    for (int i = 0; i < MAX_MISSILES; ++i) {
        Missile *m = &c->missile[i];
        /* A missile that has taken a flare is no longer anybody's problem, and
         * saying so is the feedback that tells the pilot the flares worked. */
        if (!m->live || m->target != PLAYER_INDEX || m->decoy >= 0) continue;
        double r = v3len(v3sub(m->pos, ppos));
        if (r < c->threat_range) {
            c->threat_range = r;
            c->threat_pos = m->pos;
            /* Time to impact, which is the number a break is timed off.  A
             * bare range tells you a missile exists; the seconds tell you when
             * to do something about it. */
            V3 rel = v3sub(m->pos, ppos);
            double closing = -v3dot(v3sub(m->vel, pvel), v3scl(rel, 1.0 / fmax(r, 1.0)));
            c->threat_tti = (closing > 1.0) ? r / closing : 1e9;
        }
    }

    /* ---- bandits fly */
    for (int i = 0; i < c->nbandit; ++i) {
        Bandit *b = &c->bandit[i];
        if (!b->alive) continue;
        if (b->ac.crashed != CRASH_NONE) { b->alive = 0; add_explosion(c, b->ac.s.pos); continue; }

        /* Its own threat picture. */
        double tr = 1e9;
        V3 tp = v3(0, 0, 0);
        for (int k = 0; k < MAX_MISSILES; ++k) {
            Missile *m = &c->missile[k];
            if (!m->live || m->target != i) continue;
            double r = v3len(v3sub(m->pos, b->ac.s.pos));
            if (r < tr) { tr = r; tp = m->pos; }
        }

        b->ac.ground_z = -hf_height((float)b->ac.s.pos.x, (float)b->ac.s.pos.y);
        ai_update(&b->ai, &b->ac, player, player_alive, tr, tp,
                  b->ac.ground_z, &b->in, dt);
        aircraft_update(&b->ac, &b->in, dt);

        /* ---- the AI's weapons, checked against the same envelope the
         * player's are. */
        if (player_alive && ai_wants_missile(&b->ai) && b->missiles_left > 0) {
            double rng, off;
            if (missile_can_lock(b->ac.s.pos, b->ac.s.att, ppos, &rng, &off)) {
                V3 rp = v3add(b->ac.s.pos, quat_rot_body2ref(b->ac.s.att, rail_body()));
                fire_missile(c, rp, quat_rot_body2ref(b->ac.s.att, b->ac.s.vel),
                             b->ac.s.att, PLAYER_INDEX, i);
                b->missiles_left--;
            }
            ai_missile_fired(&b->ai);
        }
        /* The AI defends itself the same way, with the same magazine. */
        if (b->ai.state == AI_DEFEND && tr < 3800.0 && b->flares_left > 0) {
            b->flare_timer -= dt;
            if (b->flare_timer <= 0.0) {
                b->flare_timer = 0.9;
                dispense(c, b->ac.s.pos,
                         quat_rot_body2ref(b->ac.s.att, b->ac.s.vel),
                         b->ac.s.att, i);
                b->flares_left -= FLARE_SALVO;
                if (b->flares_left < 0) b->flares_left = 0;
            }
        }

        if (player_alive && ai_wants_gun(&b->ai)) {
            b->gun_timer += dt;
            while (b->gun_timer >= 1.0 / GUN_RPS) {
                b->gun_timer -= 1.0 / GUN_RPS;
                V3 mp = v3add(b->ac.s.pos, quat_rot_body2ref(b->ac.s.att, muzzle_body()));
                fire_gun(c, mp, quat_rot_body2ref(b->ac.s.att, b->ac.s.vel),
                         b->ac.s.att, i);
            }
        } else {
            b->gun_timer = 0.0;
        }
    }

    /* ---- the player's target and firing solution */
    c->target = -1;
    c->shot_valid = 0;
    c->tgt_range = c->tgt_off_deg = c->tgt_closure = c->tgt_aspect_deg = 0.0;
    if (player_alive) {
        /* Cycle on request, skipping the dead. */
        if (c->want_next_target && c->nbandit > 0) {
            int start = (c->designated >= 0) ? c->designated : -1;
            for (int k = 1; k <= c->nbandit; ++k) {
                int idx = ((start + k) % c->nbandit + c->nbandit) % c->nbandit;
                if (c->bandit[idx].alive) { c->designated = idx; break; }
            }
            c->lock_timer = 0.0;
        }
        c->want_next_target = 0;

        if (c->designated >= 0 && !combat_bandit_alive(c, c->designated))
            c->designated = -1;

        if (c->designated >= 0) {
            c->target = c->designated;
        } else {
            double best = 1e18;
            for (int i = 0; i < c->nbandit; ++i) {
                if (!c->bandit[i].alive) continue;
                double r = v3len(v3sub(c->bandit[i].ac.s.pos, ppos));
                if (r < best) { best = r; c->target = i; }
            }
        }
        if (c->target >= 0) {
            Bandit *b = &c->bandit[c->target];
            V3 bvel = quat_rot_body2ref(b->ac.s.att, b->ac.s.vel);
            V3 los = v3sub(b->ac.s.pos, ppos);
            double r = v3len(los);
            c->tgt_range = r;
            if (r > 1e-6) {
                V3 lh = v3scl(los, 1.0 / r);
                V3 nose = quat_rot_body2ref(player->s.att, v3(1, 0, 0));
                c->tgt_off_deg = acos(clampd(v3dot(nose, lh), -1.0, 1.0)) * RAD_TO_DEG;
                c->tgt_closure = v3dot(v3sub(pvel, bvel), lh);
                /* Aspect: where the shooter sits relative to the target's
                 * tail.  Zero is directly astern, 180 is head-on. */
                V3 bfwd = quat_rot_body2ref(b->ac.s.att, v3(1, 0, 0));
                c->tgt_aspect_deg =
                    acos(clampd(v3dot(bfwd, v3scl(lh, -1.0)), -1.0, 1.0)) * RAD_TO_DEG;
            }
            /* ---- seeker lock.  An infrared seeker has to settle on the
             * target before it will accept a hand-off, so a shot cannot be
             * snapped the instant the nose sweeps past.  Break the geometry
             * and the lock goes with it. */
            double rr, oo;
            int in_cone = missile_can_lock(ppos, player->s.att, b->ac.s.pos, &rr, &oo);
            if (in_cone) c->lock_timer += dt;
            else         c->lock_timer = 0.0;
            c->locked = (c->lock_timer >= LOCK_SETTLE_S);

            /* ---- the launch envelope.  Two milliseconds to compute, so it is
             * refreshed several times a second rather than every step; the
             * geometry it depends on does not change meaningfully faster than
             * that. */
            c->dlz_timer -= dt;
            if (c->dlz_timer <= 0.0) {
                c->dlz_timer = 0.11;
                if (c->dlz.rmax <= 0.0) c->dlz.rmin = 300.0;
                missile_dlz_pass(ppos, pvel, player->s.att, b->ac.s.pos, bvel,
                                 &c->dlz, c->dlz_phase);
                c->dlz_phase ^= 1;
            } else {
                /* Between refreshes, keep the range live against the cached
                 * envelope -- the caret has to move smoothly. */
                c->dlz.range = r;
                c->dlz.in_zone   = (r >= c->dlz.rmin && r <= c->dlz.rmax);
                c->dlz.no_escape = (r >= c->dlz.rmin && r <= c->dlz.rne);
            }

            /* SHOOT now means "this shot will arrive", not "there is something
             * in front of you". */
            c->shot_valid = c->player_missiles > 0 && c->locked && c->dlz.in_zone;
        } else {
            c->lock_timer = 0.0;
            c->locked = 0;
            memset(&c->dlz, 0, sizeof c->dlz);
            c->dlz.rmin = 300.0;
        }
    }

    /* ---- the player's weapons */
    if (player_alive && c->player_wants_missile) {
        if (c->shot_valid && c->target >= 0) {
            V3 rp = v3add(ppos, quat_rot_body2ref(player->s.att, rail_body()));
            fire_missile(c, rp, pvel, player->s.att, c->target, PLAYER_INDEX);
            c->player_missiles--;
        }
    }
    c->player_wants_missile = 0;

    if (player_alive && c->player_wants_gun && c->player_rounds > 0) {
        c->player_gun_timer += dt;
        while (c->player_gun_timer >= 1.0 / GUN_RPS && c->player_rounds > 0) {
            c->player_gun_timer -= 1.0 / GUN_RPS;
            c->player_rounds--;
            V3 mp = v3add(ppos, quat_rot_body2ref(player->s.att, muzzle_body()));
            fire_gun(c, mp, pvel, player->s.att, PLAYER_INDEX);
        }
    } else {
        c->player_gun_timer = 0.0;
    }

    /* ---- countermeasures */
    if (player_alive && c->player_wants_flare && c->player_flares > 0) {
        c->player_flare_timer -= dt;
        if (c->player_flare_timer <= 0.0) {
            c->player_flare_timer = FLARE_INTERVAL;
            dispense(c, ppos, pvel, player->s.att, PLAYER_INDEX);
            c->player_flares -= FLARE_SALVO;
            if (c->player_flares < 0) c->player_flares = 0;
        }
    } else {
        c->player_flare_timer = 0.0;
    }
    for (int i = 0; i < MAX_FLARES; ++i)
        flare_update(&c->flare[i],
                     -hf_height((float)c->flare[i].pos.x, (float)c->flare[i].pos.y), dt);

    /* ---- missiles in flight */
    for (int i = 0; i < MAX_MISSILES; ++i) {
        Missile *m = &c->missile[i];
        if (!m->live) continue;

        V3 tp, tv;
        int valid;
        if (m->decoy >= 0) {
            /* Already seduced.  It stays seduced: a seeker that has walked off
             * onto a flare does not get its original target back, and a shot
             * that can be decoyed and then re-acquire is not one worth
             * spending flares on. */
            if (c->flare[m->decoy].live) {
                tp = c->flare[m->decoy].pos;
                tv = c->flare[m->decoy].vel;
                valid = 1;
            } else {
                valid = 0;
                tp = m->pos; tv = v3(0,0,0);
            }
        } else {
            valid = actor(c, player, m->target, &tp, &tv);
            if (valid) {
                double nz = (m->target == PLAYER_INDEX)
                          ? player->nz : c->bandit[m->target].ac.nz;
                int k = seduce_check(c, m, m->target, tp, tv, nz, dt);
                if (k >= 0) {
                    m->decoy = k;
                    tp = c->flare[k].pos;
                    tv = c->flare[k].vel;
                }
            }
        }

        double gz = -hf_height((float)m->pos.x, (float)m->pos.y);
        if (missile_update(m, tp, tv, valid, gz, dt)) {
            add_explosion(c, m->pos);
            /* A missile that went for a flare hurts nobody. */
            if (m->hit && m->decoy < 0)
                damage(c, player, m->target, HP_MISSILE, m->pos);
        }
    }

    /* ---- rounds in flight.  Tested against the SEGMENT each round covered,
     * because at a kilometre a second it steps clean past an aeroplane. */
    for (int i = 0; i < MAX_BULLETS; ++i) {
        Bullet *b = &c->bullet[i];
        if (!b->live) continue;
        V3 p0 = b->pos;
        bullet_update(b, -hf_height((float)b->pos.x, (float)b->pos.y), dt);
        if (b->t < 0.02) continue;      /* do not shoot your own nose off */

        for (int k = -1; k < c->nbandit; ++k) {
            if (k == b->owner) continue;
            V3 tp, tv;
            if (!actor(c, player, k, &tp, &tv)) continue;
            if (seg_point_dist(p0, b->pos, tp, NULL) < GUN_HIT_M) {
                damage(c, player, k, HP_ROUND, tp);
                b->live = 0;
                break;
            }
        }
    }

    /* ---- waves.  Clear the sky and another pair is already on its way,
     * a little better than the last.  A fight that ends when you win is one
     * fight; a fight that keeps coming is a question about how long you can
     * keep doing it, which is a different and longer-lived thing. */
    if (c->opt_waves) {
        int any = 0;
        for (int i = 0; i < c->nbandit; ++i) if (c->bandit[i].alive) any = 1;
        if (!any && player_alive) {
            c->respawn_timer -= dt;
            if (c->respawn_timer <= 0.0) {
                c->wave++;
                double sk = clampd(c->opt_skill + 0.06 * c->wave, 0.0, 1.0);
                int n = c->opt_n + (c->wave / 2);
                if (n > MAX_BANDITS) n = MAX_BANDITS;
                FightSetup su = (FightSetup)((c->opt_setup + c->wave) % SETUP_COUNT);
                printf("wave %d\n", c->wave + 1);
                combat_start(c, player, n, sk, su);
                /* Rearm, but not all the way: attrition is the clock. */
                c->player_missiles = c->opt_guns ? 0
                                   : (PLAYER_MISSILES > 2 ? PLAYER_MISSILES - 1 : 1);
                c->player_flares = FLARE_MAG;
                c->player_hp = HP_FULL;
            }
        } else if (any) {
            c->respawn_timer = 4.0;
        }
    }

    /* ---- explosions age out */
    for (int i = 0; i < MAX_EXPLOSIONS; ++i) {
        if (!c->boom[i].live) continue;
        c->boom[i].t += dt;
        if (c->boom[i].t > 1.6) c->boom[i].live = 0;
    }
}

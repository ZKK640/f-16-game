#ifndef AB_COMBAT_H
#define AB_COMBAT_H

#include "physics/flightmodel.h"
#include "combat/weapon.h"
#include "combat/ai.h"

/* The engagement.
 *
 * Owns the opposing aircraft, everything in the air that was fired by anybody,
 * and the damage state.  The player's own aircraft is NOT owned here -- main.c
 * has it -- but every weapon release, from either side, happens in this file.
 * One place where a missile can come into existence is worth more than the
 * convenience of letting each side fire its own: it is what makes the player
 * and the AI provably subject to the same envelope checks.
 *
 * Aircraft are addressed by index: -1 is the player, 0..nbandit-1 are the
 * bandits.  Missiles and rounds carry that index for both owner and target.
 */

#define MAX_BANDITS   4
#define MAX_MISSILES  16
#define MAX_EXPLOSIONS 12

#define PLAYER_INDEX  (-1)

/* Integrity, in points.  A missile warhead is lethal outright; the gun needs a
 * burst, which is what makes a guns kill a matter of tracking rather than of
 * one lucky round. */
#define HP_FULL        100.0
#define HP_MISSILE     100.0
#define HP_ROUND         8.0

/* Two on the wingtips, which is what an F-16 in this configuration actually
 * carries.  Four was generous enough that the AI could shoot without ever
 * having to think about it. */
#define PLAYER_MISSILES  4
#define BANDIT_MISSILES  2

typedef struct {
    Aircraft   ac;
    AiPilot    ai;
    PilotInput in;
    int        alive;
    double     hp;
    int        missiles_left;
    int        flares_left;
    double     gun_timer;      /* rounds-per-second accumulator */
    double     flare_timer;
} Bandit;

typedef struct {
    V3     pos;
    double t;
    int    live;
} Explosion;

/* How the fight starts.  One setup is one fight; four of them is a reason to
 * press K again.  Each is a real BFM entry that asks a different question of
 * the pilot -- the neutral merge asks who turns better, the offset asks who
 * sees whom first, and the two asymmetric ones ask whether you can convert an
 * advantage or survive without one. */
typedef enum {
    SETUP_NEUTRAL = 0,   /* head-on, 8 km, co-altitude                       */
    SETUP_OFFSET,        /* abeam at 6 km: a turning fight from the first act */
    SETUP_DEFENSIVE,     /* bandit 3 km behind and above -- you are the prey  */
    SETUP_OFFENSIVE,     /* bandit 4 km ahead and low, unaware                */
    SETUP_COUNT,
} FightSetup;

const char *setup_name(FightSetup s);

typedef struct {
    Bandit    bandit[MAX_BANDITS];
    int       nbandit;
    Missile   missile[MAX_MISSILES];
    Bullet    bullet[MAX_BULLETS];
    Flare     flare[MAX_FLARES];
    Explosion boom[MAX_EXPLOSIONS];

    /* Player stores and state. */
    double    player_hp;
    int       player_missiles;
    int       player_rounds;
    double    player_gun_timer;
    int       player_wants_gun;      /* trigger held this frame  */
    int       player_wants_missile;  /* pressed this frame       */
    int       player_flares;
    double    player_flare_timer;
    int       player_wants_flare;    /* held this frame          */

    /* Resolved once per step for the HUD: which bandit the seeker is on and
     * what the geometry to it is. */
    /* ---- aiming ----------------------------------------------------------
     * `designated` is what the PILOT has boxed and stays boxed until it dies
     * or is cycled; `target` is what the seeker is actually on this step.
     * Keeping them separate is the difference between a weapon you aim and one
     * that shoots at whatever happens to be closest. */
    int       designated;            /* -1 = follow the nearest        */
    int       want_next_target;      /* set by input, consumed here    */
    double    lock_timer;            /* seconds steady on the target   */
    int       locked;                /* the seeker has settled         */
    Dlz       dlz;                   /* recomputed on a timer          */
    double    dlz_timer;
    int       dlz_phase;

    int       target;                /* bandit index, -1 for none */
    double    tgt_range;
    double    tgt_off_deg;           /* off the player's boresight */
    double    tgt_closure;           /* m/s, positive closing      */
    double    tgt_aspect_deg;        /* 0 is dead astern of it     */
    int       shot_valid;            /* the missile would take the shot */
    double    threat_range;          /* nearest missile tracking the player */
    double    threat_tti;            /* seconds to impact, or a large number */
    V3        threat_pos;

    int       kills;
    int       active;                /* an engagement is running   */
    unsigned  seed;

    /* ---- options, preserved across a respawn --------------------------- */
    int       opt_waves;             /* keep sending them until you lose   */
    int       opt_guns;              /* nobody carries missiles            */
    double    opt_skill;
    FightSetup opt_setup;
    int       opt_n;
    int       wave;                  /* 1-based; 0 when waves are off      */
    double    respawn_timer;
} Combat;

void combat_init(Combat *c);

/* Set up an engagement: `n` bandits, placed relative to the player's present
 * position and heading according to `setup`. */
void combat_start(Combat *c, const Aircraft *player, int n, double skill,
                  FightSetup setup);

void combat_clear(Combat *c);

/* One physics step, at the same rate and inside the same loop as the player's
 * own aircraft. */
void combat_step(Combat *c, Aircraft *player, double dt);

/* Where a bandit is, for the renderer.  Returns 0 if that slot is empty. */
int  combat_bandit_alive(const Combat *c, int i);

#endif

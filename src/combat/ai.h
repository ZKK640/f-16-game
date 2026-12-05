#ifndef AB_AI_H
#define AB_AI_H

#include "physics/flightmodel.h"

/* The opposing pilot.
 *
 * It flies the SAME aeroplane through the SAME control laws: this produces a
 * PilotInput and nothing else, and everything downstream of that is the
 * ordinary flight model.  It has no access to the aircraft's state that a
 * pilot would not have, no ability to command an attitude directly, and no
 * exemption from the angle-of-attack limiter or from running out of energy.
 * An AI that cheats on any of those is not an opponent, it is a scripted
 * animation, and it stops teaching you anything about the aeroplane.
 */

/* WHAT KIND OF PILOT IT IS.
 *
 * One opponent flown one way is one fight, however good the flying.  These are
 * not difficulty levels -- they all fly the same aeroplane to the same limits
 * -- they are different ANSWERS to the same geometry, and they lose to
 * different things.  The aggressor will follow you into a scissors and can be
 * beaten by refusing to trade energy; the energy fighter will not, and has to
 * be caught at the top of its climb; the wingman is not trying to kill you at
 * all until you commit to its leader. */
typedef enum {
    AI_ROLE_AGGRESSOR = 0,  /* closes, pulls, takes the guns fight        */
    AI_ROLE_ENERGY,         /* fights in the vertical, refuses the scrap  */
    AI_ROLE_WINGMAN,        /* brackets wide and waits for you to commit  */
    AI_ROLE_COUNT,
} AiRole;

const char *ai_role_name(AiRole r);

typedef enum {
    AI_ENGAGE = 0,   /* turning to point at the target                      */
    AI_DEFEND,       /* a missile is inbound                                */
    AI_EXTEND,       /* out of energy or overshot; separate and rebuild it   */
} AiState;

typedef struct {
    double  skill;          /* 0 .. 1                                       */
    AiRole  role;
    double  bracket_side;   /* +1 or -1: which way a wingman brackets       */
    AiState state;
    double  state_timer;
    double  fire_cooldown;  /* s until it will take another missile shot    */
    double  gun_burst;      /* s of trigger left in the current burst       */
    double  react;          /* accumulated reaction lag                     */
    unsigned seed;

    /* What it thinks it can see, refreshed on the reaction timer rather than
     * every step.  A pilot who reacts within one 120 Hz frame is not a hard
     * opponent, it is a machine, and it feels like one. */
    V3      seen_pos, seen_vel;
    int     have_seen;
} AiPilot;

void ai_init(AiPilot *a, double skill, AiRole role, unsigned seed);

/* `threat_range` is the distance to the nearest missile tracking this
 * aircraft, or a large number when there is none. */
void ai_update(AiPilot *a, const Aircraft *me, const Aircraft *foe, int foe_alive,
               double threat_range, V3 threat_pos,
               double ground_z, PilotInput *out, double dt);

/* Whether the AI wants to shoot this step.  Kept separate from the flight
 * controls so the arena owns every weapon release, player and AI alike, and
 * there is exactly one place where a missile can come into existence. */
int  ai_wants_missile(const AiPilot *a);
int  ai_wants_gun(const AiPilot *a);
void ai_missile_fired(AiPilot *a);

#endif

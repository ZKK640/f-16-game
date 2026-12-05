#ifndef AB_TOUCH_H
#define AB_TOUCH_H

/* On-screen controls for a touchscreen.
 *
 * No SDL and no GL in here, for the same reason stick.c has neither: this file
 * owns the layout and the finger bookkeeping, the platform layer feeds it
 * down/move/up in normalised screen coordinates, and the HUD draws the very
 * same rectangles the hit test uses.  One description of where the buttons
 * are, read by both -- a second copy in the drawing code stays right exactly
 * until someone nudges a control by 0.02 and only one of them moves.
 *
 * Everything is in HUD space: x runs -aspect..aspect, y runs -1..1 with y up,
 * which is the space hud.c already draws in.  Converting once on the way in
 * beats converting at every draw call.
 */

/* Held buttons report a level, momentary ones an edge; a few sensibly do
 * both.  input.c decides which it wants per control. */
typedef enum {
    TB_GUN, TB_MISSILE, TB_FLARE, TB_TARGET,
    TB_GEAR, TB_BRAKE, TB_SB_OPEN, TB_SB_CLOSE, TB_FIGHT,
    TB_TRIM_UP, TB_TRIM_DN, TB_TRIM_ZERO,
    TB_PAUSE, TB_VIEW, TB_MAP, TB_RESET,
    TB_COUNT
} TouchBtn;

#define TOUCH_MAX_FINGERS 8

/* How far the finger travels from where it landed for full stick deflection,
 * in HUD units.  0.34 is about a centimetre and a half of thumb on an 11 inch
 * panel: far enough that the middle of the range is usable, short enough that
 * the stops are reachable without repositioning the hand. */
#define TOUCH_STICK_TRAVEL 0.27f

/* Dragging the finger UP pulls the nose up, matching the pointer stick that
 * was already here (input.c's mouse_y is positive at the top of the screen).
 * Flip the sign here if the stick metaphor -- pull back for nose up -- turns
 * out to be the one that reads right in the air; it is this one constant. */
#define TOUCH_PITCH_SIGN (+1.0f)

typedef struct { float cx, cy, hw, hh; const char *label; } TouchRect;

typedef struct {
    float aspect;

    struct {
        int       active;
        long long id;
        int       role;
        int       btn;         /* which button, when role is a button   */
        float     ax, ay;      /* anchor: where this finger landed      */
        float     x, y;        /* where it is now                       */
        float     grab;        /* control value when it was grabbed     */
    } f[TOUCH_MAX_FINGERS];

    /* ---- layout, rebuilt whenever the aspect changes ---- */
    TouchRect btn[TB_COUNT];
    TouchRect throttle;        /* vertical track */
    TouchRect rudder;          /* horizontal bar */
    TouchRect stick_zone;      /* anything landing in here that missed every
                                * control above becomes the stick */
    float     stick_home_x, stick_home_y;   /* where the hint ring sits */

    /* ---- outputs ---- */
    int      stick_active;
    float    stick_ax, stick_ay;  /* live anchor, for drawing the ring */
    float    stick_x, stick_y;    /* -1..1 */
    int      rudder_active;
    float    rudder_val;          /* -1..1 */
    /* The lever is authoritative only while a finger is actually on it; the
     * rest of the time input.c syncs it from the real throttle so that a
     * keyboard, a controller and the drawn lever never disagree. */
    int      throttle_active;
    float    throttle_val;        /* 0..1, persists after the finger lifts */
    unsigned held;                /* bit per TouchBtn, currently down */
    unsigned pressed;             /* bit per TouchBtn, went down this frame */
} Touch;

void touch_init(Touch *t, float throttle0);

/* Rebuilds the layout.  Cheap; call it every frame with the current aspect. */
void touch_set_aspect(Touch *t, float aspect);

/* nx, ny are 0..1 across the window with y growing DOWN, which is what every
 * touch API hands over. */
void touch_down(Touch *t, long long id, float nx, float ny);
void touch_move(Touch *t, long long id, float nx, float ny);
void touch_up  (Touch *t, long long id);

/* Drop every contact -- for losing focus, where the up events never arrive
 * and the gun would otherwise stay held down. */
void touch_release_all(Touch *t);

/* Clears the edge-triggered mask.  Call once per frame after reading it. */
void touch_end_frame(Touch *t);

#endif

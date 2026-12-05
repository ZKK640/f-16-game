#ifndef AB_INPUT_H
#define AB_INPUT_H

#include <SDL.h>
#include "physics/flightmodel.h"
#include "render/renderer.h"
#include "core/stick.h"
#include "core/touch.h"

/* Which raw joystick axis drives which control, for a device SDL has no
 * gamepad mapping for -- which is every flight stick, every HOTAS throttle and
 * every drone controller ever made.  Negative means the axis is inverted; the
 * value stored is (index + 1) with the sign carried, so 0 means "not bound".
 *
 * Defaults follow the convention essentially every USB flight stick uses:
 * axis 0 roll, axis 1 pitch (inverted, because a stick pushed forward reads
 * negative and a push is nose-down), axis 2 throttle, axis 3 rudder. */
typedef struct {
    int roll, pitch, yaw, throttle;
    /* Spring-centred throttle axes -- which is what the left stick of a drone
     * controller is -- have to INTEGRATE rather than set the throttle, or the
     * engine snaps to fifty per cent every time the stick is released. */
    int throttle_relative;
} JoyMap;

typedef struct {
    PilotInput   pilot;
    CameraCtl    cam;
    SDL_GameController *pad;
    SDL_Joystick       *joy;    /* raw fallback when there is no mapping */
    JoyMap       map;
    SDL_Window  *win;           /* needed to confine the pointer */

    Stick        stick;
    int          mouse_stick;   /* pointer drives the stick */
    int          throttle_seen; /* an absolute throttle axis has been moved */

    /* On-screen controls.  Always live on a touchscreen; on the desktop they
     * are off unless --touch is given, which exists so the layout can be
     * looked at and flown with a pointer without an iPad in the room. */
    Touch        touch;
    int          touch_ui;

    int quit, paused, reset_ground, reset_air, reset_final, single_step;
    int screenshot, cycle_turb;
    int declutter;              /* HUD reduced to the essentials */
    int map_range_idx;          /* index into NAVMAP_RANGE_M; 0 is off */
    int fire_gun;               /* trigger held this frame  */
    int fire_missile;           /* pressed this frame       */
    int start_fight;            /* (re)start the engagement */
    int fire_flare;             /* countermeasure button held */
    int next_target;            /* designate the next bandit  */
    int mouse_look;
} Input;

/* Parse a --joy-axes argument: four comma-separated axis indices in the order
 * roll,pitch,yaw,throttle, each optionally prefixed with '-' to invert, and
 * optionally followed by ",rel" to integrate the throttle axis instead of
 * reading it absolutely.  "1,-0,3,2" is a common layout.  Returns 0 and leaves
 * the map untouched if the string does not parse. */
int joymap_parse(JoyMap *m, const char *spec);

/* The window is not optional: the pointer has to be confined to it while it is
 * flying the aeroplane, and text input has to be shut off on it. */
void input_init(Input *in, SDL_Window *win);
void input_close(Input *in);
void input_event(Input *in, const SDL_Event *ev);

/* `w` and `h` are the window size in points, needed to turn the cursor
 * position into an absolute stick deflection. */
void input_update(Input *in, double dt, int w, int h);

#endif

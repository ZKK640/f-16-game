/* Keyboard, pointer and gamepad, turned into pilot inputs.
 *
 * ---------------------------------------------------------------------------
 * WHY THIS FILE DISABLES TEXT INPUT, AND WHY IT USES SCANCODES
 *
 * SDL2 calls SDL_StartTextInput() for you during video initialisation, and
 * leaves it on.  On macOS that means every key press is handed to the input
 * method editor before the application ever sees it, and the IME behaves
 * exactly as it would in a text field:
 *
 *   - with a Chinese (or any composing) input method selected, W A S D open
 *     the candidate window, swallow the keys and hand back composed text;
 *   - with a Latin layout, holding a letter down -- which is what flying with
 *     a keyboard consists of -- triggers the press-and-hold accent panel
 *     instead of an auto-repeat;
 *   - dead keys on European layouts swallow the first press of a pair.
 *
 * From the pilot's seat all three look like "the system thinks I am typing".
 * SDL_StopTextInput() is the fix: it takes the window out of the IME's hands
 * entirely, so key events arrive as key events.  It is re-asserted on focus
 * gain because a window manager handing focus back can restart composition.
 *
 * The second half of the fix is to stop reading keysym.sym.  A sym is the
 * character the CURRENT LAYOUT produces, so on AZERTY the roll keys move, and
 * with some IMEs active the sym arrives as something else entirely.  A
 * scancode is the physical key, which is what a control binding actually
 * means.  SDL_GetKeyboardState() was already scancode-indexed; the discrete
 * keys now match it.
 *
 * Command-key chords are dropped rather than acted on, so Cmd-Q / Cmd-Tab /
 * Cmd-H do not also fire whatever the bare key is bound to on the way past.
 * ---------------------------------------------------------------------------
 */
#include "core/input.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

#define THROTTLE_RATE 0.55
#define SPDBRK_RATE   1.30      /* pilot's switch, not the actuator */

static double clamp1(double v) { return v < -1.0 ? -1.0 : (v > 1.0 ? 1.0 : v); }

/* Dead zone plus a squared response: fine control near centre, full authority
 * at the stops. */
static double pad_axis(SDL_GameController *p, SDL_GameControllerAxis a, double dead)
{
    double v = SDL_GameControllerGetAxis(p, a) / 32767.0;
    return stick_curve(v, dead, 0.35);
}

/* Everything that stops the operating system treating the flight controls as
 * typing.  Called at start-up and again whenever the window takes focus. */
static void keyboard_is_not_a_typewriter(void)
{
    SDL_StopTextInput();
    SDL_EventState(SDL_TEXTINPUT,   SDL_DISABLE);
    SDL_EventState(SDL_TEXTEDITING, SDL_DISABLE);
}

/* ---------------------------------------------------------------------------
 * RAW JOYSTICKS
 *
 * SDL_IsGameController() is true only for devices in SDL's mapping database,
 * which is a database of GAMEPADS -- Xbox, PlayStation, Switch.  No flight
 * stick is in it, no HOTAS throttle is in it, and no drone controller is in
 * it.  Opening only game controllers therefore ignores every device anyone
 * would actually want to fly with, and does it silently: the simulator prints
 * "controller: none detected" while a perfectly good stick sits enumerated on
 * the same USB bus.
 *
 * So: prefer a mapped gamepad when there is one, fall back to the raw joystick
 * interface when there is not, and let the pilot say which axis is which.
 * ------------------------------------------------------------------------ */

/* Encoded as (index + 1), sign carried, so 0 can mean unbound. */
static double joy_axis(SDL_Joystick *j, int enc, double dead)
{
    if (!j || enc == 0) return 0.0;
    int idx = (enc > 0 ? enc : -enc) - 1;
    if (idx >= SDL_JoystickNumAxes(j)) return 0.0;
    double v = SDL_JoystickGetAxis(j, idx) / 32767.0;
    if (enc < 0) v = -v;
    return stick_curve(v, dead, 0.35);
}

static void joymap_default(JoyMap *m)
{
    m->roll     =  1;    /* axis 0            */
    m->pitch    = -2;    /* axis 1, inverted  */
    m->yaw      =  4;    /* axis 3            */
    m->throttle =  3;    /* axis 2            */
    m->throttle_relative = 0;
}

int joymap_parse(JoyMap *m, const char *spec)
{
    if (!spec) return 0;
    JoyMap t;
    memset(&t, 0, sizeof t);
    int *field[4] = {&t.roll, &t.pitch, &t.yaw, &t.throttle};
    const char *p = spec;
    for (int i = 0; i < 4; ++i) {
        int neg = 0;
        while (*p == ' ') p++;
        if (*p == '-') { neg = 1; p++; }
        else if (*p == '+') p++;
        if (*p < '0' || *p > '9') return 0;
        int idx = 0;
        while (*p >= '0' && *p <= '9') idx = idx * 10 + (*p++ - '0');
        if (idx > 31) return 0;
        *field[i] = neg ? -(idx + 1) : (idx + 1);
        if (i < 3) {
            while (*p == ' ') p++;
            if (*p != ',') return 0;
            p++;
        }
    }
    while (*p == ' ' || *p == ',') p++;
    if (*p) {
        if (strncmp(p, "rel", 3) == 0) t.throttle_relative = 1;
        else if (strncmp(p, "abs", 3) != 0) return 0;
    }
    *m = t;
    return 1;
}

static void axis_name(char *out, size_t n, int enc)
{
    if (enc == 0) snprintf(out, n, "--");
    else snprintf(out, n, "%s%d", enc < 0 ? "-" : "", (enc < 0 ? -enc : enc) - 1);
}

static void open_raw_joystick(Input *in)
{
    for (int i = 0; i < SDL_NumJoysticks(); ++i) {
        if (SDL_IsGameController(i)) continue;      /* already handled */
        in->joy = SDL_JoystickOpen(i);
        if (!in->joy) continue;
        printf("joystick: %s  (VID %04x PID %04x, %d axes, %d buttons)\n",
               SDL_JoystickName(in->joy),
               SDL_JoystickGetVendor(in->joy), SDL_JoystickGetProduct(in->joy),
               SDL_JoystickNumAxes(in->joy), SDL_JoystickNumButtons(in->joy));
        char r[8], p[8], y[8], t[8];
        axis_name(r, sizeof r, in->map.roll);
        axis_name(p, sizeof p, in->map.pitch);
        axis_name(y, sizeof y, in->map.yaw);
        axis_name(t, sizeof t, in->map.throttle);
        printf("  no gamepad mapping for this device; raw axes "
               "roll %s  pitch %s  yaw %s  throttle %s%s\n"
               "  if that is wrong, run probe_input to see which axis is which,\n"
               "  then pass --joy-axes ROLL,PITCH,YAW,THROTTLE\n",
               r, p, y, t, in->map.throttle_relative ? " (integrated)" : "");
        return;
    }
}

void input_init(Input *in, SDL_Window *win)
{
    memset(in, 0, sizeof *in);
    joymap_default(&in->map);
    in->win = win;
    in->cam.mode = VIEW_CHASE;
    in->cam.dist = 28.0f;
    in->cam.pitch = 0.22f;
    in->cam.yaw = 2.4f;
    in->pilot.gear_down = 1;
    stick_reset(&in->stick);

    /* On a touchscreen there is no other way to fly, so the overlay is not
     * optional and not a mode. */
#if AB_GLES
    in->touch_ui = 1;
#endif
    touch_init(&in->touch, (float)in->pilot.throttle);

    keyboard_is_not_a_typewriter();

    for (int i = 0; i < SDL_NumJoysticks(); ++i) {
        if (SDL_IsGameController(i)) {
            in->pad = SDL_GameControllerOpen(i);
            if (in->pad) {
                SDL_Joystick *j = SDL_GameControllerGetJoystick(in->pad);
                printf("controller: %s  (VID %04x PID %04x)\n",
                       SDL_GameControllerName(in->pad),
                       SDL_JoystickGetVendor(j), SDL_JoystickGetProduct(j));
                break;
            }
        }
    }
    if (!in->pad) open_raw_joystick(in);
    if (!in->pad && !in->joy)
        printf("controller: none detected -- press M for mouse stick\n");
}

void input_close(Input *in)
{
    if (in->pad) SDL_GameControllerClose(in->pad);
    in->pad = NULL;
    if (in->joy) SDL_JoystickClose(in->joy);
    in->joy = NULL;
    if (in->win) SDL_SetWindowGrab(in->win, SDL_FALSE);
    SDL_ShowCursor(SDL_ENABLE);
}

/* The pointer is the stick, so it must not be able to walk off the window and
 * start clicking on whatever is behind the simulator.  Grabbing confines it to
 * the frame, which also means the stops are reachable: without this, full
 * right roll is "somewhere off the right of the screen" and the deflection
 * quietly stops increasing before the cursor gets there. */
static void set_mouse_stick(Input *in, int on)
{
    in->mouse_stick = on;
    if (in->win) SDL_SetWindowGrab(in->win, on ? SDL_TRUE : SDL_FALSE);
    /* Hide the pointer while it is the stick: an arrow drifting across the sky
     * is a distraction, and the HUD's stick box shows the deflection far more
     * usefully than the cursor does. */
    SDL_ShowCursor(on ? SDL_DISABLE : SDL_ENABLE);
    printf("mouse stick: %s\n", on ? "on (pointer confined to the window)" : "off");
}

void input_event(Input *in, const SDL_Event *ev)
{
    switch (ev->type) {
    case SDL_QUIT: in->quit = 1; break;
    case SDL_WINDOWEVENT:
        if (ev->window.event == SDL_WINDOWEVENT_FOCUS_GAINED) {
            keyboard_is_not_a_typewriter();
        } else if (ev->window.event == SDL_WINDOWEVENT_FOCUS_LOST) {
            /* Keys held when focus was lost never send their key-up.  Drop the
             * pointer grab too, or the cursor is trapped in a window that is
             * no longer listening. */
            in->mouse_look = 0;
            if (in->win) SDL_SetWindowGrab(in->win, SDL_FALSE);
            /* Same for fingers: switching apps mid-burst never delivers the
             * finger-up, and the gun stays firing when you come back. */
            touch_release_all(&in->touch);
        }
        break;

    /* tfinger x/y are already normalised 0..1 across the window with y down,
     * which is the convention touch.c takes. */
    case SDL_FINGERDOWN:
        if (in->touch_ui)
            touch_down(&in->touch, (long long)ev->tfinger.fingerId,
                       ev->tfinger.x, ev->tfinger.y);
        break;
    case SDL_FINGERMOTION:
        if (in->touch_ui)
            touch_move(&in->touch, (long long)ev->tfinger.fingerId,
                       ev->tfinger.x, ev->tfinger.y);
        break;
    case SDL_FINGERUP:
        if (in->touch_ui)
            touch_up(&in->touch, (long long)ev->tfinger.fingerId);
        break;
    case SDL_KEYDOWN:
        if (ev->key.repeat) break;
        /* Leave system chords to the system. */
        if (ev->key.keysym.mod & KMOD_GUI) break;
        switch (ev->key.keysym.scancode) {
        case SDL_SCANCODE_ESCAPE: in->quit = 1; break;
        /* SPACE is the trigger and P is pause.  That is the way round every
         * combat simulator has had it since they existed, and having the gun
         * anywhere else costs a fight every time you reach for it. */
        case SDL_SCANCODE_P:      in->paused = !in->paused; break;
        case SDL_SCANCODE_RETURN:
        case SDL_SCANCODE_KP_ENTER: in->fire_missile = 1; break;
        case SDL_SCANCODE_K:      in->start_fight = 1; break;
        case SDL_SCANCODE_TAB:    in->next_target = 1; break;
        case SDL_SCANCODE_PERIOD: in->single_step = 1; break;
        case SDL_SCANCODE_G:      in->pilot.gear_down = !in->pilot.gear_down; break;
        case SDL_SCANCODE_R:      in->reset_ground = 1; break;
        case SDL_SCANCODE_F12:    in->screenshot = 1; break;
        case SDL_SCANCODE_U:      in->cycle_turb = 1; break;
        case SDL_SCANCODE_H:      in->declutter = !in->declutter; break;
        case SDL_SCANCODE_Z:
            /* One key for both on/off and range: a map you cannot rescale is
             * either useless in the circuit or useless en route. */
            in->map_range_idx = (in->map_range_idx + 1) % NAVMAP_RANGES;
            if (in->map_range_idx == 0) printf("map: off\n");
            else printf("map: %.0f nm\n",
                        NAVMAP_RANGE_M[in->map_range_idx] / 1852.0);
            break;
        case SDL_SCANCODE_T:      in->reset_air = 1; break;
        case SDL_SCANCODE_Y:      in->reset_final = 1; break;
        case SDL_SCANCODE_M:      set_mouse_stick(in, !in->mouse_stick); break;
        case SDL_SCANCODE_N:
            /* Seat height, cycled.  Raising it is what makes the runway
             * visible over the panel on final. */
            in->cam.seat_up += SEAT_UP_STEP;
            if (in->cam.seat_up > SEAT_UP_MAX + 1e-4f) in->cam.seat_up = 0.0f;
            printf("seat: %+.0f cm\n", in->cam.seat_up * 100.0f);
            break;
        /* Throttle detents, straight off the quadrant. */
        case SDL_SCANCODE_1: in->pilot.throttle = 0.0;  break;
        case SDL_SCANCODE_2: in->pilot.throttle = 0.50; break;
        case SDL_SCANCODE_3: in->pilot.throttle = 0.77; break;   /* military */
        case SDL_SCANCODE_4: in->pilot.throttle = 1.00; break;   /* full AB */
        case SDL_SCANCODE_V:
            in->cam.mode = (ViewMode)((in->cam.mode + 1) % VIEW_COUNT);
            break;
        default: break;
        }
        break;
    case SDL_MOUSEBUTTONDOWN:
        if (ev->button.button == SDL_BUTTON_LEFT) in->mouse_look = 1;
        break;
    case SDL_MOUSEBUTTONUP:
        if (ev->button.button == SDL_BUTTON_LEFT) in->mouse_look = 0;
        break;
    case SDL_MOUSEMOTION:
        if (in->mouse_look && !in->mouse_stick && in->cam.mode == VIEW_ORBIT) {
            in->cam.yaw   -= ev->motion.xrel * 0.006f;
            in->cam.pitch += ev->motion.yrel * 0.006f;
            if (in->cam.pitch >  1.45f) in->cam.pitch =  1.45f;
            if (in->cam.pitch < -1.45f) in->cam.pitch = -1.45f;
        }
        break;
    case SDL_MOUSEWHEEL:
        in->cam.dist *= (ev->wheel.y > 0) ? 0.88f : 1.14f;
        if (in->cam.dist < 8.0f)   in->cam.dist = 8.0f;
        if (in->cam.dist > 400.0f) in->cam.dist = 400.0f;
        break;
    case SDL_CONTROLLERDEVICEADDED:
        if (!in->pad) {
            in->pad = SDL_GameControllerOpen(ev->cdevice.which);
            if (in->pad) {
                printf("controller attached: %s\n",
                       SDL_GameControllerName(in->pad));
                /* A mapped gamepad beats a raw one; drop the fallback. */
                if (in->joy) { SDL_JoystickClose(in->joy); in->joy = NULL; }
            }
        }
        break;
    case SDL_CONTROLLERDEVICEREMOVED:
        if (in->pad) { SDL_GameControllerClose(in->pad); in->pad = NULL; }
        break;
    case SDL_JOYDEVICEADDED:
        if (!in->pad && !in->joy) open_raw_joystick(in);
        break;
    case SDL_JOYDEVICEREMOVED:
        if (in->joy && ev->jdevice.which ==
            SDL_JoystickInstanceID(in->joy)) {
            printf("joystick removed\n");
            SDL_JoystickClose(in->joy);
            in->joy = NULL;
        }
        break;
    default: break;
    }
}

void input_update(Input *in, double dt, int w, int h)
{
    const Uint8 *k = SDL_GetKeyboardState(NULL);

    StickKeys sk;
    memset(&sk, 0, sizeof sk);
    sk.pitch_dn = k[SDL_SCANCODE_S] || k[SDL_SCANCODE_DOWN];   /* pull */
    sk.pitch_up = k[SDL_SCANCODE_W] || k[SDL_SCANCODE_UP];     /* push */
    sk.roll_r   = k[SDL_SCANCODE_D] || k[SDL_SCANCODE_RIGHT];
    sk.roll_l   = k[SDL_SCANCODE_A] || k[SDL_SCANCODE_LEFT];
    sk.yaw_r    = k[SDL_SCANCODE_E];
    sk.yaw_l    = k[SDL_SCANCODE_Q];
    sk.trim_up  = k[SDL_SCANCODE_RIGHTBRACKET];
    sk.trim_dn  = k[SDL_SCANCODE_LEFTBRACKET];
    sk.trim_zero= k[SDL_SCANCODE_BACKSLASH];
    sk.fine     = k[SDL_SCANCODE_LALT] || k[SDL_SCANCODE_RALT];
    sk.center   = k[SDL_SCANCODE_X];

    /* ---------------------------------------------------------- the glass */
    if (in->touch_ui && w > 0 && h > 0) {
        Touch *t = &in->touch;
        touch_set_aspect(t, (float)w / (float)h);

        if (t->held & (1u << TB_TRIM_UP))   sk.trim_up   = 1;
        if (t->held & (1u << TB_TRIM_DN))   sk.trim_dn   = 1;
        if (t->held & (1u << TB_TRIM_ZERO)) sk.trim_zero = 1;

        /* The on-screen stick rides the pointer path rather than a fourth
         * one of its own: a thumb on glass and a mouse are the same device
         * as far as the flight controls are concerned -- an absolute
         * position, held where it is put -- and that path is already shaped
         * and already tuned. */
        if (t->stick_active) {
            sk.mouse_mode = 1;
            sk.mouse_x = t->stick_x;
            sk.mouse_y = t->stick_y;
        }
    }

    if (in->mouse_stick && w > 0 && h > 0) {
        int mx, my;
        SDL_GetMouseState(&mx, &my);
        sk.mouse_mode = 1;
        sk.mouse_x =  ((double)mx / w) * 2.0 - 1.0;
        sk.mouse_y = -(((double)my / h) * 2.0 - 1.0);   /* screen y grows down */
    }

    stick_update(&in->stick, &sk, dt);

    /* Throttle on two sets of keys.  Shift and control work, but they are
     * also the keys macOS watches for Sticky Keys and for its own chords, and
     * a throttle is something you hold for tens of seconds at a time -- so
     * plain +/- and the page keys do the same job without a modifier ever
     * being held down. */
    if (k[SDL_SCANCODE_LSHIFT] || k[SDL_SCANCODE_RSHIFT]
        || k[SDL_SCANCODE_EQUALS] || k[SDL_SCANCODE_PAGEUP])
        in->pilot.throttle += THROTTLE_RATE * dt;
    if (k[SDL_SCANCODE_LCTRL] || k[SDL_SCANCODE_RCTRL]
        || k[SDL_SCANCODE_MINUS] || k[SDL_SCANCODE_PAGEDOWN])
        in->pilot.throttle -= THROTTLE_RATE * dt;

    in->pilot.brake = k[SDL_SCANCODE_B] ? 1.0 : 0.0;
    in->fire_gun = k[SDL_SCANCODE_SPACE] ? 1 : 0;
    in->fire_flare = k[SDL_SCANCODE_L] ? 1 : 0;

    /* Speed brake: F opens, C closes, and it STAYS where it is left.  That is
     * how the real thumb switch behaves -- it is a three-position momentary
     * switch, not a spring-loaded lever -- and it is the difference between
     * being able to set a glide path and having to hold a key down through the
     * whole approach. */
    if (k[SDL_SCANCODE_F]) in->pilot.speedbrake += SPDBRK_RATE * dt;
    if (k[SDL_SCANCODE_C]) in->pilot.speedbrake -= SPDBRK_RATE * dt;

    double p = in->stick.pitch, r = in->stick.roll, y = in->stick.yaw;

    /* A controller, when present, overrides everything on any axis it is
     * actually deflecting. */
    if (in->pad) {
        double gp = -pad_axis(in->pad, SDL_CONTROLLER_AXIS_RIGHTY, 0.10);
        double gr =  pad_axis(in->pad, SDL_CONTROLLER_AXIS_RIGHTX, 0.10);
        double lt = SDL_GameControllerGetAxis(in->pad, SDL_CONTROLLER_AXIS_TRIGGERLEFT)  / 32767.0;
        double rt = SDL_GameControllerGetAxis(in->pad, SDL_CONTROLLER_AXIS_TRIGGERRIGHT) / 32767.0;
        double gy = rt - lt;
        if (gp != 0.0 || gr != 0.0) {
            p = gp + in->stick.trim;
            r = gr;
            in->stick.source = STICK_SRC_PAD;
        }
        if (fabs(gy) > 0.02) y = gy;

        double th = -SDL_GameControllerGetAxis(in->pad, SDL_CONTROLLER_AXIS_LEFTY) / 32767.0;
        if (fabs(th) > 0.12) in->pilot.throttle = (th + 1.0) * 0.5;
        if (SDL_GameControllerGetButton(in->pad, SDL_CONTROLLER_BUTTON_A))
            in->pilot.brake = 1.0;
        if (rt > 0.55) in->fire_gun = 1;          /* right trigger is the trigger */
        if (SDL_GameControllerGetButton(in->pad, SDL_CONTROLLER_BUTTON_B))
            in->fire_missile = 1;
        if (SDL_GameControllerGetButton(in->pad, SDL_CONTROLLER_BUTTON_X))
            in->fire_flare = 1;
        if (SDL_GameControllerGetButton(in->pad, SDL_CONTROLLER_BUTTON_Y))
            in->next_target = 1;
        if (SDL_GameControllerGetButton(in->pad, SDL_CONTROLLER_BUTTON_RIGHTSHOULDER))
            in->pilot.speedbrake += SPDBRK_RATE * dt;
        if (SDL_GameControllerGetButton(in->pad, SDL_CONTROLLER_BUTTON_LEFTSHOULDER))
            in->pilot.speedbrake -= SPDBRK_RATE * dt;
    }

    /* Raw joystick, when there is no gamepad mapping.  Same override rule as
     * the gamepad: it takes an axis only while it is actually deflecting it,
     * so the keyboard stays live alongside. */
    if (in->joy) {
        double jp = joy_axis(in->joy, in->map.pitch, 0.08);
        double jr = joy_axis(in->joy, in->map.roll,  0.08);
        double jy = joy_axis(in->joy, in->map.yaw,   0.10);
        if (jp != 0.0 || jr != 0.0) {
            p = jp + in->stick.trim;
            r = jr;
            in->stick.source = STICK_SRC_PAD;
        }
        if (jy != 0.0) y = jy;

        if (in->map.throttle != 0) {
            int idx = (in->map.throttle > 0 ? in->map.throttle : -in->map.throttle) - 1;
            if (idx < SDL_JoystickNumAxes(in->joy)) {
                double raw = SDL_JoystickGetAxis(in->joy, idx) / 32767.0;
                if (in->map.throttle < 0) raw = -raw;
                if (in->map.throttle_relative) {
                    /* Spring-centred lever: deflection is a RATE.  Reading it
                     * absolutely would peg the throttle at fifty per cent the
                     * moment the stick is let go. */
                    if (fabs(raw) > 0.10)
                        in->pilot.throttle += raw * THROTTLE_RATE * dt;
                } else if (fabs(raw) > 0.02 || in->throttle_seen) {
                    /* A real throttle lever sits wherever it was left, so it
                     * has to be obeyed even at zero -- but only once it has
                     * been moved, or a centred unused axis would hold the
                     * engine at fifty per cent from start-up. */
                    in->throttle_seen = 1;
                    in->pilot.throttle = (raw + 1.0) * 0.5;
                }
            }
        }
    }

    /* ------------------------------------------------ the glass, continued
     * Applied after the controller and the joystick so that on a tablet -- the
     * one place where there is usually neither -- the glass has the last word.
     * Each control is taken only while it is actually being touched, which is
     * the same override rule the gamepad follows, so a Bluetooth keyboard or
     * a paired controller stays live alongside the overlay rather than
     * fighting it. */
    if (in->touch_ui) {
        Touch *t = &in->touch;

        if (t->throttle_active) in->pilot.throttle = t->throttle_val;
        else                    t->throttle_val = (float)in->pilot.throttle;

        if (t->rudder_active && t->rudder_val != 0.0f) y = t->rudder_val;

        if (t->held & (1u << TB_GUN))   in->fire_gun = 1;
        if (t->held & (1u << TB_FLARE)) in->fire_flare = 1;
        if (t->held & (1u << TB_BRAKE)) in->pilot.brake = 1.0;
        if (t->held & (1u << TB_SB_OPEN))  in->pilot.speedbrake += SPDBRK_RATE * dt;
        if (t->held & (1u << TB_SB_CLOSE)) in->pilot.speedbrake -= SPDBRK_RATE * dt;

        if (t->pressed & (1u << TB_MISSILE)) in->fire_missile = 1;
        if (t->pressed & (1u << TB_TARGET))  in->next_target = 1;
        if (t->pressed & (1u << TB_FIGHT))   in->start_fight = 1;
        if (t->pressed & (1u << TB_RESET))   in->reset_ground = 1;
        if (t->pressed & (1u << TB_GEAR))  in->pilot.gear_down = !in->pilot.gear_down;
        if (t->pressed & (1u << TB_PAUSE)) in->paused = !in->paused;
        if (t->pressed & (1u << TB_VIEW))
            in->cam.mode = (ViewMode)((in->cam.mode + 1) % VIEW_COUNT);
        if (t->pressed & (1u << TB_MAP))
            in->map_range_idx = (in->map_range_idx + 1) % NAVMAP_RANGES;

        touch_end_frame(t);
    }

    if (in->pilot.throttle < 0.0) in->pilot.throttle = 0.0;
    if (in->pilot.throttle > 1.0) in->pilot.throttle = 1.0;
    if (in->pilot.speedbrake < 0.0) in->pilot.speedbrake = 0.0;
    if (in->pilot.speedbrake > 1.0) in->pilot.speedbrake = 1.0;

    in->pilot.stick_pitch = clamp1(p);
    in->pilot.stick_roll  = clamp1(r);
    in->pilot.pedal       = clamp1(y);
    /* Nose wheel steering wants far more resolution than the rudder does --
     * taxiing with a rudder-sized gain makes the aircraft weave.  The
     * authority schedule with groundspeed lives in gear.c, where the speed is
     * actually known. */
    in->pilot.steer       = clamp1(y) * 0.55;
}

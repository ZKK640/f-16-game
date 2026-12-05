/* AFTERBURNER -- F-16 flight simulator.
 *
 * Physics runs at a fixed 120 Hz regardless of frame rate.  This is not
 * tidiness: the ground reaction model is stiff (290 kN/m struts) and a
 * variable step lets it go unstable on a frame hitch, which looks like the
 * aircraft spontaneously launching itself off the runway.
 */
#include <SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>

#include "render/gl.h"
#include "render/renderer.h"
#include "core/input.h"
#include "core/util.h"
#include "core/config.h"
#include "physics/flightmodel.h"
#include "physics/trim.h"
#include "world/heightfield.h"
#include "combat/combat.h"

#include "stb_image_write.h"

#define PHYS_HZ   120.0
#define PHYS_DT   (1.0 / PHYS_HZ)
/* Where "reset to final" puts you: 4 nm out is about 90 seconds of flying at
 * approach speed, which is long enough to settle on the glide path and short
 * enough that a botched one can be tried again straight away. */
#define FINAL_APPROACH_M 7400.0

#define MAX_CATCHUP 8        /* never simulate more than this many steps in
                              * one frame; better to run slow than to spiral */

/* Read the framebuffer back and write it out.  Bound to F12, and used by
 * --shot so the renderer can be verified without anyone having to look at a
 * window -- which matters when the sim is driven from a script or over a
 * connection with no display attached. */
static void save_screenshot(int w, int h, const char *path)
{
    /* RGBA, not RGB: GL_RGBA/GL_UNSIGNED_BYTE is the one combination ES 3.0
     * guarantees glReadPixels will accept.  Everything else is up to the
     * implementation, and a rejected read is a GL_INVALID_OPERATION and a
     * screenshot full of uninitialised heap. */
    unsigned char *px = malloc((size_t)w * h * 4);
    if (!px) return;
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px);
    /* GL hands back bottom-up rows. */
    stbi_flip_vertically_on_write(1);
    if (stbi_write_png(path, w, h, 4, px, w * 4))
        printf("screenshot: %s (%dx%d)\n", path, w, h);
    else
        fprintf(stderr, "screenshot failed: %s\n", path);
    free(px);
}

static void place_on_runway(Aircraft *ac)
{
    aircraft_init(ac);
    /* South end of the runway, lined up on the centreline, facing north. */
    ac->s.pos = v3(-RUNWAY_HALF_LENGTH + 250.0, 0.0, -(GEAR_CONTACT_Z - 0.14));
    ac->s.vel = v3(0, 0, 0);
    ac->s.att = quat_from_euler(0.0, 0.0, 0.0);
    ac->s.omega = v3(0, 0, 0);
    ac->s.gear = 1.0;
    ac->s.power = 20.0;
    ac->ground_z = -hf_height((float)ac->s.pos.x, (float)ac->s.pos.y);
    fcs_init(&ac->fcs);
    gear_init(&ac->gearstate);
}

static void place_in_flight(Aircraft *ac, PilotInput *pilot)
{
    TrimResult t;
    if (!trim_level(ac, 3000.0, 250.0, &t)) {
        fprintf(stderr, "trim failed, staying put\n");
        return;
    }
    ac->s.pos.x = -12000.0;
    ac->s.pos.y = 0.0;
    /* Hand the trim solution to the pilot inputs as well.  Leaving the
     * throttle where it was means the engine immediately spools away from the
     * trim point and the aircraft decelerates out of the condition it was
     * just carefully trimmed for. */
    pilot->throttle = t.throttle;
    pilot->gear_down = 0;
    ac->crashed = CRASH_NONE;
    pilot->stick_pitch = pilot->stick_roll = pilot->pedal = 0.0;
    printf("trimmed: alpha %.2f deg, stabilator %.2f deg, throttle %.0f%%\n",
           t.alpha_deg, t.de_deg, t.throttle * 100.0);
}

/* Put the aircraft on final, gear down, on speed, on a three degree path.
 *
 * Landing is the hardest thing in the aeroplane and it was previously only
 * reachable by flying a whole circuit to get one attempt at it.  Practising it
 * needs the approach itself repeatable, which is what this is for.
 *
 * On speed means the AOA the aircraft is actually flown at on final, so the
 * speed is solved for rather than assumed: trim at a guessed speed and the
 * approach starts off-condition and the pilot spends the first twenty seconds
 * fixing it instead of flying it.
 */
static void place_on_final(Aircraft *ac, PilotInput *pilot, double dist_m)
{
    const double gamma = -APPROACH_GLIDE_DEG;
    double alt = (dist_m + APPROACH_AIM_M) * tan(APPROACH_GLIDE_DEG * DEG_TO_RAD);

    /* Bisect on speed for the on-speed angle of attack.  More speed is less
     * alpha, so the bracket closes the way round it looks. */
    double lo = 110.0 * KT_TO_MS, hi = 240.0 * KT_TO_MS, v = 0.0;
    TrimResult t;
    memset(&t, 0, sizeof t);
    int ok = 0;
    for (int i = 0; i < 34; ++i) {
        v = 0.5 * (lo + hi);
        TrimResult ti;
        if (!trim_level(ac, alt, v, &ti)) break;
        ok = 1;
        t = ti;
        if (ti.alpha_deg > F16_AOA_ONSPEED) lo = v; else hi = v;
    }
    if (!ok) { fprintf(stderr, "no approach trim, staying put\n"); return; }

    aircraft_init(ac);
    double a = t.alpha_deg * DEG_TO_RAD;
    ac->s.pos = v3(-RUNWAY_HALF_LENGTH - dist_m, 0.0, -alt);
    /* Pitch attitude is the flight path plus the angle of attack -- that
     * identity is the whole reason the flight path marker sits where it does on
     * the HUD, and getting it wrong here starts the approach with a lurch. */
    ac->s.att = quat_from_euler(0.0, (t.alpha_deg + gamma) * DEG_TO_RAD, 0.0);
    ac->s.vel = v3(v * cos(a), 0.0, v * sin(a));
    ac->s.omega = v3(0, 0, 0);
    ac->s.gear = 1.0;
    ac->s.de = t.de_deg;
    ac->s.power = engine_power_command(t.throttle);
    ac->ground_z = -hf_height((float)ac->s.pos.x, (float)ac->s.pos.y);
    ac->crashed = CRASH_NONE;
    fcs_init(&ac->fcs);
    fcs_preload(&ac->fcs, t.de_deg, t.alpha_deg);
    gear_init(&ac->gearstate);
    ac->wow = 0;

    pilot->gear_down = 1;
    pilot->speedbrake = 0.0;
    pilot->stick_pitch = pilot->stick_roll = pilot->pedal = 0.0;
    /* The gear is down and the aircraft is descending, so the level-flight trim
     * throttle is the wrong number in two directions at once.  Descending at
     * three degrees is worth roughly five per cent of the weight in thrust, and
     * the gear costs about the same again; near enough cancels, so the trim
     * value is a good enough starting point to fly from. */
    pilot->throttle = t.throttle;
    aircraft_refresh_derived(ac, pilot);

    printf("on final: %.1f nm, %.0f ft, %.0f kt, alpha %.1f deg, throttle %.0f%%\n",
           dist_m / 1852.0, alt * M_TO_FT, ac->cas / KT_TO_MS,
           ac->alpha_deg, pilot->throttle * 100.0);
}

int main(int argc, char **argv)
{
    /* Line buffering: launched as a bundle the stdout is a pipe, and block
     * buffering swallows the model validation report -- which is exactly the
     * output worth reading when something is wrong. */
    setvbuf(stdout, NULL, _IOLBF, 0);

#if AB_GLES
    /* A sideloaded app has no console attached to anybody.  Every reason this
     * might fail to start -- a shader the driver would not compile, a model
     * that did not load, a framebuffer that came back incomplete -- is already
     * printed; it just has nowhere to go, so the whole thing looks like an
     * icon that flashes and dies.  Put it in Documents, which the Info.plist
     * opts into file sharing so it can be pulled off with Finder or the Files
     * app without a debugger anywhere in sight.
     *
     * One descriptor for both streams rather than two FILE*s on one path: two
     * would each keep their own offset and overwrite each other's lines, which
     * would lose exactly the interleaving that says what happened before the
     * failure. */
    {
        const char *home = getenv("HOME");
        char logp[1024];
        if (home) {
            snprintf(logp, sizeof logp, "%s/Documents/afterburner.log", home);
            if (freopen(logp, "w", stderr)) {
                setvbuf(stderr, NULL, _IOLBF, 0);
                dup2(fileno(stderr), fileno(stdout));
                setvbuf(stdout, NULL, _IOLBF, 0);
            }
        }
    }
#endif

    const char *shot_path = NULL;
    double shot_at = 2.0;
    int start_air = 0, start_final = 0, start_view = -1, novsync = 0;
    int force_touch = 0;
    int win_w0 = 1280, win_h0 = 720;
    double final_nm = FINAL_APPROACH_M / 1852.0;
    float seat_cm = 0.0f;
    const char *joy_axes = NULL;
    int map_idx = 0;
    double throttle0 = -1.0;
    int fight_n = 0;
    double fight_skill = 0.75;
    int fight_setup = 0;
    int fight_waves = 0, fight_guns = 0;
    float render_scale = RENDER_SCALE_DEFAULT;
    float cam_yaw = 1e9f, cam_pitch = 1e9f, cam_dist = 0.0f;
    for (int i = 1; i < argc; ++i) {
        if      (!strcmp(argv[i], "--shot")      && i+1 < argc) shot_path = argv[++i];
        else if (!strcmp(argv[i], "--shot-time") && i+1 < argc) shot_at = atof(argv[++i]);
        else if (!strcmp(argv[i], "--air"))                     start_air = 1;
        else if (!strcmp(argv[i], "--final")) {
            start_final = 1;
            /* Optional distance in nautical miles, so a specific point on the
             * approach can be set up directly. */
            if (i+1 < argc && argv[i+1][0] != '-') final_nm = atof(argv[++i]);
        }
        else if (!strcmp(argv[i], "--view")      && i+1 < argc) start_view = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--cam-yaw")   && i+1 < argc) cam_yaw = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--cam-pitch") && i+1 < argc) cam_pitch = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--cam-dist")  && i+1 < argc) cam_dist = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--seat")      && i+1 < argc) seat_cm = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--joy-axes") && i+1 < argc) joy_axes = argv[++i];
        else if (!strcmp(argv[i], "--map")       && i+1 < argc) map_idx = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--throttle")  && i+1 < argc) throttle0 = atof(argv[++i]);
        else if (!strcmp(argv[i], "--fight")) {
            fight_n = 1;
            if (i+1 < argc && argv[i+1][0] != '-') fight_n = atoi(argv[++i]);
        }
        else if (!strcmp(argv[i], "--skill")     && i+1 < argc) fight_skill = atof(argv[++i]);
        else if (!strcmp(argv[i], "--setup")     && i+1 < argc) fight_setup = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--waves"))                   fight_waves = 1;
        else if (!strcmp(argv[i], "--guns"))                    fight_guns = 1;
        else if (!strcmp(argv[i], "--novsync"))                 novsync = 1;
        else if (!strcmp(argv[i], "--touch"))                   force_touch = 1;
        /* The on-screen layout is anchored to the edges, so checking it means
         * checking it at the target's aspect ratio -- 4:3-ish on a tablet, not
         * the 16:9 this window happens to open at. */
        else if (!strcmp(argv[i], "--size") && i+1 < argc) {
            int sw, sh;
            /* Both or neither: a half-parsed "1024" would otherwise leave the
             * height holding whatever sscanf did not write. */
            if (sscanf(argv[++i], "%dx%d", &sw, &sh) == 2 && sw > 0 && sh > 0) {
                win_w0 = sw; win_h0 = sh;
            } else {
                fprintf(stderr, "--size: expected WxH, e.g. 1194x834\n");
            }
        }
        else if (!strcmp(argv[i], "--render-scale") && i+1 < argc) render_scale = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--help")) {
            printf("afterburner [--air|--final [NM]] [--view 0|1|2] [--shot out.png] [--shot-time SEC]\n"
                   "            [--cam-yaw RAD] [--cam-pitch RAD] [--cam-dist M]\n"
                   "            [--novsync] [--render-scale 0.4..1.0] [--seat CM]\n"
                   "            [--joy-axes ROLL,PITCH,YAW,THROTTLE[,rel]] [--map 0..3]\n"
                   "            [--throttle 0..1] [--fight [N]] [--skill 0..1] [--setup 0..3]\n"
                   "            [--waves] [--guns] [--touch] [--size WxH]\n");
            return 0;
        }
    }

#if AB_GLES
    /* Landscape only, and set before video init or the first window comes up
     * in whatever orientation the device happens to be held in. */
    SDL_SetHint(SDL_HINT_ORIENTATIONS, "LandscapeLeft LandscapeRight");
    /* SDL synthesises mouse events from touches by default.  Here that means
     * every tap on the glass also arrives as a left click, which the orbit
     * camera reads as a drag -- so the view swings around whenever the gun is
     * fired. */
    SDL_SetHint(SDL_HINT_TOUCH_MOUSE_EVENTS, "0");
#else
    /* The mirror image, for --touch: let the pointer stand in for a finger so
     * the overlay can be laid out and flown on the desktop.  One contact
     * only, so it checks the layout and the plumbing, not the multi-touch. */
    if (force_touch) SDL_SetHint(SDL_HINT_MOUSE_TOUCH_EVENTS, "1");
#endif

    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMECONTROLLER) != 0) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }

#if AB_GLES
    /* The assets ride inside the .app bundle; SDL_GetBasePath() is where the
     * bundle's resources landed.  Has to happen before anything loads. */
    {
        char *base = SDL_GetBasePath();
        if (base) {
            char root[1024];
            snprintf(root, sizeof root, "%sassets", base);
            assets_set_root(root);
            SDL_free(base);
        } else {
            fprintf(stderr, "SDL_GetBasePath: %s\n", SDL_GetError());
        }
    }
#endif

#if AB_GLES
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
#else
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
#endif
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
#if AB_GLES
    /* 4x on a tiler: multisample resolve happens in tile memory and never
     * touches main memory, so the HUD's thin lines get proper coverage for
     * far less than the same setting costs an immediate-mode desktop GPU. */
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 4);
#else
    /* 2x MSAA only: the HUD is all thin lines and needs some coverage, but
     * this GPU cannot afford 4x at 720p. */
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 2);
#endif

#if AB_GLES
    /* Fullscreen at the display's own size; there is no window to size on a
     * tablet, and SDL_WINDOW_FULLSCREEN with 0x0 takes the whole screen.
     * --size is what checks this layout at a tablet's aspect ratio ON the
     * desktop, so on the tablet itself it has nothing to do. */
    (void)win_w0; (void)win_h0;
    SDL_Window *win = SDL_CreateWindow(
        "AFTERBURNER", 0, 0, 0, 0,
        SDL_WINDOW_OPENGL | SDL_WINDOW_FULLSCREEN | SDL_WINDOW_ALLOW_HIGHDPI |
        SDL_WINDOW_BORDERLESS);
#else
    SDL_Window *win = SDL_CreateWindow(
        "AFTERBURNER", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        win_w0, win_h0,
        SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI);
#endif
    if (!win) { fprintf(stderr, "window: %s\n", SDL_GetError()); return 1; }

    SDL_GLContext ctx = SDL_GL_CreateContext(win);
    if (!ctx) { fprintf(stderr, "gl context: %s\n", SDL_GetError()); return 1; }
    SDL_GL_MakeCurrent(win, ctx);
    /* Vsync on by default.  --novsync exists so the renderer's actual cost can
     * be measured: locked to 60 Hz, a change that halves the frame budget and
     * a change that does nothing are indistinguishable. */
    SDL_GL_SetSwapInterval(novsync ? 0 : 1);

    printf("GL %s | %s\n", glGetString(GL_VERSION), glGetString(GL_RENDERER));

    Renderer rr;
    if (!renderer_init(&rr, asset_path("models/f16/scene.gltf"), render_scale)) {
        fprintf(stderr, "renderer init failed\n");
        return 1;
    }

    Input in;
    input_init(&in, win);
    if (force_touch) in.touch_ui = 1;
    if (joy_axes && !joymap_parse(&in.map, joy_axes))
        fprintf(stderr, "--joy-axes: could not parse \"%s\"; expected four "
                        "indices like 0,-1,3,2 with an optional ,rel\n", joy_axes);

    Aircraft ac;
    place_on_runway(&ac);
    if (start_air) place_in_flight(&ac, &in.pilot);
    if (start_final) place_on_final(&ac, &in.pilot, final_nm * 1852.0);
    if (start_view >= 0 && start_view < VIEW_COUNT) in.cam.mode = (ViewMode)start_view;
    if (cam_yaw   < 1e8f) in.cam.yaw   = cam_yaw;
    if (cam_pitch < 1e8f) in.cam.pitch = cam_pitch;
    if (cam_dist  > 0.0f) in.cam.dist  = cam_dist;
    in.map_range_idx = ((map_idx % NAVMAP_RANGES) + NAVMAP_RANGES) % NAVMAP_RANGES;
    if (throttle0 >= 0.0) {
        in.pilot.throttle = throttle0 > 1.0 ? 1.0 : throttle0;
        ac.s.power = engine_power_command(in.pilot.throttle);
    }
    in.cam.seat_up = seat_cm * 0.01f;
    if (in.cam.seat_up > SEAT_UP_MAX) in.cam.seat_up = SEAT_UP_MAX;
    if (in.cam.seat_up < 0.0f)        in.cam.seat_up = 0.0f;

    Combat combat;
    combat_init(&combat);
    combat.opt_waves = fight_waves;
    combat.opt_guns = fight_guns;
    if (fight_n > 0)
        combat_start(&combat, &ac, fight_n, fight_skill,
                     (FightSetup)(fight_setup % SETUP_COUNT));

    printf("\ncontrols\n"
           "  W/S or up/down   stick fore and aft (S = pull)\n"
           "  A/D or left/right  roll\n"
           "  Q/E              rudder and nose wheel steering\n"
           "  +/- or shift/ctrl  throttle up and down (AB past 77%%)\n"
           "  F / C            speed brake open / close\n"
           "  B                wheel brakes\n"
           "  G                landing gear\n"
           "  V                chase / cockpit / orbit view\n"
           "  R                reset to the runway    T  reset to trimmed flight\n"
           "  Y                reset to a 4 nm final -- gear down, on speed, on path\n"
           "  M                mouse stick (absolute) -- best without a joystick\n"
           "  1/2/3/4          throttle: idle / 50%% / military / full AB\n"
           "  [ ] \\            pitch trim down / up / clear\n"
           "  alt              fine control      X  centre the stick\n"
           "  N                seat height -- raise it to see over the nose on final\n"
           "  Z                moving map: off / 4 / 11 / 27 nm\n"
           "  H                declutter the HUD\n"
           "  U                turbulence: off / light / moderate / severe\n"
           "  space            GUN        return  launch a missile\n"
           "  L                flares     tab  designate the next bandit\n"
           "  K                next engagement (cycles four entry setups)\n"
           "  P                pause      .  single step      esc  quit\n\n");

    double accum = 0.0;
    double prev = now_seconds();
    double sim_time = 0.0;
    double fps_t = prev; int fps_n = 0;
    int win_w = 1280, win_h = 720;
    SDL_GetWindowSize(win, &win_w, &win_h);
    int backgrounded = 0;

    while (!in.quit) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            /* iOS suspends an app that is not on screen, and kills one that
             * keeps drawing after it has been told it is going away.  Stop the
             * loop dead until we are back, and drop every finger on the way
             * out: the finger-up events for whatever was being held never
             * arrive, so the gun would still be firing on return. */
            if (ev.type == SDL_APP_WILLENTERBACKGROUND) {
                backgrounded = 1;
                in.paused = 1;
                touch_release_all(&in.touch);
            } else if (ev.type == SDL_APP_DIDENTERFOREGROUND) {
                backgrounded = 0;
                prev = now_seconds();     /* do not simulate the time away */
            }
            input_event(&in, &ev);
        }
        if (backgrounded) { SDL_WaitEventTimeout(NULL, 100); continue; }

        double now = now_seconds();
        double frame = now - prev;
        prev = now;
        if (frame > 0.25) frame = 0.25;      /* after a stall, do not catch up */

        input_update(&in, frame, win_w, win_h);

        /* Resets rebuild the aircraft from scratch, which would also reset
         * the weather.  Carry the pilot's turbulence choice across. */
        if (in.start_fight) {
            /* Each press is a different fight.  One entry geometry, however
             * well made, is one fight -- and after the third time you know
             * exactly what the merge will look like. */
            fight_n = fight_n > 0 ? fight_n : 1;
            combat_start(&combat, &ac, fight_n, fight_skill,
                         (FightSetup)(fight_setup % SETUP_COUNT));
            fight_setup++;
            in.start_fight = 0;
        }
        if (in.reset_ground || in.reset_air || in.reset_final) {
            TurbLevel keep = ac.turb.level;
            if (in.reset_final) {
                place_on_final(&ac, &in.pilot, FINAL_APPROACH_M);
            } else if (in.reset_ground) {
                place_on_runway(&ac);
                in.pilot.throttle = 0.0;
                in.pilot.gear_down = 1;
                in.pilot.speedbrake = 0.0;
            } else {
                place_in_flight(&ac, &in.pilot);
            }
            turb_init(&ac.turb, 0x5EED1234ULL, keep);
            in.reset_ground = in.reset_air = in.reset_final = 0;
            if (combat.active)
                combat_start(&combat, &ac, combat.nbandit, fight_skill,
                             (FightSetup)(fight_setup % SETUP_COUNT));
            accum = 0.0;
        }
        if (in.cycle_turb) {
            TurbLevel lv = (TurbLevel)((ac.turb.level + 1) % 4);
            turb_init(&ac.turb, 0x5EED1234ULL, lv);
            printf("turbulence: %s\n",
                   lv == TURB_OFF ? "off" : lv == TURB_LIGHT ? "light"
                   : lv == TURB_MODERATE ? "moderate" : "severe");
            in.cycle_turb = 0;
        }

        int steps = 0;
        if (!in.paused || in.single_step) {
            accum += in.single_step ? PHYS_DT : frame;
            in.single_step = 0;
            while (accum >= PHYS_DT && steps < MAX_CATCHUP) {
                ac.ground_z = -hf_height((float)ac.s.pos.x, (float)ac.s.pos.y);
                aircraft_update(&ac, &in.pilot, PHYS_DT);
                /* The engagement runs inside the same fixed-step loop, so a
                 * missile and the aeroplane it is chasing are always integrated
                 * over the same interval.  Stepping it on the frame instead
                 * would make every intercept depend on the frame rate. */
                combat.player_wants_gun = in.fire_gun;
                combat.player_wants_flare = in.fire_flare;
                if (in.next_target) { combat.want_next_target = 1; in.next_target = 0; }
                if (in.fire_missile) { combat.player_wants_missile = 1; in.fire_missile = 0; }
                combat_step(&combat, &ac, PHYS_DT);
                sim_time += PHYS_DT;
                accum -= PHYS_DT;
                steps++;
            }
            if (steps >= MAX_CATCHUP) accum = 0.0;
        } else {
            aircraft_refresh_derived(&ac, &in.pilot);
        }

        int w, h;
        SDL_GL_GetDrawableSize(win, &w, &h);
        SDL_GetWindowSize(win, &win_w, &win_h);

        HudInfo hi;
        memset(&hi, 0, sizeof hi);
        hi.paused = in.paused;
        hi.declutter = in.declutter;
        hi.sim_time = sim_time;
        hi.stick_pitch = in.stick.pitch;
        hi.stick_roll  = in.stick.roll;
        hi.stick_yaw   = in.stick.yaw;
        hi.stick_trim  = in.stick.trim;
        hi.stick_source = in.stick.source;
        hi.turb_level = (int)ac.turb.level;
        hi.map_range = NAVMAP_RANGE_M[in.map_range_idx % NAVMAP_RANGES];
        hi.combat = &combat;
        hi.touch = in.touch_ui ? &in.touch : NULL;
        renderer_draw(&rr, &ac, &in.cam, w, h, &hi, &combat);

        if (in.screenshot) {
            save_screenshot(w, h, "afterburner.png");
            in.screenshot = 0;
        }
        if (shot_path && sim_time >= shot_at) {
            save_screenshot(w, h, shot_path);
            in.quit = 1;
        }

        SDL_GL_SwapWindow(win);

        fps_n++;
        if (now - fps_t >= 2.0) {
            char title[192];
            snprintf(title, sizeof title,
                     "AFTERBURNER   %.0f fps   %.0f kt   %.0f ft   %.1f g   a %.1f",
                     fps_n / (now - fps_t), ac.cas / KT_TO_MS, ac.alt * M_TO_FT,
                     ac.nz, ac.alpha_deg);
            SDL_SetWindowTitle(win, title);
            printf("%s\n", title);
            fps_t = now; fps_n = 0;
        }
    }

    input_close(&in);
    renderer_free(&rr);
    SDL_GL_DeleteContext(ctx);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}

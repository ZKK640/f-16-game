/* What does the operating system actually think this device is?
 *
 * Build:  cmake --build build --config RelWithDebInfo --target probe_input
 * Run:    ./build/RelWithDebInfo/probe_input
 *
 * Plug the device in (or pair it), run this, and wiggle everything.  It prints
 * what enumerated, whether SDL recognises it as a game controller, and then
 * streams live axis and button values so each physical control can be matched
 * to an index.  Those indices go straight into --joy-axes.
 *
 * The reason this exists: "it did not work" covers at least four completely
 * different failures -- the device never enumerated, it enumerated as
 * something that is not a joystick, it enumerated as a joystick SDL has no
 * mapping for, or it enumerated fine and the axes are in an unexpected order.
 * Only the last one is fixable by configuration, and guessing which one is
 * happening wastes far more time than looking.
 */
#include <SDL.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (SDL_Init(SDL_INIT_JOYSTICK | SDL_INIT_GAMECONTROLLER) != 0) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }
    /* Some devices only announce themselves once events start pumping. */
    SDL_JoystickEventState(SDL_ENABLE);

    printf("SDL %d.%d.%d\n", SDL_MAJOR_VERSION, SDL_MINOR_VERSION, SDL_PATCHLEVEL);

    int n = SDL_NumJoysticks();
    printf("\n%d joystick-class device%s found.\n", n, n == 1 ? "" : "s");
    if (n == 0) {
        printf(
          "\nNothing enumerated as a joystick or gamepad.\n"
          "That does NOT mean the device is dead -- it means it is not\n"
          "presenting a HID joystick interface to this machine.  A controller\n"
          "that talks a vendor protocol to its own app (which is what most\n"
          "drone controllers do over USB) looks exactly like this.\n"
          "\nWorth checking before giving up:\n"
          "  - is it powered on, and paired/cabled to THIS machine rather than\n"
          "    to a phone?\n"
          "  - does it have a mode switch?  Some controllers only expose HID\n"
          "    in a specific one.\n"
          "  - does `system_profiler SPUSBDataType` list it at all?  If it is\n"
          "    absent there too, the cable is charge-only or the device is not\n"
          "    in a USB data mode.\n");
        SDL_Quit();
        return 0;
    }

    SDL_Joystick *js[8];
    int njs = 0;
    for (int i = 0; i < n && njs < 8; ++i) {
        SDL_Joystick *j = SDL_JoystickOpen(i);
        if (!j) { printf("  [%d] failed to open: %s\n", i, SDL_GetError()); continue; }
        char guid[64];
        SDL_JoystickGetGUIDString(SDL_JoystickGetGUID(j), guid, sizeof guid);
        printf("\n  [%d] \"%s\"\n", i, SDL_JoystickName(j));
        printf("      VID %04x  PID %04x  GUID %s\n",
               SDL_JoystickGetVendor(j), SDL_JoystickGetProduct(j), guid);
        printf("      %d axes, %d buttons, %d hats\n",
               SDL_JoystickNumAxes(j), SDL_JoystickNumButtons(j),
               SDL_JoystickNumHats(j));
        if (SDL_IsGameController(i)) {
            printf("      SDL has a gamepad mapping for it: yes\n");
        } else {
            printf("      SDL has a gamepad mapping for it: NO\n"
                   "      (that is fine -- the simulator falls back to the raw\n"
                   "       joystick interface and --joy-axes)\n");
        }
        js[njs++] = j;
    }

    printf("\nLive values.  Move every stick to its stops and press every\n"
           "button; note which index changes.  Ctrl-C to stop.\n\n");
    for (;;) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) goto done;
        }
        SDL_JoystickUpdate();
        for (int d = 0; d < njs; ++d) {
            printf("[%d]", d);
            int na = SDL_JoystickNumAxes(js[d]);
            for (int a = 0; a < na && a < 10; ++a)
                printf(" a%d%+6.2f", a, SDL_JoystickGetAxis(js[d], a) / 32767.0);
            int nb = SDL_JoystickNumButtons(js[d]);
            printf("  btn");
            for (int b = 0; b < nb && b < 20; ++b)
                printf("%d", SDL_JoystickGetButton(js[d], b) ? 1 : 0);
            printf("   ");
        }
        printf("\r");
        SDL_Delay(60);
    }
done:
    for (int d = 0; d < njs; ++d) SDL_JoystickClose(js[d]);
    SDL_Quit();
    return 0;
}

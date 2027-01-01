/* SPDX-License-Identifier: GPL-3.0-only */
/* See desk_input.h */
#include "desk_input.h"

#include <math.h>
#include <unistd.h>

int di_here(void)
{
    static int here = -1;
    if (here < 0)
        here = access("/opt/muos", F_OK) != 0;
    return here;
}

/* ================================================================ the keyboard, by where its keys are */
static int button_of(SDL_Scancode k, int list)
{
    switch (k) {
    case SDL_SCANCODE_UP: return BI_UP;
    case SDL_SCANCODE_DOWN: return BI_DOWN;
    case SDL_SCANCODE_LEFT: return BI_LEFT;
    case SDL_SCANCODE_RIGHT: return BI_RIGHT;
    case SDL_SCANCODE_RETURN:
    case SDL_SCANCODE_KP_ENTER: return BI_A;
    case SDL_SCANCODE_ESCAPE:
    case SDL_SCANCODE_BACKSPACE: return list ? BI_B : BI_Y;
    case SDL_SCANCODE_EQUALS:
    case SDL_SCANCODE_KP_PLUS: return BI_X;
    case SDL_SCANCODE_MINUS:
    case SDL_SCANCODE_KP_MINUS: return BI_B;
    case SDL_SCANCODE_PAGEDOWN: return BI_L1;
    case SDL_SCANCODE_PAGEUP: return BI_R1;
    case SDL_SCANCODE_LSHIFT:
    case SDL_SCANCODE_RSHIFT: return BI_L2;
    case SDL_SCANCODE_TAB: return BI_SELECT;
    case SDL_SCANCODE_F1: return BI_MENU;
    case SDL_SCANCODE_F2: return BI_START;
    case SDL_SCANCODE_F3: return BI_L3;
    default: return BI_NONE;
    }
}

int di_note(SDL_Scancode k)
{
    static const SDL_Scancode piano[] = {
        SDL_SCANCODE_A, SDL_SCANCODE_W, SDL_SCANCODE_S, SDL_SCANCODE_E, SDL_SCANCODE_D, SDL_SCANCODE_F,
        SDL_SCANCODE_T, SDL_SCANCODE_G, SDL_SCANCODE_Y, SDL_SCANCODE_H, SDL_SCANCODE_U, SDL_SCANCODE_J,
        SDL_SCANCODE_K, SDL_SCANCODE_O, SDL_SCANCODE_L, SDL_SCANCODE_P, SDL_SCANCODE_SEMICOLON};
    for (int i = 0; i < (int)SDL_arraysize(piano); i++)
        if (piano[i] == k)
            return i;
    return k == SDL_SCANCODE_Z ? -2 : k == SDL_SCANCODE_X ? -3 : -1;
}

int di_knob(void)
{
    const Uint8 *keys = SDL_GetKeyboardState(NULL);
    for (int i = 0; i < 8; i++)
        if (keys[SDL_SCANCODE_1 + i])
            return i;
    return -1;
}

/* ================================================================ game controllers */
#define MAX_PADS 4
static SDL_GameController *pads[MAX_PADS];

static void pad_added(int index)
{
    if (!SDL_IsGameController(index))
        return;
    for (int i = 0; i < MAX_PADS; i++)
        if (!pads[i]) {
            pads[i] = SDL_GameControllerOpen(index);
            if (pads[i])
                SDL_Log("game controller: %s", SDL_GameControllerName(pads[i]));
            return;
        }
}

static void pad_removed(SDL_JoystickID id)
{
    for (int i = 0; i < MAX_PADS; i++)
        if (pads[i] && SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(pads[i])) == id)
            SDL_GameControllerClose(pads[i]), pads[i] = NULL;
}

static int pad_button(int b)
{
    switch (b) {
    case SDL_CONTROLLER_BUTTON_A: return BI_A; /* by what is printed on it, as the app's hints say */
    case SDL_CONTROLLER_BUTTON_B: return BI_B;
    case SDL_CONTROLLER_BUTTON_X: return BI_X;
    case SDL_CONTROLLER_BUTTON_Y: return BI_Y;
    case SDL_CONTROLLER_BUTTON_BACK: return BI_SELECT;
    case SDL_CONTROLLER_BUTTON_START: return BI_START;
    case SDL_CONTROLLER_BUTTON_GUIDE: return BI_MENU;
    case SDL_CONTROLLER_BUTTON_LEFTSTICK: return BI_L3;
    case SDL_CONTROLLER_BUTTON_RIGHTSTICK: return BI_R3;
    case SDL_CONTROLLER_BUTTON_LEFTSHOULDER: return BI_L1;
    case SDL_CONTROLLER_BUTTON_RIGHTSHOULDER: return BI_R1;
    case SDL_CONTROLLER_BUTTON_DPAD_UP: return BI_UP;
    case SDL_CONTROLLER_BUTTON_DPAD_DOWN: return BI_DOWN;
    case SDL_CONTROLLER_BUTTON_DPAD_LEFT: return BI_LEFT;
    case SDL_CONTROLLER_BUTTON_DPAD_RIGHT: return BI_RIGHT;
    default: return BI_NONE;
    }
}

/* the centre's dead zone removed */
static float stick(int v)
{
    const float dead = 0.15f, a = fabsf((float)v / 32767.f);
    return a < dead ? 0.f : SDL_min(1.f, (a - dead) / (1.f - dead)) * (v < 0 ? -1.f : 1.f);
}

static BiEvent press(int b, int down) { return (BiEvent){.type = BI_EV_BUTTON, .button = b, .down = down}; }

int di_event(const SDL_Event *e, int list, BiEvent *out, int max)
{
    static signed char key_down[SDL_NUM_SCANCODES]; /* what a held key is, plus 1: the same when it is let go */
    static int back, menu_by_start, trigger[2];
    static float at[2][2];
    if (!di_here() || max < 2)
        return 0;
    switch (e->type) {
    case SDL_KEYDOWN:
    case SDL_KEYUP: {
        SDL_Scancode k = e->key.keysym.scancode;
        int down = e->type == SDL_KEYDOWN, b = down ? button_of(k, list) : key_down[k] - 1;
        if (k < 0 || k >= SDL_NUM_SCANCODES || b < 0 || e->key.repeat)
            return 0;
        key_down[k] = (signed char)(down ? b + 1 : 0);
        out[0] = press(b, down);
        return 1;
    }
    case SDL_CONTROLLERDEVICEADDED: pad_added(e->cdevice.which); return 0;
    case SDL_CONTROLLERDEVICEREMOVED: pad_removed(e->cdevice.which); return 0;
    case SDL_CONTROLLERBUTTONDOWN:
    case SDL_CONTROLLERBUTTONUP: {
        int down = e->type == SDL_CONTROLLERBUTTONDOWN, b = pad_button(e->cbutton.button), n = 0;
        if (b < 0)
            return 0;
        /* BACK and START together are MENU, for a controller without a button for that, or a system that keeps it */
        if (b == BI_START && down && back)
            menu_by_start = 1, out[n++] = press(BI_SELECT, 0), b = BI_MENU;
        else if (b == BI_START && !down && menu_by_start)
            menu_by_start = 0, b = BI_MENU;
        if (b == BI_SELECT)
            back = down;
        out[n++] = press(b, down);
        return n;
    }
    case SDL_CONTROLLERAXISMOTION: {
        int a = e->caxis.axis;
        if (a == SDL_CONTROLLER_AXIS_TRIGGERLEFT || a == SDL_CONTROLLER_AXIS_TRIGGERRIGHT) {
            int t = a == SDL_CONTROLLER_AXIS_TRIGGERRIGHT, down = e->caxis.value > (trigger[t] ? 8000 : 16000);
            if (down == trigger[t])
                return 0;
            trigger[t] = down;
            out[0] = press(t ? BI_R2 : BI_L2, down);
            return 1;
        }
        if (a < 0 || a > SDL_CONTROLLER_AXIS_RIGHTY)
            return 0;
        int s = a >= SDL_CONTROLLER_AXIS_RIGHTX, y = a == SDL_CONTROLLER_AXIS_LEFTY || a == SDL_CONTROLLER_AXIS_RIGHTY;
        float v = y ? -stick(e->caxis.value) : stick(e->caxis.value); /* up is negative there */
        if (v == at[s][y])
            return 0;
        at[s][y] = v;
        out[0] = (BiEvent){.type = BI_EV_STICK, .stick = s, .x = at[s][0], .y = at[s][1]};
        return 1;
    }
    default: return 0;
    }
}

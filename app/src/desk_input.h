/* SPDX-License-Identifier: GPL-3.0-only */
/* Keyboard and ordinary game controllers as the Brick's buttons and sticks, for any Linux but MustardOS, whose own
 * controller is brick_input.h's. */
#pragma once
#include "brick_input.h"

/* 1 where the app is not on MustardOS: the rest of this file, and the mouse, are for there */
int di_here(void);
/* as bi_event, for the keyboard and every game controller SDL knows. Over a list (the app's menu) ESC goes back and
 * the letters do nothing */
int di_event(const SDL_Event *e, int list, BiEvent *out, int max);
/* the note of a letter as on a piano, 0 (C) to 16, or -1; -2 and -3: the octave down and up */
int di_note(SDL_Scancode k);
/* the knob whose number key is held, 0 to 7, or -1 */
int di_knob(void);

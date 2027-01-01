/* SPDX-License-Identifier: GPL-3.0-only
 * MIDI on its way to the synth. For each step of a bend, a pressure or a controller that a patch uses, the synth works
 * out all envelopes of all its voices again, and a knob or a stick sends hundreds of steps a second. What moves is
 * therefore sent at once, then at most every 10 ms, always with the last value, and never two of them together.
 * Controllers can also be learned as the eight knobs under the synth's screen. */
#ifndef CONTROLS_H
#define CONTROLS_H
#include <stdint.h>
#include "../vxt.h"

#define KNOBS 8

/* The audio thread. A message of n bytes at a frame of this block; learn: it comes from outside, so it can be a knob */
void ctl_midi(Vxt *v, const uint8_t *m, int n, int frame, int learn);
/* the end of a block of so many frames: what waited and is due is sent */
void ctl_block(Vxt *v, int frames);

/* Any thread. The next controller that moves becomes this knob (0 to 7), below 0: none does. first: a new round;
 * within one, a controller that became a knob does not become the next one too */
void ctl_learn(int knob, int first);
int ctl_learning(void);
/* The controller of a knob: channel << 8 | number, or below 0 */
int ctl_knob(int knob);
void ctl_set_knob(int knob, int controller);
#endif

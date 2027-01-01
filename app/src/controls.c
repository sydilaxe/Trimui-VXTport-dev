/* SPDX-License-Identifier: GPL-3.0-only */
#include "controls.h"
#include <stdatomic.h>

enum { GAP_ONE = 441, GAP_ANY = 176 }; /* frames at 44.1 kHz between two values of one controller, and of any two */
enum { BEND = 128, TOUCH, PER_CHANNEL, KEYS = 16 * PER_CHANNEL };

static atomic_int knob_is[KNOBS] = {-1, -1, -1, -1, -1, -1, -1, -1}, learning = -1;
static atomic_uint fresh; /* the knobs learned in this round: what became one of them is still being turned */

static int64_t block_at = 1 << 20; /* the frame that this block starts with */
static int64_t sent_at[KEYS], any_at;
static uint8_t last[KEYS][2];
static uint8_t waits[KEYS];
static uint16_t queue[KEYS]; /* the ones that wait, first come first */
static int waiting;

void ctl_learn(int knob, int first)
{
    if (first)
        atomic_store(&fresh, 0);
    atomic_store(&learning, knob);
}
int ctl_learning(void) { return atomic_load(&learning); }
int ctl_knob(int knob) { return atomic_load(&knob_is[knob]); }
void ctl_set_knob(int knob, int controller)
{
    for (int k = 0; k < KNOBS && controller >= 0; k++) /* one controller is one knob */
        if (k != knob && atomic_load(&knob_is[k]) == controller)
            atomic_store(&knob_is[k], -1);
    atomic_store(&knob_is[knob], controller);
}

static int is_fresh(int controller)
{
    unsigned f = atomic_load_explicit(&fresh, memory_order_relaxed);
    for (int k = 0; k < KNOBS; k++)
        if (f >> k & 1 && atomic_load_explicit(&knob_is[k], memory_order_relaxed) == controller)
            return 1;
    return 0;
}

static void send(Vxt *v, int key, int64_t at)
{
    int ch = key / PER_CHANNEL, what = key % PER_CHANNEL;
    sent_at[key] = any_at = at;
    for (int k = 0; what < BEND && k < KNOBS; k++)
        if (atomic_load_explicit(&knob_is[k], memory_order_relaxed) == (ch << 8 | what)) {
            vxt_knob(v, k, last[key][0]);
            return;
        }
    uint8_t m[3] = {(uint8_t)(0xB0 | ch), (uint8_t)what, last[key][0]};
    if (what == BEND)
        m[0] = (uint8_t)(0xE0 | ch), m[1] = last[key][0], m[2] = last[key][1];
    if (what == TOUCH)
        m[0] = (uint8_t)(0xD0 | ch), m[1] = last[key][0];
    vxt_midi(v, m, what == TOUCH ? 2 : 3, (int)(at - block_at));
}

/* The one at place i of the queue goes now. */
static void send_waiting(Vxt *v, int i, int64_t at)
{
    int key = queue[i];
    waiting--;
    for (; i < waiting; i++)
        queue[i] = queue[i + 1];
    waits[key] = 0;
    send(v, key, at);
}

/* A value that moves. Switches, pedals, banks and parameter numbers are not: there each message counts. */
static int key_of(const uint8_t *m, int n)
{
    int ch = m[0] & 15, cc = m[1];
    switch (m[0] & 0xF0) {
    case 0xE0: return n == 3 ? ch * PER_CHANNEL + BEND : -1;
    case 0xD0: return ch * PER_CHANNEL + TOUCH;
    case 0xB0:
        if (n != 3 || cc == 0 || cc == 32 || cc == 6 || cc == 38 || (cc >= 64 && cc <= 69) || (cc >= 96 && cc <= 101) || cc >= 120)
            return -1;
        return ch * PER_CHANNEL + cc;
    default: return -1;
    }
}

void ctl_midi(Vxt *v, const uint8_t *m, int n, int frame, int learn)
{
    int64_t at = block_at + frame;
    int key = key_of(m, n), to = atomic_load_explicit(&learning, memory_order_relaxed);
    if (key < 0) {
        /* a note starts with the bend and all else that came before it */
        for (int i = 0; m[0] < 0xF0 && i < waiting;)
            if (queue[i] / PER_CHANNEL == (m[0] & 15))
                send_waiting(v, i, at);
            else
                i++;
        vxt_midi(v, m, n, frame);
        return;
    }
    if (learn && to >= 0 && to < KNOBS && (m[0] & 0xF0) == 0xB0 && !is_fresh((m[0] & 15) << 8 | m[1])) {
        ctl_set_knob(to, (m[0] & 15) << 8 | m[1]);
        atomic_fetch_or(&fresh, 1u << to);
        atomic_compare_exchange_strong(&learning, &to, -1);
    }
    last[key][0] = m[(m[0] & 0xF0) == 0xB0 ? 2 : 1];
    last[key][1] = n == 3 ? m[2] : 0;
    if (waits[key])
        return;
    if (at >= sent_at[key] + GAP_ONE && at >= any_at + GAP_ANY)
        send(v, key, at);
    else
        waits[key] = 1, queue[waiting++] = (uint16_t)key;
}

void ctl_block(Vxt *v, int frames)
{
    int64_t end = block_at + frames;
    for (int i = 0; i < waiting;) {
        int64_t at = any_at + GAP_ANY, own = sent_at[queue[i]] + GAP_ONE;
        at = at > own ? at : own;
        at = at > block_at ? at : block_at;
        if (at < end)
            send_waiting(v, i, at), i = 0;
        else
            i++;
    }
    block_at = end;
}

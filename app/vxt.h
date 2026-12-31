/* SPDX-License-Identifier: GPL-3.0-only */
/* The synth engine (crates/brick) for the app. All functions belong to the main thread, except the two marked
 * "audio thread". */
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Vxt Vxt;

enum { VXT_VSYNTH, VXT_VC1, VXT_VC2 };                                   /* the system or card to run */
enum { VXT_STARTING, VXT_BOOTING, VXT_LOADING, VXT_COMPILING, VXT_READY, VXT_FAILED };
#define VXT_LCD_W 320
#define VXT_LCD_H 240

/* The front panel's switches, in the machine's order */
enum { VXT_SW_TRANSFORM, VXT_SW_PREVIEW, VXT_SW_KEY, VXT_SW_1, VXT_SW_BANK_DOWN = 13, VXT_SW_BANK_UP, VXT_SW_MODE,
       VXT_SW_MENU, VXT_SW_EXIT, VXT_SW_ENTER, VXT_SW_DEC, VXT_SW_UP, VXT_SW_INC, VXT_SW_SHIFT, VXT_SW_LEFT,
       VXT_SW_DOWN, VXT_SW_RIGHT };

typedef struct {
    const char *package;   /* Roland's OS update, the ZIP file */
    const char *cache_dir; /* the boot snapshot and compiled code are kept here */
    const char *state;     /* a file written by vxt_save_state to go on from, or NULL */
    const char *card;      /* a CompactFlash image to insert, or NULL */
    int system;            /* VXT_VSYNTH ... */
    int voice_helpers;     /* threads that render voices beside the main one; -1: and the effects chip has none either */
    int fill;              /* frames kept ready ahead of the output, 0: as few as will do */
} VxtConfig;

typedef struct {
    int load;              /* the machine's thread: percent of real time */
    unsigned dropouts;     /* times the output found too little sound, since the start */
    int fill, max_fill;    /* frames kept ready: now, and at most */
    int busy;              /* an import or a card operation runs */
} VxtStats;

/* NULL if the engine's thread cannot start. Booting goes on in the background: vxt_status */
Vxt *vxt_start(const VxtConfig *c);
void vxt_stop(Vxt *v);
/* VXT_STARTING ...; percent (may be NULL) of booting or compiling; text (may be NULL): what is wrong, on VXT_FAILED */
int vxt_status(const Vxt *v, int *percent, char *text, int n);
void vxt_stats(Vxt *v, VxtStats *s);
void vxt_set_fill(Vxt *v, int frames);

/* audio thread: the next frames, stereo at 44100 Hz; silence until the synth is ready. in: as many frames for the
 * synth's audio input, or NULL */
void vxt_audio(Vxt *v, const float *in, float *out, int frames);
/* audio thread: a MIDI message for `frame` of the next vxt_audio */
void vxt_midi(Vxt *v, const uint8_t *bytes, int n, int frame);

/* the synth's screen, 0x00RRGGBB; 0, and out stays as it is, if there is none or it is the last call's. always: that
 * one too */
int vxt_lcd(const Vxt *v, uint32_t out[VXT_LCD_W * VXT_LCD_H], int always);
void vxt_switch(const Vxt *v, int sw, int down);
void vxt_dial(const Vxt *v, int steps);
void vxt_knob(const Vxt *v, int knob, int value); /* 0 to 7, one less than its number on the screen; 0 to 127 */
void vxt_touch(const Vxt *v, int x, int y, int down);
/* the 0..127 controllers a rack lacks: C1, C2, Time Trip pad X and Y, D Beam. The CC number to send for each */
int vxt_controller_cc(int which);

/* These run in the background; vxt_result gives each one's outcome as a line of text (1: there was one; ok: 0 failed) */
int vxt_import(const Vxt *v, const char *const *paths, int n); /* WAV and AIFF files, as samples */
/* a V-Synth project, a folder "Name.prj" with Patch/ and Wave/ in it; every patch and sample in memory is replaced */
int vxt_load_project(const Vxt *v, const char *dir);
/* in the synth and as the folder dir ("projects/Name.prj"), which must not exist */
int vxt_save_project(const Vxt *v, const char *dir);
int vxt_card_insert(const Vxt *v, const char *path);
int vxt_card_create(const Vxt *v, const char *path, int megabytes);
int vxt_card_eject(const Vxt *v);
int vxt_result(const Vxt *v, char *text, int n, int *ok);
/* the inserted card's file; "" if none */
void vxt_card_path(const Vxt *v, char *out, int n);

/* write the synth's memory as it is now; waits up to a few seconds. 0 when it worked, else text says why not */
int vxt_save_state(const Vxt *v, const char *path, char *text, int n);

/* how long each thread takes for a second of sound, for each way to share the work: lines of text to report, with the
 * percent done. A minute or so, on the calling thread, with no Vxt running. Needs the boot snapshot. 0 when it worked */
int vxt_speed_test(const char *package, const char *cache_dir, void (*report)(const char *line, int percent, void *ud), void *ud);

#ifdef __cplusplus
}
#endif

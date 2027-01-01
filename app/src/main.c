/* SPDX-License-Identifier: GPL-3.0-only */
/* VXT Brick: the V-Synth XT emulator (vxt.h) as a standalone app for the TrimUI Brick Pro on MustardOS
 * and for any other Linux.
 *
 * The synth's own screen fills the display, with a line of status below. The buttons are the front panel; held R2
 * (or F1) makes them eight keys to play. Sound and MIDI go through brickio: a USB interface first, both ways, and
 * every MIDI note on its own frame. MENU opens the app's menu, held it opens brickio's audio pop-up.
 *
 * Threads: this one (screen, buttons), brickio's audio thread (process), and the engine's own. */
#define _GNU_SOURCE
#include <SDL2/SDL.h>
#include <dirent.h>
#include <limits.h>
#include <malloc.h>
#include <math.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <linux/perf_event.h>
#include <pthread.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include <ucontext.h>
#include <unistd.h>

#include "../vxt.h"
#include "brick_input.h"
#include "desk_input.h"
#include "gfx.h"
#include "midi.h"
#include "namepop.h"
#include "padnav.h"
#include "perflog.h"
#include "uapanel.h"
#include "usbaudio.h"

#define W 1024 /* the Brick Pro's screen; elsewhere the size of a window to begin with */
#define H 768
#define RATE 44100
#define STRIP_Y 450 /* the status line in the 640 x 480 picture: rows 450 to 479, the bottom 48 of the screen */
#define PATHN 1024

enum { C_BG = 0x0c0e12, C_BOX = 0x181c24, C_FRAME = 0x3a4252, C_FG = 0xd8dce4, C_DIM = 0x808898, C_SEL = 0x2a3a58,
       C_ACC = 0x46b4ff, C_WARN = 0xff8040 };

static int env_int(const char *n, int def)
{
    const char *v = getenv(n);
    return v && *v ? atoi(v) : def;
}

/* ================================================================ settings */
enum { GAIN_AUTO = -1 };
static struct {
    int system, fill, pen, sharing, gain; /* gain: of the audio input in dB, or GAIN_AUTO; sharing: how the engine uses the cores, see sharing_names */
    char samples[PATHN], cards[PATHN], projects[PATHN], card[PATHN];
} set = {.gain = GAIN_AUTO, .system = VXT_VSYNTH, .fill = 0, .pen = 1, .sharing = 1, .samples = "samples", .cards = "cards", .projects = "projects"};

/* ================================================================ the audio input's level */
/* What the INPUT knob and the MIC/LINE switch are on the XT. AUTO is for VC-2 alone: it brings a voice up to the level
 * that system works best at. A sampled or processed sound keeps its level. */
static atomic_int in_gain_now = GAIN_AUTO; /* set.gain, for the audio thread */
static atomic_int in_auto;                 /* VC-2 listens: AUTO does something, and it hears both sides as one */
static _Atomic float in_peak, in_gain_is;  /* before the gain, since last read; the gain in use */

static void input_level(const float *in, float *out, int frames)
{
    static float g = 1.f, heard;
    float peak = 0.f, to = 1.f;
    int voice = atomic_load_explicit(&in_auto, memory_order_relaxed);
    /* VC-2 hears the right side alone, and a microphone is on the left of most interfaces: it gets both on both */
    for (int i = 0; i < frames; i++) {
        float l = in[2 * i], r = in[2 * i + 1];
        out[2 * i] = voice ? l + r : l;
        out[2 * i + 1] = voice ? l + r : r;
        peak = SDL_max(peak, SDL_max(fabsf(out[2 * i]), fabsf(out[2 * i + 1])));
    }
    int db = atomic_load_explicit(&in_gain_now, memory_order_relaxed);
    float secs = (float)frames / (float)RATE;
    if (db != GAIN_AUTO)
        to = powf(10.f, (float)db / 20.f);
    else if (voice) {
        heard = SDL_max(peak, heard * expf(-secs / 1.5f));
        /* below -60 dB there is nobody singing: the gain stays */
        to = heard > 0.001f ? SDL_max(1.f, SDL_min(63.f, 0.5f / heard)) : g;
    }
    /* down at once, up by 24 dB a second at most */
    if (db == GAIN_AUTO && to > g)
        to = SDL_min(to, g * powf(10.f, 24.f * secs / 20.f));
    float step = (to - g) / (float)frames;
    for (int i = 0; i < frames; i++) {
        g += step;
        for (int c = 0; c < 2; c++)
            out[2 * i + c] = SDL_max(-1.f, SDL_min(1.f, out[2 * i + c] * g));
    }
    g = to;
    if (peak > atomic_load_explicit(&in_peak, memory_order_relaxed))
        atomic_store_explicit(&in_peak, peak, memory_order_relaxed);
    atomic_store_explicit(&in_gain_is, g, memory_order_relaxed);
}

static void settings_load(void)
{
    FILE *f = fopen("settings.txt", "r");
    char line[PATHN + 32];
    while (f && fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = 0;
        char *v = strchr(line, '=');
        if (!v)
            continue;
        *v++ = 0;
        if (!strcmp(line, "system")) set.system = atoi(v);
        if (!strcmp(line, "latency")) set.fill = atoi(v); /* "fill" was before there was an automatic one */
        if (!strcmp(line, "gain")) set.gain = !strcmp(v, "auto") ? GAIN_AUTO : SDL_max(0, SDL_min(48, atoi(v)));
        if (!strcmp(line, "pen")) set.pen = SDL_max(0, SDL_min(2, atoi(v)));
        if (!strcmp(line, "threads")) set.sharing = atoi(v) != 0; /* more voice threads made a Brick slower */
        if (!strcmp(line, "samples") && *v) snprintf(set.samples, sizeof set.samples, "%s", v);
        if (!strcmp(line, "cards") && *v) snprintf(set.cards, sizeof set.cards, "%s", v);
        if (!strcmp(line, "projects") && *v) snprintf(set.projects, sizeof set.projects, "%s", v);
        if (!strcmp(line, "card")) snprintf(set.card, sizeof set.card, "%s", v);
    }
    if (f)
        fclose(f);
    if (set.system < VXT_VSYNTH || set.system > VXT_VC2)
        set.system = VXT_VSYNTH;
    if (set.fill < 128 || set.fill > 4096)
        set.fill = 0;
    atomic_store(&in_gain_now, set.gain);
}

static void settings_save(void)
{
    FILE *f = fopen("settings.part", "w");
    if (!f)
        return;
    fprintf(f, "system=%d\nlatency=%d\npen=%d\nthreads=%d\nsamples=%s\ncards=%s\nprojects=%s\ncard=%s\n", set.system, set.fill, set.pen, set.sharing, set.samples,
            set.cards, set.projects, set.card);
    if (set.gain == GAIN_AUTO)
        fprintf(f, "gain=auto\n");
    else
        fprintf(f, "gain=%d\n", set.gain);
    int bad = ferror(f);
    if (fclose(f) == 0 && !bad)
        rename("settings.part", "settings.txt");
}

/* ================================================================ sound */
/* The engine can be replaced (another system): the audio thread takes it for one call at a time. */
static _Atomic(Vxt *) playing;
static atomic_int in_audio;
static Vxt *vxt; /* the main thread's */

/* MIDI from the buttons and sticks to the audio thread: one writer, one reader */
#define UIQ 256
static uint8_t uiq[UIQ][3];
static atomic_uint uiq_w, uiq_r;

static void ui_midi(int status, int a, int b)
{
    unsigned w = atomic_load_explicit(&uiq_w, memory_order_relaxed);
    if (w - atomic_load_explicit(&uiq_r, memory_order_acquire) >= UIQ)
        return;
    uint8_t *m = uiq[w % UIQ];
    m[0] = (uint8_t)status, m[1] = (uint8_t)(a & 127), m[2] = (uint8_t)(b & 127);
    atomic_store_explicit(&uiq_w, w + 1, memory_order_release);
}

static void midi_in(Vxt *v, const MidiEv *e, int frame)
{
    uint8_t m[3] = {0, e->num, e->val};
    int n = 3;
    switch (e->type) {
    case MIDI_NOTE: m[0] = (uint8_t)((e->val ? 0x90 : 0x80) | e->ch); break;
    case MIDI_CC: m[0] = (uint8_t)(0xB0 | e->ch); break;
    case MIDI_BEND: m[0] = (uint8_t)(0xE0 | e->ch); break;
    case MIDI_PROGRAM: m[0] = (uint8_t)(0xC0 | e->ch), n = 2; break;
    case MIDI_TOUCH: m[0] = (uint8_t)(0xD0 | e->ch), m[1] = e->val, n = 2; break;
    case MIDI_CLOCK: m[0] = 0xF8, n = 1; break;
    case MIDI_START: m[0] = 0xFA, n = 1; break;
    case MIDI_CONTINUE: m[0] = 0xFB, n = 1; break;
    case MIDI_STOP: m[0] = 0xFC, n = 1; break;
    default: return;
    }
    vxt_midi(v, m, n, frame);
}

static atomic_int test_voice; /* for tests: a buzz of 110 Hz as the input, as a voice would be */

/* the audio thread */
static void process(const float *in, float *out, int frames, int have_input, void *ud)
{
    (void)ud;
    uint64_t start = perf_audio_begin(frames), t0;
    double npf;
    MidiEv ev[64];
    int at[64];
    ua_block_time(&t0, &npf);
    int n = midi_poll_block(ev, at, 64, t0, npf, frames);
    static float buzz[2 * 4096];
    int voice = atomic_load(&test_voice), right = voice < 0;
    float loud = powf(10.f, (float)-(abs(voice) - 1) / 20.f); /* 1: full, 41: 40 dB less */
    if (voice && frames <= 4096) {
        static unsigned phase;
        for (int i = 0; i < frames; i++, phase = (phase + 1) % 401)
            buzz[2 * i + right] = (0.5f - (float)phase / 401.f) * loud, buzz[2 * i + !right] = 0.f; /* on one side, as a microphone is */
        in = buzz, have_input = 1;
    }
    static float level[2 * 4096];
    if (have_input && frames <= 4096) {
        input_level(in, level, frames);
        in = level;
    }
    atomic_store(&in_audio, 1);
    Vxt *v = atomic_load(&playing);
    if (v) {
        unsigned r = atomic_load_explicit(&uiq_r, memory_order_relaxed);
        for (; r != atomic_load_explicit(&uiq_w, memory_order_acquire); r++)
            vxt_midi(v, uiq[r % UIQ], 3, 0);
        atomic_store_explicit(&uiq_r, r, memory_order_release);
        for (int i = 0; i < n; i++)
            midi_in(v, &ev[i], at[i]);
        vxt_audio(v, have_input ? in : NULL, out, frames);
    } else
        memset(out, 0, sizeof(float) * 2 * (size_t)frames);
    atomic_store(&in_audio, 0);
    perf_audio_end(start);
}

static void audio_opened(int frames, const char *device) { perf_audio_open(RATE, frames, device); }

/* ================================================================ messages */
static char toast[200];
static Uint32 toast_until;
static int toast_bad;

static void say(int bad, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(toast, sizeof toast, fmt, ap);
    va_end(ap);
    toast_bad = bad;
    toast_until = SDL_GetTicks() + (bad ? 6000 : 3000);
    perf_log(bad ? "PROBLEM" : "APP", "%s", toast);
}

/* ================================================================ the engine */
static char package[PATHN];
static int state, percent; /* vxt_status */
static char trouble[300];
static int was_ready;
static Uint32 started_at;

static int has_ext(const char *name, const char *const *exts)
{
    const char *dot = strrchr(name, '.');
    for (; dot && *exts; exts++)
        if (!strcasecmp(dot, *exts))
            return 1;
    return 0;
}

/* Roland's update: VX_OS, or the first .zip in os/. 0: none (sit: there is a Mac archive) */
static int find_package(int *sit)
{
    static const char *const zip[] = {".zip", NULL}, *const mac[] = {".sit", NULL};
    const char *e = getenv("VX_OS");
    *sit = 0;
    if (e && *e && access(e, R_OK) == 0) {
        snprintf(package, sizeof package, "%s", e);
        return 1;
    }
    mkdir("os", 0755);
    DIR *d = opendir("os");
    int found = 0;
    for (struct dirent *f; d && !found && (f = readdir(d));) {
        if (f->d_name[0] == '.')
            continue;
        if (has_ext(f->d_name, mac))
            *sit = 1;
        if (has_ext(f->d_name, zip))
            snprintf(package, sizeof package, "os/%s", f->d_name), found = 1;
    }
    if (d)
        closedir(d);
    return found;
}

enum { STICK_PAD, STICK_PEN, STICK_KNOBS }; /* what the right stick is: set.pen */
static const char *const stick_names[] = {"Time Trip pad", "pen on the screen", "the eight knobs"};
static const char *const sharing_names[] = {"one", "two (faster)"};
static const char *const system_names[] = {"V-Synth", "VC-1 (D-50)", "VC-2 (Vocal Designer)"};

static void state_path(char *out, int n) { snprintf(out, (size_t)n, "cache/state-%d.vxs", set.system); }

static void engine_start(void)
{
    char st[64];
    state_path(st, sizeof st);
    mkdir("cache", 0755);
    VxtConfig c = {.package = package, .cache_dir = "cache", .state = st, /* there or not: the save before it may be */
                   .card = access(set.card, R_OK) == 0 ? set.card : NULL, .system = set.system,
                   .voice_helpers = env_int("VX_HELPERS", set.sharing - 1), .fill = set.fill};
    was_ready = 0;
    setpriority(PRIO_PROCESS, 0, 0); /* the engine's threads take this one's priority: see raise_threads */
    started_at = SDL_GetTicks();
    state = VXT_STARTING;
    vxt = vxt_start(&c);
    if (!vxt)
        state = VXT_FAILED, snprintf(trouble, sizeof trouble, "the engine could not start");
    atomic_store(&in_auto, set.system == VXT_VC2);
    atomic_store(&playing, vxt);
}

static void notice(const char *text);

static void engine_stop(int keep)
{
    if (!vxt)
        return;
    if (keep && state == VXT_READY)
        notice("Keeping the synth's memory ..."); /* some seconds */
    /* silent from here on: a save needs sound queued ahead, which an engine that is late never gets otherwise */
    atomic_store(&playing, NULL);
    while (atomic_load(&in_audio))
        SDL_Delay(1);
    if (keep && state == VXT_READY) {
        char st[64], why[200] = "";
        state_path(st, sizeof st);
        int bad = 1; /* a card or sample operation may still run: a few seconds for it to end */
        for (int i = 0; i < 20 && (bad = vxt_save_state(vxt, st, why, sizeof why)) != 0; i++)
            SDL_Delay(250);
        if (bad)
            say(1, "the synth's memory was not kept: %s", why);
    }
    vxt_stop(vxt);
    vxt = NULL;
}

/* the engine's threads before the screen's and the system's (brickio's audio threads are real-time) */
static void raise_threads(void)
{
    setpriority(PRIO_PROCESS, 0, -10); /* this thread: little work, but a button must not wait for the engine */
    DIR *d = opendir("/proc/self/task");
    for (struct dirent *f; d && (f = readdir(d));) {
        char p[300], name[32] = "";
        snprintf(p, sizeof p, "/proc/self/task/%s/comm", f->d_name);
        FILE *c = fopen(p, "r");
        if (c && fgets(name, sizeof name, c) && !strncmp(name, "vxt-", 4))
            setpriority(PRIO_PROCESS, (id_t)atoi(f->d_name), -15);
        if (c)
            fclose(c);
    }
    if (d)
        closedir(d);
}

static void engine_tick(void)
{
    if (!vxt)
        return;
    int was = state;
    state = vxt_status(vxt, &percent, trouble, sizeof trouble);
    if (state != was) {
        static const char *const names[] = {"starting", "booting", "loading", "preparing", "ready", "failed"};
        perf_log("APP", "engine: %s after %u ms %s", names[state], SDL_GetTicks() - started_at, trouble);
    }
    if (state == VXT_READY && !was_ready) {
        was_ready = 1;
        raise_threads();
        if (trouble[0])
            say(1, "%s", trouble);
    }
    char line[200];
    int ok;
    while (vxt_result(vxt, line, sizeof line, &ok)) {
        say(!ok, "%s", line);
        vxt_card_path(vxt, set.card, sizeof set.card);
        settings_save();
    }
}

/* ================================================================ the screen */
static SDL_Window *win;
static SDL_Renderer *ren;
static SDL_Texture *tex_ui, *tex_lcd;
static uint32_t ui[SCREEN_W * SCREEN_H], lcd[VXT_LCD_W * VXT_LCD_H];
static int screen_reset;
static struct { int w, h; SDL_Rect box, lcd, strip; } at; /* see layout() */
static Uint32 last_rebuild;

static void make_screen(int renderer)
{
    if (tex_ui)
        SDL_DestroyTexture(tex_ui);
    if (tex_lcd)
        SDL_DestroyTexture(tex_lcd);
    tex_ui = tex_lcd = NULL;
    if (renderer) {
        if (ren)
            SDL_DestroyRenderer(ren);
        ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
        if (!ren)
            ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_SOFTWARE);
    }
    if (ren) {
        SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "1");
        tex_ui = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, SCREEN_W, SCREEN_H);
        SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "0"); /* three screen pixels to one of the LCD's: sharp */
        tex_lcd = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, VXT_LCD_W, VXT_LCD_H);
    }
    if (tex_ui)
        SDL_SetTextureBlendMode(tex_ui, SDL_BLENDMODE_NONE);
    if (tex_lcd)
        SDL_SetTextureBlendMode(tex_lcd, SDL_BLENDMODE_NONE);
    last_rebuild = SDL_GetTicks();
    at.w = 0; /* for layout() to do it again */
}

/* MustardOS on the Brick Pro: run wake_screen.sh once the window shows (double fork: never waited for) */
static void screen_wake(void)
{
    const char *cmd = getenv("VX_SCREEN_WAKE");
    if (!cmd || !*cmd)
        return;
    pid_t p = fork();
    if (p == 0) {
        if (fork() == 0) {
            execl("/bin/sh", "sh", cmd, (char *)NULL);
            _exit(127);
        }
        _exit(0);
    }
    if (p > 0)
        waitpid(p, NULL, 0);
}

/* Where things are, in the screen's pixels: box, the 640 x 480 picture; on the synth's page the LCD and the status line.
 * On the Brick Pro the LCD has three pixels for each of its own. Where a whole number of them leaves much of another
 * screen unused, they are as large as will fit, and smoothed. */
static int layout(void)
{
    int w = W, h = H;
    if (!ren || SDL_GetRendererOutputSize(ren, &w, &h) < 0 || w < 1 || h < 1 || (w == at.w && h == at.h))
        return 0;
    int bw = SDL_min(w, h * 4 / 3), bh = bw * 3 / 4, k = bw * 15 / 16 / VXT_LCD_W;
    int sharp = k && k * VXT_LCD_W * 10 >= bw * 8;
    int lw = sharp ? k * VXT_LCD_W : bw * 15 / 16, lh = lw * 3 / 4, sh = bh / 16;
    at.w = w, at.h = h;
    at.box = (SDL_Rect){(w - bw) / 2, (h - bh) / 2, bw, bh};
    at.lcd = (SDL_Rect){(w - lw) / 2, (h - lh - sh) / 2, lw, lh};
    at.strip = (SDL_Rect){at.box.x, at.lcd.y + lh, bw, sh};
    if (tex_lcd)
        SDL_SetTextureScaleMode(tex_lcd, sharp ? SDL_ScaleModeNearest : SDL_ScaleModeLinear);
    return 1;
}

/* full: the 640 x 480 picture on the whole screen; else the LCD with the picture's status line below it */
static int uncovered; /* the window shows nothing of what was drawn */
static int lcd_fresh, strip_fresh; /* there is something new in lcd, and in the status line */
static void present(int full)
{
    static int frames, fails, was_full = -1, owed;
    static uint32_t ui_shown[SCREEN_W * SCREEN_H];
    static Uint32 shown_at;
    const int top = full ? 0 : STRIP_Y * SCREEN_W, rest = SCREEN_W * SCREEN_H - top;
    if (layout())
        uncovered = 1;
    int all = uncovered || screen_reset || full != was_full || frames < 200 || SDL_GetTicks() - shown_at > 1000;
    /* In play nothing is compared: the pictures are twice as large as the cache that the synth needs. */
    int ui_new = all || (full ? memcmp(ui, ui_shown, sizeof ui) != 0 : strip_fresh);
    int lcd_new = all || (!full && lcd_fresh);
    lcd_fresh = strip_fresh = uncovered = 0;
    frames++;
    /* The same picture: the processor is the synth's. But a new one is handed over some times more, for a screen that
     * shows what it was given only when the next one comes. */
    owed = ui_new || lcd_new ? 3 : owed - 1;
    if (owed < 0) {
        owed = 0;
        return;
    }
    was_full = full;
    if (ui_new || lcd_new)
        shown_at = SDL_GetTicks();
    if (ui_new && full)
        memcpy(ui_shown, ui, sizeof ui);
    for (int i = top; ui_new && i < SCREEN_W * SCREEN_H; i++) /* opaque: MustardOS shows the alpha channel */
        ui[i] |= 0xFF000000u;
    for (int i = 0; lcd_new && i < VXT_LCD_W * VXT_LCD_H; i++)
        lcd[i] |= 0xFF000000u;
    if (screen_reset)
        make_screen(screen_reset == 2), screen_reset = 0, layout();
    was_full = full;
    int bad = !ren || !tex_ui || !tex_lcd;
    if (!bad) {
        SDL_SetRenderDrawColor(ren, C_BG >> 16, (C_BG >> 8) & 255, C_BG & 255, 255);
        SDL_RenderClear(ren);
        if (ui_new) {
            SDL_Rect part = {0, top / SCREEN_W, SCREEN_W, rest / SCREEN_W};
            bad |= SDL_UpdateTexture(tex_ui, &part, ui + top, SCREEN_W * 4) < 0;
        }
        if (full)
            bad |= SDL_RenderCopy(ren, tex_ui, NULL, &at.box) < 0;
        else {
            SDL_Rect from = {0, STRIP_Y, SCREEN_W, SCREEN_H - STRIP_Y};
            if (lcd_new)
                bad |= SDL_UpdateTexture(tex_lcd, NULL, lcd, VXT_LCD_W * 4) < 0;
            bad |= SDL_RenderCopy(ren, tex_lcd, NULL, &at.lcd) < 0;
            bad |= SDL_RenderCopy(ren, tex_ui, &from, &at.strip) < 0;
        }
        SDL_RenderPresent(ren);
    }
    if (bad && SDL_GetTicks() - last_rebuild > 1000)
        make_screen(++fails > 2 || !ren), was_full = -1;
    if (frames == 10)
        screen_wake();
    if (frames == 10 + 75 && getenv("VX_SCREEN_WAKE")) /* after the wake's second pass */
        make_screen(1), was_full = -1;
}

/* A picture for a wait during which nothing is drawn */
static void notice(const char *text)
{
    gfx_clear(C_BG);
    gfx_text((SCREEN_W - gfx_text_w(text, FONT_SMALL)) / 2, 220, text, C_FG, FONT_SMALL);
    for (int i = 0; i < 3; i++)
        present(1);
}

static void d_fill(int x, int y, int w, int h, unsigned c, void *ud) { (void)ud, gfx_fill(x, y, w, h, c); }
static void d_text(int x, int y, const char *s, unsigned c, void *ud) { (void)ud, gfx_text(x, y, s, c, FONT_SMALL); }

static UapDraw pop_draw(void)
{
    UapDraw d = {.fill = d_fill, .text = d_text, .cw = gfx_text_w("M", FONT_SMALL), .lh = gfx_font_h(FONT_SMALL) + 6,
                 .shade = 0, .box = C_BOX, .frame = C_FRAME, .title = C_ACC, .fg = C_FG, .dim = C_DIM, .sel = C_SEL,
                 .accent = C_ACC, .warn = C_WARN};
    return d;
}

/* text cut to fit w pixels, its end kept (paths) or its start */
static void text_fit(int x, int y, int w, const char *s, unsigned c, int keep_end)
{
    char b[256];
    int len = (int)strlen(s), cw = gfx_text_w("M", FONT_SMALL), room = cw > 0 ? w / cw : 0;
    if (room > (int)sizeof b - 1)
        room = sizeof b - 1;
    if (len <= room)
        snprintf(b, sizeof b, "%s", s);
    else if (keep_end && room > 2)
        snprintf(b, sizeof b, "..%s", s + len - room + 2);
    else
        snprintf(b, sizeof b, "%.*s", room, s);
    gfx_text(x, y, b, c, FONT_SMALL);
}

/* the LCD twice its size and darker, behind a menu */
static void backdrop(void)
{
    for (int y = 0; y < SCREEN_H; y++)
        for (int x = 0; x < SCREEN_W; x++)
            ui[y * SCREEN_W + x] = (lcd[(y / 2) * VXT_LCD_W + x / 2] >> 2) & 0x3f3f3f;
}

/* ================================================================ lists: the menu and the file browser */
enum { PAGE_SYNTH, PAGE_MENU, PAGE_FILES };
static int page = PAGE_SYNTH, quit, naming_card, naming_project;
/* What the menu shows for the two choices that need a restart of the engine: it takes seconds, so it comes once,
 * when the menu is left (menu_leave) */
static int want_system, want_sharing;

enum { M_SAMPLES, M_LOAD, M_SAVE, M_CARD, M_NEWCARD, M_EJECT, M_SYSTEM, M_GAIN, M_FILL, M_HELPERS, M_STICK, M_AUDIO, M_SPEED, M_FRESH, M_QUIT, M_COUNT };
static int menu_sel;
static Uint32 fresh_asked;

static void menu_row(int i, char *l, char *v, int n)
{
    static const char *const names[M_COUNT] = {"Import samples ...", "Load a project (.prj) ...", "Save project as ...", "Insert a CompactFlash image ...",
        "New CompactFlash image ...", "Eject the card", "System", "Input level", "Latency", "Engine threads", "Right stick", "Audio settings ...",
        "Speed test (2 minutes)", "Forget the synth's memory", "Quit"};
    snprintf(l, (size_t)n, "%s", names[i]);
    v[0] = 0;
    if (i == M_SYSTEM)
        snprintf(v, (size_t)n, "< %s >", system_names[want_system]);
    if (i == M_GAIN && set.gain == GAIN_AUTO)
        snprintf(v, (size_t)n, "< auto for VC-2 >");
    else if (i == M_GAIN)
        snprintf(v, (size_t)n, "< +%d dB >", set.gain);
    if (i == M_FILL)
    {
        VxtStats s = {.fill = set.fill};
        if (vxt)
            vxt_stats(vxt, &s);
        snprintf(v, (size_t)n, set.fill ? "< %d ms >" : s.fill ? "< auto, now %d ms >" : "< auto >",
                 ((set.fill ? set.fill : s.fill) * 1000 + RATE / 2) / RATE);
    }
    if (i == M_HELPERS)
        snprintf(v, (size_t)n, "< %s >", sharing_names[want_sharing]);
    if (i == M_STICK)
        snprintf(v, (size_t)n, "< %s >", stick_names[set.pen]);
    if (i == M_EJECT) {
        const char *s = strrchr(set.card, '/');
        snprintf(v, (size_t)n, "%.60s", set.card[0] ? (s ? s + 1 : set.card) : "no card");
    }
    if (i == M_FRESH && SDL_GetTicks() < fresh_asked)
        snprintf(v, (size_t)n, "A again: yes");
}

#define FILES_MAX 1000
typedef struct {
    char name[256];
    int dir, marked;
} FileRow;
static FileRow files[FILES_MAX];
enum { PICK_SAMPLES, PICK_CARD, PICK_PROJECT };
static int nfiles, file_sel, picking;
static Uint32 load_asked; /* A again before then loads the project */
static char files_dir[PATHN];

static int by_name(const void *a, const void *b)
{
    const FileRow *x = a, *y = b;
    return x->dir != y->dir ? y->dir - x->dir : strcasecmp(x->name, y->name);
}

/* a project folder without ".prj" at its end */
static int is_project(const char *dir)
{
    int found = 0;
    DIR *d = opendir(dir);
    for (struct dirent *f; d && (f = readdir(d));)
        found |= !strcasecmp(f->d_name, "patch");
    if (d)
        closedir(d);
    return found;
}

static void files_list(const char *dir)
{
    static const char *const audio[] = {".wav", ".aif", ".aiff", NULL}, *const cards[] = {".img", ".bin", ".cf", ".dd", NULL},
                      *const prj[] = {".prj", NULL};
    char real[PATH_MAX];
    if (!realpath(dir, real) || strlen(real) >= sizeof files_dir)
        return;
    DIR *d = opendir(real);
    if (!d) {
        say(1, "cannot open %s", real);
        return;
    }
    snprintf(files_dir, sizeof files_dir, "%s", real);
    nfiles = file_sel = 0;
    if (strcmp(real, "/"))
        files[nfiles++] = (FileRow){"..", 2, 0};
    for (struct dirent *f; nfiles < FILES_MAX && (f = readdir(d));) {
        char p[PATHN + 256];
        struct stat st;
        if (f->d_name[0] == '.')
            continue;
        snprintf(p, sizeof p, "%s/%s", real, f->d_name);
        if (stat(p, &st) != 0)
            continue;
        int project = picking == PICK_PROJECT && S_ISDIR(st.st_mode) && (has_ext(f->d_name, prj) || is_project(p)); /* picked whole */
        if (!S_ISDIR(st.st_mode) && (picking == PICK_PROJECT || !has_ext(f->d_name, picking == PICK_CARD ? cards : audio)))
            continue;
        FileRow *r = &files[nfiles++];
        snprintf(r->name, sizeof r->name, "%s", f->d_name);
        r->dir = S_ISDIR(st.st_mode) && !project ? 1 : 0;
        r->marked = 0;
    }
    closedir(d);
    qsort(files, (size_t)nfiles, sizeof *files, by_name);
}

static void files_open(int what)
{
    static const char *const owns[] = {"samples", "cards", "projects"};
    const char *const wants[] = {set.samples, set.cards, set.projects};
    const char *want = wants[what], *own = owns[what];
    picking = what;
    load_asked = 0;
    mkdir(own, 0755);
    files_list(access(want, R_OK) == 0 ? want : own);
    page = PAGE_FILES;
}

/* the marked files, or with none marked: only the chosen one, or all */
static void import(int all)
{
    static char paths[FILES_MAX][PATHN + 256];
    const char *list[FILES_MAX];
    int n = 0, marked = 0;
    for (int i = 0; i < nfiles; i++)
        marked += files[i].marked;
    for (int i = 0; i < nfiles; i++)
        if (!files[i].dir && (marked ? files[i].marked : all || i == file_sel)) {
            snprintf(paths[n], sizeof paths[n], "%s/%s", files_dir, files[i].name);
            list[n] = paths[n];
            n++;
        }
    if (!n)
        return;
    if (vxt_import(vxt, list, n)) {
        say(0, "importing %d sample%s ...", n, n > 1 ? "s" : "");
        snprintf(set.samples, sizeof set.samples, "%s", files_dir);
        settings_save();
        page = PAGE_SYNTH;
    } else
        say(1, "could not read the samples");
}

static void files_button(int b)
{
    FileRow *r = nfiles ? &files[file_sel] : NULL;
    if (b != BI_A)
        load_asked = 0;
    if ((b == BI_UP || b == BI_DOWN) && nfiles)
        file_sel = (file_sel + (b == BI_UP ? nfiles - 1 : 1)) % nfiles;
    if (b == BI_L1 || b == BI_R1)
        file_sel = SDL_max(0, SDL_min(nfiles - 1, file_sel + (b == BI_L1 ? -12 : 12)));
    if (b == BI_LEFT || (b == BI_A && r && r->dir)) {
        char p[PATHN + 256];
        snprintf(p, sizeof p, "%s/%s", files_dir, b == BI_LEFT ? ".." : r->name);
        files_list(p);
    } else if (b == BI_A && r && picking == PICK_PROJECT) {
        char p[PATHN + 256];
        if (SDL_GetTicks() >= load_asked) {
            load_asked = SDL_GetTicks() + 5000;
            say(1, "A again: load it, replacing all patches and samples");
            return;
        }
        snprintf(p, sizeof p, "%s/%s", files_dir, r->name);
        if (!vxt_load_project(vxt, p)) {
            say(1, "could not read %s", r->name);
            return;
        }
        say(0, "loading %s ...", r->name);
        snprintf(set.projects, sizeof set.projects, "%s", files_dir);
        settings_save();
        page = PAGE_SYNTH;
    } else if (b == BI_A && r && picking == PICK_CARD) {
        char p[PATHN + 256];
        snprintf(p, sizeof p, "%s/%s", files_dir, r->name);
        if (vxt_card_insert(vxt, p))
            say(0, "inserting %s ...", r->name);
        snprintf(set.cards, sizeof set.cards, "%s", files_dir);
        settings_save();
        page = PAGE_SYNTH;
    } else if (b == BI_A && r)
        import(0);
    if (b == BI_X && r && !r->dir && picking == PICK_SAMPLES)
        r->marked = !r->marked, file_sel = SDL_min(nfiles - 1, file_sel + 1);
    if (b == BI_START && picking == PICK_SAMPLES)
        import(1);
    if (b == BI_B)
        page = PAGE_MENU;
}

static void menu_open(void)
{
    page = PAGE_MENU;
    want_system = set.system;
    want_sharing = set.sharing;
}

static void menu_leave(void)
{
    page = PAGE_SYNTH;
    if (want_system == set.system && want_sharing == set.sharing)
        return;
    engine_stop(1);
    set.system = want_system;
    set.sharing = want_sharing;
    settings_save();
    engine_start();
}

static void menu_change(int i, int d)
{
    static const int fills[] = {0, 128, 256, 384, 512, 768, 1024, 1536, 2048, 3072, 4096};
    if (i == M_SYSTEM)
        want_system = (want_system + d + 3) % 3;
    if (i == M_GAIN) { /* auto, 0, +6 ... +48 */
        int k = set.gain == GAIN_AUTO ? 0 : set.gain / 6 + 1;
        k = SDL_max(0, SDL_min(9, k + d));
        set.gain = k ? (k - 1) * 6 : GAIN_AUTO;
        atomic_store(&in_gain_now, set.gain);
        settings_save();
    }
    if (i == M_FILL) {
        int k = 0;
        while (k < 10 && fills[k] < set.fill)
            k++;
        set.fill = fills[SDL_max(0, SDL_min(10, k + d))];
        if (vxt)
            vxt_set_fill(vxt, set.fill);
    }
    if (i == M_HELPERS)
        want_sharing = !want_sharing;
    if (i == M_STICK)
        set.pen = (set.pen + d + 3) % 3;
    settings_save();
}

/* ---------------------------------------------------------------- the speed test, on a thread of its own */
static atomic_int speed_on, speed_percent; /* 1: it runs, 2: it is over */
static pthread_t speed_thread;
static FILE *speed_file;

static double now_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

/* the clock the processor really runs at: a chain of additions, one a cycle */
static void *clock_mhz(void *out)
{
    double t = now_s();
    unsigned long n = 20000000, x = 1;
#ifdef __aarch64__
    for (unsigned long i = 0; i < n; i++)
        __asm__ volatile("add %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\n"
                         "add %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\nadd %0,%0,#1\n"
                         "add %0,%0,#1\nadd %0,%0,#1\n" : "+r"(x));
    *(double *)out = (double)n * 16 / (now_s() - t) / 1e6;
#else
    (void)n, (void)x, (void)t;
    *(double *)out = 0;
#endif
    return NULL;
}

static void speed_clock(const char *when)
{
    double mhz[4] = {0};
    pthread_t t[4];
    int n = 0;
    clock_mhz(&mhz[0]);
    fprintf(speed_file, "clock %s: one core %.0f MHz", when, mhz[0]);
    while (n < 4 && pthread_create(&t[n], NULL, clock_mhz, &mhz[n]) == 0)
        n++;
    for (int i = 0; i < n; i++)
        pthread_join(t[i], NULL);
    fprintf(speed_file, ", four at once %.0f %.0f %.0f %.0f\n", mhz[0], mhz[1], mhz[2], mhz[3]);
    fflush(speed_file);
}

/* the processor's own counters, for this thread and those it starts; -1 where the kernel has none */
static int counter(unsigned long long config)
{
    struct perf_event_attr a = {.type = PERF_TYPE_HARDWARE, .size = sizeof a, .config = config, .inherit = 1,
                                .exclude_kernel = 1, .exclude_hv = 1};
    return (int)syscall(SYS_perf_event_open, &a, 0, -1, -1, 0);
}

/* A profile of the speed test, for profile.txt: a timer on a thread's own processor time stops it some hundred times
 * a second, and the handler keeps where it was. The file has addresses and, where the engine's compiled code was
 * busy, the few instructions around them. */
enum { PROF_THREADS = 2, PROF_MAX = 20000 };
static struct { uintptr_t pc, lr; } prof_at[PROF_THREADS][PROF_MAX];
static atomic_int prof_n[PROF_THREADS];
static timer_t prof_timer[PROF_THREADS];
static int prof_made[PROF_THREADS];

static void prof_hit(int sig, siginfo_t *si, void *context)
{
    (void)sig;
    const ucontext_t *u = context;
    int t = si->si_value.sival_int & 1, i = atomic_fetch_add(&prof_n[t], 1);
    if (i < PROF_MAX) {
#ifdef __aarch64__
        prof_at[t][i].pc = (uintptr_t)u->uc_mcontext.pc;
        prof_at[t][i].lr = (uintptr_t)u->uc_mcontext.regs[30];
#else
        prof_at[t][i].pc = (uintptr_t)u->uc_mcontext.gregs[REG_RIP];
        prof_at[t][i].lr = 0;
#endif
    }
}

/* t 0: this thread; 1: the effects chip's */
static void prof_start(int t)
{
    pid_t tid = (pid_t)syscall(SYS_gettid);
    if (t) {
        DIR *d = opendir("/proc/self/task");
        tid = 0;
        for (struct dirent *e; d && (e = readdir(d));) {
            char path[300], name[32] = "";
            snprintf(path, sizeof path, "/proc/self/task/%s/comm", e->d_name);
            FILE *f = fopen(path, "r");
            if (f && fgets(name, sizeof name, f) && !strncmp(name, "vxt-esp", 7))
                tid = (pid_t)atoi(e->d_name);
            if (f)
                fclose(f);
        }
        if (d)
            closedir(d);
    }
    atomic_store(&prof_n[t], 0);
    if (!tid)
        return;
    struct sigaction sa = {.sa_flags = SA_SIGINFO | SA_RESTART};
    sa.sa_sigaction = prof_hit;
    sigaction(SIGPROF, &sa, NULL);
    struct sigevent ev = {.sigev_notify = SIGEV_THREAD_ID, .sigev_signo = SIGPROF};
    ev.sigev_value.sival_int = t;
    ev._sigev_un._tid = tid;
    clockid_t clock = (clockid_t)((~(unsigned)tid << 3) | 6); /* the thread's processor time, as the kernel names it */
    struct itimerspec it = {{0, 1000000}, {0, 1000000}};
    prof_made[t] = timer_create(clock, &ev, &prof_timer[t]) == 0;
    if (prof_made[t])
        timer_settime(prof_timer[t], 0, &it, NULL);
}

static int by_pc(const void *a, const void *b)
{
    return memcmp(a, b, sizeof(uintptr_t)) ? (*(const uintptr_t *)a > *(const uintptr_t *)b ? 1 : -1) : 0;
}

static void prof_end(FILE *f, const char *line)
{
    for (int t = 0; t < PROF_THREADS; t++) {
        if (prof_made[t])
            timer_delete(prof_timer[t]);
        prof_made[t] = 0;
    }
    char maps[512];
    FILE *m = fopen("/proc/self/maps", "r");
    fprintf(f, "== %s\n", line);
    struct { uintptr_t from, to; } jit[256];
    int njit = 0;
    while (m && fgets(maps, sizeof maps, m)) {
        unsigned long a, b;
        char x[8], file[256] = "";
        if (sscanf(maps, "%lx-%lx %7s %*s %*s %*s %255s", &a, &b, x, file) < 3 || x[2] != 'x')
            continue;
        fprintf(f, "map %s", maps);
        if (!file[0] && x[0] == 'r' && njit < 256)
            jit[njit].from = a, jit[njit++].to = b;
    }
    if (m)
        fclose(m);
    for (int t = 0; t < PROF_THREADS; t++) {
        int n = SDL_min(atomic_load(&prof_n[t]), PROF_MAX);
        fprintf(f, "thread %d: %d samples\n", t, n);
        qsort(prof_at[t], (size_t)n, sizeof prof_at[t][0], by_pc);
        for (int i = 0, k; i < n; i = k) {
            for (k = i; k < n && prof_at[t][k].pc == prof_at[t][i].pc;)
                k++;
            fprintf(f, "%d %lx %lx", k - i, (unsigned long)prof_at[t][i].pc, (unsigned long)prof_at[t][i].lr);
            for (int j = 0; j < njit && k - i > 1; j++) /* compiled code: the instructions around it */
                if (prof_at[t][i].pc >= jit[j].from + 16 && prof_at[t][i].pc + 16 < jit[j].to)
                    for (int w = -4; w < 4; w++)
                        fprintf(f, " %08x", ((const uint32_t *)prof_at[t][i].pc)[w]);
            fputc('\n', f);
        }
    }
    fflush(f);
}

static FILE *prof_file;
static int counters[4];
static unsigned long long counted[4];

static void speed_line(const char *line, int pc, void *ud)
{
    (void)ud;
    unsigned long long v[4] = {0};
    if (!strcmp(line, "profile")) { /* the next line is the end of a longer stretch */
        prof_start(0);
        prof_start(1);
        return;
    }
    if (prof_file && (prof_made[0] || prof_made[1]))
        prof_end(prof_file, line);
    fprintf(speed_file, "%s", line);
    for (int i = 0; i < 4; i++)
        if (counters[i] >= 0 && read(counters[i], &v[i], 8) != 8)
            v[i] = 0;
    if (line[0] == ' ' && v[0] > counted[0]) /* all since the line before: settling too */
        fprintf(speed_file, "  | instructions a cycle %.2f, cache misses per 1000 %.1f, branch %.1f",
                (double)(v[1] - counted[1]) / (double)(v[0] - counted[0]),
                1e3 * (double)(v[2] - counted[2]) / (double)(v[1] - counted[1] + 1),
                1e3 * (double)(v[3] - counted[3]) / (double)(v[1] - counted[1] + 1));
    memcpy(counted, v, sizeof v);
    fputc('\n', speed_file);
    fflush(speed_file);
    atomic_store(&speed_percent, pc);
}

static void *speed_run(void *ud)
{
    static const unsigned long long what[4] = {PERF_COUNT_HW_CPU_CYCLES, PERF_COUNT_HW_INSTRUCTIONS,
                                               PERF_COUNT_HW_CACHE_MISSES, PERF_COUNT_HW_BRANCH_MISSES};
    (void)ud;
    fprintf(speed_file, "VXT Brick %s speed test: milliseconds of work per second of sound; it must stay below 1000\n",
            VX_VERSION);
    speed_clock("before");
    for (int i = 0; i < 4; i++)
        counters[i] = counter(what[i]);
    prof_file = fopen("profile.txt", "w");
    int bad = vxt_speed_test(package, "cache", speed_line, NULL);
    if (prof_file)
        fclose(prof_file);
    prof_file = NULL;
    for (int i = 0; i < 4; i++)
        if (counters[i] >= 0)
            close(counters[i]);
    speed_clock("after");
    fclose(speed_file);
    atomic_store(&speed_on, 2);
    return bad ? &speed_on : NULL;
}

static void speed_start(void)
{
    if (atomic_load(&speed_on) || !(speed_file = fopen("speed.txt", "w")))
        return;
    engine_stop(1);
    atomic_store(&speed_percent, 0);
    atomic_store(&speed_on, 1);
    if (pthread_create(&speed_thread, NULL, speed_run, NULL) != 0) {
        fclose(speed_file);
        atomic_store(&speed_on, 0);
        engine_start();
    }
}

static void speed_tick(void)
{
    if (atomic_load(&speed_on) != 2)
        return;
    void *bad;
    pthread_join(speed_thread, &bad);
    atomic_store(&speed_on, 0);
    page = PAGE_SYNTH;
    engine_start();
    say(bad != NULL, bad ? "the speed test failed: see speed.txt" : "done: the results are in speed.txt and profile.txt");
}

static void menu_button(int b)
{
    int ready = vxt && state == VXT_READY, i = menu_sel;
    if (b == BI_UP || b == BI_DOWN)
        menu_sel = (menu_sel + (b == BI_UP ? M_COUNT - 1 : 1)) % M_COUNT;
    if (b == BI_LEFT || b == BI_RIGHT)
        menu_change(i, b == BI_LEFT ? -1 : 1);
    if (b == BI_B)
        menu_leave();
    if (b != BI_A)
        return;
    if (i != M_QUIT && i != M_SPEED && (want_system != set.system || want_sharing != set.sharing)) {
        menu_leave(); /* first the restart: what else was chosen needs the new engine */
        return;
    }
    if (!ready && (i <= M_EJECT || i == M_FRESH)) {
        say(1, "the synth is not running yet");
        return;
    }
    switch (i) {
    case M_SAMPLES: files_open(PICK_SAMPLES); break;
    case M_LOAD: files_open(PICK_PROJECT); break;
    case M_SAVE: {
        NpOpen o = {.title = "PROJECT NAME", .name = "PROJECT1"};
        naming_project = 1, naming_card = 0;
        np_open(&o);
        break;
    }
    case M_CARD: files_open(PICK_CARD); break;
    case M_NEWCARD: {
        NpOpen o = {.title = "NEW CARD, 128 MB", .name = "CARD1"};
        naming_card = 1, naming_project = 0;
        np_open(&o);
        break;
    }
    case M_EJECT:
        if (set.card[0])
            vxt_card_eject(vxt);
        break;
    case M_AUDIO: page = PAGE_SYNTH, uap_open(1); break;
    case M_SPEED: set.sharing = want_sharing, settings_save(), speed_start(); break;
    case M_FRESH:
        if (SDL_GetTicks() < fresh_asked) {
            char st[64];
            state_path(st, sizeof st);
            engine_stop(0);
            unlink(st);
            strcat(st, ".bak"); /* the save before it */
            unlink(st);
            engine_start();
            page = PAGE_SYNTH;
        }
        fresh_asked = SDL_GetTicks() + 4000;
        break;
    case M_QUIT: set.sharing = want_sharing, settings_save(), quit = 1; break;
    default: menu_change(i, 1);
    }
}

static void card_named(void)
{
    char name[NP_NAME_MAX + 1], none[NP_NAME_MAX + 1], p[PATHN];
    int folder;
    np_result(name, sizeof name, &folder, none, sizeof none);
    mkdir("cards", 0755);
    snprintf(p, sizeof p, "cards/%s.img", name);
    if (vxt && vxt_card_create(vxt, p, 128))
        say(0, "making %s.img ...", name);
    page = PAGE_SYNTH;
}

static void project_named(void)
{
    char name[NP_NAME_MAX + 1], none[NP_NAME_MAX + 1], p[PATHN];
    int folder;
    np_result(name, sizeof name, &folder, none, sizeof none);
    mkdir("projects", 0755);
    snprintf(p, sizeof p, "projects/%s.prj", name);
    if (access(p, F_OK) == 0)
        say(1, "%s.prj is there already: choose another name", name);
    else if (vxt && vxt_save_project(vxt, p)) {
        snprintf(set.projects, sizeof set.projects, "projects");
        say(0, "saving the project ...");
    }
    page = PAGE_SYNTH;
}

static void draw_box(const char *title, const char *hint)
{
    backdrop();
    gfx_fill(30, 20, 580, 440, C_BOX);
    gfx_rect(30, 20, 580, 440, 1, C_FRAME);
    text_fit(46, 32, 548, title, C_ACC, 1);
    text_fit(46, 434, 548, hint, C_DIM, 0);
}

static void draw_menu(void)
{
    draw_box("VXT BRICK " VX_VERSION, "A choose  left/right change  B back  hold MENU: audio");
    for (int i = 0; i < M_COUNT; i++) {
        char l[200], v[200];
        int y = 62 + i * 24;
        menu_row(i, l, v, sizeof l);
        if (i == menu_sel)
            gfx_fill(38, y - 4, 564, 24, C_SEL);
        gfx_text(50, y, l, C_FG, FONT_SMALL);
        text_fit(590 - SDL_min(270, gfx_text_w(v, FONT_SMALL)), y, 270, v, C_ACC, 0);
    }
}

enum { FILE_ROWS = 12 };
static int files_top(void) { return SDL_max(0, SDL_min(file_sel - FILE_ROWS / 2, nfiles - FILE_ROWS)); }

static void draw_files(void)
{
    draw_box(files_dir, picking == PICK_CARD ? "A insert or open  left: folder up  B back"
             : picking == PICK_PROJECT ? "A load or open  left: folder up  B back"
                                    : "A import  X mark  START: all, or the marked  B back");
    int top = files_top();
    for (int i = top; i < nfiles && i < top + FILE_ROWS; i++) {
        int y = 66 + (i - top) * 30;
        if (i == file_sel)
            gfx_fill(38, y - 5, 564, 28, C_SEL);
        if (files[i].marked)
            gfx_text(44, y, "*", C_ACC, FONT_SMALL);
        text_fit(60, y, 500, files[i].name, files[i].dir ? C_ACC : C_FG, 0);
        if (files[i].dir == 1)
            gfx_text(576, y, ">", C_DIM, FONT_SMALL);
    }
    if (nfiles <= 1)
        gfx_text(60, 110, picking == PICK_CARD ? "no card images here (.img, .bin, .cf, .dd)"
                          : picking == PICK_PROJECT ? "no .prj folders here" : "no samples here (.wav, .aif)", C_DIM,
                 FONT_SMALL);
}

/* ================================================================ the panel and the keys */
static int held[BI_COUNT], sent_note[BI_COUNT], octave, keys_locked;
static float sx[2], sy[2];
static float pen_x = 160, pen_y = 120;
static int pen_down;
static PadNav nav;

static int keys_on(void) { return keys_locked != held[BI_R2]; }

/* the eight keys: one octave of C major from the D-pad's bottom to the face buttons' right */
static int key_of(int b)
{
    static const struct { int b, n; } k[] = {{BI_DOWN, 0}, {BI_LEFT, 2}, {BI_UP, 4}, {BI_RIGHT, 5},
                                             {BI_B, 7}, {BI_Y, 9}, {BI_X, 11}, {BI_A, 12}};
    for (int i = 0; i < 8; i++)
        if (k[i].b == b)
            return SDL_max(0, SDL_min(127, 60 + 12 * octave + k[i].n));
    return -1;
}

static int switch_of(int b)
{
    switch (b) {
    case BI_UP: return VXT_SW_UP;
    case BI_DOWN: return VXT_SW_DOWN;
    case BI_LEFT: return VXT_SW_LEFT;
    case BI_RIGHT: return VXT_SW_RIGHT;
    case BI_A: return VXT_SW_ENTER;
    case BI_Y: return VXT_SW_EXIT;
    case BI_L1: return VXT_SW_BANK_DOWN;
    case BI_R1: return VXT_SW_BANK_UP;
    case BI_L2: return VXT_SW_SHIFT;
    case BI_SELECT: return VXT_SW_MODE;
    case BI_START: return VXT_SW_MENU;
    case BI_L3: return VXT_SW_PREVIEW;
    default: return -1;
    }
}

static int pressed_switch[BI_COUNT]; /* the switch a button holds down, plus 1 */

static void pen(int down)
{
    if (vxt && (down || pen_down))
        vxt_touch(vxt, (int)pen_x, (int)pen_y, down);
    pen_down = down;
}

/* everything a button holds down is let go: the page changes */
static void release_all(void)
{
    for (int b = 0; b < BI_COUNT; b++) {
        if (sent_note[b])
            ui_midi(0x80, sent_note[b] - 1, 0), sent_note[b] = 0;
        if (pressed_switch[b] && vxt)
            vxt_switch(vxt, pressed_switch[b] - 1, 0);
        pressed_switch[b] = 0;
    }
    pen(0);
    pn_release_all(&nav);
}

static void dial(const PnAction *a)
{
    if (a->kind == PN_CHANGE && vxt && !keys_on())
        vxt_dial(vxt, a->dir * (a->speed == PN_COARSE ? 4 : 1));
}

static void synth_button(int b, int down)
{
    if (!down) {
        PnAction a;
        if (sent_note[b])
            ui_midi(0x80, sent_note[b] - 1, 0), sent_note[b] = 0;
        if (pressed_switch[b])
            vxt_switch(vxt, pressed_switch[b] - 1, 0), pressed_switch[b] = 0;
        if (b == BI_X || b == BI_B)
            pn_button(&nav, b == BI_X ? PN_X : PN_B, 0, SDL_GetTicks(), &a);
        if (b == BI_R3)
            pen(0);
        return;
    }
    if (b == BI_F1) {
        keys_locked = !keys_locked;
        say(0, keys_locked ? "the buttons play notes" : "the buttons are the panel");
        return;
    }
    if (b == BI_F2) {
        set.pen = (set.pen + 1) % 3;
        settings_save();
        say(0, set.pen == STICK_PEN ? "right stick: pen, click to touch" : set.pen == STICK_PAD ? "right stick: Time Trip pad"
            : "right stick: knobs. left/right: which, up/down: turn");
        return;
    }
    if (b == BI_R3) {
        if (set.pen == STICK_PEN)
            pen(1);
        return;
    }
    if (keys_on()) {
        int n = key_of(b);
        if (n >= 0)
            sent_note[b] = n + 1, ui_midi(0x90, n, 100);
        if (b == BI_L1 || b == BI_R1) {
            octave = SDL_max(-4, SDL_min(4, octave + (b == BI_L1 ? -1 : 1)));
            say(0, "octave %+d", octave);
        }
        if (n >= 0 || b == BI_L1 || b == BI_R1)
            return;
    }
    if (b == BI_X || b == BI_B) {
        PnAction a;
        if (pn_button(&nav, b == BI_X ? PN_X : PN_B, 1, SDL_GetTicks(), &a))
            dial(&a);
        return;
    }
    int sw = switch_of(b);
    if (sw >= 0)
        vxt_switch(vxt, sw, 1), pressed_switch[b] = sw + 1;
}

/* the sticks: left bends and modulates; right moves the pen or the Time Trip pad. Sent when a value changes */
/* The knobs under the screen, by their red numbers on it. The synth is told a knob's place, not its steps, and does
 * not say where its value is: each starts in the middle, so the first turn may jump. */
static float knob_at[8] = {64, 64, 64, 64, 64, 64, 64, 64};
static void knob_turn(int knob, float by)
{
    int was = (int)knob_at[knob];
    knob_at[knob] = SDL_max(0.f, SDL_min(127.f, knob_at[knob] + by));
    if ((int)knob_at[knob] != was) {
        vxt_knob(vxt, knob, (int)knob_at[knob]);
        say(0, "knob %d: %d", knob + 1, (int)knob_at[knob]);
    }
}

static void knob_stick(void)
{
    static int knob;
    static Uint32 last, next;
    Uint32 now = SDL_GetTicks();
    float x = sx[1], y = sy[1], step = 0.15f * (float)SDL_min(now - last, 100u); /* end to end in under a second */
    last = now;
    if (fabsf(x) < 0.5f)
        next = 0;
    else if (fabsf(x) > fabsf(y) && now >= next) {
        next = now + (next ? 200 : 350);
        knob = (knob + (x > 0 ? 1 : 7)) % 8;
        say(0, "knob %d", knob + 1);
    }
    if (y == 0.f || fabsf(x) > fabsf(y))
        return;
    knob_turn(knob, y * fabsf(y) * step);
}

static void sticks(void)
{
    static int bend = 8192, mod, px = 64, py = 64;
    int b = SDL_max(0, SDL_min(16383, 8192 + (int)lrintf(sx[0] * 8191.f)));
    int m = (int)lrintf(SDL_max(0.f, sy[0]) * 127.f);
    if (b != bend)
        bend = b, ui_midi(0xE0, b & 127, b >> 7);
    if (m != mod)
        mod = m, ui_midi(0xB0, 1, m);
    if (set.pen == STICK_KNOBS) {
        knob_stick();
        return;
    }
    if (set.pen == STICK_PEN) {
        static Uint32 last;
        Uint32 now = SDL_GetTicks();
        float step = 0.2f * (float)SDL_min(now - last, 100u); /* 200 LCD pixels a second at full tilt */
        last = now;
        if (sx[1] != 0.f || sy[1] != 0.f) {
            pen_x = SDL_max(0.f, SDL_min(319.f, pen_x + sx[1] * fabsf(sx[1]) * step));
            pen_y = SDL_max(0.f, SDL_min(239.f, pen_y - sy[1] * fabsf(sy[1]) * step));
            if (pen_down)
                pen(1);
        }
        return;
    }
    int x = SDL_min(127, 64 + (int)lrintf(sx[1] * 64.f)), y = SDL_min(127, 64 + (int)lrintf(sy[1] * 64.f));
    if (x != px)
        px = x, ui_midi(0xB0, vxt_controller_cc(2), x);
    if (y != py)
        py = y, ui_midi(0xB0, vxt_controller_cc(3), y);
}

static int pen_seen(void)
{
    static Uint32 moved;
    if (sx[1] != 0.f || sy[1] != 0.f || pen_down)
        moved = SDL_GetTicks() + 2500;
    return set.pen == STICK_PEN && SDL_GetTicks() <= moved;
}

static void draw_pen(void)
{
    if (!pen_seen())
        return;
    lcd_fresh = 1;
    for (int d = -5; d <= 5; d++) {
        int x = (int)pen_x, y = (int)pen_y;
        uint32_t c = pen_down ? C_WARN : 0xffffff;
        if (d == 0)
            continue;
        if (x + d >= 0 && x + d < VXT_LCD_W)
            lcd[y * VXT_LCD_W + x + d] = c;
        if (y + d >= 0 && y + d < VXT_LCD_H)
            lcd[(y + d) * VXT_LCD_W + x] = c;
    }
}

static float mic_peak; /* the loudest input since the last line of the log */

/* what is heard of the audio input: what VC-2 or a V-Synth patch with EXT IN plays */
static void mic_says(char *out, int n, int have)
{
    static float shown;
    static Uint32 at;
    if (SDL_GetTicks() - at >= 300) {
        at = SDL_GetTicks();
        shown = atomic_exchange(&in_peak, 0.f);
        mic_peak = SDL_max(mic_peak, shown);
    }
    if (!have && !atomic_load(&test_voice))
        snprintf(out, (size_t)n, "INPUT: none");
    else if (shown < 0.0001f)
        snprintf(out, (size_t)n, "INPUT: silent");
    else
        snprintf(out, (size_t)n, "INPUT %.0f dB  gain +%.0f", (double)(20.f * log10f(shown)),
                 (double)(20.f * log10f(SDL_max(1.f, atomic_load(&in_gain_is)))));
}

/* The synth's own load and drops, every 5 s: the log's other lines only know the audio interface. */
static void synth_log(void)
{
    static Uint32 said;
    static unsigned sum, count, peak, drops;
    VxtStats s;
    if (!vxt || state != VXT_READY) {
        sum = count = peak = drops = 0, said = SDL_GetTicks();
        return;
    }
    vxt_stats(vxt, &s);
    sum += (unsigned)s.load, count++, peak = SDL_max(peak, (unsigned)s.load);
    if (SDL_GetTicks() - said < 5000) return;
    if (s.dropouts < drops) drops = 0;
    char mic[64] = "none";
    UaStatus u;
    ua_status(&u);
    float now = atomic_exchange(&in_peak, 0.f);
    mic_peak = SDL_max(mic_peak, now);
    if (u.have_input || mic_peak > 0.f)
        snprintf(mic, sizeof mic, "pair %d, at most %.0f dB, gain +%.0f dB", u.in_pair + 1, (double)(20.f * log10f(SDL_max(1e-6f, mic_peak))),
                 (double)(20.f * log10f(SDL_max(1.f, atomic_load(&in_gain_is)))));
    mic_peak = 0.f;
    perf_log("SYNTH", "load avg %u%% peak %u%% | drops %u (+%u) | %d frames ready | input %s", sum / count, peak, s.dropouts,
             s.dropouts - drops, s.fill, mic);
    sum = count = peak = 0, drops = s.dropouts, said = SDL_GetTicks();
}

static const char *menu_hint(void) { return di_here() ? "F1 or a tap here: menu" : "MENU: samples, cards, quit"; }

static int strip_drawn; /* what is in ui is the status line's last picture */
static void draw_strip(void)
{
    static char shown[192 + sizeof toast];
    char r[96] = "", now[sizeof shown], mic[96] = "";
    int saying = SDL_GetTicks() < toast_until, hot = 0;
    if (vxt && state == VXT_READY) {
        VxtStats s;
        UaStatus u;
        vxt_stats(vxt, &s);
        ua_status(&u);
        snprintf(r, sizeof r, "%s%s  %d%%  drops %u", keys_on() ? "KEYS  " : "", u.out_name[0] ? "" : "NO OUTPUT", s.load,
                 s.dropouts);
        hot = s.load > 85;
        if (set.system == VXT_VC2 || u.have_input || atomic_load(&test_voice))
            mic_says(mic, sizeof mic, u.have_input);
        if (set.system != VXT_VC2)
            snprintf(mic + strlen(mic), sizeof mic - strlen(mic), "%s%s", mic[0] ? "     " : "", menu_hint());
    }
    snprintf(now, sizeof now, "%s\n%s\n%d%s", r, mic, saying ? 1 + toast_bad : 0, saying ? toast : "");
    if (strip_drawn && !strcmp(now, shown))
        return;
    strcpy(shown, now);
    strip_drawn = strip_fresh = 1;
    gfx_fill(0, STRIP_Y, SCREEN_W, SCREEN_H - STRIP_Y, C_BG);
    gfx_text(SCREEN_W - 12 - gfx_text_w(r, FONT_SMALL), STRIP_Y + 7, r, hot ? C_WARN : C_DIM, FONT_SMALL);
    if (saying)
        text_fit(12, STRIP_Y + 7, SCREEN_W - 36 - gfx_text_w(r, FONT_SMALL), toast, toast_bad ? C_WARN : C_FG, 0);
    else
        gfx_text(12, STRIP_Y + 7, mic[0] ? mic : menu_hint(), C_DIM, FONT_SMALL);
}

static void lines(int y, const char *const *l)
{
    for (; *l; l++, y += 26)
        gfx_text((SCREEN_W - gfx_text_w(*l, FONT_SMALL)) / 2, y, *l, C_FG, FONT_SMALL);
}

/* before the synth plays: what is going on, or what is missing */
static void draw_wait(int have, int sit)
{
    static const char *const none[] = {"Put Roland's V-Synth XT System Update 2.02", "(the ZIP file) into this app's \"os\" folder,",
                                       "then start the app again.", "", "It is not part of the app.", NULL};
    static const char *const mac[] = {"The \"os\" folder holds the Mac archive (.sit).", "This app reads the ZIP: the PC version of the",
                                      "update, or the .sit unpacked and zipped again.", NULL};
    static const char *const first[] = {"The first start boots the real system.", "It takes minutes, once: let it reach the synth's screen.", NULL};
    gfx_clear(C_BG);
    gfx_text((SCREEN_W - gfx_text_w("VXT BRICK", FONT_LARGE)) / 2, 120, "VXT BRICK", C_ACC, FONT_LARGE);
    if (!have) {
        lines(210, sit ? mac : none);
        return;
    }
    char l[340];
    const char *const now[] = {l, NULL};
    if (state == VXT_FAILED)
        snprintf(l, sizeof l, "%.60s", trouble);
    else
    {
        Uint32 t = (SDL_GetTicks() - started_at) / 1000; /* it moves, so a long step does not look like a hang */
        if (state == VXT_BOOTING && percent >= 99)
            snprintf(l, sizeof l, "Saving the booted system   %u:%02u", t / 60, t % 60);
        else if (state == VXT_BOOTING || state == VXT_COMPILING)
            snprintf(l, sizeof l, "Step %d of 2: %s %d%%   %u:%02u", state == VXT_BOOTING ? 1 : 2,
                     state == VXT_BOOTING ? "booting" : "preparing", percent, t / 60, t % 60);
        else
            snprintf(l, sizeof l, "Loading   %u:%02u", t / 60, t % 60);
    }
    lines(210, now);
    if (state == VXT_BOOTING || state == VXT_COMPILING) {
        gfx_rect(170, 250, 300, 16, 1, C_FRAME);
        gfx_fill(172, 252, 296 * SDL_max(0, SDL_min(100, percent)) / 100, 12, C_ACC);
        lines(300, first);
    }
}

/* ================================================================ buttons */
static int uap_of(int b)
{
    static const int m[] = {[BI_UP] = UAP_UP, [BI_DOWN] = UAP_DOWN, [BI_LEFT] = UAP_LEFT, [BI_RIGHT] = UAP_RIGHT,
                            [BI_A] = UAP_A, [BI_B] = UAP_B, [BI_X] = UAP_X, [BI_Y] = UAP_Y, [BI_L1] = UAP_L1,
                            [BI_R1] = UAP_R1};
    return b <= BI_R1 ? m[b] : -1;
}

static int np_of(int b)
{
    static const int m[] = {[BI_UP] = NP_UP, [BI_DOWN] = NP_DOWN, [BI_LEFT] = NP_LEFT, [BI_RIGHT] = NP_RIGHT,
                            [BI_A] = NP_A, [BI_B] = NP_B, [BI_X] = NP_X, [BI_Y] = NP_Y, [BI_L1] = NP_L1, [BI_R1] = NP_R1};
    return b <= BI_R1 ? m[b] : b == BI_START ? NP_START : b == BI_SELECT ? NP_SELECT : -1;
}

static void button(int b, int down)
{
    Uint32 now = SDL_GetTicks();
    held[b] = down;
    if (atomic_load(&speed_on))
        return;
    if (b == BI_MENU) {
        if (down)
            uap_menu_press(now);
        else if (uap_menu_release(now) == UAP_MENU_QUIT) {
            release_all();
            np_close();
            if (page == PAGE_SYNTH)
                menu_open();
            else if (page == PAGE_MENU)
                menu_leave();
            else
                page = PAGE_SYNTH;
        }
        return;
    }
    if (down && uap_menu_held())
        uap_menu_combo();
    if (!down) {
        synth_button(b, 0); /* what it held, wherever we are now */
        return;
    }
    if (uap_is_open()) {
        if (uap_of(b) >= 0)
            uap_button(uap_of(b));
    } else if (np_is_open()) {
        int r = np_of(b) >= 0 ? np_button(np_of(b)) : NP_OPEN;
        if (r == NP_SAVED && naming_card)
            card_named();
        if (r == NP_SAVED && naming_project)
            project_named();
        if (r != NP_OPEN)
            naming_card = naming_project = 0;
    } else if (page == PAGE_MENU)
        menu_button(b);
    else if (page == PAGE_FILES)
        files_button(b);
    else if (vxt && state == VXT_READY)
        synth_button(b, 1);
}

/* ================================================================ mouse, touch screen and piano keys */
static int list_open(void) { return page != PAGE_SYNTH || uap_is_open() || np_is_open(); }

static void tap_button(int b) { button(b, 1), button(b, 0); }

/* a tap on a list: on a row of it, or outside, which goes back */
static void tap_list(int x, int y, int right)
{
    if (x < 30 || x >= 610 || y < 20 || y >= 428) {
        tap_button(BI_B);
        return;
    }
    if (page == PAGE_MENU && y >= 58 && y < 58 + 24 * M_COUNT) {
        int i = (y - 58) / 24;
        char l[200], v[200];
        menu_row(i, l, v, sizeof l);
        menu_sel = i;
        int less = v[0] == '<' && (right || (x > 320 && x < 590 - SDL_min(270, gfx_text_w(v, FONT_SMALL)) / 2));
        tap_button(less ? BI_LEFT : v[0] == '<' ? BI_RIGHT : BI_A);
    }
    if (page == PAGE_FILES && y >= 61) { /* the first tap chooses a row, the next one opens it */
        int i = files_top() + (y - 61) / 30;
        if (i >= nfiles || i >= files_top() + FILE_ROWS)
            return;
        if (i == file_sel)
            tap_button(BI_A);
        file_sel = i < nfiles ? i : file_sel;
    }
}

static void mouse_event(const SDL_Event *e)
{
    static int drawing, menu; /* what the button held down does */
    int ww = 0, wh = 0, ready = vxt && state == VXT_READY;
    if (e->type == SDL_MOUSEWHEEL) {
        int d = e->wheel.direction == SDL_MOUSEWHEEL_FLIPPED ? -e->wheel.y : e->wheel.y, k = di_knob();
        if (atomic_load(&speed_on) || !d)
            return;
        if (list_open())
            tap_button(d > 0 ? BI_UP : BI_DOWN);
        else if (ready && k >= 0)
            knob_turn(k, 2.f * (float)d);
        else if (ready)
            vxt_dial(vxt, d);
        return;
    }
    int motion = e->type == SDL_MOUSEMOTION;
    SDL_GetWindowSize(win, &ww, &wh); /* its points may be larger than the screen's pixels */
    SDL_Point p = {(motion ? e->motion.x : e->button.x) * at.w / SDL_max(1, ww), (motion ? e->motion.y : e->button.y) * at.h / SDL_max(1, wh)};
    if (motion && !drawing)
        return;
    if (e->type == SDL_MOUSEBUTTONUP) {
        if (drawing && vxt)
            vxt_touch(vxt, 0, 0, 0);
        if (menu)
            button(BI_MENU, 0);
        drawing = menu = 0;
        return;
    }
    if (!motion && !list_open() && SDL_PointInRect(&p, &at.strip)) {
        menu = 1;
        button(BI_MENU, 1);
    } else if (drawing || (ready && !list_open() && SDL_PointInRect(&p, &at.lcd))) {
        int x = (p.x - at.lcd.x) * VXT_LCD_W / at.lcd.w, y = (p.y - at.lcd.y) * VXT_LCD_H / at.lcd.h;
        drawing = 1;
        if (vxt && !list_open() && !atomic_load(&speed_on))
            vxt_touch(vxt, SDL_max(0, SDL_min(VXT_LCD_W - 1, x)), SDL_max(0, SDL_min(VXT_LCD_H - 1, y)), 1);
    } else if (!motion && page != PAGE_SYNTH && !uap_is_open() && !np_is_open() && !atomic_load(&speed_on))
        tap_list((p.x - at.box.x) * SCREEN_W / at.box.w, (p.y - at.box.y) * SCREEN_H / at.box.h, e->button.button == SDL_BUTTON_RIGHT);
}

/* the letters as a piano */
static void piano_event(const SDL_KeyboardEvent *e)
{
    static unsigned char sent[17]; /* each key's note, plus 1 */
    int k = di_note(e->keysym.scancode);
    if (k == -1 || e->repeat)
        return;
    if (k >= 0 && sent[k])
        ui_midi(0x80, sent[k] - 1, 0), sent[k] = 0;
    if (e->type != SDL_KEYDOWN || list_open() || !vxt || state != VXT_READY || (e->keysym.mod & (KMOD_CTRL | KMOD_ALT | KMOD_GUI)))
        return;
    if (k < 0) {
        octave = SDL_max(-4, SDL_min(4, octave + (k == -2 ? -1 : 1)));
        say(0, "octave %+d", octave);
        return;
    }
    int n = SDL_max(0, SDL_min(127, 60 + 12 * octave + k));
    sent[k] = (unsigned char)(n + 1);
    ui_midi(0x90, n, 100);
}

static void desk_event(const SDL_Event *e)
{
    if (!di_here())
        return;
    if (e->type == SDL_MOUSEBUTTONDOWN || e->type == SDL_MOUSEBUTTONUP || e->type == SDL_MOUSEMOTION || e->type == SDL_MOUSEWHEEL)
        mouse_event(e);
    if (e->type == SDL_KEYDOWN || e->type == SDL_KEYUP)
        piano_event(&e->key);
    if (e->type == SDL_KEYDOWN && e->key.keysym.scancode == SDL_SCANCODE_F11 && !e->key.repeat)
        SDL_SetWindowFullscreen(win, SDL_GetWindowFlags(win) & SDL_WINDOW_FULLSCREEN ? 0 : SDL_WINDOW_FULLSCREEN_DESKTOP);
    if (e->type == SDL_WINDOWEVENT && (e->window.event == SDL_WINDOWEVENT_EXPOSED || e->window.event == SDL_WINDOWEVENT_SIZE_CHANGED))
        uncovered = 1;
}

/* the lists' D-pad repeats while it is held */
static void list_repeat(void)
{
    static Uint32 next;
    if (atomic_load(&speed_on))
        return;
    int b = held[BI_UP] ? BI_UP : held[BI_DOWN] ? BI_DOWN : -1;
    Uint32 now = SDL_GetTicks();
    if (b < 0 || page == PAGE_SYNTH || uap_is_open() || np_is_open())
        next = now + 350;
    else if (now >= next) {
        next = now + 80;
        page == PAGE_MENU ? menu_button(b) : files_button(b);
    }
}

/* ================================================================ tests */
/* VX_TEST: a file of what to do and when, in milliseconds after the synth is ready: "<ms> press <button name>",
 * "<ms> release <button name>", "<ms> voice <0|1..>" (a buzz as the audio input's left side; below 0: its right), "<ms> stick <0|1> <x> <y>",
 * "<ms> touch <x> <y>" and "<ms> lift" on the synth's screen, "<ms> midi <3 bytes>",
 * "<ms> key <1|0> <SDL's name of it>", "<ms> click <x> <y>", "<ms> shot <file.bmp>", "<ms> quit" */
static FILE *test;
static long test_at = -1;
static char test_do[300];
static Uint32 test_t0;

static void test_next(void)
{
    char line[320];
    test_at = -1;
    if (fgets(line, sizeof line, test) && sscanf(line, "%ld %299[^\n]", &test_at, test_do) != 2)
        test_at = -1;
}

static void test_open(const char *path)
{
    test = path && *path ? fopen(path, "r") : NULL;
    if (test)
        test_next();
}

static void test_tick(int full)
{
    char what[16] = "", arg[256] = "";
    if (!test || (!test_t0 && vxt && state != VXT_READY && state != VXT_FAILED))
        return;
    if (!test_t0)
        test_t0 = SDL_GetTicks();
    while (test_at >= 0 && SDL_GetTicks() - test_t0 >= (Uint32)test_at) {
        sscanf(test_do, "%15s %255[^\n]", what, arg);
        for (int b = 0; b < BI_COUNT; b++)
            if (!strcasecmp(arg, bi_button_names[b]) && (!strcmp(what, "press") || !strcmp(what, "release")))
                button(b, what[0] == 'p');
        int i;
        float x, y;
        if (!strcmp(what, "stick") && sscanf(arg, "%d %f %f", &i, &x, &y) == 3 && (i == 0 || i == 1))
            sx[i] = x, sy[i] = y;
        int a, b, c;
        char name[16];
        if (vxt && !strcmp(what, "touch") && sscanf(arg, "%d %d", &a, &b) == 2)
            vxt_touch(vxt, a, b, 1);
        if (vxt && !strcmp(what, "lift"))
            vxt_touch(vxt, 0, 0, 0);
        if (!strcmp(what, "midi") && sscanf(arg, "%i %i %i", &a, &b, &c) == 3)
            ui_midi(a, b, c);
        if (!strcmp(what, "shot")) {
            present(full);
            SDL_Surface *s = SDL_CreateRGBSurfaceWithFormat(0, at.w, at.h, 32, SDL_PIXELFORMAT_ARGB8888);
            if (s && SDL_RenderReadPixels(ren, NULL, SDL_PIXELFORMAT_ARGB8888, s->pixels, s->pitch) == 0)
                SDL_SaveBMP(s, arg);
            SDL_FreeSurface(s);
        }
        if (!strcmp(what, "key") && sscanf(arg, "%d %15[^\n]", &a, name) == 2) { /* 1 or 0, and the key's name */
            SDL_Event k = {.type = a ? SDL_KEYDOWN : SDL_KEYUP};
            k.key.keysym.scancode = SDL_GetScancodeFromName(name);
            SDL_PushEvent(&k);
        }
        if (!strcmp(what, "click") && sscanf(arg, "%d %d", &a, &b) == 2) /* in the window's points */
            for (int down = 1; down >= 0; down--) {
                SDL_Event k = {.type = down ? SDL_MOUSEBUTTONDOWN : SDL_MOUSEBUTTONUP};
                k.button.button = SDL_BUTTON_LEFT, k.button.x = a, k.button.y = b;
                SDL_PushEvent(&k);
            }
        if (!strcmp(what, "voice"))
            atomic_store(&test_voice, atoi(arg));
        if (!strcmp(what, "quit"))
            quit = 1;
        test_next();
        if (!strcmp(what, "shot") || !strcmp(what, "press"))
            break; /* one a frame, so a picture shows what the press before it did */
    }
}

/* ================================================================ main */
int main(void)
{
    if (di_here()) { /* the system is not the app's to set up: no governor, interrupts, Wi-Fi, drivers or PipeWire */
        static const char *const leave[][2] = {{"VX_TUNE", "0"}, {"VX_DRIVER", "builtin"}, {"VX_IRQ", "0"}, {"VX_USBPM", "0"}, {"VX_PIPEWIRE", "keep"}};
        for (int i = 0; i < (int)SDL_arraysize(leave); i++)
            setenv(leave[i][0], leave[i][1], 0);
    }
    /* the engine has four threads of its own: every core for them, brickio's audio thread comes first by priority */
    setenv("VX_PIN", "0", 0);
    ua_pin("VX");
    perf_init("VX", NULL);
    perf_log("APP", "VXT Brick %s", VX_VERSION);
    /* SDL takes and frees a picture's worth of memory at each upload: keep it, not new pages from the kernel each time */
    mallopt(M_MMAP_THRESHOLD, 8 << 20);
    mallopt(M_TRIM_THRESHOLD, 32 << 20);
    settings_load();
    SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | (di_here() ? SDL_INIT_GAMECONTROLLER : SDL_INIT_JOYSTICK)) < 0) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }
    /* a window on a desktop, the whole screen without one */
    const char *video = SDL_GetCurrentVideoDriver();
    int desktop = di_here() && video && (!strcmp(video, "x11") || !strcmp(video, "wayland"));
    Uint32 shape = env_int("VX_WINDOWED", desktop) ? SDL_WINDOW_RESIZABLE : di_here() ? SDL_WINDOW_FULLSCREEN_DESKTOP : SDL_WINDOW_FULLSCREEN;
    SDL_ShowCursor(desktop ? SDL_ENABLE : SDL_DISABLE);
    win = SDL_CreateWindow("VXT Brick", SDL_WINDOWPOS_UNDEFINED, SDL_WINDOWPOS_UNDEFINED, W, H, SDL_WINDOW_SHOWN | SDL_WINDOW_ALLOW_HIGHDPI | shape);
    if (!win)
        return 1;
    make_screen(1);
    gfx_target(ui);
    pn_init(&nav);
    bi_init("VX");
    bi_open_joysticks();
    uap_set_title("VXT Brick");

    int sit, have = find_package(&sit);
    if (have)
        engine_start();
    UaConfig ac = {.app = "VX", .process = process, .log = perf_log, .settings = "audio.txt", .opened = audio_opened,
                   .rate = RATE};
    ua_start(&ac);
    midi_start(getenv("VX_MIDI"), NULL); /* VX_MIDI: another device to read (tests: a FIFO) */
    ua_wifi(0);

    test_open(getenv("VX_TEST"));
    while (!quit) {
        Uint32 t0 = SDL_GetTicks(), pressed_at = 0;
        SDL_Event e;
        int acted = 0;
        while (SDL_PollEvent(&e)) {
            acted = 1;
            if (e.type == SDL_QUIT)
                quit = 1;
            else if (e.type == SDL_RENDER_TARGETS_RESET)
                screen_reset = SDL_max(screen_reset, 1);
            else if (e.type == SDL_RENDER_DEVICE_RESET)
                screen_reset = 2;
            else if (e.type == SDL_JOYDEVICEADDED)
                bi_open_joysticks();
            ua_event(&e);
            desk_event(&e);
            BiEvent ev[8];
            int n = bi_event(&e, ev, 8);
            n += di_event(&e, list_open(), ev + n, 8 - n);
            if (n && ev[0].type != BI_EV_STICK && !pressed_at)
                pressed_at = e.common.timestamp;
            for (int i = 0; i < n; i++)
                if (ev[i].type == BI_EV_STICK)
                    sx[ev[i].stick] = ev[i].x, sy[ev[i].stick] = ev[i].y;
                else
                    button(ev[i].button, ev[i].down);
        }
        if (uap_menu_tick(SDL_GetTicks()) == UAP_MENU_OPEN)
            release_all();
        PnAction a[4];
        int n = pn_tick(&nav, SDL_GetTicks(), a, 4);
        for (int i = 0; i < n; i++)
            dial(&a[i]);
        list_repeat();
        speed_tick();
        engine_tick();
        if (vxt && state == VXT_READY)
            sticks();
        int notes = ua_tick();
        for (int bit = 1; bit <= UA_NOTE_LAST; bit <<= 1)
            if (notes & bit) {
                char nb[96];
                say(0, "%s", ua_note_text(bit, nb, sizeof nb));
            }

        if (vxt && state == VXT_READY) { /* under the pen the whole picture is needed, and once more when it goes */
            static int pen_was;
            int pen = pen_seen();
            lcd_fresh |= vxt_lcd(vxt, lcd, pen || pen_was);
            pen_was = pen;
        }
        int over = page != PAGE_SYNTH || uap_is_open() || np_is_open(), waiting = !vxt || state != VXT_READY;
        /* A page on which nothing happens is drawn four times a second: drawing one costs the synth its cache. */
        static Uint32 busy, drawn;
        static int last_look = -1;
        int look = page | uap_is_open() << 4 | np_is_open() << 5 | waiting << 6 | (atomic_load(&speed_on) != 0) << 7;
        if (acted || n || held[BI_UP] || held[BI_DOWN] || look != last_look)
            busy = SDL_GetTicks() + 400;
        last_look = look;
        int still = (over || waiting) && SDL_GetTicks() > busy && SDL_GetTicks() - drawn < (uap_is_open() ? 100 : 250);
        if (!still)
            drawn = SDL_GetTicks();
        if (over || waiting || atomic_load(&speed_on))
            strip_drawn = 0;
        if (still) {
            /* as it was */
        } else if (atomic_load(&speed_on)) {
            char l[64];
            const char *const now[] = {"Speed test", "", l, NULL};
            snprintf(l, sizeof l, "%d%%", atomic_load(&speed_percent));
            gfx_clear(C_BG);
            lines(180, now);
        } else if (page == PAGE_MENU)
            draw_menu();
        else if (page == PAGE_FILES)
            draw_files();
        else if (waiting)
            draw_wait(have, sit);
        else if (over)
            backdrop();
        else
            draw_pen(), draw_strip();
        UapDraw d = pop_draw();
        if (np_is_open() && !still)
            np_draw(&d, 0, 0, SCREEN_W, SCREEN_H);
        if (uap_is_open() && !still)
            uap_draw(&d, 0, 0, SCREEN_W, SCREEN_H);
        if (over && !still && SDL_GetTicks() < toast_until) {
            gfx_fill(0, STRIP_Y, SCREEN_W, SCREEN_H - STRIP_Y, C_BG);
            text_fit(12, STRIP_Y + 7, SCREEN_W - 24, toast, toast_bad ? C_WARN : C_FG, 0);
        }
        if (!still)
            present(over || waiting);
        test_tick(over || waiting);
        static Uint32 slowest, slow_said;
        if (pressed_at)
            slowest = SDL_max(slowest, SDL_GetTicks() - pressed_at);
        if (slowest && SDL_GetTicks() - slow_said > 10000) {
            perf_log("APP", "from a button to the picture: at most %u ms", slowest);
            slowest = 0, slow_said = SDL_GetTicks();
        }
        synth_log();
        perf_frame((uint64_t)(SDL_GetTicks() - t0) * 1000);
        perf_tick();
        Uint32 spent = SDL_GetTicks() - t0, frame = 33; /* the engine draws its screen 30 times a second */
        if (spent < frame)
            SDL_WaitEventTimeout(NULL, (int)(frame - spent)); /* a button is acted on at once */
    }

    if (atomic_load(&speed_on))
        pthread_join(speed_thread, NULL);
    release_all();
    engine_stop(1);
    midi_stop();
    ua_stop();
    settings_save();
    perf_close();
    SDL_Quit();
    return 0;
}

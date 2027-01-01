# VXT Brick

The [vxt](https://github.com/zerosize-audio/vxt) V-Synth XT emulator as a standalone app for the TrimUI Brick Pro
on MustardOS. The synth's own screen fills the display and the buttons are its front panel. Sound and MIDI go
straight to a USB interface through [brickio](lib/brickio), with no host, plugin window or mouse between.

**It plays on a Brick Pro; the heaviest patches still drop out**: see [Is it fast enough?](#is-it-fast-enough)

## Install

1. Copy `VXTBrick-mustardos.muxapp` to `ARCHIVE/` on the card and install it from Applications > Archive Manager.
2. Put Roland's *V-Synth XT System Update 2.02*, the ZIP file, into `MUOS/application/VXTBrick/os/`. It is Roland's
   software and not part of this app. The Mac archive (`.sit`) does not work as it is.
3. Start VXT Brick. The first start boots the real system and prepares its code, which takes minutes. After that it goes
   on where you left it.

## Buttons

| | Panel | Keys (hold R2, or F1 to stay) |
|---|---|---|
| D-pad | the cursor | C, D, E, F: down, left, up, right |
| A / Y | ENTER / EXIT | high C / A |
| X / B | value up / down | B / G |
| L1 / R1 | bank down / up | octave down / up |
| L2 | SHIFT | |
| SELECT / START | MODE / MENU | |
| L3 | PREVIEW | |
| Left stick | pitch bend, up: modulation | the same |
| Right stick | a pen on the synth's screen, R3 touches | the same |
| F2 | right stick: pen, the eight knobs, or the Time Trip pad | |
| MENU | tap: the app's menu; hold: audio settings | the same |

As *knobs* the right stick picks one of the eight by the red number on the screen (left/right) and turns it (up/down).
They work on the main page, too. The first turn of a knob may jump: the synth does not say where its value was. Click the
stick (R3) to give the chosen knob to a MIDI controller instead, see *MIDI*.

The line at the bottom shows the last message, the main engine thread's load in percent of real time, and how many
times the sound was late.

## MIDI

Plug in a USB MIDI keyboard or interface, before or after starting the app: it plays at once. Set the keyboard to **MIDI
channel 1**, which the synth's main part listens to. A keyboard and an audio interface together need a USB hub. Pitch bend,
modulation, aftertouch, program changes and MIDI clock go to the synth too.

**MIDI controllers as the eight knobs**: choose *Learn MIDI knobs* in the menu and move one control after the other; A
leaves a knob as it is, X clears it, B ends. From then on they are the eight knobs under the XT's screen: each turns what
the page shows with its red number, on the main page and on every edit page. A learned controller, on any channel, no
longer goes to the patch as MIDI. The others do, for the patch's own matrix.

A knob, wheel or pad sends its first value at once, then at most one every 10 ms and always the last one. The synth works
out all its envelopes again for each value, and some controllers send hundreds a second.

## The menu

- **Import samples**: WAV and AIFF files from any folder: one, the marked ones or all. Stereo ones
  cost more than mono ones, as each voice then plays two channels.
- **Load a project**: a V-Synth project, the whole `Name.prj` folder with `Patch` and `Wave` in it. Copy it into
  `MUOS/application/VXTBrick/projects/`, or pick it from any other folder. It replaces all patches and samples in memory.
  Use the app's menu for this (tap MENU): the synth's own DISK screens see its inner disk and the CompactFlash image,
  not the Brick's folders.
- **CompactFlash**: insert a card image (`.img`), make a new one of 128 MB, or eject it. The files are in `cards/`. Changes
  are written back to the image, so keep a copy of an image of a real card.
- **System**: V-Synth, VC-1 (D-50) or VC-2 (Vocal Designer). Each keeps its own memory.
- **The audio input** is that of the USB audio interface, microphone or line alike. VC-2 listens to it, with keys held,
  and so does a V-Synth patch whose oscillator is *EXT IN*. The line below the picture shows how loud it arrives. *INPUT:
  silent* means that the interface sends nothing on the pair chosen in the audio settings (IN CH): on a mixer or recorder,
  send the source to its USB or main left/right channels. VC-2 hears both sides as one, so either channel will do.
- **Input level**: the gain of the audio input, as the XT's INPUT knob. *Auto* brings a voice up to level for VC-2 and
  leaves the input as it is for the other systems: raise it by hand if *EXT IN* is too quiet.
- **Latency**: how much sound is kept ready ahead, on top of the interface's own buffer. *Auto* keeps as little as the
  patch and your playing allow, 6 to 23 ms: more as soon as it gets close, less again after a while without trouble.
- **Forget the synth's memory**: start from the system's fresh state.

The synth's memory (patches, samples, the screen it was on) is kept when you quit. Use *Save project as*, which also
writes the project as a folder into `projects/`, or a card, for
what you want to keep for good.

## Is it fast enough?

Play, and look at the numbers at the bottom right: the percent must stay below 100, and `drops` should stay still.
*Engine threads* in the menu sets how the engine shares its work between the cores; the engine restarts when you
leave the menu. *Two* gives the effects a thread of their own.
*Speed test* writes `speed.txt` in the app's folder. `log.txt` there has the details of the last run, `sysinfo.txt` the state of the
system. On the first Brick Pro tried, 1.1.8 needed 17 % of real time in silence, 29 % for four
notes of the first patch and 69 % for four of the third, one of the heaviest.

Since 1.1.0 the busiest parts of the voices, VariPhrase among them, no longer run as emulated code of the synth's
processor, but do the same in the Brick's own. They were checked number for number against the OS's code, and step in
only for the OS that they were written for (XT 2.02). `speed.txt` has both: *nothing beside it* as the app runs, and
*all voices emulated* as before.
Since 1.1.1 that holds for all three of VariPhrase's players, backwards and standing still too. Since 1.1.3 it holds for
most of the COSM filters and effects, the mix of the voices, and the drawing of the synth's screen as well; some of the
oscillators are still emulated.

A knob costs more than a note: for each of its steps the OS unpacks the whole patch and draws its whole screen again. The
app unpacks only what changed, draws ten times a second while a knob turns, and goes to a new value in small steps.
`log.txt` has a line `SYNTH` every five seconds: the engine's own load and drops.

## Build

    make            # build/trimui/vxtbrick
    make package    # build/VXTBrick-mustardos.muxapp
    make desktop    # for this computer, with SDL2: VX_WINDOWED=1 build/desktop/vxtbrick

It needs Rust with the `aarch64-unknown-linux-gnu` target, cmake, and `pip install ziglang==0.14.1 cargo-zigbuild`.
`VX_TEST=file` plays a script of button presses and takes pictures (see `test_open` in `src/main.c`).

`lib/brickio` is a copy, made by brickio's `tools/brickio-sync.sh`; its version is in `lib/brickio/BRICKIO_VERSION`.

## Licence

GPL-3.0, as vxt. brickio is GPL-3.0-or-later. "V-Synth" is Roland's name; this project has nothing to do with Roland.

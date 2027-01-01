# VXT for the TrimUI Brick Pro (development)

A port of [zerosize-audio/vxt](https://github.com/zerosize-audio/vxt), the Roland V-Synth XT emulator, to the
TrimUI Brick Pro on MustardOS, as a standalone app.

**Work in progress.** It plays on a Brick Pro; the heaviest patches still drop out.

You need Roland's own OS update (V-Synth XT System Update 2.02). It is never part of this repository or of a release.

`crates/` began as an unchanged copy of the engine crates of vxt at commit `687b496eb953f911851c10545132c7ac21eb4f65`
(0.3.1); its plugin and desktop front end are left out. Upstream's documents are in `docs/vxt/`.

## What is different from vxt

- **The engine uses several cores.** Upstream runs the whole machine on one thread. Here the voices of each step are
  rendered on helper threads as well (`crates/machine/src/par_voice.rs`), and the effects chip has a thread of its own,
  64 frames (1.45 ms) behind (`esp_thread.rs`). Both are off by default: `Options::voice_helpers`, `Options::dsp_thread`.
- **[`app/`](app/README.md)** is the app: C, with brickio for USB audio and MIDI, over `crates/brick`, the engine's C
  interface.

`cargo run --release -p vxt-engine --example load -- <OS ZIP> <cache folder> <patch> <notes> <ms> [helpers] [esp]` shows
how long each thread takes for a second of sound; `--example par_voices` compares the sound with one thread's.

## License

GPL-3.0 (`LICENSE`), because the effects engine comes from gearmulator. Some crates are also MIT or Apache-2.0: see each
`Cargo.toml`. Not affiliated with or endorsed by Roland.

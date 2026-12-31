# VXT for the TrimUI Brick Pro (development)

A port of [zerosize-audio/vxt](https://github.com/zerosize-audio/vxt), the Roland V-Synth XT emulator, to the
TrimUI Brick Pro on MustardOS, as a standalone app.

**Work in progress.** Nothing here has run on a Brick yet.

You need Roland's own OS update (V-Synth XT System Update 2.02). It is never part of this repository or of a release.

`crates/` began as an unchanged copy of the engine crates of vxt at commit `687b496eb953f911851c10545132c7ac21eb4f65`
(0.3.1); its plugin and desktop front end are left out. Upstream's documents are in `docs/vxt/`.

## License

GPL-3.0 (`LICENSE`), because the effects engine comes from gearmulator. Some crates are also MIT or Apache-2.0: see each
`Cargo.toml`. Not affiliated with or endorsed by Roland.

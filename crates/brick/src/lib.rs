//! The engine behind the C interface in `app/vxt.h`, for the TrimUI Brick app.
//!
//! The app's main thread owns the [`EngineHandle`]; the audio thread owns the [`AudioPort`]. Nothing here is
//! shared between them but atomics.

#[cfg(any(test, all(target_arch = "aarch64", target_os = "linux")))]
mod mem;
mod speed;

use std::cell::UnsafeCell;
use std::ffi::{CStr, c_char, c_int};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Mutex, PoisonError};
use std::time::Duration;

use vxt_engine::controllers::{Controller, cc};
use vxt_engine::disk::{AudioFile, ProjectFile};
use vxt_engine::flow::{FlowReply, FlowRequest};
use vxt_engine::{
    AudioPort, CardFileReply, CardMode, Config, Engine, EngineHandle, Options, PanelInput, RestoreReport, Status, Switch,
};

/// The engine's sample rate, which is the app's.
const RATE: u64 = 44_100;
/// The most frames the engine may keep ready when the machine is too slow for what was asked: 93 ms. More would
/// only make the keys feel slower.
const MAX_FILL: usize = 4096;
/// Frames converted at once on the audio thread.
const BLOCK: usize = 256;

/// The app's settings, `VxtConfig` in C.
#[repr(C)]
pub struct VxtConfig {
    package: *const c_char,
    cache_dir: *const c_char,
    state: *const c_char,
    card: *const c_char,
    system: c_int,
    voice_helpers: c_int,
    fill: c_int,
}

/// `VxtStats` in C.
#[repr(C)]
pub struct VxtStats {
    load: c_int,
    dropouts: u32,
    fill: c_int,
    max_fill: c_int,
    busy: c_int,
}

/// A running engine.
pub struct Vxt {
    engine: EngineHandle,
    port: UnsafeCell<AudioPort>,
    fill: AtomicUsize,
    /// Worker time and frames at the last look, and the load then.
    load: Mutex<(u64, u64, c_int)>,
    /// The folder the next exported project goes to.
    export_to: Mutex<Option<PathBuf>>,
    /// Number of the picture that [`vxt_lcd`] gave last.
    shown: AtomicU64,
}

/// # Safety
/// `p` is null or a C string.
unsafe fn text<'a>(p: *const c_char) -> Option<&'a str> {
    // SAFETY: the caller's promise.
    (!p.is_null()).then(|| unsafe { CStr::from_ptr(p) }).and_then(|s| s.to_str().ok()).filter(|s| !s.is_empty())
}

/// Copies `s` with a final zero, cut to fit.
///
/// # Safety
/// `out` is null or has room for `n` bytes.
unsafe fn put(out: *mut c_char, n: c_int, s: &str) {
    let Ok(n) = usize::try_from(n) else { return };
    if out.is_null() || n == 0 {
        return;
    }
    let mut end = s.len().min(n - 1);
    while !s.is_char_boundary(end) {
        end -= 1;
    }
    // SAFETY: `end + 1 <= n` bytes fit, and `s` is not part of `out`.
    unsafe {
        std::ptr::copy_nonoverlapping(s.as_ptr(), out.cast(), end);
        out.add(end).write(0);
    }
}

fn state_backup(path: &str) -> String {
    format!("{path}.bak")
}

/// The saved state, or the one before it if that file is damaged or missing.
fn read_state(path: &str) -> Option<Vec<u8>> {
    let good = |p: &str| std::fs::read(p).ok().filter(|b| machine::delta::intact(b));
    good(path).or_else(|| {
        let older = good(&state_backup(path));
        if older.is_none() && !Path::new(path).exists() {
            return None; // the first start
        }
        eprintln!("{path} is damaged or missing: {}", if older.is_some() { "the save before it is used" } else { "no older save" });
        older
    })
}

/// Save a state so that at any moment, also when the power goes, a whole one is on the card.
fn write_state(path: &str, bytes: &[u8]) -> std::io::Result<()> {
    use std::io::Write as _;
    let part = format!("{path}.part");
    let mut f = std::fs::File::create(&part)?;
    f.write_all(bytes)?;
    f.sync_all()?;
    drop(f);
    // A damaged one must not take the place of the good one before it.
    if std::fs::read(path).is_ok_and(|b| machine::delta::intact(&b)) {
        std::fs::rename(path, state_backup(path))?;
    }
    std::fs::rename(&part, path)?;
    // The names, too. Not every system lets a folder be opened for this.
    if let Some(folder) = Path::new(path).parent()
        && let Ok(folder) = std::fs::File::open(folder)
    {
        let _ = folder.sync_all();
    }
    Ok(())
}

/// Frames to keep ready, 0 for as few as the machine can do with.
fn setting(frames: c_int) -> usize {
    let frames = usize::try_from(frames).unwrap_or(0);
    if frames == 0 { 0 } else { frames.clamp(128, MAX_FILL) }
}

fn to_c(n: usize) -> c_int {
    c_int::try_from(n).unwrap_or(c_int::MAX)
}

/// # Safety
/// `c` points to a filled `VxtConfig`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_start(c: *const VxtConfig) -> *mut Vxt {
    // SAFETY: the caller's promise, for the struct and the strings in it.
    let (c, package, cache, state, card) = unsafe {
        let c = &*c;
        (c, text(c.package), text(c.cache_dir), text(c.state), text(c.card))
    };
    let (Some(package), Some(cache)) = (package, cache) else { return std::ptr::null_mut() };
    let fill = setting(c.fill);
    let config = Config {
        card: match c.system {
            1 => CardMode::Vc1,
            2 => CardMode::Vc2,
            _ => CardMode::VSynth,
        },
        options: Options {
            voice_helpers: usize::try_from(c.voice_helpers).unwrap_or(0).min(3),
            // To compare: VX_NATIVE=0 leaves all of it to the OS's code.
            native_voices: std::env::var_os("VX_NATIVE").is_none_or(|v| v != "0"),
            dsp_thread: c.voice_helpers >= 0,
            low_memory: true,
            target_fill_frames: if fill == 0 { 512 } else { fill },
            // To compare: VX_SPREAD=0.
            spread_background: std::env::var_os("VX_SPREAD").is_none_or(|v| v != "0"),
            max_grow_frames: MAX_FILL,
            preroll_frames: MAX_FILL,
            ..Options::default()
        },
        restore: state.and_then(read_state),
        pc_card: card.map(PathBuf::from),
        ..Config::new(package, cache)
    };
    machine::cores::enable(c.voice_helpers > 0);
    let Ok(mut engine) = Engine::start(config) else { return std::ptr::null_mut() };
    let Some(port) = engine.take_audio() else { return std::ptr::null_mut() };
    engine.set_framebuffer_enabled(true);
    engine.set_synth_display(false);
    let (load, export_to, shown) = (Mutex::new((0, 0, 0)), Mutex::default(), AtomicU64::new(u64::MAX));
    let v = Vxt { engine, port: UnsafeCell::new(port), fill: AtomicUsize::new(fill), load, export_to, shown };
    Box::into_raw(Box::new(v))
}

/// # Safety
/// `v` came from [`vxt_start`] and is not used again, on any thread.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_stop(v: *mut Vxt) {
    if !v.is_null() {
        // SAFETY: the caller's promise.
        drop(unsafe { Box::from_raw(v) });
    }
}

/// # Safety
/// `v` came from [`vxt_start`]; the pointers are null or have room.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_status(v: *const Vxt, percent: *mut c_int, out: *mut c_char, n: c_int) -> c_int {
    // SAFETY: the caller's promise.
    let v = unsafe { &*v };
    let (code, done, why) = match v.engine.status() {
        Status::Starting => (0, 0.0, String::new()),
        Status::Booting { percent } => (1, percent, String::new()),
        Status::LoadingSnapshot => (2, 0.0, String::new()),
        Status::Compiling { percent } => (3, percent, String::new()),
        Status::Ready { .. } => {
            let note = match v.engine.restore_report() {
                RestoreReport::Fresh(why) => why,
                _ => String::new(),
            };
            (4, 100.0, note)
        }
        Status::Failed(why) => (5, 0.0, why),
    };
    // SAFETY: the caller's promise.
    unsafe {
        if !percent.is_null() {
            percent.write(done as c_int);
        }
        put(out, n, &why);
    }
    code
}

/// # Safety
/// `v` came from [`vxt_start`], `s` has room.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_stats(v: *mut Vxt, s: *mut VxtStats) {
    // SAFETY: the caller's promise.
    let v = unsafe { &*v };
    let now = v.engine.stats();
    let mut load = v.load.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let frames = now.produced_frames.saturating_sub(load.1);
    // A third of a second at least, for a steady number.
    if frames >= RATE / 3 {
        let busy = now.worker_busy_nanos.saturating_sub(load.0);
        let percent = busy.saturating_mul(RATE) / frames / 10_000_000;
        *load = (now.worker_busy_nanos, now.produced_frames, c_int::try_from(percent).unwrap_or(999));
    }
    let stats = VxtStats {
        load: load.2,
        dropouts: u32::try_from(now.underrun_calls).unwrap_or(u32::MAX),
        fill: to_c(now.fill_live),
        max_fill: to_c(MAX_FILL),
        busy: c_int::from(v.engine.flow_busy() || v.engine.card_status().busy),
    };
    // SAFETY: the caller's promise.
    unsafe { s.write(stats) };
}

/// # Safety
/// `v` came from [`vxt_start`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_set_fill(v: *mut Vxt, frames: c_int) {
    // SAFETY: the caller's promise.
    let v = unsafe { &*v };
    v.fill.store(setting(frames), Ordering::Relaxed);
}

/// # Safety
/// Only the audio thread calls this; `v` came from [`vxt_start`]; `out`, and `input` if not null, hold `frames`
/// stereo frames.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_audio(v: *mut Vxt, input: *const f32, out: *mut f32, frames: c_int) {
    let frames = usize::try_from(frames).unwrap_or(0);
    // SAFETY: the caller's promise; the port belongs to the audio thread alone.
    let (v, port, out) = unsafe {
        let v = &*v;
        (v, &mut *v.port.get(), std::slice::from_raw_parts_mut(out, frames * 2))
    };
    let fill = v.fill.load(Ordering::Relaxed);
    if port.fill_setting() != fill {
        port.set_target_fill(fill);
    }
    if port.host_pull() != frames {
        port.set_host_pull(frames);
    }
    if !port.is_ready() {
        out.fill(0.0);
        return;
    }
    if !input.is_null() {
        // SAFETY: the caller's promise.
        let input = unsafe { std::slice::from_raw_parts(input, frames * 2) };
        port.push_input_frames(input.as_chunks::<2>().0);
    }
    for out in out.as_chunks_mut::<2>().0.chunks_mut(BLOCK) {
        port.pop_frames(out);
    }
}

/// # Safety
/// As [`vxt_audio`]; `bytes` holds `n` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_midi(v: *mut Vxt, bytes: *const u8, n: c_int, frame: c_int) {
    let Ok(n) = usize::try_from(n) else { return };
    // SAFETY: the caller's promise; the port belongs to the audio thread alone.
    let (port, bytes) = unsafe { (&mut *(*v).port.get(), std::slice::from_raw_parts(bytes, n)) };
    let at = port.consumed() + port.target_fill() as u64 + u64::try_from(frame).unwrap_or(0);
    port.send_midi(at, bytes);
}

/// # Safety
/// `v` came from [`vxt_start`], `out` has room for the screen.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_lcd(v: *const Vxt, out: *mut u32, always: c_int) -> c_int {
    // SAFETY: the caller's promise.
    let (v, out) = unsafe { (&*v, std::slice::from_raw_parts_mut(out, 320 * 240)) };
    let seen = Some(v.shown.load(Ordering::Relaxed)).filter(|_| always == 0);
    let Some(number) = v.engine.copy_framebuffer(seen, out) else {
        return 0;
    };
    v.shown.store(number, Ordering::Relaxed);
    1
}

/// # Safety
/// `v` came from [`vxt_start`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_switch(v: *const Vxt, sw: c_int, down: c_int) {
    if let Some(&switch) = usize::try_from(sw).ok().and_then(|i| Switch::ALL.get(i)) {
        // SAFETY: the caller's promise.
        unsafe { &*v }.engine.send_panel_input(PanelInput::Switch { switch, down: down != 0 });
    }
}

/// # Safety
/// `v` came from [`vxt_start`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_dial(v: *const Vxt, steps: c_int) {
    let steps = steps.clamp(-64, 64) as i8;
    // SAFETY: the caller's promise.
    unsafe { &*v }.engine.send_panel_input(PanelInput::Dial { steps });
}

/// # Safety
/// `v` came from [`vxt_start`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_knob(v: *const Vxt, knob: c_int, value: c_int) {
    let input = PanelInput::Knob { knob: knob.clamp(0, 7) as u8, value: value.clamp(0, 127) as u8 };
    // SAFETY: the caller's promise.
    unsafe { &*v }.engine.send_panel_input(input);
}

/// # Safety
/// `v` came from [`vxt_start`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_touch(v: *const Vxt, x: c_int, y: c_int, down: c_int) {
    let input = PanelInput::Touch { x: x.clamp(0, 319) as u16, y: y.clamp(0, 239) as u16, down: down != 0 };
    // SAFETY: the caller's promise.
    unsafe { &*v }.engine.send_panel_input(input);
}

/// The CC of controller `which`, in the order of [`Controller::ALL`].
#[unsafe(no_mangle)]
pub extern "C" fn vxt_controller_cc(which: c_int) -> c_int {
    usize::try_from(which).ok().and_then(|i| Controller::ALL.get(i)).map_or(-1, |&c| c_int::from(cc(c)))
}

/// # Safety
/// `v` came from [`vxt_start`]; `paths` holds `n` C strings.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_import(v: *const Vxt, paths: *const *const c_char, n: c_int) -> c_int {
    let mut files = Vec::new();
    for i in 0..usize::try_from(n).unwrap_or(0) {
        // SAFETY: the caller's promise.
        let Some(path) = (unsafe { text(*paths.add(i)) }).map(Path::new) else { return 0 };
        let Ok(bytes) = std::fs::read(path) else { return 0 };
        let name = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        files.push(AudioFile { name, bytes });
    }
    // SAFETY: the caller's promise.
    c_int::from(!files.is_empty() && unsafe { &*v }.engine.run_flow(FlowRequest::ImportSamples(files)))
}

/// The files of a `.prj` folder, by their paths in it; hidden ones (a Mac leaves some) are left out.
fn read_project(dir: &Path, prefix: &str, files: &mut Vec<ProjectFile>) -> std::io::Result<()> {
    for entry in std::fs::read_dir(dir)? {
        let entry = entry?;
        let name = entry.file_name().to_string_lossy().into_owned();
        if name.starts_with('.') {
            continue;
        }
        let path = format!("{prefix}{name}");
        if !entry.file_type()?.is_dir() {
            files.push(ProjectFile { path, bytes: std::fs::read(entry.path())? });
        } else if prefix.is_empty() {
            // `Patch` and `Wave`: a project has no deeper folders.
            read_project(&entry.path(), &format!("{path}/"), files)?;
        }
    }
    Ok(())
}

/// # Safety
/// `v` came from [`vxt_start`]; `dir` is a C string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_load_project(v: *const Vxt, dir: *const c_char) -> c_int {
    // SAFETY: the caller's promise.
    let (v, dir) = unsafe { (&*v, text(dir)) };
    let mut files = Vec::new();
    if dir.is_none_or(|d| read_project(Path::new(d), "", &mut files).is_err()) || files.is_empty() {
        return 0;
    }
    files.sort_by(|a, b| a.path.cmp(&b.path));
    c_int::from(v.engine.run_flow(FlowRequest::LoadProject { files, discard_unsaved: true }))
}

/// Save the project in the synth and as the folder `dir`.
///
/// # Safety
/// `v` came from [`vxt_start`]; `dir` is a C string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_save_project(v: *const Vxt, dir: *const c_char) -> c_int {
    // SAFETY: the caller's promise.
    let (v, dir) = unsafe { (&*v, text(dir)) };
    let Some(dir) = dir else { return 0 };
    *v.export_to.lock().unwrap_or_else(PoisonError::into_inner) = Some(PathBuf::from(dir));
    c_int::from(v.engine.run_flow(FlowRequest::SaveProject) && v.engine.run_flow(FlowRequest::ExportProject { save_first: false }))
}

/// Write an exported project as the folder `dir`, whole or not at all. One of that name is left alone.
fn write_project(export: &vxt_engine::disk::Export, dir: &Path) -> std::io::Result<()> {
    let part = dir.with_extension("part");
    let _ = std::fs::remove_dir_all(&part);
    export.write_to(&part)?;
    if dir.exists() {
        return Err(std::io::ErrorKind::AlreadyExists.into());
    }
    std::fs::rename(&part, dir)
}

/// # Safety
/// `v` came from [`vxt_start`]; `path` is a C string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_card_insert(v: *const Vxt, path: *const c_char) -> c_int {
    // SAFETY: the caller's promise.
    let (v, path) = unsafe { (&*v, text(path)) };
    c_int::from(path.is_some_and(|p| v.engine.insert_card(p)))
}

/// # Safety
/// `v` came from [`vxt_start`]; `path` is a C string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_card_create(v: *const Vxt, path: *const c_char, megabytes: c_int) -> c_int {
    // SAFETY: the caller's promise.
    let (v, path) = unsafe { (&*v, text(path)) };
    let bytes = u64::try_from(megabytes).unwrap_or(0) << 20;
    c_int::from(path.is_some_and(|p| v.engine.create_card(p, bytes)))
}

/// # Safety
/// `v` came from [`vxt_start`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_card_eject(v: *const Vxt) -> c_int {
    // SAFETY: the caller's promise.
    c_int::from(unsafe { &*v }.engine.eject_card())
}

fn name_of(path: &Path) -> String {
    path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default()
}

fn flow_text(reply: &FlowReply) -> String {
    match reply {
        FlowReply::Imported(waves) => match waves.as_slice() {
            [one] => format!("{} is sample {}", one.name.trim(), one.number),
            [first, .., last] => format!("{} samples, numbers {} to {}", waves.len(), first.number, last.number),
            [] => "no samples".into(),
        },
        FlowReply::ProjectLoaded(p) if p.missing_waves.is_empty() => {
            format!("project loaded: {} patches, {} samples", p.staged.patches.len(), p.loaded_waves.len())
        }
        FlowReply::ProjectLoaded(p) => {
            format!("project loaded, but {} of its samples did not load", p.missing_waves.len())
        }
        FlowReply::Saved { .. } => "project saved".into(),
        _ => "done".into(),
    }
}

/// # Safety
/// `v` came from [`vxt_start`]; `out` has room for `n` bytes, `ok` for a number.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_result(v: *const Vxt, out: *mut c_char, n: c_int, ok: *mut c_int) -> c_int {
    // SAFETY: the caller's promise.
    let v = unsafe { &*v };
    let flow = || {
        v.engine.take_flow_result().map(|r| match r {
            Ok(FlowReply::Exported { export, .. }) => {
                let dir = v.export_to.lock().unwrap_or_else(PoisonError::into_inner).take().unwrap_or_default();
                match write_project(&export, &dir) {
                    Ok(()) => Ok(format!("saved as {}", dir.display())),
                    Err(e) => Err(format!("the project is in the synth, but not in {}: {e}", dir.display())),
                }
            }
            r => r.map(|r| flow_text(&r)).map_err(|e| e.to_string()),
        })
    };
    let card = || {
        v.engine.take_card_result().map(|r| match r {
            Ok(CardFileReply::Created { path, .. }) => Ok(format!("card {} made and inserted", name_of(&path))),
            Ok(CardFileReply::Inserted { path, .. }) => Ok(format!("card {} inserted", name_of(&path))),
            Ok(CardFileReply::Ejected { path }) => Ok(format!("card {} ejected", name_of(&path))),
            Err(e) => Err(e.to_string()),
        })
    };
    let Some(result) = flow().or_else(card) else { return 0 };
    let (good, line) = match result {
        Ok(line) => (1, line),
        Err(line) => (0, line),
    };
    // SAFETY: the caller's promise.
    unsafe {
        put(out, n, &line);
        ok.write(good);
    }
    1
}

/// # Safety
/// `v` came from [`vxt_start`]; `out` has room for `n` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_card_path(v: *const Vxt, out: *mut c_char, n: c_int) {
    // SAFETY: the caller's promise.
    unsafe {
        let path = (*v).engine.card_status().path.map(|p| p.to_string_lossy().into_owned()).unwrap_or_default();
        put(out, n, &path);
    }
}

/// # Safety
/// `v` came from [`vxt_start`]; `path` is a C string; `out` has room for `n` bytes.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_save_state(v: *const Vxt, path: *const c_char, out: *mut c_char, n: c_int) -> c_int {
    // SAFETY: the caller's promise.
    let (v, path) = unsafe { (&*v, text(path)) };
    let Some(path) = path else { return -1 };
    let saved = v.engine.request_state(Duration::from_secs(30)).map_err(|e| e.to_string()).and_then(|bytes| {
        write_state(path, &bytes).map_err(|e| e.to_string())
    });
    let Err(why) = saved else { return 0 };
    // SAFETY: the caller's promise.
    unsafe { put(out, n, &why) };
    -1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_damaged_save_leaves_the_one_before_it() {
        let m = machine::Machine::new(vec![0; 0x20000], machine::Model::VSynthXt, None);
        let base = m.payload();
        let one = m.state_delta(&base, "pkg");
        let two = m.state_delta(&base[..base.len() / 2], "pkg");
        assert!(one != two && machine::delta::intact(&one) && machine::delta::intact(&two));
        let dir = std::env::temp_dir().join(format!("vxt-brick-save-{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("a folder");
        let path = dir.join("s.vxs").to_string_lossy().into_owned();
        write_state(&path, &one).expect("saved");
        write_state(&path, &two).expect("saved");
        assert_eq!(read_state(&path).as_ref(), Some(&two));
        // Cut short, a hole at its end, gone.
        let mut hole = two.clone();
        let half = hole.len() / 2;
        hole[half..].fill(0);
        for bad in [&two[..half], &hole, &[]] {
            std::fs::write(&path, bad).expect("written");
            assert_eq!(read_state(&path).as_ref(), Some(&one));
        }
        // The next save keeps the good one behind it, not the damaged one.
        write_state(&path, &two).expect("saved");
        std::fs::remove_file(&path).expect("removed");
        assert_eq!(read_state(&path).as_ref(), Some(&one));
        std::fs::remove_dir_all(&dir).expect("removed");
    }
}

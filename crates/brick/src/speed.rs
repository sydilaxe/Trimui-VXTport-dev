//! The speed test: how long each thread takes for a second of sound, for each way to share the work.

use std::ffi::{c_char, c_int, c_void};
use std::fmt::Write as _;
use std::path::Path;
use std::time::Instant;

use machine::Machine;
use machine::dsp::{CPU_HZ, DspEngine};
use vxt_engine::cache;

use crate::text;

const CHORD: [u8; 4] = [48, 55, 60, 64];

/// Told each line, and the percent done.
type Report = extern "C" fn(*const c_char, c_int, *mut c_void);

#[repr(C)]
struct Timespec {
    sec: std::ffi::c_long,
    nsec: std::ffi::c_long,
}

unsafe extern "C" {
    fn clock_gettime(clock: c_int, out: *mut Timespec) -> c_int;
}

/// Seconds this thread has been on a processor.
#[allow(clippy::cast_precision_loss)]
fn thread_seconds() -> f64 {
    const THREAD_CPUTIME: c_int = 3;
    let mut t = Timespec { sec: 0, nsec: 0 };
    // SAFETY: `t` is a valid timespec to write.
    unsafe { clock_gettime(THREAD_CPUTIME, &raw mut t) };
    t.sec as f64 + t.nsec as f64 / 1e9
}

fn run(m: &mut Machine, ms: u64) {
    let end = m.cycles + CPU_HZ / 1000 * ms;
    while m.cycles < end {
        m.run_cycles((m.cycles + CPU_HZ / 200).min(end));
        m.board.dsp.clear_capture();
    }
}

/// One measured stretch: milliseconds per second of sound.
#[allow(clippy::cast_precision_loss)]
fn measure(m: &mut Machine, ms: u64) -> String {
    let look = |m: &Machine| {
        let (voices, nanos) = m.voice_helper_stats().unwrap_or_default();
        (voices, nanos as f64 / 1e6, m.board.dsp.thread_busy_nanos() as f64 / 1e6)
    };
    let (before, cpu, wall) = (look(m), thread_seconds(), Instant::now());
    run(m, ms);
    let (wall, cpu, after) = (wall.elapsed().as_secs_f64(), thread_seconds() - cpu, look(m));
    let per_second = 1e3 / ms as f64;
    format!(
        "machine {:4.0} (cpu {:4.0})  helpers {:4.0}  effects {:4.0}  voices {:.1}  handing {:3.0}  waiting {:3.0}  own {:.1}",
        wall * 1e3 * per_second,
        cpu * 1e3 * per_second,
        (after.1 - before.1) * per_second,
        (after.2 - before.2) * per_second,
        (after.0.voices - before.0.voices) as f64 / (after.0.batches - before.0.batches).max(1) as f64,
        (after.0.handing_nanos - before.0.handing_nanos) as f64 / 1e6 * per_second,
        (after.0.waiting_nanos - before.0.waiting_nanos) as f64 / 1e6 * per_second,
        (after.0.own - before.0.own) as f64 / (after.0.batches - before.0.batches).max(1) as f64,
    )
}

/// With `long`, each stretch is measured for some seconds, and `profile` is said before it.
fn one(snap: &Path, hash: &str, helpers: usize, effects: bool, long: bool, say: &mut dyn FnMut(&str)) -> Result<(), String> {
    let mut m = cache::load_snapshot(snap, hash).map_err(|e| format!("no boot snapshot: {e}"))?;
    m.idle_skip = true;
    m.set_block_timing(true);
    m.enable_jit()?;
    machine::cores::place(machine::cores::Role::Machine(helpers, effects));
    m.set_voice_helpers(helpers)?;
    m.board.dsp_enabled = true;
    m.board.dsp.set_engine(DspEngine::Native);
    m.board.dsp.set_threaded(effects).map_err(|e| e.to_string())?;
    m.board.irl_sources.clear();
    vxt_engine::setup::enable_audio(&mut m, vxt_engine::setup::AUDIO_PERIOD_CYCLES);
    run(&mut m, 200);
    let ms = if long { 5000 } else { 600 };
    let mut stretch = |m: &mut Machine, what: &str| {
        if long {
            say("profile");
        }
        say(&format!("  {what:15}  {}", measure(m, ms)));
    };
    stretch(&mut m, "silent");
    for patch in [0u8, 2] {
        m.board.soc.serial_rx_push(1, &[0xC0, patch]);
        run(&mut m, 300);
        for n in CHORD {
            m.board.soc.serial_rx_push(1, &[0x90, n, 100]);
        }
        run(&mut m, 500);
        stretch(&mut m, &format!("patch {} 4 notes", patch + 1));
        for n in CHORD {
            m.board.soc.serial_rx_push(1, &[0x80, n, 64]);
        }
        run(&mut m, 300);
    }
    Ok(())
}

/// Runs the test; it takes a minute or so. 0 when it worked.
///
/// # Safety
/// `package` and `cache_dir` are C strings; `report` may be called with `ud` on this thread.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vxt_speed_test(
    package: *const c_char,
    cache_dir: *const c_char,
    report: Report,
    ud: *mut c_void,
) -> c_int {
    // SAFETY: the caller's promise.
    let (Some(package), Some(cache_dir)) = (unsafe { text(package) }, unsafe { text(cache_dir) }) else { return -1 };
    machine::cores::enable();
    let ways = [(0, true), (1, true), (2, true)];
    let mut done = 0;
    let say = |line: &str, done: usize| {
        let mut line = line.to_owned();
        let _ = line.write_char('\0');
        report(line.as_ptr().cast(), c_int::try_from(done * 100 / ways.len()).unwrap_or(0), ud);
    };
    let hash = match cache::hash_file(Path::new(package)) {
        Ok(hash) => hash,
        Err(e) => {
            say(&e.to_string(), 0);
            return -1;
        }
    };
    let snap = cache::snapshot_path(Path::new(cache_dir), &hash);
    for (helpers, effects) in ways {
        let own = if effects { "the effects on their own" } else { "the effects with the machine" };
        say(&format!("{helpers} voice helpers, {own}:"), done);
        if let Err(e) = one(&snap, &hash, helpers, effects, helpers < 2, &mut |line| say(line, done)) {
            say(&e, done);
            return -1;
        }
        done += 1;
    }
    0
}

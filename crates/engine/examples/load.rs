//! How much of real time the machine takes: `load <OS package> <cache dir> <patches,csv> <note counts,csv>
//! <ms> [helpers] [esp]`.
//!
//! Plays each number of notes on each patch for `ms` milliseconds of the machine's time, after a second to
//! settle, and prints the milliseconds each thread worked per second of sound. Below 1000 on every thread, it
//! can play live. The cache must hold a boot snapshot, which the engine makes on its first start. With 0 ms it
//! only settles, for an instruction counter to subtract.
use std::path::Path;
use std::time::Instant;

use machine::Machine;
use machine::dsp::{CPU_HZ, DspEngine};

const NOTES: [u8; 16] = [48, 55, 60, 64, 67, 71, 74, 79, 52, 58, 62, 69, 76, 81, 83, 86];

fn run(m: &mut Machine, ms: u64) -> f64 {
    let (t, end) = (Instant::now(), m.cycles + CPU_HZ / 1000 * ms);
    while m.cycles < end {
        m.run_cycles((m.cycles + CPU_HZ / 200).min(end));
        m.board.dsp.clear_capture();
    }
    t.elapsed().as_secs_f64()
}

fn list<T: std::str::FromStr>(s: &str) -> Vec<T> {
    s.split(',').filter_map(|x| x.parse().ok()).collect()
}

#[allow(clippy::cast_precision_loss)]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 6 {
        return Err("usage: load <package> <cache dir> <patches> <note counts> <ms> [helpers] [esp]".into());
    }
    let hash = vxt_engine::cache::hash_file(Path::new(&a[1]))?;
    let snap = vxt_engine::cache::snapshot_path(Path::new(&a[2]), &hash);
    let ms: u64 = a[5].parse()?;
    let helpers: usize = a.get(6).map_or(Ok(0), |x| x.parse())?;
    let esp = a.get(7).is_some_and(|x| x == "esp");
    for &patch in &list::<u8>(&a[3]) {
        for &notes in &list::<usize>(&a[4]) {
            let mut m = vxt_engine::cache::load_snapshot(&snap, &hash)?;
            m.idle_skip = true;
            m.set_block_timing(true);
            m.enable_jit()?;
            m.set_voice_helpers(helpers)?;
            m.board.dsp_enabled = true;
            m.board.dsp.set_engine(DspEngine::Native);
            m.board.dsp.set_threaded(esp)?;
            m.board.irl_sources.clear();
            vxt_engine::setup::enable_audio(&mut m, vxt_engine::setup::AUDIO_PERIOD_CYCLES);
            run(&mut m, 200);
            m.board.soc.serial_rx_push(1, &[0xC0, patch]);
            run(&mut m, 500);
            for n in NOTES.iter().take(notes) {
                m.board.soc.serial_rx_push(1, &[0x90, *n, 100]);
            }
            run(&mut m, 500);
            let busy = |m: &Machine| {
                let voices = m.voice_helper_stats().unwrap_or_default();
                (voices.0, voices.1 as f64 / 1e6, m.board.dsp.thread_busy_nanos() as f64 / 1e6)
            };
            let before = busy(&m);
            let main = run(&mut m, ms) * 1e3;
            let after = busy(&m);
            let per_second = 1e3 / ms.max(1) as f64;
            println!(
                "patch {patch} notes {notes}: machine {:.0}, helpers together {:.0}, effects {:.0} ms/s | voices a step {:.1}, own {:.1}",
                main * per_second,
                (after.1 - before.1) * per_second,
                (after.2 - before.2) * per_second,
                (after.0.voices - before.0.voices) as f64 / (after.0.batches - before.0.batches).max(1) as f64,
                (after.0.own - before.0.own) as f64 / (after.0.batches - before.0.batches).max(1) as f64,
            );
        }
    }
    Ok(())
}

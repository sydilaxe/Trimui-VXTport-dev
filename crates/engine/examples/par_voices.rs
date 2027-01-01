//! Compares the voices on helper threads, and the effects chip on its own, with the machine alone: sound, clock
//! and time.
//!
//! `par_voices <OS package> <cache dir> <helpers> <patches,csv> <note counts,csv> [esp]`; the cache must hold a boot
//! snapshot, which the engine makes on its first start.
use std::path::Path;
use std::time::Instant;

use machine::Machine;
use machine::dsp::{CPU_HZ, DspEngine};

const NOTES: [u8; 16] = [48, 55, 60, 64, 67, 71, 74, 79, 52, 58, 62, 69, 76, 81, 83, 86];

/// Runs in 5 ms chunks; the sound, and the host seconds it took.
fn run(m: &mut Machine, end: u64, out: &mut Vec<[i32; 2]>) -> f64 {
    let t = Instant::now();
    while m.cycles < end {
        m.run_cycles((m.cycles + CPU_HZ / 200).min(end));
        out.extend(m.board.dsp.take_capture());
    }
    t.elapsed().as_secs_f64()
}

fn list<T: std::str::FromStr>(s: &str) -> Vec<T> {
    s.split(',').filter_map(|x| x.parse().ok()).collect()
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 6 {
        return Err("usage: par_voices <package> <cache dir> <helpers> <patches> <note counts>".into());
    }
    let hash = vxt_engine::cache::hash_file(Path::new(&a[1]))?;
    let snap = vxt_engine::cache::snapshot_path(Path::new(&a[2]), &hash);
    let helpers: usize = a[3].parse()?;
    for &patch in &list::<u8>(&a[4]) {
        for &notes in &list::<usize>(&a[5]) {
            let mut results = Vec::new();
            // The machine alone; the same with the notes 0.3 ms later, for what timing alone changes; one helper;
            // all of them.
            for (h, late_notes) in [(0, 0), (0, 72_000), (1, 0), (helpers, 0)] {
                let mut m = vxt_engine::cache::load_snapshot(&snap, &hash)?;
                m.idle_skip = true;
                m.set_block_timing(true);
                m.enable_jit()?;
                m.set_voice_helpers(h)?;
                m.board.dsp_enabled = true;
                m.board.dsp.set_engine(DspEngine::Native);
                m.board.irl_sources.clear();
                vxt_engine::setup::enable_audio(&mut m, vxt_engine::setup::AUDIO_PERIOD_CYCLES);
                m.board.dsp.set_capture_limit(1 << 20);
                let threaded = h > 0 && a.get(6).is_some_and(|x| x == "esp");
                m.board.dsp.set_threaded(threaded)?;
                let late = if threaded { machine::esp_thread::DELAY } else { 0 };
                let start = m.cycles;
                let at = |ms: u64| start + CPU_HZ / 1000 * ms;
                let mut sound = Vec::new();
                run(&mut m, at(200), &mut sound);
                m.board.soc.serial_rx_push(1, &[0xC0, patch]);
                run(&mut m, at(1000) + late_notes, &mut sound);
                for n in NOTES.iter().take(notes) {
                    m.board.soc.serial_rx_push(1, &[0x90, *n, 100]);
                }
                run(&mut m, at(1500), &mut sound);
                let secs = run(&mut m, at(3000), &mut sound);
                sound.drain(..late);
                let cpu = m.board.dsp.thread_busy_nanos();
                results.push((sound, secs / 1.5 * 1e3, m.cycles, m.voice_helper_stats(), cpu));
            }
            for (what, a, b) in [("later notes", 0, 1), ("helpers", 0, 3), ("1 or all helpers", 2, 3)] {
                let (one, many) = (&results[a], &results[b]);
                let (mut signal, mut error, mut differ) = (0f64, 0f64, 0u64);
                for (x, y) in one.0.iter().flatten().zip(many.0.iter().flatten()) {
                    signal += f64::from(*x).powi(2);
                    error += (f64::from(*x) - f64::from(*y)).powi(2);
                    differ += u64::from(x != y);
                }
                println!(
                    "patch {patch} notes {notes}, {what}: {:.1} -> {:.1} ms/s | cycles {:+} | {differ} samples differ, error {:.1} dB",
                    one.1,
                    many.1,
                    many.2.cast_signed() - one.2.cast_signed(),
                    10.0 * (error / signal.max(1.0)).max(1e-30).log10(),
                );
            }
            println!("  {:?} | chip {} ms", results[3].3, results[3].4 / 1_000_000);
        }
    }
    Ok(())
}

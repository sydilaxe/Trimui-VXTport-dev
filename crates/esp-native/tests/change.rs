// SPDX-License-Identifier: GPL-3.0-only
//! What happens when the host loads another program: kernels of earlier programs are used again, and with
//! `set_hold` the chip stands still meanwhile and starts with empty memories.

use esp_dsp::Esp19;
use esp_native::{Compile, Engine, FRAME_CLOCKS, NativeEsp};

const fn word(op: u32, mem: u32, low: u32) -> u32 {
    (op << 16) | (mem << 10) | low
}

/// A program that leaves something else in the internal memory than another `n` does.
fn program(n: u32) -> Vec<u32> {
    let mut p = vec![0u32; 2048];
    for core in 0..2 {
        for pc in 0..200u32 {
            p[(core * 1024 + pc) as usize] = word([0x00, 0x04, 0x08, 0x10][((pc * 7 + n) % 4) as usize], (pc * 13 + n * 5) % 200, 0x40);
        }
    }
    p
}

fn load(p: &[u32], mut write: impl FnMut(u16, u32)) {
    for (i, &w) in p.iter().enumerate() {
        write(i as u16, w);
    }
}

#[test]
fn programs_that_come_back_run_as_in_the_interpreter() {
    let mut rust = Esp19::new();
    let mut native = NativeEsp::new(19, Engine::Native, Compile::Synchronous).expect("chip");
    rust.set_external_clock(true);
    native.set_external_clock(true);
    rust.host_write(0x2003, 0x30);
    native.host_write(0x2003, 0x30);
    for turn in 0..9u32 {
        let p = program(turn % 3);
        load(&p, |i, w| rust.write_pmem32(i, w));
        load(&p, |i, w| native.write_pmem32(i, w));
        for frame in 0..200i32 {
            for core in 0..2u32 {
                let v = (frame * 0x1234 + turn as i32) << 4;
                rust.write_iram(core as usize, v, 77);
                native.write_iram(core, v, 77);
            }
            rust.run_program(FRAME_CLOCKS);
            native.run_program(FRAME_CLOCKS);
            rust.sync();
            native.sync();
            drop(rust.drain_dint_edges());
            native.drain_dint_edges();
        }
        assert!(rust.export_image() == native.export_image(), "turn {turn}");
    }
    let s = native.statistics();
    if cfg!(any(target_arch = "x86_64", target_arch = "aarch64")) {
        assert_eq!(s.compiles, 3, "each program is compiled once: {s:?}");
    }
}

#[test]
fn a_held_chip_waits_for_the_program_and_forgets_the_last_one() {
    let mut chip = NativeEsp::new(19, Engine::Native, Compile::Synchronous).expect("chip");
    chip.set_external_clock(true);
    chip.host_write(0x2003, 0x30);
    chip.set_hold(true);
    let frames = |chip: &mut NativeEsp, n: usize| {
        let (mut dac, mut dma) = (vec![[1i32; 8]; n], vec![[1i32; 8]; n]);
        chip.run_audio_frames(FRAME_CLOCKS, &vec![[0; 8]; n], None, &mut dac, &mut dma);
        dac
    };
    const MARK: i32 = 0x12_3457;
    let silent = |dac: &[[i32; 8]]| dac.iter().flatten().all(|&v| v == 0);
    load(&program(0), |i, w| chip.write_pmem32(i, w));
    frames(&mut chip, 300);
    chip.write_iram(0, MARK, 250);
    // One word is an edit: the chip goes on.
    let before = chip.statistics();
    chip.write_pmem32(5, word(0x10, 3, 0x40));
    frames(&mut chip, 100);
    let after = chip.statistics();
    assert!(after.interpreted + after.native - before.interpreted - before.native >= 99);
    // Another program in two parts, 40 frames apart: no frame runs until 64 after the second.
    let p = program(1);
    chip.write_iram(1, MARK, 250);
    load(&p[..1024], |i, w| chip.write_pmem32(i, w));
    assert!(silent(&frames(&mut chip, 40)));
    load(&p[1024..], |i, w| chip.write_pmem32(i + 1024, w));
    assert!(silent(&frames(&mut chip, 64)));
    let held = chip.statistics();
    assert_eq!(held.interpreted + held.native, after.interpreted + after.native, "nothing ran");
    let left = |chip: &NativeEsp| (0..2).any(|core| (0..=255).any(|at| chip.read_iram(core, at) == MARK));
    assert!(left(&chip));
    frames(&mut chip, 1);
    assert!(!left(&chip), "the program starts with empty memories");
    let held = chip.statistics();
    frames(&mut chip, 10);
    let run = chip.statistics();
    assert_eq!(run.interpreted + run.native, held.interpreted + held.native + 10);
}

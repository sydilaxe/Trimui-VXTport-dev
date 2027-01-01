// SPDX-License-Identifier: GPL-3.0-only
//! The OS keeps a patch packed, and for each value of a knob it unpacks all of it, section by section, into the form
//! that the voices use. Most sections depend on the patch's bytes alone and have no other effect. One whose bytes are as
//! they were, and whose result still stands as it left it, need not be done again.

use super::{Done, PHYS, Ram};
use sh4::cpu::Cpu;

/// A section: where its code returns to, what it reads of the patch as `(from, length, distance, times)`, and
/// where its result is.
struct Section {
    end: u32,
    reads: &'static [(u32, u32, u32, u32)],
    result: (u32, u32),
}

/// The largest first. Four small ones are left to the OS.
const SECTIONS: [Section; 6] = [
    // The matrix of the controls.
    Section { end: 0x894d_fe5a, reads: &[(0xe9, 1, 0x52, 16), (0x606, 0x6ff, 0, 1)], result: (0x89d0_abc4, 0x820) },
    // The tones' oscillators.
    Section {
        end: 0x894d_fe42,
        reads: &[(0xc, 0x24, 0, 1), (0xf1, 0x47, 0x52, 16), (0x609, 0x3e, 0x70, 16)],
        result: (0x89d1_b070, 0xc1d),
    },
    // The tones' rows of controls.
    Section { end: 0x894d_fe66, reads: &[(0xd06, 0x140, 0, 1)], result: (0x89d1_3a94, 0x320) },
    // The tones' amplifiers.
    Section { end: 0x894d_fe7e, reads: &[(0xe9, 9, 0x52, 16), (0x66f, 3, 0x70, 16)], result: (0x89d2_a6d0, 0x160) },
    // The COSM effects: which of these bytes count depends on the effect.
    Section { end: 0x894d_fe72, reads: &[(0x64d, 0x1c, 0x70, 16), (0xe46, 0x440, 0, 1)], result: (0x89d0_30b8, 0x522) },
    // The LFOs.
    Section { end: 0x894d_fe4e, reads: &[(0xe6, 0x4d2, 0, 1)], result: (0x89d1_6fa0, 0x14f) },
];

const _: () = {
    let mut i = 0;
    while i < SECTIONS.len() {
        assert!(super::PCS[super::SECTION_ENDS + i] == SECTIONS[i].end, "the sections are in another order there");
        i += 1;
    }
};

/// The second section goes through the tones one by one, and an edit is in one of them.
const TONES: usize = 16;
const TONE_END: u32 = 0x894e_6478;
const TONE_LEN: u32 = 0xc0;

const fn tone(t: u32) -> ([(u32, u32, u32, u32); 2], (u32, u32)) {
    ([(0xf1 + t * 0x52, 0x47, 0, 1), (0x609 + t * 0x70, 0x3e, 0, 1)], (SECTIONS[1].result.0 + 0x20 + t * TONE_LEN, TONE_LEN - 3))
}

/// The list of what is where: the first is the patch that sounds.
const PLACES: u32 = 0x897a_0fc8;
/// Marks of the sections' own.
const MARKS: u32 = 0x8987_aef8;

/// What the sections were last made from, and what came of it.
#[derive(Clone, Default, Debug)]
pub(super) struct Unpacked([Made; SECTIONS.len()], [Made; TONES]);

#[derive(Clone, Default, Debug)]
struct Made {
    from: Vec<u8>,
    result: Vec<u8>,
    /// The OS is at it now; then this is not yet what came of it.
    open: bool,
}

impl Made {
    /// Whether the work can be left out: what it is from is as it was, and so is what came of it. Otherwise it starts.
    fn start(&mut self, reads: &[(u32, u32, u32, u32)], result: (u32, u32), ram: &mut impl Ram) -> Option<bool> {
        self.open = false;
        let mut from = Vec::with_capacity(self.from.len());
        read(reads, ram, &mut from)?;
        if from == self.from && !from.is_empty() && self.stands(result, ram) {
            return Some(true);
        }
        // Asked again before the OS has done it, the old result must not count for the new bytes.
        self.result.clear();
        self.from = from;
        self.open = true;
        Some(false)
    }

    /// The OS did it: what came of it.
    fn end(&mut self, good: bool, reads: &[(u32, u32, u32, u32)], result: (u32, u32), ram: &mut impl Ram) {
        if !std::mem::take(&mut self.open) {
            return;
        }
        // Something else may have changed the patch meanwhile.
        let mut from = Vec::with_capacity(self.from.len());
        self.result.resize(result.1 as usize, 0);
        if !good || read(reads, ram, &mut from).is_none() || from != self.from || ram.load_some(result.0, &mut self.result).is_none() {
            self.from.clear();
        }
    }

    fn stands(&self, result: (u32, u32), ram: &mut impl Ram) -> bool {
        let mut now = vec![0; result.1 as usize];
        ram.load_some(result.0, &mut now).is_some() && now == self.result
    }
}

impl Unpacked {
    /// At the start of section `i`: leave it out if it is as it was.
    pub(super) fn start(&mut self, i: usize, cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
        let s = &SECTIONS[i];
        if cpu.pr != s.end || cpu.r[4] != s.result.0 || cpu.r[5] != 0 {
            self.0[i].open = false;
            return None;
        }
        self.0[i].start(s.reads, s.result, ram)?.then(|| {
            cpu.r[0] = 1;
            Done { pc: s.end, steps: 400 }
        })
    }

    /// Where section `i` returns to. Never does anything of the OS's.
    pub(super) fn end(&mut self, i: usize, cpu: &Cpu, ram: &mut impl Ram) -> Option<Done> {
        self.0[i].end(cpu.r[0] == 1, SECTIONS[i].reads, SECTIONS[i].result, ram);
        None
    }

    /// At the start of a tone's first oscillator in the second section, and then of its second one.
    pub(super) fn tone_start(&mut self, cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
        let t = cpu.r[13];
        if t >= TONES as u32 || cpu.r[14] != 0 || cpu.r[9] != SECTIONS[1].result.0 || cpu.r[10] != 0 {
            return None;
        }
        let (reads, result) = tone(t);
        self.1[t as usize].start(&reads, result, ram)?.then(|| {
            (cpu.r[14], cpu.r[2], cpu.r[0]) = (2, 2, 1);
            Done { pc: TONE_END, steps: 150 }
        })
    }

    pub(super) fn tone_end(&mut self, cpu: &Cpu, ram: &mut impl Ram) -> Option<Done> {
        if let Some(made) = self.1.get_mut(cpu.r[13] as usize) {
            let (reads, result) = tone(cpu.r[13]);
            made.end(cpu.r[14] == 2 && cpu.r[9] == SECTIONS[1].result.0, &reads, result, ram);
        }
        None
    }
}

/// All that the work depends on.
fn read(reads: &[(u32, u32, u32, u32)], ram: &mut impl Ram, to: &mut Vec<u8>) -> Option<()> {
    let place = u32::from_le_bytes(ram.load(PLACES)?);
    let place: [u8; 12] = ram.load(place)?;
    let patch = u32::from_le_bytes(*place.last_chunk()?);
    if place[0] != 1 || patch & PHYS == 0 {
        return None;
    }
    to.extend(place);
    to.extend(ram.load::<8>(MARKS)?);
    for &(from, len, distance, times) in reads {
        for k in 0..times {
            let at = to.len();
            to.resize(at + len as usize, 0);
            ram.load_some(patch.wrapping_add(from + k * distance), &mut to[at..])?;
        }
    }
    Some(())
}

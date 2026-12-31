//! Parts of the V-Synth XT OS 2.02's voice renderer, done by the host.
//!
//! When the CPU comes to one of the places in [`ROUTINES`], the host does the work of the code there on the same
//! memory, and the CPU goes on behind it. Each routine leaves in memory what the OS's own code would, to the
//! bit. (On arm64 a multiply-add rounds once and not twice; that differs about once in 2^29.) The clock moves
//! on by less than the OS's own code would take, so the emulated CPU has time for more voices.
//!
//! The common case is enough: where a frame would need more, such as a loop point of a sample, a routine stops
//! before it, with everything as the OS has it at that place, and the OS's own code does that frame.
//!
//! Every routine is used only where the memory holds the code it was written for. The OS's filter table is read
//! from there and is not in this file.
//!
//! [`check`] compares a routine with the OS's code.

use sh4::{Bus, Cpu};

use crate::board::Board;

/// RAM as a routine sees it: physical addresses, and `None` outside.
pub(crate) trait Ram {
    fn load<const N: usize>(&mut self, at: u32) -> Option<[u8; N]>;
    /// At most a page.
    fn store<const N: usize>(&mut self, at: u32, bytes: &[u8; N]);
    fn store_some(&mut self, at: u32, bytes: &[u8]);
}

impl Ram for Board {
    #[inline(always)]
    fn load<const N: usize>(&mut self, at: u32) -> Option<[u8; N]> {
        self.ram_slice(at & PHYS, N)?.first_chunk().copied()
    }
    #[inline(always)]
    fn store<const N: usize>(&mut self, at: u32, bytes: &[u8; N]) {
        self.put_few(at & PHYS, bytes);
    }
    #[inline(always)]
    fn store_some(&mut self, at: u32, bytes: &[u8]) {
        self.put(at & PHYS, bytes);
    }
}

const PHYS: u32 = 0x1FFF_FFFF;
/// Frames per step of the OS.
const STEP: usize = 32;
/// Offset of the PCM oscillator's own part.
const PCM: u32 = 0xe8;
/// Distance of the second channel's bands.
const RIGHT: u32 = 0x1c8;
/// The table of [`band`]: six weights for each of 64 places between two samples.
const TAPS: u32 = 0x8950_ee00;

/// What a routine did.
struct Done {
    /// Where the CPU goes on.
    pc: u32,
    /// The steps the OS's own code takes for this, about.
    steps: u64,
}

/// A place where the host takes over, and the code it stands for, as ranges with their FNV-1a sums.
struct Entry {
    pc: u32,
    code: &'static [(u32, u32, u64)],
}

const FEED: (u32, u32, u64) = (0x8950_f400, 0x60, 0xff65_754e_b869_d2f6);

/// What calls the loops of the bands one after the other.
const GLUE: [(u32, u32, u64); 3] =
    [(0x8950_e700, 0x4c, 0x61d9_3e5b_04c5_77e7), (0x8950_e758, 0x8, 0x09c6_2b37_7e9e_bf51), (0x8950_ea90, 0x8, 0xe0a6_aff4_c08d_cd40)];
const BANDS: [(u32, u32, u64); 3] = [
    (0x8950_eab0, 0x78, 0xb8c8_0f70_6d6b_e123),
    (0x8950_eb60, 0x2a0, 0x6fe5_52e4_aa01_5a5b),
    (TAPS, 0x600, 0x59bb_9c54_9be5_6711),
];

const ROUTINES: [Entry; 6] = [
    Entry { pc: 0x894f_5720, code: &[(0x894f_5720, 0x138, 0x3190_6dcb_1686_f5aa)] },
    Entry {
        pc: 0x8950_7520,
        code: &[(0x8950_7520, 0x3e0, 0x357a_8136_1e87_0558), (0x8950_7a50, 0xc, 0xe33b_60f7_89b2_4ea4)],
    },
    Entry {
        pc: 0x8950_c57c,
        code: &[
            (0x8950_c570, 0xe0, 0x15a3_3121_4ce6_1c47),
            (0x8950_c7c8, 0x4, 0x4b72_af7f_9c5c_e050),
            (0x8950_c650, 0xd4, 0x56ca_8fd5_fc77_4090),
            (0x8950_c720, 0x74, 0x18ca_c0be_0b31_c012),
            (0x8950_c7a0, 0x28, 0x6700_008e_415b_2fdb),
        ],
    },
    Entry {
        pc: 0x8950_cdbe,
        code: &[(0x8950_cdbe, 0x692, 0x038f_def3_4c9d_1fc5), (0x8950_d460, 0x38, 0x12e0_fcd7_ea4a_1a0d)],
    },
    Entry {
        pc: 0x8950_e7c6,
        code: &[
            GLUE[0],
            GLUE[1],
            GLUE[2],
            (0x8950_e7c0, 0x58, 0x0e76_dc61_8c9f_2aac),
            (0x8950_e980, 0x128, 0xa7d9_e1be_8676_fde9),
            BANDS[0],
            BANDS[1],
            BANDS[2],
            FEED,
        ],
    },
    Entry {
        pc: 0x8950_eab8,
        code: &[GLUE[0], GLUE[1], GLUE[2], BANDS[0], BANDS[1], BANDS[2], FEED],
    },
];

/// The clock moves on by this share of the steps.
const COST: u64 = 4;

/// The places, for the JIT to stop at.
pub(crate) const PCS: [u32; ROUTINES.len()] = {
    let mut all = [0; ROUTINES.len()];
    let mut i = 0;
    while i < all.len() {
        all[i] = ROUTINES[i].pc;
        i += 1;
    }
    all
};

/// Which routines may be used: those whose code is in memory.
#[derive(Clone, Copy, Default, Debug)]
pub(crate) struct Known(Option<[bool; ROUTINES.len()]>);

impl Known {
    /// Code changed: look again.
    pub(crate) fn forget(&mut self) {
        self.0 = None;
    }

    /// Do the work that starts at the CPU's PC, if there is a routine for it and it does anything. Returns the
    /// cycles it is to take.
    #[inline]
    pub(crate) fn run(&mut self, cpu: &mut Cpu, ram: &mut impl Ram) -> Option<u64> {
        // All places are in this range, and few others that a unit starts with.
        if !(0x894f_5720..=0x8950_eab8).contains(&cpu.pc) {
            return None;
        }
        let i = PCS.iter().position(|p| *p == cpu.pc)?;
        if !self.0.get_or_insert_with(|| ROUTINES.each_ref().map(|e| is_code(e, ram)))[i] {
            return None;
        }
        // Single precision, one word a move, and denormals are zero, as the voices run.
        if cpu.fpscr & 0x001c_0000 != 0x0004_0000 {
            return None;
        }
        let _flush = sh4_jit::HwDnGuard::enter(true);
        let done = work(i, cpu, ram)?;
        cpu.pc = done.pc;
        cpu.retired += done.steps;
        Some((done.steps / COST).max(1))
    }
}

/// The routine at place `i` of [`ROUTINES`].
#[inline]
fn work(i: usize, cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    match i {
        0 => mix(cpu, ram),
        1 => supersaw(cpu, ram),
        2 => join_bands(cpu, ram),
        3 => two_grains(cpu, ram),
        4 => bands::<true>(cpu, ram),
        5 => bands::<false>(cpu, ram),
        _ => None,
    }
}

fn is_code(entry: &Entry, ram: &mut impl Ram) -> bool {
    entry.code.iter().all(|&(at, len, sum)| {
        let next = |h: u64, b: [u8; 1]| (h ^ u64::from(b[0])).wrapping_mul(0x0000_0100_0000_01b3);
        (at..at + len).try_fold(0xcbf2_9ce4_8422_2325, |h, at| Some(next(h, ram.load(at)?))) == Some(sum)
    })
}

/// `a * b + c` as FMAC has it.
#[inline(always)]
fn fma(a: f32, b: f32, c: f32) -> f32 {
    #[cfg(target_arch = "aarch64")]
    return a.mul_add(b, c);
    #[cfg(not(target_arch = "aarch64"))]
    return (f64::from(a) * f64::from(b) + f64::from(c)) as f32;
}

/// The dot product as FIPR has it.
#[inline(always)]
fn dot(a: [f32; 4], b: [f32; 4]) -> f32 {
    a.iter().zip(b).fold(0f64, |s, (a, b)| s + f64::from(*a) * f64::from(b)) as f32
}

/// A shift as SHAD has it: left, or right for a negative count.
#[inline(always)]
fn shad(x: i32, by: i32) -> i32 {
    if by >= 0 {
        x << (by & 31)
    } else if by & 31 == 0 {
        x >> 31
    } else {
        x >> (32 - (by & 31))
    }
}

/// A piece of the OS's memory, copied out to work on.
struct Part<const N: usize> {
    at: u32,
    bytes: [u8; N],
}

impl<const N: usize> Part<N> {
    #[inline]
    fn load(ram: &mut impl Ram, at: u32) -> Option<Self> {
        Some(Self { at, bytes: ram.load(at)? })
    }
    #[inline]
    fn store(&self, ram: &mut impl Ram) {
        ram.store(self.at, &self.bytes);
    }
    #[inline(always)]
    fn i(&self, o: usize) -> i32 {
        i32::from_le_bytes(self.bytes[o..o + 4].try_into().expect("four bytes"))
    }
    #[inline(always)]
    fn h(&self, o: usize) -> i32 {
        i32::from(i16::from_le_bytes(self.bytes[o..o + 2].try_into().expect("two bytes")))
    }
    #[inline(always)]
    fn f(&self, o: usize) -> f32 {
        f32::from_bits(self.i(o).cast_unsigned())
    }
    #[inline(always)]
    fn set(&mut self, o: usize, v: i32) {
        self.bytes[o..o + 4].copy_from_slice(&v.to_le_bytes());
    }
    #[inline(always)]
    fn put(&mut self, o: usize, v: f32) {
        self.set(o, v.to_bits().cast_signed());
    }
    #[inline(always)]
    fn floats<const M: usize>(&self, o: usize) -> [f32; M] {
        std::array::from_fn(|i| self.f(o + 4 * i))
    }
    #[inline(always)]
    fn put_all(&mut self, o: usize, v: &[f32]) {
        for (i, v) in v.iter().enumerate() {
            self.put(o + 4 * i, *v);
        }
    }
}

/// The last stage: a voice's stereo frames onto four stereo buses, each gain on its way to its target. The second
/// bus gets the mean of left and right. `r4` the gains, `r5` the frames, `r6` the buses.
fn mix(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const GLIDE: f32 = f32::from_bits(0x3a75_c28f);
    const SHARE: f32 = f32::from_bits(0x3cfc_0fc0);
    let mut s = Part::<0x90>::load(ram, cpu.r[4])?;
    let input = Part::<{ STEP * 8 }>::load(ram, cpu.r[5])?;
    let mut out = Part::<{ STEP * 32 }>::load(ram, cpu.r[6])?;
    // The gain of the voice itself has a least time for its way, in 0x58.
    let mut gain: [f32; 2] = s.floats(0x68);
    let (least, target): ([f32; 2], [f32; 2]) = (s.floats(0x58), s.floats(0x60));
    let step: [f32; 2] = std::array::from_fn(|i| {
        let way = target[i] - gain[i];
        if (least[i] * 32.0).abs() > way.abs() { way * SHARE } else { least[i] }
    });
    // In memory the second bus comes third.
    let mut g: [f32; 8] = s.floats(0x70);
    let targets: [f32; 8] = s.floats(0x20);
    let steps: [f32; 8] = std::array::from_fn(|i| (targets[i] - g[i]) * GLIDE);
    for i in 0..STEP {
        let (l, r) = (input.f(8 * i) * gain[0], input.f(8 * i + 4) * gain[1]);
        gain[0] += step[0];
        gain[1] += step[1];
        let both = (l + r) * 0.5;
        // The buses' order.
        let from = [l, r, both, both, l, r, l, r];
        let by = [g[0], g[1], g[4], g[5], g[2], g[3], g[6], g[7]];
        let mut row: [f32; 8] = out.floats(32 * i);
        for k in 0..8 {
            row[k] = fma(from[k], by[k], row[k]);
        }
        out.put_all(32 * i, &row);
        for k in 0..8 {
            g[k] += steps[k];
        }
    }
    s.put_all(0x68, &gain);
    s.put_all(0x70, &g);
    s.store(ram);
    out.store(ram);
    Some(Done { pc: cpu.pr, steps: 1592 })
}

/// The supersaw: seven triangles with a movable peak, detuned. `r4` the stereo output, `r5` the oscillator, `r6`
/// a bit for each frame in which the other oscillator starts it anew.
fn supersaw(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const FROM: u32 = 0x70;
    const FIFTH: f32 = f32::from_bits(0x3e4c_cccd);
    /// The phases after a start.
    const START: [u32; 8] = [0, 0x3dcc_cccd, 0x3e4c_cccd, 0x3e99_9999, 0x3ecc_cccd, 0x3f00_0000, 0x3f19_9999, 0];
    let mut s = Part::<0x130>::load(ram, cpu.r[5].wrapping_add(FROM))?;
    // Offsets as in the oscillator.
    let o = |at: usize| at - FROM as usize;
    let pitch = s.f(o(0x70)) * f32::from_bits(0x3c23_77ed);
    let detune = s.f(o(0x17c)) * pitch;
    let (near, far) = (detune * f32::from_bits(0x404c_cccd), detune * f32::from_bits(0x40b3_3333));
    // The eighth is not heard.
    let step = [pitch, pitch + detune, pitch - detune, pitch + near, pitch - near, pitch + far, pitch - far, 0.0];
    let width = s.f(o(0xf4));
    let rest = 1.0 - width;
    let side = s.f(o(0x184));
    let level = (1.0 - side * f32::from_bits(0x400c_cccd)) * 4.0;
    let (target, mut gain) = (s.f(o(0x80)), s.f(o(0x84)));
    let (mut offset, decay) = (s.f(o(0x104)), s.f(o(0xfc)));
    let mut phase = [0f32; 8];
    phase[0] = s.f(o(0x100));
    phase[1..7].copy_from_slice(&s.floats::<6>(o(0x188)));
    let mut out = Part::<{ STEP * 8 }> { at: cpu.r[4], bytes: [0; STEP * 8] };
    let mut turns = 0u32;
    for i in 0..STEP {
        if cpu.r[6] >> i & 1 != 0 {
            phase = START.map(f32::from_bits);
        }
        let mut wave = [0f32; 8];
        for k in 0..8 {
            let up = width > phase[k];
            let (a, b) = if up { (phase[k], width) } else { (1.0 - phase[k], rest) };
            wave[k] = fma(a / b, 2.0, -1.0);
        }
        for k in 0..8 {
            let next = phase[k] + step[k];
            let back = next + -1.0;
            phase[k] = if 1.0 > next { next } else { back };
            if k == 0 {
                turns |= u32::from(1.0 <= next) << i;
            }
        }
        let sides = wave[1] + wave[2] + wave[3] + wave[4] + wave[5] + wave[6];
        let sum = fma(sides, side, wave[0] * FIFTH);
        let x = fma(sum, level, offset) * gain * f32::from_bits(0x4f00_0000);
        out.put(8 * i, x);
        out.put(8 * i + 4, x);
        offset *= decay;
        gain = fma(target - gain, 0.03125, gain);
    }
    s.put(o(0x100), phase[0]);
    s.put_all(o(0x188), &phase[1..7]);
    s.put(o(0x84), gain);
    s.put(o(0x104), offset);
    s.put(o(0x17c), fma(s.f(o(0x178)) - s.f(o(0x17c)), FIFTH, s.f(o(0x17c))));
    s.put(o(0x184), fma(s.f(o(0x180)) - s.f(o(0x184)), FIFTH, s.f(o(0x184))));
    s.store(ram);
    out.store(ram);
    cpu.r[0] = turns;
    Some(Done { pc: cpu.pr, steps: 5507 })
}

/// A sample between two others, 16 bits each.
#[inline(always)]
fn between(ram: &mut impl Ram, base: u32, at: i32, part: f32) -> Option<f32> {
    let b: [u8; 4] = ram.load(base.wrapping_add((at << 1).cast_unsigned()))?;
    let s = f32::from(i16::from_le_bytes([b[0], b[1]]));
    let t = f32::from(i16::from_le_bytes([b[2], b[3]]));
    Some(fma(part, t - s, s))
}

/// A sample whose pitch and time go apart by two overlapping grains, one frame after the other. `r8` the
/// oscillator, `r9` and `r10` its parts, `r11` the output, `r12` the frames that are left.
fn two_grains(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const SIXTEENTH: f32 = 0.0625;
    /// Offset of the grains.
    const G: usize = PCM as usize + 0x3c;
    const P: usize = PCM as usize;
    let osc = cpu.r[8];
    let frames = cpu.r[12] as usize;
    if frames == 0 || frames > STEP || cpu.r[9] != osc.wrapping_add(PCM) || cpu.r[10] != osc.wrapping_add(G as u32) {
        return None;
    }
    let mut s = Part::<{ G + 0x5c }>::load(ram, osc)?;
    let mut out = [0u8; STEP * 8];
    let mut done = 0;
    // A stereo sample.
    if s.bytes[0] & 0x40 != 0 || s.i(0x34) >> 1 <= 0 {
        return None;
    }
    let base = s.i(P).cast_unsigned();
    let end = s.i(G + 0x20);
    let mix = [s.f(G + 0x38), s.f(G + 0x3c)];
    let both = mix[0] + mix[1] > 0.0;
    while done < frames {
        let low = s.i(0x3c).wrapping_add(s.i(0x34) >> 1);
        let time = s.i(0x38).wrapping_add(low >> 20);
        let place = s.i(P + 0x28).wrapping_add(s.i(0x30));
        let grain = s.i(G + 0xc).wrapping_add(0x1000);
        if time >= s.i(0x1c) || time >= s.i(0x2c) || time >= s.i(P + 0x10) || place >= s.i(P + 0x24) || grain >= s.i(G + 4) {
            break;
        }
        let rise = s.f(G + 0x40);
        let mut fade = [0f32; 2];
        let mut next = [0f32; 2];
        let mut x = [0f32; 2];
        let mut clear = true;
        for k in 0..2 {
            let at = s.f(G + 0x44 + 4 * k);
            let at = if at > 1.0 { 1.0 } else { at };
            fade[k] = (if 0.5 > at { at } else { -at + 1.0 }) * 2.0;
            next[k] = at + rise;
            let from = s.i(G + 0x18 + 4 * k).cast_unsigned();
            let way = s.i(G + 0x10 + 4 * k) as f32 * s.f(G + 0x2c + 4 * k) * f32::from_bits(0x3980_0000);
            let way = fma(SIXTEENTH, (from & 15) as f32, way);
            // As FTRC does, which is what `as` does but for values no sample has.
            let whole = way as i32;
            let mut at = whole.wrapping_add((from >> 4).cast_signed());
            let part = way - whole as f32;
            clear &= end > at;
            let first = between(ram, base, at, part)?;
            x[k] = first;
            if both {
                let shift = fma(SIXTEENTH, s.i(P + 0x34 + 4 * k) as f32, part);
                let whole = shift as i32;
                at = at.wrapping_add(whole);
                clear &= end > at;
                let second = between(ram, base, at, shift - whole as f32)?;
                let share = if k == 0 { mix[0] } else { mix[0] + mix[1] - mix[0] };
                x[k] = fma(share, second - first, first);
            }
        }
        if !clear {
            break;
        }
        s.set(0x38, time);
        s.set(0x3c, low & 0xf_ffff);
        s.set(P + 0x28, place);
        s.set(G + 0xc, grain);
        for k in 0..2 {
            s.put(G + 0x44 + 4 * k, next[k]);
            s.set(G + 0x10 + 4 * k, s.i(G + 0x10 + 4 * k).wrapping_add(0x1000));
        }
        let x = fma(fade[1], x[1], x[0] * fade[0]);
        // What is below the lowest pitch goes.
        let [a, b, c, d]: [f32; 4] = s.floats(G + 0x4c);
        let slow = fma(a, c, d);
        let x = x - b * c - slow;
        s.put(G + 0x58, slow);
        s.put(G + 0x54, fma(a, x, c));
        let gain = fma(s.f(0x88), s.f(0x80) - s.f(0x84), s.f(0x84));
        s.put(0x84, gain);
        let x = (x * (gain * 65536.0)).to_le_bytes();
        out[8 * done..8 * done + 4].copy_from_slice(&x);
        out[8 * done + 4..8 * done + 8].copy_from_slice(&x);
        done += 1;
    }
    if done == 0 {
        return None;
    }
    s.store(ram);
    ram.store_some(cpu.r[11], &out[..8 * done]);
    cpu.r[11] = cpu.r[11].wrapping_add(8 * done as u32);
    cpu.r[12] -= done as u32;
    let pc = if cpu.r[12] == 0 { 0x8950_d440 } else { cpu.pc };
    Some(Done { pc, steps: 170 * done as u64 })
}

/// One of the bands that a VariPhrase sample is kept in, two output samples a frame. `r8` the oscillator, `r9` the
/// band, `r10` the sample's time at each frame, `r11` the output, `r12` the frames that are left.
///
/// `TOP` is the highest band, kept at the sample's full rate, which has a straight line between two samples and no filter. The others have six
/// weights for each place in between, and one filter.
#[inline(always)]
fn read_band<const TOP: bool>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let top = TOP;
    const FRAMES: usize = 16;
    let frames = cpu.r[12] as usize;
    if frames == 0 || frames > FRAMES {
        return None;
    }
    let head: [u8; 1] = ram.load(cpu.r[8])?;
    let stereo = head[0] & 0x40 != 0;
    let channels = if stereo { 2 } else { 1 };
    let speed = Part::<4>::load(ram, cpu.r[8].wrapping_add(0x30))?.i(0);
    let mut s = Part::<0x4c>::load(ram, cpu.r[9])?;
    let level = s.f(0x40);
    if 0.0 > level {
        // It plays backwards.
        return None;
    }
    let dull = if top { 0.0 } else { Part::<4>::load(ram, cpu.r[8].wrapping_add(0x94))?.f(0) };
    let base = s.i(0).cast_unsigned();
    let (far, feed) = if top { (0x15, 0x13) } else { (s.h(0xe), s.h(0xc)) };
    let step = shad(speed, -far) as i16;
    let every = if top { 4 } else { s.i(8).cast_unsigned() << 2 };
    let width = 2 * channels;
    let mut out = [[0u8; FRAMES * 8]; 2];
    let mut done = 0;
    while done < frames {
        let time = Part::<4>::load(ram, cpu.r[10].wrapping_add(every.wrapping_mul(done as u32)))?.i(0);
        let sum = s.i(0x38).wrapping_add(speed >> 1);
        let from = s.i(0x34);
        let next = from.wrapping_add(shad(sum, -feed));
        if time >= s.i(0x18) || next >= s.i(0x2c) {
            break;
        }
        let from = if top { from } else { shad(from, -s.i(4)) };
        let mut y = [[0f32; 2]; 2];
        for (n, at) in [from, from.wrapping_add(i32::from(step))].into_iter().enumerate() {
            let x = |b: &[u8], i: usize| f32::from(i16::from_le_bytes([b[2 * i], b[2 * i + 1]]));
            if top {
                let part = (at & 15) as f32 * 0.0625;
                let at = base.wrapping_add((at >> 4).wrapping_mul(width as i32).cast_unsigned());
                if stereo {
                    let b: [u8; 8] = ram.load(at)?;
                    for c in 0..2 {
                        y[c][n] = fma(part, x(&b, 2 + c) - x(&b, c), x(&b, c)) * level;
                    }
                } else {
                    let b: [u8; 4] = ram.load(at)?;
                    y[0][n] = fma(part, x(&b, 1) - x(&b, 0), x(&b, 0)) * level;
                }
            } else {
                let tap = Part::<24>::load(ram, TAPS + (at & 63).cast_unsigned() * 24)?.floats::<6>(0);
                let at = base.wrapping_add((at >> 6).wrapping_mul(width as i32).cast_unsigned());
                let mut v = [0f32; 2];
                if stereo {
                    let b: [u8; 24] = ram.load(at)?;
                    for c in 0..2 {
                        v[c] = (1..6).fold(x(&b, c) * tap[0], |v, i| fma(tap[i], x(&b, 2 * i + c), v));
                    }
                } else {
                    let b: [u8; 12] = ram.load(at)?;
                    v[0] = (1..6).fold(x(&b, 0) * tap[0], |v, i| fma(tap[i], x(&b, i), v));
                }
                for c in 0..channels {
                    let old = s.f(0x44 + 4 * c);
                    let new = (v[c] * level - old) * dull + old;
                    s.put(0x44 + 4 * c, new);
                    y[c][n] = new;
                }
            }
        }
        for c in 0..channels {
            for n in 0..2 {
                out[c][8 * done + 4 * n..][..4].copy_from_slice(&y[c][n].to_le_bytes());
            }
        }
        s.set(0x34, next);
        s.set(0x38, sum & s.i(0x3c));
        done += 1;
    }
    if done == 0 {
        return None;
    }
    s.store(ram);
    ram.store(cpu.r[8].wrapping_add(0xa), &step.to_le_bytes());
    for c in 0..channels {
        ram.store_some(cpu.r[11].wrapping_add(RIGHT * c as u32), &out[c][..8 * done]);
    }
    cpu.r[10] = cpu.r[10].wrapping_add(every.wrapping_mul(done as u32));
    cpu.r[11] = cpu.r[11].wrapping_add(8 * done as u32);
    cpu.r[12] -= done as u32;
    let steps = if top { 85 } else { 155 } * done as u64;
    // The band is not at its end if a frame needs more; the loop goes on with that one.
    let pc = if top { 0x8950_e7c6 } else { 0x8950_eab8 };
    Some(Done { pc, steps })
}

/// The bands from the one that the CPU is in down to the lowest.
fn bands<const TOP: bool>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    // Where the OS goes on after each band, as its calls have it on the stack.
    const AFTER: [u32; 6] = [0x8950_e706, 0x8950_e720, 0x8950_e724, 0x8950_e728, 0x8950_e72c, 0x8950_e746];
    const FRAMES: [u32; 6] = [16, 8, 4, 2, 1, 1];
    let back = Part::<4>::load(ram, cpu.r[15])?.i(0).cast_unsigned();
    let mut band = AFTER.iter().position(|a| *a == back)?;
    if (band == 0) != TOP {
        return None;
    }
    // The first one: nothing is done yet, so the OS may do it instead.
    let mut done = if TOP { read_band::<true>(cpu, ram)? } else { read_band::<false>(cpu, ram)? };
    while cpu.r[12] == 0 {
        if band == 5 {
            cpu.r[15] = cpu.r[15].wrapping_add(4);
            done.pc = AFTER[5];
            break;
        }
        // How dull a band is, which the lowest has for itself.
        if band == 0 || band == 4 {
            let at = cpu.r[8].wrapping_add(0x98);
            let share = f32::from_bits(if band == 0 { 0x3f73_3333 } else { 0x3f40_0000 });
            let open = Part::<4>::load(ram, at)?.f(0) * share;
            ram.store(at - 4, &(if open > 1.0 { 1.0 } else { open }).to_le_bytes());
        }
        band += 1;
        cpu.r[12] = FRAMES[band];
        cpu.r[10] = cpu.r[10].wrapping_sub(0x40);
        cpu.r[9] = cpu.r[9].wrapping_add(0x88);
        // The call's place on the stack.
        ram.store(cpu.r[15], &AFTER[band].to_le_bytes());
        done.pc = 0x8950_eab8;
        done.steps += 20;
        match read_band::<false>(cpu, ram) {
            Some(more) => done.steps += more.steps,
            None => break,
        }
    }
    Some(done)
}

/// Joins the bands of a VariPhrase sample, from the lowest up: each stage makes twice the samples and adds the
/// next band. Then the gain on its way to its target. `r8` the oscillator, `r11` the output.
///
/// The samples of a stereo oscillator have it done by the OS.
fn join_bands(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let table = Part::<0x28>::load(ram, 0x8950_c7a0)?;
    let osc = cpu.r[8];
    let mut s = Part::<CHANNEL>::load(ram, osc.wrapping_add(JOINED))?;
    let back: [f32; 4] = table.floats(0);
    let [outer, middle, inner]: [f32; 3] = table.floats(0x10);
    for i in 0..2 {
        s.put(0xf0 + 4 * i, s.f(0xf0 + 4 * i) + s.f(0xf8 + 4 * i));
    }
    // The input, the output (which the next band is in), the past of the filter, the samples in.
    for (input, output, past, n) in [(0xf0, 0xe0, 0x1b8, 2), (0xe0, 0xc0, 0x1a0, 4), (0xc0, 0x80, 0x188, 8)] {
        let mut h: [f32; 4] = s.floats(past);
        for i in 0..n {
            let x = s.f(input + 4 * i);
            for k in 0..2 {
                let new = dot(back, h) + x;
                let y = fma(h[0] + h[2], middle, new * outer);
                let y = fma(h[3], outer, fma(h[1], inner, y));
                let at = output + 8 * i + 4 * k;
                s.put(at, y + s.f(at));
                h = [new, h[0], h[1], h[2]];
            }
        }
        s.put_all(past, &h);
        // Below it, the OS leaves the two newest once more.
        s.put_all(past - 8, &h[..2]);
    }
    let end: [f32; 3] = table.floats(0x1c);
    last_stage(&mut s, end);
    let scale = Part::<4>::load(ram, 0x8950_c7c8)?.f(0);
    let [target, mut gain, rate]: [f32; 3] = Part::<12>::load(ram, osc.wrapping_add(0x80))?.floats(0);
    let rate = rate + rate;
    let mut out = Part::<{ STEP * 8 }> { at: cpu.r[11], bytes: [0; STEP * 8] };
    for i in 0..STEP / 2 {
        gain = fma(target - gain, rate, gain);
        let by = scale * gain;
        for k in 0..2 {
            let x = s.f(8 * i + 4 * k) * by;
            out.put_all(16 * i + 8 * k, &[x, x]);
        }
    }
    s.store(ram);
    ram.store(osc.wrapping_add(0x84), &gain.to_le_bytes());
    out.store(ram);
    cpu.r[9] = s.at;
    cpu.r[11] = out.at.wrapping_add(out.bytes.len() as u32);
    cpu.r[12] = 0;
    Some(Done { pc: 0x8950_c626, steps: 1135 + 320 })
}

/// Where the bands of the first channel meet.
const JOINED: u32 = 0x418;
/// The bands of one channel, and the past of their filters.
const CHANNEL: usize = RIGHT as usize;

fn last_stage(s: &mut Part<CHANNEL>, end: [f32; 3]) {
    let mut ring = 0x128;
    for i in 0..16 {
        let at = 8 * i;
        let old = s.f(at + 4);
        let p: [f32; 6] = s.floats(ring);
        let sum = dot([end[0], end[1], end[2], 1.0], [p[2], p[1], p[0], old]);
        s.put(at, s.f(at) + p[2]);
        let sum = dot([end[0], end[1], end[2], 1.0], [p[3], p[4], p[5], sum]);
        s.put(at + 4, sum);
        let new = s.f(0x80 + 4 * i);
        s.put(ring + 0x18, new);
        s.put(ring + 0x18 - 0x40, new);
        ring += 4;
    }
}

/// What [`check`] found.
#[derive(Clone, Debug)]
pub struct Checked {
    /// The routine's place.
    pub pc: u32,
    /// The steps the OS's own code took.
    pub steps: u64,
    /// Where memory differs: address, the OS's byte, the routine's.
    pub wrong: Vec<(u32, u8, u8)>,
    /// The CPU came to the place the routine named, with the same r8 to r15 (and r0, where it is a result).
    pub arrived: bool,
}

/// What a routine would write.
struct Dry<'a> {
    board: &'a mut Board,
    bytes: std::collections::BTreeMap<u32, u8>,
}

impl Ram for Dry<'_> {
    fn load<const N: usize>(&mut self, at: u32) -> Option<[u8; N]> {
        let mut out: [u8; N] = self.board.load(at)?;
        let from = at & PHYS;
        for (at, new) in self.bytes.range(from..from + N as u32) {
            out[(at - from) as usize] = *new;
        }
        Some(out)
    }
    fn store<const N: usize>(&mut self, at: u32, bytes: &[u8; N]) {
        self.store_some(at, bytes);
    }
    fn store_some(&mut self, at: u32, bytes: &[u8]) {
        self.bytes.extend((at & PHYS..).zip(bytes.iter().copied()));
    }
}

/// The board, with a note of what was in each byte that the CPU writes.
struct Noted<'a> {
    board: &'a mut Board,
    old: std::collections::BTreeMap<u32, u8>,
}

impl Noted<'_> {
    fn note(&mut self, at: u32, len: u32) {
        for a in at..at + len {
            let old = self.board.read8(a);
            self.old.entry(a & PHYS).or_insert(old);
        }
    }
}

impl Bus for Noted<'_> {
    fn read8(&mut self, addr: u32) -> u8 {
        self.board.read8(addr)
    }
    fn read16(&mut self, addr: u32) -> u16 {
        self.board.read16(addr)
    }
    fn read32(&mut self, addr: u32) -> u32 {
        self.board.read32(addr)
    }
    fn write8(&mut self, addr: u32, value: u8) {
        self.note(addr, 1);
        self.board.write8(addr, value);
    }
    fn write16(&mut self, addr: u32, value: u16) {
        self.note(addr, 2);
        self.board.write16(addr, value);
    }
    fn write32(&mut self, addr: u32, value: u32) {
        self.note(addr, 4);
        self.board.write32(addr, value);
    }
    fn pending_interrupt(&mut self) -> Option<(u8, u32)> {
        None
    }
}

/// If the CPU is where a routine would take over, see what it would do, then let the OS's own code do it, one
/// instruction after the other, and compare. For tests: the clock stands still.
pub(crate) fn check(cpu: &mut Cpu, board: &mut Board) -> Option<Checked> {
    let pc = cpu.pc;
    let mut known = Known::default();
    let mut end = cpu.clone();
    let mut dry = Dry { board, bytes: std::collections::BTreeMap::new() };
    known.run(&mut end, &mut dry)?;
    let bytes = dry.bytes;
    let stack = cpu.r[15] & PHYS;
    let mut noted = Noted { board, old: std::collections::BTreeMap::new() };
    let mut steps = 0;
    let there = |cpu: &Cpu| cpu.pc == end.pc && cpu.r[8..] == end.r[8..];
    while steps == 0 || !there(cpu) && steps < 100_000 {
        cpu.step(&mut noted);
        steps += 1;
    }
    let old = noted.old;
    let mut wrong = Vec::new();
    for (&at, &new) in &bytes {
        let real = board.read8(at);
        if real != new {
            wrong.push((at, real, new));
        }
    }
    for (&at, &old) in &old {
        let real = board.read8(at);
        // What is below the stack pointer is dead.
        if !bytes.contains_key(&at) && real != old && !(stack - 0x1000..stack).contains(&at) {
            wrong.push((at, real, old));
        }
    }
    let arrived = there(cpu) && (pc != 0x8950_7520 || cpu.r[0] == end.r[0]);
    Some(Checked { pc, steps, wrong, arrived })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_shift_is_as_the_cpu_has_it() {
        assert_eq!(shad(-5, 2), -20);
        assert_eq!(shad(-5, -1), -3);
        assert_eq!(shad(-5, -32), -1);
        assert_eq!(shad(5, -32), 0);
        assert_eq!(shad(0x4000_0000, -30), 1);
    }

    #[test]
    fn a_product_and_a_sum_are_rounded_once() {
        let x = 1.0 + f32::EPSILON;
        assert_eq!(fma(x, x, -1.0), 2.0 * f32::EPSILON + f32::EPSILON * f32::EPSILON);
    }

    #[test]
    fn nothing_is_done_without_the_code_it_stands_for() {
        let mut m = crate::Machine::new(vec![0; 1 << 20], crate::Model::VSynthXt, None);
        for pc in PCS {
            m.cpu.pc = pc;
            let before = m.cpu.clone();
            assert!(Known::default().run(&mut m.cpu, &mut m.board).is_none());
            assert_eq!(m.cpu.r, before.r);
        }
    }
}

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
    fn load_some(&mut self, at: u32, bytes: &mut [u8]) -> Option<()>;
    /// `look` at `SPAN` bytes at most from `at`, with the weights of [`TAPS`].
    #[inline(always)]
    fn look<R>(&mut self, at: u32, len: usize, look: impl FnOnce(&[u8], &[u8]) -> R) -> Option<R> {
        let (mut bytes, mut taps) = ([0; SPAN], [0; 0x600]);
        self.load_some(at, &mut bytes[..len])?;
        self.load_some(TAPS, &mut taps)?;
        Some(look(&bytes[..len], &taps))
    }
    /// At most a page.
    fn store<const N: usize>(&mut self, at: u32, bytes: &[u8; N]);
    fn store_some(&mut self, at: u32, bytes: &[u8]);
    /// Up to 64 of them.
    #[inline(always)]
    fn store_floats(&mut self, at: u32, floats: &[f32]) {
        let mut bytes = [0; 256];
        for (b, f) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(floats) {
            *b = f.to_le_bytes();
        }
        self.store_some(at, &bytes[..4 * floats.len()]);
    }
}

impl Ram for Board {
    #[inline(always)]
    fn load<const N: usize>(&mut self, at: u32) -> Option<[u8; N]> {
        self.ram_slice(at & PHYS, N)?.first_chunk().copied()
    }
    #[inline(always)]
    fn load_some(&mut self, at: u32, bytes: &mut [u8]) -> Option<()> {
        bytes.copy_from_slice(self.ram_slice(at & PHYS, bytes.len())?);
        Some(())
    }
    #[inline(always)]
    fn look<R>(&mut self, at: u32, len: usize, look: impl FnOnce(&[u8], &[u8]) -> R) -> Option<R> {
        Some(look(self.ram_slice(at & PHYS, len)?, self.ram_slice(TAPS & PHYS, 0x600)?))
    }
    #[inline(always)]
    fn store<const N: usize>(&mut self, at: u32, bytes: &[u8; N]) {
        self.put_few(at & PHYS, bytes);
    }
    #[inline(always)]
    fn store_some(&mut self, at: u32, bytes: &[u8]) {
        self.put(at & PHYS, bytes);
    }
    #[inline(always)]
    fn store_floats(&mut self, at: u32, floats: &[f32]) {
        self.put_floats(at & PHYS, floats);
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
/// The most bytes of samples that a band reads in one go; more frames go in another.
const SPAN: usize = 1024;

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

/// The same backwards: the end of a frame of the lower bands, and the feed.
const BACK: [(u32, u32, u64); 2] = [
    (0x8950_eb28, 0x32, 0x44fe_78df_cb84_63fe),
    (0x8950_f4c0, 0x28, 0x092f_28ec_cdc8_5d68),
];

/// What calls the loops of the bands one after the other.
const GLUE: [(u32, u32, u64); 3] =
    [(0x8950_e700, 0x4c, 0x61d9_3e5b_04c5_77e7), (0x8950_e758, 0x8, 0x09c6_2b37_7e9e_bf51), (0x8950_ea90, 0x8, 0xe0a6_aff4_c08d_cd40)];
const BANDS: [(u32, u32, u64); 3] = [
    (0x8950_eab0, 0x78, 0xb8c8_0f70_6d6b_e123),
    (0x8950_eb60, 0x2a0, 0x6fe5_52e4_aa01_5a5b),
    (TAPS, 0x600, 0x59bb_9c54_9be5_6711),
];

const ROUTINES: [Entry; 10] = [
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
        code: &[
            (0x8950_cdbe, 0x692, 0x038f_def3_4c9d_1fc5),
            (0x8950_d460, 0x38, 0x12e0_fcd7_ea4a_1a0d),
            (0x8950_d4c0, 0xbe, 0xa00e_b3ee_0f77_b297),
            (0x8950_d5a0, 0x14c, 0xd149_696e_d45d_8d50),
            (0x8950_d6f0, 0x58, 0x7557_9e2d_5610_4fee),
            (0x8950_d860, 0x1c, 0x5fd3_d0c7_df57_42f5),
        ],
    },
    Entry {
        pc: 0x8950_e7c6,
        code: &[
            GLUE[0],
            GLUE[1],
            GLUE[2],
            (0x8950_e7c0, 0x58, 0x0e76_dc61_8c9f_2aac),
            (0x8950_e820, 0x30, 0x4661_4e47_c0b3_6935),
            (0x8950_db38, 0x8, 0x79f7_c869_410b_1403),
            (0x8950_e980, 0x128, 0xa7d9_e1be_8676_fde9),
            BANDS[0],
            BANDS[1],
            BANDS[2],
            FEED,
            BACK[0],
            BACK[1],
        ],
    },
    Entry { pc: 0x8950_eab8, code: &[GLUE[0], GLUE[1], GLUE[2], BANDS[0], BANDS[1], BANDS[2], FEED, BACK[0], BACK[1]] },
    Entry { pc: 0x894f_e450, code: &[(0x894f_e450, 0x22e, 0xb7ae_a878_e48b_a2b0)] },
    Entry {
        pc: 0x8950_dbe0,
        code: &[
            (0x8950_dbe0, 0x66, 0x1544_88a6_6178_52fb),
            (0x8950_dc48, 0x5e, 0x55d9_6745_a6de_5884),
            (0x8950_dcb0, 0xdc, 0x9f0a_db3b_a1fd_ea20),
            (0x8950_ddcc, 0x404, 0x1f7b_8a54_bf66_7fa1),
        ],
    },
    Entry {
        pc: 0x8950_0e60,
        code: &[(0x8950_0e60, 0xe8, 0xde24_62e2_59ee_3e7a), (0x8950_0f90, 0x2c, 0x171d_d92f_a196_998c)],
    },
    Entry { pc: 0x894f_e9c0, code: &[(0x894f_e9c0, 0x212, 0x9052_2af9_e922_0f3f)] },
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
        6 => limiter(cpu, ram),
        7 => partials(cpu, ram),
        8 => comb(cpu, ram),
        9 => lofi(cpu, ram),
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
    /// Set 16 bits, the low ones of `v`.
    #[inline(always)]
    fn set_h(&mut self, o: usize, v: i32) {
        self.bytes[o..o + 2].copy_from_slice(&(v as i16).to_le_bytes());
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

/// One band of the VariPhrase player that has no pieces: six sines a channel, whose frequencies and levels the
/// sample holds, 64 places between two of its rows. Two values come out for each position. `r8` the oscillator, `r9`
/// the band before this one, `r10` the positions of that one, `r11` where the values go, `r12` how many positions,
/// `r13` the six middle frequencies.
fn partials(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const N: usize = 6;
    /// Bytes from the values of the left channel to those of the right one.
    const RIGHT: u32 = 0x1c8;
    let n = cpu.r[12] as usize;
    if n == 0 || n > 8 {
        return None;
    }
    let osc = Part::<0x38>::load(ram, cpu.r[8])?;
    let at = cpu.r[9].wrapping_add(0x88);
    let mut s = Part::<0x88>::load(ram, at)?;
    let middle = Part::<{ 4 * N }>::load(ram, cpu.r[13])?;
    let wave = Part::<0x400>::load(ram, 0x8950_ddd0)?;
    let channels = 1 + usize::from(osc.bytes[0] & 0x40 != 0);
    let (speed, on) = (i64::from(osc.i(0x30)), osc.i(0x34) >= 0);
    let (rows, less) = (s.i(0).cast_unsigned(), s.i(4) & 31);
    let mut from = cpu.r[10].wrapping_sub(0x40);
    // Where a channel's cells are, and its phases.
    let places = [(0x10, 0x40), (0x4c, 0x7c)];
    let mut out = [[0u8; 64]; 2];
    let mut fresh = 0;
    for k in 0..n {
        let place = Part::<4>::load(ram, from)?.i(0).cast_unsigned() >> less;
        let part = (place & 63) as f32 * (1.0 / 64.0);
        let row = (place >> 6).cast_signed();
        if row != s.i(0xc) {
            // A cell holds a value and the way to the next row's.
            s.set(0xc, row);
            fresh += 1;
            let size = 4 * N as u32 * channels as u32;
            let row = rows.wrapping_add(row.cast_unsigned().wrapping_mul(size)).wrapping_add(if on { size } else { 0 });
            let mut new = [0u8; 8 * N];
            ram.load_some(row, &mut new[..size as usize])?;
            for c in 0..channels {
                for i in 0..2 * N {
                    let b = 2 * (channels * i + c);
                    let new = u32::from(u16::from_le_bytes([new[b], new[b + 1]]));
                    let cell = s.i(places[c].0 + 4 * i).cast_unsigned();
                    let old = cell >> 16;
                    let (value, way) = if on {
                        let value = (cell & 0xffff).wrapping_add(old);
                        (value, new.wrapping_sub(value))
                    } else {
                        (new, old.wrapping_sub(new))
                    };
                    s.set(places[c].0 + 4 * i, (value << 16 | way & 0xffff).cast_signed());
                }
            }
        }
        for c in 0..channels {
            let (cells, phases) = places[c];
            let mut sum = [0f32; 2];
            for i in 0..N {
                let way = s.h(cells + 8 * i);
                let step = (i64::from(way.wrapping_add(middle.i(4 * i))) * speed >> 32) as i32;
                let first = s.h(phases + 2 * i).wrapping_add(step);
                let second = first.wrapping_add(step);
                s.bytes[phases + 2 * i..phases + 2 * i + 2].copy_from_slice(&(second as u16).to_le_bytes());
                let level = s.i(cells + 8 * i + 4);
                let level = fma(f32::from(level as i16), part, (level >> 16) as f32);
                sum[0] = fma(wave.f(4 * (first as u16 >> 8) as usize), level, sum[0]);
                sum[1] = fma(wave.f(4 * (second as u16 >> 8) as usize), level, sum[1]);
            }
            for (j, v) in sum.iter().enumerate() {
                out[c][8 * k + 4 * j..8 * k + 4 * j + 4].copy_from_slice(&v.to_le_bytes());
            }
        }
        from = from.wrapping_add(s.i(8).cast_unsigned() << 2);
    }
    s.store(ram);
    ram.store_some(cpu.r[11], &out[0][..8 * n]);
    if channels == 2 {
        ram.store_some(cpu.r[11].wrapping_add(RIGHT), &out[1][..8 * n]);
    }
    cpu.r[9] = at;
    cpu.r[10] = from;
    cpu.r[11] = cpu.r[11].wrapping_add(8 * n as u32);
    cpu.r[12] = 0;
    Some(Done { pc: cpu.pr, steps: (10 + n * (30 + 215 * channels) + fresh * (20 + 160 * channels)) as u64 })
}

/// A comb that is tuned: a delay line with two filters in its way, and one beside it, for one channel, on both sides,
/// in place. This is the loop over the frames; the registers hold the state. Delays shorter than the frames of a
/// step stay with the OS's code.
fn comb(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[13] as usize != STEP {
        return None;
    }
    let bank = (cpu.fpscr >> 21 & 1) as usize;
    let size = usize::try_from(cpu.r[12].cast_signed()).ok()?;
    let last = usize::try_from(cpu.r[6].cast_signed()).ok()?;
    let delays = [cpu.r[2] as usize, cpu.r[3] as usize];
    if size < STEP || last >= size || delays.iter().any(|d| *d < STEP || *d > size) {
        return None;
    }
    let mut own = Part::<0x1c>::load(ram, cpu.r[1].wrapping_add(0x34))?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let fade = Part::<4>::load(ram, cpu.r[11])?.f(0);
    let first = if last + 1 >= size { 0 } else { last + 1 };
    // Each line, `STEP` samples from a place on, round its end.
    let lines = [cpu.r[14], cpu.r[9]];
    let mut old = [[[0u8; 4 * STEP]; 2]; 2];
    for (line, old) in lines.iter().zip(&mut old) {
        for (d, old) in delays.iter().zip(old) {
            let from = if first >= *d { first - d } else { first + size - d };
            let (a, b) = old.split_at_mut(4 * STEP.min(size - from));
            ram.load_some(line.wrapping_add(4 * from as u32), a)?;
            if !b.is_empty() {
                ram.load_some(*line, b)?;
            }
        }
    }
    let at = |b: &[u8; 4 * STEP], n: usize| f32::from_le_bytes([b[4 * n], b[4 * n + 1], b[4 * n + 2], b[4 * n + 3]]);
    let fr = &mut cpu.fr[bank];
    let mut f: [f32; 16] = fr.map(f32::from_bits);
    let (low, back, goal, glide) = (1.0 - f[7], 1.0 - f[8], f[14], f[15]);
    let (rise, slow) = (own.f(8), own.f(4));
    let mut level = own.f(0);
    let mut now = 0;
    let mut new = [[0u8; 4 * STEP]; 2];
    for n in 0..STEP {
        if n % 4 == 0 {
            f[4] += rise;
            f[9] = fma(glide, goal - f[9], f[9]);
        }
        let x = frames.f(8 * n) - level;
        level += x * slow;
        let keep = 1.0 - f[5];
        // Both lines: from one delay to the other, a filter that leaves the level alone, and one that dulls.
        let a = at(&old[0][1], n) * f[5] + at(&old[0][now], n) * keep - back * f[13];
        f[12] = f[12] * low + (back * a + f[13]) * f[7];
        f[13] = a;
        let b = at(&old[1][1], n) * f[5] + at(&old[1][now], n) * keep - back * f[11];
        f[10] = f[10] * low + (back * b + f[11]) * f[7];
        f[11] = b;
        let y = f[12] + f[10] * f[4];
        let z = (f[10] * f[6] + (x - y)) * f[4] + f[10];
        new[0][4 * n..4 * n + 4].copy_from_slice(&y.to_le_bytes());
        new[1][4 * n..4 * n + 4].copy_from_slice(&z.to_le_bytes());
        frames.put(8 * n, y * f[9]);
        frames.put(8 * n + 4, y * f[9]);
        f[5] += fade;
        if f[5] > 1.0 {
            f[5] = 1.0;
            own.bytes.copy_within(0x18.., 0x14);
            now = 1;
        }
    }
    own.put(0, level);
    *fr = f.map(f32::to_bits);
    for (line, new) in lines.iter().zip(&new) {
        let (a, b) = new.split_at(4 * STEP.min(size - first));
        ram.store_some(line.wrapping_add(4 * first as u32), a);
        if !b.is_empty() {
            ram.store_some(*line, b);
        }
    }
    own.store(ram);
    frames.store(ram);
    cpu.r[6] = ((last + STEP) % size) as u32;
    if now == 1 {
        cpu.r[2] = cpu.r[3];
    }
    cpu.r[13] = 0;
    Some(Done { pc: 0x8950_0f48, steps: 3330 })
}

/// One channel through a limiter that sees ten samples ahead, on both sides, in place. The OS has another for two
/// channels (894fe67e), which no patch that was tried uses.
/// `r4` the state, `r5` its targets, `r7` the frames.
fn limiter(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    /// Samples from what it sees to what it gives.
    const AHEAD: usize = 10;
    let fixed = Part::<12>::load(ram, 0x894f_e4e0)?;
    let mut s = Part::<0xd8>::load(ram, cpu.r[4])?;
    let targets = Part::<0x18>::load(ram, cpu.r[5])?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let (size, smooth, glide) = (usize::try_from(fixed.h(0)).ok()?, fixed.f(4), fixed.f(8));
    let last = usize::try_from(s.i(4)).ok()?;
    if size < AHEAD + STEP || last >= size {
        return None;
    }
    // Each value on its way to its target.
    let [fall, rise, knee, level] = [(0xd0, 0xc), (0xd4, 0x10), (0xcc, 0x8), (0xa0, 0x14)].map(|(at, to)| {
        let v = fma(glide, targets.f(to) - s.f(at), s.f(at));
        s.put(at, v);
        v
    });
    let above = s.f(0x8c);
    let rest = 1.0 - above;
    // The first sample goes to `first`; the samples given start ten before.
    let first = if last + 1 >= size { 0 } else { last + 1 };
    let from = if first >= AHEAD { first - AHEAD } else { first + size - AHEAD };
    let ring = s.i(8).cast_unsigned();
    let place = |at: usize| ring.wrapping_add(4 * at as u32);
    // The ring's samples before these, and these.
    let mut line = [0u8; 4 * (AHEAD + STEP)];
    let (old, new) = line.split_at_mut(4 * AHEAD);
    let whole = AHEAD.min(size - from);
    ram.load_some(place(from), &mut old[..4 * whole])?;
    if whole < AHEAD {
        ram.load_some(place(0), &mut old[4 * whole..])?;
    }
    for (n, new) in new.chunks_exact_mut(4).enumerate() {
        new.copy_from_slice(&frames.bytes[8 * n..][..4]);
    }
    let whole = STEP.min(size - first);
    ram.store_some(place(first), &new[..4 * whole]);
    if whole < STEP {
        ram.store_some(place(0), &new[4 * whole..]);
    }
    let at = |n: usize| f32::from_le_bytes(line[4 * n..4 * n + 4].try_into().expect("four bytes"));
    let (mut gain, mut soft) = (s.f(0x90), s.f(0x94));
    for n in 0..STEP {
        let loud = at(AHEAD + n).abs();
        let allowed = if loud > knee { fma(rest, knee, loud * above) } else { loud };
        let given = loud * gain;
        let by = if allowed > given { rise } else { fall };
        gain = fma(allowed - given, by, gain);
        soft = fma(gain - soft, smooth, soft);
        let v = at(n) * soft * level;
        frames.put(8 * n, v);
        frames.put(8 * n + 4, v);
    }
    s.put(0x90, gain);
    s.put(0x94, soft);
    s.set(4, ((last + STEP) % size) as i32);
    s.store(ram);
    frames.store(ram);
    Some(Done { pc: cpu.pr, steps: 1363 })
}

/// One channel made coarse, on both sides, in place: through a filter, kept for some samples, in few steps, through
/// a second filter, and mixed with what came in. `r4` the state, `r7` the frames.
fn lofi(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const UNIT: f32 = 1.0 / 32768.0;
    let mut s = Part::<0xcc>::load(ram, cpu.r[4])?;
    let mut frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let keep = i32::from(s.bytes[1].cast_signed());
    let [mut open, mut wet]: [f32; 2] = s.floats(0xbc);
    let steps = [(s.f(0xa4) - open) * s.f(0xc4), (s.f(0xa8) - wet) * s.f(0xc8)];
    let [first, coarse, fine]: [f32; 3] = s.floats(0x94);
    let [mut b1, mut l1, mut b2, mut l2, mut b3, mut l3]: [f32; 6] = s.floats(0x1c);
    let mut kept = 0.0;
    for n in 0..STEP {
        // The OS's loop does four samples at once, and all four have the number of the first.
        if n % 4 == 0 {
            open += steps[0];
            wet += steps[1];
        }
        let x = frames.f(8 * n);
        l1 = fma(first, b1, l1);
        b1 = fma(first, x - l1 - b1, b1);
        l2 = fma(first, b2, l2);
        b2 = fma(first, l1 - l2 - b2, b2);
        if keep & (n as i32 & !3) == 0 {
            kept = l2;
        }
        let step = whole(kept * fine * UNIT) as f32;
        l3 = fma(open, b3, l3);
        b3 = fma(open, step * coarse * 32768.0 - l3 - b3, b3);
        let y = fma(wet, l3, (1.0 - wet) * x);
        frames.put(8 * n, y);
        frames.put(8 * n + 4, y);
    }
    s.put_all(0xbc, &[open, wet]);
    s.put_all(0x1c, &[b1, l1, b2, l2, b3, l3]);
    s.store(ram);
    frames.store(ram);
    Some(Done { pc: cpu.pr, steps: 1389 })
}

/// A number without its fraction as FTRC has it.
#[inline(always)]
fn whole(x: f32) -> i32 {
    if x.is_nan() { i32::MIN } else { x as i32 }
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

/// What [`two_grains`] works on: the oscillator with its parts after it.
type Solo = Part<{ GRAINS + 0x64 }>;

/// Offset of the two grains in the oscillator.
const GRAINS: usize = PCM as usize + 0x3c;

/// A piece goes on for ever.
const HELD: i32 = 0x7e00;

/// The next piece of the sample (of a voice: one of its periods), forwards: its length, and how many periods it has.
/// Returns how often it is played.
fn next_piece(s: &mut Solo, ram: &mut impl Ram) -> Option<i32> {
    const P: usize = PCM as usize;
    let mut at = s.i(P + 0x1c).cast_unsigned();
    let (len, kind) = lengths(ram, &mut at)?;
    let from = s.i(P + 0x24);
    let to = from.wrapping_add(len);
    s.set(P + 0x1c, at.cast_signed());
    s.set_h(P + 0xa, kind);
    s.set(P + 0x2c, len);
    s.set(P + 0x20, from);
    s.set(P + 0x24, to);
    if to > s.i(0x1c) {
        s.set_h(P + 8, HELD);
        s.set(P + 0x30, len);
        return Some(HELD);
    }
    let times = (kind & 0x1f8) << 6;
    s.set_h(P + 8, times);
    if s.bytes[3] & 0x80 != 0 {
        s.set(P + 0x30, lengths(ram, &mut at)?.0);
    }
    Some(times)
}

/// A length from the list at `at`, which goes on while an entry is full, and the kind of its last entry.
fn lengths(ram: &mut impl Ram, at: &mut u32) -> Option<(i32, i32)> {
    let mut sum = 0i32;
    for _ in 0..64 {
        let b: [u8; 4] = ram.load(*at)?;
        let len = i32::from(u16::from_le_bytes([b[0], b[1]]));
        *at = at.wrapping_add(4);
        sum += len;
        if len != 0xffff {
            return Some((sum, i32::from(i16::from_le_bytes([b[2], b[3]]))));
        }
    }
    None
}

/// The piece before, as [`next_piece`].
fn last_piece(s: &mut Solo, ram: &mut impl Ram) -> Option<i32> {
    const P: usize = PCM as usize;
    let mut at = s.i(P + 0x1c).cast_unsigned();
    let mut entry = |at: u32| -> Option<(i32, i32)> {
        let b: [u8; 4] = ram.load(at)?;
        Some((i32::from(u16::from_le_bytes([b[0], b[1]])), i32::from(i16::from_le_bytes([b[2], b[3]]))))
    };
    let mut rest = 64;
    let (len, kind) = loop {
        let e = entry(at.wrapping_sub(8))?;
        at = at.wrapping_sub(4);
        rest -= 1;
        if e.0 != 0xffff {
            break e;
        }
        if rest == 0 {
            return None;
        }
    };
    s.set(P + 0x1c, at.cast_signed());
    let mut sum = len;
    let mut before = at.wrapping_sub(8);
    while entry(before)?.0 == 0xffff {
        sum += 0xffff;
        before = before.wrapping_sub(4);
        rest -= 1;
        if rest <= 0 {
            return None;
        }
    }
    let end = s.i(P + 0x20);
    let after = s.i(P + 0x2c);
    s.set(P + 0x2c, sum);
    s.set(P + 0x30, after);
    let from = end.wrapping_sub(sum);
    s.set(P + 0x24, if from < 0 { sum } else { end });
    s.set(P + 0x20, from.max(0));
    s.set_h(P + 0xa, kind);
    let times = (kind & 0x1f8) << 6;
    s.set_h(P + 8, times);
    Some(times)
}

/// Whether the piece is played once more, which takes from what it has.
fn once_more(s: &mut Solo) -> bool {
    const P: usize = PCM as usize;
    let left = s.h(P + 8);
    if left <= 0 {
        return false;
    }
    if left == HELD {
        return true;
    }
    let pitch = s.i(0x30) as f32 * 0.0625;
    let speed = s.i(0x34) as f32 * f32::from_bits(0x3300_0000);
    let line = if 1.0 > pitch { pitch * -2.0 + 3.0 } else { pitch * -0.5 + 1.5 };
    let line = if 0.0 > line { 0.0 } else { line };
    let speed = if 0.0 > speed { -speed } else { speed };
    let cost = (whole(line * speed * f32::from_bits(0x4e00_0000)).cast_unsigned() >> 16).cast_signed();
    let cost = if 0x800 > cost { (2 * cost - 0x800).max(0) } else { cost };
    if left < cost {
        return false;
    }
    s.set_h(P + 8, left - cost);
    true
}

/// Move the place in the piece for one frame, on to other pieces if it comes to its end. The frame's time is set.
fn place(s: &mut Solo, ram: &mut impl Ram, back: bool) -> Option<()> {
    const P: usize = PCM as usize;
    // The place after a jump from one end of the piece to the other.
    let wrap = |mut at: i32, edge: i32, mut by: i32, over: &dyn Fn(i32) -> bool| {
        at = at.wrapping_sub(edge);
        for _ in 0..64 {
            at = at.wrapping_add(by);
            by = by.wrapping_sub(edge);
            if !over(at) {
                return Some(at);
            }
        }
        None
    };
    let time = s.i(0x38);
    let step = s.i(0x30);
    let mut at = s.i(P + 0x28).wrapping_add(if back { step.wrapping_neg() } else { step });
    let (from, to) = (s.i(P + 0x20), s.i(P + 0x24));
    if back {
        if from > at {
            let low = if s.bytes[3] & 8 != 0 { 0 } else { s.i(0x18) };
            if time >= from && once_more(s) || low >= from {
                at = wrap(at, from, to, &|at| from >= at)?;
            } else {
                for n in 0.. {
                    if n == 64 {
                        return None;
                    }
                    if last_piece(s, ram)? <= 0 || s.i(P + 0x20) <= time {
                        break;
                    }
                    at = at.wrapping_add(s.i(P + 0x20)).wrapping_sub(s.i(P + 0x24));
                }
            }
        }
    } else if at >= to {
        if to > time && once_more(s) || to >= s.i(0x1c) {
            at = wrap(at, to, from, &|at| at >= to)?;
        } else {
            for n in 0.. {
                if n == 64 {
                    return None;
                }
                if next_piece(s, ram)? <= 0 || time < s.i(P + 0x24) {
                    break;
                }
                at = at.wrapping_add(s.i(P + 0x24)).wrapping_sub(s.i(P + 0x20));
            }
        }
    }
    s.set(P + 0x28, at);
    Some(())
}

/// How long the grains are from here on, how fast they are read, and how they fade: once for each grain.
fn grain_shape(s: &mut Solo) {
    const G: usize = GRAINS;
    const P: usize = PCM as usize;
    const LEAST: f32 = f32::from_bits(0x34ff_ffff);
    let at_least = |x: f32, least: f32| if least > x { least } else { x };
    let mut period = at_least(s.i(P + 0x2c) as f32, 160.0);
    let mut other = at_least(s.i(P + 0x30) as f32, 160.0);
    let mut mix = 0.0;
    if s.bytes[3] & 0x80 != 0 {
        // From this period to the next one by and by.
        let (time, from) = (s.i(0x38), s.i(P + 0x20));
        if time > s.i(P + 0x24) {
            mix = 1.0;
            period = other;
        } else if time > from {
            other -= period;
            mix = time.wrapping_sub(from) as f32 / period;
            period = fma(mix, other, period);
        }
    }
    s.put(G + 0x34, mix);
    let pitch = at_least(s.f(0x98), LEAST);
    let mut formant = at_least(s.f(0x74), LEAST);
    let mut rate = s.i(G) as f32 * pitch * f32::from_bits(0x3b80_0000);
    let kind = s.h(P + 0xa);
    let mut every;
    if kind & 4 != 0 && rate == 0.0 {
        every = f32::from_bits(0x44c8_745d) / pitch;
        rate = period / every;
    } else {
        if kind & 4 == 0 {
            if rate == 0.0 || kind & 1 == 0 {
                rate = 1.0;
            }
            if kind & 2 == 0 {
                formant = 1.0;
            }
            rate *= formant;
            formant = rate;
        }
        every = period / rate;
    }
    let most = f32::from_bits(0x48ff_ffe0);
    if every > most {
        every = most;
    }
    s.put(G + 0x28, formant);
    s.set(G + 4, whole(every * 256.0));
    let step = rate * 16.0;
    s.set(0x30, whole(if 16.0 > step { 16.0 } else { step }));
    let mut len = period / formant;
    let mut start = 0;
    if len > every {
        start = whole(period - formant * every);
        len = every;
    }
    s.set(G + 8, start);
    s.put(G + 0x40, 8.0 / len);
    if kind & 4 != 0 {
        let slow = 16.0 / every;
        s.put(G + 0x24, if slow > 0.5 { 0.5 } else { slow });
    }
}

/// A sample whose pitch and time go apart by two overlapping grains, one frame after the other. `r8` the
/// oscillator, `r9` and `r10` its parts, `r11` the output, `r12` the frames that are left. The OS does the frames in
/// which the sample comes to a mark, its end or a loop.
fn two_grains(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if ram.load::<1>(cpu.r[8])?[0] & 0x40 != 0 { grains::<2>(cpu, ram) } else { grains::<1>(cpu, ram) }
}

fn grains<const C: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const SIXTEENTH: f32 = 0.0625;
    const G: usize = GRAINS;
    const P: usize = PCM as usize;
    let osc = cpu.r[8];
    let frames = cpu.r[12] as usize;
    if frames == 0 || frames > STEP || cpu.r[9] != osc.wrapping_add(PCM) || cpu.r[10] != osc.wrapping_add(G as u32) {
        return None;
    }
    let mut s = Solo::load(ram, osc)?;
    let mut out = [0u8; STEP * 8];
    let mut done = 0;
    let speed = s.i(0x34) >> 1;
    let base = s.i(P).cast_unsigned();
    let end = s.i(G + 0x20);
    // Between two samples, for each channel.
    let read = |ram: &mut _, at: i32, part: f32| -> Option<[f32; C]> {
        let mut b = [0u8; 8];
        load_few(ram, base.wrapping_add((at * 2 * C as i32).cast_unsigned()), &mut b[..4 * C])?;
        let x = |i: usize| f32::from(i16::from_le_bytes([b[2 * i], b[2 * i + 1]]));
        Some(std::array::from_fn(|c| fma(part, x(C + c) - x(c), x(c))))
    };
    while done < frames {
        let low = s.i(0x3c).wrapping_add(speed);
        let time = s.i(0x38).wrapping_add(low >> 20);
        let back = if speed > 0 {
            if time >= s.i(0x1c) || time >= s.i(0x2c) || time >= s.i(P + 0x10) {
                break;
            }
            false
        } else if speed < 0 {
            let least = if s.bytes[3] & 8 != 0 { 0 } else { s.i(0x18) };
            if least >= time || s.i(0x2c) >= time || s.i(P + 0xc) > time {
                break;
            }
            true
        } else {
            // Time stands still: the place goes to where it is.
            let back = s.i(0x38) < s.i(P + 0x28);
            if !back && time >= s.i(P + 0x10) {
                break;
            }
            back
        };
        if speed != 0 {
            s.set(0x38, time);
            s.set(0x3c, low & 0xf_ffff);
        }
        place(&mut s, ram, back)?;
        let grain = s.i(G + 0xc).wrapping_add(0x1000);
        s.set(G + 0xc, grain);
        if grain >= s.i(G + 4) {
            let over = grain.wrapping_sub(s.i(G + 4));
            s.set(G + 0xc, over);
            if s.bytes[4] == 0 {
                grain_shape(&mut s);
                s.bytes[P + 4] ^= 1;
                let k = 4 * usize::from(s.bytes[P + 4] & 1);
                s.set(G + 0x10 + k, over);
                s.put(G + 0x44 + k, over as f32 * f32::from_bits(0x3980_0000) * s.f(G + 0x40));
                s.set(G + 0x18 + k, s.i(P + 0x20).wrapping_add(s.i(G + 8)));
                s.set(G + 0x2c + k, s.i(G + 0x28));
                s.set(G + 0x38 + k, s.i(G + 0x34));
                s.set(P + 0x34 + k, s.i(P + 0x2c));
            }
        }
        let mix = [s.f(G + 0x38), s.f(G + 0x3c)];
        let both = mix[0] + mix[1] > 0.0;
        let rise = s.f(G + 0x40);
        let mut fade = [0f32; 2];
        let mut x = [[0f32; C]; 2];
        for k in 0..2 {
            let at = s.f(G + 0x44 + 4 * k);
            let at = if at > 1.0 { 1.0 } else { at };
            fade[k] = (if 0.5 > at { at } else { -at + 1.0 }) * 2.0;
            s.put(G + 0x44 + 4 * k, at + rise);
            let from = s.i(G + 0x18 + 4 * k).cast_unsigned();
            let gone = s.i(G + 0x10 + 4 * k);
            s.set(G + 0x10 + 4 * k, gone.wrapping_add(0x1000));
            let way = gone as f32 * s.f(G + 0x2c + 4 * k) * f32::from_bits(0x3980_0000);
            let way = fma(SIXTEENTH, (from & 15) as f32, way);
            // As FTRC does, which is what `as` does but for values no sample has.
            let whole = way as i32;
            // At its end the sample stands still.
            let clear = |at: i32, part: f32| if end > at { (at, part) } else { (end, 0.0) };
            let (at, part) = clear(whole.wrapping_add((from >> 4).cast_signed()), way - whole as f32);
            x[k] = read(ram, at, part)?;
            if both {
                let shift = fma(SIXTEENTH, s.i(P + 0x34 + 4 * k) as f32, part);
                let whole = shift as i32;
                let (at, part) = clear(at.wrapping_add(whole), shift - whole as f32);
                let second = read(ram, at, part)?;
                let share = if k == 0 { mix[0] } else { mix[0] + mix[1] - mix[0] };
                for c in 0..C {
                    x[k][c] = fma(share, second[c] - x[k][c], x[k][c]);
                }
            }
        }
        let gain = fma(s.f(0x88), s.f(0x80) - s.f(0x84), s.f(0x84));
        s.put(0x84, gain);
        let (a, b) = (s.f(G + 0x4c), s.f(G + 0x50));
        for c in 0..C {
            // The order in which the OS adds the two differs, and so may the last bit.
            let x = if C == 2 && both {
                fma(fade[0], x[0][c], x[1][c] * fade[1])
            } else {
                fma(fade[1], x[1][c], x[0][c] * fade[0])
            };
            // What is below the lowest pitch goes.
            let [fast, slow]: [f32; 2] = s.floats(G + 0x54 + 8 * c);
            let slow = fma(a, fast, slow);
            let x = x - b * fast - slow;
            s.put(G + 0x58 + 8 * c, slow);
            s.put(G + 0x54 + 8 * c, fma(a, x, fast));
            let x = (x * (gain * 65536.0)).to_le_bytes();
            out[8 * done + 4 * c..8 * done + 4 * c + 4].copy_from_slice(&x);
            if C == 1 {
                out[8 * done + 4..8 * done + 8].copy_from_slice(&x);
            }
        }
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
    Some(Done { pc, steps: (110 + 60 * C as u64) * done as u64 })
}

#[inline(always)]
fn load_few(ram: &mut impl Ram, at: u32, bytes: &mut [u8]) -> Option<()> {
    ram.load_some(at, bytes)
}

/// The values of [`read_band`] at `places`, in `C` channels of `W` bytes together: the samples from number `low` on,
/// the weights, the places, `low`, the level, and how dull it is.
#[inline(always)]
fn values<const TOP: bool, const C: usize, const W: usize>(
    (bytes, taps, places, low, level, dull): (&[u8], &[u8], &[i32], i32, f32, f32),
    old: &mut [f32; 2],
    y: &mut [[f32; 32]; 2],
) {
    let frames = bytes.as_chunks::<W>().0;
    let sample = |f: &[u8; W], c: usize| f32::from(i16::from_le_bytes([f[2 * c], f[2 * c + 1]]));
    let [left, right] = y;
    for ((at, l), r) in places.iter().zip(left).zip(right) {
        let mut v = [0f32; C];
        if TOP {
            let part = (at & 15) as f32 * 0.0625;
            let Some([a, b]) = frames[((at >> 4) - low) as usize..].first_chunk() else {
                return;
            };
            for c in 0..C {
                v[c] = fma(part, sample(b, c) - sample(a, c), sample(a, c)) * level;
            }
        } else {
            let Some(f) = frames[((at >> 6) - low) as usize..].first_chunk::<6>() else {
                return;
            };
            let Some(t) = taps[(at & 63) as usize * 24..].as_chunks::<4>().0.first_chunk::<6>() else {
                return;
            };
            for c in 0..C {
                let w = |i: usize| f32::from_le_bytes(t[i]);
                let sum = sample(&f[0], c) * w(0);
                let sum = fma(w(1), sample(&f[1], c), sum);
                let sum = fma(w(2), sample(&f[2], c), sum);
                let sum = fma(w(3), sample(&f[3], c), sum);
                let sum = fma(w(4), sample(&f[4], c), sum);
                let sum = fma(w(5), sample(&f[5], c), sum);
                old[c] = (sum * level - old[c]) * dull + old[c];
                v[c] = old[c];
            }
        }
        *l = v[0];
        *r = v[C - 1];
    }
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
    let backwards = 0.0 > level;
    let dull = if top { 0.0 } else { Part::<4>::load(ram, cpu.r[8].wrapping_add(0x94))?.f(0) };
    let base = s.i(0).cast_unsigned();
    let (far, feed) = if top { (0x15, 0x13) } else { (s.h(0xe), s.h(0xc)) };
    let step = shad(if backwards { speed.wrapping_neg() } else { speed }, -far) as i16;
    let every = if top { 4 } else { s.i(8).cast_unsigned() << 2 };
    if every as usize * frames > 64 {
        return None;
    }
    let times = Part::<64>::load(ram, cpu.r[10])?;
    let width = 2 * channels;
    // First where the frames read, in whole samples and parts of one, and the sum of the samples they span. Then the
    // samples in one go, then the values: each a loop without a way out, as the host likes it.
    let (bits, reads) = if top { (4, 2) } else { (6, 6) };
    let mut places = [0i32; 2 * FRAMES];
    let (mut low, mut high) = (i32::MAX, i32::MIN);
    let mut done = 0;
    while done < frames {
        let time = times.i(every as usize * done);
        let half = speed >> 1;
        let sum = s.i(0x38).wrapping_add(if backwards { half.wrapping_neg() } else { half });
        let from = s.i(0x34);
        let next = from.wrapping_add(shad(sum, -feed));
        // The OS does the frames in which another piece comes, or the piece turns round.
        let ends = if backwards { s.i(0x14) > time || s.i(0x28) > next } else { time >= s.i(0x18) || next >= s.i(0x2c) };
        if ends {
            break;
        }
        let from = if top { from } else { shad(from, -s.i(4)) };
        let to = from.wrapping_add(i32::from(step));
        let (l, h) = (low.min(from >> bits).min(to >> bits), high.max(from >> bits).max(to >> bits));
        if (i64::from(h) - i64::from(l) + reads) * width as i64 > SPAN as i64 {
            break;
        }
        (low, high) = (l, h);
        places[2 * done] = from;
        places[2 * done + 1] = to;
        s.set(0x34, next);
        s.set(0x38, sum & s.i(0x3c));
        done += 1;
    }
    if done == 0 {
        return None;
    }
    let len = (high - low + reads as i32) as usize * width;
    let mut y = [[0f32; 2 * FRAMES]; 2];
    let mut old: [f32; 2] = s.floats(0x44);
    let places = &places[..2 * done];
    ram.look(base.wrapping_add(low.wrapping_mul(width as i32).cast_unsigned()), len, |bytes, taps| {
        let args = (bytes, taps, places, low, level, dull);
        if stereo { values::<TOP, 2, 4>(args, &mut old, &mut y) } else { values::<TOP, 1, 2>(args, &mut old, &mut y) }
    })?;
    if !top {
        for c in 0..channels {
            s.put(0x44 + 4 * c, old[c]);
        }
    }
    s.store(ram);
    ram.store(cpu.r[8].wrapping_add(0xa), &step.to_le_bytes());
    for c in 0..channels {
        ram.store_floats(cpu.r[11].wrapping_add(RIGHT * c as u32), &y[c][..2 * done]);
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
    // The player that makes the other bands from sines has the first one done here, on its own.
    const FOR_SINES: u32 = 0x8950_db40;
    if TOP && back == FOR_SINES {
        let mut done = read_band::<true>(cpu, ram)?;
        if cpu.r[12] == 0 {
            cpu.r[15] = cpu.r[15].wrapping_add(4);
            cpu.pr = back;
            done.pc = back;
        }
        return Some(done);
    }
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
    fn load_some(&mut self, at: u32, bytes: &mut [u8]) -> Option<()> {
        self.board.load_some(at, bytes)?;
        let from = at & PHYS;
        for (at, new) in self.bytes.range(from..from + bytes.len() as u32) {
            bytes[(at - from) as usize] = *new;
        }
        Some(())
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

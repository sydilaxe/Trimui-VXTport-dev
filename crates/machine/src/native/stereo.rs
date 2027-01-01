//! The effects of a voice whose sample has two channels. The OS has its own copies of them, apart from those that put
//! one channel on both sides, and they are not quite the same: where they differ it is said.

use super::*;
use std::ops::{Add, Mul, Sub};

/// How far the second channel's state is from the first one's.
const OTHER: usize = 0x38;

/// One sample of each channel.
#[derive(Clone, Copy)]
pub(super) struct Each<const C: usize>([f32; C]);

pub(super) type Two = Each<2>;

impl<const C: usize> Add for Each<C> {
    type Output = Self;
    #[inline(always)]
    fn add(self, b: Self) -> Self {
        Self(std::array::from_fn(|c| self.0[c] + b.0[c]))
    }
}

impl<const C: usize> Sub for Each<C> {
    type Output = Self;
    #[inline(always)]
    fn sub(self, b: Self) -> Self {
        Self(std::array::from_fn(|c| self.0[c] - b.0[c]))
    }
}

impl<const C: usize> Mul for Each<C> {
    type Output = Self;
    #[inline(always)]
    fn mul(self, b: Self) -> Self {
        Self(std::array::from_fn(|c| self.0[c] * b.0[c]))
    }
}

impl<const C: usize> Mul<f32> for Each<C> {
    type Output = Self;
    #[inline(always)]
    fn mul(self, b: f32) -> Self {
        Self(self.0.map(|x| x * b))
    }
}

impl<const C: usize> Each<C> {
    #[inline(always)]
    fn all(x: f32) -> Self {
        Self([x; C])
    }
    #[inline(always)]
    fn of(f: impl FnMut(usize) -> f32) -> Self {
        Self(std::array::from_fn(f))
    }
    /// This times `b` and `c`, rounded once.
    #[inline(always)]
    fn fma(self, b: Self, c: Self) -> Self {
        Self(std::array::from_fn(|n| fma(self.0[n], b.0[n], c.0[n])))
    }
    /// This times `k` and `c`, rounded once.
    #[inline(always)]
    fn times(self, k: f32, c: Self) -> Self {
        self.fma(Self([k; C]), c)
    }
    #[inline(always)]
    fn between(self, most: f32, least: f32) -> Self {
        Self(self.0.map(|x| between(x, most, least)))
    }
    #[inline(always)]
    fn negative(self) -> Self {
        Self(self.0.map(|x| -x))
    }
    #[inline(always)]
    fn size(self) -> Self {
        Self(self.0.map(f32::abs))
    }
    /// Of each channel `a` where it is more than `b`, and `c` elsewhere.
    #[inline(always)]
    fn more(self, b: Self, a: Self, c: Self) -> Self {
        Self(std::array::from_fn(|n| if self.0[n] > b.0[n] { a.0[n] } else { c.0[n] }))
    }
    /// Frame `i` of a step.
    #[inline(always)]
    fn heard(frames: &Part<{ 8 * STEP }>, i: usize) -> Self {
        Self(frames.floats(8 * i))
    }
    /// As frame `i` of a step: one channel goes on both sides.
    #[inline(always)]
    fn said(self, i: usize, out: &mut [f32; 2 * STEP]) {
        [out[2 * i], out[2 * i + 1]] = [self.0[0], self.0[C - 1]];
    }
}

/// `M` values of the state at `o`, each with the other channel's.
#[inline(always)]
fn both<const N: usize, const M: usize, const C: usize>(s: &Part<N>, o: usize) -> [Each<C>; M] {
    std::array::from_fn(|i| Each::of(|c| s.f(o + OTHER * c + 4 * i)))
}

#[inline(always)]
fn put_both<const N: usize, const C: usize>(s: &mut Part<N>, o: usize, v: &[Each<C>]) {
    for (i, v) in v.iter().enumerate() {
        for (c, v) in v.0.iter().enumerate() {
            s.put(o + OTHER * c + 4 * i, *v);
        }
    }
}

/// The speaker and the resonator of eight poles. The registers are those of `eight_poles`.
pub(super) fn eight_poles(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let [kind] = ram.load(cpu.r[5].wrapping_add(4))?;
    let t = Part::<0x6c>::load(ram, 0x897d_4670 + 0x6c * u32::from(kind))?;
    let t: [f32; 27] = t.floats(0);
    let frames = in_place(cpu, ram, 7)?;
    let mut s = Part::<0x8c>::load(ram, cpu.r[4])?;
    let mut out = [0f32; 2 * STEP];
    let [mut band, mut low, mut a1, mut a2, mut b1, mut b2, mut c1, mut c2, mut d1, mut d2, mut e1, mut e2, mut g, h]: [Two; 14] = both(&s, 0x1c);
    for i in 0..STEP {
        low = band.times(t[8], low);
        let v = band.times(t[9], Two::heard(&frames, i)) - low;
        band = v.times(t[8], band);
        let v = a2.times(t[2], a1.times(t[1], v * t[0]));
        (a1, a2) = (v, a1);
        let v = b2.times(t[11], b1.times(t[10], v * t[3]));
        let w = b2.times(t[14], b1.times(t[13], v * t[12]));
        let w = c2.times(t[16], c1.times(t[15], w));
        (b1, b2) = (v, b1);
        let v = c2.times(t[19], c1.times(t[18], w * t[17]));
        let v = d2.times(t[21], d1.times(t[20], v));
        (c1, c2) = (w, c1);
        let w = d2.times(t[24], d1.times(t[23], v * t[22]));
        let w = e2.times(t[26], e1.times(t[25], w));
        (d1, d2) = (v, d1);
        let v = h.times(t[7], g.times(t[6], e2.times(t[5], w * t[4])));
        (e1, e2) = (w, e1);
        g = v;
        g.times(0.5, e1).said(i, &mut out);
    }
    ram.store_floats(frames.at, &out);
    put_both(&mut s, 0x1c, &[band, low, a1, a2, b1, b2, c1, c2, d1, d2, e1, e2, g, h]);
    s.store(ram);
    Some(Done { pc: cpu.pr, steps: 7500 })
}

/// What comes out of a filter.
pub(super) const LOW: u8 = 0;
pub(super) const BAND: u8 = 1;
pub(super) const HIGH: u8 = 2;
pub(super) const NOTCH: u8 = 3;
pub(super) const PEAK: u8 = 4;

/// The filter of two poles, twice if `FOUR`. `r4` the state, `r5` the samples, `FR1` and `FR2` resonance and cutoff,
/// `FR4` and `FR5` their steps every four samples.
pub(super) fn filter<const OUT: u8, const FOUR: bool>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let frames = in_place(cpu, ram, 5)?;
    let mut s = Part::<0xc4>::load(ram, cpu.r[4])?;
    let f = regs(cpu, banks(cpu)[0]);
    let (mut damp, mut cut) = (f[1], f[2]);
    let level = fma(-damp, 0.5, 0.5);
    let [mut band, mut low, mut band2, mut low2]: [Two; 4] = both(&s, 0x1c);
    let pick = |low: Two, band: Two, high: Two| match OUT {
        LOW => low,
        BAND => band,
        HIGH => high,
        NOTCH => high + low,
        _ => (high - low).negative(),
    };
    let mut out = [0f32; 2 * STEP];
    for i in 0..STEP {
        if i % 4 == 0 {
            damp += f[4];
            cut += f[5];
        }
        low = band.times(cut, low);
        let x = Two::heard(&frames, i).negative() * if FOUR { damp } else { level };
        let high = band.times(damp, x - low);
        band = high.times(cut, band);
        let mut y = if FOUR && OUT == PEAK { high.negative() + low } else { pick(low, band, high) };
        if FOUR {
            low2 = band2.times(cut, low2);
            let high = band2.times(damp, y - low2);
            band2 = high.times(cut, band2);
            y = pick(low2, band2, high);
        }
        y.said(i, &mut out);
    }
    ram.store_floats(frames.at, &out);
    put_both(&mut s, 0x1c, &[band, low, band2, low2][..if FOUR { 4 } else { 2 }]);
    s.put_all(0xbc, &[damp, cut]);
    s.store(ram);
    Some(Done { pc: cpu.pr, steps: if FOUR { 1250 } else { 790 } })
}

/// The amplifier of `two_stages`, the whole of it: the OS never uses its other two for two channels. `r4` the state,
/// `r5` the settings, `r6` the samples.
pub(super) fn two_stages(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const NUMBERS: u32 = 0x894f_8b20;
    let mut s = Part::<0xc8>::load(ram, cpu.r[4])?;
    let k = Part::<0x54>::load(ram, NUMBERS)?;
    let set = Part::<0x2c>::load(ram, cpu.r[5])?;
    let frames = in_place(cpu, ram, 6)?;
    let stack = cpu.r[15].wrapping_add(0x14);
    ram.load_some(stack, &mut [0; 8])?;
    if overlap(frames.at, 8 * STEP, s.at, 0xc8) {
        return None;
    }
    let gain = s.f(0xbc);
    let glide = (s.f(0xa4) - gain) * s.f(0xc4);
    for (at, to) in [(0x8c, 0x28), (0x90, 0x24), (0x94, 0x20), (0x98, 0x1c)] {
        s.put(at, fma(k.f(0x4c), set.f(to) - s.f(at), s.f(at)));
    }
    let [loud, high_much, middle_much, low_much]: [f32; 4] = s.floats(0x8c);
    let gains = every_four(gain, glide);
    let limit = |x: Two| x.between(k.f(0x10), k.f(0x14));
    let places = [0x1c, 0x20, 0x24, 0x2c, 0x30, 0x34, 0x38];
    let [mut f4, mut f5, mut f6, mut f7, mut f15, mut f8, mut f9]: [Two; 7] = places.map(|o| both::<_, 1, 2>(&s, o)[0]);
    let mut out = [0f32; 2 * STEP];
    in_halves(
        |i| {
            let x = Two::heard(&frames, i) * k.f(4) * gains[i / 4] - f4;
            f4 = x.times(k.f(0x18), f4);
            let was = f5;
            f5 = (x - was).times(k.f(0x1c), was);
            let x = limit(f5 * k.f(0x48));
            let y = amp_stage(&k, x, f6, limit(was + f5));
            f6 = x;
            let was = f7;
            f7 = (y - was).times(k.f(0x20), was);
            (was, f7)
        },
        |i, (was, now)| {
            let x = limit(now * k.f(0x30));
            let y = amp_stage(&k, x, f15, limit((was + now) * k.f(0x34)));
            f15 = x;
            let high = y - f8;
            f8 = high.times(k.f(0x24), f8);
            let middle = f8 - f9;
            f9 = middle.times(k.f(0x28), f9);
            let y = f9.times(low_much, middle.times(middle_much, high * high_much));
            (y * k.f(0x2c) * loud).said(i, &mut out);
        },
    );
    for (o, f) in places.into_iter().zip([f4, f5, f6, f7, f15, f8, f9]) {
        put_both(&mut s, o, &[f]);
    }
    s.put_all(0xbc, &[gains[STEP / 4 - 1], k.f(4)]);
    s.store(ram);
    ram.store_floats(frames.at, &out);
    ram.store_floats(stack, &[glide, gain]);
    (cpu.r[13], cpu.r[14]) = (STEP as u32, NUMBERS);
    Some(Done { pc: cpu.pr, steps: 8200 })
}

/// The same of both channels.
#[inline(always)]
fn amp_stage(k: &Part<0x54>, x: Two, was: Two, both: Two) -> Two {
    let half = k.f(0xc);
    let x = both.times(k.f(8), was.times(half, x * half));
    let square = x * x;
    (x * square).times(k.f(0x40), square.times(k.f(0x3c), x * k.f(0x38)))
}

/// Whether any two of these rings share memory.
fn touch(lines: &[u32; 4], size: usize) -> bool {
    (1..4).any(|a| (0..a).any(|b| overlap(lines[a], 4 * size, lines[b], 4 * size)))
}

/// Two delay lines a channel that feed themselves, as they were and, while the delay changes, as they will be.
struct Lines {
    at: [u32; 4],
    size: usize,
    first: usize,
    delays: [[usize; 4]; 2],
    old: [[[f32; STEP]; 4]; 2],
    new: [[f32; STEP]; 4],
}

impl Lines {
    /// `at` the lines, `last` where the newest sample is, `delays` those of each line, now and then.
    fn of(ram: &mut impl Ram, at: [u32; 4], size: u32, last: u32, delays: [[u32; 4]; 2]) -> Option<Self> {
        let size = usize::try_from(size.cast_signed()).ok()?;
        if size < STEP || size > 1 << 20 || last as usize >= size || touch(&at, size) {
            return None;
        }
        let first = if last as usize + 1 == size { 0 } else { last as usize + 1 };
        let delays = delays.map(|d| d.map(|d| d as usize));
        if delays.iter().flatten().any(|&d| d > size) {
            return None;
        }
        let mut old = [[[0f32; STEP]; 4]; 2];
        for (old, delays) in old.iter_mut().zip(&delays) {
            for ((old, &line), &delay) in old.iter_mut().zip(&at).zip(delays) {
                *old = past(ram, line, size, first, delay, STEP)?;
            }
        }
        Some(Self { at, size, first, delays, old, new: [[0.0; STEP]; 4] })
    }
    /// What the lines give at frame `i`, now or then.
    #[inline(always)]
    fn ago(&self, then: usize, i: usize) -> [f32; 4] {
        std::array::from_fn(|n| ago(&self.old[then][n], &self.new[n], self.delays[then][n], i))
    }
    /// Stores them and says where the newest sample is now.
    fn store(&self, ram: &mut impl Ram) -> u32 {
        for (&line, new) in self.at.iter().zip(&self.new) {
            put_line(ram, line, self.size, self.first, new);
        }
        ((self.first + STEP - 1) % self.size) as u32
    }
}

/// A value for each of four lines.
#[inline(always)]
fn each(f: impl FnMut(usize) -> f32) -> [f32; 4] {
    std::array::from_fn(f)
}

/// Keeps what does not move out of the sound: `held` and how fast it follows.
#[inline(always)]
fn moving(x: [f32; 2], held: &mut [f32; 2], follow: f32) -> [f32; 2] {
    std::array::from_fn(|c| {
        let x = x[c] - held[c];
        held[c] += x * follow;
        x
    })
}

/// The side-band filter with two lines side by side. `r1` the state, `r6` where the lines are, `r12` their size, `r2`
/// and `r3` their delays and `r4` and `r5` what those go to, `r7` the samples, `r11` two numbers, `r9` the lines.
pub(super) fn feedback_lines(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[13] as usize != STEP {
        return None;
    }
    let mut s = Part::<0xe8>::load(ram, cpu.r[1])?;
    let [toward, by]: [f32; 2] = Part::<8>::load(ram, cpu.r[11])?.floats(0);
    let frames = in_place(cpu, ram, 7)?;
    if cpu.r[9] != s.at.wrapping_add(8) || overlap(s.at, 0xe8, frames.at, 8 * STEP) {
        return None;
    }
    let at = std::array::from_fn(|n| s.i(8 + 4 * n).cast_unsigned());
    let r = cpu.r;
    let mut lines = Lines::of(ram, at, r[12], r[6], [[r[2], r[3], r[2], r[3]], [r[4], r[5], r[4], r[5]]])?;
    let [near, far] = banks(cpu);
    let (f, x) = (regs(cpu, near), regs(cpu, far));
    let (mut back, mut fade, rest, mix) = (f[4], f[5], f[6], f[7]);
    let keep = [1.0 - f[8], 1.0 - f[9], 1.0 - f[8], 1.0 - f[9]];
    let mut all = [f[10], f[12], x[10], x[12]];
    let mut pass = [f[11], f[13], x[11], x[13]];
    let mut low = [f[14], f[15], x[14], x[15]];
    let (backs, loud, follow) = (s.f(0x3c), s.f(0x40), s.f(0x38));
    let mut held = [s.f(0x34), s.f(0x34 + OTHER)];
    let mut gain = s.f(0x44);
    let (mut now, next) = (s.f(0x4c), s.f(0x50));
    let mut from = 0;
    let mut out = [0f32; 2 * STEP];
    for (i, out) in out.as_chunks_mut::<2>().0.iter_mut().enumerate() {
        if i % 4 == 0 {
            back += backs;
            gain = fma(toward, loud - gain, gain);
        }
        let [l, r] = moving(frames.floats(8 * i), &mut held, follow);
        let x = [l, l, r, r];
        let (a, b) = (lines.ago(from, i), lines.ago(1, i));
        let y = each(|n| b[n] * fade + (1.0 - fade) * a[n]);
        low = each(|n| low[n] * (1.0 - mix) + y[n] * mix);
        let y = each(|n| low[n] - keep[n] * all[n]);
        let through = each(|n| keep[n] * y[n] + all[n]);
        all = y;
        let y = each(|n| (x[n] - through[n]) * back);
        let fed = each(|n| (1.0 + rest) * y[n] + pass[n] * rest + through[n]);
        pass = y;
        for (line, y) in lines.new.iter_mut().zip(fed) {
            line[i] = y;
        }
        *out = [(fed[1] + fed[0]) * gain, (fed[3] + fed[2]) * gain];
        fade += by;
        if fade > 1.0 {
            fade = 1.0;
            now = next;
            from = 1;
        }
    }
    let last = lines.store(ram);
    ram.store_floats(frames.at, &out);
    s.set(4, last.cast_signed());
    for (c, o) in [0x1c, 0x1c + OTHER].into_iter().enumerate() {
        let (a, b) = (2 * c, 2 * c + 1);
        s.put_all(o, &[all[a], pass[a], all[b], pass[b], low[a], low[b], held[c]]);
    }
    s.put_all(0x44, &[gain, s.f(0x48), now]);
    s.put_all(0x8c, &[gain, rest, mix, s.f(0x48)]);
    s.put_all(0xbc, &[now, back]);
    s.put(0xd8, next);
    s.put(0xe4, fade);
    s.store(ram);
    cpu.r[7] = cpu.r[7].wrapping_add(8 * STEP as u32);
    (cpu.r[6], cpu.r[8], cpu.r[13], cpu.r[14]) = (last, s.at.wrapping_add(0xe4), 0, at[3]);
    Some(Done { pc: 0x8950_0cfa, steps: 9300 })
}

/// The side-band filter whose two lines go into one another. The registers are those of `feedback_lines`, with one
/// delay for both lines in `r2` and what it goes to in `r3`, and the numbers in `FR14`, `FR15` and at `r11`.
pub(super) fn crossed_lines(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[13] as usize != STEP || cpu.r[0] as usize != STEP {
        return None;
    }
    let mut s = Part::<0xe8>::load(ram, cpu.r[1])?;
    let by = Part::<4>::load(ram, cpu.r[11])?.f(0);
    let frames = in_place(cpu, ram, 7)?;
    if overlap(s.at, 0xe8, frames.at, 8 * STEP) {
        return None;
    }
    let at = [0xc, 8, 0x14, 0x10].map(|o| s.i(o).cast_unsigned());
    let mut lines = Lines::of(ram, at, cpu.r[12], cpu.r[6], [[cpu.r[2]; 4], [cpu.r[3]; 4]])?;
    let [near, far] = banks(cpu);
    let (f, x) = (regs(cpu, near), regs(cpu, far));
    let (mut back, mut fade, rest, mix, mut gain) = (f[4], f[5], f[6], f[7], f[9]);
    // The second channel stays with the gain that the first one started with.
    let gain_there = f[9];
    let keep = 1.0 - f[8];
    let mut all = [f[13], f[11], x[13], x[11]];
    let mut low = [f[12], f[10], x[12], x[10]];
    let (backs, follow) = (s.f(0x44), s.f(0x38));
    let mut held = [s.f(0x34), s.f(0x34 + OTHER)];
    let (mut now, next) = (s.f(0x48), s.f(0x4c));
    let mut from = 0;
    let mut out = [0f32; 2 * STEP];
    for (i, out) in out.as_chunks_mut::<2>().0.iter_mut().enumerate() {
        if i % 4 == 0 {
            back += backs;
            gain = fma(f[15], f[14] - gain, gain);
        }
        let x = moving(frames.floats(8 * i), &mut held, follow);
        let (a, b) = (lines.ago(from, i), lines.ago(1, i));
        let y = each(|n| (1.0 - fade) * a[n] + b[n] * fade);
        let y = each(|n| y[n] - keep * all[n]);
        let through = each(|n| keep * y[n] + all[n]);
        all = y;
        low = each(|n| low[n] * (1.0 - mix) + through[n] * mix);
        *out = std::array::from_fn(|c| {
            let (p, q) = (low[2 * c], low[2 * c + 1]);
            let y = p + q * back;
            lines.new[2 * c][i] = y;
            lines.new[2 * c + 1][i] = ((x[c] - y) + q * rest) * back + q;
            y * if c == 0 { gain } else { gain_there }
        });
        fade += by;
        if fade > 1.0 {
            fade = 1.0;
            now = next;
            from = 1;
        }
    }
    let last = lines.store(ram);
    ram.store_floats(frames.at, &out);
    s.set(4, last.cast_signed());
    for (c, o) in [0x1c, 0x1c + OTHER].into_iter().enumerate() {
        let (a, b) = (2 * c, 2 * c + 1);
        s.put_all(o, &[low[b], all[b], low[a], all[a]]);
        s.put(o + 0x18, held[c]);
    }
    s.put(0x48, now);
    s.put_all(0x8c, &[gain, rest, mix]);
    s.put_all(0xbc, &[now, back]);
    s.put(0xd8, next);
    s.put(0xe4, fade);
    s.store(ram);
    cpu.r[7] = cpu.r[7].wrapping_add(8 * STEP as u32);
    (cpu.r[6], cpu.r[8], cpu.r[10], cpu.r[13]) = (last, s.at.wrapping_add(0xe4), at[3], 0);
    Some(Done { pc: 0x8950_12b4, steps: 6700 })
}

/// A frequency shifter: the sound and the same a quarter of a turn on, from a filter of 32 weights at every other
/// sample, each times a sine. The shift glides every four samples.
///
/// `C` is how many channels: the OS has the first one on both sides, or both.
pub(super) fn shifter<const C: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const TAPS: usize = 32;
    /// Samples before the first that the filter sees.
    const PAST: usize = 2 * TAPS - 2;
    let size = usize::try_from(cpu.r[13].cast_signed()).ok()?;
    let last = usize::try_from(cpu.r[12].cast_signed()).ok()?;
    if cpu.r[8] as usize != STEP || cpu.r[10] != 0 || size < PAST + STEP || last >= size {
        return None;
    }
    let lines = Part::<12>::load(ram, cpu.r[4].wrapping_add(8))?;
    let lines: [u32; C] = std::array::from_fn(|c| lines.i(8 * c).cast_unsigned());
    let consts = Part::<8>::load(ram, cpu.r[14].wrapping_add(8))?;
    let weights: [f32; TAPS] = Part::<{ 4 * TAPS }>::load(ram, consts.i(0).cast_unsigned())?.floats(0);
    let turn = consts.f(4);
    let sine = Part::<{ 4 * 130 }>::load(ram, cpu.r[1])?;
    let frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    if C == 2 && overlap(lines[0], 4 * size, lines[C - 1], 4 * size) {
        return None;
    }
    let first = if last + 1 >= size { 0 } else { last + 1 };
    // The past, then the step.
    let mut x = [[0f32; PAST + STEP]; C];
    let from = (first + size - PAST) % size;
    for (c, (x, line)) in x.iter_mut().zip(lines).enumerate() {
        let mut bytes = [0u8; 4 * PAST];
        let (a, b) = bytes.split_at_mut(4 * PAST.min(size - from));
        ram.load_some(line.wrapping_add(4 * from as u32), a)?;
        if !b.is_empty() {
            ram.load_some(line, b)?;
        }
        for (x, b) in x.iter_mut().zip(bytes.as_chunks::<4>().0) {
            *x = f32::from_le_bytes(*b);
        }
        for (i, x) in x[PAST..].iter_mut().enumerate() {
            *x = frames.f(8 * i + 4 * c);
        }
    }
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let (by, more) = if C == 1 {
        (f[4], f[12])
    } else {
        let steps = Part::<8>::load(ram, cpu.r[15].wrapping_add(4))?;
        (steps.f(0), steps.f(4))
    };
    let (mut speed, mut side) = (0.0, 0.0);
    let mut out = [0f32; 2 * STEP];
    for (g, out) in out.as_chunks_mut::<8>().0.iter_mut().enumerate() {
        f[1] += by;
        f[2] += more;
        (speed, side) = if 0.0 > f[1] { (-f[1], 1.0) } else { (f[1], -1.0) };
        let at = PAST + 4 * g;
        // Four frames at once. The weights of samples that came later than the first are added last, as the OS does.
        let turned: [[f32; 4]; C] = std::array::from_fn(|c| {
            let x = &x[c];
            let w = &weights;
            let mut y = [fma(w[1], x[at - 2], fma(w[0], x[at], 0.0)), fma(w[1], x[at - 1], 0.0), fma(w[1], x[at], 0.0), 0.0];
            for (k, w) in w.iter().enumerate().skip(2) {
                let x: &[f32; 4] = x[at - 2 * k..].first_chunk().expect("four samples");
                y = std::array::from_fn(|n| fma(*w, x[n], y[n]));
            }
            y[1] = fma(w[0], x[at + 1], y[1]);
            y[2] = fma(w[0], x[at + 2], y[2]);
            y[3] = fma(w[0], x[at + 3], fma(w[1], x[at + 1], y[3]));
            y
        });
        for (n, out) in out.as_chunks_mut::<2>().0.iter_mut().enumerate() {
            f[8] += speed;
            if f[8] > 1.0 {
                f[8] -= 1.0;
            }
            let place = f[8] * turn;
            let whole = whole(place);
            let part = place - whole as f32;
            let read = |n: i32| {
                let n = usize::try_from(n).ok().filter(|n| *n < 129)?;
                Some(fma(part, sine.f(4 * n + 4), (1.0 - part) * sine.f(4 * n)))
            };
            let across = 2.0 * read(whole)?;
            let along = read(if whole + 32 > 127 { whole + 32 - 128 } else { whole + 32 })?;
            let y: [f32; C] = std::array::from_fn(|c| {
                let straight = x[c][at + n - (TAPS - 1)];
                (1.0 - f[2]) * x[c][at + n] + fma(side, straight * along, turned[c][n] * across) * f[2]
            });
            *out = [y[0], y[C - 1]];
        }
    }
    (f[5], f[6]) = (speed, side);
    for (x, line) in x.iter().zip(lines) {
        put_line(ram, line, size, first, &x[PAST..]);
    }
    ram.store_floats(frames.at, &out);
    put_regs(cpu, bank, &f);
    let end = (first + STEP - 1) % size;
    cpu.r[7] = cpu.r[7].wrapping_add(8 * (STEP as u32 - 1));
    cpu.r[10] = STEP as u32;
    cpu.r[11] = 4 * ((end + size - (TAPS - 1)) % size) as u32;
    cpu.r[12] = end as u32;
    if C == 1 {
        return Some(Done { pc: 0x894f_de56, steps: 6200 });
    }
    ram.store(cpu.r[4].wrapping_add(4), &(end as u32).to_le_bytes());
    ram.store_floats(cpu.r[4].wrapping_add(0x94), &[f[8]]);
    ram.store_floats(cpu.r[4].wrapping_add(0xbc), &[f[1], f[2]]);
    Some(Done { pc: 0x894f_e422, steps: 10200 })
}

/// A filter of four poles below one cutoff and one of four poles above the other, added.
pub(super) const APART: u8 = 0;
/// The one behind the other.
pub(super) const IN_ROW: u8 = 1;
/// Two that leave a band, added.
pub(super) const BANDS: u8 = 2;

/// Two filters of four poles each, in one of the ways above. `r4` the state, `r5` the samples,
/// `FR1` and `FR2` the cutoffs, `FR4` and `FR5` their steps every four samples, `FR6` and `FR7` the resonances.
pub(super) fn split<const KIND: u8, const C: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let frames = in_place(cpu, ram, 5)?;
    let mut s = Part::<0xc4>::load(ram, cpu.r[4])?;
    let f = regs(cpu, banks(cpu)[0]);
    let (mut below, mut above, damp, damp2) = (f[1], f[2], f[6], f[7]);
    let [mut b1, mut l1, mut b2, mut l2, mut b3, mut l3, mut b4, mut l4]: [Each<C>; 8] = both(&s, 0x1c);
    let mut out = [0f32; 2 * STEP];
    for i in 0..STEP {
        if i % 4 == 0 {
            below += f[4];
            above += f[5];
        }
        let x = Each::<C>::heard(&frames, i);
        l1 = b1.times(below, l1);
        b1 = b1.times(damp, x * damp - l1).times(below, b1);
        l2 = b2.times(below, l2);
        b2 = b2.times(damp, if KIND == BANDS { b1 } else { l1 } - l2).times(below, b2);
        l3 = b3.times(above, l3);
        let high = b3.times(damp2, if KIND == IN_ROW { l2 } else { x } * damp2 - l3);
        b3 = high.times(above, b3);
        l4 = b4.times(above, l4);
        let high = b4.times(damp2, if KIND == BANDS { b3 } else { high } - l4);
        b4 = high.times(above, b4);
        let y = match KIND {
            APART => high + l2,
            IN_ROW => high,
            _ => b4 + b2,
        };
        y.said(i, &mut out);
    }
    ram.store_floats(frames.at, &out);
    put_both(&mut s, 0x1c, &[b1, l1, b2, l2, b3, l3, b4, l4]);
    s.put_all(0xbc, &[below, above]);
    s.store(ram);
    if C == 1 {
        return Some(Done { pc: cpu.pr, steps: 1230 });
    }
    // The last sample of the second channel: nobody saves this register.
    cpu.r[8] = cpu.r[5].wrapping_add(8 * (STEP as u32 - 1) + 4);
    Some(Done { pc: cpu.pr, steps: 2340 })
}

/// One channel made coarse, on both sides, in place: through a filter, kept for some samples, in few steps, through
/// a second filter, and mixed with what came in. `r4` the state, `r7` the frames.
pub(super) fn lofi<const C: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const UNIT: f32 = 1.0 / 32768.0;
    let mut s = Part::<0xcc>::load(ram, cpu.r[4])?;
    let frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
    let keep = i32::from(s.bytes[1].cast_signed());
    let [mut open, mut wet]: [f32; 2] = s.floats(0xbc);
    let steps = [(s.f(0xa4) - open) * s.f(0xc4), (s.f(0xa8) - wet) * s.f(0xc8)];
    let [first, coarse, fine]: [f32; 3] = s.floats(0x94);
    let [mut b1, mut l1, mut b2, mut l2, mut b3, mut l3]: [Each<C>; 6] = both(&s, 0x1c);
    let mut kept = Each::all(0.0);
    let mut out = [0f32; 2 * STEP];
    for n in 0..STEP {
        // The OS's loop does four samples at once, and all four have the number of the first.
        if n % 4 == 0 {
            open += steps[0];
            wet += steps[1];
        }
        let x = Each::<C>::heard(&frames, n);
        l1 = b1.times(first, l1);
        b1 = (x - l1 - b1).times(first, b1);
        l2 = b2.times(first, l2);
        b2 = (l1 - l2 - b2).times(first, b2);
        if keep & (n as i32 & !3) == 0 {
            kept = l2;
        }
        let step = Each((kept * fine * UNIT).0.map(|x| whole(x) as f32));
        l3 = b3.times(open, l3);
        b3 = (step * coarse * 32768.0 - l3 - b3).times(open, b3);
        l3.times(wet, x * (1.0 - wet)).said(n, &mut out);
    }
    s.put_all(0xbc, &[open, wet]);
    put_both(&mut s, 0x1c, &[b1, l1, b2, l2, b3, l3]);
    s.store(ram);
    ram.store_floats(frames.at, &out);
    Some(Done { pc: cpu.pr, steps: if C == 1 { 1389 } else { 2600 } })
}

/// A limiter that sees ten samples ahead, in place, each channel for itself. `r4` the state, `r5` its targets, `r7`
/// the frames.
pub(super) fn limiter<const C: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    /// Samples from what it sees to what it gives.
    const AHEAD: usize = 10;
    let fixed = Part::<12>::load(ram, if C == 1 { 0x894f_e4e0 } else { 0x894f_e720 })?;
    let mut s = Part::<0xd8>::load(ram, cpu.r[4])?;
    let targets = Part::<0x18>::load(ram, cpu.r[5])?;
    let frames = Part::<{ STEP * 8 }>::load(ram, cpu.r[7])?;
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
    let [fall, rise] = [fall, rise].map(Each::<C>::all);
    let above = s.f(0x8c);
    let first = if last + 1 >= size { 0 } else { last + 1 };
    let rings: [u32; C] = std::array::from_fn(|c| s.i(8 + 8 * c).cast_unsigned());
    let new: [[f32; STEP]; C] = std::array::from_fn(|c| std::array::from_fn(|i| frames.f(8 * i + 4 * c)));
    let mut old = [[0f32; STEP]; C];
    for (old, ring) in old.iter_mut().zip(rings) {
        *old = past(ram, ring, size, first, AHEAD, AHEAD)?;
    }
    for (new, ring) in new.iter().zip(rings) {
        put_line(ram, ring, size, first, new);
    }
    let mut gain = Each::<C>::of(|c| s.f(0x90 + 8 * c));
    let mut soft = Each::<C>::of(|c| s.f(0x94 + 8 * c));
    let mut out = [0f32; 2 * STEP];
    for n in 0..STEP {
        let loud = Each::<C>::heard(&frames, n).size();
        let allowed = loud.more(Each::all(knee), Each::all(1.0 - above).times(knee, loud * above), loud);
        let given = loud * gain;
        let by = allowed.more(given, rise, fall);
        gain = (allowed - given).fma(by, gain);
        soft = (gain - soft).times(smooth, soft);
        let was = Each::<C>::of(|c| ago(&old[c], &new[c], AHEAD, n));
        (was * soft * level).said(n, &mut out);
    }
    for c in 0..C {
        s.put_all(0x90 + 8 * c, &[gain.0[c], soft.0[c]]);
    }
    s.set(4, ((last + STEP) % size) as i32);
    s.store(ram);
    ram.store_floats(frames.at, &out);
    Some(Done { pc: cpu.pr, steps: if C == 1 { 1363 } else { 2250 } })
}

/// A compressor that hears the sound before it comes, each channel for itself, in place. `r4` the state, `r7` the
/// frames, `r14` its numbers.
pub(super) fn compressor(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let size = usize::try_from(cpu.r[11].cast_signed()).ok()?;
    let last = usize::try_from(cpu.r[13].cast_signed()).ok()?;
    let delay = cpu.r[10] as usize;
    if cpu.r[8] as usize != STEP || cpu.r[9] != 0 || size < STEP || last >= size || delay >= size {
        return None;
    }
    let mut s = Part::<0xd8>::load(ram, cpu.r[4])?;
    let k = Part::<0x18>::load(ram, cpu.r[14])?;
    let frames = in_place(cpu, ram, 7)?;
    let first = if last + 1 >= size { 0 } else { last + 1 };
    let lines = [8, 16].map(|o| s.i(o).cast_unsigned());
    let old = [past(ram, lines[0], size, first, delay, STEP)?, past(ram, lines[1], size, first, delay, STEP)?];
    let new: [[f32; STEP]; 2] = std::array::from_fn(|c| std::array::from_fn(|i| frames.f(8 * i + 4 * c)));
    let f = regs(cpu, banks(cpu)[0]);
    let [mut to, mut loud, mut gain] = [[10, 7], [11, 8], [12, 9]].map(|[a, b]| Each([f[a], f[b]]));
    let [up, down, least, most]: [f32; 4] = k.floats(8);
    let mut out = [0f32; 2 * STEP];
    for i in 0..STEP {
        gain = (to - gain).times(f[5], gain);
        let was = Two::of(|c| ago(&old[c], &new[c], delay, i));
        loud = Two::heard(&frames, i).size().more(loud, loud * f[4] + Each::all(up), loud * down);
        let over = (loud + Each::all(least)).0.map(|x| most / x);
        to = (Each(over) * f[1] - Each::all(f[1]) + Each::all(1.0)) * f[2];
        (was * gain).said(i, &mut out);
    }
    for (new, line) in new.iter().zip(lines) {
        put_line(ram, line, size, first, new);
    }
    let end = (first + STEP - 1) % size;
    s.set(4, end as i32);
    s.put_all(0x98, &[to.0[0], gain.0[0], loud.0[0]]);
    s.put_all(0xcc, &[to.0[1], gain.0[1], loud.0[1]]);
    s.store(ram);
    ram.store_floats(frames.at, &out);
    cpu.r[9] = STEP as u32;
    cpu.r[13] = end as u32;
    Some(Done { pc: 0x894f_b138, steps: 2268 })
}

/// A curve of 128 places and a filter of two poles: `LOOP`, the filter comes first and its resonance glides. `r4` the
/// state, `r7` the samples, `r13` its numbers, `r14` the curve.
pub(super) fn bent<const LOOP: bool>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    if cpu.r[12] as usize != STEP || cpu.r[6] != 0 {
        return None;
    }
    let steps: [f32; 2] = Part::<8>::load(ram, cpu.r[15].wrapping_add(0xc))?.floats(0);
    let k = Part::<0x1c>::load(ram, cpu.r[13])?;
    let (back, gain, slope) = (k.f(8), k.f(0x14), k.f(0x18));
    let curve = Part::<0x200>::load(ram, cpu.r[14])?;
    let frames = in_place(cpu, ram, 7)?;
    let mut s = Part::<0xc4>::load(ram, cpu.r[4])?;
    let places = if LOOP { 0x1c } else { 0x28 };
    let [mut band, mut low, mut slow]: [Two; 3] = both(&s, places);
    let f = regs(cpu, banks(cpu)[0]);
    let (mut much, mut open) = (f[1], f[2]);
    let mut damp = 0.0;
    let mut last = 0i32;
    let mut out = [0f32; 2 * STEP];
    // The curve for what came in, and that it came in.
    let mut curved = |x: Two, much: f32| {
        let at = (x * f[4]).times(gain, Each::all(gain));
        let bent = Two::of(|c| {
            last = at.0[c] as i32;
            let part = at.0[c] - last as f32;
            if last >= 127 {
                curve.f(4 * 127)
            } else if last < 0 {
                curve.f(0)
            } else {
                let [a, b] = curve.floats(4 * last as usize);
                fma(1.0 - part, a, b * part)
            }
        });
        ((at * slope - Each::all(1.0)) * (1.0 - much) + bent * much) * f[5]
    };
    for i in 0..STEP {
        if i % 4 == 0 {
            much += steps[0];
            open += steps[1];
            damp = if LOOP { (1.0 - much) * (1.0 - much) * f[9] + f[10] } else { open };
        }
        let x = Two::heard(&frames, i);
        let x = if LOOP { x } else { curved(x, much) };
        low = band.times(open, low);
        band = if LOOP { x - low - band } else { x - band - low }.times(damp, band);
        let y = if LOOP { curved(low, much) } else { low } - slow;
        slow = y.times(back, slow);
        (y * f[12]).said(i, &mut out);
    }
    put_both(&mut s, places, &[band, low, slow]);
    s.put_all(0xbc, &[much, open]);
    s.store(ram);
    ram.store_floats(frames.at, &out);
    cpu.r[8] = last.cast_unsigned();
    Some(Done { pc: cpu.pr, steps: 3010 })
}

/// A short delay that another sound moves, with the sound itself, each with a gain on its way. `r4` the state, `r5`
/// the sound, `r6` what moves it, `r7` where it goes.
pub(super) fn moving_delay(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const LEN: usize = 0x1f0;
    let k = Part::<12>::load(ram, 0x8952_7d70)?;
    let [near, off, scale]: [f32; 3] = k.floats(0);
    let mut s = Part::<0x34>::load(ram, cpu.r[4])?;
    let last = usize::try_from(s.i(0x30)).ok().filter(|n| *n < LEN)?;
    let first = (last + 1) % LEN;
    let to: [f32; 3] = s.floats(4);
    let mut now: [f32; 3] = s.floats(0x18);
    let by: [f32; 3] = std::array::from_fn(|i| (to[i] - now[i]) * if i == 2 { off } else { near });
    let at = [0x10, 0x14].map(|o| s.i(o).cast_unsigned());
    let mut lines = [Part::<{ 4 * LEN }>::load(ram, at[0])?, Part::<{ 4 * LEN }>::load(ram, at[1])?];
    let sound = Part::<{ STEP * 8 }>::load(ram, cpu.r[5])?;
    let mover = Part::<{ STEP * 8 }>::load(ram, cpu.r[6])?;
    let mut out = [0f32; 2 * STEP];
    for i in 0..STEP {
        let here = (first + i) % LEN;
        for (c, line) in lines.iter_mut().enumerate() {
            let x = sound.f(8 * i + 4 * c);
            line.put(4 * here, x);
            let back = (mover.f(8 * i + 4 * c) + off) * now[0] * scale;
            let n = whole(back);
            let part = back - n as f32;
            let from = (here as i32).wrapping_sub(n);
            let places = [from, from.wrapping_sub(1)].map(|p| if p < 0 { p.wrapping_add(LEN as i32) } else { p });
            let get = |p: i32| usize::try_from(p).ok().filter(|p| *p < LEN).map(|p| line.f(4 * p));
            let y = get(places[1])? * part + get(places[0])? * (1.0 - part);
            out[2 * i + c] = (y + x * now[1]) * now[2];
        }
        for (now, by) in now.iter_mut().zip(by) {
            *now += by;
        }
    }
    for (c, at) in at.into_iter().enumerate() {
        put_line(ram, at, LEN, first, &std::array::from_fn::<f32, STEP, _>(|i| sound.f(8 * i + 4 * c)));
    }
    ram.store_floats(cpu.r[7], &out);
    s.put_all(0x18, &now);
    s.set(0x30, ((first + STEP - 1) % LEN) as i32);
    s.store(ram);
    Some(Done { pc: cpu.pr, steps: 2540 })
}

/// A delay whose new length fades in. `r4` the state, `r7` the samples.
pub(super) fn faded_delay<const C: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const SIZE: usize = 3267;
    /// What a delay reads in a block: entry i and the one after it for frame i.
    type Window = [f32; STEP + 1];
    let frames = in_place(cpu, ram, 7)?;
    let mut s = Part::<0xe8>::load(ram, cpu.r[4])?;
    let lines: [u32; C] = std::array::from_fn(|c| s.i(8 + 8 * c).cast_unsigned());
    let mut low = Each::<C>::of(|c| s.f(0x34 + OTHER * c));
    let share = s.f(0x38);
    // The OS has this only once a block.
    let level = s.f(0xc0) + (s.f(0xa8) - s.f(0xc0)) * s.f(0xc8);
    let (mut old, new) = (s.f(0xbc), s.f(0xd8));
    let (mut part, next, mut fade) = (s.f(0xdc), s.f(0xe0), s.f(0xe4));
    let good = |d: f32| usize::try_from(d as i32).ok().filter(|d| *d < SIZE - 1);
    let (from, to) = (good(old)?, good(new)?);
    let start = usize::try_from(s.i(4).checked_add(1)?).ok().filter(|n| *n <= SIZE)? % SIZE;
    if lines.iter().any(|l| overlap(*l, 4 * SIZE, frames.at, 8 * STEP) || overlap(*l, 4 * SIZE, s.at, 0xe8)) || C == 2 && overlap(lines[0], 4 * SIZE, lines[C - 1], 4 * SIZE) {
        return None;
    }
    let mut window = |line: u32, d: usize| -> Option<Window> {
        let p = (start + 2 * SIZE - d - 1) % SIZE;
        let mut bytes = [0u8; 4 * (STEP + 1)];
        let (a, b) = bytes.split_at_mut(4 * (STEP + 1).min(SIZE - p));
        ram.load_some(line.wrapping_add(4 * p as u32), a)?;
        if !b.is_empty() {
            ram.load_some(line, b)?;
        }
        let bytes = bytes.as_chunks::<4>().0;
        Some(std::array::from_fn(|i| f32::from_le_bytes(bytes[i])))
    };
    let (mut a, mut b) = ([[0f32; STEP + 1]; C], [[0f32; STEP + 1]; C]);
    for (c, line) in lines.into_iter().enumerate() {
        (a[c], b[c]) = (window(line, from)?, window(line, to)?);
    }
    let mut made = [[0f32; STEP]; C];
    let mut out = [0f32; 2 * STEP];
    for i in 0..STEP {
        let pair = |w: &[Window; C]| Each::<C>::of(|c| w[c][i + 1]) * (1.0 - part) + Each::of(|c| w[c][i]) * part;
        let (x, y) = (pair(&a), pair(&b));
        let high = Each::<C>::heard(&frames, i) - low;
        low = high.times(share, low);
        for c in 0..C {
            made[c][i] = high.0[c];
            // A delay shorter than the block hears what the block itself wrote.
            if let Some(w) = a[c].get_mut(i + from + 1) {
                *w = high.0[c];
            }
            if let Some(w) = b[c].get_mut(i + to + 1) {
                *w = high.0[c];
            }
        }
        ((x * (1.0 - fade) + y * fade) * level + high).said(i, &mut out);
        fade += f32::from_bits(0x3b03_126e);
        if fade > 1.0 {
            fade = 1.0;
            old = new;
            part = next;
        }
    }
    for (made, line) in made.iter().zip(lines) {
        put_line(ram, line, SIZE, start, made);
    }
    ram.store_floats(frames.at, &out);
    s.set(4, ((start + STEP - 1) % SIZE) as i32);
    for c in 0..C {
        s.put(0x34 + OTHER * c, low.0[c]);
    }
    s.put_all(0xbc, &[old, level]);
    s.put(0xe4, fade);
    s.store(ram);
    Some(Done { pc: cpu.pr, steps: if C == 1 { 2600 } else { 3160 } })
}

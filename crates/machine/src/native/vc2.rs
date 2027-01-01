//! The vocoder (the second of the two other systems of the OS): its banks of filters, which are most of its work.
//! It has two families, each with its own filters for the voice and for the sound that is to speak.

use super::*;

/// The routine that runs while the OS moves two words at a time.
pub(super) const WIDE: u32 = 0x893c_6894;

/// The most filters of a bank.
const MOST: usize = 72;

/// `N` filters of two poles side by side, which all get the same `d` or that of their channel. Each has its own
/// numbers `k` and remembers `a` and `b`.
#[inline(always)]
fn filters(k: &[[[f32; 4]; 3]], a: &mut [[f32; 4]], b: &mut [[f32; 4]], y: &mut [[f32; 4]], d: [f32; 4]) {
    for (((k, a), b), y) in k.iter().zip(a).zip(b).zip(y) {
        let now: [f32; 4] = std::array::from_fn(|i| fma(k[0][i], d[i], a[i]));
        *a = std::array::from_fn(|i| fma(k[1][i], now[i], b[i]));
        *b = std::array::from_fn(|i| k[2][i] * now[i]);
        *y = now;
    }
}

/// The bands of a sound of two channels: each is the sum of three filters next to each other, and the third is the
/// first of the next band. The low bands have half the frames. `r13` the sound, `r12` how many frames, `r9` the filters' numbers, `r10` to `r7` the bands, `r11` the place in
/// the output; the state and the output are on the stack.
pub(super) fn sound_bands(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    /// The most bands, and the most pairs of filters for them.
    const BANDS: usize = 32;
    const PAIRS: usize = BANDS + 1;
    let bands = usize::try_from(cpu.r[7].wrapping_sub(cpu.r[10]).cast_signed()).ok()?;
    let frames = cpu.r[12] as usize;
    if frames == 0 || frames > STEP || cpu.r[8] != cpu.r[9].wrapping_add(4) || bands == 0 || bands > BANDS {
        return None;
    }
    let count = 2 * bands + 1;
    let places = Part::<8>::load(ram, cpu.r[15])?;
    let (state, output) = (places.i(0).cast_unsigned(), places.i(4).cast_unsigned().wrapping_add(cpu.r[11] << 2));
    let mut sound = [0u8; 8 * STEP];
    ram.load_some(cpu.r[13], &mut sound[..8 * frames])?;
    let mut numbers = [0u8; 24 * PAIRS];
    ram.load_some(cpu.r[9], &mut numbers[..12 * count])?;
    let mut old = [0u8; 8 + 32 * PAIRS];
    let size = 8 + 16 * count;
    ram.load_some(state, &mut old[..size])?;
    let value = |b: &[u8], i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().expect("four bytes"));
    // Two filters together, each for both channels.
    let groups = count.div_ceil(2);
    let (mut k, mut a, mut b) = ([[[0f32; 4]; 3]; PAIRS], [[0f32; 4]; PAIRS], [[0f32; 4]; PAIRS]);
    for n in 0..count {
        for c in 0..2 {
            let (g, i) = (n / 2, 2 * (n % 2) + c);
            for (j, k) in k[g].iter_mut().enumerate() {
                k[i] = value(&numbers, 3 * n + j);
            }
            a[g][i] = value(&old, 2 + 4 * n + c);
            b[g][i] = value(&old, 4 + 4 * n + c);
        }
    }
    let mut was = [value(&old, 0), value(&old, 1)];
    let mut y = [[0f32; 4]; PAIRS];
    ram.fill(output, (bands - 1 << 8) + 8 * frames, |out| {
        for i in 0..frames {
            let x = [value(&sound, 2 * i), value(&sound, 2 * i + 1)];
            let d = [x[0] - was[0], x[1] - was[1]];
            was = x;
            filters(&k[..groups], &mut a[..groups], &mut b[..groups], &mut y[..groups], [d[0], d[1], d[0], d[1]]);
            for (out, y) in out.chunks_mut(256).zip(y.windows(2)) {
                let Some(out) = out[8 * i..].first_chunk_mut::<8>() else { return };
                let y = [y[0][0] + y[0][2] + y[1][0], y[0][1] + y[0][3] + y[1][1]];
                *out = (u64::from(y[0].to_bits()) | u64::from(y[1].to_bits()) << 32).to_le_bytes();
            }
        }
    })?;
    let mut new = [0u8; 8 + 32 * PAIRS];
    let mut put = |i: usize, v: f32| new[4 * i..4 * i + 4].copy_from_slice(&v.to_le_bytes());
    put(0, was[0]);
    put(1, was[1]);
    for n in 0..count {
        for c in 0..2 {
            let (g, i) = (n / 2, 2 * (n % 2) + c);
            put(2 + 4 * n + c, a[g][i]);
            put(4 + 4 * n + c, b[g][i]);
        }
    }
    ram.store_some(state, &new[..size]);
    cpu.r[11] = cpu.r[11].wrapping_add(2 * frames as u32);
    cpu.r[12] = 0;
    cpu.r[13] = cpu.r[13].wrapping_add(8 * frames as u32);
    Some(Done { pc: 0x893f_1e94, steps: frames as u64 * (55 + 68 * bands as u64) })
}

/// The bands of the voice, of two filters each. `r14` the voice, `r10` the state, `r8` the filters' numbers, `r9` to
/// `r7` the bands, `r11` the place in the output.
pub(super) fn voice_bands(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const OUTPUT: u32 = 0x8a1b_c0cc;
    let bands = usize::try_from(cpu.r[7].wrapping_sub(cpu.r[9]).cast_signed()).ok()?;
    let frames = cpu.r[12] as usize;
    if bands == 0 || bands > MOST / 2 || frames == 0 || frames > STEP || cpu.r[13] != 7 {
        return None;
    }
    let output = OUTPUT.wrapping_add(cpu.r[9] << 7).wrapping_add(cpu.r[11] << 2);
    let sound = Part::<{ 4 * STEP }>::load(ram, cpu.r[14])?;
    let mut numbers = [0u8; 12 * MOST];
    ram.load_some(cpu.r[8], &mut numbers[..24 * bands])?;
    let mut old = [0u8; 4 + 8 * MOST];
    let size = 4 + 16 * bands;
    ram.load_some(cpu.r[10], &mut old[..size])?;
    let value = |b: &[u8], i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().expect("four bytes"));
    let groups = bands.div_ceil(2);
    let (mut k, mut a, mut b) = ([[[0f32; 4]; 3]; MOST / 4], [[0f32; 4]; MOST / 4], [[0f32; 4]; MOST / 4]);
    for n in 0..2 * bands {
        for (j, k) in k[n / 4].iter_mut().enumerate() {
            k[n % 4] = value(&numbers, 3 * n + j);
        }
        a[n / 4][n % 4] = value(&old, 1 + 2 * n);
        b[n / 4][n % 4] = value(&old, 2 + 2 * n);
    }
    let mut was = value(&old, 0);
    let mut y = [[0f32; 4]; MOST / 4];
    ram.fill(output, (bands - 1 << 7) + 4 * frames, |out| {
        for i in 0..frames {
            let x = sound.f(4 * i);
            filters(&k[..groups], &mut a[..groups], &mut b[..groups], &mut y[..groups], [x - was; 4]);
            was = x;
            for (out, y) in out.chunks_mut(256).zip(&y[..groups]) {
                for (out, y) in out.chunks_mut(128).zip(y.as_chunks::<2>().0) {
                    let Some(out) = out[4 * i..].first_chunk_mut::<4>() else { return };
                    *out = (y[0] + y[1]).to_le_bytes();
                }
            }
        }
    })?;
    let mut new = [0u8; 4 + 8 * MOST];
    let mut put = |i: usize, v: f32| new[4 * i..4 * i + 4].copy_from_slice(&v.to_le_bytes());
    put(0, was);
    for n in 0..2 * bands {
        put(1 + 2 * n, a[n / 4][n % 4]);
        put(2 + 2 * n, b[n / 4][n % 4]);
    }
    ram.store_some(cpu.r[10], &new[..size]);
    ram.store(cpu.r[15], &cpu.r[7].to_le_bytes());
    cpu.r[11] = cpu.r[11].wrapping_add(frames as u32);
    cpu.r[12] = 0;
    cpu.r[14] = cpu.r[14].wrapping_add(4 * frames as u32);
    Some(Done { pc: 0x893e_db36, steps: frames as u64 * (17 + 31 * bands as u64) })
}

/// One band of the sound as loud as the voice has it, added to both channels of the output. The loudness goes to its
/// target by steps, and each channel's after it. `r6` the band, `r2` the output, `r5` how many frames.
pub(super) fn spoken(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let frames = cpu.r[5] as usize;
    if frames == 0 || frames > STEP {
        return None;
    }
    let mut band = [0u8; 8 * STEP];
    ram.load_some(cpu.r[6], &mut band[..8 * frames])?;
    let mut sum = [0u8; 8 * STEP];
    ram.load_some(cpu.r[2], &mut sum[..8 * frames])?;
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let mut out = [0f32; 2 * STEP];
    let (band, sum) = (band.as_chunks::<4>().0, sum.as_chunks::<4>().0);
    for (i, out) in out[..2 * frames].as_chunks_mut::<2>().0.iter_mut().enumerate() {
        f[6] = fma(f[15] - f[6], f[11], f[6]);
        f[15] += f[13];
        f[9] = fma(f[7] - f[9], f[10], f[9]);
        f[7] += f[1];
        let at = |b: &[[u8; 4]], n: usize| f32::from_le_bytes(b[2 * i + n]);
        out[0] = fma(at(band, 0) * f[6], f[5], at(sum, 0));
        out[1] = fma(at(band, 1) * f[9], f[4], at(sum, 1));
    }
    ram.store_floats(cpu.r[2], &out[..2 * frames]);
    put_regs(cpu, bank, &f);
    cpu.r[2] = cpu.r[2].wrapping_add(8 * frames as u32);
    cpu.r[6] = cpu.r[6].wrapping_add(8 * frames as u32);
    cpu.r[5] = 0;
    Some(Done { pc: 0x893f_2158, steps: 23 * frames as u64 })
}

/// How loud the voice is in each band of the other family, frame by frame: two filters, their peak that falls
/// slowly, and two filters that make it smooth; and after the bands the voice's highest part. `r11` the voice, `r10`
/// how many frames, `r9` the first, `r8` the output, `r14` the bands' state, `r13` that of the highest part.
pub(super) fn loud_bands(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    /// Values a band remembers, and numbers it has.
    const KEPT: usize = 15;
    const NUMBERS: usize = 5;
    const WIDE: usize = 32;
    let frames = cpu.r[10] as usize;
    if frames == 0 || frames > STEP || cpu.r[9] as usize + frames > STEP || cpu.r[12] != 7 {
        return None;
    }
    let at = Part::<8>::load(ram, 0x8994_024c)?;
    let bands = usize::try_from(at.i(4)).ok().filter(|n| (1..WIDE).contains(n))?;
    let voice = Part::<{ 4 * STEP }>::load(ram, cpu.r[11])?;
    let mut numbers = [0u8; 4 * NUMBERS * WIDE];
    ram.load_some(at.i(0).cast_unsigned(), &mut numbers[..4 * NUMBERS * bands])?;
    let mut kept = [0u8; 4 * KEPT * WIDE];
    ram.load_some(cpu.r[14], &mut kept[..4 * KEPT * bands])?;
    let mix: [f32; 2] = Part::<8>::load(ram, 0x8a1b_f1a0)?.floats(0);
    let mut was = Part::<8>::load(ram, 0x8a1b_e154)?;
    let mut high = Part::<0x20>::load(ram, cpu.r[13])?;
    let last: [f32; 9] = Part::<0x24>::load(ram, 0x893e_fb7c)?.floats(0);
    let output = cpu.r[8].wrapping_add(4 * cpu.r[9]);
    ram.fill(output, (bands << 7) + 4 * frames, |_| ())?;
    let f = regs(cpu, banks(cpu)[0]);
    // The values of four bands next to each other.
    let groups = bands.div_ceil(4);
    let value = |b: &[u8], i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().expect("four bytes"));
    let mut k = [[[0f32; 4]; NUMBERS]; WIDE / 4];
    let mut s = [[[0f32; 4]; KEPT]; WIDE / 4];
    for n in 0..bands {
        for (j, k) in k[n / 4].iter_mut().enumerate() {
            k[n % 4] = value(&numbers, NUMBERS * n + j);
        }
        for (j, s) in s[n / 4].iter_mut().enumerate() {
            s[n % 4] = value(&kept, KEPT * n + j);
        }
    }
    let mut out = [[0f32; STEP]; WIDE + 1];
    let all = |f: &dyn Fn(usize) -> f32| -> [f32; 4] { [f(0), f(1), f(2), f(3)] };
    let mut t: [f32; 8] = high.floats(0);
    let [mut before, mut earlier] = was.floats(0);
    for i in 0..frames {
        let x = voice.f(4 * i);
        let d = x - before * f[5] + earlier;
        (earlier, before) = (before, x);
        for ((k, s), out) in k[..groups].iter().zip(&mut s).zip(out.as_chunks_mut::<4>().0) {
            let y = all(&|c| fma(k[0][c], d, s[0][c]));
            s[0] = all(&|c| fma(k[1][c], y[c], s[1][c]));
            s[1] = all(&|c| k[2][c] * y[c]);
            let z = all(&|c| s[2][c] + y[c]);
            s[2] = all(&|c| fma(k[3][c], z[c], s[3][c]));
            s[3] = all(&|c| k[4][c] * z[c]);
            let peak = all(&|c| if s[11][c] > z[c] { s[11][c] * f[2] } else { fma(z[c], f[3], s[11][c] * f[15]) });
            s[11] = peak;
            let soft = all(&|c| fma(peak[c], mix[0], s[12][c] * mix[1]));
            s[12] = soft;
            let (v, w) = (s[8], s[9]);
            let u = all(&|c| fma(w[c], f[11], fma(soft[c], f[1], v[c] * f[10])));
            (s[8], s[9]) = (u, v);
            let y = all(&|c| fma(v[c], f[5], u[c]) + w[c]);
            for (out, y) in out.iter_mut().zip(y) {
                out[i] = y;
            }
        }
        // Two filters of one pole and three of two, one behind the other.
        let y = fma(x, last[1], t[0] * last[0]);
        let z = fma(t[1], last[2], y - t[0]);
        let u = fma(t[3], last[4], fma(t[2], last[3], z - t[1]));
        let v = fma(t[5], last[6], fma(t[4], last[5], u - t[2] * f[5] + t[3]));
        let w = fma(t[7], last[8], fma(t[6], last[7], v - t[4] * f[5] + t[5]));
        out[bands][i] = w - t[6] * f[5] + t[7];
        t = [y, z, u, t[2], v, t[4], w, t[6]];
    }
    for (band, out) in out[..=bands].iter().enumerate() {
        ram.store_floats(output.wrapping_add((band as u32) << 7), &out[..frames]);
    }
    for n in 0..bands {
        for (j, s) in s[n / 4].iter().enumerate() {
            let at = 4 * (KEPT * n + j);
            kept[at..at + 4].copy_from_slice(&s[n % 4].to_le_bytes());
        }
    }
    ram.store_some(cpu.r[14], &kept[..4 * KEPT * bands]);
    was.put_all(0, &[before, earlier]);
    was.store(ram);
    high.put_all(0, &t);
    high.store(ram);
    cpu.r[9] = cpu.r[9].wrapping_add(frames as u32);
    cpu.r[10] = 0;
    cpu.r[11] = cpu.r[11].wrapping_add(4 * frames as u32);
    Some(Done { pc: 0x893e_f9de, steps: frames as u64 * (95 + 72 * bands as u64) })
}

/// One frame of the other family's sound: each band goes through a filter, is made as loud as the voice has it
/// there, and goes through another. `r12` to `r10` the bands, `r9` the frame, `r13` the numbers, `r11` each band's
/// share of the sum in `FR12` and `FR13`; the sound and where the state is are on the stack.
pub(super) fn sound_frame(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const LOUD: u32 = 0x8a1b_e198;
    const MOST: usize = 10;
    let bands = usize::try_from(cpu.r[10].wrapping_sub(cpu.r[12]).cast_signed()).ok()?;
    if bands == 0 || bands > MOST || cpu.r[9] as usize >= STEP || cpu.r[8] != 5 {
        return None;
    }
    let stack = Part::<0x18>::load(ram, cpu.r[15].wrapping_add(0x1c))?;
    let x: [f32; 2] = stack.floats(0x10);
    let state = stack.i(0).cast_unsigned().wrapping_add(96 * cpu.r[12]);
    let scale = Part::<4>::load(ram, 0x893f_2cc0)?.f(0);
    let numbers = Part::<{ 20 * MOST }>::load(ram, cpu.r[13])?;
    let shares = Part::<{ 4 * MOST }>::load(ram, cpu.r[11])?;
    let mut new = [[0u8; 32]; MOST];
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let mut sum = [f[12], f[13]];
    for (n, new) in new[..bands].iter_mut().enumerate() {
        let band = n as u32;
        let s: [f32; 8] = Part::<32>::load(ram, state.wrapping_add(96 * band))?.floats(0);
        let k: [f32; 5] = numbers.floats(20 * n);
        let loud = Part::<4>::load(ram, LOUD.wrapping_add((cpu.r[12] + band) << 7).wrapping_add(4 * cpu.r[9]))?.f(0) * scale;
        let share = shares.f(4 * n);
        let mut now = [0f32; 8];
        for c in 0..2 {
            let y = fma(k[0], x[c], s[c]);
            now[c] = fma(k[1], y, s[2 + c]);
            now[2 + c] = k[2] * y;
            let z = fma(y, loud, s[4 + c]);
            now[4 + c] = fma(k[3], z, s[6 + c]);
            now[6 + c] = k[4] * z;
            sum[c] = fma(z, share, sum[c]);
        }
        for (b, v) in new.as_chunks_mut::<4>().0.iter_mut().zip(now) {
            *b = v.to_le_bytes();
        }
    }
    for (n, new) in new[..bands].iter().enumerate() {
        ram.store(state.wrapping_add(96 * n as u32), new);
    }
    (f[12], f[13]) = (sum[0], sum[1]);
    put_regs(cpu, bank, &f);
    cpu.r[11] = cpu.r[11].wrapping_add(4 * bands as u32);
    cpu.r[13] = cpu.r[13].wrapping_add(20 * bands as u32);
    cpu.r[12] = cpu.r[10];
    cpu.r[14] = state.wrapping_add(96 * (bands as u32 - 1) + 24);
    cpu.pr = 0x893f_2a90;
    Some(Done { pc: 0x893f_2ada, steps: 80 * bands as u64 })
}

/// Where the vocoder has the root of each band's loudest moment, and how many of them.
const ROOTS: u32 = 0x8a1b_d850;
const ROOT_COUNT: usize = 32;

/// One of the vocoder's filters of six poles, in three parts of two, for `C` channels; `v` is what comes in, times the
/// first number. The numbers are those after it, three for each part, and the state is two values for each.
#[inline(always)]
fn six_poles<const C: usize>(k: &[f32], s: &mut [[f32; C]], mut v: [f32; C]) -> [f32; C] {
    for (k, s) in k.as_chunks::<3>().0[..3].iter().zip(s.as_chunks_mut::<2>().0) {
        let [a, b] = *s;
        let w: [f32; C] = std::array::from_fn(|c| fma(k[1], b[c], fma(k[0], a[c], v[c])));
        v = std::array::from_fn(|c| w[c] + fma(k[2], a[c], b[c]));
        *s = [w, a];
    }
    v
}

/// The state of a filter: after where its numbers are, `N` values for each of `C` channels side by side.
struct Poles<const C: usize, const N: usize> {
    at: u32,
    k: [f32; 11],
    s: [[f32; C]; N],
}

impl<const C: usize, const N: usize> Poles<C, N> {
    #[inline(always)]
    fn load(ram: &mut impl Ram, at: u32, numbers: usize) -> Option<Self> {
        let numbers_at = Part::<4>::load(ram, at)?.i(0).cast_unsigned();
        let mut bytes = [0u8; 44];
        ram.load_some(numbers_at, &mut bytes[..4 * numbers])?;
        let mut state = [0u8; 64];
        ram.load_some(at.wrapping_add(4), &mut state[..4 * N * C])?;
        let value = |b: &[u8], i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().expect("four bytes"));
        Some(Self {
            at: at.wrapping_add(4),
            k: std::array::from_fn(|i| value(&bytes, i)),
            s: std::array::from_fn(|n| std::array::from_fn(|c| value(&state, n * C + c))),
        })
    }
    #[inline(always)]
    fn store(&self, ram: &mut impl Ram) {
        ram.store_floats(self.at, self.s.as_flattened());
    }
}

/// Two frames become one: a sound through a filter of six poles, whose every second value stays. `r4` the filter, `r5` the
/// sound, `r6` the output of `M` frames; with `COPY` the sound goes there, and the output to `r7`.
pub(super) fn halve<const C: usize, const M: usize, const COPY: bool>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let mut f = Poles::<C, 6>::load(ram, cpu.r[4], 10)?;
    let mut sound = [0u8; 256];
    let sound = &mut sound[..8 * C * M];
    ram.load_some(cpu.r[5], sound)?;
    let to = cpu.r[if COPY { 7 } else { 6 }];
    ram.load_some(to, &mut [0; 128][..4 * C * M])?;
    if COPY {
        ram.load_some(cpu.r[6], &mut [0; 256][..8 * C * M])?;
    }
    let mut out = [0f32; 32];
    for (i, x) in sound.chunks_exact(4 * C).enumerate() {
        let x: [f32; C] = std::array::from_fn(|c| f.k[0] * f32::from_le_bytes(x[4 * c..4 * c + 4].try_into().expect("four bytes")));
        let y = six_poles(&f.k[1..], &mut f.s, x);
        out[i / 2 * C..][..C].copy_from_slice(&y);
    }
    if COPY {
        ram.store_some(cpu.r[6], sound);
    }
    ram.store_floats(to, &out[..C * M]);
    f.store(ram);
    Some(Done { pc: cpu.pr, steps: (M * if C == 1 { 103 } else { 185 }) as u64 })
}

/// One frame becomes two: each and a zero go through a filter of six poles and another of one. `r4` the filter, `r5`
/// the sound of `M` frames, `r6` another sound of twice as many, which is added. With `LATER`, a frame late, and the sum goes
/// to the left of each frame at `r7` if it has one channel; else it stays at `r6`.
pub(super) fn double<const C: usize, const M: usize, const N: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    // The state has one value more when the other sound comes a frame late.
    let later = N == 8;
    let mut f = Poles::<C, N>::load(ram, cpu.r[4], 11)?;
    let mut sound = [0u8; 128];
    ram.load_some(cpu.r[5], &mut sound[..4 * C * M])?;
    let mut other = [0u8; 256];
    ram.load_some(cpu.r[6], &mut other[..8 * C * M])?;
    let mut out = [0u8; 256];
    // Where a sound of one channel goes, there is the other channel too.
    let wide = if later { 8 } else { 4 * C };
    if later {
        ram.load_some(cpu.r[7], &mut out[..2 * M * wide])?;
    }
    let value = |b: &[u8], i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().expect("four bytes"));
    for i in 0..2 * M {
        let x = std::array::from_fn(|c| if i % 2 == 0 { f.k[0] * value(&sound, i / 2 * C + c) } else { 0.0 });
        let y = six_poles(&f.k[1..], &mut f.s[..6], x);
        for c in 0..C {
            let was = f.s[6][c];
            let w = fma(f.k[10], was, y[c]);
            f.s[6][c] = w;
            let add = value(&other, i * C + c);
            let add = if later { std::mem::replace(&mut f.s[7][c], add) } else { add };
            out[i * wide + 4 * c..][..4].copy_from_slice(&(w + was + add).to_le_bytes());
        }
    }
    ram.store_some(cpu.r[if later { 7 } else { 6 }], &out[..2 * M * wide]);
    f.store(ram);
    Some(Done { pc: cpu.pr, steps: (M * if C == 1 { 118 } else { 212 }) as u64 })
}

/// How loud each band of the voice is: the sum of the squares of its values through a window. `r4` to `r14` the bands,
/// `r13` how many values, `r1` from one place of the window to the next, `r7` the output, `FR6` the scale.
fn loudness(cpu: &mut Cpu, ram: &mut impl Ram, window: u32, voice: u32, pc: u32) -> Option<Done> {
    let bands = usize::try_from(cpu.r[14].wrapping_sub(cpu.r[4]).cast_signed()).ok()?;
    let (n, step) = (cpu.r[13] as usize, cpu.r[1] as usize);
    if bands == 0 || bands > ROOT_COUNT || n == 0 || n > STEP || step % 4 != 0 || step > 32 {
        return None;
    }
    let mut weights = [0u8; 4 + 32 * (STEP - 1)];
    ram.load_some(window, &mut weights[..4 + step * (n - 1)])?;
    let weights: [[u8; 4]; STEP] = std::array::from_fn(|i| if i < n { weights[step * i..][..4].try_into().expect("four bytes") } else { [0; 4] });
    let scale = f32::from_bits(cpu.fr[banks(cpu)[0]][6]);
    let mut sums = [0f32; ROOT_COUNT];
    // Four bands side by side.
    for (g, sums) in sums[..bands].chunks_mut(4).enumerate() {
        let mut values = [[0u8; 4 * STEP]; 4];
        for (b, values) in values[..sums.len()].iter_mut().enumerate() {
            let band = cpu.r[4].wrapping_add((4 * g + b) as u32);
            ram.load_some(voice.wrapping_add(band << 7), &mut values[..4 * n])?;
        }
        let mut sum = [0f32; 4];
        for (i, w) in weights[..n].iter().enumerate() {
            let w = f32::from_le_bytes(*w);
            sum = std::array::from_fn(|b| {
                let v = f32::from_le_bytes(values[b][4 * i..4 * i + 4].try_into().expect("four bytes")) * w;
                fma(v, v, sum[b])
            });
        }
        for (to, sum) in sums.iter_mut().zip(sum) {
            *to = sum * scale;
        }
    }
    let to = |b: usize| cpu.r[7].wrapping_add(0x38 * b as u32);
    for b in 0..bands {
        ram.load::<4>(to(b))?;
    }
    for (b, sum) in sums[..bands].iter().enumerate() {
        ram.store(to(b), &sum.to_le_bytes());
    }
    cpu.r[7] = to(bands);
    cpu.r[4] = cpu.r[14];
    Some(Done { pc, steps: (bands * (11 + 8 * n)) as u64 })
}

pub(super) fn loudness_of_sound(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    loudness(cpu, ram, cpu.r[11], cpu.r[12], 0x893e_da4e)
}

pub(super) fn loudness_of_voice(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    loudness(cpu, ram, cpu.r[12], cpu.r[11], 0x893e_dc5e)
}

/// The loudest of the last moments of each band, and its root. Looks through all of them only when the loudest is
/// too long ago. `r14` the first band, `r12` how many, `r10` the place of the last moment.
pub(super) fn loudest(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const MOMENTS: usize = 14;
    const TABLE: u32 = 0x8a1b_d0cc;
    const MOST: u32 = 0x8a1b_d7d0;
    const AGES: u32 = 0x8a1b_d8d0;
    const LENGTHS: u32 = 0x8956_141c;
    let (first, now) = (cpu.r[14] as usize, cpu.r[10] as usize);
    if cpu.r[12] as usize + first != ROOT_COUNT || cpu.r[12] == 0 || now >= MOMENTS || cpu.r[9] != MOST || cpu.r[8] != MOMENTS as u32 {
        return None;
    }
    if Part::<4>::load(ram, cpu.r[15])?.i(0).cast_unsigned() != TABLE {
        return None;
    }
    let table = Part::<{ 4 * MOMENTS * ROOT_COUNT }>::load(ram, TABLE)?;
    let lengths = Part::<{ 4 * ROOT_COUNT }>::load(ram, LENGTHS)?;
    let mut most = Part::<{ 4 * ROOT_COUNT }>::load(ram, MOST)?;
    let mut ages = Part::<{ 4 * ROOT_COUNT }>::load(ram, AGES)?;
    let mut roots = Part::<{ 4 * ROOT_COUNT }>::load(ram, ROOTS)?;
    if (first..ROOT_COUNT).any(|b| !(1..=MOMENTS as i32).contains(&lengths.i(4 * b))) {
        return None;
    }
    let (mut steps, mut looked) = (0, false);
    for b in first..ROOT_COUNT {
        let moments = |i: usize| table.f(4 * (MOMENTS * b + i));
        steps += 24;
        let mut top = moments(now);
        if top <= most.f(4 * b) || top.is_nan() || most.f(4 * b).is_nan() {
            looked = true;
            let age = ages.i(4 * b);
            ages.set(4 * b, age.wrapping_sub(1));
            if age != 0 {
                continue;
            }
            let length = lengths.i(4 * b) as usize;
            let mut at = (now + 1 + MOMENTS - length) % MOMENTS;
            let mut which = 0;
            top = -1.0;
            for i in 0..length {
                if moments(at) > top {
                    (top, which) = (moments(at), i);
                }
                at = if at + 1 == MOMENTS { 0 } else { at + 1 };
            }
            ages.set(4 * b, which as i32);
            steps += 20 + 12 * length as u64;
        }
        most.put(4 * b, top);
        roots.put(4 * b, top.sqrt());
    }
    most.store(ram);
    ages.store(ram);
    roots.store(ram);
    if looked {
        cpu.r[11] = AGES;
    }
    cpu.r[12] = 0;
    cpu.r[13] = 4 * (ROOT_COUNT as u32 - 1);
    cpu.r[14] = ROOT_COUNT as u32;
    Some(Done { pc: 0x893e_ddce, steps })
}

/// The output as whole numbers.
pub(super) fn whole(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const FROM: u32 = 0x8999_8e20;
    const TO: u32 = 0x8998_a080;
    let from: [u8; 1024] = ram.load(FROM)?;
    let mut to: [u8; 1024] = ram.load(TO)?;
    for (to, from) in to.as_chunks_mut::<4>().0.iter_mut().zip(from.as_chunks::<4>().0) {
        let v = f32::from_le_bytes(*from);
        *to = if v.is_nan() { i32::MIN } else { v as i32 }.to_le_bytes();
    }
    ram.store_some(TO, &to);
    Some(Done { pc: cpu.pr, steps: 2100 })
}

/// The output's way to where the effects chip gets it, when there is nothing to add.
pub(super) fn hand_over(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const FROM: u32 = 0x8998_a080;
    if Part::<4>::load(ram, 0x8998_a498)?.i(0) != 0 {
        return None;
    }
    let to = 0x8cc3_f000u32.wrapping_add(Part::<4>::load(ram, 0x8998_9cf0)?.i(0).cast_unsigned() << 10);
    let bytes: [u8; 1024] = ram.load(FROM)?;
    ram.load::<1024>(to)?;
    ram.store_some(to, &bytes);
    Some(Done { pc: cpu.pr, steps: 1450 })
}

/// What came from the effects chip, without the half of it that is not used. `r11` the block, `r10` how many.
pub(super) fn take_over(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let blocks = cpu.r[10];
    if blocks == 0 || blocks > 8 || cpu.r[12] != 5 || cpu.r[13] != 1 {
        return None;
    }
    let places = |b: u32| (cpu.r[9].wrapping_add((cpu.r[11] + b) << 6), cpu.r[8].wrapping_add((cpu.r[11] + b) << 7));
    for b in 0..blocks {
        ram.load::<64>(places(b).0)?;
        ram.load::<128>(places(b).1)?;
    }
    for b in 0..blocks {
        let (to, from) = places(b);
        let from: [u8; 128] = ram.load(from)?;
        let mut bytes = [0u8; 64];
        for (to, from) in bytes.as_chunks_mut::<16>().0.iter_mut().zip(from.as_chunks::<32>().0) {
            to.copy_from_slice(&from[..16]);
        }
        ram.store(to, &bytes);
    }
    cpu.r[14] = places(blocks - 1).0;
    cpu.r[11] += blocks;
    cpu.r[10] = 0;
    Some(Done { pc: 0x8939_61d2, steps: 88 * u64::from(blocks) })
}

/// The inputs as numbers, and silence where the outputs are added up. `r6` the inputs, `r13` the first, `r7` the second,
/// `r1` and `r12` the outputs, `r5` how many frames, `FR9` the scale.
pub(super) fn inputs(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let n = cpu.r[5] as usize;
    let f = regs(cpu, banks(cpu)[0]);
    if n == 0 || n > STEP || f[14] != 0.0 || f[14].is_sign_negative() {
        return None;
    }
    let mut from = [0u8; 32 * STEP];
    ram.load_some(cpu.r[6], &mut from[..32 * n])?;
    for at in [cpu.r[13], cpu.r[7]] {
        ram.load_some(at, &mut [0; 4 * STEP][..4 * n])?;
    }
    ram.load_some(cpu.r[1], &mut [0; 8 * STEP][..8 * n])?;
    let mut others = [0u8; 8 * STEP];
    ram.load_some(cpu.r[12], &mut others[..8 * n])?;
    let value = |i: usize, o: usize| i32::from_le_bytes(from[32 * i + o..32 * i + o + 4].try_into().expect("four bytes"));
    let (mut a, mut b) = ([0f32; STEP], [0f32; STEP]);
    for (i, (a, b)) in a[..n].iter_mut().zip(&mut b).enumerate() {
        *a = value(i, 4) as f32 * f[9];
        *b = value(i, 0x14) as f32 * f[9];
        others[8 * i + 4..8 * i + 8].copy_from_slice(&[0; 4]);
    }
    ram.store_some(cpu.r[1], &[0; 8 * STEP][..8 * n]);
    ram.store_some(cpu.r[12], &others[..8 * n]);
    ram.store_floats(cpu.r[13], &a[..n]);
    ram.store_floats(cpu.r[7], &b[..n]);
    let n = n as u32;
    cpu.r[1] = cpu.r[1].wrapping_add(8 * n);
    cpu.r[6] = cpu.r[6].wrapping_add(32 * n);
    cpu.r[7] = cpu.r[7].wrapping_add(4 * n);
    cpu.r[12] = cpu.r[12].wrapping_add(8 * n);
    cpu.r[13] = cpu.r[13].wrapping_add(4 * n);
    cpu.r[4] = cpu.r[4].wrapping_sub(n);
    cpu.r[5] = 0;
    Some(Done { pc: 0x893b_189a, steps: 21 * u64::from(n) })
}

/// The voice and the vocoder's sound in the frames of the output, each as loud as its level, which moves. `r2` the voice,
/// `r4` the sound, `r6` the output, `r5` how many frames.
pub(super) fn levels(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let n = cpu.r[5] as usize;
    if n == 0 || n > STEP {
        return None;
    }
    let (mut voice, mut sound) = ([0u8; 4 * STEP], [0u8; 8 * STEP]);
    ram.load_some(cpu.r[2], &mut voice[..4 * n])?;
    ram.load_some(cpu.r[4], &mut sound[..8 * n])?;
    let mut out = [0u8; 32 * STEP];
    ram.load_some(cpu.r[6], &mut out[..32 * n])?;
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let value = |b: &[u8], i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().expect("four bytes"));
    for (i, out) in out.as_chunks_mut::<32>().0[..n].iter_mut().enumerate() {
        let x = value(&voice, i);
        let all = [x * f[6], x * f[6], x * f[7], f[14], value(&sound, 2 * i) * f[9], value(&sound, 2 * i + 1) * f[9]];
        for (to, v) in out.as_chunks_mut::<4>().0.iter_mut().zip(all) {
            *to = v.to_le_bytes();
        }
        f[6] += f[4];
        f[7] += f[5];
        f[9] += f[0];
    }
    ram.store_some(cpu.r[6], &out[..32 * n]);
    put_regs(cpu, bank, &f);
    let n = n as u32;
    cpu.r[2] = cpu.r[2].wrapping_add(4 * n);
    cpu.r[4] = cpu.r[4].wrapping_add(8 * n);
    cpu.r[6] = cpu.r[6].wrapping_add(32 * n);
    cpu.r[5] = 0;
    Some(Done { pc: 0x893b_1bb6, steps: 28 * u64::from(n) })
}

/// Zeroes in the place of what is no number. `r4` the voice, `r1` its copy, which is looked at as well (`r5`), `r6`
/// twice as many values of the sound; `r7` how many, `r14` the first that is none.
pub(super) fn numbers_only(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let n = cpu.r[7] as usize;
    if n == 0 || n > STEP || cpu.r[13] != 0 || cpu.r[5] != cpu.r[1] {
        return None;
    }
    let (mut voice, mut sound) = ([0u8; 4 * STEP], [0u8; 8 * STEP]);
    ram.load_some(cpu.r[4], &mut voice[..4 * n])?;
    ram.load_some(cpu.r[6], &mut sound[..8 * n])?;
    ram.load_some(cpu.r[1], &mut [0; 4 * STEP][..4 * n])?;
    let most = cpu.r[14].cast_signed();
    let mut wrong = false;
    for v in sound.as_chunks_mut::<4>().0 {
        if i32::from_le_bytes(*v) > most {
            *v = [0; 4];
            wrong = true;
        }
    }
    for v in voice.as_chunks_mut::<4>().0 {
        if i32::from_le_bytes(*v) > most {
            *v = [0; 4];
        }
    }
    ram.store_some(cpu.r[1], &voice[..4 * n]);
    if wrong {
        ram.store_some(cpu.r[6], &sound[..8 * n]);
    }
    let m = n as u32;
    cpu.r[1] = cpu.r[1].wrapping_add(4 * m);
    cpu.r[4] = cpu.r[4].wrapping_add(4 * m);
    cpu.r[5] = cpu.r[1];
    cpu.r[6] = cpu.r[6].wrapping_add(8 * m);
    cpu.r[7] = 0;
    Some(Done { pc: 0x893b_1b3a, steps: 17 * n as u64 })
}

/// How high the voice is: three filters of two poles one behind the other, the most of what comes out of the
/// second, and how often the third goes through zero. `r4` the voice, `r2` how many frames; the numbers are on the stack.
pub(super) fn height(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let n = cpu.r[2] as usize;
    if n == 0 || n > STEP {
        return None;
    }
    let mut voice = [0u8; 4 * STEP];
    ram.load_some(cpu.r[4], &mut voice[..4 * n])?;
    let k: [f32; 16] = Part::<64>::load(ram, cpu.r[15])?.floats(0);
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    // Where the filters' states are, the most, how often, the limit and the last that was over it.
    let places = [9, 10, 11, 12, 13, 14, 7, 1, 5, 6].map(|r| cpu.r[r]);
    for at in places {
        ram.load::<4>(at)?;
    }
    let low = Part::<4>::load(ram, cpu.r[8])?.f(0);
    let mut count = Part::<4>::load(ram, cpu.r[1])?.f(0);
    let (mut limit, mut last) = (Part::<4>::load(ram, cpu.r[5])?.f(0), Part::<4>::load(ram, cpu.r[6])?.f(0));
    let (mut s, mut most) = ([f[15], f[11], f[3], f[10], f[2], f[14]], f[1]);
    let (mut higher, mut crossed) = (false, false);
    for x in voice[..4 * n].as_chunks::<4>().0 {
        let x = f32::from_le_bytes(*x);
        let y = fma(x, k[0], s[0]);
        s[0] = fma(y, k[2], fma(x, k[1], s[1]));
        s[1] = fma(x, k[3], y * k[4]);
        let z = fma(y, k[5], s[2]);
        s[2] = fma(z, k[7], fma(y, k[6], s[3]));
        s[3] = fma(y, k[8], z * k[9]);
        let size = if f[5] > z { -z } else { z };
        if size > most {
            most = size;
            higher = true;
        }
        let w = fma(z, k[10], s[4]);
        s[4] = fma(w, k[12], fma(z, k[11], s[5]));
        s[5] = fma(z, k[13], w * k[14]);
        let side = if w > limit { k[15] } else { low };
        if f[5] > last * side {
            count += 1.0;
            crossed = true;
        }
        (limit, last) = (side, side);
    }
    for (at, v) in places.into_iter().zip(s) {
        ram.store(at, &v.to_le_bytes());
    }
    if higher {
        ram.store(cpu.r[7], &most.to_le_bytes());
    }
    if crossed {
        ram.store(cpu.r[1], &count.to_le_bytes());
    }
    ram.store(cpu.r[5], &limit.to_le_bytes());
    ram.store(cpu.r[6], &last.to_le_bytes());
    [f[15], f[11], f[3], f[10], f[2], f[14]] = s;
    f[1] = most;
    put_regs(cpu, bank, &f);
    cpu.r[4] = cpu.r[4].wrapping_add(4 * n as u32);
    cpu.r[2] = 0;
    Some(Done { pc: 0x893e_d23e, steps: 100 * n as u64 })
}

/// Two filters that follow the voice's height one behind the other. `r14` the voice, `r7` how many frames, `r1` the
/// output; `r9` to `r13` and `r6` where their numbers and states are.
pub(super) fn follow(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let n = cpu.r[7] as usize;
    if n == 0 || n > STEP {
        return None;
    }
    let mut voice = [0u8; 4 * STEP];
    ram.load_some(cpu.r[14], &mut voice[..4 * n])?;
    ram.load_some(cpu.r[1], &mut [0; 4 * STEP][..4 * n])?;
    let mut at = |r: usize| Some(Part::<4>::load(ram, cpu.r[r])?.f(0));
    let (k, l) = (at(11)?, at(9)?);
    let (mut a, mut b, mut c, mut d) = (at(10)?, at(12)?, at(6)?, at(13)?);
    let mut out = [0f32; STEP];
    for (out, x) in out.iter_mut().zip(voice[..4 * n].as_chunks::<4>().0) {
        a = fma(b, k, a);
        let x = f32::from_le_bytes(*x) - (b + a);
        b = fma(k, x, b);
        c = fma(d, l, c);
        let x = x - (d + c);
        d = fma(x, l, d);
        *out = c;
    }
    for (r, v) in [(10, a), (12, b), (6, c), (13, d)] {
        ram.store(cpu.r[r], &v.to_le_bytes());
    }
    ram.store_floats(cpu.r[1], &out[..n]);
    cpu.r[1] = cpu.r[1].wrapping_add(4 * n as u32);
    cpu.r[14] = cpu.r[14].wrapping_add(4 * n as u32);
    cpu.r[7] = 0;
    Some(Done { pc: 0x893e_e324, steps: 32 * n as u64 })
}

/// The sound's bands as loud as the voice has them, in one. For each band: how loud it is to be, from the voice's
/// bands that it follows, and where it goes from there; then it is added to both channels of the output as `spoken`
/// does it. `r9` the first band, `r10` the vocoder, `r8` the place of the band's share; the rest is on the stack.
pub(super) fn shares(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const LIST: usize = 4 * ROOT_COUNT;
    let stack = Part::<0x38>::load(ram, cpu.r[15])?;
    let (first, me) = (cpu.r[9] as usize, cpu.r[10]);
    let (frames, bands) = (stack.i(4) as usize, stack.i(8) as usize);
    if first >= bands || bands > ROOT_COUNT || frames == 0 || frames > STEP {
        return None;
    }
    let roots = Part::<LIST>::load(ram, ROOTS)?;
    // The value between two bands.
    let root = |at: f32| -> Option<f32> {
        let whole = at as i32;
        let part = at - whole as f32;
        Some(if whole >= ROOT_COUNT as i32 - 1 {
            roots.f(4 * (ROOT_COUNT - 1))
        } else {
            let i = usize::try_from(whole).ok()?;
            fma(roots.f(4 * i + 4), part, roots.f(4 * i) * (1.0 - part))
        })
    };
    let list = |i: usize| stack.i(i).cast_unsigned();
    let follows = [Part::<LIST>::load(ram, list(0x14))?, Part::<LIST>::load(ram, list(0x20))?];
    let mut to = [Part::<LIST>::load(ram, list(0x18))?, Part::<LIST>::load(ram, list(0x24))?];
    let mut now = [Part::<LIST>::load(ram, list(0x1c))?, Part::<LIST>::load(ram, list(0x28))?];
    let mut after = [Part::<LIST>::load(ram, list(0x2c))?, Part::<LIST>::load(ram, list(0x30))?];
    let level = Part::<LIST>::load(ram, list(0x34))?;
    let downs = Part::<{ LIST + 4 }>::load(ram, me.wrapping_add(0x2cbc))?;
    let more = Part::<0x20>::load(ram, me.wrapping_add(0x2d4c))?;
    let (rate, scale, up) = (stack.f(0x10), stack.f(0xc), downs.f(0));
    let speed = [more.f(0x1c), Part::<4>::load(ram, me.wrapping_add(0x2d6c))?.f(0)];
    let share = [0, 4].map(|i| more.i(i).cast_unsigned().wrapping_add(cpu.r[8]));
    let share = [Part::<LIST>::load(ram, share[0])?, Part::<LIST>::load(ram, share[1])?];
    let mut bytes = [0u8; 8 * STEP];
    ram.load_some(list(0), &mut bytes[..8 * frames])?;
    let mut sum = [[0f32; 2]; STEP];
    let pair = |b: &[u8; 8]| {
        let b = u64::from_le_bytes(*b);
        [f32::from_bits(b as u32), f32::from_bits((b >> 32) as u32)]
    };
    for (s, b) in sum.iter_mut().zip(bytes.as_chunks::<8>().0) {
        *s = pair(b);
    }
    for n in first..bands {
        let o = 4 * n;
        let down = downs.f(4 + o);
        let (mut a, mut b, mut step, mut part, mut loud) = ([0f32; 2], [0f32; 2], [0f32; 2], [0f32; 2], [0f32; 2]);
        for c in 0..2 {
            let new = fma(speed[1], to[c].f(o), speed[0] * root(follows[c].f(o))?);
            to[c].put(o, new);
            (a[c], b[c]) = (now[c].f(o), after[c].f(o));
            step[c] = (new - a[c]) * rate;
            part[c] = if a[c] > b[c] { up } else { down } * scale;
            loud[c] = level.f(o) * share[c].f(o - 4 * first);
        }
        ram.load_some(me.wrapping_add(0x24).wrapping_add((n as u32) << 8), &mut bytes[..8 * frames])?;
        for (s, x) in sum[..frames].iter_mut().zip(bytes.as_chunks::<8>().0) {
            let x = pair(x);
            for c in 0..2 {
                b[c] = fma(a[c] - b[c], part[c], b[c]);
                a[c] += step[c];
                s[c] = fma(x[c] * b[c], loud[c], s[c]);
            }
        }
        for c in 0..2 {
            now[c].put(o, a[c]);
            after[c].put(o, b[c]);
        }
    }
    ram.store_floats(list(0), sum[..frames].as_flattened());
    for part in [to, now, after].as_flattened() {
        part.store(ram);
    }
    // As the last band leaves them; the caller gets its own back right after this.
    let o = 4 * (bands as u32 - 1);
    cpu.r[8] = cpu.r[8].wrapping_add(4 * (bands - first) as u32);
    cpu.r[9] = bands as u32;
    cpu.r[11] = list(0x34);
    cpu.r[12] = list(0x1c).wrapping_add(o);
    cpu.r[13] = o;
    cpu.r[14] = list(0x28).wrapping_add(o);
    Some(Done { pc: 0x893f_216e, steps: (bands - first) as u64 * (165 + 23 * frames as u64) })
}

/// The output gets a channel's sound, whose loudness moves by steps. `r6` the output, `r5` the sound, `r2` how many
/// frames are left, `r14` the channel, which has the steps, `FR6` and `FR7` the loudness of each side.
pub(super) fn mixed_in(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let frames = cpu.r[2] as usize;
    if frames == 0 || frames > STEP {
        return None;
    }
    let mut bytes = [0u8; 8 * STEP];
    let bytes = &mut bytes[..8 * frames];
    ram.load_some(cpu.r[5], bytes)?;
    let steps: [f32; 2] = Part::<8>::load(ram, cpu.r[14].wrapping_add(0x68))?.floats(0);
    let mut sum = [0u8; 8 * STEP];
    ram.load_some(cpu.r[6], &mut sum[..8 * frames])?;
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let mut out = [0f32; 2 * STEP];
    let both = bytes.as_chunks::<8>().0.iter().zip(sum.as_chunks::<8>().0);
    for (out, (x, sum)) in out.as_chunks_mut::<2>().0.iter_mut().zip(both) {
        let at = |b: &[u8; 8], c: usize| f32::from_le_bytes(b.as_chunks::<4>().0[c]);
        *out = [fma(at(x, 0), f[6], at(sum, 0)), fma(at(x, 1), f[7], at(sum, 1))];
        f[6] += steps[0];
        f[7] += steps[1];
    }
    ram.store_floats(cpu.r[6], &out[..2 * frames]);
    put_regs(cpu, bank, &f);
    cpu.r[5] = cpu.r[5].wrapping_add(8 * frames as u32);
    cpu.r[6] = cpu.r[6].wrapping_add(8 * frames as u32);
    (cpu.r[0], cpu.r[2]) = (0x6c, 0);
    Some(Done { pc: 0x893b_26ce, steps: 19 * frames as u64 })
}

/// The meters: the highest of 32 frames at each of the three inputs. `r4` what has them, `r5` the frames.
pub(super) fn meters(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let frames = Part::<{ 16 * STEP }>::load(ram, cpu.r[5])?;
    let mut most = Part::<12>::load(ram, cpu.r[4].wrapping_add(0x140))?;
    let mut m: [i32; 3] = std::array::from_fn(|i| most.i(4 * i));
    for frame in frames.bytes.as_chunks::<16>().0 {
        let [_, a, b, c] = std::array::from_fn(|i| i32::from_le_bytes(frame.as_chunks::<4>().0[i]).wrapping_abs());
        m = [m[0].max(b), m[1].max(a).max(c), m[2].max(c)];
    }
    for (i, m) in m.into_iter().enumerate() {
        most.set(4 * i, m);
    }
    most.store(ram);
    Some(Done { pc: cpu.pr, steps: 1060 })
}

/// Two sounds of two channels in one, each as loud as its level, which goes a part of the way to where it is to be
/// after that. `r4` the levels, `r5` and `r6` the sounds, `r7` the output.
pub(super) fn two_in_one(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let mut l = Part::<0x2c>::load(ram, cpu.r[4])?;
    let a = Part::<{ 8 * STEP }>::load(ram, cpu.r[5])?;
    let b = Part::<{ 8 * STEP }>::load(ram, cpu.r[6])?;
    let part = Part::<4>::load(ram, 0x893e_4670)?.f(0);
    Part::<{ 8 * STEP }>::load(ram, cpu.r[7])?;
    let now: [f32; 4] = l.floats(0x1c);
    let mut out = [0f32; 2 * STEP];
    for (i, out) in out.iter_mut().enumerate() {
        *out = b.f(4 * i) * now[2 + i % 2] + a.f(4 * i) * now[i % 2];
    }
    ram.store_floats(cpu.r[7], &out);
    for (i, now) in now.into_iter().enumerate() {
        l.put(0x1c + 4 * i, fma(part, l.f(4 + 4 * i) - now, now));
    }
    l.store(ram);
    Some(Done { pc: cpu.pr, steps: 16 * 15 + 30 })
}

/// How often the voice goes through zero: looks for the next time. `r14` the voice, `r13` how many frames, `FR14` the
/// last value. Stops where the OS has something to do about it.
pub(super) fn through_zero(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let frames = cpu.r[13] as usize;
    let bank = banks(cpu)[0];
    if frames == 0 || frames > STEP || cpu.r[12] != 0x19 || cpu.fr[bank][15] != 0 {
        return None;
    }
    let mut state = Part::<0x14c>::load(ram, 0x899d_9bd0)?;
    const MOST: usize = 0xa8;
    const COUNTS: [usize; 3] = [0xf0, 0xf8, 0xfc];
    let mut voice = [0u8; 4 * STEP];
    ram.load_some(cpu.r[14], &mut voice[..4 * frames])?;
    let few = state.i(0x144) <= 0x19;
    let mut last = f32::from_bits(cpu.fr[bank][14]);
    let mut done = 0;
    let mut pc = 0x893e_e482;
    let mut before = last;
    for x in voice[..4 * frames].as_chunks::<4>().0 {
        let x = f32::from_le_bytes(*x);
        before = std::mem::replace(&mut last, x);
        done += 1;
        let high = x.abs();
        if high > state.f(MOST) {
            state.put(MOST, high);
            if high > state.f(MOST + 8) {
                state.put(MOST + 8, high);
            }
        }
        for o in COUNTS {
            state.set(o, state.i(o).wrapping_add(1));
        }
        if !(state.f(0x10c) > state.i(COUNTS[0]) as f32) {
            state.set(4, state.i(0));
        }
        if few && (0.0 > x) != (0.0 > before) {
            pc = if 0.0 > x { 0x893e_e474 } else { 0x893e_e3ba };
            break;
        }
    }
    state.store(ram);
    cpu.fr[bank][4] = before.to_bits();
    cpu.fr[bank][14] = last.to_bits();
    cpu.r[14] = cpu.r[14].wrapping_add(4 * done);
    // The OS counts down after what it does there.
    cpu.r[13] -= done - u32::from(pc != 0x893e_e482);
    Some(Done { pc, steps: 33 * u64::from(done) })
}

/// How many of the voice's ways through zero go further than `FR7`. `r4` the voice, `r5` how many frames, `FR9` the
/// last value that did, `r2` the count.
pub(super) fn wide_ways(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let frames = cpu.r[5] as usize;
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    if frames == 0 || frames > STEP || f[15] != 0.0 {
        return None;
    }
    let mut voice = [0u8; 4 * STEP];
    ram.load_some(cpu.r[4], &mut voice[..4 * frames])?;
    for x in voice[..4 * frames].as_chunks::<4>().0 {
        f[6] = f32::from_le_bytes(*x);
        if 0.0 > f[6] * f[9] && f[6].abs() > f[7] {
            cpu.r[2] += 1;
        }
        f[9] = f[6];
    }
    put_regs(cpu, bank, &f);
    cpu.r[4] = cpu.r[4].wrapping_add(4 * frames as u32);
    cpu.r[5] = 0;
    Some(Done { pc: 0x893e_e4b4, steps: 10 * frames as u64 })
}

/// A voice's last filter and, when it is on, its two echoes one behind the other. `r12` the sound, `r14` how many
/// frames are left, `r7` the output of two channels.
pub(super) fn with_echoes(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    /// The lines, a place for each frame, which goes down; how far they reach, and what they have a second time.
    const LINES: [u32; 2] = [0x8a0f_882c, 0x8a15_a2ac];
    const LENGTHS: [u32; 2] = [0x460, 0x288];
    const AGAIN: u32 = 0x3_0d40;
    const PLACES: i32 = 0xc350;
    let frames = cpu.r[14] as usize;
    let r = &cpu.r;
    if frames == 0 || frames > STEP || [r[8], r[9], r[10], r[11]] != [PLACES as u32, LENGTHS[1], LENGTHS[0], AGAIN] {
        return None;
    }
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let mut now = Part::<4>::load(ram, 0x899d_99d8)?;
    let mut kept = Part::<8>::load(ram, 0x899d_9a60)?;
    let on = Part::<4>::load(ram, 0x899d_997c)?.i(0) != 0;
    let mut place = Part::<8>::load(ram, 0x8993_fe58)?;
    let last = place.f(4);
    let mut sound = [0u8; 4 * STEP];
    ram.load_some(cpu.r[12], &mut sound[..4 * frames])?;
    let mut out = [0u8; 8 * STEP];
    ram.load_some(cpu.r[7], &mut out[..8 * frames])?;
    // The values in the order of their places, so the last frame has the first.
    let first = place.i(0) - frames as i32 + 1;
    let mut past = [[0u8; 4 * STEP]; 2];
    let at = |line: usize| LINES[line].wrapping_add(4 * first as u32);
    if on {
        // Round the end: the OS does it.
        if first < 1 || place.i(0) >= PLACES {
            return None;
        }
        for (i, past) in past.iter_mut().enumerate() {
            ram.load_some(at(i).wrapping_add(LENGTHS[i]), &mut past[..4 * frames])?;
            let mut there = [0u8; 4 * STEP];
            ram.load_some(at(i), &mut there[..4 * frames])?;
            ram.load_some(at(i).wrapping_add(AGAIN), &mut there[..4 * frames])?;
        }
    }
    let mut new = [[0f32; STEP]; 2];
    let mut mixed = [0f32; 2 * STEP];
    let value = |b: &[u8], i: usize| f32::from_le_bytes(b.as_chunks::<4>().0[i]);
    let [mut low, mut slow]: [f32; 2] = kept.floats(0);
    let mut loud = now.f(0);
    for i in 0..frames {
        loud = fma(f[11] - loud, f[2], loud);
        slow = fma(low, f[4], slow);
        let y = value(&sound, i) * loud - fma(low, f[1], slow);
        low = fma(y, f[4], low);
        f[6] = y;
        if on {
            let j = frames - 1 - i;
            let (a, b) = (value(&past[0], j), value(&past[1], j));
            let x = f[10] - a * f[5] + y;
            let z = f[10] - b * f[5] + fma(x, f[5], a);
            (new[0][j], new[1][j]) = (x, z);
            f[6] = fma(z, f[5], b);
        }
        let all = f[3] * f[6];
        for c in 0..2 {
            mixed[2 * i + c] = fma(value(&out, 2 * i + c), last, all);
        }
    }
    if on {
        for (i, new) in new.iter().enumerate() {
            ram.store_floats(at(i), &new[..frames]);
            ram.store_floats(at(i).wrapping_add(AGAIN), &new[..frames]);
        }
        place.set(0, first - 1);
        place.store(ram);
        cpu.r[13] = (first - 1).cast_unsigned();
    }
    ram.store_floats(cpu.r[7], &mixed[..2 * frames]);
    now.put(0, loud);
    now.store(ram);
    kept.put_all(0, &[low, slow]);
    kept.store(ram);
    put_regs(cpu, bank, &f);
    cpu.r[7] = cpu.r[7].wrapping_add(8 * frames as u32);
    cpu.r[12] = cpu.r[12].wrapping_add(4 * frames as u32);
    cpu.r[14] = 0;
    Some(Done { pc: 0x893e_d862, steps: frames as u64 * if on { 74 } else { 37 } })
}

/// A recorded sound of `C` channels at its speed, with a line between two of its values. `r7` the sound, `r8` the
/// place and `FR8` what is on top of it, `FR9` the speed, `r3` the last place and `r6` how long a round of it is,
/// `r9` how many frames, `r4` the output; `FR14` the loudness on its way to `FR13`, `FR15` another. Stops where the
/// sound ends or goes backwards.
pub(super) fn played<const C: usize>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let frames = cpu.r[9] as usize;
    let pairs = cpu.fpscr & 1 << 20 != 0;
    if frames == 0 || frames > 2 * STEP || pairs != (C == 2) {
        return None;
    }
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let [end, last, round] = [cpu.r[1], cpu.r[3], cpu.r[6]].map(u32::cast_signed);
    // With two channels the round is in values, and a place is one of a frame.
    let most = if C == 2 { cpu.r[14].cast_signed() } else { last };
    let mut place = cpu.r[8].cast_signed();
    Part::<4>::load(ram, cpu.r[4])?;
    Part::<4>::load(ram, cpu.r[4].wrapping_add(8 * frames as u32 - 4))?;
    let mut out = [0f32; 4 * STEP];
    let mut done = 0;
    while done < frames {
        if last > end && place >= end || C == 2 && place >= last || place < 0 {
            break;
        }
        let from = cpu.r[7].wrapping_add((2 * C as u32).wrapping_mul(place.cast_unsigned()));
        let mut next = place + 1;
        if C == 1 && next > last {
            next -= round;
        }
        let to = cpu.r[7].wrapping_add((2 * C as u32).wrapping_mul(next.cast_unsigned()));
        let Some((a, b)) = ram.load::<4>(from).zip(ram.load::<4>(to)) else { break };
        let value = |b: &[u8; 4], c: usize| i32::from(i16::from_le_bytes([b[2 * c], b[2 * c + 1]]));
        let part = f[8];
        let y: [f32; C] = std::array::from_fn(|c| {
            let (a, b) = (value(&a, c), value(&b, c));
            fma((b - a) as f32, part, a as f32) * f[14] * f[15]
        });
        out[2 * done] = y[0];
        out[2 * done + 1] = y[C - 1];
        f[8] += f[9];
        let whole = f[8] as i32;
        f[8] -= whole as f32;
        let old = place;
        place = place.wrapping_add(whole);
        while place > most {
            if round <= 0 {
                return None;
            }
            place -= round;
        }
        f[14] = fma(f[12], f[13] - f[14], f[14]);
        if C == 1 {
            cpu.r[11] = 2 * old.cast_unsigned();
            cpu.r[12] = 2 * next.cast_unsigned();
            cpu.r[13] = (value(&b, 0) - value(&a, 0)).cast_unsigned();
            cpu.r[14] = value(&a, 0).cast_unsigned();
        } else {
            cpu.r_bank[0] = old.cast_unsigned();
            cpu.r[11] = 4 * old.cast_unsigned() + 6;
            cpu.r[12] = value(&a, 1).cast_unsigned();
            cpu.r[13] = (value(&b, 1) - value(&a, 1)).cast_unsigned();
        }
        done += 1;
    }
    if done == 0 {
        return None;
    }
    ram.store_floats(cpu.r[4], &out[..2 * done.min(STEP)]);
    if done > STEP {
        ram.store_floats(cpu.r[4].wrapping_add(8 * STEP as u32), &out[2 * STEP..2 * done]);
    }
    put_regs(cpu, bank, &f);
    cpu.r[4] = cpu.r[4].wrapping_add(8 * done as u32);
    cpu.r[8] = place.cast_unsigned();
    cpu.r[9] -= done as u32;
    let pc = match (done == frames, C) {
        (true, 2) => 0x893c_6a5c,
        (true, _) => 0x893c_64e4,
        (false, 2) => 0x893c_6894,
        (false, _) => 0x893c_644c,
    };
    Some(Done { pc, steps: done as u64 * if C == 2 { 46 } else { 40 } })
}

//! The vocoder (the second of the two other systems of the OS): its banks of filters, which are most of its work.
//! It has two families, each with its own filters for the voice and for the sound that is to speak.

use super::*;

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
    for band in 0..bands as u32 {
        ram.load_some(output.wrapping_add(band << 8), &mut [0; 8 * STEP][..8 * frames])?;
    }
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
    let mut out = [[0f32; 2 * STEP]; BANDS];
    for i in 0..frames {
        let x = [value(&sound, 2 * i), value(&sound, 2 * i + 1)];
        let d = [x[0] - was[0], x[1] - was[1]];
        was = x;
        let mut y = [[0f32; 4]; PAIRS];
        filters(&k[..groups], &mut a[..groups], &mut b[..groups], &mut y[..groups], [d[0], d[1], d[0], d[1]]);
        for (out, y) in out[..bands].iter_mut().zip(y.windows(2)) {
            out[2 * i] = y[0][0] + y[0][2] + y[1][0];
            out[2 * i + 1] = y[0][1] + y[0][3] + y[1][1];
        }
    }
    for (band, out) in out[..bands].iter().enumerate() {
        ram.store_floats(output.wrapping_add((band as u32) << 8), &out[..2 * frames]);
    }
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
    for band in 0..bands as u32 {
        ram.load_some(output.wrapping_add(band << 7), &mut [0; 4 * STEP][..4 * frames])?;
    }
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
    let mut out = [[0f32; STEP]; MOST / 2];
    for i in 0..frames {
        let x = sound.f(4 * i);
        let mut y = [[0f32; 4]; MOST / 4];
        filters(&k[..groups], &mut a[..groups], &mut b[..groups], &mut y[..groups], [x - was; 4]);
        was = x;
        for (out, y) in out.as_chunks_mut::<2>().0.iter_mut().zip(&y[..groups]) {
            out[0][i] = y[0] + y[1];
            out[1][i] = y[2] + y[3];
        }
    }
    for (band, out) in out[..bands].iter().enumerate() {
        ram.store_floats(output.wrapping_add((band as u32) << 7), &out[..frames]);
    }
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
    for band in 0..=bands as u32 {
        ram.load_some(output.wrapping_add(band << 7), &mut [0; 4 * STEP][..4 * frames])?;
    }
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

//! A sample whose pitch and time go apart by two grains that take turns, each louder and softer again in a triangle:
//! what the OS plays of a sample that was not taken apart into bands, VariPhrase or not.

use super::*;

/// The place goes to the end and stays there.
pub(super) const ONCE: u8 = 0;
/// From the end it goes on at the loop's start.
pub(super) const ROUND: u8 = 1;
/// At the loop's end it turns.
pub(super) const TURNS: u8 = 2;

/// Where the OS goes on when all frames are there, by channels, direction and way.
const ENDS: [[[u32; 3]; 2]; 2] =
    [[[0x8950_a918, 0x8950_a9c4, 0x8950_aa82], [0x8950_ab14, 0x8950_abbc, 0x8950_ac80]], [[0x8950_ad18, 0x8950_adc4, 0x8950_ae82], [0x8950_af14, 0x8950_afbc, 0x8950_b080]]];

/// One grain: how long it has been going, the same for its turn, and where it reads.
struct Grain {
    age: f32,
    turn: f32,
    at: i32,
    part: f32,
}

impl Grain {
    /// How loud it is now; then one frame on. It starts anew where the place is when its turn is over.
    #[inline(always)]
    fn level(&mut self, step: f32, place: f32, long: f32, inverse: f32, unit: f32) -> f32 {
        let twice = self.age * inverse;
        let twice = twice + twice;
        let level = if twice > 1.0 { 2.0 - twice } else { twice };
        let level = if 0.0 > level { 0.0 } else { level };
        if long > self.turn {
            self.turn += step;
            self.age += step;
            if 1.0 >= step || step.is_nan() {
                // The OS takes the step off again and adds one.
                self.age = self.age - step + 1.0;
            }
        } else {
            self.turn -= long;
            self.age = self.turn;
            let grains = whole(2.0 * place * inverse) as f32;
            self.at = whole(unit * long * grains);
        }
        level
    }

    /// The sample here times `level`, and on by `rate`; nothing past `end`.
    #[inline(always)]
    fn read<const C: usize, const BACK: bool>(&mut self, ram: &mut impl Ram, base: u32, end: i32, rate: f32, level: f32) -> Option<[f32; C]> {
        if if BACK { self.at <= end } else { end <= self.at } {
            return Some([0.0; C]);
        }
        let first = if BACK { self.at.wrapping_sub(1) } else { self.at };
        let mut b = [0u8; 8];
        load_few(ram, base.wrapping_add((first.wrapping_mul(2 * C as i32)).cast_unsigned()), &mut b[..4 * C])?;
        let x = |i: usize| f32::from(i16::from_le_bytes([b[2 * i], b[2 * i + 1]]));
        let y = std::array::from_fn(|c| {
            let (near, far) = if BACK { (-x(C + c), x(c)) } else { (x(c), x(C + c)) };
            let by = if BACK { far + near } else { far - near };
            fma(by, self.part, near) * level
        });
        let to = if BACK { self.part - rate } else { self.part + rate };
        let n = whole(to);
        self.at = self.at.wrapping_add(n);
        self.part = to - n as f32;
        Some(y)
    }
}

/// `C` channels of it. `r4` the output, `r7` how many frames, `r8` the sample, `r9` its end, `r10` and `r11` where the
/// grains read, `r2` the level's glide, the gain and the level to come; the rest in both banks of `FR`.
pub(super) fn turns<const C: usize, const BACK: bool, const WAY: u8>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    const UNIT: f32 = 0.5;
    let frames = cpu.r[7] as usize;
    if frames == 0 || frames > STEP || cpu.r[4] & PHYS & 7 != 0 {
        return None;
    }
    let [place, sound] = banks(cpu);
    let (mut p, mut s) = (regs(cpu, place), regs(cpu, sound));
    let k = Part::<12>::load(ram, cpu.r[2])?;
    let [glide, gain, level]: [f32; 3] = k.floats(0);
    let (base, end) = (cpu.r[8], cpu.r[9].cast_signed());
    let mut a = Grain { age: p[2], turn: p[4], at: cpu.r[10].cast_signed(), part: s[10] };
    let mut b = Grain { age: p[3], turn: p[5], at: cpu.r[11].cast_signed(), part: s[11] };
    let (stop, edge, loops, by) = (p[10], p[12], p[13], p[15]);
    let (step, long, inverse) = (p[6], p[8], p[9]);
    let (rate, slow) = (s[6], s[7]);
    let (mut now, mut low) = (s[5], [s[8], s[9]]);
    let mut at = p[14];
    let mut here = p[7];
    let mut out = [0f32; 2 * STEP];
    for out in out[..2 * frames].as_chunks_mut::<2>().0 {
        // Where the place is, and where it will be.
        let over = match (WAY, BACK) {
            (ONCE, false) => !(stop > at),
            (ONCE, true) => !(at > stop),
            (_, false) => edge > stop && !(stop > at),
            (_, true) => stop > edge && !(at > stop),
        };
        if over {
            here = if BACK { stop } else { stop + long };
        } else {
            let twice = if WAY == TURNS { 2 } else { 1 };
            let least = match (WAY, BACK) {
                (TURNS, false) => edge + loops,
                (TURNS, true) => edge - loops,
                _ => edge,
            };
            let mut times = 0;
            while WAY != ONCE && if BACK { least > at } else { at > least } {
                for _ in 0..twice {
                    at = if BACK { at + loops } else { at - loops };
                }
                times += 1;
                if times > 1000 {
                    return None;
                }
            }
            here = at;
            if WAY == TURNS && if BACK { !(at > edge) } else { !(edge > at) } {
                // The same in another order, as the OS has it.
                here = if BACK && C == 2 { edge + edge - at } else { -at + edge + edge };
            }
            at += by;
        }
        let levels = [a.level(step, here, long, inverse, UNIT), b.level(step, here, long, inverse, UNIT)];
        let x: [f32; C] = a.read::<C, BACK>(ram, base, end, rate, levels[0])?;
        let y: [f32; C] = b.read::<C, BACK>(ram, base, end, rate, levels[1])?;
        for c in 0..C {
            let y = (y[c] + x[c]) * now * gain - low[c];
            out[c] = y;
            out[1] = y;
            low[c] += y * slow;
        }
        now = fma(glide, level - now, now);
    }
    ram.load_some(cpu.r[4], &mut [0; 8 * STEP][..8 * frames])?;
    ram.store_floats(cpu.r[4], &out[..2 * frames]);
    (p[2], p[4], p[3], p[5], p[7], p[14]) = (a.age, a.turn, b.age, b.turn, here, at);
    (s[10], s[11], s[5], s[8], s[9]) = (a.part, b.part, now, low[0], low[1]);
    put_regs(cpu, place, &p);
    put_regs(cpu, sound, &s);
    cpu.r[4] = cpu.r[4].wrapping_add(8 * frames as u32);
    cpu.r[7] = 0;
    (cpu.r[10], cpu.r[11]) = (a.at.cast_unsigned(), b.at.cast_unsigned());
    let each = if C == 2 { 140 } else { 110 };
    Some(Done { pc: ENDS[C - 1][usize::from(BACK)][usize::from(WAY)], steps: each * frames as u64 })
}

/// Where [`plain`] starts: there a move of `FR` is two words.
pub(super) const WIDE: [u32; 4] = [0x8950_a070, 0x8950_a12c, 0x8950_a3f0, 0x8950_a4ac];

/// A sample of two channels that plays as it is, `BACK` from its end to its start, once or around its `LOOP`. The
/// registers are those of `sample_loop`.
pub(super) fn plain<const BACK: bool, const LOOP: bool>(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let count = cpu.r[9] as usize;
    let (base, mut at) = (cpu.r[7], cpu.r[8].cast_signed());
    let (start, end, len) = (cpu.r[1].cast_signed(), cpu.r[3].cast_signed(), cpu.r[6].cast_signed());
    if count == 0 || count > STEP || cpu.r[4] & PHYS & 7 != 0 || LOOP && len <= 0 {
        return None;
    }
    let bank = banks(cpu)[0];
    let mut f = regs(cpu, bank);
    let (step, glide, level, scale) = (f[9], f[12], f[13], f[15]);
    let mut out = [0f32; 2 * STEP];
    let mut n = 0;
    // What the last frame leaves in `r10` to `r14`.
    let mut left: [u32; 5] = cpu.r[10..15].try_into().ok()?;
    while n < count {
        let waits = if BACK { (!LOOP || start > end) && start >= at } else { (!LOOP || end > start) && at >= start };
        if waits {
            break;
        }
        let mut next = if BACK { at.wrapping_sub(1) } else { at.wrapping_add(1) };
        if LOOP && BACK && end > next {
            next = next.wrapping_add(len);
        } else if LOOP && !BACK && next > end {
            next = next.wrapping_sub(len);
        }
        let mut frame = |at: i32| -> Option<[i32; 2]> {
            let b: [u8; 4] = ram.load(base.wrapping_add((at << 2).cast_unsigned()))?;
            Some([i32::from(i16::from_le_bytes([b[0], b[1]])), i32::from(i16::from_le_bytes([b[2], b[3]]))])
        };
        let (Some(a), Some(b)) = (frame(at), frame(next)) else { break };
        let was = f[8];
        let to = was + step;
        let whole = whole(to);
        f[8] = to - whole as f32;
        let a = a.map(|a| if BACK { -a } else { a });
        let by: [i32; 2] = std::array::from_fn(|c| if BACK { b[c] + a[c] } else { b[c] - a[c] });
        for c in 0..2 {
            out[2 * n + c] = fma(by[c] as f32, was, a[c] as f32) * f[14] * scale;
        }
        f[14] = fma(glide, level - f[14], f[14]);
        n += 1;
        left = match (BACK, LOOP) {
            (false, false) => [(at << 2).wrapping_add(6), a[1], by[1], left[3].cast_signed(), whole],
            (true, false) => [(at << 2).wrapping_sub(2), a[1], by[1], left[3].cast_signed(), whole],
            (false, true) => [left[0].cast_signed(), (at << 2).wrapping_add(2), (next << 2).wrapping_add(2), by[1], a[1]],
            (true, true) => [by[1], left[1].cast_signed(), a[0], by[0], whole],
        }
        .map(i32::cast_unsigned);
        at = at.wrapping_add(whole);
        if LOOP {
            let past = if BACK { i64::from(end) - i64::from(at) } else { i64::from(at) - i64::from(end) };
            // Around the loop more often than is worth it.
            if past > i64::from(len) * 64 {
                return None;
            }
            while BACK && end >= at {
                at += len;
            }
            while !BACK && at > end {
                at -= len;
            }
        }
    }
    if n == 0 {
        return None;
    }
    ram.load_some(cpu.r[4], &mut [0; 8 * STEP][..8 * n])?;
    ram.store_floats(cpu.r[4], &out[..2 * n]);
    put_regs(cpu, bank, &f);
    cpu.r[4] = cpu.r[4].wrapping_add(8 * n as u32);
    cpu.r[8] = at.cast_unsigned();
    cpu.r[9] -= n as u32;
    cpu.r[10..15].copy_from_slice(&left);
    Some(Done { pc: if n == count { 0x8950_9fea } else { cpu.pc }, steps: 42 * n as u64 })
}

//! What the OS works out again for every voice that sounds when a controller, a knob or the Time Trip pad moves: its
//! envelopes' times and levels, and the handing over of them to the engine.

use super::{Done, Part, Ram, control_sum, destination, fma, sources};
use sh4::Cpu;

/// The tone that sounds, as [`control_sum`] takes it.
const TONE: u32 = 0x89cf_7634;
/// Longest time of an envelope's part.
const LONGEST_TIME: i32 = 0x2ee0;

fn word(ram: &mut impl Ram, at: u32) -> Option<u32> {
    ram.load(at).map(u32::from_le_bytes)
}

/// 2 to the power of `x`, by the OS's own sums. `None` where the result is out of the usual.
fn power_of_two(x: f32) -> Option<f32> {
    /// The natural logarithm of 2 as the OS makes it, and 1 by it.
    const LN_2: f32 = f32::from_bits(0x3f31_7218);
    const BY_LN_2: f32 = f32::from_bits(0x3fb8_aa3b);
    const OVER: [f32; 7] = [
        f32::from_bits(0x35a9_c374),
        f32::from_bits(0x385e_e4ec),
        f32::from_bits(0x3a8b_5574),
        f32::from_bits(0x3c51_04f7),
        f32::from_bits(0x3dc3_f6bf),
        f32::from_bits(0x3ed7_9042),
        f32::from_bits(0x3f57_9042),
    ];
    if x == 0.0 {
        return Some(1.0);
    }
    let z = LN_2 * x;
    if z.is_nan() || z.abs() >= 80.0 || z == 0.0 {
        return None;
    }
    let all = z * BY_LN_2;
    let mut n = all as i32;
    let mut part = all - n as f32;
    if part.abs() >= 0.5 {
        let up = part > 0.0;
        n += if up { 1 } else { -1 };
        part += if up { -1.0 } else { 1.0 };
    }
    part *= LN_2;
    let sum = |sign: f32| {
        OVER[1..].iter().enumerate().fold(OVER[0], |s, (i, &c)| fma(s, part, if i % 2 == 0 { sign * c } else { c }))
    };
    let y = (sum(1.0) / sum(-1.0)).to_bits().cast_signed();
    let exponent = (y >> 23) + n;
    (y > 0 && (1..255).contains(&exponent)).then(|| f32::from_bits((y + (n << 23)).cast_unsigned()))
}

/// How much faster all goes for key `key`, 65,536 for as it is, when an octave makes `by` cents.
fn faster_by_key(key: u8, by: i32) -> Option<i32> {
    let x = by.wrapping_neg().wrapping_mul(i32::from(key) - 60);
    let y = power_of_two(x as f32 / 1200.0)? * 65_536.0;
    (y < 2_147_483_648.0).then_some(y as i32)
}

/// What the modulation matrix has for some of its destinations.
struct Rows {
    /// Where the voice has its own settings of them.
    own: usize,
    /// How many there are, the first one's number and where their values are.
    count: u32,
    first: u32,
    at: u32,
}

const ROWS: [Rows; 7] = [
    Rows { own: 0x12, count: 12, first: 0xc, at: 0xe0 },
    Rows { own: 0x16, count: 12, first: 0x1d, at: 0x102 },
    Rows { own: 0x1c, count: 11, first: 0x2e, at: 0x124 },
    Rows { own: 0x1e, count: 11, first: 0x39, at: 0x13a },
    Rows { own: 0x20, count: 11, first: 0x44, at: 0x150 },
    Rows { own: 0x14, count: 5, first: 0x18, at: 0xf8 },
    Rows { own: 0x18, count: 5, first: 0x29, at: 0x11a },
];

/// The matrix of a voice, which has looked at its sources or not yet.
struct Matrix {
    at: u32,
    fresh: bool,
    steps: u64,
}

impl Matrix {
    /// Value `o` of `rows`, as the OS gives it: with what has moved since the last time worked out anew.
    fn value(&mut self, cpu: &Cpu, ram: &mut impl Ram, rows: &Rows, o: u32) -> Option<i32> {
        let all = (1 << rows.count) - 1;
        let used = u16::from_le_bytes(ram.load(self.at.wrapping_add(rows.own as u32))?);
        self.steps += 30;
        if used & all != 0 {
            self.steps += 480;
            if !self.fresh {
                let mut c = cpu.clone();
                c.r[4] = self.at;
                sources(&mut c, ram)?;
                self.fresh = true;
            }
            let moved_at = self.at.wrapping_add(rows.own as u32 + 0x78);
            let moved = u16::from_le_bytes(ram.load(moved_at)?);
            if moved & all != 0 {
                for k in (0..rows.count).filter(|k| moved >> k & 1 != 0) {
                    let mut c = cpu.clone();
                    (c.r[4], c.r[5]) = (self.at, rows.first + k);
                    destination(&mut c, ram)?;
                    ram.store(self.at.wrapping_add(rows.at + 2 * k), &(c.r[0] as u16).to_le_bytes());
                    self.steps += 190;
                }
                ram.store(moved_at, &(moved & !all).to_le_bytes());
            }
        }
        Some(i32::from(i16::from_le_bytes(ram.load(self.at.wrapping_add(rows.at + o))?)))
    }
}

/// An envelope's settings with all that moves them, as the engine takes them. `r4` the envelope: two numbers for whose
/// it is, its kind, the key, the velocity, the settings and how much they depend on the two; `r5` where to.
///
/// Kinds 0 to 3 and 4 to 7 are those of the two oscillators and have a row of three values each, the others have
/// theirs in the matrix and in the tone's control.
pub(super) fn envelope(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let steps = one_envelope(cpu, ram, cpu.r[4], cpu.r[5])?;
    cpu.r[0] = 0x34;
    Some(Done { pc: cpu.pr, steps })
}

/// What the tone's control adds for `number`, for who `b` says that it is.
fn tone(cpu: &Cpu, ram: &mut impl Ram, number: u32, b: &[u8]) -> Option<i32> {
    let mut c = cpu.clone();
    (c.r[4], c.r[5], c.r[6], c.r[7]) = (TONE, number, u32::from(b[0]), u32::from(b[1]));
    control_sum(&mut c, ram)?;
    Some(i32::from(c.r[0] as i16))
}

/// [`envelope`] with its settings at `at` and the result at `to`. Gives the steps of it.
fn one_envelope(cpu: &Cpu, ram: &mut impl Ram, at: u32, to: u32) -> Option<u64> {
    /// For kinds 8 to 12: whose row, the place of the first value in it and the numbers in the tone's control.
    const OTHERS: [(usize, u32, [u32; 4]); 5] = [
        (2, 4, [0x21, 0x22, 0x24, 0x23]),
        (2, 0xa, [0x25, 0x26, 0x28, 0x27]),
        (3, 4, [0x2e, 0x2f, 0x31, 0x30]),
        (3, 0xa, [0x32, 0x33, 0x35, 0x34]),
        (4, 0, [0x3b, 0x3c, 0x3e, 0x3d]),
    ];
    const STEADY: i32 = 0x12_4f80;
    let mut own = Part::<0x20>::load(ram, at)?;
    let mut out = Part::<0x38>::load(ram, to)?;
    let b = own.bytes;
    let kind = usize::from(b[2]);
    let mut steps = 330;
    let faster = faster_by_key(b[3], own.h(0x10))?;
    if faster != 65_536 {
        steps += 240;
    }
    own.set(0x14, faster);
    out.set(0, if kind == 3 || kind > 6 { 2 } else { 0 });
    out.put(4, 1.0);
    out.set(8, 0);
    out.set(0xc, STEADY);
    out.set(0x10, STEADY);
    out.put(0x34, 0.0);
    out.put(0x28, 1.0);
    out.put(0x2c, 1.0);
    if b[8] == 0 {
        for o in [0x14, 0x18, 0x1c, 0x20, 0x24] {
            out.put(o, 0.0);
        }
        out.put(0x30, 1.0);
        steps = 130 + steps - 330;
    } else {
        let mut matrix = Matrix { at: own.i(0x1c).cast_unsigned(), fresh: false, steps: 0 };
        // A setting with what is added to it.
        let moved = |set: u8, by: i32| (i32::from(set) + i32::from(by as i16)).clamp(0, 127);
        // Attack, decay and release: a number of beats or a time.
        for (i, (o, depth, by)) in [(0x14, 0xd, b[4]), (0x1c, 0xe, b[4]), (0x20, 0xf, b[0x1a])].into_iter().enumerate() {
            let set = b[[9, 0xa, 0xc][i]];
            let time = if set >= 0x80 {
                let beats: [u8; 2] = ram.load(0x897c_feb8_u32.wrapping_add(2 * u32::from(set - 0x80)))?;
                f32::from(u16::from_le_bytes(beats)) / own.h(0x18).wrapping_mul(24) as f32 * 600_000.0
            } else {
                let add = match kind {
                    0..=7 => matrix.value(cpu, ram, &ROWS[kind / 4], 6 * (kind as u32 % 4) + 2 * i as u32)?,
                    8..=12 => {
                        let (rows, first, numbers) = OTHERS[kind - 8];
                        matrix.value(cpu, ram, &ROWS[rows], first + 2 * i as u32)? + tone(cpu, ram, numbers[i], &b)?
                    }
                    _ => 0,
                };
                steps += if kind < 8 { 75 } else { 170 };
                let time: [u8; 2] = ram.load(0x897c_ec24_u32.wrapping_add(2 * moved(set, add).cast_unsigned()))?;
                let (time, depth) = (i32::from(u16::from_le_bytes(time)), i32::from(b[depth].cast_signed()));
                let time = by_velocity(time, depth, i32::from(by));
                // The attack is the same for all keys.
                f32::from(if i == 0 { time } else { by_key(time, faster) } as u16)
            };
            out.put(o, time);
        }
        out.put(0x18, 0.0);
        out.put(0x24, 0.0);
        let add = if (8..=12).contains(&kind) { tone(cpu, ram, OTHERS[kind - 8].2[3], &b)? } else { 0 };
        let level: [u8; 2] = ram.load(0x897c_fcb8_u32.wrapping_add(2 * moved(b[0xb], add).cast_unsigned()))?;
        out.put(0x30, f32::from(u16::from_le_bytes(level)) / 32_768.0);
        steps += matrix.steps;
    }
    ram.store(at.wrapping_add(0x14), &faster.to_le_bytes());
    out.store(ram);
    Some(steps)
}

/// A time as it is for velocity `by`, where 64 leaves it.
fn by_velocity(time: i32, depth: i32, by: i32) -> i32 {
    if time == 0 || depth == 0 {
        return time;
    }
    let x = ((i64::from(depth * 0x3_e800) * i64::from(0x51eb_851f)) >> 43) as i32;
    let x = x + i32::from(x < 0);
    (time - ((by - 64).wrapping_mul(x) >> 8)).clamp(0, LONGEST_TIME)
}

/// A time that is not 0 as it is for a key that goes `by` by 65,536 as long.
fn by_key(time: i32, by: i32) -> i32 {
    let (time, by) = (time.cast_unsigned(), by.cast_unsigned());
    match by {
        _ if time == 0 => 0,
        0x1_0000 => time.cast_signed(),
        0..0x1_0000 => ((time * by) >> 16).max(1).cast_signed(),
        _ => {
            let all = ((time * (by & 0xffff)) >> 16).wrapping_add(time.wrapping_mul(by >> 16));
            all.clamp(1, LONGEST_TIME.cast_unsigned()).cast_signed()
        }
    }
}

/// The OS's lock at `at` is free, and to take it and give it back would leave all as it is.
fn lock_is_free(ram: &mut impl Ram, at: u32) -> Option<bool> {
    const KERNEL: u32 = 0x880f_3ce0;
    let kernel = Part::<0x10>::load(ram, KERNEL)?;
    if kernel.i(0xc) != 0 {
        return Some(true);
    }
    let lock = Part::<8>::load(ram, at)?;
    let task = Part::<0x1c>::load(ram, kernel.i(0).cast_unsigned())?;
    Some(lock.i(0) == -1 && lock.i(4) == -1 && task.i(0x14) == task.i(0x18))
}

/// The level that envelope `e` goes by now, as a whole number.
fn goes_by(e: &Part<0x50>) -> i32 {
    const WHOLE: i32 = 0x1_0000;
    let part = e.i(0);
    if e.i(0x10) != 0 {
        let time = match part {
            0 | 1 | 2 => e.f(0x1c + 4 * part as usize),
            4 => e.f(0x28),
            _ => return 0,
        };
        let beat = e.i(0x18);
        let long = beat as f32 + if beat < 0 { 4_294_967_296.0 } else { 0.0 };
        let long = 60.0 / (long * 24.0 / 10_000.0) * 65_536_000.0;
        let n = (long / if time == 0.0 { 1.0 } else { time }) as i32;
        return (f32::from(n as u16) * e.f(0xc)) as i32;
    }
    let time = match part {
        -1 | 3 | 5 => return 0,
        0 | 1 | 2 => e.f(0x1c + 4 * part as usize) as i32,
        4 => e.f(0x28) as i32,
        _ => 0,
    };
    let n = if time > 10 { 10 * WHOLE / time } else { WHOLE };
    if part == 4 { n } else { (n as f32 * e.f(0xc)) as i32 }
}

/// Hand envelope `r5` of the voice at `r4` its settings, which are at `r6`, while it goes on.
pub(super) fn hand_envelope(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    engine_is_free(ram)?;
    give_envelope(ram, cpu.r[4], cpu.r[5], cpu.r[6])?;
    Some(Done { pc: cpu.pr, steps: 330 })
}

/// `None` while another task has the engine's voices.
fn engine_is_free(ram: &mut impl Ram) -> Option<()> {
    let lock = word(ram, 0x8985_85dc)?.wrapping_add(0x14);
    let lock = word(ram, lock)?;
    lock_is_free(ram, lock)?.then_some(())
}

/// Envelope `number` of the voice at `voice` gets the settings at `from`.
fn give_envelope(ram: &mut impl Ram, voice: u32, number: u32, from: u32) -> Option<()> {
    let set = Part::<0x38>::load(ram, from)?;
    let mut e = Part::<0x50>::load(ram, voice.wrapping_add(0x1780).wrapping_add(number.wrapping_mul(0x70)))?;
    e.bytes[0x1c..0x40].copy_from_slice(&set.bytes[0x14..0x38]);
    e.set(0xc, set.i(4));
    match e.i(0) {
        3 => {
            e.set(0x4c, e.i(0x38));
            if e.f(0xc) < 0.0 {
                e.set(0, 2);
                e.set(0x44, 0xffff);
            }
        }
        6 if e.f(0xc) > 0.0 => {
            e.set(0, 1);
            e.set(0x44, 0);
        }
        _ => {}
    }
    let by = goes_by(&e);
    e.set(0x40, by);
    e.store(ram);
    Some(())
}

/// An LFO's settings with all that moves them, as the engine takes them. `at` where they are, `to` where to.
fn one_lfo(cpu: &Cpu, ram: &mut impl Ram, at: u32, to: u32) -> Option<u64> {
    /// Whose it is: the row in the matrix, the value in it and the number in the tone's control.
    const WHOSE: [(usize, u32, u32); 5] = [(5, 0, 0xb), (6, 0, 0x19), (2, 0x10, 0x29), (3, 0x10, 0x36), (4, 6, 0x3f)];
    let l = Part::<0x18>::load(ram, at)?;
    let b = l.bytes;
    let mut out = Part::<0x20> { at: to, bytes: [0; 0x20] };
    let set = l.h(0xa);
    let mut steps = 230;
    if set >= 0x80 {
        let beats: [u8; 2] = ram.load(0x897c_feb8_u32.wrapping_add(2 * (set - 0x80).cast_unsigned()))?;
        out.put(4, f32::from(u16::from_le_bytes(beats)));
        out.set(0x14, 1);
    } else {
        let add = match WHOSE.get(usize::from(b[2])) {
            Some(&(rows, o, number)) => {
                let mut matrix = Matrix { at: l.i(0x14).cast_unsigned(), fresh: false, steps: 0 };
                let by = matrix.value(cpu, ram, &ROWS[rows], o)?;
                steps += matrix.steps + 120;
                by + tone(cpu, ram, number, &b)?
            }
            None => 0,
        };
        let set = (set + i32::from(add as i16)).clamp(0, 127).cast_unsigned();
        out.set(4, word(ram, 0x897c_ed34_u32.wrapping_add(4 * set))?.cast_signed());
    }
    let part = |set: u8| {
        let x = f32::from(set) / 127.0;
        x * x * 10_000.0
    };
    out.set(0, [1, 0, 2, 3, 6, 4, 5, 7].get(usize::from(b[8])).copied().unwrap_or(1));
    out.put(8, part(b[0xd]));
    out.put(0xc, part(b[0xf]));
    out.set(0x10, i32::from(b[0x10] != 0));
    out.set(0x18, if b[0xc] > 4 { 2 } else { i32::from(b[0xc]) });
    out.set(0x1c, if b[0xe] > 3 { 0 } else { i32::from(b[0xe]) });
    out.store(ram);
    Some(steps)
}

/// LFO `number` of the voice at `voice` gets the settings at `from` while it goes on.
fn give_lfo(ram: &mut impl Ram, voice: u32, number: u32, from: u32) -> Option<()> {
    /// What the OS has for the LFOs' fading in: the functions that take its times, one class for all.
    const CLASS: u32 = 0x8983_3ef8;
    let set = Part::<0x20>::load(ram, from)?;
    let mut l = Part::<0x88>::load(ram, voice.wrapping_add(0x1da0).wrapping_add(number.wrapping_mul(0x98)))?;
    if l.i(0x24).cast_unsigned() != CLASS {
        return None;
    }
    let way = f32::from(l.bytes[1].cast_signed());
    // Rise and fall.
    for (from, o, sign) in [(0xc, 4, 1.0), (0xc, 8, -1.0)] {
        let time = set.f(from);
        l.put(o, time);
        let by = if time == 0.0 { 131_072.0 } else { 131_072.0 / (time / 10.0) };
        l.put(o + 0xc, way * (sign * by));
    }
    l.put(0xc, set.f(8));
    for (from, o) in [(0, 0x4c), (4, 0x50), (8, 0x54), (0xc, 0x58), (0x18, 0x64), (0x1c, 0x68)] {
        l.set(o, set.i(from));
    }
    if l.i(0x60) != 0 {
        l.put(0x84, 65_535.0 / set.f(4));
    }
    l.store(ram);
    Some(())
}

/// A voice's envelopes and LFOs, as many as [`VOICE_ENVELOPES`] and [`VOICE_LFOS`], take their settings from the patch
/// again. `r10` where the envelopes are noted, `r12` the one to begin with, `r14` how many are left, `r9` whose patch.
pub(super) fn settings_of_all(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let first = cpu.r[12];
    let list = word(ram, cpu.r[15])?;
    let patch = word(ram, cpu.r[9])?.wrapping_add(8);
    let patch = word(ram, patch)?;
    let patch = u32::from(ram.load::<1>(patch)?[0]);
    // Where the patches have them, and how much one of the voice's parts takes there.
    let mut take = |ram: &mut _, at: u32, from: u32, part: u32| {
        let [_, part_number, number, ..]: [u8; 4] = Ram::load(ram, at)?;
        let from = from.wrapping_add(part * u32::from(part_number)).wrapping_add(10 * u32::from(number));
        let set: [u8; 10] = Ram::load(ram, from)?;
        Ram::store(ram, at.wrapping_add(8), &set);
        Some(())
    };
    for i in 0..cpu.r[14] {
        let at = word(ram, cpu.r[10].wrapping_add(4 * (first + i)))?;
        take(ram, at, 0x89d0_abc4_u32.wrapping_add(2080 * patch), 130)?;
    }
    for i in 0..VOICE_LFOS {
        let at = word(ram, list.wrapping_add(0x48 + 4 * (cpu.r[13] + i)))?;
        take(ram, at, 0x89d1_3a94_u32.wrapping_add(0x320 * patch), 0x32)?;
    }
    let steps = u64::from(cpu.r[14] + VOICE_LFOS) * 50;
    cpu.r[12] = 0x894e_0480;
    cpu.r[13] += VOICE_LFOS;
    cpu.r[11] = list.wrapping_add(0x48);
    cpu.r[14] = 0;
    Some(Done { pc: 0x894e_bb3c, steps })
}

const VOICE_ENVELOPES: u32 = 13;
const VOICE_LFOS: u32 = 5;

/// All envelopes and LFOs of a voice, [`one_envelope`] and [`one_lfo`]. `r9` where the envelopes are noted, `r8` less
/// 0x124 the results.
pub(super) fn envelopes_and_lfos(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    let to = cpu.r[8].wrapping_add(0x124);
    let mut steps = 250;
    for i in 0..VOICE_ENVELOPES {
        let at = word(ram, cpu.r[9].wrapping_add(4 * i))?;
        steps += one_envelope(cpu, ram, at, to.wrapping_add(56 * (i + 1)))?;
    }
    let own = Part::<12>::load(ram, cpu.r[15])?;
    let [first, list, results] = [own.i(0), own.i(4), own.i(8)].map(i32::cast_unsigned);
    let (list, results) = (list.wrapping_add(0x48), results.wrapping_add(0x24));
    for i in 0..VOICE_LFOS {
        let at = word(ram, list.wrapping_add(4 * first.wrapping_add(i)))?;
        steps += one_lfo(cpu, ram, at, results.wrapping_add(32 * (i + 1)))?;
    }
    (cpu.r[8], cpu.r[9], cpu.r[10], cpu.r[11]) = (5, results, list, 0x894e_04d0);
    (cpu.r[12], cpu.r[13], cpu.r[14]) = (1 + VOICE_LFOS, first.wrapping_add(VOICE_LFOS), 0);
    Some(Done { pc: 0x894e_bc98, steps })
}

/// The engine's voice gets them, [`give_envelope`] and [`give_lfo`]. `r12` what holds the settings.
pub(super) fn give_all(cpu: &mut Cpu, ram: &mut impl Ram) -> Option<Done> {
    engine_is_free(ram)?;
    let own = cpu.r[12];
    let voice = word(ram, own.wrapping_add(0x6bc))?;
    for i in 1..=VOICE_ENVELOPES {
        give_envelope(ram, voice, i, own.wrapping_add(0x124 + 56 * i))?;
    }
    for i in 1..8 {
        give_lfo(ram, voice, i, own.wrapping_add(0x24 + 32 * i))?;
    }
    (cpu.r[9], cpu.r[10], cpu.r[11]) = (5, 8, own.wrapping_add(0x24));
    (cpu.r[13], cpu.r[14]) = (0x894f_5c70, 8);
    Some(Done { pc: 0x894d_bae8, steps: 13 * 345 + 7 * 260 })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_octave_is_twice() {
        assert_eq!(power_of_two(0.0), Some(1.0));
        for n in -20_i32..20 {
            let y = power_of_two(n as f32).expect("in reach");
            assert!((y / 2f32.powi(n) - 1.0).abs() < 1e-5, "{n}: {y}");
        }
        assert!((power_of_two(0.5).expect("in reach") - 2f32.sqrt()).abs() < 1e-6);
        assert!(power_of_two(200.0).is_none() && power_of_two(f32::NAN).is_none());
        assert_eq!(faster_by_key(60, 700), Some(65_536));
        assert_eq!(faster_by_key(10, 0), Some(65_536));
    }

    #[test]
    fn velocity_moves_a_time_within_its_bounds() {
        assert_eq!(by_velocity(0, 63, 127), 0);
        assert_eq!(by_velocity(500, 0, 127), 500);
        assert_eq!(by_velocity(500, 63, 64), 500);
        assert!(by_velocity(500, 63, 127) < 500 && by_velocity(500, 63, 1) > 500);
        assert_eq!(by_velocity(LONGEST_TIME, -63, 127), LONGEST_TIME);
        assert_eq!(by_velocity(1, 63, 127), 0);
        assert_eq!([by_key(0, 9), by_key(60_000, 65_536), by_key(600, 32_768), by_key(1, 9)], [0, 60_000, 300, 1]);
        assert_eq!([by_key(600, 0x1_8000), by_key(60_000, 0x1_8000)], [900, LONGEST_TIME]);
    }
}

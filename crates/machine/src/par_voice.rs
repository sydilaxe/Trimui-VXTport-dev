//! The V-Synth XT OS 2.02's voices on several threads.
//!
//! The OS renders its sounding voices one after the other, 32 frames at a time: a loop over a linked list
//! calls each voice's renderer. That is most of the work of the machine, and the voices do not need each
//! other. A renderer reads samples and tables, writes to its own voice, to a scratch page and to the stack,
//! and adds its sound to one mix buffer.
//!
//! So when the loop calls the first of several voices, the machine makes a job of each. Helper threads and the
//! machine's own thread render them, each with a CPU and a JIT of its own and with the same RAM mapped a
//! second time, where the pages of the scratch and the stack are private and the mix buffer starts at zero.
//! When all are done, the mixes are added in the OS's order and the machine goes on behind the last call,
//! later by the cycles that all the voices took. The OS allows interrupts between two voices, and may then
//! give a voice to another note; here they wait for the last one.
//!
//! The OS adds with fused multiply-adds, so the mix can differ in the last bit of its floats.
//!
//! A job that meets something unexpected (a device access, a voice without end) puts the voice back as it was,
//! and the machine renders it with its own CPU and bus.

use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;

use sh4::{Bus, Cpu, RamRegion};
use sh4_jit::guest_ram::{PAGE, RamSource, RamView};
use sh4_jit::{Chain, Jit, JitHost, Key, Start};

use crate::board::Board;
use crate::native::{self, Known, Ram};
use crate::voice_mod::{VOICE_BYTES, is_supported, pc};

/// The OS's voice memory, as a physical address, and more voices than it has.
const VOICES: u32 = 0x09fb_1500;
const MAX_VOICES: u32 = 64;
/// Voices rendered at once. The OS has 24.
const JOBS: usize = 32;
/// The mix buffer: 32 frames of 8 floats.
const MIX_BYTES: usize = 32 * 8 * 4;
/// Private pages: the scratch, and two of stack.
const PRIVATE: usize = 3;
/// No voice takes this long: 32 frames have about 174000 cycles.
const MAX_CYCLES: u64 = 2_000_000;
/// Looks at the queue before an idle helper sleeps.
const SPINS: u32 = 1000;
/// On cores of its own (see `cores`) a helper stays awake this long, more than a step of the OS: to be woken
/// costs more than a voice.
const AWAKE: std::time::Duration = std::time::Duration::from_millis(3);

const FREE: u8 = 0;
const READY: u8 = 1;
const CLAIMED: u8 = 2;
const DONE: u8 = 3;
const FAILED: u8 = 4;

/// What the helpers have done.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Steps with more than one voice.
    pub batches: u64,
    /// Voices in them.
    pub voices: u64,
    /// Voices the machine's thread rendered itself.
    pub own: u64,
    /// Voices that had to be rendered on the machine's bus.
    pub failed: u64,
    /// Time the machine's thread took to hand voices out, and to wait for the helpers, in nanoseconds.
    pub handing_nanos: u64,
    pub waiting_nanos: u64,
}

/// The state all voices of one step start from.
#[derive(Default)]
struct Inputs {
    ram: Vec<(u32, RamSource)>,
    /// Physical addresses and contents of the private pages.
    pages: [u32; PRIVATE],
    bytes: Vec<u8>,
    mix: u32,
    /// Changes when code changed that a helper compiled.
    code: u64,
}

#[derive(Default)]
struct Work {
    /// The CPU at the call, and in the end behind it.
    start: Option<Cpu>,
    cpu: Option<Cpu>,
    voice: u32,
    steps: u64,
    cycles: u64,
    last_pc: u32,
    mix: Vec<u8>,
    /// The scratch page as the voice left it, the mix buffer in it included. Only the step's last voice
    /// fills it: what lies below the stack pointer is dead, and no voice reads what another left here.
    scratch: Vec<u8>,
    last: bool,
    /// Pages with code the helper compiled for the first time.
    code: Vec<u32>,
}

#[derive(Default)]
struct Job {
    state: AtomicU8,
    work: Mutex<Work>,
}

struct Shared {
    jobs: [Job; JOBS],
    inputs: Mutex<Arc<Inputs>>,
    stop: AtomicBool,
    busy_nanos: AtomicU64,
}

/// The helpers and what they work on. Not part of the machine's state.
pub(crate) struct ParVoices {
    shared: Arc<Shared>,
    threads: Vec<JoinHandle<()>>,
    /// For the machine's own thread.
    own: Helper,
    code: u64,
    code_pages: std::collections::HashSet<u32>,
    /// Whether the OS is the one this knows; looked up again when code changes.
    supported: Option<bool>,
    pub(crate) stats: Stats,
}

/// The voices of a step are done.
pub(crate) struct Rendered {
    pub(crate) steps: u64,
    pub(crate) cycles: u64,
    pub(crate) last_pc: u32,
    /// Pages with code that a helper compiled for the first time.
    pub(crate) code: Vec<u32>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

fn phys(addr: u32) -> u32 {
    addr & 0x1FFF_FFFF
}

fn is_voice(at: u32) -> bool {
    at.checked_sub(VOICES).is_some_and(|o| o.is_multiple_of(VOICE_BYTES) && o / VOICE_BYTES < MAX_VOICES)
}

fn word(board: &Board, at: u32) -> Option<u32> {
    board.ram_value(phys(at), 4)
}

impl ParVoices {
    pub(crate) fn new(helpers: usize, native: bool) -> Result<Self, String> {
        let shared = Arc::new(Shared {
            jobs: Default::default(),
            inputs: Mutex::default(),
            stop: AtomicBool::new(false),
            busy_nanos: AtomicU64::new(0),
        });
        let mut this = Self {
            shared,
            threads: Vec::new(),
            own: Helper::new(native)?,
            code: 0,
            code_pages: std::collections::HashSet::new(),
            supported: None,
            stats: Stats::default(),
        };
        for i in 0..helpers {
            let shared = this.shared.clone();
            // The JIT stays on the thread that made it.
            let (ready, made) = std::sync::mpsc::channel();
            let thread = std::thread::Builder::new()
                .name(format!("vxt-voice-{}", i + 1))
                .spawn(move || match Helper::new(native) {
                    Ok(mut helper) => {
                        crate::cores::place(crate::cores::Role::Voice(i));
                        let _ = ready.send(Ok(()));
                        helper.serve(&shared);
                    }
                    Err(e) => {
                        let _ = ready.send(Err(e));
                    }
                })
                .map_err(|e| e.to_string())?;
            this.threads.push(thread);
            made.recv().map_err(|e| e.to_string())??;
        }
        Ok(this)
    }

    pub(crate) fn helpers(&self) -> usize {
        self.threads.len()
    }

    /// Time all helpers together have worked.
    pub(crate) fn busy_nanos(&self) -> u64 {
        self.shared.busy_nanos.load(Ordering::Relaxed)
    }

    /// The pages of `dirty` no longer hold the code that was compiled from them.
    pub(crate) fn code_changed(&mut self, dirty: &[u32]) {
        self.supported = None;
        if dirty.iter().any(|p| self.code_pages.contains(p)) {
            self.code += 1;
            self.code_pages.clear();
        }
    }

    /// The CPU is about to run the renderer of a voice ([`pc::VOICE`]). If more follow, render them all and
    /// leave the CPU where the last call returns to.
    pub(crate) fn render(&mut self, cpu: &mut Cpu, board: &mut Board) -> Option<Rendered> {
        let start = std::time::Instant::now();
        let n = self.hand_out(cpu, board)?;
        self.stats.handing_nanos += start.elapsed().as_nanos() as u64;
        self.stats.batches += 1;
        self.stats.voices += n as u64;
        let jobs = &self.shared.jobs[..n];
        while let Some(job) = claim(jobs) {
            self.own.work(&self.shared, job);
            self.stats.own += 1;
        }
        let mut all = Rendered { steps: 0, cycles: 0, last_pc: 0, code: Vec::new() };
        let mix = phys(cpu.r[5]);
        let page = mix & !(PAGE as u32 - 1);
        let mut sum = [0f32; MIX_BYTES / 4];
        for (s, b) in sum.iter_mut().zip(board.ram_slice(mix, MIX_BYTES)?.as_chunks::<4>().0) {
            *s = f32::from_le_bytes(*b);
        }
        for job in jobs {
            let start = std::time::Instant::now();
            let ok = wait(job) == DONE;
            self.stats.waiting_nanos += start.elapsed().as_nanos() as u64;
            job.state.store(FREE, Ordering::Release);
            let mut work = lock(&job.work);
            if !ok {
                self.stats.failed += 1;
                work.render_on(board);
            }
            for (s, b) in sum.iter_mut().zip(work.mix.as_chunks::<4>().0) {
                *s += f32::from_le_bytes(*b);
            }
            if work.last && ok {
                board.put(page, &work.scratch);
            }
            if let Some(mut done) = work.cpu.take() {
                done.retired += cpu.retired;
                *cpu = done;
            }
            all.steps += work.steps;
            all.cycles += work.cycles;
            all.last_pc = work.last_pc;
            all.code.append(&mut work.code);
        }
        board.put(mix, sum.map(f32::to_le_bytes).as_flattened());
        self.code_pages.extend(all.code.iter().copied());
        Some(all)
    }

    /// Make a job of each voice. `None` if there is only one, or if anything is not as this knows it.
    fn hand_out(&mut self, cpu: &Cpu, board: &Board) -> Option<usize> {
        let first = cpu.r[4];
        if cpu.pr != pc::VOICE_DONE || cpu.r[13] != first || word(board, first)? == 0 {
            return None;
        }
        let mix = phys(cpu.r[5]);
        let stack = phys(cpu.r[15]).wrapping_sub(1) & !(PAGE as u32 - 1);
        let pages = [mix & !(PAGE as u32 - 1), stack, stack.wrapping_sub(PAGE as u32)];
        if mix as usize % PAGE + MIX_BYTES > PAGE || pages[0] == pages[1] || pages[0] == pages[2] {
            return None;
        }
        // The list, as the OS's loop walks it.
        let mut voices = [0u32; JOBS];
        let (mut n, mut next) = (0, first);
        while next != 0 {
            let table = word(board, next.wrapping_add(0x18))?.wrapping_add(0x18);
            if n == JOBS
                || !is_voice(phys(next))
                || voices[..n].contains(&next)
                || word(board, table)? != 0
                || word(board, table.wrapping_add(8))? != pc::VOICE
            {
                return None;
            }
            voices[n] = next;
            n += 1;
            next = word(board, next)?;
        }
        if !*self.supported.get_or_insert_with(|| is_supported(board)) {
            return None;
        }
        let mut bytes = Vec::with_capacity(PRIVATE * PAGE);
        for p in pages {
            bytes.extend_from_slice(board.ram_slice(p, PAGE)?);
        }
        let ram = board.ram_sources()?;
        *lock(&self.shared.inputs) = Arc::new(Inputs { ram, pages, bytes, mix, code: self.code });
        for (i, (job, &voice)) in self.shared.jobs.iter().zip(&voices[..n]).enumerate() {
            let mut work = lock(&job.work);
            let table = word(board, voice.wrapping_add(0x18))?.wrapping_add(0x18);
            let mut c = cpu.clone();
            (c.r[4], c.r[13], c.r[6], c.r[2]) = (voice, voice, table, pc::VOICE);
            c.retired = 0;
            work.start = Some(c.clone());
            work.cpu = Some(c);
            work.voice = phys(voice);
            work.last = i + 1 == n;
        }
        for job in &self.shared.jobs[..n] {
            job.state.store(READY, Ordering::Release);
        }
        for t in self.threads.iter().take(n - 1) {
            t.thread().unpark();
        }
        Some(n)
    }
}

impl Work {
    /// Render the voice on the machine's bus, one instruction after the other.
    fn render_on(&mut self, board: &mut Board) {
        self.mix.clear();
        self.code.clear();
        (self.steps, self.cycles) = (0, 0);
        let Some(mut cpu) = self.start.take() else { return };
        // The buffer is written in the end, from the sum of all.
        let mix = phys(cpu.r[5]);
        board.put(mix, &[0; MIX_BYTES]);
        while cpu.pc != pc::VOICE_DONE && self.cycles < MAX_CYCLES {
            self.last_pc = cpu.pc;
            self.cycles += u64::from(cpu.step(board));
            self.steps += 1;
        }
        self.mix.extend_from_slice(board.ram_slice(mix, MIX_BYTES).unwrap_or(&[]));
        self.cpu = Some(cpu);
    }
}

fn claim(jobs: &[Job]) -> Option<&Job> {
    jobs.iter().find(|j| {
        j.state.load(Ordering::Relaxed) == READY
            && j.state.compare_exchange(READY, CLAIMED, Ordering::AcqRel, Ordering::Acquire).is_ok()
    })
}

impl Drop for ParVoices {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Release);
        for t in self.threads.drain(..) {
            t.thread().unpark();
            let _ = t.join();
        }
    }
}

/// Wait until a claimed job has ended.
fn wait(job: &Job) -> u8 {
    let mut looks = 0u32;
    loop {
        let state = job.state.load(Ordering::Acquire);
        if state != CLAIMED {
            return state;
        }
        looks += 1;
        if looks < SPINS { std::hint::spin_loop() } else { std::thread::yield_now() }
    }
}

struct Helper {
    /// The host's own parts of the renderer, if they are on.
    native: Option<Known>,
    jit: Jit,
    bus: VoiceBus,
    code: u64,
    before: Vec<u8>,
}

impl Helper {
    fn new(native: bool) -> Result<Self, String> {
        let mut jit = Jit::new()?;
        jit.set_block_timing(true);
        let mut stops = vec![pc::VOICE_DONE];
        if native {
            stops.extend(native::PCS);
        }
        jit.set_extra_stops(&stops);
        Ok(Self { native: native.then(Known::default), jit, bus: VoiceBus::default(), code: 0, before: vec![0; VOICE_BYTES as usize] })
    }

    fn serve(&mut self, shared: &Shared) {
        let mut idle = 0u32;
        let mut last = std::time::Instant::now();
        let stay = crate::cores::enabled();
        while !shared.stop.load(Ordering::Acquire) {
            let job = claim(&shared.jobs);
            let Some(job) = job else {
                idle += 1;
                if idle < SPINS / JOBS as u32 {
                    std::hint::spin_loop();
                } else if stay && last.elapsed() < AWAKE {
                    idle = 0;
                } else {
                    std::thread::park();
                    last = std::time::Instant::now();
                    idle = 0;
                }
                continue;
            };
            idle = 0;
            let start = std::time::Instant::now();
            self.work(shared, job);
            shared.busy_nanos.fetch_add(start.elapsed().as_nanos() as u64, Ordering::Relaxed);
            last = std::time::Instant::now();
        }
    }

    /// Do a claimed job.
    fn work(&mut self, shared: &Shared, job: &Job) {
        let inputs = lock(&shared.inputs).clone();
        // A panic must not leave the machine waiting.
        let ok = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| self.render(&inputs, &mut lock(&job.work))));
        job.state.store(if ok.unwrap_or(false) { DONE } else { FAILED }, Ordering::Release);
    }

    /// Render one voice. False if that failed: the voice is then as it was.
    fn render(&mut self, inputs: &Inputs, work: &mut Work) -> bool {
        if self.code != inputs.code {
            self.code = inputs.code;
            self.jit.invalidate_all();
            if let Some(known) = &mut self.native {
                known.forget();
            }
            self.bus.code_pages.fill(0);
        }
        if self.bus.prepare(inputs).is_err() {
            return false;
        }
        let Some(cpu) = work.cpu.as_mut() else { return false };
        self.bus.copy_out(work.voice, &mut self.before);
        let (mut steps, mut cycles, mut last_pc) = (0u64, 0u64, cpu.pc);
        while cpu.pc != pc::VOICE_DONE {
            if self.bus.fault || cycles > MAX_CYCLES {
                self.bus.copy_in(work.voice, &self.before);
                return false;
            }
            let at = cpu.pc;
            if let Some(took) = self.native.as_mut().and_then(|n| n.run(cpu, &mut self.bus)) {
                steps += took;
                cycles += took;
                last_pc = at;
                continue;
            }
            if let Some(id) = self.jit.lookup(&mut self.bus, cpu.pc, Key::of_cpu(cpu)) {
                let chain = Chain { cycle_limit: MAX_CYCLES, step_limit: u64::MAX };
                let start = Start { cycles, steps };
                let out = self.jit.run(id, cpu, &mut VoiceHost { bus: &mut self.bus }, start, chain);
                steps += out.steps;
                cycles += out.cycles;
                last_pc = out.last_pc;
            } else {
                last_pc = cpu.pc;
                cycles += u64::from(cpu.step(&mut self.bus));
                steps += 1;
            }
        }
        if self.bus.fault {
            self.bus.copy_in(work.voice, &self.before);
            return false;
        }
        (work.steps, work.cycles, work.last_pc) = (steps, cycles, last_pc);
        work.mix.resize(MIX_BYTES, 0);
        self.bus.copy_out(inputs.mix, &mut work.mix);
        if work.last {
            work.scratch.resize(PAGE, 0);
            self.bus.copy_out(inputs.pages[0], &mut work.scratch);
        }
        work.code = std::mem::take(&mut self.bus.new_code);
        true
    }
}

struct VoiceHost<'a> {
    bus: &'a mut VoiceBus,
}

impl JitHost for VoiceHost<'_> {
    type Bus = VoiceBus;
    fn bus(&mut self) -> &mut VoiceBus {
        self.bus
    }
    fn set_position(&mut self, _pc: u32, _step: u64) {}
    fn advance(&mut self, _from: u64, _to: u64) {}
}

/// RAM and nothing else.
#[derive(Default)]
struct VoiceBus {
    ram: Vec<(u32, RamView)>,
    /// An access outside RAM.
    fault: bool,
    code_pages: Vec<u64>,
    new_code: Vec<u32>,
}

impl VoiceBus {
    fn prepare(&mut self, inputs: &Inputs) -> std::io::Result<()> {
        self.fault = false;
        let same = self.ram.len() == inputs.ram.len() && self.ram.iter().zip(&inputs.ram).all(|(a, b)| a.1.id() == b.1.id());
        if !same {
            self.ram.clear();
            for (base, source) in &inputs.ram {
                self.ram.push((*base, RamView::new(source)?));
            }
        }
        for (base, view) in &mut self.ram {
            let mut offsets = [0; PRIVATE];
            let mut n = 0;
            for p in inputs.pages {
                if let Some(o) = p.checked_sub(*base).map(|o| o as usize).filter(|&o| o < view.len()) {
                    offsets[n] = o;
                    n += 1;
                }
            }
            view.set_private(&offsets[..n])?;
        }
        for (p, bytes) in inputs.pages.iter().zip(inputs.bytes.as_chunks::<PAGE>().0) {
            self.copy_in(*p, bytes);
        }
        self.copy_in(inputs.mix, &[0; MIX_BYTES]);
        Ok(())
    }

    fn find(&mut self, at: u32, len: usize) -> Option<(usize, usize)> {
        let found = self.ram.iter().enumerate().find_map(|(i, (base, view))| {
            let o = at.checked_sub(*base)? as usize;
            (o + len <= view.len()).then_some((i, o))
        });
        self.fault |= found.is_none();
        found
    }

    fn copy_out(&mut self, at: u32, out: &mut [u8]) {
        if let Some((i, o)) = self.find(at, out.len()) {
            self.ram[i].1.read(o, out);
        }
    }

    fn copy_in(&mut self, at: u32, bytes: &[u8]) {
        if let Some((i, o)) = self.find(at, bytes.len()) {
            self.ram[i].1.write(o, bytes);
        }
    }

    fn get<const N: usize>(&mut self, at: u32) -> [u8; N] {
        let mut b = [0; N];
        self.copy_out(at, &mut b);
        b
    }
}

impl Ram for VoiceBus {
    #[inline(always)]
    fn load<const N: usize>(&mut self, at: u32) -> Option<[u8; N]> {
        // Outside RAM the OS's own code meets the fault.
        let at = phys(at);
        let (base, view) = self.ram.iter().find(|(base, view)| inside(at, N, *base, view.len()))?;
        let mut out = [0; N];
        view.read((at - base) as usize, &mut out);
        Some(out)
    }
    #[inline]
    fn load_some(&mut self, at: u32, bytes: &mut [u8]) -> Option<()> {
        let at = phys(at);
        let (base, view) = self
            .ram
            .iter()
            .find(|(base, view)| inside(at, bytes.len(), *base, view.len()))?;
        view.read((at - base) as usize, bytes);
        Some(())
    }
    #[inline]
    fn store<const N: usize>(&mut self, at: u32, bytes: &[u8; N]) {
        self.copy_in(phys(at), bytes);
    }
    #[inline]
    fn store_some(&mut self, at: u32, bytes: &[u8]) {
        self.copy_in(phys(at), bytes);
    }
}

fn inside(at: u32, len: usize, base: u32, size: usize) -> bool {
    at.checked_sub(base).is_some_and(|o| o as usize + len <= size)
}

impl Bus for VoiceBus {
    fn read8(&mut self, addr: u32) -> u8 {
        self.get::<1>(addr)[0]
    }
    fn read16(&mut self, addr: u32) -> u16 {
        u16::from_le_bytes(self.get(addr))
    }
    fn read32(&mut self, addr: u32) -> u32 {
        u32::from_le_bytes(self.get(addr))
    }
    fn write8(&mut self, addr: u32, value: u8) {
        self.copy_in(addr, &[value]);
    }
    fn write16(&mut self, addr: u32, value: u16) {
        self.copy_in(addr, &value.to_le_bytes());
    }
    fn write32(&mut self, addr: u32, value: u32) {
        self.copy_in(addr, &value.to_le_bytes());
    }
    fn pending_interrupt(&mut self) -> Option<(u8, u32)> {
        None
    }
    fn is_plain_memory(&self, phys: u32, _write: bool) -> bool {
        self.ram.iter().any(|(base, view)| phys.checked_sub(*base).is_some_and(|o| (o as usize) < view.len()))
    }
    fn mark_code_page(&mut self, phys: u32) {
        let page = phys >> 12;
        self.code_page_bits();
        if let Some(w) = self.code_pages.get_mut((page >> 6) as usize)
            && *w & (1 << (page & 63)) == 0
        {
            *w |= 1 << (page & 63);
            self.new_code.push(page << 12);
        }
    }
    fn ram_regions(&mut self) -> [RamRegion; 2] {
        let mut out = [RamRegion::EMPTY; 2];
        for (r, (base, view)) in out.iter_mut().zip(&self.ram) {
            *r = RamRegion { phys_base: *base, len: view.len() as u32, ptr: view.ptr() };
        }
        out
    }
    fn code_page_bits(&mut self) -> &[u64] {
        if self.code_pages.is_empty() {
            self.code_pages = vec![0; (1 << 16) / 64];
        }
        &self.code_pages
    }
}

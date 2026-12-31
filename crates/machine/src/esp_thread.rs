//! The effects chip on a thread of its own.
//!
//! The board hands over each batch of frames with its inputs and goes on. What the chip puts out for a
//! frame, to the DAC and back to the SH-4, arrives a fixed [`DELAY`] later on the machine's clock, so a run
//! gives the same sound whatever the threads do. Host-port writes keep their place between the frames; a
//! read, or anything else that needs the chip, waits until it has caught up.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;

use crate::dsp::{Chip, MAX_BATCH};

/// Frames from a frame's place on the clock to the arrival of its outputs: two of the OS's audio blocks,
/// 1.45 ms. The thread may be this far behind before the machine waits for it.
pub const DELAY: usize = 2 * MAX_BATCH;
/// Looks at the queue before the thread sleeps, or before a wait gives its core away.
const SPINS: u32 = 300;

/// What the chip puts out in one frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct FrameOut {
    pub(crate) dac: [i32; 8],
    pub(crate) dma: [i32; 8],
}

/// Edges of the chip's interrupt lines, and the falling ones of the first.
pub(crate) type Edges = (u64, u64);

enum Command {
    Write(u32, u8),
    Frames { words: Vec<[i32; 8]>, ext: Option<Vec<[i32; 2]>> },
}

struct Shared {
    chip: Mutex<Chip>,
    commands: Mutex<VecDeque<Command>>,
    results: Mutex<(VecDeque<FrameOut>, Edges)>,
    /// Commands ever given, and those that are done.
    given: AtomicU64,
    done: AtomicU64,
    busy_nanos: AtomicU64,
    stop: AtomicBool,
}

struct Remote {
    thread: Option<JoinHandle<()>>,
    /// Outputs that have come but are not due.
    late: VecDeque<FrameOut>,
}

/// The chip, with or without a thread.
pub(crate) struct ChipCell {
    shared: Arc<Shared>,
    submitted: u64,
    remote: Option<Remote>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Wait until `ready`.
fn wait(ready: impl Fn() -> bool) {
    let mut looks = 0u32;
    while !ready() {
        looks += 1;
        if looks < SPINS { std::hint::spin_loop() } else { std::thread::yield_now() }
    }
}

impl ChipCell {
    pub(crate) fn new(chip: Chip) -> Self {
        let shared = Shared {
            chip: Mutex::new(chip),
            commands: Mutex::default(),
            results: Mutex::default(),
            given: AtomicU64::new(0),
            done: AtomicU64::new(0),
            busy_nanos: AtomicU64::new(0),
            stop: AtomicBool::new(false),
        };
        Self { shared: Arc::new(shared), submitted: 0, remote: None }
    }

    /// The chip, once it has done all it was given.
    pub(crate) fn lock(&self) -> MutexGuard<'_, Chip> {
        wait(|| self.shared.done.load(Ordering::Acquire) == self.submitted);
        lock(&self.shared.chip)
    }

    pub(crate) fn is_threaded(&self) -> bool {
        self.remote.is_some()
    }

    /// Time the thread has worked.
    pub(crate) fn busy_nanos(&self) -> u64 {
        self.shared.busy_nanos.load(Ordering::Relaxed)
    }

    pub(crate) fn set_threaded(&mut self, on: bool) -> std::io::Result<()> {
        if on == self.remote.is_some() {
            return Ok(());
        }
        self.end();
        if on {
            self.shared.stop.store(false, Ordering::Release);
            let shared = self.shared.clone();
            let thread = std::thread::Builder::new().name("vxt-esp".into()).spawn(move || serve(&shared))?;
            let late = std::iter::repeat_n(FrameOut::default(), DELAY).collect();
            self.remote = Some(Remote { thread: Some(thread), late });
        }
        Ok(())
    }

    fn end(&mut self) {
        let Some(mut remote) = self.remote.take() else { return };
        drop(self.lock());
        self.shared.stop.store(true, Ordering::Release);
        if let Some(t) = remote.thread.take() {
            t.thread().unpark();
            let _ = t.join();
        }
        lock(&self.shared.results).0.clear();
    }

    fn submit(&mut self, command: Command) {
        lock(&self.shared.commands).push_back(command);
        self.submitted += 1;
        self.shared.given.store(self.submitted, Ordering::Release);
        if let Some(t) = self.remote.as_ref().and_then(|r| r.thread.as_ref()) {
            t.thread().unpark();
        }
    }

    pub(crate) fn host_write(&mut self, addr: u32, value: u8) {
        if self.remote.is_some() && self.shared.done.load(Ordering::Acquire) != self.submitted {
            self.submit(Command::Write(addr, value));
        } else {
            self.lock().host_write(addr, value);
        }
    }

    /// Run a frame for each of `words`, at most [`MAX_BATCH`]. `out` gets what is due now.
    pub(crate) fn run_frames(&mut self, words: &[[i32; 8]], ext: Option<&[[i32; 2]]>, out: &mut [FrameOut]) -> Edges {
        if self.remote.is_none() {
            return self.lock().run_frames(words, ext, out);
        }
        self.submit(Command::Frames { words: words.to_vec(), ext: ext.map(<[_]>::to_vec) });
        self.due(out)
    }

    /// A frame was run outside the queue: exchange its outputs for those that are due.
    pub(crate) fn exchange(&mut self, frame: FrameOut) -> FrameOut {
        drop(self.lock());
        let Some(remote) = self.remote.as_mut() else { return frame };
        remote.late.extend(lock(&self.shared.results).0.drain(..));
        remote.late.push_back(frame);
        remote.late.pop_front().unwrap_or_default()
    }

    fn due(&mut self, out: &mut [FrameOut]) -> Edges {
        let Some(remote) = self.remote.as_mut() else { return (0, 0) };
        let mut edges = (0, 0);
        let mut take = |late: &mut VecDeque<FrameOut>| {
            let mut r = lock(&self.shared.results);
            late.extend(r.0.drain(..));
            let e = std::mem::take(&mut r.1);
            edges = (edges.0 + e.0, edges.1 + e.1);
        };
        take(&mut remote.late);
        if remote.late.len() < out.len() {
            let mut seen = self.shared.done.load(Ordering::Acquire);
            take(&mut remote.late);
            while remote.late.len() < out.len() && seen != self.submitted {
                wait(|| self.shared.done.load(Ordering::Acquire) != seen);
                seen = self.shared.done.load(Ordering::Acquire);
                take(&mut remote.late);
            }
        }
        for o in out {
            *o = remote.late.pop_front().unwrap_or_default();
        }
        edges
    }
}

impl Drop for ChipCell {
    fn drop(&mut self) {
        self.end();
    }
}

fn serve(shared: &Shared) {
    let mut idle = 0u32;
    let mut out = [FrameOut::default(); MAX_BATCH];
    while !shared.stop.load(Ordering::Acquire) {
        let waiting = shared.given.load(Ordering::Acquire) != shared.done.load(Ordering::Relaxed);
        let next = if waiting { lock(&shared.commands).pop_front() } else { None };
        let Some(command) = next else {
            idle += 1;
            if idle < SPINS {
                std::hint::spin_loop();
            } else {
                std::thread::park();
                idle = 0;
            }
            continue;
        };
        idle = 0;
        // Whatever happens in the chip, the machine must not wait for ever.
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| match command {
            Command::Write(addr, value) => lock(&shared.chip).host_write(addr, value),
            Command::Frames { words, ext } => {
                let start = std::time::Instant::now();
                let edges = lock(&shared.chip).run_frames(&words, ext.as_deref(), &mut out[..words.len()]);
                let mut r = lock(&shared.results);
                r.0.extend(&out[..words.len()]);
                r.1 = (r.1.0 + edges.0, r.1.1 + edges.1);
                drop(r);
                shared.busy_nanos.fetch_add(start.elapsed().as_nanos() as u64, Ordering::Relaxed);
            }
        }));
        shared.done.fetch_add(1, Ordering::AcqRel);
    }
}

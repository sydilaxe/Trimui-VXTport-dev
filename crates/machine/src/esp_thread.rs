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
/// How long [`rest`] sleeps between two looks: short beside the 0.3 ms that a batch takes the chip on a small ARM core.
const REST: std::time::Duration = std::time::Duration::from_micros(30);
/// Frames that wait before a sleeping thread is woken for them. A wake costs both threads as much as several
/// frames; half of [`DELAY`] leaves the thread the other half to be on time.
const WAKE_FRAMES: usize = DELAY / 2;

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
    /// The thread sleeps, or is about to look one last time before it does.
    asleep: AtomicBool,
}

struct Remote {
    thread: Option<JoinHandle<()>>,
    /// Outputs that have come but are not due.
    late: VecDeque<FrameOut>,
    /// Frames given since the thread was last seen awake or woken.
    unseen: usize,
}

impl Remote {
    /// Wake the thread if it sleeps.
    fn wake(&mut self, shared: &Shared) {
        self.unseen = 0;
        if shared.asleep.swap(false, Ordering::SeqCst)
            && let Some(t) = &self.thread
        {
            t.thread().unpark();
        }
    }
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

/// Wait until `ready`, which the thread brings about; it must be awake.
fn wait(ready: impl Fn() -> bool) {
    let mut looks = 0u32;
    while !ready() {
        looks += 1;
        if looks < SPINS { std::hint::spin_loop() } else { std::thread::yield_now() }
    }
}

/// [`wait`] for outputs that are due. The thread has frames enough to go on with then, so nothing is lost if this
/// looks a little late, and the core rests: with little to play the machine waits here for much of its time.
fn rest(ready: impl Fn() -> bool) {
    for _ in 0..SPINS {
        if ready() {
            return;
        }
        std::hint::spin_loop();
    }
    while !ready() {
        std::thread::sleep(REST);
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
            asleep: AtomicBool::new(false),
        };
        Self { shared: Arc::new(shared), submitted: 0, remote: None }
    }

    /// The chip, once it has done all it was given.
    pub(crate) fn lock(&self) -> MutexGuard<'_, Chip> {
        if self.shared.done.load(Ordering::Acquire) != self.submitted {
            if self.shared.asleep.swap(false, Ordering::SeqCst)
                && let Some(t) = self.remote.as_ref().and_then(|r| r.thread.as_ref())
            {
                t.thread().unpark();
            }
            wait(|| self.shared.done.load(Ordering::Acquire) == self.submitted);
        }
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
            self.shared.asleep.store(false, Ordering::SeqCst);
            let shared = self.shared.clone();
            let thread = std::thread::Builder::new().name("vxt-esp".into()).spawn(move || {
                crate::cores::place(crate::cores::Role::Effects);
                serve(&shared);
            })?;
            let late = std::iter::repeat_n(FrameOut::default(), DELAY).collect();
            self.remote = Some(Remote { thread: Some(thread), late, unseen: 0 });
        }
        Ok(())
    }

    fn end(&mut self) {
        // The thread may sleep on work it was not woken for: `lock` wakes it, so it comes first.
        drop(self.lock());
        let Some(mut remote) = self.remote.take() else { return };
        self.shared.stop.store(true, Ordering::Release);
        if let Some(t) = remote.thread.take() {
            t.thread().unpark();
            let _ = t.join();
        }
        lock(&self.shared.results).0.clear();
    }

    fn submit(&mut self, command: Command) {
        let frames = if let Command::Frames { words, .. } = &command { words.len() } else { 0 };
        lock(&self.shared.commands).push_back(command);
        self.submitted += 1;
        self.shared.given.store(self.submitted, Ordering::SeqCst);
        if let Some(remote) = self.remote.as_mut() {
            if self.shared.asleep.load(Ordering::SeqCst) {
                remote.unseen += frames;
                if remote.unseen >= WAKE_FRAMES {
                    remote.wake(&self.shared);
                }
            } else {
                remote.unseen = 0;
            }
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
                remote.wake(&self.shared);
                rest(|| self.shared.done.load(Ordering::Acquire) != seen);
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
                shared.asleep.store(true, Ordering::SeqCst);
                // What was given before the store may have found the thread awake, so look once more.
                if shared.given.load(Ordering::SeqCst) != shared.done.load(Ordering::Relaxed) {
                    shared.asleep.store(false, Ordering::SeqCst);
                }
                while shared.asleep.load(Ordering::SeqCst) && !shared.stop.load(Ordering::Acquire) {
                    std::thread::park();
                }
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

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;
    use crate::dsp::DspEngine;

    /// Run `f` on a thread of its own; panics when it has not ended after a while.
    fn ends(f: impl FnOnce() + Send + 'static) {
        let (done, end) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            f();
            let _ = done.send(());
        });
        end.recv_timeout(Duration::from_secs(20)).expect("it hangs, or it failed");
    }

    /// Fewer frames than wake the thread are given while it sleeps: whatever needs the chip then wakes it.
    #[test]
    fn a_sleeping_thread_is_woken_when_it_is_needed() {
        for how in 0..4 {
            ends(move || {
                let mut cell = ChipCell::new(Chip::power_on(DspEngine::Interpreter, false));
                cell.set_threaded(true).expect("a thread");
                let mut out = [FrameOut::default(); MAX_BATCH];
                for _ in 0..20 {
                    while !cell.shared.asleep.load(Ordering::SeqCst) {
                        std::thread::yield_now();
                    }
                    cell.run_frames(&[[1; 8]; 3], None, &mut out[..3]);
                    match how {
                        0 => drop(cell.lock()),
                        1 => drop(cell.exchange(FrameOut::default())),
                        2 => {
                            cell.set_threaded(false).expect("no thread");
                            cell.set_threaded(true).expect("a thread");
                        }
                        // More than are late: `due` has to wait for them.
                        _ => {
                            for _ in 0..5 {
                                cell.run_frames(&[[1; 8]; MAX_BATCH], None, &mut out);
                            }
                        }
                    }
                }
                cell.run_frames(&[[1; 8]; 3], None, &mut out[..3]);
            });
        }
    }
}

//! Delta snapshots: a machine state stored as the pages that differ from a base snapshot.
//!
//! The state is the snapshot payload: the bincode encoding of the [`Machine`] followed by the
//! bincode encoding of its DSP, exactly the bytes a snapshot file holds after its header, before
//! compression. A delta holds the payload split into [`PAGE_SIZE`] pages, of which only the pages
//! that differ from the base are stored. Applying a delta to the same base gives back the payload
//! byte for byte; the decoded machine then continues exactly as the saved one would.
//!
//! File layout, little-endian:
//!
//! | bytes      | field                                                          |
//! |------------|----------------------------------------------------------------|
//! | 0..8       | [`DELTA_MAGIC`]                                                |
//! | 8..12      | [`DELTA_FORMAT`]                                               |
//! | 12..16     | snapshot format version the payload encoding belongs to        |
//! | 16..20     | page size in bytes                                             |
//! | 20..28     | payload length                                                 |
//! | 28..32     | CRC-32 of the payload the delta reconstructs                   |
//! | 32..36     | CRC-32 of the base payload                                     |
//! | 36         | length `n` of the package tag (at most 255)                    |
//! | 37..37+n   | package tag, UTF-8 (the caller's package identity, e.g. its SHA-256) |
//! | rest       | packed (see [`crate::packed`]; a zlib stream in layout 1): operations over the pages in order: `0` + LEB128 count (a run of pages equal to the base at the same place); `1` + zigzag LEB128 shift + LEB128 count (a run equal to the base `shift` bytes away); `2` + LEB128 count + the pages' bytes (a run stored in the delta) |
//!
//! Why shifts: a length change in one serialized field moves every byte after it, so pages that
//! are unchanged in content sit a few bytes away from their place in the base. Matching them at a
//! small shift keeps the delta to the pages that really changed.
//!
//! Every check that can fail on a damaged or mismatched delta returns a [`DeltaError`]; none of
//! them panics.

use std::fmt;
use std::fs::File;
use std::io::{self, BufReader, Read, Write};
use std::path::Path;

use flate2::read::ZlibDecoder;

use crate::snapshot::{HEADER_LEN, MAGIC, PACKED, Payload};
use crate::{Machine, Model, SNAPSHOT_VERSION, packed};

/// Delta layout version written after [`DELTA_MAGIC`].
pub const DELTA_FORMAT: u32 = 2;
/// The layout before, which is still read.
const STREAM_FORMAT: u32 = 1;
/// Page size of the split. A page is the unit of comparison and of storage.
pub const PAGE_SIZE: usize = 4096;
/// File magic of a delta.
pub const DELTA_MAGIC: &[u8; 8] = b"VSEMDLTA";
/// Longest package tag a delta can carry.
pub const MAX_TAG_LEN: usize = 255;
/// Largest payload a delta may describe. A guard against a corrupt length field.
const MAX_PAYLOAD: u64 = 1 << 31;
/// Bytes of the fixed header, before the package tag.
const FIXED_HEADER_LEN: usize = 37;
/// Offset of the package tag in a delta.
pub const TAG_OFFSET: usize = FIXED_HEADER_LEN;

/// Why a delta could not be made or applied.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeltaError {
    /// Not a delta, or a delta layout or snapshot version this build does not read.
    Format(String),
    /// Made for another package or another snapshot format version than the one given.
    Mismatch(String),
    /// The base is not the payload the delta was made against.
    BaseMismatch,
    /// The data is damaged, truncated, or does not decode to a machine.
    Corrupt(String),
}

impl fmt::Display for DeltaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Format(m) => write!(f, "not a readable state delta: {m}"),
            Self::Mismatch(m) => write!(f, "state delta does not match: {m}"),
            Self::BaseMismatch => write!(f, "state delta was made against a different base snapshot"),
            Self::Corrupt(m) => write!(f, "state delta is damaged: {m}"),
        }
    }
}

impl std::error::Error for DeltaError {}

/// The header of a delta, as read without applying it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DeltaInfo {
    /// Layout version of the delta.
    pub format: u32,
    /// Snapshot format version of the payload encoding.
    pub snapshot_version: u32,
    /// Length of the payload the delta reconstructs.
    pub payload_len: u64,
    /// CRC-32 of that payload.
    pub payload_crc: u32,
    /// CRC-32 of the base payload the delta was made against.
    pub base_crc: u32,
    /// The package tag the delta was made for.
    pub package: String,
}

/// CRC-32 (IEEE) of `bytes`, hardware-accelerated where the CPU has it. It identifies a payload
/// well enough here: a base is already pinned by the package and snapshot version it was booted
/// from, and a SHA-256 of a 200 MB state costs about a second on every save.
#[must_use]
pub fn checksum(bytes: &[u8]) -> u32 {
    packed::crc(bytes)
}

/// The payload of a snapshot file: the bytes the snapshot's zlib stream holds, which are the
/// machine's encoding followed by the DSP's. This is the base a delta is made against.
///
/// # Errors
/// Fails if the file cannot be read, is not a snapshot of the current format version, or its
/// compressed stream is damaged.
pub fn snapshot_payload(path: &Path) -> io::Result<Vec<u8>> {
    snapshot_payload_from(BufReader::new(File::open(path)?))
}

/// [`snapshot_payload`] for bytes already in memory or in another reader, the file's bytes as
/// [`crate::snapshot::save_to`] wrote them.
///
/// # Errors
/// As [`snapshot_payload`].
pub fn snapshot_payload_from(input: impl Read) -> io::Result<Vec<u8>> {
    let mut out = Vec::new();
    snapshot_payload_reader(input)?.read_to_end(&mut out)?;
    Ok(out)
}

/// [`snapshot_payload_from`] as a stream, for a caller that cannot hold a second payload in memory.
///
/// # Errors
/// Fails if the input cannot be read or is not a snapshot of the current format version.
pub fn snapshot_payload_reader<R: Read>(mut input: R) -> io::Result<impl Read + use<R>> {
    let mut header = [0u8; HEADER_LEN];
    input.read_exact(&mut header)?;
    check_snapshot_header(&header)?;
    Payload::new(input)
}

fn check_snapshot_header(header: &[u8; HEADER_LEN]) -> io::Result<()> {
    if header[..MAGIC.len()] != MAGIC[..] {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "not a V-Synth machine snapshot (bad magic)"));
    }
    let version = u32::from_le_bytes([header[8], header[9], header[10], header[11]]);
    if version != SNAPSHOT_VERSION {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!("snapshot format version {version} is not the current version {SNAPSHOT_VERSION}"),
        ));
    }
    Ok(())
}

/// [`snapshot_payload_from`] for a whole file in memory, by all cores where its layout lets them. With it, whether
/// it did: [`repacked`] makes such a file of an older one.
///
/// # Errors
/// As [`snapshot_payload`].
pub fn snapshot_payload_of(file: &[u8]) -> io::Result<(Vec<u8>, bool)> {
    match file.split_first_chunk() {
        Some((header, [PACKED, body @ ..])) => {
            check_snapshot_header(header)?;
            packed::unpack(body).map(|payload| (payload, true))
        }
        _ => snapshot_payload_from(file).map(|payload| (payload, false)),
    }
}

/// The snapshot file that holds `payload`.
#[must_use]
pub fn repacked(payload: &[u8]) -> Vec<u8> {
    let mut out = [&MAGIC[..], &SNAPSHOT_VERSION.to_le_bytes(), &[PACKED]].concat();
    out.append(&mut packed::pack(payload));
    out
}

/// The delta from `base` to `payload`, two state payloads (see [`Machine::payload`]). This is what
/// [`Machine::state_delta`] does, for a caller that has the payload already.
///
/// # Panics
/// If `package` is longer than [`MAX_TAG_LEN`] bytes.
#[must_use]
pub fn encode_delta(base: &[u8], payload: &[u8], package: &str) -> Vec<u8> {
    encode_pages(base, payload, package)
}

/// [`encode_delta`] for a caller that keeps the base's [`checksum`] (computed once, with the base).
#[must_use]
pub fn encode_delta_with_base_crc(base: &[u8], base_crc: u32, payload: &[u8], package: &str) -> Vec<u8> {
    encode_pages_crc(base, base_crc, payload, package)
}

/// Makes a delta from a payload that is written to it, against a base that is read as a stream: a few
/// pages of either are in memory at a time. The same bytes as [`encode_delta`] gives.
struct DeltaWriter<R> {
    window: Window<R>,
    ops: Ops,
    /// The page being filled.
    page: Vec<u8>,
    len: usize,
    crc: crc32fast::Hasher,
}

impl<R: Read> DeltaWriter<R> {
    fn new(base: R) -> Self {
        let window = Window { input: base, crc: crc32fast::Hasher::new(), held: Vec::new(), at: 0, ended: false };
        Self { window, ops: Ops::default(), page: Vec::with_capacity(PAGE_SIZE), len: 0, crc: crc32fast::Hasher::new() }
    }

    fn take_page(&mut self) -> io::Result<()> {
        let start = self.len - self.page.len();
        self.window.cover(&(start..self.len))?;
        let kind = locate(&self.window.held, self.window.at, &self.page, start, self.ops.hint);
        self.ops.push(kind, &self.page);
        self.crc.update(&self.page);
        self.page.clear();
        Ok(())
    }

    fn finish(mut self, package: &str) -> io::Result<Vec<u8>> {
        if !self.page.is_empty() {
            self.take_page()?;
        }
        let base_crc = self.window.finish()?;
        Ok(finish_delta(&self.ops.done(), base_crc, self.len, self.crc.finalize(), package))
    }
}

impl<R: Read> Write for DeltaWriter<R> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let n = buf.len().min(PAGE_SIZE - self.page.len());
        self.page.extend_from_slice(&buf[..n]);
        self.len += n;
        if self.page.len() == PAGE_SIZE {
            self.take_page()?;
        }
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// The part of a streamed base around the page being looked for.
struct Window<R> {
    input: R,
    crc: crc32fast::Hasher,
    held: Vec<u8>,
    /// Where `held` starts in the base.
    at: usize,
    ended: bool,
}

impl<R: Read> Window<R> {
    /// Bytes read, and dropped, at a time.
    const STEP: usize = 1 << 20;

    /// Hold all of the base that [`locate`] may look at for `range`. Ranges only move forward.
    fn cover(&mut self, range: &std::ops::Range<usize>) -> io::Result<()> {
        let reach = SHIFT_RANGE.unsigned_abs();
        let from = range.start.saturating_sub(reach);
        if from >= self.at + Self::STEP {
            let gone = (from - self.at).min(self.held.len());
            self.held.drain(..gone);
            self.at += gone;
        }
        while !self.ended && self.at + self.held.len() < range.end + reach {
            self.more()?;
        }
        Ok(())
    }

    fn more(&mut self) -> io::Result<()> {
        let old = self.held.len();
        let read = (&mut self.input).take(Self::STEP as u64).read_to_end(&mut self.held)?;
        self.crc.update(&self.held[old..]);
        self.ended = read == 0;
        Ok(())
    }

    /// Read what is left; the checksum of the whole base.
    fn finish(mut self) -> io::Result<u32> {
        while !self.ended {
            self.held.clear();
            self.more()?;
        }
        Ok(self.crc.finalize())
    }
}

/// Read a delta's header without applying it.
///
/// # Errors
/// Fails if the bytes are not a delta of a layout this build reads.
pub fn inspect(delta: &[u8]) -> Result<DeltaInfo, DeltaError> {
    parse_header(delta).map(|(info, _)| info)
}

/// Whether a delta is all there: a file cut short, or with a hole, is not. It is not applied, so what it
/// describes may still not fit this build.
#[must_use]
pub fn intact(delta: &[u8]) -> bool {
    let Ok((info, body_at)) = parse_header(delta) else { return false };
    let Some(body) = delta.get(body_at..) else { return false };
    if info.format != STREAM_FORMAT {
        return packed::intact(body);
    }
    let mut stream = ZlibDecoder::new(body);
    io::copy(&mut stream, &mut io::sink()).is_ok() && stream.total_in() as usize == body.len()
}

impl Machine {
    /// The state as the bytes a snapshot holds before compression: this machine's encoding,
    /// then its DSP's. Two machines in the same state give the same bytes.
    ///
    /// # Panics
    /// Never in practice: the encoding of the machine's own types cannot fail.
    #[must_use]
    pub fn payload(&self) -> Vec<u8> {
        let mut out = Vec::new();
        self.payload_into(&mut out);
        out
    }

    /// [`payload`](Self::payload) into `out`, which is cleared first. Keeps `out`'s capacity, so a
    /// caller that encodes the state again and again reuses one buffer instead of allocating (and
    /// faulting in) a fresh one of the state's size each time.
    ///
    /// # Panics
    /// Never in practice: the encoding of the machine's own types cannot fail.
    pub fn payload_into(&self, out: &mut Vec<u8>) {
        let cfg = bincode::config::standard();
        out.clear();
        bincode::serde::encode_into_std_write(self, &mut *out, cfg).expect("the machine encodes");
        bincode::serde::encode_into_std_write(&self.board.dsp, &mut *out, cfg).expect("the DSP encodes");
    }

    /// [`payload_into`](Self::payload_into), asking `stop` before each `piece` bytes (and before the
    /// first): once it says yes the encode ends there, `out` holds only the part made so far, and
    /// this returns `false`. Run to the end it returns `true` and `out` holds the same bytes as
    /// `payload_into` gives. The machine is not touched, so a caller that stops loses nothing but
    /// the time spent; one that finishes has a consistent state.
    pub fn payload_into_until(&self, out: &mut Vec<u8>, piece: usize, stop: impl FnMut() -> bool) -> bool {
        let cfg = bincode::config::standard();
        out.clear();
        let mut pieces = Pieces { out, piece: piece.max(1), next: 0, stop };
        bincode::serde::encode_into_std_write(self, &mut pieces, cfg).is_ok()
            && bincode::serde::encode_into_std_write(&self.board.dsp, &mut pieces, cfg).is_ok()
    }

    /// Length in bytes of [`payload`](Self::payload), counted without building it. A caller that
    /// will encode into a buffer sizes the buffer from this, so the encode does not grow it.
    ///
    /// # Panics
    /// Never in practice: the encoding of the machine's own types cannot fail.
    #[must_use]
    pub fn payload_len(&self) -> usize {
        let cfg = bincode::config::standard();
        let mut size = bincode::enc::write::SizeWriter::default();
        bincode::serde::encode_into_writer(self, &mut size, cfg).expect("the machine encodes");
        bincode::serde::encode_into_writer(&self.board.dsp, &mut size, cfg).expect("the DSP encodes");
        size.bytes_written
    }

    /// The delta that turns `base` into this machine's state. `base` is the payload of the base
    /// snapshot (see [`snapshot_payload`]); `package` identifies the package the state belongs to
    /// and is stored in the delta.
    ///
    /// # Panics
    /// If `package` is longer than [`MAX_TAG_LEN`] bytes.
    #[must_use]
    pub fn state_delta(&self, base: &[u8], package: &str) -> Vec<u8> {
        encode_pages(base, &self.payload(), package)
    }

    /// [`state_delta`](Self::state_delta) with the base read as a stream and this machine's payload
    /// never in memory as a whole. Slower: the base is unpacked while the machine waits.
    ///
    /// # Errors
    /// Fails if the base cannot be read.
    ///
    /// # Panics
    /// If `package` is longer than [`MAX_TAG_LEN`] bytes.
    pub fn state_delta_streamed(&self, base: impl Read, package: &str) -> io::Result<Vec<u8>> {
        let cfg = bincode::config::standard();
        let mut out = DeltaWriter::new(base);
        bincode::serde::encode_into_std_write(self, &mut out, cfg).map_err(io::Error::other)?;
        bincode::serde::encode_into_std_write(&self.board.dsp, &mut out, cfg).map_err(io::Error::other)?;
        out.finish(package)
    }

    /// The machine a delta describes, rebuilt on `base`.
    ///
    /// # Errors
    /// Fails if the delta is not readable, was made for another package or snapshot version, was
    /// made against another base, or is damaged.
    pub fn from_delta(base: &[u8], delta: &[u8], package: &str) -> Result<Machine, DeltaError> {
        let payload = apply_pages(base.to_vec(), delta, package)?;
        from_payload(&payload)
    }

    /// [`from_delta`](Self::from_delta) that turns `base` itself into the payload, so there is never
    /// a second one in memory.
    ///
    /// # Errors
    /// As [`from_delta`](Self::from_delta).
    pub fn from_delta_owned(base: Vec<u8>, delta: &[u8], package: &str) -> Result<Machine, DeltaError> {
        let payload = apply_pages(base, delta, package)?;
        from_payload(&payload)
    }
}

/// A writer into a `Vec` that asks `stop` before every `piece` bytes and fails the write once it
/// says yes (see [`Machine::payload_into_until`]). A write longer than what is left of a piece is
/// taken in part, so a large memory is split too.
struct Pieces<'a, F: FnMut() -> bool> {
    out: &'a mut Vec<u8>,
    piece: usize,
    /// The length at which `stop` is asked next.
    next: usize,
    stop: F,
}

impl<F: FnMut() -> bool> Write for Pieces<'_, F> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        if self.out.len() >= self.next {
            if (self.stop)() {
                return Err(io::Error::other("the encode was stopped"));
            }
            self.next = self.out.len() + self.piece;
        }
        let n = buf.len().min(self.next - self.out.len());
        self.out.extend_from_slice(&buf[..n]);
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// Decode a payload: the machine, then the DSP, with the same post-load step a snapshot file gets.
fn from_payload(bytes: &[u8]) -> Result<Machine, DeltaError> {
    let cfg = bincode::config::standard();
    let corrupt = |e: bincode::error::DecodeError| DeltaError::Corrupt(e.to_string());
    let (mut machine, used): (Machine, usize) = bincode::serde::decode_from_slice(bytes, cfg).map_err(corrupt)?;
    let (mut dsp, used_dsp): (crate::dsp::Dsp, usize) =
        bincode::serde::decode_from_slice(&bytes[used..], cfg).map_err(corrupt)?;
    if used + used_dsp != bytes.len() {
        return Err(DeltaError::Corrupt("trailing data after the DSP state".into()));
    }
    dsp.after_load();
    machine.board.dsp = dsp;
    Ok(machine)
}

/// The memories of a state payload a reader of the synth's RAM needs, borrowed from the payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PayloadRams<'a> {
    /// The model whose board the payload holds.
    pub model: Model,
    /// SDRAM (area 3).
    pub sdram: &'a [u8],
    /// The XT's second RAM bank (empty on the V-Synth).
    pub xt_ram: &'a [u8],
}

/// The start of a payload, up to the two RAMs: the fields of [`Machine`] and [`crate::Board`] in
/// their order (bincode writes a nested struct's fields in place, with no framing).
#[derive(serde::Deserialize)]
struct PayloadStart<'a> {
    _cpu: crate::Cpu,
    model: Model,
    #[serde(borrow)]
    _flash: crate::flash::FlashInPayload<'a>,
    sdram: &'a [u8],
    xt_ram: &'a [u8],
}

/// The model, SDRAM and XT RAM of a state payload (see [`Machine::payload`]), read in place: only the
/// CPU and the flash's small state ahead of them are decoded, nothing of the size of a RAM is copied.
/// For a reader of the synth's memory at a saved moment that has the payload but not the machine.
///
/// # Errors
/// [`DeltaError::Corrupt`] if the bytes do not start like a machine's payload.
pub fn payload_rams(payload: &[u8]) -> Result<PayloadRams<'_>, DeltaError> {
    let cfg = bincode::config::standard();
    let (start, _): (PayloadStart<'_>, usize) =
        bincode::serde::borrow_decode_from_slice(payload, cfg).map_err(|e| DeltaError::Corrupt(e.to_string()))?;
    Ok(PayloadRams { model: start.model, sdram: start.sdram, xt_ram: start.xt_ram })
}

/// Number of pages a payload of `len` bytes is split into.
fn page_count(len: usize) -> usize {
    len.div_ceil(PAGE_SIZE)
}

/// Byte range of page `index` in a payload of `len` bytes (the last page may be short).
fn page_range(index: usize, len: usize) -> std::ops::Range<usize> {
    let start = index * PAGE_SIZE;
    start..(start + PAGE_SIZE).min(len)
}

/// How far, in bytes, a page may sit from its aligned position in the base and still be copied from
/// the base. Length changes of a few bytes in one section shift everything after it, so a page
/// unchanged in content is found at a small offset from where it was.
const SHIFT_RANGE: isize = 2048;

/// Runs of pages, as the encoder writes them. A run covers consecutive pages.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    /// Identical to the base at the aligned position.
    Same,
    /// Identical to the base at `shift` bytes from the aligned position.
    Shifted(isize),
    /// Stored in the delta.
    Literal,
}

const OP_SAME: u8 = 0;
const OP_SHIFTED: u8 = 1;
const OP_LITERAL: u8 = 2;

/// Where `page`, which starts at `at_page` in the payload, sits in the base, if it is there at all. `held` is the base from byte
/// `at` on: all of it, or at least the part within [`SHIFT_RANGE`] of the page.
fn locate(held: &[u8], at: usize, page: &[u8], at_page: usize, hint: isize) -> Kind {
    let base_at = |start: usize| start.checked_sub(at).and_then(|s| held.get(s..s + page.len()));
    if base_at(at_page) == Some(page) {
        return Kind::Same;
    }
    let matches = |d: isize| {
        let Ok(start) = usize::try_from(at_page as isize + d) else {
            return false;
        };
        base_at(start) == Some(page)
    };
    if hint != 0 && matches(hint) {
        return Kind::Shifted(hint);
    }
    // The nearest place that starts as the page does, and goes on like it.
    let Some((&first, _)) = page.split_first_chunk::<8>() else {
        return (1..=SHIFT_RANGE).flat_map(|k| [k, -k]).find(|&d| matches(d)).map_or(Kind::Literal, Kind::Shifted);
    };
    let reach = SHIFT_RANGE.unsigned_abs();
    let (from, to) = (at_page.saturating_sub(reach).max(at), at_page + reach + first.len());
    let around = held.get(from - at..(to - at).min(held.len())).unwrap_or_default();
    let mut best = Kind::Literal;
    let mut nearest = isize::MAX;
    for (i, _) in around.windows(first.len()).enumerate().filter(|(_, w)| *w == first) {
        let d = (from + i) as isize - at_page as isize;
        // The one behind comes after the one ahead at the same distance.
        let far = 2 * d.abs() + isize::from(d < 0);
        if d != 0 && far < nearest && matches(d) {
            (best, nearest) = (Kind::Shifted(d), far);
        }
    }
    best
}

/// Delta between two byte strings, page by page. The base may be shorter or longer than `current`;
/// a page absent from the base can only be stored.
fn encode_pages(base: &[u8], current: &[u8], package: &str) -> Vec<u8> {
    encode_pages_crc(base, checksum(base), current, package)
}

/// [`encode_pages`] with the base's checksum given.
fn encode_pages_crc(base: &[u8], base_crc: u32, current: &[u8], package: &str) -> Vec<u8> {
    let mut ops = Ops::default();
    for index in 0..page_count(current.len()) {
        let range = page_range(index, current.len());
        let kind = locate(base, 0, &current[range.clone()], range.start, ops.hint);
        ops.push(kind, &current[range]);
    }
    finish_delta(&ops.done(), base_crc, current.len(), checksum(current), package)
}

/// The operations of a delta as they are made, page by page.
#[derive(Default)]
struct Ops {
    body: Vec<u8>,
    /// The kind of the last run and its pages so far.
    pending: Option<(Kind, usize)>,
    /// The last shift a page was found at.
    hint: isize,
    literal: Vec<u8>,
}

impl Ops {
    fn push(&mut self, kind: Kind, page: &[u8]) {
        if let Kind::Shifted(d) = kind {
            self.hint = d;
        }
        match &mut self.pending {
            Some((k, n)) if *k == kind => *n += 1,
            _ => {
                self.flush();
                self.pending = Some((kind, 1));
            }
        }
        if kind == Kind::Literal {
            self.literal.extend_from_slice(page);
        }
    }

    fn flush(&mut self) {
        let Some((kind, pages)) = self.pending.take() else { return };
        match kind {
            Kind::Same => self.body.push(OP_SAME),
            Kind::Shifted(d) => {
                self.body.push(OP_SHIFTED);
                put_varint(&mut self.body, zigzag(d));
            }
            Kind::Literal => self.body.push(OP_LITERAL),
        }
        put_varint(&mut self.body, pages as u64);
        self.body.append(&mut self.literal);
    }

    fn done(mut self) -> Vec<u8> {
        self.flush();
        self.body
    }
}

/// A delta file: the header, then the compressed operations.
fn finish_delta(body: &[u8], base_crc: u32, len: usize, crc: u32, package: &str) -> Vec<u8> {
    assert!(package.len() <= MAX_TAG_LEN, "package tag longer than {MAX_TAG_LEN} bytes");
    let compressed = packed::pack(body);

    let mut out = Vec::with_capacity(FIXED_HEADER_LEN + package.len() + compressed.len());
    out.extend_from_slice(DELTA_MAGIC);
    out.extend_from_slice(&DELTA_FORMAT.to_le_bytes());
    out.extend_from_slice(&SNAPSHOT_VERSION.to_le_bytes());
    out.extend_from_slice(&(PAGE_SIZE as u32).to_le_bytes());
    out.extend_from_slice(&(len as u64).to_le_bytes());
    out.extend_from_slice(&crc.to_le_bytes());
    out.extend_from_slice(&base_crc.to_le_bytes());
    out.push(package.len() as u8);
    out.extend_from_slice(package.as_bytes());
    out.extend_from_slice(&compressed);
    out
}

/// Rebuild the payload a delta describes, in place of `base`.
fn apply_pages(base: Vec<u8>, delta: &[u8], package: &str) -> Result<Vec<u8>, DeltaError> {
    let (info, body_at) = parse_header(delta)?;
    if info.snapshot_version != SNAPSHOT_VERSION {
        return Err(DeltaError::Mismatch(format!(
            "snapshot format version {}, this build is version {SNAPSHOT_VERSION}",
            info.snapshot_version
        )));
    }
    if info.package != package {
        return Err(DeltaError::Mismatch(format!("made for package {:?}, not {package:?}", info.package)));
    }
    if checksum(&base) != info.base_crc {
        return Err(DeltaError::BaseMismatch);
    }
    let len = usize::try_from(info.payload_len).map_err(|_| DeltaError::Corrupt("payload length".into()))?;
    let pages = page_count(len);

    // Pages not stored are copied from the base at their aligned position.
    let base_len = base.len();
    let mut out = base;
    // A shifted page may read the base a little past the new end, so it is cut only afterwards.
    out.resize(base_len.max(len), 0);
    // The base's bytes just before the page being written, which the pages before it replaced.
    let mut before = [0u8; PAGE_SIZE];

    let max_body = pages * (PAGE_SIZE + 24) + 16;
    let corrupt = |e: io::Error| DeltaError::Corrupt(e.to_string());
    let (body, whole) = if info.format == STREAM_FORMAT {
        let mut stream = ZlibDecoder::new(&delta[body_at..]);
        let mut body = Vec::new();
        (&mut stream).take(max_body as u64 + 1).read_to_end(&mut body).map_err(corrupt)?;
        (body, stream.total_in() as usize == delta.len() - body_at)
    } else {
        (packed::unpack(&delta[body_at..]).map_err(corrupt)?, true)
    };
    if body.len() > max_body || !whole {
        return Err(DeltaError::Corrupt("operation stream longer than its page count, or trailing data".into()));
    }

    let mut pos = 0usize;
    let mut next = 0usize;
    while next < pages {
        let op = *body.get(pos).ok_or_else(|| DeltaError::Corrupt("truncated operation stream".into()))?;
        pos += 1;
        let (shift, count) = match op {
            OP_SHIFTED => {
                let shift = unzigzag(get_varint(&body, &mut pos)?);
                (shift, get_varint(&body, &mut pos)?)
            }
            OP_SAME | OP_LITERAL => (0, get_varint(&body, &mut pos)?),
            _ => return Err(DeltaError::Corrupt(format!("unknown operation {op}"))),
        };
        let count = usize::try_from(count)
            .ok()
            .filter(|&c| c > 0 && c <= pages - next)
            .ok_or_else(|| DeltaError::Corrupt("run longer than the remaining pages".into()))?;
        for index in next..next + count {
            let range = page_range(index, len);
            let mut old = [0u8; PAGE_SIZE];
            old[..range.len()].copy_from_slice(&out[range.clone()]);
            match op {
                OP_SAME => {
                    if base_len < range.end {
                        return Err(DeltaError::Corrupt("unchanged page beyond the base".into()));
                    }
                }
                OP_SHIFTED => {
                    let start = usize::try_from(range.start as isize + shift)
                        .ok()
                        .filter(|&s| s + range.len() <= base_len && shift.unsigned_abs() <= PAGE_SIZE)
                        .ok_or_else(|| DeltaError::Corrupt("shifted page outside the base".into()))?;
                    let behind = range.start.saturating_sub(start).min(range.len());
                    out.copy_within(start + behind..start + range.len(), range.start + behind);
                    let from = PAGE_SIZE - range.start.saturating_sub(start);
                    out[range.start..range.start + behind].copy_from_slice(&before[from..from + behind]);
                }
                _ => {
                    let page = body
                        .get(pos..pos + range.len())
                        .ok_or_else(|| DeltaError::Corrupt("truncated literal page".into()))?;
                    out[range.clone()].copy_from_slice(page);
                    pos += range.len();
                }
            }
            before = old;
        }
        next += count;
    }
    if pos != body.len() {
        return Err(DeltaError::Corrupt("data after the last operation".into()));
    }
    out.truncate(len);
    if checksum(&out) != info.payload_crc {
        return Err(DeltaError::Corrupt("the rebuilt state fails its checksum".into()));
    }
    Ok(out)
}

fn zigzag(v: isize) -> u64 {
    ((v << 1) ^ (v >> (isize::BITS - 1))) as usize as u64
}

fn unzigzag(v: u64) -> isize {
    let v = v as usize as isize;
    (v >> 1) ^ -(v & 1)
}

/// Parse and sanity-check the header; returns it with the offset of the compressed body.
fn parse_header(delta: &[u8]) -> Result<(DeltaInfo, usize), DeltaError> {
    if delta.len() < FIXED_HEADER_LEN {
        return Err(DeltaError::Format("shorter than the header".into()));
    }
    if delta[..8] != DELTA_MAGIC[..] {
        return Err(DeltaError::Format("bad magic".into()));
    }
    let u32_at = |at: usize| u32::from_le_bytes([delta[at], delta[at + 1], delta[at + 2], delta[at + 3]]);
    let format = u32_at(8);
    if !(STREAM_FORMAT..=DELTA_FORMAT).contains(&format) {
        return Err(DeltaError::Format(format!("layout version {format} (this build reads {DELTA_FORMAT})")));
    }
    let snapshot_version = u32_at(12);
    if u32_at(16) as usize != PAGE_SIZE {
        return Err(DeltaError::Format(format!("page size {} (this build uses {PAGE_SIZE})", u32_at(16))));
    }
    let mut payload_len = [0u8; 8];
    payload_len.copy_from_slice(&delta[20..28]);
    let payload_len = u64::from_le_bytes(payload_len);
    if payload_len > MAX_PAYLOAD {
        return Err(DeltaError::Corrupt(format!("payload length {payload_len} is implausible")));
    }
    let tag_len = usize::from(delta[36]);
    let body_at = FIXED_HEADER_LEN + tag_len;
    let tag = delta.get(FIXED_HEADER_LEN..body_at).ok_or_else(|| DeltaError::Corrupt("truncated package tag".into()))?;
    let package = String::from_utf8(tag.to_vec()).map_err(|_| DeltaError::Format("package tag is not UTF-8".into()))?;
    let info = DeltaInfo {
        format,
        snapshot_version,
        payload_len,
        payload_crc: u32_at(28),
        base_crc: u32_at(32),
        package,
    };
    Ok((info, body_at))
}

fn put_varint(out: &mut Vec<u8>, mut value: u64) {
    loop {
        let low = (value & 0x7f) as u8;
        value >>= 7;
        if value == 0 {
            out.push(low);
            return;
        }
        out.push(low | 0x80);
    }
}

fn get_varint(data: &[u8], pos: &mut usize) -> Result<u64, DeltaError> {
    let mut value = 0u64;
    for shift in (0..70).step_by(7) {
        let byte = *data.get(*pos).ok_or_else(|| DeltaError::Corrupt("truncated record".into()))?;
        *pos += 1;
        if shift == 63 && byte > 1 {
            break;
        }
        value |= u64::from(byte & 0x7f) << shift;
        if byte & 0x80 == 0 {
            return Ok(value);
        }
    }
    Err(DeltaError::Corrupt("record count overflows".into()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Model;

    /// 4 KiB synthetic flash image: a counter loop at the reset vector (`0xA000_0000`), the same
    /// program the snapshot tests use.
    fn counter_flash() -> Vec<u8> {
        let mut flash = vec![0xFF_u8; 0x1000];
        let code: [u16; 5] = [0xD202, 0x7101, 0x2212, 0xAFFC, 0x0009];
        for (i, w) in code.iter().enumerate() {
            flash[2 * i..2 * i + 2].copy_from_slice(&w.to_le_bytes());
        }
        flash[0x0C..0x10].copy_from_slice(&0xAC00_0000_u32.to_le_bytes());
        flash
    }

    /// Deterministic pseudo-random bytes (xorshift), so the tests need no randomness source.
    fn noise(len: usize, mut seed: u64) -> Vec<u8> {
        (0..len)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                (seed >> 24) as u8
            })
            .collect()
    }

    /// Bytes put in and taken out shift every page after them, by up to the range the encoder looks
    /// in: the rebuilt payload is right although it is made in the base's own memory, and a base
    /// read as a stream gives the same delta.
    #[test]
    fn shifted_pages_rebuild_in_place_and_streamed() {
        let base = noise(700 * PAGE_SIZE + 77, 9);
        for shift in [1, 7, 2047, 2048] {
            let mut longer = base.clone();
            longer.splice(5000..5000, noise(shift, 3));
            let mut shorter = base.clone();
            shorter.drain(5000..5000 + shift);
            let mut both = longer.clone();
            both.drain(300 * PAGE_SIZE..300 * PAGE_SIZE + shift + 1);
            for current in [longer, shorter, both] {
                let delta = encode_pages(&base, &current, "pkg");
                assert!(delta.len() < 8 * PAGE_SIZE, "shift {shift}: the pages were found");
                assert!(apply_pages(base.clone(), &delta, "pkg").expect("apply") == current, "shift {shift}");
                let mut streamed = DeltaWriter::new(&base[..]);
                streamed.write_all(&current).expect("stream");
                assert!(streamed.finish("pkg").expect("stream") == delta, "shift {shift}");
            }
        }
    }

    #[test]
    fn pages_round_trip_across_length_changes() {
        let base = noise(3 * PAGE_SIZE + 100, 1);
        let mut shorter = base[..2 * PAGE_SIZE + 7].to_vec();
        shorter[5000] ^= 0x5A;
        let mut longer = base.clone();
        longer.extend_from_slice(&noise(PAGE_SIZE + 3, 2));
        longer[10] ^= 1;
        for current in [&base[..], &shorter[..], &longer[..], &[][..]] {
            let delta = encode_pages(&base, current, "pkg");
            let rebuilt = apply_pages(base.clone(), &delta, "pkg").expect("apply");
            assert_eq!(rebuilt, current);
        }
    }

    #[test]
    fn unchanged_pages_are_not_stored() {
        let base = noise(10 * PAGE_SIZE, 3);
        let mut current = base.clone();
        current[7 * PAGE_SIZE + 1] ^= 0xFF;
        let same = encode_pages(&base, &base, "pkg");
        let one = encode_pages(&base, &current, "pkg");
        assert!(one.len() >= same.len() + PAGE_SIZE / 2, "the changed page is stored");
        assert!(one.len() <= same.len() + PAGE_SIZE + 64, "one changed page costs about one page");
        assert_eq!(apply_pages(base.clone(), &one, "pkg").expect("apply"), current);
    }

    #[test]
    fn shifted_content_is_not_stored() {
        // Five bytes inserted near the start move everything after them: the pages after the
        // insert are the base's pages five bytes on, so only the page holding the insert is stored.
        let base = noise(40 * PAGE_SIZE, 4);
        let mut current = base[..100].to_vec();
        current.extend_from_slice(&[1, 2, 3, 4, 5]);
        current.extend_from_slice(&base[100..]);
        let delta = encode_pages(&base, &current, "pkg");
        assert!(delta.len() < 2 * PAGE_SIZE, "a 5-byte insert costs about one page, got {} bytes", delta.len());
        assert_eq!(apply_pages(base.clone(), &delta, "pkg").expect("apply"), current);

        let mut shorter = base.clone();
        shorter.drain(3000..3007);
        let delta = encode_pages(&base, &shorter, "pkg");
        assert!(delta.len() < 2 * PAGE_SIZE, "a 7-byte removal costs about one page, got {} bytes", delta.len());
        assert_eq!(apply_pages(base.clone(), &delta, "pkg").expect("apply"), shorter);
    }

    /// Encoded in pieces, the payload is byte for byte the whole one; stopped, it ends within a
    /// piece of where it was stopped, and the machine is as it was.
    #[test]
    fn a_payload_in_pieces_is_the_whole_one_and_stops_within_a_piece() {
        let mut machine = Machine::new(counter_flash(), Model::VSynthXt, None);
        machine.run(1_000, None);
        let whole = machine.payload();
        let mut out = Vec::new();
        let mut asked = 0;
        assert!(machine.payload_into_until(&mut out, 1 << 16, || {
            asked += 1;
            false
        }));
        assert_eq!(out, whole);
        assert!(asked >= whole.len() / (1 << 16), "asked before each piece: {asked}");
        let mut left = 3;
        assert!(!machine.payload_into_until(&mut out, 1 << 16, || {
            left -= 1;
            left == 0
        }));
        assert_eq!(out.len(), 2 << 16, "stopped before the third piece");
        assert_eq!(machine.payload(), whole, "the machine is untouched");
    }

    #[test]
    fn machine_delta_round_trip_resumes_exactly() {
        let mut original = Machine::new(counter_flash(), Model::VSynth, None);
        original.run(1_000, None);
        let base = original.payload();
        original.run(500, None);

        let delta = original.state_delta(&base, "pkg-a");
        assert!(delta.len() < base.len() / 100, "a few hundred steps change only a few pages: {} bytes", delta.len());
        let mut restored = Machine::from_delta(&base, &delta, "pkg-a").expect("apply delta");
        assert_eq!(restored.payload(), original.payload(), "the rebuilt state encodes identically");
        assert_eq!(restored.steps, 1_500);

        original.run(300, None);
        restored.run(300, None);
        assert_eq!(restored.steps, original.steps);
        assert_eq!(format!("{:?}", restored.cpu), format!("{:?}", original.cpu));
        assert!(restored.board.sdram == original.board.sdram, "SDRAM differs after resume");
    }

    #[test]
    fn payload_rams_are_the_machines_rams() {
        for model in [Model::VSynth, Model::VSynthXt] {
            let mut machine = Machine::new(counter_flash(), model, None);
            machine.run(500, None);
            machine.board.sdram[0x1234] = 0xA5;
            if let Some(b) = machine.board.xt_ram.last_mut() {
                *b = 0x5A;
            }
            let payload = machine.payload();
            let rams = payload_rams(&payload).expect("the payload's RAMs");
            assert_eq!(rams.model, model);
            assert!(rams.sdram == machine.board.sdram.as_slice(), "SDRAM");
            assert!(rams.xt_ram == machine.board.xt_ram.as_slice(), "XT RAM");
        }
        assert!(matches!(payload_rams(&[1, 2, 3]), Err(DeltaError::Corrupt(_))));
    }

    #[test]
    fn snapshot_file_payload_matches_the_machine() {
        let mut machine = Machine::new(counter_flash(), Model::VSynth, None);
        machine.run(777, None);
        let path = std::env::temp_dir().join(format!("vsynth-delta-payload-{}.bin", std::process::id()));
        machine.save_state(&path).expect("save");
        let base = snapshot_payload(&path).expect("payload");
        std::fs::remove_file(&path).ok();
        assert_eq!(base, machine.payload());
    }

    #[test]
    fn mismatched_base_package_and_version_are_rejected() {
        let mut machine = Machine::new(counter_flash(), Model::VSynth, None);
        machine.run(100, None);
        let base = machine.payload();
        machine.run(100, None);
        let delta = machine.state_delta(&base, "pkg-a");

        let mut other_base = base.clone();
        other_base[3] ^= 1;
        assert_eq!(Machine::from_delta(&other_base, &delta, "pkg-a").err(), Some(DeltaError::BaseMismatch));
        assert!(matches!(Machine::from_delta(&base, &delta, "pkg-b"), Err(DeltaError::Mismatch(_))));

        let mut newer = delta.clone();
        newer[12..16].copy_from_slice(&(SNAPSHOT_VERSION + 1).to_le_bytes());
        assert!(matches!(Machine::from_delta(&base, &newer, "pkg-a"), Err(DeltaError::Mismatch(_))));
        assert!(inspect(&newer).is_ok(), "inspect reads any layout-1 header");
    }

    #[test]
    fn corrupt_and_truncated_deltas_are_rejected() {
        let mut machine = Machine::new(counter_flash(), Model::VSynth, None);
        machine.run(100, None);
        let base = machine.payload();
        machine.run(200, None);
        let delta = machine.state_delta(&base, "pkg-a");

        let last = delta.len() - 1;
        let mut flipped = delta.clone();
        flipped[last] ^= 0x40;
        assert!(Machine::from_delta(&base, &flipped, "pkg-a").is_err(), "a flipped stream byte is caught");

        let mut body_flip = delta.clone();
        body_flip[FIXED_HEADER_LEN + 5 + 20] ^= 0x01;
        assert!(Machine::from_delta(&base, &body_flip, "pkg-a").is_err());

        assert!(Machine::from_delta(&base, &delta[..delta.len() / 2], "pkg-a").is_err(), "truncation is caught");
        assert!(matches!(Machine::from_delta(&base, b"VSEMSNAP....", "pkg-a"), Err(DeltaError::Format(_))));

        let mut trailing = delta.clone();
        trailing.extend_from_slice(b"junk");
        assert!(Machine::from_delta(&base, &trailing, "pkg-a").is_err(), "trailing bytes are rejected");
    }

    #[test]
    fn what_older_builds_wrote_is_read() {
        use flate2::{Compression, write::ZlibEncoder};
        let zlib = |bytes: &[u8]| {
            let mut z = ZlibEncoder::new(Vec::new(), Compression::fast());
            z.write_all(bytes).expect("written");
            z.finish().expect("finished")
        };
        let base: Vec<u8> = (0..3 * PAGE_SIZE + 5).map(|i| (i / 7) as u8).collect();
        let mut new = base.clone();
        new[PAGE_SIZE + 3] ^= 1;
        let delta = encode_pages(&base, &new, "tag");
        let (_, at) = parse_header(&delta).expect("a header");
        let mut old = [&delta[..at], &zlib(&packed::unpack(&delta[at..]).expect("unpacks"))].concat();
        old[8] = 1;
        assert!(intact(&old) && !intact(&old[..old.len() - 1]));
        assert_eq!(apply_pages(base.clone(), &old, "tag").expect("applies"), new);

        let header = [&MAGIC[..], &SNAPSHOT_VERSION.to_le_bytes()].concat();
        let file = [header, zlib(&base)].concat();
        assert_eq!(snapshot_payload_of(&file).expect("opens"), (base.clone(), false));
        let file = repacked(&base);
        assert_eq!(snapshot_payload_of(&file).expect("opens"), (base.clone(), true));
        assert_eq!(snapshot_payload_from(&file[..]).expect("opens"), base);
    }
}

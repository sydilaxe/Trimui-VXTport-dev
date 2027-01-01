//! Compressed bytes in pieces that do not need each other, so that all cores pack and unpack them together.
//!
//! Layout, little-endian: the pieces one after the other, each a deflate stream or, where that gains nothing, the
//! bytes as they are; then for each piece its stored length (the highest bit set: as it is) and the CRC-32 of what
//! is stored; then the length of it all unpacked (`u64`), the number of pieces (`u32`) and the CRC-32 of the
//! lengths and checksums and of these two. Every piece but the last is of [`PIECE`] bytes.

use std::io::{self, Read, Write};
use std::sync::Mutex;

use flate2::Compression;

/// As small as the files before were, and a little slower than the fastest level.
const LEVEL: Compression = Compression::new(2);
/// Bytes of a piece before it is packed.
pub const PIECE: usize = 1 << 20;
/// Pieces packed or unpacked together by a stream.
const TOGETHER: usize = 8;
/// The most threads at it.
const THREADS: usize = 4;
/// Bytes of a piece in the list, and of what comes after the list.
const ENTRY: usize = 8;
const TAIL: usize = 16;
/// A piece stored as it is.
const PLAIN: u32 = 1 << 31;

/// `work` on each of `items`, on a few threads.
pub(crate) fn each<T: Send>(items: impl ExactSizeIterator<Item = T> + Send, work: impl Fn(T) + Sync) {
    let threads = std::thread::available_parallelism().map_or(1, usize::from).min(THREADS).min(items.len());
    if threads <= 1 {
        items.for_each(work);
        return;
    }
    let items = Mutex::new(items);
    let run = || {
        loop {
            // The lock is let go before the work.
            let Some(item) = items.lock().ok().and_then(|mut i| i.next()) else { break };
            work(item);
        }
    };
    std::thread::scope(|s| {
        for _ in 1..threads {
            s.spawn(run);
        }
        run();
    });
}

/// CRC-32 of `bytes`, by several cores if it is long.
pub(crate) fn crc(bytes: &[u8]) -> u32 {
    if bytes.len() < 4 * PIECE {
        return crc32fast::hash(bytes);
    }
    let parts = bytes.len().div_ceil(THREADS);
    let mut sums: Vec<crc32fast::Hasher> = vec![crc32fast::Hasher::new(); bytes.chunks(parts).len()];
    each(sums.iter_mut().zip(bytes.chunks(parts)), |(sum, part)| sum.update(part));
    let mut all = crc32fast::Hasher::new();
    for sum in &sums {
        all.combine(sum);
    }
    all.finalize()
}

/// A piece as it is stored, and its entry in the list.
fn pack_piece(piece: &[u8]) -> (Vec<u8>, [u32; 2]) {
    let mut z = flate2::write::DeflateEncoder::new(Vec::with_capacity(piece.len() / 2), LEVEL);
    let packed = z.write_all(piece).and_then(|()| z.finish()).ok().filter(|p| p.len() < piece.len() / 16 * 15);
    let (stored, plain) = packed.map_or_else(|| (piece.to_vec(), PLAIN), |p| (p, 0));
    let entry = [stored.len() as u32 | plain, crc32fast::hash(&stored)];
    (stored, entry)
}

fn bad(why: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, why)
}

fn unpack_piece(stored: &[u8], [len, sum]: [u32; 2], out: &mut [u8]) -> io::Result<()> {
    if crc32fast::hash(stored) != sum {
        return Err(bad("a packed piece fails its checksum"));
    }
    if len & PLAIN != 0 {
        if stored.len() != out.len() {
            return Err(bad("a packed piece has another length"));
        }
        out.copy_from_slice(stored);
        return Ok(());
    }
    let mut z = flate2::read::DeflateDecoder::new(stored);
    z.read_exact(out)?;
    if z.read(&mut [0])? != 0 {
        return Err(bad("a packed piece is longer than it says"));
    }
    Ok(())
}

/// Packs what is written to it.
pub(crate) struct Packer<W: Write> {
    out: W,
    /// Bytes that are not packed yet, fewer than [`TOGETHER`] pieces.
    held: Vec<u8>,
    list: Vec<u8>,
    len: u64,
}

impl<W: Write> Packer<W> {
    /// Packs into `out`.
    pub fn new(out: W) -> Self {
        Self { out, held: Vec::new(), list: Vec::new(), len: 0 }
    }

    fn put(&mut self, bytes: &[u8]) -> io::Result<()> {
        let mut done: Vec<(Vec<u8>, [u32; 2])> = vec![Default::default(); bytes.len().div_ceil(PIECE)];
        each(done.iter_mut().zip(bytes.chunks(PIECE)), |(done, piece)| *done = pack_piece(piece));
        for (stored, entry) in &done {
            self.out.write_all(stored)?;
            for v in entry {
                self.list.extend_from_slice(&v.to_le_bytes());
            }
        }
        self.len += bytes.len() as u64;
        Ok(())
    }

    /// Packs the rest and writes the list.
    ///
    /// # Errors
    /// Fails if the output cannot be written.
    pub fn finish(mut self) -> io::Result<W> {
        let held = std::mem::take(&mut self.held);
        self.put(&held)?;
        let count = (self.list.len() / ENTRY) as u32;
        self.list.extend_from_slice(&self.len.to_le_bytes());
        self.list.extend_from_slice(&count.to_le_bytes());
        let sum = crc32fast::hash(&self.list);
        self.list.extend_from_slice(&sum.to_le_bytes());
        self.out.write_all(&self.list)?;
        Ok(self.out)
    }
}

impl<W: Write> Write for Packer<W> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        const ROOM: usize = TOGETHER * PIECE;
        if self.held.is_empty() && buf.len() >= ROOM {
            // Without a copy.
            let whole = buf.len() / ROOM * ROOM;
            for part in buf[..whole].chunks(ROOM) {
                self.put(part)?;
            }
            return Ok(whole);
        }
        let n = buf.len().min(ROOM - self.held.len());
        self.held.extend_from_slice(&buf[..n]);
        if self.held.len() == ROOM {
            let mut held = std::mem::take(&mut self.held);
            self.put(&held)?;
            held.clear();
            self.held = held;
        }
        Ok(n)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// `bytes` packed.
#[must_use]
pub fn pack(bytes: &[u8]) -> Vec<u8> {
    let mut p = Packer::new(Vec::new());
    p.write_all(bytes).and_then(|()| p.finish()).unwrap_or_default()
}

/// The list of a packed file.
struct List {
    /// Where each piece is stored, and its entry.
    pieces: Vec<(std::ops::Range<usize>, [u32; 2])>,
    len: usize,
}

fn list(packed: &[u8]) -> io::Result<List> {
    let word = |at: usize| u32::from_le_bytes([packed[at], packed[at + 1], packed[at + 2], packed[at + 3]]);
    let end = packed.len().checked_sub(TAIL).ok_or_else(|| bad("packed data is cut short"))?;
    let (low, high, count) = (word(end), word(end + 4), word(end + 8) as usize);
    let len = usize::try_from(u64::from(high) << 32 | u64::from(low)).map_err(|_| bad("packed data is too long"))?;
    let from = count.checked_mul(ENTRY).and_then(|n| end.checked_sub(n)).ok_or_else(|| bad("packed data is cut short"))?;
    if crc32fast::hash(&packed[from..end + 12]) != word(end + 12) || len.div_ceil(PIECE) != count {
        return Err(bad("the list of packed data is damaged"));
    }
    let mut at = 0usize;
    let mut pieces = Vec::with_capacity(count);
    for i in 0..count {
        let entry = [word(from + ENTRY * i), word(from + ENTRY * i + 4)];
        let next = at + (entry[0] & !PLAIN) as usize;
        pieces.push((at..next, entry));
        at = next;
    }
    if at != from {
        return Err(bad("packed data has another length"));
    }
    Ok(List { pieces, len })
}

fn unpack_pieces(packed: &[u8], pieces: &[(std::ops::Range<usize>, [u32; 2])], out: &mut [u8]) -> io::Result<()> {
    let wrong = Mutex::new(None);
    each(pieces.iter().zip(out.chunks_mut(PIECE)), |((at, entry), out)| {
        if let Err(e) = unpack_piece(&packed[at.clone()], *entry, out)
            && let Ok(mut wrong) = wrong.lock()
        {
            *wrong = Some(e);
        }
    });
    wrong.into_inner().ok().flatten().map_or(Ok(()), Err)
}

/// What was packed.
///
/// # Errors
/// `InvalidData` if the bytes are damaged or not packed ones.
pub fn unpack(packed: &[u8]) -> io::Result<Vec<u8>> {
    let list = list(packed)?;
    let mut out = vec![0; list.len];
    unpack_pieces(packed, &list.pieces, &mut out)?;
    Ok(out)
}

/// Whether packed bytes are all there, without unpacking them.
#[must_use]
pub fn intact(packed: &[u8]) -> bool {
    let Ok(list) = list(packed) else { return false };
    let good = std::sync::atomic::AtomicBool::new(true);
    each(list.pieces.iter(), |(at, entry)| {
        if crc32fast::hash(&packed[at.clone()]) != entry[1] {
            good.store(false, std::sync::atomic::Ordering::Relaxed);
        }
    });
    good.into_inner()
}

/// Packed bytes as a stream of what was packed, a few pieces at a time in memory.
pub(crate) struct Unpacker {
    packed: Vec<u8>,
    list: List,
    /// The next piece, and what is left of those before it.
    next: usize,
    held: Vec<u8>,
    at: usize,
}

impl Unpacker {
    /// Of `packed`.
    ///
    /// # Errors
    /// `InvalidData` if the list is damaged.
    pub fn new(packed: Vec<u8>) -> io::Result<Self> {
        let list = list(&packed)?;
        Ok(Self { packed, list, next: 0, held: Vec::new(), at: 0 })
    }
}

impl Read for Unpacker {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.at == self.held.len() {
            let to = (self.next + TOGETHER).min(self.list.pieces.len());
            self.held.resize((to * PIECE).min(self.list.len) - (self.next * PIECE).min(self.list.len), 0);
            unpack_pieces(&self.packed, &self.list.pieces[self.next..to], &mut self.held)?;
            (self.next, self.at) = (to, 0);
        }
        let n = buf.len().min(self.held.len() - self.at);
        buf[..n].copy_from_slice(&self.held[self.at..self.at + n]);
        self.at += n;
        Ok(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Runs, then noise.
    fn some(len: usize) -> Vec<u8> {
        let mut x = 1u32;
        (0..len)
            .map(|i| {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                if i < len / 2 { (i >> 9) as u8 } else { (x >> 24) as u8 }
            })
            .collect()
    }

    #[test]
    fn what_was_packed_comes_back() {
        for len in [0, 1, PIECE - 1, PIECE, PIECE + 1, 9 * PIECE + 77] {
            let bytes = some(len);
            let packed = pack(&bytes);
            assert!(intact(&packed) && packed.len() < len * 2 / 3 + 200);
            assert_eq!(unpack(&packed).expect("unpacks"), bytes);
            let mut read = Vec::new();
            Unpacker::new(packed.clone()).expect("a list").read_to_end(&mut read).expect("read");
            assert_eq!(read, bytes);
            // Written in small parts it is the same.
            let mut p = Packer::new(Vec::new());
            for part in bytes.chunks(99_991) {
                p.write_all(part).expect("written");
            }
            assert_eq!(p.finish().expect("finished"), packed);
            assert_eq!(crc(&bytes), crc32fast::hash(&bytes));
        }
    }

    #[test]
    fn damage_is_seen() {
        let packed = pack(&some(3 * PIECE));
        for at in [0, packed.len() / 3, packed.len() - 30, packed.len() - 1] {
            let mut hit = packed.clone();
            hit[at] ^= 1;
            assert!(!intact(&hit) && unpack(&hit).is_err());
        }
        for cut in [0, 10, packed.len() / 2, packed.len() - 1] {
            assert!(!intact(&packed[..cut]) && unpack(&packed[..cut]).is_err());
        }
    }
}

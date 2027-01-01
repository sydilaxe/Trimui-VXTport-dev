//! Guest RAM that several threads can map, each with private pages of its own.
//!
//! A [`GuestRam`] is a bank of the board's memory. On Linux it lives in an anonymous file, so that a
//! [`RamView`] can map the same bytes a second time and replace single pages by private ones: a helper
//! thread then runs compiled guest code with the addresses the guest uses, shares its data, and keeps
//! its scratch and stack to itself. Elsewhere the bank is plain memory and has no views.

use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicU64, Ordering};

use serde::{Deserialize, Deserializer, Serialize, Serializer};

/// Bytes of a page that [`RamView::set_private`] works on.
pub const PAGE: usize = 4096;

static NEXT_ID: AtomicU64 = AtomicU64::new(1);

/// A bank of guest RAM, zeroed at first. Reads and writes as a byte slice.
pub struct GuestRam {
    mem: Mem,
    id: u64,
}

enum Mem {
    Plain(Vec<u8>),
    #[cfg(target_os = "linux")]
    Shared { map: Mapping, file: std::sync::Arc<std::fs::File> },
}

/// What a thread needs to map a bank: cheap to clone and to send.
#[derive(Clone)]
pub struct RamSource {
    #[cfg(target_os = "linux")]
    file: std::sync::Arc<std::fs::File>,
    len: usize,
    id: u64,
}

impl RamSource {
    /// Differs for every bank ever made in this process.
    #[must_use]
    pub fn id(&self) -> u64 {
        self.id
    }
}

#[cfg(target_os = "linux")]
struct Mapping {
    ptr: *mut u8,
    len: usize,
}

// SAFETY: the mapping is owned by this value alone; the pointer is only used through it.
#[cfg(target_os = "linux")]
unsafe impl Send for Mapping {}
// SAFETY: a shared `Mapping` gives out nothing but its address.
#[cfg(target_os = "linux")]
unsafe impl Sync for Mapping {}

#[cfg(target_os = "linux")]
impl Mapping {
    fn new(file: &std::fs::File, len: usize) -> std::io::Result<Self> {
        use std::os::fd::AsRawFd;
        // SAFETY: a new mapping at an address the kernel chooses; `file` is `len` bytes long.
        let ptr = unsafe {
            libc::mmap(std::ptr::null_mut(), len, libc::PROT_READ | libc::PROT_WRITE, libc::MAP_SHARED, file.as_raw_fd(), 0)
        };
        if ptr == libc::MAP_FAILED {
            return Err(std::io::Error::last_os_error());
        }
        Ok(Self { ptr: ptr.cast(), len })
    }
}

#[cfg(target_os = "linux")]
impl Drop for Mapping {
    fn drop(&mut self) {
        // SAFETY: `ptr` and `len` are those of the mapping made in `new`, and nothing outlives it.
        unsafe { libc::munmap(self.ptr.cast(), self.len) };
    }
}

impl GuestRam {
    /// A zeroed bank of `len` bytes.
    #[must_use]
    pub fn new(len: usize) -> Self {
        let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
        #[cfg(target_os = "linux")]
        if len > 0
            && let Ok((map, file)) = shared(len)
        {
            return Self { mem: Mem::Shared { map, file: std::sync::Arc::new(file) }, id };
        }
        Self { mem: Mem::Plain(vec![0; len]), id }
    }

    /// A bank that holds `bytes`.
    #[must_use]
    pub fn from_bytes(bytes: &[u8]) -> Self {
        let mut ram = Self::new(bytes.len());
        ram.copy_from_slice(bytes);
        ram
    }

    /// The bytes.
    #[must_use]
    pub fn as_slice(&self) -> &[u8] {
        self
    }

    /// What [`RamView::new`] needs. `None` when this bank cannot be mapped twice.
    #[must_use]
    pub fn source(&self) -> Option<RamSource> {
        match &self.mem {
            Mem::Plain(_) => None,
            #[cfg(target_os = "linux")]
            Mem::Shared { map, file } => Some(RamSource { file: file.clone(), len: map.len, id: self.id }),
        }
    }
}

#[cfg(target_os = "linux")]
fn shared(len: usize) -> std::io::Result<(Mapping, std::fs::File)> {
    use std::os::fd::FromRawFd;
    // SAFETY: the name is a C string.
    let fd = unsafe { libc::memfd_create(c"vxt-ram".as_ptr(), libc::MFD_CLOEXEC) };
    if fd < 0 {
        return Err(std::io::Error::last_os_error());
    }
    // SAFETY: `fd` is a new descriptor that nothing else owns.
    let file = unsafe { std::fs::File::from_raw_fd(fd) };
    file.set_len(len as u64)?;
    Ok((Mapping::new(&file, len)?, file))
}

impl Deref for GuestRam {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        match &self.mem {
            Mem::Plain(v) => v,
            // SAFETY: the mapping is `len` readable bytes for as long as `self` lives. A view's thread may
            // write to words of it only while the owner leaves them alone (see `RamView`).
            #[cfg(target_os = "linux")]
            Mem::Shared { map, .. } => unsafe { std::slice::from_raw_parts(map.ptr, map.len) },
        }
    }
}

impl DerefMut for GuestRam {
    fn deref_mut(&mut self) -> &mut [u8] {
        match &mut self.mem {
            Mem::Plain(v) => v,
            // SAFETY: as in `deref`, and `self` is borrowed mutably.
            #[cfg(target_os = "linux")]
            Mem::Shared { map, .. } => unsafe { std::slice::from_raw_parts_mut(map.ptr, map.len) },
        }
    }
}

impl Clone for GuestRam {
    /// A memory of its own with the same bytes.
    fn clone(&self) -> Self {
        Self::from_bytes(self)
    }
}

impl From<Vec<u8>> for GuestRam {
    fn from(bytes: Vec<u8>) -> Self {
        Self::from_bytes(&bytes)
    }
}

impl PartialEq for GuestRam {
    fn eq(&self, other: &Self) -> bool {
        **self == **other
    }
}

impl std::fmt::Debug for GuestRam {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "GuestRam({} bytes)", self.len())
    }
}

/// As `serde_bytes` writes a `Vec<u8>`.
impl Serialize for GuestRam {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_bytes(self)
    }
}

impl<'de> Deserialize<'de> for GuestRam {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct Bytes;
        impl serde::de::Visitor<'_> for Bytes {
            type Value = GuestRam;
            fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str("bytes")
            }
            fn visit_bytes<E: serde::de::Error>(self, v: &[u8]) -> Result<GuestRam, E> {
                Ok(GuestRam::from_bytes(v))
            }
        }
        d.deserialize_byte_buf(Bytes)
    }
}

/// A second mapping of a bank, for one thread. Its private pages are its own; all other bytes are the
/// bank's.
///
/// The bank's owner and the threads with views must not touch the same word at the same time when one
/// of them writes it. The code that hands out work sees to that (`machine::par_voice`).
pub struct RamView {
    #[cfg(target_os = "linux")]
    map: Mapping,
    #[cfg(target_os = "linux")]
    file: std::sync::Arc<std::fs::File>,
    private: Vec<usize>,
    id: u64,
}

impl RamView {
    /// Map the bank `source` comes from.
    ///
    /// # Errors
    /// Fails if the system has no room for the mapping, or no such mappings at all.
    pub fn new(source: &RamSource) -> std::io::Result<Self> {
        #[cfg(target_os = "linux")]
        return Ok(Self {
            map: Mapping::new(&source.file, source.len)?,
            file: source.file.clone(),
            private: Vec::new(),
            id: source.id,
        });
        #[cfg(not(target_os = "linux"))]
        Err(std::io::Error::other(format!("no view of the {} bytes of bank {}", source.len, source.id)))
    }

    /// The bank's [`RamSource::id`].
    #[must_use]
    pub fn id(&self) -> u64 {
        self.id
    }

    /// Bytes of the bank.
    #[must_use]
    #[allow(clippy::len_without_is_empty)]
    pub fn len(&self) -> usize {
        #[cfg(target_os = "linux")]
        return self.map.len;
        #[cfg(not(target_os = "linux"))]
        0
    }

    /// The first byte, for [`sh4::RamRegion`].
    #[must_use]
    pub fn ptr(&self) -> *mut u8 {
        #[cfg(target_os = "linux")]
        return self.map.ptr;
        #[cfg(not(target_os = "linux"))]
        std::ptr::null_mut()
    }

    /// Make the pages that start at the byte offsets `pages` private, and no others. New private pages
    /// are zero.
    ///
    /// # Errors
    /// Fails if a page is not in the bank, or if the system refuses the mapping.
    pub fn set_private(&mut self, pages: &[usize]) -> std::io::Result<()> {
        if self.private == pages {
            return Ok(());
        }
        if pages.iter().any(|p| p % PAGE != 0 || p + PAGE > self.len()) {
            return Err(std::io::Error::other("not a page of this bank"));
        }
        #[cfg(target_os = "linux")]
        {
            use std::os::fd::AsRawFd;
            let (rw, fixed) = (libc::PROT_READ | libc::PROT_WRITE, libc::MAP_FIXED);
            for p in std::mem::take(&mut self.private) {
                // SAFETY: `p` is a whole page inside this value's own mapping, which it replaces.
                let at = unsafe {
                    let to = self.map.ptr.add(p).cast();
                    libc::mmap(to, PAGE, rw, fixed | libc::MAP_SHARED, self.file.as_raw_fd(), p as libc::off_t)
                };
                if at == libc::MAP_FAILED {
                    return Err(std::io::Error::last_os_error());
                }
            }
            for &p in pages {
                // SAFETY: as above.
                let at = unsafe {
                    let to = self.map.ptr.add(p).cast();
                    libc::mmap(to, PAGE, rw, fixed | libc::MAP_PRIVATE | libc::MAP_ANONYMOUS, -1, 0)
                };
                if at == libc::MAP_FAILED {
                    return Err(std::io::Error::last_os_error());
                }
            }
        }
        self.private = pages.to_vec();
        Ok(())
    }

    /// Copy the bytes from `offset` on to `out`.
    ///
    /// # Panics
    /// If they are not all in the bank.
    #[inline]
    pub fn read(&self, offset: usize, out: &mut [u8]) {
        assert!(offset.checked_add(out.len()).is_some_and(|end| end <= self.len()), "read outside the bank");
        // SAFETY: the range is inside the mapping; `out` is not part of it.
        unsafe { std::ptr::copy_nonoverlapping(self.ptr().add(offset), out.as_mut_ptr(), out.len()) };
    }

    /// Copy `bytes` to `offset`.
    ///
    /// # Panics
    /// If they do not all fit in the bank.
    #[inline]
    pub fn write(&mut self, offset: usize, bytes: &[u8]) {
        assert!(offset.checked_add(bytes.len()).is_some_and(|end| end <= self.len()), "write outside the bank");
        // SAFETY: the range is inside the mapping; `bytes` is not part of it.
        unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), self.ptr().add(offset), bytes.len()) };
    }
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;

    #[test]
    fn a_view_shares_the_bank_but_for_its_private_pages() {
        let mut ram = GuestRam::new(4 * PAGE);
        ram[PAGE] = 1;
        ram[2 * PAGE] = 2;
        let mut view = RamView::new(&ram.source().unwrap()).unwrap();
        view.set_private(&[PAGE]).unwrap();
        let mut b = [9];
        view.read(PAGE, &mut b);
        assert_eq!(b, [0], "a private page starts zeroed");
        view.write(PAGE, &[7]);
        view.write(2 * PAGE + 1, &[8]);
        assert_eq!((ram[PAGE], ram[2 * PAGE], ram[2 * PAGE + 1]), (1, 2, 8));
        view.set_private(&[2 * PAGE]).unwrap();
        view.read(PAGE, &mut b);
        assert_eq!(b, [1], "the page is the bank's again");
        assert!(view.set_private(&[4 * PAGE]).is_err());
    }
}

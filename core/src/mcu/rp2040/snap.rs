//! R7: snapshots of an RP2040 that copy only what changed (plan-1.0.0 1.3,
//! "Delta snapshots", BL:6066: 264 KiB of SRAM per snapshot is too much).
//!
//! - SRAM is `SRAM_PAGES` copy-on-write pages of `PAGE` bytes ([`Sram`],
//!   W7-R7c): every clone of the machine shares them, and a store copies
//!   only the page it lands on, so a run that touched three pages costs three
//!   pages. The bus still marks each stored page (`Rp2040::sram_dirty`), which
//!   a snapshot reports as `copied_pages`.
//! - Flash (16 MiB) is a shared load-time table (`Snapshots::base`): a
//!   snapshot holds an `Rc` of it plus copies of only the 4 KB pages written
//!   since load (`Rp2040::flash_written`; MicroPython's filesystem writes a
//!   few). The live machine shares the table until its first flash write.
//! - The boot ROM is shared (`Rc`, W7-R7c). Everything else (the core, the
//!   peripherals, the clock and its alarms, the 4 KiB USB DPRAM) is a plain
//!   clone.
//!
//! The `Rc` sharing is also what the heap walk (`crate::snapshot::HeapBytes`
//! for `Rc`) counts once, so `bo_engine_snapshot_bytes` sees the delta.

use std::collections::BTreeMap;
use std::rc::Rc;

use super::Rp2040;

pub const PAGE: usize = 4096;
/// 264 KiB / 4 KiB: the ten banks (four striped 64 KiB plus two 4 KiB).
pub const SRAM_PAGES: usize = super::SRAM_BYTES / PAGE;
const FLASH_PAGE: usize = 4096;

/// One flash page, shared between snapshots while unchanged.
pub type Page = Rc<Vec<u8>>;

/// W7-R7c: the SRAM as `SRAM_PAGES` copy-on-write pages. A clone of the
/// machine (a snapshot, the kernel's family snapshot or journal pre-image, a
/// host checkpoint) shares every page; the first store to a shared page
/// copies that page alone. So a clone costs 66 pointers, and the pages a run
/// stores to between two clones are the delta. Accesses are aligned (the bus
/// halts an unaligned one), so none crosses a page.
#[derive(Clone)]
pub struct Sram {
    pages: Vec<Rc<[u8; PAGE]>>,
}

impl Default for Sram {
    fn default() -> Self {
        Self::new()
    }
}

impl Sram {
    pub fn new() -> Self {
        Sram { pages: (0..SRAM_PAGES).map(|_| Rc::new([0u8; PAGE])).collect() }
    }

    pub fn len(&self) -> usize {
        SRAM_PAGES * PAGE
    }

    pub fn is_empty(&self) -> bool {
        false
    }

    #[inline]
    pub fn byte(&self, off: usize) -> u8 {
        self.pages[off / PAGE][off % PAGE]
    }

    #[inline]
    pub fn le32(&self, off: usize) -> u32 {
        let o = off % PAGE;
        let p = &self.pages[off / PAGE];
        u32::from_le_bytes([p[o], p[o + 1], p[o + 2], p[o + 3]])
    }

    #[inline]
    pub fn le16(&self, off: usize) -> u32 {
        let o = off % PAGE;
        let p = &self.pages[off / PAGE];
        u16::from_le_bytes([p[o], p[o + 1]]) as u32
    }

    /// Writes `bytes` at `off` (any length; pages copied on first write).
    #[inline]
    pub fn write(&mut self, off: usize, bytes: &[u8]) {
        let mut off = off;
        let mut rest = bytes;
        while !rest.is_empty() {
            let o = off % PAGE;
            let n = rest.len().min(PAGE - o);
            Rc::make_mut(&mut self.pages[off / PAGE])[o..o + n].copy_from_slice(&rest[..n]);
            off += n;
            rest = &rest[n..];
        }
    }

    /// Every byte in address order.
    pub fn bytes(&self) -> impl Iterator<Item = u8> + '_ {
        self.pages.iter().flat_map(|p| p.iter().copied())
    }

    /// How many pages `self` and `other` share (the same allocation).
    pub fn shared_pages(&self, other: &Sram) -> usize {
        self.pages.iter().zip(&other.pages).filter(|(a, b)| Rc::ptr_eq(a, b)).count()
    }
}

/// Tests and loaders index a range inside one page (`sram[a..b]`).
impl std::ops::Index<std::ops::Range<usize>> for Sram {
    type Output = [u8];
    fn index(&self, r: std::ops::Range<usize>) -> &[u8] {
        let o = r.start % PAGE;
        &self.pages[r.start / PAGE][o..o + r.len()]
    }
}

impl std::ops::IndexMut<std::ops::Range<usize>> for Sram {
    fn index_mut(&mut self, r: std::ops::Range<usize>) -> &mut [u8] {
        let o = r.start % PAGE;
        &mut Rc::make_mut(&mut self.pages[r.start / PAGE])[o..o + r.len()]
    }
}

impl std::ops::Index<usize> for Sram {
    type Output = u8;
    fn index(&self, i: usize) -> &u8 {
        &self.pages[i / PAGE][i % PAGE]
    }
}

/// A snapshot (`Snapshots::take`).
#[derive(Clone)]
pub struct PicoSnapshot {
    /// The machine, its SRAM pages shared copy-on-write, its `flash` the
    /// load-time table.
    machine: Rp2040,
    /// The flash pages written since load, as they were.
    flash: BTreeMap<u32, Page>,
    /// The SRAM pages stored to since the last snapshot or restore: the
    /// pages this snapshot holds that the one before did not.
    pub copied_pages: usize,
}

/// The board's snapshot state: the load-time flash table.
#[derive(Clone)]
pub struct Snapshots {
    pub base: Rc<Vec<u8>>,
}

impl Snapshots {
    /// Seals the machine's current flash as the load-time table; every SRAM
    /// page counts as stored to (the first snapshot holds all of them).
    pub fn seal(m: &mut Rp2040) -> Self {
        m.flash_written.clear();
        m.sram_dirty = [!0; 2];
        Snapshots { base: Rc::clone(&m.flash) }
    }

    /// A snapshot of `m`: its SRAM shared page by page (no copy now; the
    /// next store to a page copies it), plus the flash pages written since
    /// load.
    pub fn take(&mut self, m: &mut Rp2040) -> PicoSnapshot {
        let copied = (0..SRAM_PAGES).filter(|&i| m.sram_dirty[i >> 6] & (1u64 << (i & 63)) != 0).count();
        m.sram_dirty = [0; 2];
        let flash = m
            .flash_written
            .iter()
            .map(|&p| {
                let o = p as usize * FLASH_PAGE;
                (p, Rc::new(m.flash[o..o + FLASH_PAGE].to_vec()))
            })
            .collect();
        let live_flash = std::mem::replace(&mut m.flash, Rc::clone(&self.base));
        let machine = m.clone();
        m.flash = live_flash;
        PicoSnapshot { machine, flash, copied_pages: copied }
    }

    /// Puts the machine back as it was at `s` (its SRAM pages shared again)
    /// and copies back only the flash pages either side wrote since load.
    pub fn restore(&mut self, m: &mut Rp2040, s: &PicoSnapshot) {
        let live_flash = std::mem::replace(&mut m.flash, Rc::new(Vec::new()));
        let live_written = std::mem::take(&mut m.flash_written);
        m.clone_from(&s.machine);
        m.flash = live_flash;
        m.sram_dirty = [0; 2];
        for p in live_written.iter().chain(s.flash.keys()) {
            let o = *p as usize * FLASH_PAGE;
            let src: &[u8] = match s.flash.get(p) {
                Some(page) => page,
                None => &self.base[o..o + FLASH_PAGE],
            };
            if m.flash[o..o + FLASH_PAGE] != *src {
                let src = src.to_vec();
                Rc::make_mut(&mut m.flash)[o..o + FLASH_PAGE].copy_from_slice(&src);
            }
        }
        m.flash_written = s.flash.keys().copied().collect();
    }
}

impl PicoSnapshot {
    /// The SRAM bytes as they were at the snapshot.
    pub fn sram_byte(&self, off: usize) -> u8 {
        self.machine.sram.byte(off)
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Sram {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pages, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for PicoSnapshot {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.machine, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.flash, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.copied_pages, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Snapshots {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.base, w); }
        n
    }
}

//! R7: snapshots of an RP2040 that copy only what changed (plan-1.0.0 1.3,
//! "Delta snapshots", BL:6066: 264 KiB of SRAM per snapshot is too much).
//!
//! - SRAM is `SRAM_PAGES` pages of `PAGE` bytes. The bus marks a page dirty
//!   on every store (`Rp2040::sram_dirty`); a snapshot shares (`Rc`) every
//!   page of the previous snapshot or restore that is still clean and copies
//!   only the dirty ones, so a run that touched three pages costs three pages.
//! - Flash (16 MiB) is a shared load-time table (`Snapshots::base`): a
//!   snapshot holds an `Rc` of it plus copies of only the 4 KB pages written
//!   since load (`Rp2040::flash_written`; MicroPython's filesystem writes a
//!   few). The live machine shares the table until its first flash write.
//! - Everything else (the core, the peripherals, the clock and its alarms,
//!   the 4 KiB USB DPRAM) is a plain clone.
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

/// One SRAM or flash page, shared between snapshots while unchanged.
pub type Page = Rc<Vec<u8>>;

#[derive(Clone)]
pub struct PicoSnapshot {
    /// The machine with an empty `sram`, and `flash` pointing at the
    /// load-time table.
    machine: Rp2040,
    sram: Vec<Page>,
    /// Flash pages written since load, by page index.
    flash: BTreeMap<u32, Page>,
    /// SRAM pages this snapshot copied (the rest it shares).
    pub copied_pages: usize,
}

/// The snapshot taker for one machine: the load-time flash table, and the
/// SRAM pages of the last snapshot taken or restored, which the next
/// snapshot shares where the machine has not stored since.
#[derive(Clone)]
pub struct Snapshots {
    pub base: Rc<Vec<u8>>,
    last: Option<Vec<Page>>,
}

impl Snapshots {
    /// Seals the machine's flash as the load-time table: call once the boot
    /// ROM and the firmware are loaded. From here on `flash_written` lists
    /// the pages that differ from it.
    pub fn seal(m: &mut Rp2040) -> Self {
        m.flash_written.clear();
        m.sram_dirty = [!0; 2];
        Snapshots { base: Rc::clone(&m.flash), last: None }
    }

    pub fn take(&mut self, m: &mut Rp2040) -> PicoSnapshot {
        let mut pages = Vec::with_capacity(SRAM_PAGES);
        let mut copied = 0;
        for i in 0..SRAM_PAGES {
            let dirty = m.sram_dirty[i >> 6] & (1u64 << (i & 63)) != 0;
            match &self.last {
                Some(last) if !dirty => pages.push(Rc::clone(&last[i])),
                _ => {
                    pages.push(Rc::new(m.sram[i * PAGE..(i + 1) * PAGE].to_vec()));
                    copied += 1;
                }
            }
        }
        m.sram_dirty = [0; 2];
        self.last = Some(pages.clone());
        let flash = m
            .flash_written
            .iter()
            .map(|&p| {
                let o = p as usize * FLASH_PAGE;
                (p, Rc::new(m.flash[o..o + FLASH_PAGE].to_vec()))
            })
            .collect();
        let sram = std::mem::take(&mut m.sram);
        let live_flash = std::mem::replace(&mut m.flash, Rc::clone(&self.base));
        let machine = m.clone();
        m.sram = sram;
        m.flash = live_flash;
        PicoSnapshot { machine, sram: pages, flash, copied_pages: copied }
    }

    /// Puts the machine back as it was at `s`, copying only the SRAM pages
    /// that differ from the last snapshot taken or restored (or were stored
    /// to since) and only the flash pages either side wrote since load.
    pub fn restore(&mut self, m: &mut Rp2040, s: &PicoSnapshot) {
        let sram = std::mem::take(&mut m.sram);
        let live_flash = std::mem::replace(&mut m.flash, Rc::new(Vec::new()));
        let live_written = std::mem::take(&mut m.flash_written);
        let dirty = m.sram_dirty;
        *m = s.machine.clone();
        m.sram = sram;
        m.flash = live_flash;
        for i in 0..SRAM_PAGES {
            let is_dirty = dirty[i >> 6] & (1u64 << (i & 63)) != 0;
            let same = !is_dirty && self.last.as_ref().is_some_and(|l| Rc::ptr_eq(&l[i], &s.sram[i]));
            if !same {
                m.sram[i * PAGE..(i + 1) * PAGE].copy_from_slice(&s.sram[i]);
            }
        }
        m.sram_dirty = [0; 2];
        self.last = Some(s.sram.clone());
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
        self.sram[off / PAGE][off % PAGE]
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for PicoSnapshot {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.machine, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sram, w); }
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
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last, w); }
        n
    }
}

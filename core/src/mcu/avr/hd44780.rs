//! W4AVR-38: the HD44780 16x2 character LCD whose bus a board's pins drive
//! (classic digital-ics.ts `hd44780Model`, its state `ctx.state.lcds`).
//!
//! The decode takes the edges the board's host shows on the bus pins, in
//! order (classic `mergedDisplayEvents`' replay of the step's pin events):
//! RS and the data lines follow their pins, and E falling latches the bus,
//! a whole byte in 8-bit mode or a nibble in 4-bit mode (classic
//! `latchOnEFalling`). While the LCD is unpowered it hears nothing and keeps
//! its state (classic's unpowered branch). It gives the board nothing (RW
//! read-back is not modelled on classic either), so nothing goes through the
//! host's replay log. The 200 ohm supply load is the part record's own
//! power-gated driver (`devices::ics`).

/// Classic `defaultHd44780State`'s DDRAM size.
pub const DDRAM_LEN: usize = 0x68;

/// The bus roles, in the blob's and the record's logic-pin order.
pub const RS: usize = 0;
pub const E: usize = 1;
/// `D0` is role 2, `D7` role 9.
pub const D0: usize = 2;
pub const ROLES: usize = 10;

/// A blob pin value meaning "on no board pin" (an open data line).
pub const NO_PIN: u8 = 20;

/// W4AVR-42: a blob pin value meaning "on a rail, no board pin" (a data line
/// tied to GND or 5V): no edge reaches it, so it keeps its level on the
/// replay path, and a sampled evaluation reads its volts, as classic's
/// sampled `logicHigh` (its event path never maps a line no board drives).
pub const RAIL_PIN: u8 = 21;

/// Classic `Hd44780State`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hd44780State {
    pub ddram: [u8; DDRAM_LEN],
    /// Classic's `addr` can run below 0 (decrement mode): a write there is
    /// dropped and the counter still moves.
    pub addr: i32,
    pub four_bit: bool,
    pub nibble_phase: u8,
    pub hi_nib: u8,
    pub display_on: bool,
    pub increment: bool,
    pub cgram: bool,
    pub two_line: bool,
    pub last_e: bool,
    pub last_rs: bool,
    pub last_data: [bool; 8],
}

impl Default for Hd44780State {
    fn default() -> Self {
        Hd44780State { ddram: [0x20; DDRAM_LEN], addr: 0, four_bit: false, nibble_phase: 0, hi_nib: 0, display_on: false, increment: true, cgram: false, two_line: false, last_e: false, last_rs: false, last_data: [false; 8] }
    }
}

impl Hd44780State {
    /// Classic `processByte`.
    pub fn process_byte(&mut self, byte: u8, rs: bool) {
        if rs {
            if !self.cgram && self.addr < DDRAM_LEN as i32 {
                if self.addr >= 0 {
                    self.ddram[self.addr as usize] = byte;
                }
                self.addr += if self.increment { 1 } else { -1 };
            }
            return;
        }
        if byte == 0x01 {
            self.ddram = [0x20; DDRAM_LEN];
            self.addr = 0;
            self.cgram = false;
        } else if byte & 0xfe == 0x02 {
            self.addr = 0;
            self.cgram = false;
        } else if byte & 0xfc == 0x04 {
            self.increment = byte & 0x02 != 0;
        } else if byte & 0xf8 == 0x08 {
            self.display_on = byte & 0x04 != 0;
        } else if byte & 0xf0 == 0x10 {
            // Cursor/display shift: accepted, not rendered (classic v1).
        } else if byte & 0xe0 == 0x20 {
            self.four_bit = byte & 0x10 == 0;
            self.two_line = byte & 0x08 != 0;
        } else if byte & 0xc0 == 0x40 {
            self.cgram = true;
        } else {
            // 0x80..: set DDRAM address.
            self.addr = (byte & 0x7f) as i32;
            self.cgram = false;
        }
    }

    /// Classic `latchOnEFalling`.
    fn latch(&mut self) {
        let d = |i: usize| self.last_data[i] as u8;
        let high = (d(7) << 3) | (d(6) << 2) | (d(5) << 1) | d(4);
        if !self.four_bit {
            let low = (d(3) << 3) | (d(2) << 2) | (d(1) << 1) | d(0);
            self.process_byte((high << 4) | low, self.last_rs);
        } else if self.nibble_phase == 0 {
            self.hi_nib = high;
            self.nibble_phase = 1;
        } else {
            self.process_byte((self.hi_nib << 4) | high, self.last_rs);
            self.nibble_phase = 0;
        }
    }

    /// One bus line taking `level` (classic's event replay): E falling
    /// latches the bus first.
    pub fn apply(&mut self, role: usize, level: bool) {
        match role {
            E => {
                if self.last_e && !level {
                    self.latch();
                }
                self.last_e = level;
            }
            RS => self.last_rs = level,
            _ => self.last_data[role - D0] = level,
        }
    }

    /// Classic's sampled fallback: RS and the data lines first, then E
    /// against its last level. `levels[role]` is None for a line left as it
    /// was (the caller floats an open one, `devices::ics::update_lcds`).
    pub fn sample(&mut self, levels: &[Option<bool>; ROLES]) {
        for (role, l) in levels.iter().enumerate() {
            if role != E {
                if let Some(l) = *l {
                    self.apply(role, l);
                }
            }
        }
        if let Some(e) = levels[E] {
            self.apply(E, e);
        }
    }

    /// The two lines' character codes (DDRAM 0x00-0x0F and 0x40-0x4F).
    pub fn lines(&self) -> [u8; 32] {
        let mut out = [0x20; 32];
        out[..16].copy_from_slice(&self.ddram[0x00..0x10]);
        out[16..].copy_from_slice(&self.ddram[0x40..0x50]);
        out
    }
}

/// An LCD on the board's pins, kept by the board's host (so a reload's
/// carried board keeps it, as classic keeps `state.lcds` by component id):
/// the board pin of each role ([`NO_PIN`] for an open line, [`RAIL_PIN`] for
/// one on a rail), its state, and (W4AVR-42) the key a reload carries it by.
#[derive(Clone, Debug)]
pub struct LcdSlot {
    pub pins: [u8; ROLES],
    /// W4AVR-42: its component's key (the record's first pin's
    /// `open_hash`, a function of the component id alone): classic keeps
    /// `state.lcds` by component id, so a reload that moves E keeps the
    /// controller and two LCDs on one E never trade theirs.
    pub key: u32,
    pub st: Hd44780State,
}

impl LcdSlot {
    /// The role an edge on board pin `pin` plays, as classic's
    /// `arduinoPinToDisplayPin`: the last of `e, rs, d0..d7` on that pin.
    pub fn role_of(&self, pin: u8) -> Option<usize> {
        let mut role = None;
        for r in [E, RS, D0, D0 + 1, D0 + 2, D0 + 3, D0 + 4, D0 + 5, D0 + 6, D0 + 7] {
            if self.pins[r] == pin {
                role = Some(r);
            }
        }
        role
    }

    /// The board pins its bus uses, as a mask.
    pub fn mask(&self) -> u32 {
        self.pins.iter().filter(|&&p| p < NO_PIN).fold(0, |m, &p| m | (1 << p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write4(st: &mut Hd44780State, rs: bool, nib: u8) {
        st.apply(RS, rs);
        for b in 0..4 {
            st.apply(D0 + 4 + b, nib >> b & 1 == 1);
        }
        st.apply(E, true);
        st.apply(E, false);
    }

    fn send(st: &mut Hd44780State, rs: bool, byte: u8) {
        write4(st, rs, byte >> 4);
        write4(st, rs, byte & 0xf);
    }

    fn text(st: &Hd44780State) -> String {
        st.lines().iter().map(|&c| if (0x20..=0x7e).contains(&c) { c as char } else { ' ' }).collect()
    }

    /// LiquidCrystal's 4-bit begin(), clear and "Hello, World!" (classic
    /// wave8-hd44780.test.ts' closed form).
    #[test]
    fn liquidcrystal_hello_decodes() {
        let mut st = Hd44780State::default();
        for nib in [3, 3, 3, 2] {
            write4(&mut st, false, nib);
        }
        assert!(st.four_bit && st.nibble_phase == 0);
        for cmd in [0x28, 0x0c, 0x01, 0x06] {
            send(&mut st, false, cmd);
        }
        for c in b"Hello, World!" {
            send(&mut st, true, *c);
        }
        assert!(st.display_on && st.two_line && st.increment);
        assert_eq!(text(&st), format!("Hello, World!   {}", " ".repeat(16)));
        assert_eq!(st.addr, 13);
    }

    #[test]
    fn the_second_line_and_decrement_writes() {
        let mut st = Hd44780State { four_bit: true, ..Hd44780State::default() };
        send(&mut st, false, 0xc0 | 2);
        send(&mut st, true, b'A');
        assert_eq!(st.ddram[0x42], b'A');
        send(&mut st, false, 0x04);
        send(&mut st, false, 0x80);
        send(&mut st, true, b'x');
        send(&mut st, true, b'y');
        // Below 0 the write is dropped and the counter still moves.
        assert_eq!((st.ddram[0], st.addr), (b'x', -2));
        send(&mut st, false, 0x80 | 0x7f);
        send(&mut st, true, b'z');
        assert_eq!(st.addr, 0x7f);
    }

    /// The sampled fallback latches on E falling against its last level,
    /// with RS and the data taken first.
    #[test]
    fn sampled_e_fall_latches_the_bus_it_sees() {
        let mut st = Hd44780State::default();
        let mut lv = [Some(false); ROLES];
        lv[E] = Some(true);
        st.sample(&lv);
        // 8-bit: 0x0C, display on.
        lv[E] = Some(false);
        lv[D0 + 3] = Some(true);
        lv[D0 + 2] = Some(true);
        st.sample(&lv);
        assert!(st.display_on && !st.four_bit);
        // An open line keeps its last level.
        lv[D0 + 3] = None;
        lv[E] = Some(true);
        st.sample(&lv);
        assert!(st.last_data[3]);
    }

    #[test]
    fn role_is_the_last_on_a_shared_pin() {
        let mut pins = [NO_PIN; ROLES];
        pins[E] = 9;
        pins[RS] = 9;
        pins[D0 + 4] = 4;
        let slot = LcdSlot { pins, key: 0, st: Hd44780State::default() };
        assert_eq!(slot.role_of(9), Some(RS));
        assert_eq!(slot.role_of(4), Some(D0 + 4));
        assert_eq!(slot.role_of(5), None);
        assert_eq!(slot.mask(), (1 << 9) | (1 << 4));
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Hd44780State {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ddram, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.addr, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.four_bit, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nibble_phase, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.hi_nib, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.display_on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.increment, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cgram, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.two_line, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_e, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_rs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_data, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for LcdSlot {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pins, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.key, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.st, w); }
        n
    }
}

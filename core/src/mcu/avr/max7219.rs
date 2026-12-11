//! W4AVR-39: the MAX7219 LED driver whose DIN, CLK and CS a board's pins
//! drive (classic digital-ics.ts `max7219Model`, its state in
//! `ctx.state.icState`, defaults `defaultIcState("max7219")`).
//!
//! The decode takes the edges the board's host shows on the three pins, in
//! order (classic `mergedDisplayEvents`' replay of the step's pin events):
//! CLK rising shifts DIN in MSB first, CS falling clears the shift register,
//! CS rising after 16 or more bits writes the frame's register. While the
//! chip is unpowered it hears nothing and keeps its registers (classic's
//! unpowered branch). It gives the board nothing (classic models no DOUT),
//! so nothing goes through the host's replay log. The 150 ohm supply load
//! is the part record's own power-gated driver (`devices::ics`).

/// The bus roles, in the blob's and the record's logic-pin order.
pub const DIN: usize = 0;
pub const CLK: usize = 1;
pub const CS: usize = 2;
pub const ROLES: usize = 3;

/// Classic's MAX7219 icState (power-on: every register 0, CS idling HIGH).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Max7219State {
    pub shift: u16,
    /// Bits shifted since CS fell (classic's unbounded `bits++`).
    pub bits: u32,
    pub dig: [u8; 8],
    pub decode_mode: u8,
    pub intensity: u8,
    pub scan_limit: u8,
    pub shutdown: u8,
    pub display_test: u8,
    pub last_din: bool,
    pub last_clk: bool,
    pub last_cs: bool,
}

impl Default for Max7219State {
    fn default() -> Self {
        Max7219State { shift: 0, bits: 0, dig: [0; 8], decode_mode: 0, intensity: 0, scan_limit: 0, shutdown: 0, display_test: 0, last_din: false, last_clk: false, last_cs: true }
    }
}

impl Max7219State {
    /// Classic `applyRegister`: a decoded frame's register write (0x00, the
    /// no-op, and the undefined addresses are ignored).
    fn write(&mut self, addr: u8, data: u8) {
        match addr {
            0x01..=0x08 => self.dig[(addr - 1) as usize] = data,
            0x09 => self.decode_mode = data,
            0x0a => self.intensity = data & 0x0f,
            0x0b => self.scan_limit = data & 0x07,
            0x0c => self.shutdown = data & 1,
            0x0f => self.display_test = data & 1,
            _ => {}
        }
    }

    /// One line taking `level` (classic's event replay).
    pub fn apply(&mut self, role: usize, level: bool) {
        match role {
            DIN => self.last_din = level,
            CLK => {
                if !self.last_clk && level {
                    self.shift = (self.shift << 1) | self.last_din as u16;
                    self.bits = self.bits.saturating_add(1);
                }
                self.last_clk = level;
            }
            _ => {
                if self.last_cs && !level {
                    self.shift = 0;
                    self.bits = 0;
                } else if !self.last_cs && level && self.bits >= 16 {
                    self.write((self.shift >> 8) as u8, self.shift as u8);
                }
                self.last_cs = level;
            }
        }
    }

    /// Classic's sampled fallback: DIN, then CS against its last level,
    /// then CLK against its last level (classic evaluates CS before CLK).
    pub fn sample(&mut self, levels: &[bool; ROLES]) {
        self.apply(DIN, levels[DIN]);
        self.apply(CS, levels[CS]);
        self.apply(CLK, levels[CLK]);
    }

    /// Classic's display info: `(rows, intensity, on)`. Unpowered: the raw
    /// digit registers, dark. Powered: display test lights every LED,
    /// shutdown blanks, and rows past the scan limit are blank.
    pub fn display(&self, powered: bool) -> ([u8; 8], u8, bool) {
        if !powered {
            return (self.dig, self.intensity, false);
        }
        let on = self.shutdown == 1 || self.display_test == 1;
        let mut rows = [0u8; 8];
        for (r, row) in rows.iter_mut().enumerate() {
            *row = if self.display_test == 1 {
                0xff
            } else if !on || r > self.scan_limit as usize {
                0
            } else {
                self.dig[r]
            };
        }
        (rows, self.intensity, on)
    }
}

/// A MAX7219 on the board's pins, kept by the board's host (so a reload's
/// carried board keeps it, as classic keeps icState by component id): the
/// board pin of each role, and its state.
#[derive(Clone, Debug)]
pub struct MxSlot {
    pub pins: [u8; ROLES],
    pub st: Max7219State,
}

impl MxSlot {
    /// The role an edge on board pin `pin` plays, as classic's
    /// `arduinoPinToDisplayPin`: the last of `din, clk, cs` on that pin.
    pub fn role_of(&self, pin: u8) -> Option<usize> {
        let mut role = None;
        for r in [DIN, CLK, CS] {
            if self.pins[r] == pin {
                role = Some(r);
            }
        }
        role
    }

    /// The board pins its lines use, as a mask.
    pub fn mask(&self) -> u32 {
        self.pins.iter().fold(0, |m, &p| m | (1 << p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(st: &mut Max7219State, addr: u8, data: u8) {
        st.apply(CS, false);
        let word = (addr as u16) << 8 | data as u16;
        for b in (0..16).rev() {
            st.apply(CLK, false);
            st.apply(DIN, word >> b & 1 == 1);
            st.apply(CLK, true);
        }
        st.apply(CLK, false);
        st.apply(CS, true);
    }

    /// The max7219_frame sketch's frames (classic wave8-max7219.test.ts'
    /// closed form).
    #[test]
    fn the_sketch_frames_decode() {
        let mut st = Max7219State::default();
        assert_eq!(st.display(true), ([0; 8], 0, false));
        for (a, d) in [(0x0f, 0), (0x09, 0), (0x0b, 7), (0x0a, 8), (0x0c, 1), (1, 0x3c), (2, 0x42), (3, 0x99), (4, 0), (5, 0), (6, 0), (7, 0), (8, 0x81)] {
            frame(&mut st, a, d);
        }
        assert_eq!(st.display(true), ([0x3c, 0x42, 0x99, 0, 0, 0, 0, 0x81], 8, true));
        // Unpowered: the raw registers, dark.
        frame(&mut st, 0x0b, 1);
        assert_eq!(st.display(false), ([0x3c, 0x42, 0x99, 0, 0, 0, 0, 0x81], 8, false));
        assert_eq!(st.display(true).0, [0x3c, 0x42, 0, 0, 0, 0, 0, 0]);
        frame(&mut st, 0x0f, 1);
        assert_eq!(st.display(true), ([0xff; 8], 8, true));
    }

    /// A frame CS cuts short writes nothing; more than 16 bits keep the last 16.
    #[test]
    fn short_and_long_frames() {
        let mut st = Max7219State::default();
        st.apply(CS, false);
        for _ in 0..15 {
            st.apply(DIN, true);
            st.apply(CLK, true);
            st.apply(CLK, false);
        }
        st.apply(CS, true);
        assert_eq!(st.shutdown, 0);
        st.apply(CS, false);
        for bit in [1u8, 1, 1, 1].into_iter().chain((0..16).map(|b| (0x0c01u16 >> (15 - b) & 1) as u8)) {
            st.apply(DIN, bit == 1);
            st.apply(CLK, true);
            st.apply(CLK, false);
        }
        st.apply(CS, true);
        assert_eq!((st.shutdown, st.bits), (1, 20));
    }

    /// The sampled fallback: CS before CLK, so a rise of both in one sample
    /// latches before the bit shifts.
    #[test]
    fn sampled_cs_before_clk() {
        let mut st = Max7219State::default();
        st.sample(&[false, false, false]);
        for b in (0..16).rev() {
            let d = 0x0c01u16 >> b & 1 == 1;
            st.sample(&[d, false, false]);
            st.sample(&[d, true, false]);
        }
        assert_eq!(st.bits, 16);
        st.sample(&[true, false, true]);
        assert_eq!((st.shutdown, st.bits), (1, 16));
        let mut st2 = Max7219State::default();
        st2.sample(&[false, false, false]);
        st2.bits = 16;
        st2.shift = 0x0c01;
        st2.sample(&[true, true, true]);
        assert_eq!((st2.shutdown, st2.bits, st2.shift), (1, 17, 0x1803));
    }

    #[test]
    fn role_is_the_last_on_a_shared_pin() {
        let slot = MxSlot { pins: [11, 13, 13], st: Max7219State::default() };
        assert_eq!(slot.role_of(13), Some(CS));
        assert_eq!(slot.role_of(11), Some(DIN));
        assert_eq!(slot.role_of(10), None);
        assert_eq!(slot.mask(), (1 << 11) | (1 << 13));
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Max7219State {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.shift, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bits, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dig, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.decode_mode, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.intensity, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.scan_limit, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.shutdown, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.display_test, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_din, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_clk, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_cs, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for MxSlot {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pins, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.st, w); }
        n
    }
}

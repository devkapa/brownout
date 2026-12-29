//! The ADC, ported from avr8js 0.21.0 `peripherals/adc.js` (MIT, Copyright
//! (c) Uri Shaked and contributors; see NOTICE) for the ATmega328P:
//! `AVRADC` with `adcConfig`'s channels and references. The default
//! `onADCRead` is the only one: the result comes from `channel_values`
//! (volts, set from outside) and lands `sampleCycles` later.

use super::cpu::{Cpu, EV_ADC_READ};
use super::interrupt::Interrupt;

const ADMUX: usize = 0x7c;
const ADCSRA: usize = 0x7a;
const ADCSRB: usize = 0x7b;
const ADCL: usize = 0x78;
const ADCH: usize = 0x79;
const ADC_INTERRUPT: u8 = 0x2a;
const NUM_CHANNELS: usize = 8;
const MUX_INPUT_MASK: u8 = 0xf;

const ADPS_MASK: u8 = 0x7;
const ADIE: u8 = 0x8;
const ADIF: u8 = 0x10;
const ADSC: u8 = 0x40;
const ADEN: u8 = 0x80;
const MUX_MASK: u8 = 0x1f;
const ADLAR: u8 = 0x20;
const MUX5: u8 = 0x8;
const REFS_MASK: u8 = 0x3;
const REFS_SHIFT: u8 = 6;

/// VBG, the bandgap reference: 1.1 V typical (min 1.0, max 1.2; Atmel-42735B
/// Table 32-7 p.370, at VCC = 2.7 V, TA = 25 C). The internal 1.1 V
/// reference (REFS 11) and the 1.1V (VBG) input (MUX 1110, Table 28-4
/// p.317) are this typical value (release blocker 46's running list).
pub const VBG_TYPICAL: f64 = 1.1;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MuxInput {
    SingleEnded(usize),
    Constant(f64),
    Temperature,
}

/// `atmega328Channels`; an input not in the table is the 0 V constant.
fn mux_channel(ch: u8) -> MuxInput {
    match ch {
        0..=7 => MuxInput::SingleEnded(ch as usize),
        8 => MuxInput::Temperature,
        14 => MuxInput::Constant(VBG_TYPICAL),
        _ => MuxInput::Constant(0.0),
    }
}

/// POLL4 (release blocker 39): a conversion an `AvrBoard` started, waiting
/// for its sample-and-hold instant. `at` is the CPU cycle of the sample
/// (ATmega328P 7810D-AVR-01/15 section 23.4 p.209: "1.5 ADC clock cycles
/// after the start of a normal conversion and 13.5 ADC clock cycles after the
/// start of an first conversion", Table 23-1 p.210; the conversion starts at
/// the ADC clock's next rising edge after the ADSC write, and the prescaler
/// counts from ADEN's set), `done` the cycle the result lands (avr8js's
/// `sampleCycles` after the write, unchanged).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdcSample {
    pub at: u64,
    pub done: u64,
    pub input: MuxInput,
}

#[derive(Clone)]
pub struct Adc {
    /// `channelValues`: volts per channel; unset channels read 0.
    pub channel_values: [f64; NUM_CHANNELS],
    /// AVCC and AREF, volts: avr8js's constant 5.0 until a host gives the
    /// board's own (AVCC1, release blocker 61: `set_adc_reference`, at each
    /// conversion's sample-and-hold instant).
    pub avcc: f64,
    pub aref: f64,
    /// AVCC1: whether the host wires AREF to a net (`set_adc_reference`
    /// with `Some`). Unwired, AREF is the board's AREF capacitor alone
    /// (`adc_take_sample`).
    pub aref_wired: bool,
    pub converting: bool,
    pub conversion_cycles: i64,
    pub interrupt: Interrupt,
    /// POLL4: set by `AvrBoard::new`: a conversion of a pin's channel takes
    /// its volts at its sample-and-hold instant (`sample`, served by the
    /// board's `AdcStart` stop there), not inside the ADSC write. Off, the
    /// avr8js behaviour (the upstream parity tests).
    pub defer: bool,
    /// The cycle ADEN was last set from clear: the prescaler's phase.
    pub enabled_at: u64,
    pub sample: Option<AdcSample>,
}

impl Adc {
    pub fn new() -> Adc {
        Adc {
            channel_values: [0.0; NUM_CHANNELS],
            avcc: 5.0,
            aref: 5.0,
            aref_wired: false,
            converting: false,
            conversion_cycles: 25,
            interrupt: Interrupt {
                address: ADC_INTERRUPT,
                flag_register: ADCSRA as u16,
                flag_mask: ADIF,
                enable_register: ADCSRA as u16,
                enable_mask: ADIE,
                constant: false,
                inverse_flag: false,
            },
            defer: false,
            enabled_at: 0,
            sample: None,
        }
    }
}

impl Default for Adc {
    fn default() -> Self {
        Adc::new()
    }
}

impl Cpu {
    fn adc_prescaler(&self) -> i64 {
        match self.data[ADCSRA] & ADPS_MASK {
            0 | 1 => 2,
            2 => 4,
            3 => 8,
            4 => 16,
            5 => 32,
            6 => 64,
            _ => 128,
        }
    }

    /// `referenceVoltage`: `adcReferences` is [AREF, AVCC, Reserved,
    /// Internal1V1] and Reserved reads as AVCC.
    fn adc_reference_voltage(&self) -> f64 {
        let adc = self.p.adc.as_ref().unwrap();
        match (self.data[ADMUX] >> REFS_SHIFT) & REFS_MASK {
            0 => adc.aref,
            1 | 2 => adc.avcc,
            _ => VBG_TYPICAL,
        }
    }

    fn adc_sample_cycles(&self) -> i64 {
        self.p.adc.as_ref().unwrap().conversion_cycles * self.adc_prescaler()
    }

    /// The default `onADCRead`.
    fn adc_on_read(&mut self, input: MuxInput) {
        if self.p.log_overrides {
            self.p.adc_reads.push(input);
        }
        let cycles = self.adc_sample_cycles();
        // AVCC1 (release blocker 61): every input waits for its
        // sample-and-hold instant, the 1.1 V bandgap and the temperature
        // sensor too: the reference (AVCC on most sketches) is the board's
        // own at that instant, so a bandgap read against AVCC (a sketch
        // measuring its supply) reads the supply it has then.
        if self.p.adc.as_ref().unwrap().defer {
            let adc = self.p.adc.as_ref().unwrap();
            let p = self.adc_prescaler() as u64;
            let start = adc.enabled_at + (self.cycles.saturating_sub(adc.enabled_at) / p + 1) * p;
            // Half ADC clocks: 13.5 for the first conversion (25 cycles), 1.5 otherwise.
            let half = if adc.conversion_cycles == 25 { 27 } else { 3 };
            let sample = AdcSample { at: start + half * p / 2, done: self.cycles + cycles as u64, input };
            self.p.adc.as_mut().unwrap().sample = Some(sample);
            return;
        }
        let result = self.adc_result(input);
        self.add_clock_event_arg(EV_ADC_READ, result, cycles);
    }

    /// POLL4: the cycle of the pending conversion's sample-and-hold
    /// (`u64::MAX` when none waits).
    pub fn adc_sample_at(&self) -> u64 {
        self.p.adc.as_ref().and_then(|a| a.sample).map_or(u64::MAX, |s| s.at)
    }

    /// POLL4: takes the pending conversion's sample from `channel_values`
    /// as they stand now; the result lands at its `done` cycle.
    pub fn adc_take_sample(&mut self) {
        let Some(s) = self.p.adc.as_mut().and_then(|a| a.sample.take()) else { return };
        let result = self.adc_result(s.input);
        // AVCC1: with an internal reference selected (REFS 01, 10 read as
        // AVCC, or 11) the AREF pin carries VREF (Atmel-42735B section
        // 28.5.2 p.311: "In either case, the external AREF pin is directly
        // connected to the ADC"; Table 28-3 p.316: "with external capacitor
        // at AREF pin"), so an unwired AREF's capacitor (the Uno's and the
        // Nano's 100 nF on AREF) holds it. REFS 00 turns the internal
        // reference off ("AREF, Internal Vref turned off"), leaving that
        // charge as VREF; leakage is not modelled (the datasheet gives no
        // AREF leakage figure).
        let refs = (self.data[ADMUX] >> REFS_SHIFT) & REFS_MASK;
        if refs != 0 && !self.p.adc.as_ref().unwrap().aref_wired {
            let v = self.adc_reference_voltage();
            self.p.adc.as_mut().unwrap().aref = v;
        }
        self.add_clock_event_arg(EV_ADC_READ, result, s.done.saturating_sub(self.cycles) as i64);
    }

    fn adc_result(&self, input: MuxInput) -> u32 {
        let voltage = match input {
            MuxInput::Constant(v) => v,
            MuxInput::SingleEnded(ch) => self.p.adc.as_ref().unwrap().channel_values[ch],
            MuxInput::Temperature => 0.378125,
        };
        let raw = (voltage / self.adc_reference_voltage()) * 1024.0;
        raw.floor().max(0.0).min(1023.0) as u32
    }

    /// `completeADCRead(value)`.
    pub(crate) fn adc_complete(&mut self, value: u32) {
        {
            let adc = self.p.adc.as_mut().unwrap();
            adc.converting = false;
            adc.conversion_cycles = 13;
        }
        if self.data[ADMUX] & ADLAR != 0 {
            self.data[ADCL] = ((value << 6) & 0xff) as u8;
            self.data[ADCH] = (value >> 2) as u8;
        } else {
            self.data[ADCL] = (value & 0xff) as u8;
            self.data[ADCH] = ((value >> 8) & 3) as u8;
        }
        self.data[ADCSRA] &= !ADSC;
        let i = self.p.adc.as_ref().unwrap().interrupt;
        self.set_interrupt_flag(i);
    }

    /// `writeHooks[ADCSRA]`: returns whether the write was consumed. (The
    /// reference stores the value itself first, so a write that is not
    /// consumed stores the same value again.)
    pub(crate) fn hook_adcsra(&mut self, value: u8, old: u8) -> bool {
        // `value & ADEN && !(oldValue && ADEN)`: `oldValue && ADEN` is ADEN
        // for any nonzero old value, so this only resets on 0 -> enabled.
        if value & ADEN != 0 && old == 0 {
            self.p.adc.as_mut().unwrap().conversion_cycles = 25;
        }
        if value & ADEN != 0 && old & ADEN == 0 {
            self.p.adc.as_mut().unwrap().enabled_at = self.cycles;
        }
        self.data[ADCSRA] = value;
        let i = self.p.adc.as_ref().unwrap().interrupt;
        self.update_interrupt_enable(i, value);
        if !self.p.adc.as_ref().unwrap().converting && value & ADSC != 0 {
            if value & ADEN == 0 {
                let cycles = self.adc_sample_cycles();
                self.add_clock_event_arg(EV_ADC_READ, 0, cycles);
                return true;
            }
            let mut channel = self.data[ADMUX] & MUX_MASK;
            if self.data[ADCSRB] & MUX5 != 0 {
                channel |= 0x20;
            }
            channel &= MUX_INPUT_MASK;
            self.p.adc.as_mut().unwrap().converting = true;
            self.adc_on_read(mux_channel(channel));
            return true;
        }
        false
    }

    /// AVCC1 (release blocker 61), host side: the board's AVCC (its 5 V
    /// rail above its GND: AVCC ties to the rail on the Uno and the Nano)
    /// and AREF (`Some` when AREF is wired to a net, its volts; `None`
    /// leaves the AREF capacitor's charge), given at a conversion's
    /// sample-and-hold instant. VREF per REFS (Atmel-42735B Table 28-3
    /// p.316) is `adc_reference_voltage`; ADC = VIN * 1024 / VREF (section
    /// 28.7 p.315), floored and held to 0x3FF.
    pub fn set_adc_reference(&mut self, avcc: f64, aref: Option<f64>) {
        if let Some(adc) = self.p.adc.as_mut() {
            adc.avcc = avcc;
            adc.aref_wired = aref.is_some();
            if let Some(v) = aref {
                adc.aref = v;
            }
        }
    }

    /// Host side: `adc.channelValues[channel] = volts` (what
    /// `ArduinoMcu.setAnalogVolts` does after clamping).
    pub fn set_adc_channel(&mut self, channel: usize, volts: f64) {
        if let Some(adc) = self.p.adc.as_mut() {
            if channel < NUM_CHANNELS {
                adc.channel_values[channel] = volts;
            }
        }
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for MuxInput {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            MuxInput::SingleEnded(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            MuxInput::Constant(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            MuxInput::Temperature => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for AdcSample {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.done, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.input, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Adc {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.channel_values, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.avcc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.aref, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.aref_wired, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.converting, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.conversion_cycles, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.interrupt, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.defer, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.enabled_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sample, w); }
        n
    }
}

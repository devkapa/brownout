//! W2c: load carry-forward (core/README.md, "Carry"; W2 design 2.1, rulings
//! R57 D8 (a) and D9 (a)).
//!
//! **Take.** `bo_engine_carry_take` collects, per device, a versioned record
//! of the state a reload carries the way classic's `load()` does
//! (SE:2807-3200): capacitor voltages, IC registers, memories' write cycles,
//! the 555's latch, edge history, driver commits in flight, battery SoC, a
//! PSU's regime, and the slow physics (stress, temperature, PTC, latched
//! failures). The TS side maps the old records onto the new program's devices
//! by classic's rules (id, then net-pair fingerprint, kind-gated) and writes
//! them into the program's `CARRY` block (program v4), which `bo_engine_load`
//! seeds before its settle.
//!
//! **Records.** The buffer is a run of records, each
//! `[device, family, version, len, value x len]`. A family's layout only
//! grows: a reader takes the first values it knows and ignores the rest, and
//! a version it does not know reads as none. The engine is between calls when
//! a carry is taken, so every value is committed state at `bo_engine_time`;
//! times in a record (a commit's due time, a write's completion) are
//! absolute.

/// A capacitor: `[vc]`, the charge's voltage (the internal node behind any
/// esr), at the engine's time.
pub const FAMILY_CAPACITOR: u32 = 1;
/// An IC (see [`ic`] for the layout).
pub const FAMILY_IC: u32 = 2;
/// A battery pack: `bo_engine_device_state`'s battery layout (`soc`, `ocv`,
/// `r`, remaining and discharged coulombs, rejected recharge).
pub const FAMILY_BATTERY: u32 = 3;
/// A bench PSU with a current limit: `[reg]` (0 CV, 2 CC).
pub const FAMILY_PSU: u32 = 4;
/// A device's slow physics (see [`slow`] for the layout).
pub const FAMILY_SLOW: u32 = 5;
/// One latched failure: `bo_engine_records`' record less its device,
/// `[code, pin, since, value, limit, aux]`. A device may have several (an
/// IC's `output_sag`, one per pin).
pub const FAMILY_LATCH: u32 = 6;

/// An IC's `output_sag` windows (W1g point 9), one per output-capable pin
/// in pin order: `[n, (state, dir, t_s) x n]`, `state` 0 none, 1 pending
/// since `t_s`, 2 latched; `dir` 1 HIGH, 0 LOW (`NaN` with no state); `t_s`
/// `NaN` unless pending. Only an IC with a window open or latched has one
/// (classic carries the debounce count with the failures, `failureStress`).
pub const FAMILY_SAG: u32 = 7;

/// An inductor (P0-MAG): `[i]`, its winding current `a -> b` (the core-loss
/// shunt's left out), at the engine's time.
pub const FAMILY_INDUCTOR: u32 = 8;
/// A coupled inductor (P0-MAG): `[i1, i2]`, both winding currents as one
/// pair (their flux is shared through `M`, so one is never carried alone).
pub const FAMILY_COUPLED: u32 = 9;
/// A thermistor (P0-MAG, W1h H4c): `[temperatureC]`, its body temperature
/// (classic carries `thermalTemps` by id).
pub const FAMILY_THERMISTOR: u32 = 10;

/// A device kernel with charges (N4 item 2, ruling R164): `[kind, T, v_t x
/// T]`, the core kind it was written by, its terminal count and each
/// terminal's voltage in that kind's terminal order, at the engine's time.
/// The seed holds those voltages and derives the charge from the part's own
/// law, so a part whose params were edited comes back as an edited
/// capacitor does (N6 item 4; its charge current is the seed solve's, as a
/// capacitor's is). A record whose kind or `T` is not the part's (another
/// catalog model of the same host kind) seeds nothing: that part loads
/// cold, the rest of the program as carried. The first record type that a
/// core not knowing it refuses (`validate`) instead of reading as none: a
/// kernel part carried by an older host whose core cannot seed its charge
/// must not load cold as if it had none.
pub const FAMILY_KERNEL_CHARGE: u32 = 11;

/// An MCU board (W4-AVR P3b, orchestrator's design call): `[token]`, a key
/// into the module's store of boards taken off the old engine (the whole
/// board, CPU, peripherals and its place in time, held in WASM memory as
/// classic keeps its running `ArduinoMcu` object by reference). The host
/// maps it onto the same component with the same hex (classic's reload
/// rule); the store keeps a board only until the engine that took it takes
/// again, loads or is dropped. A token no longer held loads the board cold.
pub const FAMILY_BOARD: u32 = 12;

/// A regime device's held regime (W3-G2, D-K 1.5): `[kind, regime]`, the
/// core kind it was written by and the regime its stepped partition held at
/// the engine's time. The seed holds that regime from the load (a clamp
/// clamped before a reload is clamped after it), in the stepped shape and
/// the solver's own copy. A record whose kind is not the part's (another
/// catalog model) seeds nothing: that part loads in regime 0; a regime past
/// the part's own kind's count is malformed. W3-G3: a device a hold holds
/// (D-K 1.5's ping-pong or chatter) writes `[kind, regime, to, duty]`, the
/// regime it alternates with and the duty in `(0, 1)`, and is held from the
/// load; a two-value record is a pure regime, as before.
pub const FAMILY_KERNEL_REGIME: u32 = 13;
/// A buzzer's or speaker's detector (W4A2, `devices::audio::Bank`): `[kind,
/// last, state..]`, the core kind it was written by, the time of the bank's
/// last committed instant and the detector's words (`Bank::carry_take`).
/// Seeded onto the same kind only, as classic's `icState` by id.
pub const FAMILY_AUDIO: u32 = 14;

/// Every family's current layout version.
pub const VERSION: u32 = 1;

/// The words before a record's values.
pub const HEADER: usize = 4;

/// The board tokens ([`FAMILY_BOARD`]) an engine's last carry issued: it
/// owns those boards in the store until it takes again or is dropped (a
/// load has claimed the ones it carried by then). Not cloned: a snapshot or
/// the take's clamped copy owns none.
#[derive(Default, Debug)]
pub struct BoardTokens(Vec<u32>);

impl Clone for BoardTokens {
    fn clone(&self) -> Self {
        BoardTokens(Vec::new())
    }
}

impl BoardTokens {
    /// Drops the boards of the last take and owns the ones `block` names.
    pub fn replace(&mut self, block: &[f64]) {
        self.release();
        if let Ok(rs) = records(block) {
            self.0.extend(rs.iter().filter(|r| r.family == FAMILY_BOARD && !r.values.is_empty()).map(|r| r.values[0] as u32));
        }
    }

    fn release(&mut self) {
        #[cfg(feature = "avr")]
        crate::mcu::avr::host::release_carried(&self.0);
        self.0.clear();
    }
}

/// The boards a load's `block` names leave the store once the load has
/// committed: it seeded copies (`host::claim_carried`), so one that failed
/// after seeding has taken nothing and a retry with the same block carries.
pub fn release_loaded_boards(block: &[f64]) {
    #[cfg(feature = "avr")]
    if let Ok(rs) = records(block) {
        let tokens: Vec<u32> = rs.iter().filter(|r| r.family == FAMILY_BOARD && !r.values.is_empty()).map(|r| r.values[0] as u32).collect();
        crate::mcu::avr::host::release_carried(&tokens);
    }
    #[cfg(not(feature = "avr"))]
    let _ = block;
}

impl Drop for BoardTokens {
    fn drop(&mut self) {
        self.release();
    }
}

/// Appends one record.
pub fn push(out: &mut Vec<f64>, device: usize, family: u32, values: &[f64]) {
    out.extend([device as f64, family as f64, VERSION as f64, values.len() as f64]);
    out.extend_from_slice(values);
}

/// One record read back.
#[derive(Debug, Clone, PartialEq)]
pub struct Record<'a> {
    pub device: usize,
    pub family: u32,
    pub version: u32,
    pub values: &'a [f64],
}

/// Splits a carry buffer into its records, or says where it is malformed.
pub fn records(buf: &[f64]) -> Result<Vec<Record<'_>>, String> {
    let mut out = Vec::new();
    let mut at = 0;
    while at < buf.len() {
        let head = buf.get(at..at + HEADER).ok_or_else(|| format!("carry: a record header cut short at word {at}"))?;
        let whole = |v: f64, what: &str| -> Result<usize, String> {
            if v.is_finite() && v >= 0.0 && v.fract() == 0.0 && v <= u32::MAX as f64 {
                Ok(v as usize)
            } else {
                Err(format!("carry: {what} {v} at word {at} is not a whole number"))
            }
        };
        let (device, family, version, len) = (whole(head[0], "device")?, whole(head[1], "family")?, whole(head[2], "version")?, whole(head[3], "length")?);
        let values = buf.get(at + HEADER..at + HEADER + len).ok_or_else(|| format!("carry: the record at word {at} runs past the end"))?;
        out.push(Record { device, family: family as u32, version: version as u32, values });
        at += HEADER + len;
    }
    Ok(out)
}

/// Encodings shared by the IC layout.
pub mod ic {
    use crate::events::Mode;

    /// The IC family tag, the record's second value (after the kind code).
    pub const COMBINATIONAL: f64 = 0.0;
    pub const SEQUENTIAL: f64 = 1.0;
    pub const RAM_189: f64 = 2.0;
    pub const EEPROM: f64 = 3.0;
    pub const NE555: f64 = 4.0;
    /// A 555's values: the latch, and a set still waiting to know its delay
    /// (`ne555::SetWait`: since, seen, depths; NaN for none).
    pub const NE555_LEN: usize = 3 + crate::digital::ne555::LOOKS_S.len() + 1;

    /// A driver mode: `-1` none, `0` Hi-Z, `1` high, `2` low.
    pub fn mode(m: Option<Mode>) -> f64 {
        match m {
            None => -1.0,
            Some(Mode::Hiz) => 0.0,
            Some(Mode::High) => 1.0,
            Some(Mode::Low) => 2.0,
        }
    }

    pub fn bit(b: bool) -> f64 {
        f64::from(u8::from(b))
    }

    /// FNV-1a over a memory image, as an f64-exact 32-bit hash: classic
    /// carries an EEPROM only onto the same contents (SE: by contents hash),
    /// and the image itself reloads from the program's ROM blob.
    pub fn image_hash(bytes: &[u8]) -> f64 {
        let mut h: u32 = 0x811c_9dc5;
        for &b in bytes {
            h ^= u32::from(b);
            h = h.wrapping_mul(0x0100_0193);
        }
        f64::from(h)
    }

    /// [`mode`]'s inverse; `Err` for any other value.
    pub fn mode_of(v: f64) -> Result<Option<Mode>, String> {
        Ok(match v {
            -1.0 => None,
            0.0 => Some(Mode::Hiz),
            1.0 => Some(Mode::High),
            2.0 => Some(Mode::Low),
            _ => return Err(format!("carry: {v} is no driver mode")),
        })
    }

    /// [`bit`]'s inverse; `Err` for anything but 0 or 1.
    pub fn bit_of(v: f64) -> Result<bool, String> {
        if v == 0.0 || v == 1.0 {
            Ok(v == 1.0)
        } else {
            Err(format!("carry: {v} is no bit"))
        }
    }

    /// The family tag a kind's record carries.
    pub fn tag_of(kind: u32) -> f64 {
        use crate::digital;
        if digital::is_sequential_ic(kind) {
            SEQUENTIAL
        } else if kind == crate::kinds::IC_74LS189 {
            RAM_189
        } else if digital::is_memory_ic(kind) {
            EEPROM
        } else if digital::is_ne555(kind) {
            NE555
        } else {
            COMBINATIONAL
        }
    }

    /// An IC record split into its parts, each checked as far as the record
    /// alone can be (the counts against the IC itself are the seed's).
    #[derive(Debug, Clone, PartialEq)]
    pub struct Seed<'a> {
        /// The family values after the tag (a combinational IC's count
        /// included).
        pub family: &'a [f64],
        /// The logic-pin reads at the last powered evaluation, if any.
        pub reads: Option<Vec<bool>>,
        pub slots: &'a [f64],
        /// Per output driver: the committed mode and the pending `(target,
        /// due)`.
        pub drivers: Vec<(Option<Mode>, Option<(Mode, f64)>)>,
    }

    /// Splits `values` (a family-2 record's) for an IC of `kind`.
    pub fn decode(kind: u32, values: &[f64]) -> Result<Seed<'_>, String> {
        let short = || format!("carry: an IC record of kind {kind} is cut short");
        let at = |i: usize| values.get(i).copied().ok_or_else(short);
        let count = |v: f64, what: &str| -> Result<usize, String> {
            if v.is_finite() && v >= 0.0 && v.fract() == 0.0 && v <= values.len() as f64 {
                Ok(v as usize)
            } else {
                Err(format!("carry: an IC's {what} count {v} is out of range"))
            }
        };
        if at(0)? != kind as f64 {
            return Err(format!("carry: an IC record of kind {} on a kind {kind}", at(0)?));
        }
        let tag = at(1)?;
        if tag != tag_of(kind) {
            return Err(format!("carry: family tag {tag} on kind {kind}"));
        }
        let family_len = match tag {
            COMBINATIONAL => 1 + count(at(2)?, "Schmitt")?,
            SEQUENTIAL => crate::digital::sequential::SeqState::carry_len(kind),
            RAM_189 => 17,
            EEPROM => 12,
            NE555 => NE555_LEN,
            _ => 1,
        };
        let family = values.get(2..2 + family_len).ok_or_else(short)?;
        let mut i = 2 + family_len;
        let reads = match at(i)? {
            -1.0 => {
                i += 1;
                None
            }
            n => {
                let n = count(n, "reads")?;
                let bits = values.get(i + 1..i + 1 + n).ok_or_else(short)?.iter().map(|&b| bit_of(b)).collect::<Result<Vec<_>, _>>()?;
                i += 1 + n;
                Some(bits)
            }
        };
        let n = count(at(i)?, "slot")?;
        let slots = values.get(i + 1..i + 1 + n).ok_or_else(short)?;
        i += 1 + n;
        let n = count(at(i)?, "driver")?;
        let triples = values.get(i + 1..i + 1 + 3 * n).ok_or_else(short)?;
        let drivers = triples
            .chunks_exact(3)
            .map(|t| {
                let committed = mode_of(t[0])?;
                let pending = match (mode_of(t[1])?, t[2]) {
                    (None, due) if due.is_nan() => None,
                    (Some(target), due) if due.is_finite() => Some((target, due)),
                    _ => return Err(format!("carry: a pending commit ({}, {}) is malformed", t[1], t[2])),
                };
                Ok((committed, pending))
            })
            .collect::<Result<Vec<_>, String>>()?;
        Ok(Seed { family, reads, slots, drivers })
    }
}

/// The slow layout: `[failed, stress, temperature, shutdown, ptc_tripped,
/// ptc_stress, ptc_rt, t_hold]`, at the engine's time. `NaN` for a quantity
/// the device has none of (no stress integral, no thermal model, not a PTC);
/// `failed` is 0 or 1. `t_hold` is the temperature an LED's junction law
/// holds (the thermal model's last boundary). Its latch records are their
/// own family. A seed reads `NaN` as "start fresh", which is how the host
/// drops a thermal model's state onto another part.
///
/// P0-SG: a `resistor_array`'s record is its four channels' layouts, one
/// after another in channel order (each channel is a rated resistor with a
/// slow key of its own, W1h H1c); a reader that knows one layout reads
/// channel 0. A channel's latch is a [`FAMILY_LATCH`] record on the array
/// with the channel in `pin`.
pub mod slow {
    pub const FAILED: usize = 0;
    pub const STRESS: usize = 1;
    pub const TEMPERATURE: usize = 2;
    pub const SHUTDOWN: usize = 3;
    pub const PTC_TRIPPED: usize = 4;
    pub const PTC_STRESS: usize = 5;
    pub const PTC_RT: usize = 6;
    pub const T_HOLD: usize = 7;
    pub const LEN: usize = 8;
}

/// The values a seed reads per family (a longer record's tail is a later
/// layout's, ignored).
fn min_len(family: u32) -> Option<usize> {
    Some(match family {
        FAMILY_CAPACITOR => 1,
        FAMILY_IC => 2,
        FAMILY_BATTERY => 6,
        FAMILY_PSU => 1,
        FAMILY_SLOW => slow::LEN,
        FAMILY_LATCH => 6,
        FAMILY_SAG => 1,
        FAMILY_INDUCTOR => 1,
        FAMILY_COUPLED => 2,
        FAMILY_THERMISTOR => 1,
        FAMILY_KERNEL_CHARGE => 2,
        FAMILY_BOARD => 1,
        FAMILY_KERNEL_REGIME => 2,
        FAMILY_AUDIO => 2,
        _ => return None,
    })
}

/// A validated kernel charge record's terminal voltages where it is the
/// part's own (written by `kind` with `kind`'s terminal count), `None` where
/// the part's kind or terminal count has moved on (N6 item 4: it loads cold).
pub fn kernel_record_voltages(kind: u32, values: &[f64]) -> Option<&[f64]> {
    let t = crate::devices::kernel::terminal_count(kind)?;
    (crate::devices::kernel::is_dynamic_kind(kind) && values[0] == kind as f64 && values[1] == t as f64).then(|| &values[2..2 + t])
}

/// A validated regime record's regime where it is the part's own (written
/// by `kind`, a regime kind), `None` where the part's kind has moved on (it
/// loads in regime 0).
pub(crate) fn kernel_record_regime(kind: u32, values: &[f64]) -> Option<crate::solve::regime::Held> {
    let held = match values {
        [_, r, to, duty, ..] => crate::solve::regime::Held { regime: *r as u8, to: *to as u8, duty: *duty },
        _ => crate::solve::regime::Held::pure(values[1] as u8),
    };
    (crate::devices::kernel::is_regime_kind(kind) && values[0] == kind as f64).then_some(held)
}

/// Whether a record is one this core seeds: a family it knows, at the
/// version it writes. Any other reads as none.
pub fn known(r: &Record) -> bool {
    r.version == VERSION && min_len(r.family).is_some()
}

/// Checks a program's `CARRY` block against its devices (program v4): the
/// records whole, each known one on a device of its family's kind, at least
/// its layout's length, with values in range, and at most one per device and
/// family (latches excepted: a device may have several). A malformed block
/// is a malformed program, so nothing is seeded from it.
///
/// A record type (family) this core does not know is refused, not read as
/// none (ruling R164, from [`FAMILY_KERNEL_CHARGE`] on): a later core's
/// record carries state this one would silently drop. A known family's
/// unknown version still reads as none (its layout only grows).
pub fn validate(devices: &[crate::program::Device], block: &[f64]) -> Result<(), String> {
    use crate::kinds;
    let mut seen = std::collections::BTreeSet::new();
    for r in records(block)? {
        let d = devices.get(r.device).ok_or_else(|| format!("carry: device {} is out of range for {} device(s)", r.device, devices.len()))?;
        if min_len(r.family).is_none() {
            return Err(format!("carry: device {}'s record type (family {}) is not one this core knows: refused", r.device, r.family));
        }
        if !known(&r) {
            continue;
        }
        let what = format!("carry: device {}'s family {} record", r.device, r.family);
        let need = min_len(r.family).expect("known");
        if r.values.len() < need {
            return Err(format!("{what} has {} value(s), at least {need} needed", r.values.len()));
        }
        if r.family != FAMILY_LATCH && !seen.insert((r.device, r.family)) {
            return Err(format!("{what} is repeated"));
        }
        let v = r.values;
        let flag = |x: f64| x == 0.0 || x == 1.0;
        let finite_or_none = |x: f64| x.is_finite() || x.is_nan();
        let ok = match r.family {
            FAMILY_CAPACITOR => d.kind == kinds::CAPACITOR && v[0].is_finite(),
            FAMILY_IC => {
                if !crate::digital::is_ic(d.kind) {
                    return Err(format!("{what} is on device kind {}, no IC", d.kind));
                }
                ic::decode(d.kind, v).map_err(|e| format!("{what}: {e}"))?;
                true
            }
            FAMILY_BATTERY => d.kind == kinds::BATTERY_PACK && (0.0..=1.0).contains(&v[0]) && v[1..6].iter().all(|x| x.is_finite()),
            FAMILY_PSU => d.kind == kinds::BENCH_PSU && crate::devices::sources::Regime::from_code(v[0]).is_some(),
            FAMILY_INDUCTOR => d.kind == kinds::INDUCTOR && v[0].is_finite(),
            FAMILY_COUPLED => d.kind == kinds::COUPLED_INDUCTOR && v[0].is_finite() && v[1].is_finite(),
            FAMILY_THERMISTOR => d.kind == kinds::THERMISTOR && v[0].is_finite(),
            // A kind code and a time, then the detector's words (NaN for a
            // crossing or window not yet seen); onto its own kind only.
            FAMILY_AUDIO => v[0] == d.kind as f64 && matches!(d.kind, kinds::BUZZER | kinds::SPEAKER) && v[1].is_finite() && v.iter().all(|&x| finite_or_none(x)),
            // A kind code, a terminal count and that many finite voltages
            // (a longer tail is a later layout's, as every family's). On any
            // device: one whose kind or `T` is not the record's loads cold
            // (`kernel_record_voltages`, N6 item 4).
            FAMILY_KERNEL_CHARGE => {
                let whole = |x: f64| x.is_finite() && x >= 0.0 && x.fract() == 0.0;
                whole(v[0]) && v[0] <= u32::MAX as f64 && whole(v[1]) && v[1] >= 1.0 && v[1] <= crate::devices::kernel::MAX_T as f64 && v.len() >= 2 + v[1] as usize && v[2..2 + v[1] as usize].iter().all(|x| x.is_finite())
            }
            // A kind code and a whole regime, on any device (one of another
            // kind loads in regime 0, `kernel_record_regime`); on its own
            // kind, a regime that kind has.
            FAMILY_KERNEL_REGIME => {
                let whole = |x: f64| x.is_finite() && x >= 0.0 && x.fract() == 0.0;
                let count = crate::devices::kernel::regime_count(d.kind) as f64;
                let own = v[0] == d.kind as f64;
                // W3-G3: a hold's `to` and its duty in (0, 1).
                let hold = v.len() < 4 || (whole(v[2]) && (!own || v[2] < count) && v[3].is_finite() && v[3] > 0.0 && v[3] < 1.0);
                whole(v[0]) && v[0] <= u32::MAX as f64 && whole(v[1]) && (!own || v[1] < count) && hold
            }
            FAMILY_BOARD => crate::digital::is_mcu_board(d.kind) && v[0].is_finite() && v[0] >= 1.0 && v[0].fract() == 0.0 && v[0] <= u32::MAX as f64,
            FAMILY_SLOW => {
                use slow::*;
                let units = if d.kind == kinds::RESISTOR_ARRAY { crate::devices::ARRAY_CHANNEL_PINS.len() } else { 1 };
                if v.len() < units * LEN {
                    return Err(format!("{what} has {} value(s), at least {} needed", v.len(), units * LEN));
                }
                v.chunks_exact(LEN).take(units).all(|v| {
                    flag(v[FAILED])
                        && [STRESS, TEMPERATURE, PTC_STRESS, PTC_RT, T_HOLD].iter().all(|&k| finite_or_none(v[k]))
                        && (flag(v[SHUTDOWN]) || v[SHUTDOWN].is_nan())
                        && (flag(v[PTC_TRIPPED]) || v[PTC_TRIPPED].is_nan())
                })
            }
            FAMILY_SAG => {
                let n = v[0];
                let whole = n.is_finite() && n >= 0.0 && n.fract() == 0.0 && n * 3.0 + 1.0 <= v.len() as f64;
                // W3-C3: an lm393's two open-collector outputs have windows too.
                (crate::digital::is_ic(d.kind) || d.kind == crate::kinds::LM393)
                    && whole
                    && v[1..1 + 3 * n as usize].chunks_exact(3).all(|c| match c[0] {
                        0.0 => c[1].is_nan() && c[2].is_nan(),
                        1.0 => flag(c[1]) && c[2].is_finite(),
                        2.0 => flag(c[1]) && c[2].is_nan(),
                        _ => false,
                    })
            }
            FAMILY_LATCH => {
                crate::slow::failures::FailureKind::from_code(v[0]).is_some() && v[1] >= -1.0 && v[1].fract() == 0.0 && v[1] < u32::MAX as f64 && v[2].is_finite()
            }
            _ => unreachable!("known families only"),
        };
        if !ok {
            return Err(format!("{what} does not fit device kind {} or has a value out of range: {v:?}", d.kind));
        }
    }
    Ok(())
}

/// Ruling R57 D10 (a): the sum of the carried capacitor charges' `|vc|`,
/// what the cold-device span widens by. A charge held on a capacitor from a
/// free node to a fixed one is that node's potential's offset from the
/// fixed one: until it discharges, the free node can sit past every source
/// by as much, and the maximum principle bounds the rest by it. The sum is
/// over the whole program (a bound per section is no tighter than the one
/// span the bound keeps).
pub fn abs_vc_sum(block: &[f64]) -> f64 {
    records(block).map_or(0.0, |rs| rs.iter().filter(|r| known(r) && r.family == FAMILY_CAPACITOR).map(|r| r.values[0].abs()).sum())
}

/// A battery's carried SoC goes in as its record's `soc0`, the charge it
/// loads with, so every load-time value read from it (the rail's open-circuit
/// voltage, each partition's fixed node, the cell state) is the carried
/// charge's. `None` when nothing carries a battery.
pub fn with_carried_soc(program: &crate::program::Program) -> Option<crate::program::Program> {
    let rs = records(&program.carry).ok()?;
    let socs: Vec<(usize, f64)> = rs.iter().filter(|r| known(r) && r.family == FAMILY_BATTERY).map(|r| (r.device, r.values[0])).collect();
    if socs.is_empty() {
        return None;
    }
    let mut seeded = program.clone();
    for (d, soc) in socs {
        seeded.devices[d].params[crate::kinds::battery_param::SOC0] = soc;
    }
    Some(seeded)
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for BoardTokens {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.0, w); }
        n
    }
}

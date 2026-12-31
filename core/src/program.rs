//! Program format v4 reader (core/README.md, "Program format, version 4").
//!
//! One `&[f64]`: header (magic, version, node count, device count, an
//! options block, then the readout slot counts), D device records, the
//! `CARRY` block (v4 only), trailer. A v3 program, which has no `CARRY`
//! block, still loads (ruling R100 (a)).
//! Every field is an f64 carrying an exact integer, so reading a count or an
//! index means checking it is finite, non-negative, whole, and in range
//! *before* trusting it — the whole point of this module is that no
//! malformed input reaches a `Vec::with_capacity`, an index, or a match on
//! an unvalidated discriminant. A malformed program is `BoError` with
//! `ERR_MALFORMED` (or, for a well-formed-but-unrecognized kind code,
//! `ERR_UNKNOWN_KIND`) — never a panic.
//!
//! Per-kind shape and parameter rules live in `kinds.rs` (orchestrator-owned):
//! this module dispatches to `kinds::shape(code)` for pin/param/blob counts
//! and `check`, and never hard-codes a kind's own rules.

use crate::error::BoError;
use crate::kinds::{self, BlobShape};

pub const MAGIC: f64 = 0x424F4331 as f64; // "BOC1"
pub const VERSION: f64 = 4.0;
/// The version before the `CARRY` block, still read (ruling R100 (a)).
pub const VERSION_3: f64 = 3.0;

/// Pin record flag bits (core/README.md, "Device record"). Every other bit
/// must be 0 — since these are the only two defined bits, "no unknown bit
/// set" is exactly "flags <= PIN_FLAG_OPEN | PIN_FLAG_OPEN_HIGH".
pub const PIN_FLAG_OPEN: u32 = 1;
pub const PIN_FLAG_OPEN_HIGH: u32 = 2;
const PIN_FLAGS_MASK: u32 = PIN_FLAG_OPEN | PIN_FLAG_OPEN_HIGH;

/// A hash state is an integer in `[0, 2^32)` (core/README.md, "Device
/// record"). `2^32` itself, as an exact f64.
const HASH_STATE_BOUND: f64 = 4_294_967_296.0;

// Any field read as a "how many more f64s follow" count is bounded by the
// data actually remaining (see `Reader::count`), which already rules out
// runaway allocation from a corrupt length. `N` and `D` are not counts of
// upcoming fields in that sense, so they get an explicit, generous cap
// instead — high enough that no real circuit hits it, low enough that a
// garbage header can't ask this build to allocate gigabytes before any other
// check runs. The readout slot counts get the same treatment.
const MAX_NODES_OR_DEVICES: usize = 1_000_000;
const MAX_SLOT_COUNT: usize = 1_000_000;

/// A pin record: `node, flags, openHash, deadHash` (core/README.md, "Device
/// record"). Pin order is fixed per kind by the kind table (G7); this struct
/// carries one already-validated slot of it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PinRecord {
    pub node: usize,
    pub flags: u32,
    pub open_hash: u32,
    pub dead_hash: u32,
}

#[derive(Debug, Clone)]
pub struct Device {
    pub kind: u32,
    /// Index into the TS side's `circuit.components` — opaque to Rust,
    /// carried only so error messages and future tooling can point at it.
    pub component_index: usize,
    pub pins: Vec<PinRecord>,
    pub params: Vec<f64>,
    /// Per-kind meaning (core/README.md's record-layout table); read and
    /// kept, not interpreted here. Empty for every W0/W1a kind.
    pub blob: Vec<f64>,
}

/// The header's option block, resolved to typed fields with every key's
/// default already applied (core/README.md, "Options"). `key` numbers below
/// refer to that table.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Options {
    /// Key 1: `0` backward Euler, `1` trapezoidal.
    pub integration: u8,
    /// Key 2: the solution-cache exactness switch.
    pub no_solution_cache: bool,
    /// Key 3: the rail-shortcut exactness switch.
    pub no_rail_shortcut: bool,
    /// Key 4: force the stepped path (tests only).
    pub force_stepped: bool,
    /// Key 5: ambient temperature, °C.
    pub ambient_c: f64,
    /// Key 6: `0` is the only value in W1 (classic's hash floating model).
    pub floating_model: u8,
    /// Key 7: the absolute time the loaded program starts at, seconds. Exists
    /// because classic keeps absolute `simTime` across a reload, and
    /// time-dependent behaviour keys on it (floating-input buckets, §1.5, and
    /// waveform source phase) — the facade passes the time it carries over,
    /// so the engine clock and the kernel both start here instead of at 0.
    pub start_time: f64,
    /// Key 8: `AVR_RUNNING`, a test seed (tests only, like `FORCE_STEPPED`):
    /// every AVR board this load powers up is already past the ATmega328P's
    /// start-up from reset (`AVR_START_UP_CYCLES`, EDGEIC5), its cycle 0 at
    /// `start_time`, as classic's test/helpers `avrRunningEngine()` leaves a
    /// board after each load (`holdStartUp(0)`, boot time at the load). A
    /// reset (`resetArduino`) still waits the start-up out; a Pico has none.
    pub avr_running: bool,
    /// Not an option of the ABI: set on the program of a DC operating point
    /// (`full::dcop::dc_program`), where time stands still and a part's
    /// answer that waits for its delay would never come. The 555 answers at
    /// once there, so an astable is seen to have no DC point.
    pub at_a_point: bool,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            integration: 0,
            no_solution_cache: false,
            no_rail_shortcut: false,
            force_stepped: false,
            ambient_c: 25.0,
            floating_model: 0,
            start_time: 0.0,
            avr_running: false,
            at_a_point: false,
        }
    }
}

/// Parses a `0`/`1` switch value into a `bool`. Shared by the load-time
/// option reader below (wrapped as `ERR_MALFORMED`) and `Engine::set_option`
/// (wrapped as `ERR_INVALID_ARGUMENT`) — the same value rule, two different
/// error codes depending on whether it is read at load or after.
pub(crate) fn switch_value(value: f64) -> Option<bool> {
    if value == 0.0 {
        Some(false)
    } else if value == 1.0 {
        Some(true)
    } else {
        None
    }
}

#[derive(Debug, Clone)]
pub struct Program {
    pub node_count: usize,
    pub options: Options,
    pub digital_slot_count: usize,
    pub channel_slot_count: usize,
    pub devices: Vec<Device>,
    /// W2c's `CARRY` block (`crate::carry`): the state the load seeds before
    /// its settle, as records `[device, family, version, len, values]`.
    /// Empty for a cold load and for every v3 program.
    pub carry: Vec<f64>,
}

struct Reader<'a> {
    data: &'a [f64],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn new(data: &'a [f64]) -> Self {
        Reader { data, pos: 0 }
    }

    fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    fn raw(&mut self, what: &str) -> Result<f64, BoError> {
        if self.pos >= self.data.len() {
            return Err(BoError::malformed(format!(
                "truncated program: expected {what} at offset {}, but the program ends at {}",
                self.pos,
                self.data.len()
            )));
        }
        let v = self.data[self.pos];
        self.pos += 1;
        Ok(v)
    }

    /// Reads one field that must be a magic/tag value, compared exactly.
    fn expect(&mut self, what: &str, expected: f64) -> Result<(), BoError> {
        let v = self.raw(what)?;
        if v != expected {
            return Err(BoError::malformed(format!(
                "{what}: expected {expected}, got {v}"
            )));
        }
        Ok(())
    }

    /// A non-negative whole number with no further bound — for a field that
    /// is not itself a count of upcoming data (there is nothing to bound it
    /// against but a fixed ceiling).
    fn bounded_index(&mut self, what: &str, max: usize) -> Result<usize, BoError> {
        let v = self.raw(what)?;
        Self::check_whole(what, v)?;
        if v > max as f64 {
            return Err(BoError::malformed(format!(
                "{what}: {v} exceeds the maximum of {max}"
            )));
        }
        Ok(v as usize)
    }

    /// A non-negative whole number that means "this many `fields_per_record`
    /// -sized records follow immediately". Bounding it by what is actually
    /// left in the buffer is both the correctness check (a legitimate count
    /// can never exceed the remaining data) and the allocation guard (a
    /// `Vec` sized from `n` below can never run away). `fields_per_record` is
    /// 1 for a flat list (params, blob) and larger for a fixed-width record
    /// (4 for a pin record, 2 for an option pair) — dividing first avoids
    /// overflow from multiplying an attacker-controlled count.
    fn count_of(&mut self, what: &str, fields_per_record: usize) -> Result<usize, BoError> {
        let v = self.raw(what)?;
        Self::check_whole(what, v)?;
        let n = v as usize;
        if n > self.remaining() / fields_per_record {
            return Err(BoError::malformed(format!(
                "{what}: {v} would need {} more f64s but only {} remain",
                n.saturating_mul(fields_per_record),
                self.remaining()
            )));
        }
        Ok(n)
    }

    /// A flat count of upcoming f64s (`fields_per_record` = 1).
    fn count(&mut self, what: &str) -> Result<usize, BoError> {
        self.count_of(what, 1)
    }

    fn check_whole(what: &str, v: f64) -> Result<(), BoError> {
        if !v.is_finite() {
            return Err(BoError::malformed(format!("{what}: {v} is not finite")));
        }
        if v < 0.0 {
            return Err(BoError::malformed(format!("{what}: {v} is negative")));
        }
        if v.fract() != 0.0 {
            return Err(BoError::malformed(format!("{what}: {v} is not a whole number")));
        }
        Ok(())
    }

    fn f64s(&mut self, what: &str, n: usize) -> Result<Vec<f64>, BoError> {
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            out.push(self.raw(&format!("{what}[{i}]"))?);
        }
        Ok(out)
    }

    /// Node indices are read the same way pin lists are, but validated
    /// against `node_count` rather than the remaining buffer.
    fn node_index(&mut self, what: &str, node_count: usize) -> Result<usize, BoError> {
        let v = self.raw(what)?;
        Self::check_whole(what, v)?;
        let idx = v as usize;
        if idx >= node_count {
            return Err(BoError::malformed(format!(
                "{what}: node index {idx} is out of range for {node_count} node(s)"
            )));
        }
        Ok(idx)
    }

    /// A hash state: integral and in `[0, 2^32)` (core/README.md, "Device
    /// record").
    fn hash_state(&mut self, what: &str) -> Result<u32, BoError> {
        let v = self.raw(what)?;
        Self::check_whole(what, v)?;
        if v >= HASH_STATE_BOUND {
            return Err(BoError::malformed(format!(
                "{what}: {v} is not in [0, 2^32)"
            )));
        }
        Ok(v as u32)
    }
}

impl Program {
    pub fn parse(data: &[f64]) -> Result<Program, BoError> {
        let mut r = Reader::new(data);

        r.expect("header magic", MAGIC)?;
        let version = r.raw("version")?;
        if version != VERSION && version != VERSION_3 {
            return Err(BoError::malformed(format!("version: expected {VERSION} or {VERSION_3}, got {version}")));
        }
        let node_count = r.bounded_index("node count N", MAX_NODES_OR_DEVICES)?;
        if node_count < 1 {
            return Err(BoError::malformed("node count N must be at least 1 (node 0 is the datum)"));
        }

        // D drives `Vec::with_capacity(device_count)` below, so it gets the
        // same "can't outrun the actual buffer" treatment as pinCount /
        // paramCount / blobCount. Every device record needs at least 5 more
        // f64s (kind, componentIndex, pinCount, paramCount, blobCount, even
        // at zero pins/params/blob). `remaining()` here, read before D
        // itself is consumed, still includes D's own field plus the option
        // count field, the S and C fields, and the 1-f64 trailer — five
        // fields that must exist even in the smallest legal program (O = 0,
        // no devices) — so that fixed tail is reserved before dividing by
        // the per-device minimum.
        const MIN_DEVICE_RECORD_LEN: usize = 5;
        const MIN_TAIL_AFTER_N: usize = 5; // D, option count O, S, C, trailer
        let max_devices_by_data = r.remaining().saturating_sub(MIN_TAIL_AFTER_N) / MIN_DEVICE_RECORD_LEN;
        let device_count = r.bounded_index("device count D", MAX_NODES_OR_DEVICES.min(max_devices_by_data))?;

        let option_count = r.count_of("option count O", 2)?;
        let mut options = Options::default();
        let mut seen_keys = [false; 9]; // indices 1..=8 used; 0 unused
        for i in 0..option_count {
            Self::parse_option(&mut r, i, &mut options, &mut seen_keys)?;
        }

        let digital_slot_count = r.bounded_index("digital slot count S", MAX_SLOT_COUNT)?;
        let channel_slot_count = r.bounded_index("channel slot count C", MAX_SLOT_COUNT)?;

        let mut devices = Vec::with_capacity(device_count);
        let mut claims = Vec::new();
        for d in 0..device_count {
            devices.push(Self::parse_device(&mut r, d, node_count, digital_slot_count, channel_slot_count, &mut claims)?);
        }
        Self::check_slot_ranges_disjoint(&mut claims)?;
        Self::check_slow_records(&devices)?;

        // v4's `CARRY` block: a length, then that many values, every record
        // checked against the devices before anything is seeded.
        let carry = if version == VERSION {
            let len = r.count_of("carry length L", 1).and_then(|n| if n < r.remaining() { Ok(n) } else { Err(BoError::malformed(format!("carry length L: {n} leaves no room for the trailer"))) })?;
            let block = r.f64s("carry", len)?;
            crate::carry::validate(&devices, &block).map_err(BoError::malformed)?;
            block
        } else {
            Vec::new()
        };

        r.expect("trailer magic", MAGIC)?;
        if r.remaining() != 0 {
            return Err(BoError::malformed(format!(
                "{} f64(s) of trailing data after the trailer",
                r.remaining()
            )));
        }

        Ok(Program { node_count, options, digital_slot_count, channel_slot_count, devices, carry })
    }

    /// Reads and applies one `(key, value)` option pair (core/README.md,
    /// "Options"). Every key at most once; each key's value range is the
    /// contract's table. Unknown key, repeated key or an out-of-range value
    /// is `ERR_MALFORMED` — this only ever runs at load, so a bad option in
    /// the program itself is a malformed program, not an invalid argument
    /// (that code, `-8`, is for `bo_engine_set_option` after load).
    fn parse_option(
        r: &mut Reader,
        index: usize,
        options: &mut Options,
        seen_keys: &mut [bool; 9],
    ) -> Result<(), BoError> {
        let key_f = r.raw(&format!("option[{index}] key"))?;
        Reader::check_whole("option key", key_f)?;
        let key = key_f as usize;
        if !(1..=8).contains(&key) {
            return Err(BoError::malformed(format!(
                "option[{index}]: unknown option key {key_f}"
            )));
        }
        if seen_keys[key] {
            return Err(BoError::malformed(format!(
                "option[{index}]: key {key} is repeated"
            )));
        }
        seen_keys[key] = true;

        let value = r.raw(&format!("option[{index}] value (key {key})"))?;
        match key {
            1 => {
                // INTEGRATION: 0 backward Euler, 1 trapezoidal.
                if value != 0.0 && value != 1.0 {
                    return Err(BoError::malformed(format!(
                        "option INTEGRATION: value must be 0 or 1, got {value}"
                    )));
                }
                options.integration = value as u8;
            }
            2 => {
                options.no_solution_cache = switch_value(value).ok_or_else(|| {
                    BoError::malformed(format!("option NO_SOLUTION_CACHE: value must be 0 or 1, got {value}"))
                })?;
            }
            3 => {
                options.no_rail_shortcut = switch_value(value).ok_or_else(|| {
                    BoError::malformed(format!("option NO_RAIL_SHORTCUT: value must be 0 or 1, got {value}"))
                })?;
            }
            4 => {
                options.force_stepped = switch_value(value).ok_or_else(|| {
                    BoError::malformed(format!("option FORCE_STEPPED: value must be 0 or 1, got {value}"))
                })?;
            }
            5 => {
                // AMBIENT_C: any finite temperature.
                if !value.is_finite() {
                    return Err(BoError::malformed(format!(
                        "option AMBIENT_C: {value} is not finite"
                    )));
                }
                options.ambient_c = value;
            }
            6 => {
                // FLOATING_MODEL: 0 (classic hash) is the only value in W1.
                if value != 0.0 {
                    return Err(BoError::malformed(format!(
                        "option FLOATING_MODEL: {value} is not a supported model (only 0 in W1)"
                    )));
                }
                options.floating_model = 0;
            }
            7 => {
                // START_TIME: finite seconds, >= 0 (core/README.md,
                // "Options"). Anything else at load is malformed, same as
                // every other option here; a bad value passed to
                // `bo_engine_set_option` after load is `-8` instead
                // (`Engine::set_option`, not this parser).
                if !value.is_finite() || value < 0.0 {
                    return Err(BoError::malformed(format!(
                        "option START_TIME: {value} must be finite and >= 0"
                    )));
                }
                options.start_time = value;
            }
            8 => {
                options.avr_running = switch_value(value).ok_or_else(|| {
                    BoError::malformed(format!("option AVR_RUNNING: value must be 0 or 1, got {value}"))
                })?;
            }
            _ => unreachable!("key was already range-checked to 1..=8"),
        }
        Ok(())
    }

    fn parse_pin_record(
        r: &mut Reader,
        device_index: usize,
        pin_index: usize,
        node_count: usize,
    ) -> Result<PinRecord, BoError> {
        let node = r.node_index(
            &format!("device[{device_index}] pin[{pin_index}].node"),
            node_count,
        )?;
        let flags = r.bounded_index(
            &format!("device[{device_index}] pin[{pin_index}].flags"),
            PIN_FLAGS_MASK as usize,
        )? as u32;
        let open_hash = r.hash_state(&format!("device[{device_index}] pin[{pin_index}].openHash"))?;
        let dead_hash = r.hash_state(&format!("device[{device_index}] pin[{pin_index}].deadHash"))?;
        Ok(PinRecord { node, flags, open_hash, dead_hash })
    }

    /// Rejects two devices claiming the same digital slot, or the same channel
    /// slot (core/README.md, "Slot indices": the ranges are disjoint). The
    /// compiler never emits an overlap; the reader enforces it because the
    /// digital readout publishes only the slots whose value changed
    /// (`devices::ics::IcEvaluator::on_settled`), which is exact only while a
    /// slot has a single writer. Sorting the claims keeps this proportional to
    /// the device count, not to `S` or `C`.
    fn check_slot_ranges_disjoint(claims: &mut [SlotClaim]) -> Result<(), BoError> {
        claims.sort_by_key(|c| (c.channel, c.base, c.device));
        for pair in claims.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            if a.channel == b.channel && b.base < a.base + a.count {
                let what = if a.channel { "channel" } else { "digital" };
                return Err(BoError::malformed(format!(
                    "device[{}] ({}): {what} slots {}..{} overlap device[{}] ({})'s {}..{}",
                    b.device,
                    b.name,
                    b.base,
                    b.base + b.count,
                    a.device,
                    a.name,
                    a.base,
                    a.base + a.count
                )));
            }
        }
        Ok(())
    }

    /// The reader rules for W1g's synthetic records (core/README.md, "Reader
    /// rules for codes 90 and 91"), the ones that span records: they come
    /// after every other record, in ascending `device`, 90 before 91 for one
    /// device; `device` names an earlier non-synthetic record of the right
    /// kind (a `resistor` for 90, a `resistor` or `led` for 91); at most one of
    /// each code per device.
    ///
    /// "Exactly one 90 per resistor" is enforced for a program that carries
    /// any code 90 record. A program with none at all comes from a compiler
    /// that predates W1g's records (the TS compiler emits them only once its
    /// W1g records are switched on), and its resistors simply have no rating:
    /// classic's `pMax <= 0`, which never latches.
    fn check_slow_records(devices: &[Device]) -> Result<(), BoError> {
        let first_synthetic = devices.iter().position(|d| kinds::is_synthetic_slow(d.kind)).unwrap_or(devices.len());
        let mut previous: Option<(usize, u32)> = None;
        let mut rated = vec![false; devices.len()];
        for (index, d) in devices.iter().enumerate().skip(first_synthetic) {
            if !kinds::is_synthetic_slow(d.kind) {
                return Err(BoError::malformed(format!("device[{index}]: a component record after the first rating or thermal record")));
            }
            let target = d.params[0] as usize;
            let what = if d.kind == kinds::RATING { "rating" } else { "thermal" };
            if target >= first_synthetic {
                return Err(BoError::malformed(format!("device[{index}] ({what}): device {target} is not an earlier component record")));
            }
            let target_kind = devices[target].kind;
            let fits = match d.kind {
                kinds::RATING => target_kind == kinds::RESISTOR,
                // W3R5 item 3: the regulators heat (catalog thermal identity).
                _ => matches!(target_kind, kinds::RESISTOR | kinds::LED | kinds::LINEAR_REG | kinds::LM317),
            };
            if !fits {
                return Err(BoError::malformed(format!("device[{index}] ({what}): device {target} has kind code {target_kind}, which takes no {what} record")));
            }
            if let Some((prev_target, prev_kind)) = previous {
                let in_order = prev_target < target || (prev_target == target && prev_kind == kinds::RATING && d.kind == kinds::THERMAL);
                if !in_order {
                    return Err(BoError::malformed(format!(
                        "device[{index}] ({what}): records must be in ascending device, 90 before 91, at most one of each per device (device {target} after device {prev_target})"
                    )));
                }
            }
            if d.kind == kinds::RATING {
                rated[target] = true;
            }
            previous = Some((target, d.kind));
        }
        if rated.iter().any(|&r| r) {
            if let Some(index) = devices.iter().enumerate().find(|(i, d)| d.kind == kinds::RESISTOR && !rated[*i]).map(|(i, _)| i) {
                return Err(BoError::malformed(format!("device[{index}] (resistor): no rating record, and the program carries rating records")));
            }
        }
        Ok(())
    }

    fn parse_device(
        r: &mut Reader,
        index: usize,
        node_count: usize,
        digital_slot_count: usize,
        channel_slot_count: usize,
        claims: &mut Vec<SlotClaim>,
    ) -> Result<Device, BoError> {
        let kind_code = r.bounded_index(&format!("device[{index}] kind code"), u32::MAX as usize)? as u32;
        // componentIndex is opaque (an index into the TS side's
        // `circuit.components`, unrelated to how much program data remains),
        // so it is bounded by a fixed ceiling like the kind code, not by
        // `Reader::count`'s "must fit in what's left" rule.
        let component_index = r.bounded_index(&format!("device[{index}] component index"), u32::MAX as usize)?;

        let pin_count = r.count_of(&format!("device[{index}] pin count"), 4)?;
        let mut pins = Vec::with_capacity(pin_count);
        for p in 0..pin_count {
            pins.push(Self::parse_pin_record(r, index, p, node_count)?);
        }

        let param_count = r.count(&format!("device[{index}] param count"))?;
        let params = r.f64s(&format!("device[{index}] param"), param_count)?;
        // Every param must be finite (core/README.md: "every param and blob
        // value finite"). The TS compiler already refuses a non-finite
        // parameter before it ever reaches a program (falling back to the
        // classic engine instead), so this is a defense-in-depth check on
        // this side of the format boundary, not a case the physics needs to
        // handle.
        for (i, &value) in params.iter().enumerate() {
            if !value.is_finite() {
                return Err(BoError::malformed(format!(
                    "device[{index}] param[{i}]: {value} is not finite"
                )));
            }
        }

        let blob_count = r.count(&format!("device[{index}] blob count"))?;
        let blob = r.f64s(&format!("device[{index}] blob"), blob_count)?;
        for (i, &value) in blob.iter().enumerate() {
            if !value.is_finite() {
                return Err(BoError::malformed(format!(
                    "device[{index}] blob[{i}]: {value} is not finite"
                )));
            }
        }

        // Unknown-but-well-formed kind codes are ERR_UNKNOWN_KIND, distinct
        // from the structural ERR_MALFORMED above: the record parses fine,
        // it just names a kind this build has never heard of (core/README.md
        // ABI table, error -2). A kind code that fails `bounded_index`
        // (non-integer, negative, NaN, out of range) never reaches here —
        // that is a malformed field, not merely an unknown one.
        let shape = kinds::shape(kind_code).ok_or_else(|| {
            BoError::unknown_kind(format!("device[{index}]: unknown kind code {kind_code}"))
        })?;
        // FLOATSRC2: `floating_source` is the solver's own rewrite of a
        // floating ideal source (`partition::expand_floating_sources`), never
        // a record a program may carry.
        if kind_code == kinds::FLOATING_SOURCE {
            return Err(BoError::unknown_kind(format!("device[{index}]: kind code {kind_code} (floating_source) is internal")));
        }

        if pin_count < shape.pins || pin_count > shape.pins_max {
            let expected = if shape.pins == shape.pins_max {
                shape.pins.to_string()
            } else {
                format!("{}..={}", shape.pins, shape.pins_max)
            };
            return Err(BoError::malformed(format!(
                "device[{index}] ({}): expected {expected} pin(s), got {pin_count}",
                shape.name
            )));
        }
        if param_count != shape.params {
            return Err(BoError::malformed(format!(
                "device[{index}] ({}): expected {} param(s), got {param_count}",
                shape.name, shape.params
            )));
        }
        match shape.blob {
            BlobShape::Exact(n) => {
                if blob_count != n {
                    return Err(BoError::malformed(format!(
                        "device[{index}] ({}): expected exactly {n} blob value(s), got {blob_count}",
                        shape.name
                    )));
                }
            }
            BlobShape::Either(short, long) => {
                if blob_count != short && blob_count != long {
                    return Err(BoError::malformed(format!(
                        "device[{index}] ({}): expected exactly {short} or {long} blob value(s), got {blob_count}",
                        shape.name
                    )));
                }
            }
            BlobShape::AtLeast(min) => {
                if blob_count < min {
                    return Err(BoError::malformed(format!(
                        "device[{index}] ({}): expected at least {min} blob value(s), got {blob_count}",
                        shape.name
                    )));
                }
            }
            BlobShape::Table => {
                // `blob[0] = n` counts the (x, y) pairs after it. `n` is
                // compared as an f64 against what the blob can hold before it
                // is cast, so a huge `n` cannot overflow the length sum.
                let n = blob.first().copied().unwrap_or(0.0);
                let holds = blob_count.saturating_sub(1) / 2;
                if !(n >= 1.0 && n.fract() == 0.0 && n <= holds as f64 && blob_count == 1 + 2 * n as usize) {
                    return Err(BoError::malformed(format!(
                        "device[{index}] ({}): blob must be n, then n pairs, with n >= 1: got n = {n} and {blob_count} blob value(s)",
                        shape.name
                    )));
                }
            }
        }

        (shape.check)(pin_count, &params, &blob).map_err(|msg| {
            BoError::malformed(format!("device[{index}] ({}): {msg}", shape.name))
        })?;

        // The blob leads with the first slot of each readout kind the record
        // uses, digital before channel (core/README.md, "Slot indices");
        // every slot it owns must exist. The shapes size every such blob, so
        // a missing base means a shape table error, reported rather than
        // indexed past.
        let mut next_base = 0;
        for (what, total_name, count, total, channel) in [
            ("digital", "S", (shape.digital_slots)(pin_count), digital_slot_count, false),
            ("channel", "C", (shape.channel_slots)(pin_count), channel_slot_count, true),
        ] {
            if count == 0 {
                continue;
            }
            let base = *blob.get(next_base).ok_or_else(|| {
                BoError::malformed(format!("device[{index}] ({}): no blob value for its {what} slot base", shape.name))
            })?;
            next_base += 1;
            if base.fract() != 0.0 || base < 0.0 || base + count as f64 > total as f64 {
                return Err(BoError::malformed(format!(
                    "device[{index}] ({}): {what} slots {base}..{base}+{count} are outside {total_name} = {total}",
                    shape.name
                )));
            }
            claims.push(SlotClaim { channel, base: base as usize, count, device: index, name: shape.name });
        }

        Ok(Device { kind: kind_code, component_index, pins, params, blob })
    }
}

/// One device's claim on a run of readout slots, gathered while parsing so
/// [`Program::check_slot_ranges_disjoint`] can compare them.
struct SlotClaim {
    channel: bool,
    base: usize,
    count: usize,
    device: usize,
    name: &'static str,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Builds a well-formed program from the pieces validated tests want to
    /// break one at a time: header (with no options and zero readout
    /// slots), then `devices`, each already a flat `Vec<f64>` record, then
    /// the trailer. `build_full` is the general form; `build` is the common
    /// case of no options and no readout slots.
    fn build_full(node_count: f64, options: &[(f64, f64)], digital_slots: f64, channel_slots: f64, devices: &[Vec<f64>]) -> Vec<f64> {
        let mut out = vec![MAGIC, VERSION_3, node_count, devices.len() as f64, options.len() as f64];
        for &(k, v) in options {
            out.push(k);
            out.push(v);
        }
        out.push(digital_slots);
        out.push(channel_slots);
        for d in devices {
            out.extend_from_slice(d);
        }
        out.push(MAGIC);
        out
    }

    fn build(node_count: f64, devices: &[Vec<f64>]) -> Vec<f64> {
        build_full(node_count, &[], 0.0, 0.0, devices)
    }

    /// A pin record with no flags and zero hash states — what every test not
    /// specifically about flags or hashes wants.
    fn simple_pin(node: f64) -> Vec<f64> {
        vec![node, 0.0, 0.0, 0.0]
    }

    fn pin_with(node: f64, flags: f64, open_hash: f64, dead_hash: f64) -> Vec<f64> {
        vec![node, flags, open_hash, dead_hash]
    }

    fn resistor_record_with_pins(component_index: f64, a: Vec<f64>, b: Vec<f64>, r: f64) -> Vec<f64> {
        let mut out = vec![kinds::RESISTOR as f64, component_index, 2.0];
        out.extend(a);
        out.extend(b);
        out.push(1.0);
        out.push(r);
        out.push(0.0); // blobCount
        out
    }

    fn resistor_record(component_index: f64, a: f64, b: f64, r: f64) -> Vec<f64> {
        resistor_record_with_pins(component_index, simple_pin(a), simple_pin(b), r)
    }

    fn source_record(component_index: f64, pos: f64, neg: f64, v: f64) -> Vec<f64> {
        let mut out = vec![kinds::VOLTAGE_SOURCE as f64, component_index, 2.0];
        out.extend(simple_pin(pos));
        out.extend(simple_pin(neg));
        out.push(1.0);
        out.push(v);
        out.push(0.0); // blobCount
        out
    }

    // --- Basic structure, ported from v1 -----------------------------

    #[test]
    fn parses_a_well_formed_divider() {
        let data = build(3.0, &[
            source_record(0.0, 1.0, 0.0, 10.0),
            resistor_record(1.0, 1.0, 2.0, 1000.0),
            resistor_record(2.0, 2.0, 0.0, 1000.0),
        ]);
        let p = Program::parse(&data).expect("well-formed program parses");
        assert_eq!(p.node_count, 3);
        assert_eq!(p.devices.len(), 3);
        assert_eq!(p.devices[0].kind, kinds::VOLTAGE_SOURCE);
        assert_eq!(p.devices[0].pins[0].node, 1);
        assert_eq!(p.devices[0].pins[1].node, 0);
        assert_eq!(p.devices[0].params, vec![10.0]);
        assert_eq!(p.devices[1].kind, kinds::RESISTOR);
        assert_eq!(p.devices[1].component_index, 1);
        assert_eq!(p.options, Options::default());
        assert_eq!(p.digital_slot_count, 0);
        assert_eq!(p.channel_slot_count, 0);
    }

    #[test]
    fn empty_device_list_is_fine() {
        let data = build(1.0, &[]);
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.node_count, 1);
        assert!(p.devices.is_empty());
    }

    #[test]
    fn rejects_bad_header_magic() {
        let mut data = build(2.0, &[]);
        data[0] = 0.0;
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_bad_version() {
        let mut data = build(2.0, &[]);
        data[1] = 1.0;
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_zero_node_count() {
        let data = build(0.0, &[]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_negative_node_count() {
        let mut data = build(2.0, &[]);
        data[2] = -1.0;
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_non_integer_node_count() {
        let mut data = build(2.0, &[]);
        data[2] = 2.5;
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_nan_node_count() {
        let mut data = build(2.0, &[]);
        data[2] = f64::NAN;
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_nan_device_count() {
        let mut data = build(2.0, &[]);
        data[3] = f64::NAN;
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_truncated_header() {
        let data = vec![MAGIC, VERSION, 2.0];
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_truncated_device_record() {
        let mut data = build(2.0, &[resistor_record(0.0, 0.0, 1.0, 1000.0)]);
        data.pop(); // drop the trailer
        data.pop(); // drop the last blob-count field too
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_node_index_out_of_range() {
        let data = build(2.0, &[resistor_record(0.0, 0.0, 2.0, 1000.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_negative_node_index() {
        let data = build(2.0, &[resistor_record(0.0, 0.0, -1.0, 1000.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_non_integer_pin() {
        let data = build(2.0, &[resistor_record(0.0, 0.0, 1.5, 1000.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_unknown_kind_code_as_dedicated_error() {
        // 250: no kind (99 is the HD44780 since W4AVR-38).
        let mut dev = vec![250.0, 0.0, 2.0];
        dev.extend(simple_pin(0.0));
        dev.extend(simple_pin(1.0));
        dev.push(1.0);
        dev.push(1000.0);
        dev.push(0.0);
        let data = build(2.0, &[dev]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -2, "unknown-but-well-formed kind code is ERR_UNKNOWN_KIND");
    }

    /// FLOATSRC2 F8: `floating_source` (129) is the solver's own rewrite of a
    /// floating ideal source, so a program naming it is refused as `-2`.
    #[test]
    fn the_internal_floating_source_kind_is_refused() {
        let mut dev = vec![kinds::FLOATING_SOURCE as f64, 0.0, 3.0];
        for node in [0.0, 1.0, 1.0] {
            dev.extend(simple_pin(node));
        }
        dev.push(0.0);
        dev.push(0.0);
        let err = Program::parse(&build(2.0, &[dev])).unwrap_err();
        assert_eq!(err.code, -2);
        assert!(err.message.contains("internal"), "{}", err.message);
    }

    #[test]
    fn rejects_malformed_kind_code_as_malformed_not_unknown() {
        // A kind code that is not even a valid whole number is a structural
        // problem, not merely an unrecognized-but-legible one.
        let mut dev = vec![-1.0, 0.0, 2.0];
        dev.extend(simple_pin(0.0));
        dev.extend(simple_pin(1.0));
        dev.push(1.0);
        dev.push(1000.0);
        dev.push(0.0);
        let data = build(2.0, &[dev]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_wrong_pin_count_for_kind() {
        let mut dev = vec![kinds::RESISTOR as f64, 0.0, 3.0];
        dev.extend(simple_pin(0.0));
        dev.extend(simple_pin(1.0));
        dev.extend(simple_pin(2.0));
        dev.push(1.0);
        dev.push(1000.0);
        dev.push(0.0);
        let data = build(3.0, &[dev]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_wrong_param_count_for_kind() {
        let mut dev = vec![kinds::RESISTOR as f64, 0.0, 2.0];
        dev.extend(simple_pin(0.0));
        dev.extend(simple_pin(1.0));
        dev.push(2.0);
        dev.push(1000.0);
        dev.push(500.0);
        dev.push(0.0);
        let data = build(2.0, &[dev]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_wrong_blob_count_for_kind() {
        let mut rec = resistor_record(0.0, 0.0, 1.0, 1000.0);
        *rec.last_mut().unwrap() = 1.0; // blobCount = 1, but the shape says exactly 0
        rec.push(42.0);
        let data = build(2.0, &[rec]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_nan_param() {
        let data = build(2.0, &[resistor_record(0.0, 0.0, 1.0, f64::NAN)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_positive_infinity_param() {
        let data = build(2.0, &[source_record(0.0, 1.0, 0.0, f64::INFINITY)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_negative_infinity_param() {
        let data = build(2.0, &[resistor_record(0.0, 0.0, 1.0, f64::NEG_INFINITY)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_zero_resistor_r() {
        let data = build(2.0, &[resistor_record(0.0, 0.0, 1.0, 0.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_negative_resistor_r() {
        let data = build(2.0, &[resistor_record(0.0, 0.0, 1.0, -1000.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn accepts_a_tiny_positive_resistor_r() {
        let data = build(2.0, &[resistor_record(0.0, 0.0, 1.0, 1e-12)]);
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.devices[0].params, vec![1e-12]);
    }

    #[test]
    fn rejects_bad_trailer() {
        let mut data = build(2.0, &[]);
        *data.last_mut().unwrap() = 0.0;
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_trailing_data() {
        let mut data = build(2.0, &[]);
        data.push(0.0);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_device_count_that_the_remaining_data_could_not_possibly_back() {
        let mut data = build(2.0, &[]);
        let d_index = 3;
        data[d_index] = 1_000_000.0;
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_count_field_exceeding_remaining_data() {
        let data = build(2.0, &[vec![kinds::RESISTOR as f64, 0.0, 1000.0, 0.0, 1.0]]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn blob_round_trips_empty_for_both_w1a_kinds() {
        // Both current kinds are `BlobShape::Exact(0)` (core/README.md's
        // record-layout table), so a non-empty blob is a shape error
        // (`rejects_wrong_blob_count_for_kind` above), not something to read
        // and keep. The reader's `AtLeast` branch and its per-value
        // finiteness check are exercised once a kind with a non-empty blob
        // exists (W1c onward); nothing in W1a's kind set can reach it.
        let data = build(2.0, &[resistor_record(0.0, 0.0, 1.0, 1000.0)]);
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.devices[0].blob, Vec::<f64>::new());
    }

    // --- v2: options -----------------------------------------------------

    #[test]
    fn missing_options_take_their_defaults() {
        let data = build(2.0, &[]);
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.options, Options::default());
    }

    #[test]
    fn accepts_every_option_at_a_non_default_valid_value() {
        let data = build_full(
            2.0,
            &[(1.0, 1.0), (2.0, 1.0), (3.0, 1.0), (4.0, 1.0), (5.0, 30.0), (6.0, 0.0), (7.0, 2.5)],
            0.0,
            0.0,
            &[],
        );
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.options.integration, 1);
        assert!(p.options.no_solution_cache);
        assert!(p.options.no_rail_shortcut);
        assert!(p.options.force_stepped);
        assert_eq!(p.options.ambient_c, 30.0);
        assert_eq!(p.options.floating_model, 0);
        assert_eq!(p.options.start_time, 2.5);
    }

    #[test]
    fn avr_running_is_off_by_default_and_key_8_switches_it_on() {
        // AVRLEAD: the test seed that loads AVR boards past their start-up.
        assert!(!Program::parse(&build_full(2.0, &[], 0.0, 0.0, &[])).unwrap().options.avr_running);
        assert!(!Program::parse(&build_full(2.0, &[(8.0, 0.0)], 0.0, 0.0, &[])).unwrap().options.avr_running);
        assert!(Program::parse(&build_full(2.0, &[(8.0, 1.0)], 0.0, 0.0, &[])).unwrap().options.avr_running);
        for bad in [0.5, 2.0, -1.0, f64::NAN] {
            let err = Program::parse(&build_full(2.0, &[(8.0, bad)], 0.0, 0.0, &[])).unwrap_err();
            assert_eq!(err.code, -1, "AVR_RUNNING {bad} should be rejected");
        }
        let err = Program::parse(&build_full(2.0, &[(9.0, 1.0)], 0.0, 0.0, &[])).unwrap_err();
        assert!(err.message.contains("unknown option key 9"), "{}", err.message);
    }

    #[test]
    fn start_time_defaults_to_zero_and_accepts_zero_explicitly() {
        let data = build_full(2.0, &[(7.0, 0.0)], 0.0, 0.0, &[]);
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.options.start_time, 0.0);
    }

    #[test]
    fn rejects_negative_or_non_finite_start_time() {
        for bad in [-1e-9, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let data = build_full(2.0, &[(7.0, bad)], 0.0, 0.0, &[]);
            let err = Program::parse(&data).unwrap_err();
            assert_eq!(err.code, -1, "START_TIME {bad} should be rejected");
        }
    }

    #[test]
    fn options_may_appear_in_any_order() {
        let data = build_full(2.0, &[(5.0, -10.0), (1.0, 1.0)], 0.0, 0.0, &[]);
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.options.integration, 1);
        assert_eq!(p.options.ambient_c, -10.0);
    }

    #[test]
    fn rejects_unknown_option_key() {
        // 8 is AVR_RUNNING since AVRLEAD; 9 is the first unused key.
        for key in [0.0, 9.0, 100.0] {
            let data = build_full(2.0, &[(key, 0.0)], 0.0, 0.0, &[]);
            let err = Program::parse(&data).unwrap_err();
            assert_eq!(err.code, -1, "key {key} should be rejected");
        }
    }

    #[test]
    fn rejects_non_integer_option_key() {
        let data = build_full(2.0, &[(1.5, 0.0)], 0.0, 0.0, &[]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_duplicate_option_key() {
        let data = build_full(2.0, &[(2.0, 0.0), (2.0, 1.0)], 0.0, 0.0, &[]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_out_of_range_integration_value() {
        let data = build_full(2.0, &[(1.0, 2.0)], 0.0, 0.0, &[]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_out_of_range_exactness_switch_values() {
        for key in [2.0, 3.0, 4.0] {
            let data = build_full(2.0, &[(key, 0.5)], 0.0, 0.0, &[]);
            let err = Program::parse(&data).unwrap_err();
            assert_eq!(err.code, -1, "key {key} with value 0.5 should be rejected");
        }
    }

    #[test]
    fn rejects_non_finite_ambient_c() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let data = build_full(2.0, &[(5.0, bad)], 0.0, 0.0, &[]);
            let err = Program::parse(&data).unwrap_err();
            assert_eq!(err.code, -1);
        }
    }

    #[test]
    fn rejects_unsupported_floating_model() {
        let data = build_full(2.0, &[(6.0, 1.0)], 0.0, 0.0, &[]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    // --- v2: pin flags and hash states ------------------------------------

    #[test]
    fn rejects_unknown_pin_flag_bit() {
        let data = build(2.0, &[resistor_record_with_pins(0.0, pin_with(0.0, 4.0, 0.0, 0.0), simple_pin(1.0), 1000.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn accepts_both_pin_flag_bits_set() {
        let data = build(2.0, &[resistor_record_with_pins(0.0, pin_with(0.0, 3.0, 0.0, 0.0), simple_pin(1.0), 1000.0)]);
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.devices[0].pins[0].flags, 3);
    }

    #[test]
    fn rejects_negative_pin_flags() {
        let data = build(2.0, &[resistor_record_with_pins(0.0, pin_with(0.0, -1.0, 0.0, 0.0), simple_pin(1.0), 1000.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_negative_hash_state() {
        let data = build(2.0, &[resistor_record_with_pins(0.0, pin_with(0.0, 0.0, -1.0, 0.0), simple_pin(1.0), 1000.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_non_integer_hash_state() {
        let data = build(2.0, &[resistor_record_with_pins(0.0, pin_with(0.0, 0.0, 1.5, 0.0), simple_pin(1.0), 1000.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_hash_state_at_or_above_2_32() {
        let data = build(2.0, &[resistor_record_with_pins(0.0, pin_with(0.0, 0.0, HASH_STATE_BOUND, 0.0), simple_pin(1.0), 1000.0)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn accepts_hash_state_at_2_32_minus_1() {
        let max = HASH_STATE_BOUND - 1.0;
        let data = build(2.0, &[resistor_record_with_pins(0.0, pin_with(0.0, 0.0, max, 0.0), simple_pin(1.0), 1000.0)]);
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.devices[0].pins[0].open_hash, 4_294_967_295);
    }

    // --- v2: readout slot counts ------------------------------------------

    #[test]
    fn digital_and_channel_slot_counts_round_trip() {
        let data = build_full(2.0, &[], 4.0, 2.0, &[]);
        let p = Program::parse(&data).unwrap();
        assert_eq!(p.digital_slot_count, 4);
        assert_eq!(p.channel_slot_count, 2);
    }

    #[test]
    fn rejects_negative_digital_slot_count() {
        let data = build_full(2.0, &[], -1.0, 0.0, &[]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_non_integer_channel_slot_count() {
        let data = build_full(2.0, &[], 0.0, 1.5, &[]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    #[test]
    fn rejects_nan_slot_counts() {
        let data = build_full(2.0, &[], f64::NAN, 0.0, &[]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
        let data = build_full(2.0, &[], 0.0, f64::NAN, &[]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    // --- v2: truncation at every offset, NaN in every position ------------

    fn a_small_valid_program() -> Vec<f64> {
        build_full(3.0, &[(1.0, 1.0), (5.0, 30.0)], 1.0, 1.0, &[
            source_record(0.0, 1.0, 0.0, 10.0),
            resistor_record(1.0, 1.0, 2.0, 1000.0),
            resistor_record(2.0, 2.0, 0.0, 1000.0),
        ])
    }

    #[test]
    fn truncation_at_every_offset_is_rejected() {
        let good = a_small_valid_program();
        for i in 0..good.len() {
            let data = &good[..i];
            let err = Program::parse(data).unwrap_err();
            assert_eq!(err.code, -1, "truncating to {i} f64s did not fail as malformed");
        }
        // The untruncated buffer must still parse, or this test would be
        // vacuous (every prefix "failing" because the whole thing is bad).
        Program::parse(&good).expect("the untruncated program must be well-formed");
    }

    #[test]
    fn nan_in_every_position_is_rejected() {
        let good = a_small_valid_program();
        for i in 0..good.len() {
            let mut data = good.clone();
            data[i] = f64::NAN;
            let err = Program::parse(&data).unwrap_err();
            assert_eq!(err.code, -1, "position {i} set to NaN did not fail as malformed");
        }
    }

    // --- W1c: combinational IC records --------------------------------------

    /// A 74LS00 record: vcc, gnd, then 12 logic pins, 15 params, a blob of
    /// the slot base plus one flag per logic pin. `slot_base` and `flags`
    /// are what the tests below break.
    fn ls00_record(slot_base: f64, fam_flags: f64, pin_flag: f64) -> Vec<f64> {
        let mut rec = vec![kinds::IC_74LS00 as f64, 0.0, 14.0];
        rec.extend(simple_pin(1.0)); // vcc
        rec.extend(simple_pin(0.0)); // gnd
        for _ in 0..12 {
            rec.extend(simple_pin(2.0));
        }
        rec.push((kinds::ic_param::COUNT + 2) as f64); // 13 params and the R167 phase 2 `data` pair
        rec.extend([4.75, 5.25, fam_flags, 1.0, 0.8, 1.0, 2.0, 0.0, 0.0, 0.0, 5.0, 0.008, 20e-9, 9e-9, 10e-9]);
        rec.push(13.0);
        rec.push(slot_base);
        rec.extend([pin_flag; 12]);
        rec
    }

    #[test]
    fn accepts_an_ic_record_whose_slots_fit() {
        let p = Program::parse(&build_full(3.0, &[], 4.0, 0.0, &[ls00_record(0.0, 1.0, 1.0)])).unwrap();
        assert_eq!(p.devices[0].kind, kinds::IC_74LS00);
        assert_eq!(p.devices[0].blob.len(), 13);
    }

    #[test]
    fn rejects_an_ic_whose_slots_run_past_s() {
        let err = Program::parse(&build_full(3.0, &[], 4.0, 0.0, &[ls00_record(1.0, 1.0, 1.0)])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        assert!(err.message.contains("digital slots"), "{}", err.message);
    }

    #[test]
    fn rejects_a_fractional_ic_slot_base() {
        let err = Program::parse(&build_full(3.0, &[], 8.0, 0.0, &[ls00_record(0.5, 1.0, 1.0)])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
    }

    #[test]
    fn rejects_an_undefined_ic_pin_flag_bit() {
        let err = Program::parse(&build_full(3.0, &[], 4.0, 0.0, &[ls00_record(0.0, 1.0, 4.0)])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        assert!(err.message.contains("pin flags"), "{}", err.message);
    }

    #[test]
    fn rejects_an_out_of_range_family_code() {
        let err = Program::parse(&build_full(3.0, &[], 4.0, 0.0, &[ls00_record(0.0, 4.0, 1.0)])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        assert!(err.message.contains("famFlags"), "{}", err.message);
    }

    // --- W1d retrofit: the 157/245 delay tail (VERSION 3) -------------------

    /// A 74LS245 record: vcc, gnd, then 18 logic pins, `param_count` params
    /// (15 IC params plus whatever tail the caller supplies, or a wrong
    /// count outright, to exercise the shape check), a blob of the slot base
    /// plus one flag per logic pin.
    fn ls245_record(param_count: usize) -> Vec<f64> {
        let mut rec = vec![kinds::IC_74LS245 as f64, 0.0, 20.0];
        rec.extend(simple_pin(1.0)); // vcc
        rec.extend(simple_pin(0.0)); // gnd
        for _ in 0..18 {
            rec.extend(simple_pin(2.0));
        }
        rec.push(param_count as f64);
        let mut params = vec![4.75, 5.25, 1.0, 1.0, 0.8, 1.0, 2.0, 0.0, 0.0, 0.0, 5.0, 0.008, 20e-9];
        params.resize(param_count, 0.0); // pads with 0.0 (a valid tail value) or truncates
        rec.extend(params);
        rec.push(19.0);
        rec.push(0.0);
        rec.extend([1.0; 18]);
        rec
    }

    #[test]
    fn rejects_a_74ls245_record_with_the_pre_w1d_13_param_count() {
        // Before this retrofit a 245 carried the 13 plain IC params and
        // nothing else; VERSION 3's shape needs 13 + 2*2 = 17 (the oeEnable
        // and oeDisable pairs), so the old record shape is now malformed.
        let data = build(3.0, &[ls245_record(kinds::ic_param::COUNT)]);
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        assert!(err.message.contains("param"), "{}", err.message);
    }

    #[test]
    fn accepts_a_74ls245_record_with_its_delay_tail() {
        // 16 digital slots: the 245's own shape (every a/b pin is
        // output-capable, core/README.md's IC logic pins table).
        let p = Program::parse(&build_full(3.0, &[], 16.0, 0.0, &[ls245_record(kinds::ic_param::COUNT + 4)])).unwrap();
        assert_eq!(p.devices[0].kind, kinds::IC_74LS245);
        assert_eq!(p.devices[0].params.len(), 17);
    }

    // --- W1d: sequential and memory IC records ------------------------------

    /// A W1d IC record: vcc, gnd, `logic` pins on node 2, the 13 IC params
    /// (LS-TTL), a delay tail and `extra` params, then the blob.
    fn w1d_record(kind: u32, logic: usize, tail: &[f64], extra: &[f64], pin_flag: f64, words: &[f64]) -> Vec<f64> {
        let mut rec = vec![kind as f64, 0.0, (2 + logic) as f64];
        rec.extend(simple_pin(1.0));
        rec.extend(simple_pin(0.0));
        for _ in 0..logic {
            rec.extend(simple_pin(2.0));
        }
        let mut params = vec![4.75, 5.25, 1.0, 1.0, 0.8, 1.0, 2.0, 0.0, 0.0, 0.0, 5.0, 0.008, 20e-9];
        params.extend_from_slice(tail);
        params.extend_from_slice(extra);
        rec.push(params.len() as f64);
        rec.extend(params);
        rec.push((1 + logic + words.len()) as f64);
        rec.push(0.0);
        rec.extend(std::iter::repeat(pin_flag).take(logic));
        rec.extend_from_slice(words);
        rec
    }

    const LS161_TAIL: [f64; 8] = [13e-9, 18e-9, 20e-9, 20e-9, 20e-9, 18e-9, 9e-9, 9e-9];

    #[test]
    fn accepts_a_74ls161_record_with_its_delay_tail() {
        let rec = w1d_record(kinds::IC_74LS161, 14, &LS161_TAIL, &[], 1.0, &[]);
        let p = Program::parse(&build_full(3.0, &[], 5.0, 0.0, &[rec])).unwrap();
        assert_eq!(p.devices[0].params.len(), 21);
    }

    #[test]
    fn rejects_a_negative_delay_tail_value() {
        let mut tail = LS161_TAIL;
        tail[3] = -1e-9;
        let err = Program::parse(&build_full(3.0, &[], 5.0, 0.0, &[w1d_record(kinds::IC_74LS161, 14, &tail, &[], 1.0, &[])])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        assert!(err.message.contains("delay-tail"), "{}", err.message);
    }

    #[test]
    fn rejects_open_collector_on_a_register() {
        let err = Program::parse(&build_full(3.0, &[], 5.0, 0.0, &[w1d_record(kinds::IC_74LS161, 14, &LS161_TAIL, &[], 3.0, &[])])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        assert!(err.message.contains("OPEN_COLLECTOR"), "{}", err.message);
    }

    fn eeprom_tail() -> [f64; 10] {
        [150e-9, 150e-9, 150e-9, 150e-9, 50e-9, 50e-9, 70e-9, 70e-9, 50e-9, 50e-9]
    }

    #[test]
    fn accepts_a_28c16_image_and_rejects_a_word_out_of_range() {
        let mut words = vec![4_294_967_295.0; 512];
        let ok = w1d_record(kinds::IC_28C16, 22, &eeprom_tail(), &[10e-3, 0.0], 1.0, &words);
        assert!(Program::parse(&build_full(3.0, &[], 8.0, 0.0, &[ok])).is_ok());
        words[7] = 4_294_967_296.0;
        let bad = w1d_record(kinds::IC_28C16, 22, &eeprom_tail(), &[10e-3, 0.0], 1.0, &words);
        let err = Program::parse(&build_full(3.0, &[], 8.0, 0.0, &[bad])).unwrap_err();
        assert!(err.message.contains("ROM words"), "{}", err.message);
    }

    #[test]
    fn rejects_sdp_on_a_28c16() {
        let rec = w1d_record(kinds::IC_28C16, 22, &eeprom_tail(), &[10e-3, 1.0], 1.0, &vec![0.0; 512]);
        let err = Program::parse(&build_full(3.0, &[], 8.0, 0.0, &[rec])).unwrap_err();
        assert!(err.message.contains("28c16"), "{}", err.message);
    }

    // --- the 74ls189's optional preload (coordinator ruling 2026-11-13) -------

    /// A 74ls189 record whose blob carries `preload` after the pin flags.
    fn ram_record(preload: &[f64]) -> Vec<f64> {
        w1d_record(kinds::IC_74LS189, 14, &eeprom_tail(), &[], 1.0, preload)
    }

    #[test]
    fn a_74ls189_record_carries_no_preload_or_sixteen_nibbles() {
        // No preload: the blob every program before the field carried, 1 +
        // 14 values, so an older program still loads (R100's rule).
        let p = Program::parse(&build_full(3.0, &[], 4.0, 0.0, &[ram_record(&[])])).expect("no preload");
        assert_eq!(p.devices[0].blob.len(), 15);
        // A preload: sixteen more values, address 0 first, each a nibble.
        let nibbles: Vec<f64> = (0..16).map(|k| k as f64).collect();
        let p = Program::parse(&build_full(3.0, &[], 4.0, 0.0, &[ram_record(&nibbles)])).expect("sixteen nibbles");
        assert_eq!(p.devices[0].blob[15..].to_vec(), nibbles);
    }

    #[test]
    fn a_74ls189_preload_of_any_other_length_is_malformed() {
        // 1, 15 and 17 values are neither "none" nor "one per address".
        for n in [1usize, 15, 17] {
            let err = Program::parse(&build_full(3.0, &[], 4.0, 0.0, &[ram_record(&vec![0.0; n])])).unwrap_err();
            assert_eq!(err.code, -1, "{n} preload value(s): {}", err.message);
            assert!(err.message.contains("blob"), "{n} preload value(s): {}", err.message);
        }
    }

    #[test]
    fn a_74ls189_preload_value_that_is_not_a_nibble_is_malformed() {
        // 16 is one past the largest 4-bit word; 1.5 and -1 are not words.
        for bad in [16.0, 1.5, -1.0] {
            let mut nibbles = vec![0.0; 16];
            nibbles[9] = bad;
            let err = Program::parse(&build_full(3.0, &[], 4.0, 0.0, &[ram_record(&nibbles)])).unwrap_err();
            assert_eq!(err.code, -1, "{bad}: {}", err.message);
            assert!(err.message.contains("preload"), "{bad}: {}", err.message);
        }
    }

    // --- W1e: LEDs, displays and the NE555 ------------------------------------

    /// A record of `kind` with `pins` pins on nodes 1, 0, 1, 0, ..., the given
    /// params and blob.
    fn record(kind: u32, pins: usize, params: &[f64], blob: &[f64]) -> Vec<f64> {
        let mut rec = vec![kind as f64, 0.0, pins as f64];
        for i in 0..pins {
            rec.extend(simple_pin(((i + 1) % 2) as f64));
        }
        rec.push(params.len() as f64);
        rec.extend_from_slice(params);
        rec.push(blob.len() as f64);
        rec.extend_from_slice(blob);
        rec
    }

    /// `[vf, n, iRated, isSet, is, burnt]`.
    fn led_record(n: f64, is_set: f64, is: f64, burnt: f64) -> Vec<f64> {
        record(kinds::LED, 2, &[1.8, n, 0.02, is_set, is, burnt, 1.6], &[])
    }

    fn rgb_led_record(channel_base: f64) -> Vec<f64> {
        record(kinds::RGB_LED, 4, &[1.8, 2.0, 3.0, 0.02, 0.03, 0.0, 1.6, 5.8, 10.0], &[channel_base])
    }

    /// The 13 IC params as the compiler resolves them for a catalog 555, the
    /// forced zeros included; `blob_flag` fills the six pin flags.
    fn ne555_record(params: [f64; 13], blob_flag: f64) -> Vec<f64> {
        let mut blob = vec![0.0];
        blob.extend([blob_flag; 6]);
        record(kinds::NE555, 8, &params, &blob)
    }

    const NE555_PARAMS: [f64; 13] = [4.5, 16.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0];

    #[test]
    fn accepts_a_record_of_each_w1e_kind() {
        let data = build_full(2.0, &[], 1.0, 3.0 + 2.0 + 8.0 + 8.0, &[
            led_record(2.0, 0.0, 0.0, 0.0),
            led_record(1.5, 1.0, 1e-18, 1.0),
            rgb_led_record(0.0),
            record(kinds::BICOLOR_LED, 3, &[1.8, 2.0, 0.02, 0.02, 1.0, 1.6, 5.8], &[3.0]),
            record(kinds::SEG7_CC, 10, &[2.0, 0.02, 19.0], &[5.0]),
            record(kinds::SEG7_CA, 10, &[2.0, 0.02, 19.0], &[13.0]),
            ne555_record(NE555_PARAMS, 0.0),
        ]);
        let p = Program::parse(&data).unwrap();
        let kinds_read: Vec<u32> = p.devices.iter().map(|d| d.kind).collect();
        assert_eq!(kinds_read, vec![kinds::LED, kinds::LED, kinds::RGB_LED, kinds::BICOLOR_LED, kinds::SEG7_CC, kinds::SEG7_CA, kinds::NE555]);
    }

    #[test]
    fn rejects_a_channel_base_out_of_range() {
        let ok = build_full(2.0, &[], 0.0, 4.0, &[rgb_led_record(1.0)]);
        assert!(Program::parse(&ok).is_ok(), "slots 1..4 fit C = 4");
        for base in [2.0, 0.5, -1.0] {
            let err = Program::parse(&build_full(2.0, &[], 0.0, 4.0, &[rgb_led_record(base)])).unwrap_err();
            assert_eq!(err.code, -1, "base {base}: {}", err.message);
            assert!(err.message.contains("channel slots"), "{}", err.message);
        }
    }

    #[test]
    fn rejects_two_devices_whose_digital_slot_ranges_overlap() {
        // A 74ls00 owns 4 digital slots. Bases 0 and 4 tile S = 8; base 2
        // reaches into the first one's 0..4. The readout publishes only
        // changed slots, which is exact only if a slot has one writer.
        let two = |second: f64| build_full(3.0, &[], 8.0, 0.0, &[ls00_record(0.0, 1.0, 1.0), ls00_record(second, 1.0, 1.0)]);
        assert!(Program::parse(&two(4.0)).is_ok(), "0..4 and 4..8 are disjoint");
        for second in [2.0, 0.0, 3.0] {
            let err = Program::parse(&two(second)).unwrap_err();
            assert_eq!(err.code, -1, "second base {second}: {}", err.message);
            assert!(err.message.contains("digital slots") && err.message.contains("overlap"), "{}", err.message);
            assert!(err.message.contains("device[1]") && err.message.contains("device[0]"), "names both devices: {}", err.message);
        }
        // Declaration order is not the slot order: the overlap is found either way round.
        let err = Program::parse(&build_full(3.0, &[], 8.0, 0.0, &[ls00_record(4.0, 1.0, 1.0), ls00_record(2.0, 1.0, 1.0)])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
    }

    #[test]
    fn rejects_two_devices_whose_channel_slot_ranges_overlap() {
        // An rgb_led owns 3 channel slots.
        let two = |second: f64| build_full(2.0, &[], 0.0, 6.0, &[rgb_led_record(0.0), rgb_led_record(second)]);
        assert!(Program::parse(&two(3.0)).is_ok(), "0..3 and 3..6 are disjoint");
        for second in [2.0, 0.0, 1.0] {
            let err = Program::parse(&two(second)).unwrap_err();
            assert_eq!(err.code, -1, "second base {second}: {}", err.message);
            assert!(err.message.contains("channel slots") && err.message.contains("overlap"), "{}", err.message);
        }
    }

    #[test]
    fn a_digital_range_and_a_channel_range_may_share_index_numbers() {
        // Digital slot 0 and channel slot 0 are different arrays.
        let data = build_full(3.0, &[], 4.0, 3.0, &[ls00_record(0.0, 1.0, 1.0), rgb_led_record(0.0)]);
        assert!(Program::parse(&data).is_ok());
    }

    #[test]
    fn a_channel_base_is_checked_against_c_not_s() {
        let err = Program::parse(&build_full(2.0, &[], 3.0, 0.0, &[rgb_led_record(0.0)])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        assert!(err.message.contains("C = 0"), "{}", err.message);
    }

    #[test]
    fn rejects_a_led_with_n_zero_or_negative() {
        for n in [0.0, -2.0] {
            let err = Program::parse(&build(2.0, &[led_record(n, 0.0, 0.0, 0.0)])).unwrap_err();
            assert_eq!(err.code, -1, "n {n}: {}", err.message);
            assert!(err.message.contains("n must be > 0"), "{}", err.message);
        }
    }

    #[test]
    fn rejects_a_led_is_set_outside_0_1_and_a_stray_is() {
        let err = Program::parse(&build(2.0, &[led_record(2.0, 2.0, 0.0, 0.0)])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        assert!(err.message.contains("isSet"), "{}", err.message);
        let err = Program::parse(&build(2.0, &[led_record(2.0, 0.0, 1e-18, 0.0)])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        assert!(err.message.contains("is must be 0"), "{}", err.message);
    }

    #[test]
    fn rejects_burnt_outside_0_1() {
        let err = Program::parse(&build(2.0, &[led_record(2.0, 0.0, 0.0, 0.5)])).unwrap_err();
        assert_eq!(err.code, -1, "{}", err.message);
        let bicolor = record(kinds::BICOLOR_LED, 3, &[1.8, 2.0, 0.02, 0.02, 2.0, 1.6, 5.8], &[0.0]);
        let err = Program::parse(&build_full(2.0, &[], 0.0, 2.0, &[bicolor])).unwrap_err();
        assert!(err.message.contains("burnt"), "{}", err.message);
    }

    #[test]
    fn rejects_a_negative_series_resistance_on_every_led_kind() {
        let led = record(kinds::LED, 2, &[1.8, 2.0, 0.02, 0.0, 0.0, 0.0, -1.0], &[]);
        let rgb = record(kinds::RGB_LED, 4, &[1.8, 2.0, 3.0, 0.02, 0.03, 0.0, 1.6, 5.8, -10.0], &[0.0]);
        let bicolor = record(kinds::BICOLOR_LED, 3, &[1.8, 2.0, 0.02, 0.02, 0.0, -1.6, 5.8], &[0.0]);
        let seg7 = record(kinds::SEG7_CC, 10, &[2.0, 0.02, -19.0], &[0.0]);
        for (rec, channels) in [(led, 0.0), (rgb, 3.0), (bicolor, 2.0), (seg7, 8.0)] {
            let err = Program::parse(&build_full(2.0, &[], 0.0, channels, &[rec])).unwrap_err();
            assert!(err.message.contains("series resistance"), "{}", err.message);
        }
    }

    #[test]
    fn rejects_an_ne555_with_a_forced_zero_set_or_a_pin_flag() {
        for (i, name) in [(7, "schmitt"), (8, "vtPlus"), (9, "vtMinus"), (11, "ioMax"), (12, "delay")] {
            let mut params = NE555_PARAMS;
            params[i] = if i == 7 { 1.0 } else { 0.2 };
            let err = Program::parse(&build_full(2.0, &[], 1.0, 0.0, &[ne555_record(params, 0.0)])).unwrap_err();
            assert_eq!(err.code, -1, "{name}: {}", err.message);
            assert!(err.message.contains(name), "{}", err.message);
        }
        let err = Program::parse(&build_full(2.0, &[], 1.0, 0.0, &[ne555_record(NE555_PARAMS, 1.0)])).unwrap_err();
        assert!(err.message.contains("pin flags must be 0"), "{}", err.message);
    }

    // ---- W1g: codes 10, 13, 90 and 91 ------------------------------------------

    fn rating_record(device: f64, p_max: f64, r_power: f64) -> Vec<f64> {
        record(kinds::RATING, 0, &[device, p_max, r_power], &[])
    }

    fn thermal_record(device: f64, params: [f64; 5]) -> Vec<f64> {
        let mut all = vec![device];
        all.extend(params);
        record(kinds::THERMAL, 0, &all, &[])
    }

    fn led_plain() -> Vec<f64> {
        record(kinds::LED, 2, &[1.8, 2.0, 0.02, 0.0, 0.0, 0.0, 1.6], &[])
    }

    fn parse_err(devices: &[Vec<f64>], needle: &str) {
        let err = Program::parse(&build(2.0, devices)).unwrap_err();
        assert_eq!(err.code, -1, "{needle}: {}", err.message);
        assert!(err.message.contains(needle), "{needle}: {}", err.message);
    }

    #[test]
    fn fuse_and_ptc_records_parse_with_their_floors() {
        let p = Program::parse(&build(2.0, &[record(kinds::FUSE, 2, &[0.1, 0.5], &[]), record(kinds::PTC_FUSE, 2, &[0.5, 0.5], &[])])).unwrap();
        assert_eq!(p.devices[0].kind, kinds::FUSE);
        assert_eq!(p.devices[1].kind, kinds::PTC_FUSE);
        Program::parse(&build(2.0, &[record(kinds::FUSE, 2, &[0.001, -1.0], &[])])).expect("iRating <= 0 is no limit");
        Program::parse(&build(2.0, &[record(kinds::PTC_FUSE, 2, &[0.001, 1e-6], &[])])).expect("both floors");
        parse_err(&[record(kinds::FUSE, 2, &[0.0009, 1.0], &[])], "rNormal");
        parse_err(&[record(kinds::PTC_FUSE, 2, &[0.0009, 0.5], &[])], "rNormal");
        parse_err(&[record(kinds::PTC_FUSE, 2, &[0.5, 0.9e-6], &[])], "iHold");
        parse_err(&[record(kinds::FUSE, 1, &[0.1, 0.5], &[])], "pin");
        parse_err(&[record(kinds::PTC_FUSE, 2, &[0.5], &[])], "param");
    }

    #[test]
    fn rating_and_thermal_records_follow_the_components_in_device_order() {
        let r = resistor_record(0.0, 0.0, 1.0, 50.0);
        let thermal_ok = [340.0, 8.0, 0.0, 0.0, 0.0];
        let p = Program::parse(&build(2.0, &[r.clone(), led_plain(), rating_record(0.0, 0.25, 50.0), thermal_record(0.0, thermal_ok), thermal_record(1.0, [560.0, 2.0, 0.0, 0.0, 0.0])])).unwrap();
        assert_eq!(p.devices.iter().map(|d| d.kind).collect::<Vec<_>>(), [kinds::RESISTOR, kinds::LED, kinds::RATING, kinds::THERMAL, kinds::THERMAL]);
        // A program without any rating record predates W1g's records.
        Program::parse(&build(2.0, &[r.clone(), led_plain()])).expect("no rating at all");
        // Order: after every component, ascending device, 90 before 91.
        parse_err(&[r.clone(), rating_record(0.0, 0.25, 50.0), led_plain()], "after the first rating or thermal record");
        parse_err(&[r.clone(), r.clone(), rating_record(1.0, 0.25, 50.0), rating_record(0.0, 0.25, 50.0)], "ascending device");
        parse_err(&[r.clone(), thermal_record(0.0, thermal_ok), rating_record(0.0, 0.25, 50.0)], "ascending device");
        parse_err(&[r.clone(), rating_record(0.0, 0.25, 50.0), rating_record(0.0, 0.25, 50.0)], "at most one");
        // References: an earlier component of the right kind.
        parse_err(&[r.clone(), rating_record(1.0, 0.25, 50.0)], "not an earlier component record");
        parse_err(&[led_plain(), rating_record(0.0, 0.25, 50.0)], "takes no rating record");
        parse_err(&[record(kinds::CAPACITOR, 2, &[1e-6, 0.0, 0.0], &[]), thermal_record(0.0, thermal_ok)], "takes no thermal record");
        parse_err(&[r.clone(), rating_record(0.5, 0.25, 50.0)], "record index");
        // Exactly one rating per resistor once any is present.
        parse_err(&[r.clone(), r.clone(), rating_record(0.0, 0.25, 50.0)], "no rating record");
    }

    #[test]
    fn a_thermal_record_checks_its_values() {
        let r = resistor_record(0.0, 0.0, 1.0, 50.0);
        let with = |params: [f64; 5]| [r.clone(), rating_record(0.0, 0.0, 50.0), thermal_record(0.0, params)];
        Program::parse(&build(2.0, &with([340.0, 8.0, 1.0, 150.0, 130.0]))).expect("a shutdown profile");
        parse_err(&with([0.0, 8.0, 0.0, 0.0, 0.0]), "rThetaJA");
        parse_err(&with([340.0, 0.0, 0.0, 0.0, 0.0]), "tauS");
        parse_err(&with([340.0, 8.0, 0.5, 0.0, 0.0]), "hasShutdown");
        parse_err(&with([340.0, 8.0, 0.0, 150.0, 0.0]), "without a shutdown");
        parse_err(&with([340.0, 8.0, 1.0, 130.0, 150.0]), "below tripC");
    }

    #[test]
    fn a_thermal_record_on_a_thermistor_is_malformed() {
        // P0-MAG (W1h H4c): how a thermistor's own model and a catalog thermal
        // record coexist: they never do. Its body temperature is its own lag
        // (R56 5, a stepped state); a code 91 record (W1g's package one-pole,
        // the slow entry R132's gate reads) targets a resistor or an LED only,
        // and the compiler declines a catalog thermal profile on any kind
        // outside CORE_THERMAL_KINDS (compile/thermal.ts).
        let thermistor = record(kinds::THERMISTOR, 2, &[10000.0, 3950.0, 0.007, 15.0, 25.0], &[]);
        parse_err(&[thermistor, thermal_record(0.0, [340.0, 8.0, 0.0, 0.0, 0.0])], "takes no thermal record");
    }

    // --- W2c: program v4's CARRY block (ruling R100 (a)) ------------------

    /// A v4 program: `build`'s v3 one with the version bumped and the carry
    /// block before the trailer.
    fn build_v4(node_count: f64, devices: &[Vec<f64>], carry: &[f64]) -> Vec<f64> {
        let mut out = build(node_count, devices);
        out[1] = VERSION;
        out.pop();
        out.push(carry.len() as f64);
        out.extend_from_slice(carry);
        out.push(MAGIC);
        out
    }

    fn capacitor_record(component_index: f64, a: f64, b: f64, c: f64) -> Vec<f64> {
        let mut out = vec![kinds::CAPACITOR as f64, component_index, 2.0];
        out.extend(simple_pin(a));
        out.extend(simple_pin(b));
        out.extend([3.0, c, 0.0, 0.0, 0.0]);
        out
    }

    fn rc() -> Vec<Vec<f64>> {
        vec![source_record(0.0, 1.0, 0.0, 5.0), resistor_record(1.0, 1.0, 2.0, 1000.0), capacitor_record(2.0, 2.0, 0.0, 1e-6)]
    }

    #[test]
    fn a_v3_program_still_loads_with_nothing_carried() {
        let data = build(3.0, &rc());
        assert_eq!(data[1], VERSION_3);
        let p = Program::parse(&data).expect("v3 loads (R100 (a))");
        assert_eq!(p.devices.len(), 3);
        assert!(p.carry.is_empty());
    }

    #[test]
    fn a_v4_program_holds_its_carry_block() {
        let p = Program::parse(&build_v4(3.0, &rc(), &[])).expect("an empty block");
        assert!(p.carry.is_empty());
        let block = [2.0, 1.0, 1.0, 1.0, 12.0];
        let p = Program::parse(&build_v4(3.0, &rc(), &block)).expect("a capacitor's voltage");
        assert_eq!(p.carry, block.to_vec());
        // A version of a known family this core does not know reads as
        // none, and a longer record's tail is a later layout's.
        let p = Program::parse(&build_v4(3.0, &rc(), &[2.0, 1.0, 7.0, 1.0, 7.0, 2.0, 1.0, 1.0, 2.0, 12.0, 0.0])).expect("v7, and a long record");
        assert_eq!(p.carry.len(), 11);
        // A record type (family) it does not know is refused (ruling R164,
        // N4): a later core's state is never dropped silently.
        let err = Program::parse(&build_v4(3.0, &rc(), &[0.0, 99.0, 1.0, 2.0, 1.0, 2.0])).unwrap_err();
        assert!(err.message.contains("refused"), "{}", err.message);
    }

    #[test]
    fn a_malformed_carry_block_is_a_malformed_program() {
        let bad = |carry: &[f64], what: &str| {
            let err = Program::parse(&build_v4(3.0, &rc(), carry)).unwrap_err();
            assert_eq!(err.code, -1, "{what}");
            assert!(err.message.contains("carry"), "{what}: {}", err.message);
        };
        bad(&[2.0, 1.0, 1.0], "a cut header");
        bad(&[2.0, 1.0, 1.0, 2.0, 12.0], "a record past the end");
        bad(&[3.0, 1.0, 1.0, 1.0, 12.0], "a device out of range");
        bad(&[1.0, 1.0, 1.0, 1.0, 12.0], "a capacitor's voltage on a resistor");
        bad(&[2.0, 1.0, 1.0, 0.0], "a capacitor record with no value");
        bad(&[2.0, 1.0, 1.0, 1.0, f64::NAN], "a capacitor's voltage not finite");
        bad(&[2.0, 1.0, 1.0, 1.0, 12.0, 2.0, 1.0, 1.0, 1.0, 11.0], "a capacitor carried twice");
        bad(&[2.0, 1.5, 1.0, 1.0, 12.0], "a fractional family");
        // The length runs into the trailer.
        let mut data = build_v4(3.0, &rc(), &[]);
        let at = data.len() - 2;
        data[at] = 1.0;
        let err = Program::parse(&data).unwrap_err();
        assert_eq!(err.code, -1);
    }

    // --- W1h: the record shapes (H0 seam) -------------------------------------
    //
    // Every new shape through the reader: what it accepts, that each wrong
    // count and each bad value is refused as `-1` by the rule it breaks, and
    // that a hand-built reserved-but-shaped record parses. None of these kinds
    // stamps anything yet (the item stubs), so this is the reader's half of the
    // contract only.

    /// A well-formed record of each W1h non-IC kind: `(kind, pins, params, blob)`.
    fn w1h_records() -> Vec<(u32, usize, Vec<f64>, Vec<f64>)> {
        use kinds::*;
        vec![
            (POTENTIOMETER, 3, vec![5000.0, 5000.0, 0.2], vec![]),
            (TRIMMER, 3, vec![1.0, 9999.0, 0.0], vec![]),
            (LDR, 2, vec![15000.0], vec![]),
            (THERMISTOR, 2, vec![10000.0, 3950.0, 0.007, 15.0, 25.0], vec![]),
            (INDUCTOR, 2, vec![1e-3, 5.0, 1e5], vec![]),
            (RESISTOR_ARRAY, 8, vec![10000.0, 0.0625], vec![0.0]),
            (COUPLED_INDUCTOR, 4, vec![1e-3, 1e-3, 0.98, 5.0, 5.0], vec![]),
            (PUSH_DPDT, 6, vec![0.0], vec![]),
            (SIGNAL_GEN, 2, vec![1.0, 2.5, 2.5, 1000.0, 0.0, 0.5, 0.0, 1e-6, 1e-6, 5e-4, 1.0, 1.0, 50.0], vec![0.0]),
            (CURRENT_SOURCE, 2, vec![1e-3, 0.0], vec![]),
        ]
    }

    #[test]
    fn accepts_a_record_of_each_w1h_non_ic_kind() {
        let devices: Vec<Vec<f64>> = w1h_records().into_iter().map(|(k, pins, params, blob)| record(k, pins, &params, &blob)).collect();
        let p = Program::parse(&build_full(2.0, &[], 0.0, 4.0, &devices)).unwrap();
        let read: Vec<u32> = p.devices.iter().map(|d| d.kind).collect();
        assert_eq!(read, w1h_records().iter().map(|r| r.0).collect::<Vec<_>>());
    }

    #[test]
    fn a_w1h_record_refuses_a_wrong_pin_param_or_blob_count() {
        for (kind, pins, params, blob) in w1h_records() {
            let name = kinds::shape(kind).unwrap().name;
            let bad = |what: &str, rec: Vec<f64>| {
                let err = Program::parse(&build_full(2.0, &[], 0.0, 4.0, &[rec])).unwrap_err();
                assert_eq!(err.code, -1, "{name}: {what}: {}", err.message);
                assert!(err.message.contains(name), "{name}: {what}: {}", err.message);
            };
            bad("one pin too few", record(kind, pins - 1, &params, &blob));
            bad("one pin too many", record(kind, pins + 1, &params, &blob));
            bad("one param too few", record(kind, pins, &params[..params.len() - 1], &blob));
            let mut long = params.clone();
            long.push(1.0);
            bad("one param too many", record(kind, pins, &long, &blob));
            if kind != kinds::SIGNAL_GEN && kind != kinds::RESISTOR_ARRAY {
                bad("a stray blob value", record(kind, pins, &params, &[0.0]));
            }
        }
    }

    #[test]
    fn a_w1h_record_refuses_each_bad_value() {
        use kinds::*;
        let with = |kind: u32, edit: &dyn Fn(&mut Vec<f64>)| {
            let (_, pins, mut params, blob) = w1h_records().into_iter().find(|r| r.0 == kind).unwrap();
            edit(&mut params);
            record(kind, pins, &params, &blob)
        };
        let refuse = |rec: Vec<f64>, needle: &str| {
            let err = Program::parse(&build_full(2.0, &[], 0.0, 4.0, &[rec])).unwrap_err();
            assert_eq!(err.code, -1, "{needle}: {}", err.message);
            assert!(err.message.contains(needle), "{needle}: {}", err.message);
        };
        refuse(with(POTENTIOMETER, &|p| p[pot_param::R_CW] = 0.0), "rCw");
        refuse(with(TRIMMER, &|p| p[pot_param::R_CCW] = -1.0), "rCcw");
        refuse(with(POTENTIOMETER, &|p| p[pot_param::P_MAX] = -0.1), "pMax");
        refuse(with(RESISTOR_ARRAY, &|p| p[array_param::R] = 0.0), "R");
        refuse(with(RESISTOR_ARRAY, &|p| p[array_param::P_MAX] = -1.0), "pMax");
        refuse(with(LDR, &|p| p[ldr_param::R] = 0.0), "ldr R");
        refuse(with(THERMISTOR, &|p| p[thermistor_param::R_NOMINAL] = 0.0), "rNominal");
        refuse(with(THERMISTOR, &|p| p[thermistor_param::TAU] = 0.0), "thermalTau");
        refuse(with(THERMISTOR, &|p| p[thermistor_param::DISSIPATION] = -1.0), "dissipationFactor");
        refuse(with(INDUCTOR, &|p| p[inductor_param::L] = 0.0), "inductor L");
        refuse(with(INDUCTOR, &|p| p[inductor_param::DCR] = -1.0), "dcr");
        refuse(with(INDUCTOR, &|p| p[inductor_param::CORE_LOSS] = -1.0), "coreLossResistance");
        refuse(with(COUPLED_INDUCTOR, &|p| p[coupled_param::L2] = 0.0), "l1 and l2");
        refuse(with(COUPLED_INDUCTOR, &|p| p[coupled_param::K] = 1.0), "k must");
        refuse(with(COUPLED_INDUCTOR, &|p| p[coupled_param::K] = -0.1), "k must");
        refuse(with(COUPLED_INDUCTOR, &|p| p[coupled_param::DCR2] = -1.0), "dcr1 and dcr2");
        refuse(with(PUSH_DPDT, &|p| p[dpdt_param::POSITION] = 2.0), "switch state");
        refuse(with(CURRENT_SOURCE, &|p| p[current_source_param::R_PARALLEL] = -1.0), "rParallel");
        for (index, needle, bad) in [
            (signal_gen_param::WAVEFORM, "waveform", 8.0),
            (signal_gen_param::WAVEFORM, "waveform", 0.5),
            (signal_gen_param::AMPLITUDE, "amplitude", -1.0),
            (signal_gen_param::FREQUENCY, "frequency", 0.0),
            (signal_gen_param::DUTY, "duty", 0.0),
            (signal_gen_param::DUTY, "duty", 1.0),
            (signal_gen_param::DELAY, "delay", -1.0),
            (signal_gen_param::TR, "tr", 0.0),
            (signal_gen_param::TF, "tf", 0.0),
            (signal_gen_param::PW, "pw", 0.0),
            (signal_gen_param::SEED, "seed", 1.5),
            (signal_gen_param::ENABLED, "enabled", 2.0),
        ] {
            refuse(with(SIGNAL_GEN, &|p| p[index] = bad), needle);
        }
        // A negative or non-zero rSource is legal: <= 0 is the ideal form, > 0 the Norton one.
        Program::parse(&build_full(2.0, &[], 0.0, 0.0, &[with(SIGNAL_GEN, &|p| p[signal_gen_param::R_SOURCE] = -1.0)])).expect("ideal form");
        // current may be any finite value, either sign.
        Program::parse(&build_full(2.0, &[], 0.0, 0.0, &[with(CURRENT_SOURCE, &|p| p[current_source_param::CURRENT] = -2.5)])).expect("negative current");
    }

    #[test]
    fn a_signal_gen_blob_is_the_pwl_table_and_only_for_the_pwl_shape() {
        use kinds::signal_gen_param::*;
        let gen = |shape: f64, blob: &[f64]| {
            let mut params = vec![shape, 2.5, 2.5, 1000.0, 0.0, 0.5, 0.0, 1e-6, 1e-6, 5e-4, 1.0, 1.0, 50.0];
            params[WAVEFORM] = shape;
            record(kinds::SIGNAL_GEN, 2, &params, blob)
        };
        let ok = |rec: Vec<f64>| Program::parse(&build(2.0, &[rec])).map(|_| ());
        ok(gen(SHAPE_PWL as f64, &[0.0])).expect("an empty table is a pwl shape (classic returns offset)");
        ok(gen(SHAPE_PWL as f64, &[2.0, 0.0, 1.0, 1e-3, 5.0])).expect("two points");
        ok(gen(SHAPE_PWL as f64, &[2.0, 1e-3, 1.0, 1e-3, 5.0])).expect("equal times are a vertical step");
        let mut full = vec![PWL_MAX_POINTS as f64];
        full.extend((0..PWL_MAX_POINTS).flat_map(|i| [i as f64 * 1e-3, 1.0]));
        ok(gen(SHAPE_PWL as f64, &full)).expect("64 points, classic's cap");
        let refuse = |rec: Vec<f64>, needle: &str| {
            let err = ok(rec).unwrap_err();
            assert_eq!(err.code, -1, "{needle}: {}", err.message);
            assert!(err.message.contains(needle), "{needle}: {}", err.message);
        };
        refuse(gen(SHAPE_PWL as f64, &[2.0, 0.0, 1.0]), "1 + 2 * 2");
        refuse(gen(SHAPE_PWL as f64, &[1.5, 0.0, 1.0]), "point count");
        refuse(gen(SHAPE_PWL as f64, &[-1.0]), "point count");
        refuse(gen(SHAPE_PWL as f64, &[2.0, 1e-3, 1.0, 0.0, 5.0]), "non-decreasing");
        let mut over = vec![65.0];
        over.extend((0..65).flat_map(|i| [i as f64 * 1e-3, 1.0]));
        refuse(gen(SHAPE_PWL as f64, &over), "point count");
        refuse(gen(SHAPE_SINE as f64, &[1.0, 0.0, 1.0]), "only for the pwl shape");
        let err = Program::parse(&build(2.0, &[gen(SHAPE_PWL as f64, &[])])).unwrap_err();
        assert_eq!(err.code, -1, "an empty blob has no point count: at least one value");
    }

    /// The 13 IC params of a catalog HC-CMOS part, then `tail` and the optional Schmitt override.
    fn w1h_ic_params(tail: usize, schmitt: Option<(f64, f64)>) -> Vec<f64> {
        let mut params = vec![2.0, 6.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0, 0.025, 20e-9];
        if let Some((plus, minus)) = schmitt {
            params[kinds::ic_param::SCHMITT] = 1.0;
            params[kinds::ic_param::VT_PLUS] = plus;
            params[kinds::ic_param::VT_MINUS] = minus;
        }
        params.extend(std::iter::repeat(30e-9).take(2 * tail));
        params
    }

    fn w1h_ic(kind: u32, slot_base: f64, params: &[f64], pin_flag: f64) -> Vec<f64> {
        let mut blob = vec![slot_base];
        blob.extend([pin_flag; 14]);
        record(kind, 16, params, &blob)
    }

    /// `(kind, name, delay pairs, digital slots)` of the five W1h logic ICs.
    const W1H_ICS: [(u32, &str, usize, usize); 5] = [
        (kinds::IC_CD4511, "cd4511", 3, 7),
        (kinds::IC_74HC595, "74hc595", 5, 9),
        (kinds::IC_74HC165, "74hc165", 3, 2),
        (kinds::IC_CD4017, "cd4017", 3, 12),
        (kinds::IC_CD4060, "cd4060", 3, 13),
    ];

    #[test]
    fn accepts_each_w1h_logic_ic_and_claims_its_slots() {
        let total: usize = W1H_ICS.iter().map(|i| i.3).sum();
        let mut base = 0.0;
        let mut devices = Vec::new();
        for (kind, _, pairs, slots) in W1H_ICS {
            let schmitt = (kind == kinds::IC_CD4060).then_some((2.75, 2.25));
            devices.push(w1h_ic(kind, base, &w1h_ic_params(pairs, schmitt), 1.0));
            base += slots as f64;
        }
        let p = Program::parse(&build_full(2.0, &[], total as f64, 0.0, &devices)).unwrap();
        assert_eq!(p.devices.iter().map(|d| d.kind).collect::<Vec<_>>(), W1H_ICS.iter().map(|i| i.0).collect::<Vec<_>>());
        // One slot short of the claim is refused, for every kind.
        for (i, (kind, name, pairs, slots)) in W1H_ICS.iter().enumerate() {
            let schmitt = (*kind == kinds::IC_CD4060).then_some((2.75, 2.25));
            let rec = w1h_ic(*kind, 0.0, &w1h_ic_params(*pairs, schmitt), 0.0);
            Program::parse(&build_full(2.0, &[], *slots as f64, 0.0, &[rec.clone()])).unwrap_or_else(|e| panic!("{name} ({i}): {}", e.message));
            let err = Program::parse(&build_full(2.0, &[], *slots as f64 - 1.0, 0.0, &[rec])).unwrap_err();
            assert_eq!(err.code, -1, "{name}: {}", err.message);
            assert!(err.message.contains("outside S"), "{name}: {}", err.message);
        }
    }

    #[test]
    fn a_w1h_logic_ic_refuses_the_wrong_counts_and_the_rules_of_its_family() {
        for (kind, name, pairs, slots) in W1H_ICS {
            let schmitt = (kind == kinds::IC_CD4060).then_some((2.75, 2.25));
            let good = w1h_ic_params(pairs, schmitt);
            let refuse = |rec: Vec<f64>, needle: &str| {
                let err = Program::parse(&build_full(2.0, &[], slots as f64, 0.0, &[rec])).unwrap_err();
                assert_eq!(err.code, -1, "{name}: {needle}: {}", err.message);
                assert!(err.message.contains(needle), "{name}: {needle}: {}", err.message);
            };
            // The pre-W1h reader would have given these kinds 13 params and no tail.
            refuse(w1h_ic(kind, 0.0, &good[..13], 0.0), "param");
            refuse(w1h_ic(kind, 0.0, &w1h_ic_params(pairs + 1, schmitt), 0.0), "param");
            refuse(record(kind, 15, &good, &[0.0; 14]), "pin");
            let mut short_blob = vec![0.0];
            short_blob.extend([0.0; 13]);
            refuse(record(kind, 16, &good, &short_blob), "blob");
            // A negative delay-tail value is refused wherever it sits.
            let mut negative = good.clone();
            *negative.last_mut().unwrap() = -1e-9;
            refuse(w1h_ic(kind, 0.0, &negative, 0.0), "delay-tail");
            // Push-pull outputs only, and the pin-flag bits are the two defined ones.
            refuse(w1h_ic(kind, 0.0, &good, 2.0), "OPEN_COLLECTOR");
            refuse(w1h_ic(kind, 0.0, &good, 4.0), "pin flags");
            // A fractional slot base.
            refuse(w1h_ic(kind, 0.5, &good, 0.0), "slot");
        }
    }

    #[test]
    fn only_the_counters_may_carry_a_schmitt() {
        for (kind, name, pairs, slots) in W1H_ICS {
            let rec = |schmitt: (f64, f64)| w1h_ic(kind, 0.0, &w1h_ic_params(pairs, Some(schmitt)), 0.0);
            let parse = |rec: Vec<f64>| Program::parse(&build_full(2.0, &[], slots as f64, 0.0, &[rec]));
            if matches!(kind, kinds::IC_CD4017 | kinds::IC_CD4060) {
                parse(rec((2.75, 2.25))).expect("a counter reads its clock through a Schmitt");
                let err = parse(rec((2.25, 2.75))).unwrap_err();
                assert!(err.message.contains("vtPlus"), "{}", err.message);
                let err = parse(rec((2.5, 2.5))).unwrap_err();
                assert!(err.message.contains("vtPlus"), "{}", err.message);
            } else {
                let err = parse(rec((2.75, 2.25))).unwrap_err();
                assert_eq!(err.code, -1, "{name}");
                assert!(err.message.contains("schmitt"), "{name}: {}", err.message);
            }
        }
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for PinRecord {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.flags, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.open_hash, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dead_hash, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Device {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kind, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.component_index, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pins, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.params, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.blob, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Options {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.integration, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.no_solution_cache, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.no_rail_shortcut, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.force_stepped, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ambient_c, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.floating_model, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.start_time, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.avr_running, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at_a_point, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Program {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node_count, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.options, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.digital_slot_count, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.channel_slot_count, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.devices, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.carry, w); }
        n
    }
}

//! W3-C: the lm393 dual open-collector comparator as a regime kernel (D-K
//! 1.5, W3-G). Classic: `lm393Model` (`src/sim/engine/devices/amps-regulators.ts`
//! 1176-1275), spec w3-classic-semantics.md section 11.
//!
//! Record (kind `kinds::LM393`): eight positional pins in catalog order
//! `1..8` = `OUT1, IN1-, IN1+, GND, IN2+, IN2-, OUT2, VCC`; params
//! `[vcc_min, vcc_max, io_max, no_return]` (the catalog's `vcc_range` and
//! `io_max`, classic's `icPowerInfo` window `[min 0.9, max 1.1]` and its sink
//! `R_out = max(50, min(1000, vSupply / (io_max 4)))`; W3-C4: `no_return` 1
//! when classic's `_noSupplyReturnIds` holds the chip, else 0).
//!
//! Regime: bit `u` set = unit `u + 1` SINKING (classic `outN = 0`); regime 0
//! (both released) is classic's `NaN` start. The held regime stamps `R_out`
//! from each sinking unit's output to GND (classic's stamp returns when
//! `!powered`: here the window is the regime's, see `eval`). `regime_of` is
//! classic's `commitState`: unpowered releases both; else `d > +1 mV`
//! releases, `d < -1 mV` sinks, inside the band keeps. The framework locates
//! the crossing and commits there (Q-W3-52: zero delay, where classic lags
//! one accepted step).

use crate::devices::kernel::{DeviceKernel, Eval, Want};

/// Classic's `LM393_HYST` (`AR:1218`).
pub const HYST: f64 = 0.001;

/// Pin offsets (positional).
pub const OUT1: usize = 0;
pub const IN1_M: usize = 1;
pub const IN1_P: usize = 2;
pub const GND: usize = 3;
pub const IN2_P: usize = 4;
pub const IN2_M: usize = 5;
pub const OUT2: usize = 6;
pub const VCC: usize = 7;

/// Param slots.
pub mod param {
    pub const VCC_MIN: usize = 0;
    pub const VCC_MAX: usize = 1;
    pub const IO_MAX: usize = 2;
    /// W3-C4: 1 when the chip's supply has no return outside itself
    /// (classic's `_noSupplyReturnIds`, compile/sources.ts), else 0.
    pub const NO_RETURN: usize = 3;
    pub const COUNT: usize = 4;
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Lm393 {
    pub lo: f64,
    pub hi: f64,
    pub io4: f64,
}

impl Lm393 {
    pub(crate) fn from_params(p: &[f64]) -> Self {
        Lm393 { lo: p[param::VCC_MIN] * 0.9, hi: p[param::VCC_MAX] * 1.1, io4: p[param::IO_MAX] * 4.0 }
    }

    /// W3-C3: classic's `suppliesConnected` (`_icPowerInfo`, SE:7010): an
    /// unwired VCC or GND pin (`PIN_FLAG_OPEN` on its record) leaves the chip
    /// unpowered whatever its supply nodes read, so its window starts at
    /// `+inf`: it stamps nothing and releases both units. W3-C4: so does a
    /// supply with no return outside the chip (`param::NO_RETURN`, classic's
    /// `_noSupplyReturnIds` in the same `suppliesConnected`).
    pub(crate) fn from_device(d: &crate::program::Device) -> Self {
        let mut k = Self::from_params(&d.params);
        if supply_open(d) {
            k.lo = f64::INFINITY;
        }
        k
    }

    fn powered(&self, vs: f64) -> bool {
        vs >= self.lo && vs <= self.hi
    }

    /// `R_out` at supply `vs` (classic's `outputResistance`, SE:6076-6080)
    /// and its derivative in `vs`.
    fn r_out(&self, vs: f64) -> (f64, f64) {
        let r = vs / self.io4;
        if r > 1000.0 {
            (1000.0, 0.0)
        } else if r < 50.0 {
            (50.0, 0.0)
        } else {
            (r, 1.0 / self.io4)
        }
    }

    /// One unit's next state (`true` sinking) from `d = V(IN+) - V(IN-)`.
    fn unit_of(d: f64, sinking: bool) -> bool {
        if d > HYST {
            false
        } else if d < -HYST {
            true
        } else {
            sinking
        }
    }
}

const UNITS: [(usize, usize, usize); 2] = [(IN1_P, IN1_M, OUT1), (IN2_P, IN2_M, OUT2)];

impl DeviceKernel for Lm393 {
    const PINS: usize = 8;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 4;
    type State = ();
    fn eval(&self, v: &[f64], _st: &(), regime: u8, want: Want, out: &mut Eval) {
        // W3-C5: no per-iterate power gate. The window is the regime's:
        // `regime_of` releases both units unpowered and switching 2 and 3
        // locate its edges, so a sinking regime is a powered one. Gated per
        // iterate, a unit whose own sink takes its supply under the power-on
        // level alternated inside one Newton at every step size, and the core
        // stopped at the floor on a plain power-up (lm393-power-chatter).
        let vs = v[VCC] - v[GND];
        if regime == 0 {
            return;
        }
        let (r, dr) = self.r_out(vs);
        let g = 1.0 / r;
        for (u, &(_, _, o)) in UNITS.iter().enumerate() {
            if regime & (1 << u) == 0 {
                continue;
            }
            let vd = v[o] - v[GND];
            let i = vd * g;
            out.i[o] += i;
            out.i[GND] -= i;
            if want.jacobian {
                // di/dvs = -vd dr / r^2; vs = v[VCC] - v[GND].
                let di_dvs = -vd * dr * g * g;
                out.g[o][o] += g;
                out.g[o][GND] += -g - di_dvs;
                out.g[o][VCC] += di_dvs;
                out.g[GND][o] -= g;
                out.g[GND][GND] -= -g - di_dvs;
                out.g[GND][VCC] -= di_dvs;
            }
        }
    }
    fn regime_of(&self, v: &[f64], _st: &(), now: u8) -> u8 {
        if !self.powered(v[VCC] - v[GND]) {
            return 0;
        }
        let mut r = 0;
        for (u, &(p, m, _)) in UNITS.iter().enumerate() {
            if Self::unit_of(v[p] - v[m], now & (1 << u) != 0) {
                r |= 1 << u;
            }
        }
        r
    }
    fn switching(&self, v: &[f64], _st: &(), regime: u8, out: &mut [f64]) {
        for (u, &(p, m, _)) in UNITS.iter().enumerate() {
            let d = v[p] - v[m];
            out[u] = if regime & (1 << u) != 0 { d - HYST } else { d + HYST };
        }
        let vs = v[VCC] - v[GND];
        out[2] = vs - self.lo;
        out[3] = self.hi - vs;
    }
    /// FLOORFLIP2: a hold between two powered regimes sits on the input
    /// band of the unit they differ in; one between a sinking regime and 0
    /// on that unit's band or on the power edge (`switching` 2 or 3),
    /// whichever is nearer (regime 0 is both "released" and "unpowered").
    /// A unit held on its band sits at `d = +-HYST`, where `unit_of` keeps
    /// either side, so the law cannot tell them apart; the distances can:
    /// the hold's own is driven to 0.
    fn hold_boundary(&self, v: &[f64], st: &(), from: u8, to: u8) -> usize {
        let diff = from ^ to;
        if from != 0 && to != 0 {
            return diff.trailing_zeros().min(1) as usize;
        }
        let mut d = [0.0; 4];
        self.switching(v, st, from, &mut d);
        let mut best = diff.trailing_zeros().min(1) as usize;
        for k in (0..2).filter(|&u| diff & (1 << u) != 0).chain([2, 3]) {
            if d[k].abs() < d[best].abs() {
                best = k;
            }
        }
        best
    }
    fn supply_edge(&self) -> Option<usize> {
        self.lo.is_finite().then_some(2)
    }
    fn supply_floor(&self, v: &[f64]) -> Option<(f64, f64)> {
        self.lo.is_finite().then(|| (v[VCC] - v[GND], self.lo))
    }
    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        // Unit 1 only, positive into OUT1 (Q-W3-56).
        e.i[OUT1]
    }
}

/// FLOORFLIP3: the node an lm393 record's VCC pin sits on; `None` for any
/// other kind (the lm393 is the only supply-gated regime kind).
pub(crate) fn supply_node(d: &crate::program::Device) -> Option<usize> {
    (d.kind == crate::kinds::LM393).then(|| d.pins.get(VCC).map(|r| r.node)).flatten()
}

/// The reader's check: finite, ordered window, positive `io_max`.
/// W3-C3: whether the record's VCC or GND pin is unwired, or (W3-C4) its
/// supply has no return outside the chip: classic's `suppliesConnected` false.
pub(crate) fn supply_open(d: &crate::program::Device) -> bool {
    d.params.get(param::NO_RETURN).is_some_and(|&f| f != 0.0)
        || [VCC, GND].iter().any(|&p| d.pins.get(p).is_some_and(|r| r.flags & crate::program::PIN_FLAG_OPEN != 0))
}

pub fn check(_: usize, p: &[f64], _: &[f64]) -> Result<(), String> {
    if !(p[param::VCC_MIN].is_finite() && p[param::VCC_MAX].is_finite() && p[param::VCC_MIN] > 0.0 && p[param::VCC_MAX] >= p[param::VCC_MIN]) {
        return Err(format!("params[{}..{}]: vcc range {:?} is not a finite positive window", param::VCC_MIN, param::VCC_MAX + 1, &p[..2]));
    }
    if !(p[param::IO_MAX].is_finite() && p[param::IO_MAX] > 0.0) {
        return Err(format!("params[{}]: io_max {} is not finite and positive", param::IO_MAX, p[param::IO_MAX]));
    }
    if p[param::NO_RETURN] != 0.0 && p[param::NO_RETURN] != 1.0 {
        return Err(format!("params[{}]: no_return {} is not 0 or 1", param::NO_RETURN, p[param::NO_RETURN]));
    }
    Ok(())
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Lm393 {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lo, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.hi, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.io4, w); }
        n
    }
}

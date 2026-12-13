//! Regime devices (package W3-G, D-K 1.5): the framework every kind with a
//! discrete regime (comparators, thyristors, analog switches, regulators,
//! the dc-dc converter, an op-amp's limits) is written against.
//!
//! A regime is HELD inside every Newton solve: a kernel stamps the regime
//! its `Placed` holds, and nothing re-decides it per iterate (classic's
//! per-solve active sets, w3-classic-semantics 1.4, are a second mechanism
//! W3-R and W3-X add on top). After an accepted trial of a stepped
//! partition the held regime's signed boundary distances
//! (`DeviceKernel::switching`) are read at the step's start and end; a sign
//! change is a crossing, which classic only brackets by step halving
//! (w3-classic-semantics 1.5) and this core locates: the step is cut to the
//! crossing's secant estimate and planned again, as the R90 stress cut is,
//! until the crossing falls in the step's last [`LAND`] share. That trial
//! proposes the regimes the law takes at its end (`regime_of`) as pending;
//! its commit holds them and forces the next trio to BE (a discontinuity).
//! The pending and committed regimes are journaled with the partition's
//! state, so a window's rollback and a snapshot restore them.
//!
//! Cost: a partition without a regime kernel tests one `bool`
//! (`Partition::regimes`) per accepted trial, commit and journal entry; no
//! catalog kind is a regime kind yet, so no board pays more.

/// At most this many regime cuts of one step (shared with the stress cuts'
/// `cuts` count, which stops at its own smaller cap).
pub(crate) const REGIME_CUTS: u32 = 12;

/// A crossing in the last `LAND` share of a trial is where that trial
/// ends: accepted, its end regimes proposed.
pub(crate) const LAND: f64 = 1e-3;

/// A cut aims this share past the secant estimate, so the next trial ends
/// just after the crossing (and lands) rather than just before it (and
/// needs a second, tiny step to cross).
pub(crate) const OVERSHOOT: f64 = 5e-4;

/// W3-G2: at most this many flips at one instant (the landing trial's end
/// re-solved under each), D-K 1.5's "at most 8 flips"; past it the devices
/// still proposing ping-pong and are held ([`Held::duty`]).
pub(crate) const FLIP_MAX: u32 = 8;

/// W3-G2: a regime device's held state: its regime and, while a ping-pong
/// holds it (D-K 1.5: "then the F5/R113 hold and two-state duty machinery"),
/// the regime it alternates with and the duty in `(0, 1)` that weights the
/// two laws (Filippov's average, as a chip's `Duty` at its power edge). The
/// duty is refitted at every step's end so the boundary distance there is
/// 0; it releases into whichever pure regime its law keeps once the root
/// leaves `[0, 1]`. `duty == 0` is a free device.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub(crate) struct Held {
    pub regime: u8,
    pub to: u8,
    pub duty: f64,
}

impl Held {
    pub(crate) fn pure(regime: u8) -> Held {
        Held { regime, to: 0, duty: 0.0 }
    }
}

/// W3-G2: the duty in `[0, 1]` whose solve puts the boundary distance `d`
/// at 0, given `d0 = d(0)` and `d1 = d(1)` of opposite signs (regula falsi,
/// Illinois): the distance is linear in the duty for a linear circuit, so it
/// takes a solve or two. Returns the duty and the last `d`'s result.
pub(crate) fn fit_duty<R>(d0: f64, d1: f64, mut d: impl FnMut(f64) -> Result<(f64, R), String>) -> Result<Option<(f64, R)>, String> {
    let (mut a, mut b, mut fa, mut fb) = (0.0f64, 1.0f64, d0, d1);
    let tol = 1e-12 * d0.abs().max(d1.abs()).max(1e-3);
    let mut last = None;
    let mut side = 0i8;
    for _ in 0..60 {
        let w = (a * fb - b * fa) / (fb - fa);
        let (f, r) = d(w)?;
        last = Some((w, r));
        if f.abs() <= tol || (b - a) <= 1e-15 {
            break;
        }
        if (f < 0.0) == (fa < 0.0) {
            (a, fa) = (w, f);
            if side == -1 {
                fb *= 0.5;
            }
            side = -1;
        } else {
            (b, fb) = (w, f);
            if side == 1 {
                fa *= 0.5;
            }
            side = 1;
        }
    }
    Ok(last)
}

/// What an accepted trial's boundary distances say about the step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Crossing {
    /// No boundary changes sign over the step.
    None,
    /// A boundary changes sign in the step's last `LAND` share, or the step
    /// cannot be cut further: the trial stands and its end regimes are
    /// proposed.
    Landed,
    /// The earliest crossing is at this fraction of the step: cut to
    /// `Cut(f) * h` and plan again.
    Cut(f64),
}

/// The fraction of the step at which a boundary distance going from `d0` to
/// `d1` crosses zero (linear in time between the two), `None` without a
/// strict sign change. A distance that starts on the boundary (`d0 == 0`,
/// the step after a flip) does not cross.
#[inline]
pub(crate) fn crossing_fraction(d0: f64, d1: f64) -> Option<f64> {
    (d0 * d1 < 0.0 && d0.is_finite() && d1.is_finite()).then(|| d0 / (d0 - d1))
}

/// Reads the distances at a step's start `d0` and end `d1` (one entry per
/// boundary, the same layout) for a trial of length `h`: [`Crossing::Cut`]
/// at the earliest crossing unless it is in the last `LAND` share or the
/// cut would go under `h_floor` or `cuts` reached [`REGIME_CUTS`].
pub(crate) fn classify(d0: &[f64], d1: &[f64], h: f64, h_floor: f64, cuts: u32) -> Crossing {
    debug_assert_eq!(d0.len(), d1.len(), "one distance per boundary at each end");
    let earliest = d0.iter().zip(d1).filter_map(|(&a, &b)| crossing_fraction(a, b)).fold(f64::INFINITY, f64::min);
    if !earliest.is_finite() {
        return Crossing::None;
    }
    let f = (earliest * (1.0 + OVERSHOOT)).min(1.0);
    if earliest >= 1.0 - LAND || cuts >= REGIME_CUTS || f * h < h_floor {
        Crossing::Landed
    } else {
        Crossing::Cut(f)
    }
}

/// The partition's committed and pending regimes, as a journal entry and a
/// snapshot hold them: empty for a partition without a regime kernel.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct RegimeRecord {
    /// The shape's held regimes, in set order (`KernelSet::regimes_into`).
    pub held: Vec<Held>,
    /// The flips (and holds) the pending trial proposed, `(device, held)`.
    pub pending: Vec<(u32, Held)>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn g_a_crossing_is_located_by_its_secant_and_lands_in_the_last_share() {
        assert_eq!(crossing_fraction(-1.0, 1.0), Some(0.5));
        assert_eq!(crossing_fraction(0.0, 1.0), None, "a distance on the boundary at the start does not cross");
        assert_eq!(crossing_fraction(1.0, 2.0), None);
        assert_eq!(classify(&[-1.0, -1.0], &[-0.5, 3.0], 1e-3, 1e-12, 0), Crossing::Cut(0.25 * (1.0 + OVERSHOOT)));
        assert_eq!(classify(&[-1.0], &[1e-4], 1e-3, 1e-12, 0), Crossing::Landed, "inside the last LAND share");
        assert_eq!(classify(&[-1.0], &[1.0], 1e-3, 1e-12, REGIME_CUTS), Crossing::Landed, "out of cuts");
        assert_eq!(classify(&[-1.0], &[1.0], 1e-11, 1e-11, 0), Crossing::Landed, "at the floor");
        assert_eq!(classify(&[1.0], &[2.0], 1e-3, 1e-12, 0), Crossing::None);
    }

    #[test]
    fn g2_a_duty_fit_finds_the_root_of_a_distance_linear_in_the_duty() {
        let (w, _) = fit_duty(0.5, -1.5, |w| Ok((0.5 - 2.0 * w, ()))).unwrap().unwrap();
        assert!((w - 0.25).abs() < 1e-12, "{w}");
        let (w, _) = fit_duty(-1.0, 3.0, |w: f64| Ok(((w - 0.3) * (1.0 + w), ()))).unwrap().unwrap();
        assert!((w - 0.3).abs() < 1e-9, "a mildly nonlinear distance: {w}");
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Held {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.regime, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.to, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.duty, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Crossing {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Crossing::None => 0,
            Crossing::Landed => 0,
            Crossing::Cut(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
        }
    }
}

impl crate::snapshot::HeapBytes for RegimeRecord {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.held, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pending, w); }
        n
    }
}

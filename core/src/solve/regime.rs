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

/// FLOORFLIP (R174): a crossing nearer a step's start than the floor step
/// (`h_floor`, the stepped solver's `2 H_MIN`) is located inside it: the
/// step is cut this far past the secant estimate (a sliver under `H_MIN`,
/// as a watch's crossing refinement lands one), and that trial lands
/// wherever the crossing falls in it. Cutting to the floor step instead
/// flipped the regime at that step's end, up to 20 ns late (40 mV at 2e6
/// V/s), and a floor step planned after a flip (`H_MIN`) landed its
/// crossing at its end. The margin covers the secant's error over the
/// sliver (a cut short of the crossing commits a step without the flip,
/// which breaks a chatter's run of flips at consecutive commits); a flip is
/// at most about this late.
pub(crate) const H_SUB: f64 = 1e-11;

/// W3-G2: at most this many flips at one instant (the landing trial's end
/// re-solved under each), D-K 1.5's "at most 8 flips"; past it the devices
/// still proposing ping-pong and are held ([`Held::duty`]).
pub(crate) const FLIP_MAX: u32 = 8;

/// W3-G2: a regime device's held state: its regime and, while a ping-pong
/// holds it (D-K 1.5: "then the F5/R113 hold and two-state duty machinery"),
/// the regime it alternates with and the duty in `(0, 1)` that weights the
/// two laws (Filippov's average, as a chip's `Duty` at its power edge). The
/// duty is fitted inside every solve of a trial (W3-G3, [`fit_holds`]) so
/// the boundary distance at its end is 0; it releases into whichever pure
/// regime its root leaves `[0, 1]` toward, at the located crossing. `duty
/// == 0` is a free device.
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

/// W3-G3: the gain (volts of boundary distance per unit duty) under which a
/// hold's duty does not move its distance over the solve that fits it (a
/// boundary on a capacitor's voltage, over the instant's `SEED_H`): that
/// duty is kept as it is, neither fitted nor released.
pub(crate) const GAIN_MIN: f64 = 1e-6;

/// W3-G3: a flip that reverses the device's flip at the previous commit,
/// this many times in a row (alternating over consecutive steps: a clamp
/// overshooting its own boundary), is held instead (D-K 1.5's chatter).
pub(crate) const CHATTER: u32 = 3;

/// W3-G3: a regime device's last flip, journaled with its partition: from
/// `from` to `to` at the commit at `at`, the `streak`-th of a run that
/// alternates over consecutive commits.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub(crate) struct Chatter {
    pub device: u32,
    pub from: u8,
    pub to: u8,
    pub streak: u32,
    pub at: f64,
}

/// W3-G3: the joint fit of several holds ([`fit_holds`]).
#[derive(Debug, Clone)]
pub(crate) struct Fit<R> {
    /// Each hold's duty, in `[0, 1]` (a released one's side, 0 or 1).
    pub w: Vec<f64>,
    /// Each hold's first unclamped root, before any release: where the
    /// release is located (the duty's path leaves `[0, 1]` there).
    pub root: Vec<f64>,
    /// `Some(true)` released into its `to` regime, `Some(false)` into its
    /// own, `None` still held.
    pub released: Vec<Option<bool>>,
    /// The solve at the final duties.
    pub r: R,
}

/// W3-G3 (D-K 1.5, item 4): the duties `w` in `[0, 1]^k` that zero every
/// held boundary distance at once. `eval(w, released)` solves with hold `j`
/// at duty `w[j]` (or released into the side `released[j]` names) and
/// returns every hold's distance and the solve. Newton on a finite-
/// difference Jacobian (the distances are affine in the duties for a linear
/// circuit: one step). A hold whose own gain is under [`GAIN_MIN`] keeps its
/// duty. A root past `[0, 1]` is Filippov's question: if the duty that
/// keeps the distance at `still[j]` (its value at the solve's start: the
/// boundary held still, `d' = 0`) is inside `[0, 1]`, the hold stands,
/// saturated at that bound (it is still reaching its boundary, a
/// capacitor's that the step was too short to bring back); past it too,
/// the hold is released into that side. The others are fitted again
/// without it. `root` is that keeping duty, where the release is located.
///
/// FLOORFLIP2: with `release` false (the flip instant's fit, `SEED_H` with
/// the charges held) a root past `[0, 1]` neither saturates nor releases:
/// the hold keeps its duty `w0`, as one under [`GAIN_MIN`] does. The
/// instant cannot move a capacitor's boundary, whatever its gain over
/// `SEED_H` (3.6e-6 V per unit duty for the lm393 sinking a bench supply's
/// 10 nF rail, over `GAIN_MIN`), and the next trial's located crossing
/// releases a hold (`regime_instant`); released here, each CHATTER hold of
/// that rail flipped instead, every 20 ps.
pub(crate) fn fit_holds<R, E>(w0: &[f64], still: &[f64], release: bool, mut eval: impl FnMut(&[f64], &[Option<bool>]) -> Result<(Vec<f64>, R), E>) -> Result<Fit<R>, E> {
    const EPS: f64 = 1e-9;
    let k = w0.len();
    let mut w: Vec<f64> = w0.iter().map(|x| x.clamp(0.0, 1.0)).collect();
    let mut released: Vec<Option<bool>> = vec![None; k];
    let mut root = w.clone();
    let mut first = true;
    // Kept out of the fit: too weak to move (`GAIN_MIN`), or saturated.
    let mut fixed = vec![false; k];
    let inside = |x: f64| (-EPS..=1.0 + EPS).contains(&x);
    loop {
        let (mut d, mut r) = eval(&w, &released)?;
        let mut last: Option<(Vec<usize>, Vec<f64>)> = None;
        let mut outside = false;
        for _ in 0..8 {
            let act: Vec<usize> = (0..k).filter(|&j| released[j].is_none() && !fixed[j]).collect();
            if act.iter().all(|&j| d[j].abs() <= 1e-9) {
                break;
            }
            let n = act.len();
            let mut jac = vec![0.0; n * n];
            for (c, &j) in act.iter().enumerate() {
                let s = if w[j] < 0.5 { 0.5 } else { -0.5 };
                let mut wp = w.clone();
                wp[j] += s;
                let (dp, _) = eval(&wp, &released)?;
                for (rr, &i) in act.iter().enumerate() {
                    jac[rr * n + c] = (dp[i] - d[i]) / s;
                }
            }
            if let Some(c) = (0..n).find(|&c| jac[c * n + c].abs() < GAIN_MIN) {
                fixed[act[c]] = true;
                continue;
            }
            last = Some((act.clone(), jac.clone()));
            let mut rhs: Vec<f64> = act.iter().map(|&j| -d[j]).collect();
            if !solve_dense(&mut jac, &mut rhs, n) {
                last = None;
                break;
            }
            for (c, &j) in act.iter().enumerate() {
                w[j] += rhs[c];
            }
            if act.iter().any(|&j| !inside(w[j])) {
                outside = true;
                break;
            }
            (d, r) = eval(&w, &released)?;
        }
        // The keeping duty: the root moved by `still` along the last
        // Jacobian (affine distances).
        let mut keep = w.clone();
        if let Some((act, mut jac)) = last {
            let mut rhs: Vec<f64> = act.iter().map(|&j| still.get(j).copied().unwrap_or(0.0)).collect();
            if solve_dense(&mut jac, &mut rhs, act.len()) {
                for (c, &j) in act.iter().enumerate() {
                    keep[j] += rhs[c];
                }
            }
        }
        if first {
            for j in 0..k {
                if released[j].is_none() && !fixed[j] {
                    root[j] = keep[j];
                }
            }
            first = false;
        }
        let out: Vec<usize> = (0..k).filter(|&j| released[j].is_none() && !fixed[j] && !inside(w[j])).collect();
        if out.is_empty() && !outside {
            for x in &mut w {
                *x = x.clamp(0.0, 1.0);
            }
            return Ok(Fit { w, root, released, r });
        }
        for j in out {
            if !release {
                fixed[j] = true;
                w[j] = w0[j].clamp(0.0, 1.0);
                continue;
            }
            if inside(keep[j]) {
                fixed[j] = true;
            } else {
                released[j] = Some(w[j] > 1.0);
            }
            w[j] = w[j].clamp(0.0, 1.0);
        }
    }
}

/// Gaussian elimination with partial pivoting of the `n x n` row-major `a`
/// on `b` (the solution left in `b`); false when singular.
fn solve_dense(a: &mut [f64], b: &mut [f64], n: usize) -> bool {
    for c in 0..n {
        let p = (c..n).max_by(|&x, &y| a[x * n + c].abs().total_cmp(&a[y * n + c].abs())).expect("a row");
        if a[p * n + c] == 0.0 || !a[p * n + c].is_finite() {
            return false;
        }
        if p != c {
            for j in 0..n {
                a.swap(p * n + j, c * n + j);
            }
            b.swap(p, c);
        }
        for r in c + 1..n {
            let f = a[r * n + c] / a[c * n + c];
            for j in c..n {
                a[r * n + j] -= f * a[c * n + j];
            }
            b[r] -= f * b[c];
        }
    }
    for c in (0..n).rev() {
        let mut s = b[c];
        for j in c + 1..n {
            s -= a[c * n + j] * b[j];
        }
        b[c] = s / a[c * n + c];
    }
    true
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
/// at the earliest crossing (one under `h_floor` from the start, or in a
/// trial no longer than `h_floor`, [`H_SUB`] past it) unless it is in the
/// last `LAND` share or within `H_SUB` of the end, or `cuts` reached
/// [`REGIME_CUTS`].
pub(crate) fn classify(d0: &[f64], d1: &[f64], h: f64, h_floor: f64, cuts: u32) -> Crossing {
    debug_assert_eq!(d0.len(), d1.len(), "one distance per boundary at each end");
    let earliest = d0.iter().zip(d1).filter_map(|(&a, &b)| crossing_fraction(a, b)).fold(f64::INFINITY, f64::min);
    if !earliest.is_finite() {
        return Crossing::None;
    }
    let f = (earliest * (1.0 + OVERSHOOT)).min(1.0);
    // W3-G3: a crossing nearer the start than the floor step cut to the
    // floor (W3-G landed the whole step there: a flip back right after a
    // flip, the chatter's, went a whole host step unlocated). FLOORFLIP: it
    // cuts to the crossing itself, `H_SUB` past it, as does a trial no
    // longer than the floor step (a floor step planned after a flip landed
    // its crossing at its end); a crossing within `H_SUB` of the end lands.
    if earliest >= 1.0 - LAND || (1.0 - earliest) * h <= H_SUB || cuts >= REGIME_CUTS {
        return Crossing::Landed;
    }
    if earliest * h < h_floor || h <= h_floor * (1.0 + 1e-9) {
        let cut = earliest * (1.0 + OVERSHOOT) + H_SUB / h;
        return if cut < 1.0 { Crossing::Cut(cut) } else { Crossing::Landed };
    }
    Crossing::Cut(f)
}

/// The partition's committed and pending regimes, as a journal entry and a
/// snapshot hold them: empty for a partition without a regime kernel.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct RegimeRecord {
    /// The shape's held regimes, in set order (`KernelSet::regimes_into`).
    pub held: Vec<Held>,
    /// The flips (and holds) the pending trial proposed, `(device, held)`.
    pub pending: Vec<(u32, Held)>,
    /// W3-G3: each device's last flip (the chatter detector's streaks).
    pub chatter: Vec<Chatter>,
    /// W3-C5: the pending trial's power-edge flips (`Partition::pend_power`).
    pub pend_power: Vec<(u32, bool, f64)>,
    /// W3-C5: each supply-gated device's power edge (`PowerEdge`).
    pub power: Vec<PowerEdge>,
}

/// W3-C5: a supply-gated regime device's power edge (classic's
/// `rail_ic_power_chatter`, SUPPLY_GATED_KINDS): `on` the commit that last
/// took it from released to a sinking regime, `starved` whether a release
/// since read its supply under its power-on level `floor` (its own draw, or
/// another's, took the supply out of its window), and `since` the power-up a starved release followed, when a power-up follows it
/// in turn: the chip alternates at its power edge, which classic stops at
/// and warns of. `since` (`None` until then) stays until a flip that is not
/// a starved release.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct PowerEdge {
    pub device: u32,
    pub on: f64,
    pub starved: bool,
    pub since: Option<f64>,
    pub floor: f64,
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
        // FLOORFLIP: a crossing under the floor step cuts to it, H_SUB past;
        // a cut trial no longer than the floor step lands.
        match classify(&[-1e-6], &[1.0], 1e-6, 1e-8, 0) {
            Crossing::Cut(f) => assert!((f * 1e-6 - (1e-12 * (1.0 + OVERSHOOT) + H_SUB)).abs() < 1e-6 * H_SUB, "{f}"),
            c => panic!("a crossing under the floor cuts to it: {c:?}"),
        }
        assert!(matches!(classify(&[-1.0], &[1.0], 1e-8, 2e-8, 0), Crossing::Cut(_)), "a planned floor step cuts to its crossing");
        assert!(matches!(classify(&[-1.0], &[1.0], 1e-8, 2e-8, 1), Crossing::Cut(_)), "a cut trial at the floor step cuts to its crossing");
        assert_eq!(classify(&[-1.0], &[1e-3], 1e-8, 2e-8, 1), Crossing::Landed, "a crossing within H_SUB of the end lands");
    }

    #[test]
    fn g3_a_joint_fit_zeroes_coupled_distances_and_releases_a_root_past_one() {
        // d = A w + c, coupled: the root (0.25, 0.6).
        let f = |w: &[f64], rel: &[Option<bool>]| -> Result<(Vec<f64>, ()), ()> {
            let w: Vec<f64> = w.iter().zip(rel).map(|(&x, r)| r.map_or(x, |b| if b { 1.0 } else { 0.0 })).collect();
            Ok((vec![2.0 * (w[0] - 0.25) + 0.5 * (w[1] - 0.6), 0.3 * (w[0] - 0.25) + 1.0 * (w[1] - 0.6)], ()))
        };
        let fit = fit_holds(&[0.5, 0.5], &[], true, f).unwrap();
        assert!((fit.w[0] - 0.25).abs() < 1e-12 && (fit.w[1] - 0.6).abs() < 1e-12, "{:?}", fit.w);
        // Root (1.4, 0.2) jointly: the first is released at 1, the second
        // refitted alone with it there.
        let g = |w: &[f64], rel: &[Option<bool>]| -> Result<(Vec<f64>, ()), ()> {
            let w: Vec<f64> = w.iter().zip(rel).map(|(&x, r)| r.map_or(x, |b| if b { 1.0 } else { 0.0 })).collect();
            Ok((vec![(w[0] - 1.4) + 0.5 * (w[1] - 0.2), 0.5 * (w[0] - 1.4) + (w[1] - 0.2)], ()))
        };
        let fit = fit_holds(&[0.5, 0.5], &[], true, g).unwrap();
        assert_eq!(fit.released, vec![Some(true), None]);
        assert!((fit.root[0] - 1.4).abs() < 1e-12 && (fit.w[1] - 0.4).abs() < 1e-12, "{:?} {:?}", fit.root, fit.w);
        // Kept, saturated: the root is 1.4 but the duty that holds the
        // distance at its start's 0.5 is 0.9 (inside): held at 1, not released.
        let h = |w: &[f64], _: &[Option<bool>]| -> Result<(Vec<f64>, ()), ()> { Ok((vec![w[0] - 1.4], ())) };
        let fit = fit_holds(&[0.5], &[-0.5], true, h).unwrap();
        assert_eq!((fit.released.clone(), fit.w.clone()), (vec![None], vec![1.0]));
        assert!((fit.root[0] - 0.9).abs() < 1e-12, "{:?}", fit.root);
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

impl crate::snapshot::HeapBytes for Chatter {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.from, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.to, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.streak, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at, w); }
        n
    }
}

impl<R: Clone + crate::snapshot::HeapBytes> crate::snapshot::HeapBytes for Fit<R> {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.root, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.released, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.r, w); }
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
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.chatter, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_power, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.power, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for PowerEdge {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.starved, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.since, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.floor, w); }
        n
    }
}

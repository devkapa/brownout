//! Device kernels (package N1 of the D-K design, ruling R120): the one
//! interface every analog part kind past the LED is written against (diodes,
//! transistors, op-amps, regulators). Not `crate::kernel`, which is the event
//! kernel.
//!
//! A kernel is a law: given its terminal voltages it returns the current into
//! each terminal and `di/dv` ([`Eval`]), and a dynamic kind its terminal
//! charges and `dq/dv`. Every solver reaches it through one generic stamp
//! ([`Placed::stamp`]), so the physics is written once and the partition
//! transient, the full-matrix DC-OP and small-signal AC (F1-F3) all read the
//! same numbers.
//!
//! Dispatch is static twice (R120): [`for_each_kernel!`] walks each family's
//! typed `Vec` (one monomorphised loop per family, no per-element match), and
//! a solver entry that can see kernels is generic over [`KernelMode`], chosen
//! per partition at build: [`NoKernels`] compiles to today's body, so a
//! partition with no kernel (every SAP-1 partition) executes no kernel code.
//!
//! N1 carries the static half: placement, union and classification
//! (`partition::build`), the static-iterated solve, the source KCL and the
//! `elementI` readout. Charges (`DYNAMIC`), internal unknowns (`INTERNAL`),
//! regimes and hub partitions are N2 and G; `partition::build` declines a
//! kernel anywhere N1 does not solve it. W3-T1's `bjt_npn` and `bjt_pnp` are
//! the first catalog kinds on it ([`family_of`]); the rest land with their packages.

// A release build compiles no kernel family yet, so the scaffold's items have
// no caller there until the first kind lands; the test build exercises them.
#![cfg_attr(not(test), allow(dead_code, unused_variables, unused_mut))]

use crate::devices::bjt::Bjt;
use crate::devices::mosfet::Mos;
use crate::program::Device;
use crate::shared::Shared;
use crate::solve::{pin_voltage, Bnd, DynPin};
use crate::devices::comparator::Lm393;
use crate::devices::shunt_ref::Tl431;
use crate::devices::opamp::OpAmp;
use crate::devices::regulator::Regulator;
use crate::devices::jfet::Jfet;
use crate::devices::opto::Opto;
use crate::devices::thyristor::{Scr, Triac};
use crate::devices::analog_switch::AnalogSwitch;
use crate::devices::floating_source::FloatingSource;
use crate::devices::dcdc::Dcdc;

/// Terminals of one device: its pins plus its internal unknowns (an
/// op-amp's pole node). One fixed size (R120 question 3 (a)) keeps a single
/// [`Eval`] type.
pub(crate) const MAX_T: usize = 10;

/// One evaluation of a kernel at its terminal voltages. `i[k]` is the current
/// INTO the device at terminal `k` (leaving node `k` through the device),
/// `g[k][l] = di_k/dv_l`; `q[k]` the charge on terminal `k` and
/// `c[k][l] = dq_k/dv_l`. Entries past the kind's terminal count stay zero.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Eval {
    pub i: [f64; MAX_T],
    pub g: [[f64; MAX_T]; MAX_T],
    pub q: [f64; MAX_T],
    pub c: [[f64; MAX_T]; MAX_T],
}

impl Eval {
    pub(crate) const ZERO: Eval = Eval { i: [0.0; MAX_T], g: [[0.0; MAX_T]; MAX_T], q: [0.0; MAX_T], c: [[0.0; MAX_T]; MAX_T] };
}

/// What an [`DeviceKernel::eval`] call must fill: `i` always, `g` when
/// `jacobian` (a Newton stamp, AC), `q` and `c` when `charge` (a stepped
/// stamp, AC).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Want {
    pub jacobian: bool,
    pub charge: bool,
}

impl Want {
    pub(crate) const CURRENT: Want = Want { jacobian: false, charge: false };
    pub(crate) const STAMP: Want = Want { jacobian: true, charge: false };
}

/// One analog part kind's law (D-K 1.2). Methods with a default are for N2
/// (charges), G (regimes) and the hub's band bound; N1 calls `eval` and
/// `element_current`.
#[allow(dead_code)] // the defaults are N2's and G's call sites
pub(crate) trait DeviceKernel: Copy + std::fmt::Debug {
    /// Record pins, in catalog order.
    const PINS: usize;
    /// Extra unknowns after the pins (an op-amp's pole node): nodes of the
    /// solver's own past the program's (`partition::expand_kernel_internals`),
    /// never published as nets.
    const INTERNAL: usize;
    /// Has charges: its partition steps (never `ClosedForm`).
    const DYNAMIC: bool;
    /// 1 = smooth; more = a regime device (D-K 1.5, package G).
    const REGIMES: u8;
    /// W3-R2: classic re-selects this kind's regime inside each Newton solve
    /// (per-solve active sets, w3-classic-semantics 1.4): its flips are taken
    /// over the whole step that proposed them, never located
    /// ([`within_solve`](Self::within_solve) filters them).
    const ACTIVE_SETS: bool = false;
    /// W3R5 item 3: the regime a thermal shutdown forces (classic's
    /// `thermalShutdown ? 3`); `None`: the kind has no shutdown regime.
    const SHUTDOWN: Option<u8> = None;
    /// W3-X: the regime a placed device holds from the load, before its
    /// first solve proposes another (classic's `dcdc_converter` starts OFF).
    const START: u8 = 0;
    /// Committed state: regime latch, held temperature (W1g's `T_hold`).
    type State: Copy + Default + std::fmt::Debug + PartialEq;
    /// Terminal count, pins then internal unknowns.
    const T: usize = Self::PINS + Self::INTERNAL;

    /// Fills `out` at terminal voltages `v` (`v.len() == T`) under the held
    /// `regime`. `out` arrives zeroed.
    fn eval(&self, v: &[f64], st: &Self::State, regime: u8, want: Want, out: &mut Eval);
    /// Per-kind Newton limiting between iterates (SPICE's `pnjlim` where
    /// classic has none, R120 question 10). `free[t]`: terminal `t` is an
    /// unknown of the solve, so `new[t]` may be moved; a fixed terminal's
    /// `new[t]` is read, never written (N2V item 1: an anode on a fixed node
    /// limits through its free cathode). Returns whether it limited (moved a
    /// free terminal), the solver's "not converged" (N2V item 4).
    fn limit(&self, _new: &mut [f64], _old: &[f64], _free: &[bool]) -> bool {
        false
    }
    /// Pulls a Newton solve's STARTING iterate into the law's domain, before
    /// its first stamp (SPICE's `MODEINITJCT` role, N4 item 1a): `limit`
    /// moves an iterate relative to the one it came from, so it cannot help
    /// a start that already overflows the law (a cold cathode at 0 V under a
    /// 50 V anode, an uncharged capacitor's node). `free` as in `limit`;
    /// returns whether it moved a free terminal.
    fn start(&self, _v: &mut [f64], _free: &[bool]) -> bool {
        false
    }
    fn regime_of(&self, _v: &[f64], _st: &Self::State, now: u8) -> u8 {
        now
    }
    /// One signed distance per regime boundary, for the crossing search.
    fn switching(&self, _v: &[f64], _st: &Self::State, _regime: u8, _out: &mut [f64]) {}
    /// FLOORFLIP2: the [`Self::switching`] slot (in regime `from`) that a
    /// hold between `from` and `to` sits on, the one its fit drives to 0.
    /// The first by default (a kind with one boundary).
    fn hold_boundary(&self, _v: &[f64], _st: &Self::State, _from: u8, _to: u8) -> usize {
        0
    }
    /// FLOORFLIP2: the [`Self::switching`] slot of the power-on level
    /// ([`Self::supply_floor`]), for a supply-gated kind; `None` otherwise.
    fn supply_edge(&self) -> Option<usize> {
        None
    }
    fn commit(&self, _v: &[f64], _st: &mut Self::State, _regime: u8) {}
    /// W3-R2: classic's per-solve active sets (w3-classic-semantics 1.4) for
    /// a kind whose regime classic re-selects inside one Newton solve: the
    /// regime taken when [`regime_of`](Self::regime_of) proposes `to` from
    /// `now` at one of an instant's re-solves (`regime_instant`, the
    /// analogue of classic's iterates after the first), `seen` the regimes
    /// held at that instant so far (bit `r` for regime `r`, the trial's own
    /// regime first) and `first` true for the trial end's own proposal
    /// (classic's first selection, from its second iterate). Returning
    /// `now` refuses the flip. Default: every flip is taken.
    fn within_solve(&self, _first: bool, _seen: u32, _now: u8, to: u8) -> u8 {
        to
    }
    /// W3X6: the law under a hold (W3-G2) between `regime` and `to`, `duty`
    /// the share of `to`, added into `out`, where the kind's own Filippov
    /// average is not the generic blend `(1 - duty) eval(regime) + duty
    /// eval(to)`: a row that is one regime's constraint on an internal
    /// unknown (a converter's `V_o = vout` against OFF's `x = 0`) blends
    /// volts with amps. `false` (the default) takes the generic blend.
    #[allow(clippy::too_many_arguments)]
    fn eval_held(&self, _v: &[f64], _st: &Self::State, _regime: u8, _to: u8, _duty: f64, _want: Want, _out: &mut Eval) -> bool {
        false
    }
    /// W3R5 item 3: the device's thermal drive at its terminal voltages `v`
    /// under `regime`, where classic's formula is not `sum v_k i_k` (the
    /// regulators: SE:8213); `None` takes that sum (N11 item 2, D-K 1.3).
    fn power(&self, _v: &[f64], _st: &Self::State, _regime: u8) -> Option<f64> {
        None
    }
    /// `k` with `|f''| <= k |f'|` (the hub's curvature band); `None` keeps
    /// `NARROWEST_BAND` (R120 question 9 (a)).
    fn curvature(&self, _v: &[f64]) -> Option<f64> {
        None
    }
    /// A two-terminal kind whose law is a junction's (anode pin 0, cathode
    /// pin 1, the current into the anode `law.current(v) + GMIN_D v`): the
    /// hub's band bounds it as it bounds a junction, its `f'' <= f' / vtn`
    /// (N4 item 1b). `None`: the partition re-solves at every rail move
    /// (`NARROWEST_BAND`), which a rail that ramps turns into a crawl.
    fn junction_law(&self) -> Option<crate::devices::led::JunctionLaw> {
        None
    }
    /// Its current and charge are linear in the terminal voltages (`g` and
    /// `c` constant: a VCCS, a capacitor): a partition whose kernels are all
    /// linear is a linear network, stepped as the devices it stands for are
    /// (one solve a step, the trapezoid extrapolated, N5 item 1). `false`:
    /// the partition iterates, as a junction's does.
    fn linear(&self) -> bool {
        false
    }
    /// Its charge's capacitance `c` is constant (`q` linear in the terminal
    /// voltages). The hub's junction band (`junction_law`) drops a charge's
    /// companion as a linear branch, so a kind with a junction law and a
    /// charge that is not constant is refused that band (N5 item 7): it keeps
    /// `NARROWEST_BAND`.
    fn constant_charge(&self) -> bool {
        false
    }
    /// PSUNL (N21 item 2.1): a two-terminal kind whose charge is a
    /// conserved pair, pin 0's `q(v0 - v1)` and pin 1's `-q(v0 - v1)`, `q`
    /// any smooth function: on a bench supply's hub rail it is one of the
    /// rail capacitors at its `dq/dv` (`charge_pair`). PSUNL2 (item 2.2): a
    /// current `i(v0 - v1)` beside it (a junction law) is the rail Newton's
    /// direct draw, as a memoryless kernel's is. `false` unless the kind
    /// says so.
    fn charge_pair(&self) -> bool {
        false
    }
    /// Classic's `elementI` for the kind, from the terminal voltages and an
    /// evaluation there. Takes `v` beside the design's `e`: a junction's
    /// `elementI` excludes the GMIN its terminal current carries.
    fn element_current(&self, v: &[f64], e: &Eval) -> f64;
    /// W3-C5: a supply-gated regime kind's supply (`vcc - gnd`) at `v` and
    /// its power-on level (classic's `_icPowerInfo` floor), for the
    /// power-edge chatter (`rail_ic_power_chatter`); `None` for a kind with
    /// no supply window, or one that can never power up.
    fn supply_floor(&self, _v: &[f64]) -> Option<(f64, f64)> {
        None
    }
    /// Its charge network's topology, voltage-free (N8 item 3): whether a
    /// capacitance can couple terminal `t` to terminal `u > t` (`None`: to
    /// the datum, a row of `C` that does not sum to zero) at some voltage. A
    /// charge's membership of a rail's cluster is decided by this, not by
    /// its capacitance at one voltage (0 there for a nonlinear one). Every
    /// pair and every terminal to the datum for a dynamic kind unless it
    /// says otherwise.
    fn charge_couples(&self, _t: usize, _u: Option<usize>) -> bool {
        Self::DYNAMIC
    }
    /// W3-O2: terminal `t`'s charge starts at rest, not uncharged: at the
    /// load's seed solve, while its slot holds no charge (nothing carried),
    /// its charge current is left out of its KCL row (the seed solves it at
    /// its operating point) and the slot commits the law's charge there.
    /// Only for a terminal whose charge couples to itself and the datum
    /// alone (an op-amp's pole node: classic's state `u` starts at the
    /// operating point, AR:785-790, where a capacitor starts uncharged).
    fn rests_at_seed(&self, _t: usize) -> bool {
        false
    }
}

/// One placed device: its terminals resolved against the partition that
/// stamps it (a local index, or a node read through the live boundary), or
/// against the published array (every pin `local: None`) for the KCL and the
/// readout.
pub(crate) struct Placed<K: DeviceKernel> {
    pub device: u32,
    pub pins: [DynPin; MAX_T],
    pub k: K,
    pub state: K::State,
    pub regime: u8,
    /// W3R5 item 3: in thermal shutdown (the slow layer's flag, set by
    /// `apply_stamp`): the regime is [`DeviceKernel::SHUTDOWN`]'s, no law
    /// proposes another, and the device heats by 0.
    pub forced: bool,
    /// W3-G2: a regime ping-pong's hold (D-K 1.5, as the F5/R113 duty
    /// holds a chip at its power edge): every evaluation is Filippov's
    /// average `(1 - duty) eval(regime) + duty eval(duty_to)`; 0 when free.
    /// Only a regime kind ever sets it (`K::REGIMES > 1`, a constant).
    pub duty: f64,
    pub duty_to: u8,
}

impl<K: DeviceKernel> Clone for Placed<K> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<K: DeviceKernel> Copy for Placed<K> {}

impl<K: DeviceKernel> std::fmt::Debug for Placed<K> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Placed").field("device", &self.device).field("pins", &&self.pins[..K::T]).field("k", &self.k).field("state", &self.state).field("regime", &self.regime).field("duty", &(self.duty_to, self.duty)).finish()
    }
}

/// Written by hand (the generator cannot bound `K::State`): a placed device
/// owns no heap.
impl<K: DeviceKernel> crate::snapshot::HeapBytes for Placed<K> {
    fn heap_bytes(&self, _: &mut crate::snapshot::Walk) -> usize {
        0
    }
}

impl<K: DeviceKernel> Placed<K> {
    fn new(device: usize, device_rec: &Device, k: K, resolve: &impl Fn(usize) -> DynPin) -> Self {
        // W3-O2: a kind's internal unknowns are nodes of their own, appended
        // to the record's pins by `partition::expand_kernel_internals` before
        // anything places it, so they resolve, stamp, solve and integrate as
        // any node does.
        assert_eq!(device_rec.pins.len(), K::T, "a kernel record has its kind's pin count, its internal nodes appended");
        let mut pins = [DynPin { local: None, node: 0 }; MAX_T];
        for (slot, pin) in pins.iter_mut().zip(&device_rec.pins) {
            *slot = resolve(pin.node);
        }
        Placed { device: device as u32, pins, k, state: K::State::default(), regime: K::START, forced: false, duty: 0.0, duty_to: 0 }
    }

    /// The law's evaluation in `regime`, under the hold's duty when one holds
    /// it (W3-G2): a smooth kind is the plain `eval` (the test folds away).
    #[inline(always)]
    fn eval_k(&self, v: &[f64], st: &K::State, regime: u8, want: Want, out: &mut Eval) {
        if K::REGIMES > 1 && self.duty > 0.0 && self.k.eval_held(v, st, regime, self.duty_to, self.duty, want, out) {
            return;
        }
        self.k.eval(v, st, regime, want, out);
        if K::REGIMES > 1 && self.duty > 0.0 {
            let mut o = Eval::ZERO;
            self.k.eval(v, st, self.duty_to, want, &mut o);
            let (a, b) = (1.0 - self.duty, self.duty);
            for k in 0..MAX_T {
                out.i[k] = a * out.i[k] + b * o.i[k];
                out.q[k] = a * out.q[k] + b * o.q[k];
                for l in 0..MAX_T {
                    out.g[k][l] = a * out.g[k][l] + b * o.g[k][l];
                    out.c[k][l] = a * out.c[k][l] + b * o.c[k][l];
                }
            }
        }
    }

    /// The held state `(regime, duty_to, duty)` (W3-G2).
    pub(crate) fn held(&self) -> crate::solve::regime::Held {
        crate::solve::regime::Held { regime: self.regime, to: self.duty_to, duty: self.duty }
    }

    fn set_held(&mut self, h: crate::solve::regime::Held) {
        (self.regime, self.duty_to, self.duty) = (h.regime, h.to, h.duty);
    }

    /// The terminal at local node `l` and its `c_tt` where its charge (linear:
    /// read at 0 V) couples it to non-free terminals alone.
    fn plate(&self, l: usize) -> Option<(usize, f64)> {
        let t = (0..K::T).find(|&t| self.pins[t].local == Some(l))?;
        let mut e = Eval::ZERO;
        self.eval_k(&[0.0; MAX_T][..K::T], &self.state, self.regime, Want { jacobian: false, charge: true }, &mut e);
        let c = e.c[t][t];
        let others_fixed = (0..K::T).all(|u| u == t || e.c[t][u] == 0.0 || self.pins[u].local.is_none());
        (c > 0.0 && others_fixed).then_some((t, c))
    }

    /// Its (linear: read at 0 V) charge as one state, `q_1 = -q_0` for a
    /// pair (N10 item 1): every column of `C` sums to zero, so no charge
    /// leaves it (a capacitance to the datum makes its charges two).
    fn one_charge(&self) -> bool {
        let mut e = Eval::ZERO;
        self.eval_k(&[0.0; MAX_T][..K::T], &self.state, self.regime, Want { jacobian: false, charge: true }, &mut e);
        (0..K::T).all(|u| {
            let (sum, scale) = (0..K::T).fold((0.0, 0.0), |(s, a), t| (s + e.c[t][u], a + e.c[t][u].abs()));
            sum.abs() <= 1e-12 * scale
        })
    }

    /// The plate generalised (N10 item 1): where the block of its (linear:
    /// read at 0 V) `C` over its local terminals is invertible, those
    /// terminals move by `dv_L = C_LL^-1 dq_L` while its fixed ones hold,
    /// so each is its charges' map. For local node `l`, its terminal's row
    /// of `C_LL^-1` over every terminal (0 at a fixed one).
    fn plate_row(&self, l: usize) -> Option<[f64; MAX_T]> {
        let t = (0..K::T).find(|&t| self.pins[t].local == Some(l))?;
        let mut e = Eval::ZERO;
        self.eval_k(&[0.0; MAX_T][..K::T], &self.state, self.regime, Want { jacobian: false, charge: true }, &mut e);
        let mut idx = [0usize; MAX_T];
        let mut m = 0;
        for u in 0..K::T {
            if self.pins[u].local.is_some() {
                idx[m] = u;
                m += 1;
            }
        }
        // `C_LL^T y = e_t`: `y` is row `t` of `C_LL^-1`.
        let (mut at, mut rhs) = ([[0.0; MAX_T]; MAX_T], [0.0; MAX_T]);
        for r in 0..m {
            for c in 0..m {
                at[r][c] = e.c[idx[c]][idx[r]];
            }
            rhs[r] = if idx[r] == t { 1.0 } else { 0.0 };
        }
        let y = solve_small(at, rhs, m);
        // A singular block (a conserved pair's, both plates free) leaves a
        // pivotless unknown at 0: the check fails it.
        let scale = (0..m).flat_map(|r| (0..m).map(move |c| (r, c))).map(|(r, c)| at[r][c].abs()).fold(0.0, f64::max);
        let exact = (0..m).all(|r| {
            let lhs: f64 = (0..m).map(|c| at[r][c] * y[c]).sum();
            (lhs - rhs[r]).abs() <= 1e-9
        });
        if !(scale > 0.0) || !exact || !y[..m].iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut row = [0.0; MAX_T];
        for r in 0..m {
            row[idx[r]] = y[r];
        }
        Some(row)
    }

    /// Its terminal count (pins and internal unknowns).
    #[inline]
    pub(crate) fn t(&self) -> usize {
        K::T
    }

    /// Whether its kind has charges.
    #[inline]
    pub(crate) fn dynamic(&self) -> bool {
        K::DYNAMIC
    }

    /// Its charge about `x` as a capacitor network, handed to `f` one
    /// branch at a time: `(t, Some(u), C)` between terminals `t < u`
    /// (`c[t][u] = -C`), `(t, None, C)` a row's sum, a capacitance to a
    /// fixed node. `false` where the matrix is not a capacitor network's
    /// (asymmetric, or a negative capacitance), which neither a rate bound
    /// nor a branch solve covers.
    fn charge_network(&self, x: &[f64], bnd: &Bnd, f: impl FnMut(usize, Option<usize>, f64)) -> bool {
        self.charge_network_at(&self.voltages(x, bnd), f)
    }

    /// Whether its charge's `C` about `x` is finite and symmetric, the half
    /// of [`Self::charge_network`]'s check a CC rail's charge balance needs
    /// (N9 item 3): the balance sums its cluster's KCL rows, where a
    /// device's charge currents cancel only if its charge stays inside,
    /// each column of `C` summing to zero as its rows do (a coupling to the
    /// datum is the topology's, which the balance declines). A symmetric `C`
    /// with a positive off-diagonal (a negative capacitance) is conserved:
    /// its cancellation is KCL, and judged by sign at the seed's `x` a
    /// nonlinear law read outside its domain (`q = c1 v^2` across a rail the
    /// seed has moved 48 V under its far node, N8 item 3's board) would
    /// leave its cluster again.
    ///
    /// N10 item 3 (N9V): and each row summing to zero, or its coupling to
    /// the datum declared ([`DeviceKernel::charge_couples`]`(t, None)`, which
    /// the balance declines): a symmetric `C` whose charge leaves to a datum
    /// its topology does not name joined the cluster and was cancelled (a
    /// CC seed put `a` at 25 V, its companion at 2e-5 V).
    ///
    /// N11 item 3 (N10V): and each nonzero coupling `C[t][u]` declared
    /// ([`DeviceKernel::charge_couples`]`(t, Some(u))`): the balance's
    /// cluster grows along the declared topology, so an undeclared pair
    /// took charge out of a cluster that cancelled it (a rail-to-`b`
    /// coupling left `b` outside {rail, a}: `a` at 26 V, its companion 1 V).
    fn charge_conserved(&self, x: &[f64], bnd: &Bnd) -> bool {
        let v = self.voltages(x, bnd);
        let mut e = Eval::ZERO;
        self.eval_k(&v[..K::T], &self.state, self.regime, Want { jacobian: false, charge: true }, &mut e);
        let mut scales = [0.0; MAX_T];
        for (t, s) in scales.iter_mut().enumerate().take(K::T) {
            *s = e.c[t][..K::T].iter().map(|c| c.abs()).sum();
        }
        (0..K::T).all(|t| {
            let row: f64 = e.c[t][..K::T].iter().sum();
            // N12 item 3a (N11V): a coupling at roundoff is none, as a row
            // sum there is zero. N13 item 3 (N12V): roundoff of the smaller
            // of its two rows, where it may be all of that row's charge (a
            // 1 fF node on a 1 F one).
            let symmetric = (t..K::T).all(|u| {
                let (c, d) = (e.c[t][u], e.c[u][t]);
                c.is_finite() && d.is_finite() && (c - d).abs() <= 1e-12 * (c.abs() + d.abs()) && (u == t || c.abs() <= 1e-12 * scales[t].min(scales[u]) || self.k.charge_couples(t, Some(u)))
            });
            symmetric && (row.abs() <= 1e-12 * scales[t] || self.k.charge_couples(t, None))
        })
    }

    /// [`Self::charge_network`] at terminal voltages `v`.
    fn charge_network_at(&self, v: &[f64; MAX_T], mut f: impl FnMut(usize, Option<usize>, f64)) -> bool {
        let mut e = Eval::ZERO;
        self.eval_k(&v[..K::T], &self.state, self.regime, Want { jacobian: false, charge: true }, &mut e);
        for t in 0..K::T {
            let scale: f64 = e.c[t][..K::T].iter().map(|c| c.abs()).sum();
            let mut row = 0.0;
            for u in 0..K::T {
                row += e.c[t][u];
                if u > t {
                    let (c, d) = (e.c[t][u], e.c[u][t]);
                    if !c.is_finite() || (c - d).abs() > 1e-12 * (c.abs() + d.abs()) || c > 0.0 {
                        return false;
                    }
                    if c != 0.0 {
                        f(t, Some(u), -c);
                    }
                }
            }
            if row.abs() > 1e-12 * scale {
                if row < 0.0 {
                    return false;
                }
                f(t, None, row);
            }
        }
        true
    }

    /// Each coupling of its charge topology ([`DeviceKernel::charge_couples`])
    /// as its two ends' local indices (`None`: a non-free node or the datum).
    fn charge_topology(&self, bnd: &Bnd, mut f: impl FnMut(Option<usize>, Option<usize>)) {
        for t in 0..K::T {
            for u in t + 1..K::T {
                if self.k.charge_couples(t, Some(u)) {
                    f(bnd.local(&self.pins[t]), bnd.local(&self.pins[u]));
                }
            }
            if self.k.charge_couples(t, None) {
                f(bnd.local(&self.pins[t]), None);
            }
        }
    }

    /// Each pairwise capacitance of its (linear) charge, `(local, local, C,
    /// 0)` with `None` a terminal on a non-free node, pushed to `out`
    /// ([`Self::charge_network`]).
    fn charge_caps(&self, x: &[f64], bnd: &Bnd, out: &mut Vec<(Option<usize>, Option<usize>, f64, f64)>) -> bool {
        let pins = &self.pins;
        self.charge_network(x, bnd, |t, u, c| out.push((bnd.local(&pins[t]), u.and_then(|u| bnd.local(&pins[u])), c, 0.0)))
    }

    /// Its charge as branches for a branch solve (N5 item 4,
    /// [`ChargeBranch`]): slots numbered from `base`, each branch's voltage
    /// the one it holds at `x`; with the charges `q_prev` it carries (its
    /// slots'), the one those hold (N7 item 2): `x` is a step from them, the
    /// seed's 1 ps companion moving each terminal by `i SEED_H / C`, which a
    /// capacitor's branch (its `vc`) never sees. `C dv = q(x) - q_prev` at
    /// `x`'s `C` (exact for a linear charge), a terminal no capacitance pins
    /// left where it is. N9 item 1: `q(v) = q_prev` solved by Newton from
    /// `x` ([`Self::held_voltages`]), not one step of it (exact only for a
    /// linear charge), and the network read at the voltages the charge
    /// holds: a charge whose `C` is 0 at `x` still holds its branch.
    fn charge_branches(&self, x: &[f64], bnd: &Bnd, base: usize, q_prev: Option<&[f64]>, out: &mut Vec<ChargeBranch>) -> bool {
        let mut v = self.voltages(x, bnd);
        if let Some(q_prev) = q_prev {
            // N10 item 2: a carried charge no voltage holds has no branch.
            let Some(held) = self.held_voltages(v, q_prev) else { return false };
            v = held;
        }
        let pins = &self.pins;
        self.charge_network_at(&v, |t, u, c| {
            out.push(ChargeBranch { t: base + t, u: u.map(|u| base + u), pin_t: pins[t], pin_u: u.map(|u| pins[u]), v: v[t] - u.map_or(0.0, |u| v[u]), c });
        })
    }

    /// The terminal voltages at which its charge is `q_prev`, from `v` (N9
    /// item 1): Newton on `q(v) = q_prev`, a terminal no capacitance pins
    /// left where it is, until a step moves no terminal past a millionth of
    /// W0's voltage tolerance (`V_ABS + REL |v|`, curvature.rs); a linear
    /// charge lands in one step and confirms in the next. Where `C` is 0 at
    /// an iterate (`q = c1 v^2` at 0 V, a double root's floor), Newton
    /// cannot step: the safe start there is the chord over a 1 V probe
    /// toward the carried charge, after which `C` is not 0 and Newton goes
    /// on. N10 item 2: `None` where it does not converge, a carried charge
    /// no voltage reaches (below a parabola's vertex the iterates wander,
    /// and the last could sit where `C > 0` and hold a branch at a voltage
    /// that does not carry `q_prev`), or a residual no step can move: the
    /// caller keeps the companion, as an unsolvable split does.
    fn held_voltages(&self, mut v: [f64; MAX_T], q_prev: &[f64]) -> Option<[f64; MAX_T]> {
        const ITERS: usize = 80;
        const PROBE_V: f64 = 1.0;
        let eval = |v: &[f64; MAX_T]| {
            let mut e = Eval::ZERO;
            self.eval_k(&v[..K::T], &self.state, self.regime, Want { jacobian: false, charge: true }, &mut e);
            e
        };
        let mut e = eval(&v);
        for _ in 0..ITERS {
            let mut dq = [0.0; MAX_T];
            for t in 0..K::T {
                dq[t] = e.q[t] - q_prev[t];
            }
            if dq[..K::T].iter().all(|&d| d == 0.0) {
                return Some(v);
            }
            let mut dv = solve_small(e.c, dq, K::T);
            if dv[..K::T].iter().all(|&d| d == 0.0) {
                let mut chord = [[0.0; MAX_T]; MAX_T];
                for u in 0..K::T {
                    let s = if dq[u] > 0.0 { -PROBE_V } else { PROBE_V };
                    let mut w = v;
                    w[u] += s;
                    let ew = eval(&w);
                    for t in 0..K::T {
                        chord[t][u] = (ew.q[t] - e.q[t]) / s;
                    }
                }
                dv = solve_small(chord, dq, K::T);
            }
            if !dv[..K::T].iter().all(|d| d.is_finite()) || dv[..K::T].iter().all(|&d| d == 0.0) {
                return None;
            }
            let mut moved = false;
            for t in 0..K::T {
                v[t] -= dv[t];
                moved |= dv[t].abs() > 1e-6 * (1e-4 + 1e-3 * v[t].abs());
            }
            if !moved {
                return Some(v);
            }
            e = eval(&v);
        }
        None
    }

    #[inline]
    fn voltages(&self, x: &[f64], bnd: &Bnd) -> [f64; MAX_T] {
        let mut v = [0.0; MAX_T];
        for t in 0..K::T {
            v[t] = pin_voltage(&self.pins[t], x, bnd);
        }
        v
    }

    /// The terminal voltages read from the published array (pins placed
    /// globally).
    #[inline]
    fn voltages_global(&self, voltages: &[f64]) -> [f64; MAX_T] {
        let mut v = [0.0; MAX_T];
        for t in 0..K::T {
            v[t] = voltages[self.pins[t].node];
        }
        v
    }

    /// The Newton stamp about the iterate `x`: `a[k][l] += g_kl` for every
    /// pair of local terminals and `b[k] -= i_k - sum_l g_kl v_l` over the
    /// local `l`. A terminal on a non-free node has no row, and its column
    /// cancels against its own value (it does not move inside the solve), so
    /// it enters only through `i_k`.
    pub(crate) fn stamp(&self, size: usize, a: &mut [f64], b: &mut [f64], x: &[f64], bnd: &Bnd) {
        let v = self.voltages(x, bnd);
        let mut e = Eval::ZERO;
        self.eval_k(&v[..K::T], &self.state, self.regime, Want::STAMP, &mut e);
        let mut local = [None; MAX_T];
        for t in 0..K::T {
            local[t] = bnd.local(&self.pins[t]);
        }
        for k in 0..K::T {
            let Some(lk) = local[k] else { continue };
            let mut rhs = e.i[k];
            for l in 0..K::T {
                if let Some(ll) = local[l] {
                    let g = e.g[k][l];
                    a[lk * size + ll] += g;
                    rhs -= g * v[l];
                }
            }
            b[lk] -= rhs;
        }
    }

    /// W3-G: the held regime's signed boundary distances at the iterate `x`
    /// ([`DeviceKernel::switching`]); unused slots stay 0.
    pub(crate) fn switching_at(&self, x: &[f64], bnd: &Bnd, out: &mut [f64; SWITCHING_MAX]) {
        *out = [0.0; SWITCHING_MAX];
        // A held device's distance sits on its boundary: no crossing.
        if self.duty > 0.0 {
            return;
        }
        let v = self.voltages(x, bnd);
        self.k.switching(&v[..K::T], &self.state, self.regime, out);
    }

    /// FLOORFLIP2: whether a hold `from` -> `to` at `x` sits on the
    /// power-on level ([`DeviceKernel::supply_edge`]): the chip alternating
    /// at its power edge, held.
    pub(crate) fn holds_supply_edge(&self, x: &[f64], bnd: &Bnd, from: u8, to: u8) -> bool {
        let v = self.voltages(x, bnd);
        self.k.supply_edge().is_some_and(|k| k == self.k.hold_boundary(&v[..K::T], &self.state, from, to))
    }

    /// W3-C5: [`DeviceKernel::supply_floor`] at the iterate `x`.
    pub(crate) fn supply_floor_at(&self, x: &[f64], bnd: &Bnd) -> Option<(f64, f64)> {
        let v = self.voltages(x, bnd);
        self.k.supply_floor(&v[..K::T])
    }

    /// W3-G2: the boundary distance of a hold `from` -> `to` at `x`
    /// whatever the duty (the hold's fit drives it to 0). FLOORFLIP2: the
    /// slot the kind names ([`DeviceKernel::hold_boundary`]); the first
    /// slot read the lm393's unit 1 input for a hold at its power edge,
    /// which no duty moves, so every such hold was released at once.
    pub(crate) fn distance_at(&self, x: &[f64], bnd: &Bnd, from: u8, to: u8) -> f64 {
        let v = self.voltages(x, bnd);
        let mut out = [0.0; SWITCHING_MAX];
        self.k.switching(&v[..K::T], &self.state, from, &mut out);
        out[self.k.hold_boundary(&v[..K::T], &self.state, from, to)]
    }

    /// W3X6: [`Self::distance_at`] at the published `voltages`.
    pub(crate) fn distance_global(&self, voltages: &[f64]) -> f64 {
        let v = self.voltages_global(voltages);
        let mut out = [0.0; SWITCHING_MAX];
        self.k.switching(&v[..K::T], &self.state, self.regime, &mut out);
        out[0]
    }

    /// W3-G: the regime the law takes at the iterate `x` from the held one
    /// ([`DeviceKernel::regime_of`]).
    pub(crate) fn regime_at(&self, x: &[f64], bnd: &Bnd) -> u8 {
        if self.duty > 0.0 || self.forced {
            return self.regime;
        }
        let v = self.voltages(x, bnd);
        self.k.regime_of(&v[..K::T], &self.state, self.regime)
    }

    /// W3-R2: the regime taken for a proposed flip to `to` inside one
    /// instant ([`DeviceKernel::within_solve`]); a held device takes it.
    pub(crate) fn admit(&self, first: bool, seen: u32, to: u8) -> u8 {
        if self.forced {
            return self.regime;
        }
        if self.duty > 0.0 {
            return to;
        }
        self.k.within_solve(first, seen, self.regime, to)
    }

    /// W3-G2: the regime the law takes at `x` from `from` (the hold's
    /// release reads it at each end of its duty).
    pub(crate) fn regime_from(&self, x: &[f64], bnd: &Bnd, from: u8) -> u8 {
        let v = self.voltages(x, bnd);
        self.k.regime_of(&v[..K::T], &self.state, from)
    }

    /// The evaluation at the published voltages (pins placed globally).
    pub(crate) fn eval_global(&self, voltages: &[f64]) -> ([f64; MAX_T], Eval) {
        let v = self.voltages_global(voltages);
        let mut e = Eval::ZERO;
        self.eval_k(&v[..K::T], &self.state, self.regime, Want::CURRENT, &mut e);
        (v, e)
    }

    /// As a direct device of a hub rail (N11 item 1): its current drawn
    /// from the rail, the sum of its rail terminals', with every rail
    /// terminal at `u` and the others at the published voltages, and that
    /// draw's slope in `u`; `far(node, g)` per non-rail terminal, `g` the
    /// draw's slope in that node's voltage.
    pub(crate) fn rail_draw(&self, voltages: &[f64], rail: usize, u: f64, mut far: impl FnMut(usize, f64)) -> (f64, f64) {
        let mut v = self.voltages_global(voltages);
        let on = |t: usize| self.pins[t].node == rail;
        for t in (0..K::T).filter(|&t| on(t)) {
            v[t] = u;
        }
        let mut e = Eval::ZERO;
        self.eval_k(&v[..K::T], &self.state, self.regime, Want { jacobian: true, charge: false }, &mut e);
        let (mut i, mut g) = (0.0, 0.0);
        for t in (0..K::T).filter(|&t| on(t)) {
            i += e.i[t];
            for s in 0..K::T {
                if on(s) {
                    g += e.g[t][s];
                }
            }
        }
        for s in (0..K::T).filter(|&s| !on(s)) {
            far(self.pins[s].node, (0..K::T).filter(|&t| on(t)).map(|t| e.g[t][s]).sum());
        }
        (i, g)
    }

    /// The current into terminal `t` at the published voltages.
    pub(crate) fn terminal_current(&self, t: usize, voltages: &[f64]) -> f64 {
        self.eval_global(voltages).1.i[t]
    }

    /// `elementI` at the published voltages.
    pub(crate) fn element_current(&self, voltages: &[f64]) -> f64 {
        let (v, e) = self.eval_global(voltages);
        self.k.element_current(&v[..K::T], &e)
    }

    /// Its kind's Newton limiting (D-K 1.2) on one iterate: the terminal
    /// voltages at `new` and at `old`, the kind's `limit` told which
    /// terminals are unknowns below `writable` (a terminal on a boundary, or
    /// one resolved to an unknown at or past `writable`, a rail column or
    /// the other state's, is read, never written), and every free terminal
    /// written back into `new`. `old = None`: `new` is the solve's starting
    /// iterate, and the kind's `start` runs instead (N4 item 1a). Returns the
    /// kind's verdict: whether it limited.
    pub(crate) fn limit(&self, new: &mut [f64], old: Option<&[f64]>, bnd: &Bnd, writable: usize) -> bool {
        let mut v_new = self.voltages(new, bnd);
        let mut local = [None; MAX_T];
        let mut free = [false; MAX_T];
        for t in 0..K::T {
            local[t] = bnd.local(&self.pins[t]).filter(|&l| l < writable);
            free[t] = local[t].is_some();
        }
        let moved = match old {
            Some(old) => {
                let v_old = self.voltages(old, bnd);
                self.k.limit(&mut v_new[..K::T], &v_old[..K::T], &free[..K::T])
            }
            None => self.k.start(&mut v_new[..K::T], &free[..K::T]),
        };
        if !moved {
            return false;
        }
        for t in 0..K::T {
            if let Some(l) = local[t] {
                new[l] = v_new[t];
            }
        }
        true
    }

    /// The charge companion's stamp about the iterate `x` (N4 item 2): each
    /// terminal's charge current `i_q = alpha q + hist` and its Jacobian
    /// `alpha C`, rows as [`Self::stamp`] assembles them (the stamp's own
    /// `i` and `g` are not repeated: the two superpose). `hist` the
    /// device's per-terminal history (`be_hist`, `trap_hist`, a BDF2
    /// stage's).
    ///
    /// N9 item 5: a constant charge (`q = q(0) + C v`) puts `alpha (q(v) -
    /// C v)` on the right-hand side as `alpha q` at its local terminals'
    /// voltages zeroed, not as the difference of two `alpha C v` (5e6 A for
    /// 1 uF at 5 V over a 1 ps seed), whose rounding (1e-9 A) moved with the
    /// iterate: a rail sensitivity's finite difference (`rail_sensitivity`,
    /// 1 uV) read it as 9e-4 S of draw, and a battery's seed rail sat 1.2 uV
    /// above the capacitor twin's, whose companion's right-hand side is its
    /// history alone.
    pub(crate) fn stamp_charge(&self, size: usize, a: &mut [f64], b: &mut [f64], x: &[f64], bnd: &Bnd, alpha: f64, hist: &[f64], seed: bool) {
        let v = self.voltages(x, bnd);
        let want = Want { jacobian: false, charge: true };
        let mut e = Eval::ZERO;
        self.eval_k(&v[..K::T], &self.state, self.regime, want, &mut e);
        let constant = self.k.constant_charge();
        let mut q_fixed = [0.0; MAX_T];
        if constant {
            let mut v0 = v;
            for t in 0..K::T {
                if bnd.local(&self.pins[t]).is_some() {
                    v0[t] = 0.0;
                }
            }
            let mut e0 = Eval::ZERO;
            self.eval_k(&v0[..K::T], &self.state, self.regime, want, &mut e0);
            q_fixed = e0.q;
        }
        for k in 0..K::T {
            let Some(lk) = bnd.local(&self.pins[k]) else { continue };
            if seed && hist[k] == 0.0 && self.k.rests_at_seed(k) {
                continue;
            }
            let mut rhs = alpha * if constant { q_fixed[k] } else { e.q[k] } + hist[k];
            for l in 0..K::T {
                if let Some(ll) = bnd.local(&self.pins[l]) {
                    let g = alpha * e.c[k][l];
                    a[lk * size + ll] += g;
                    if !constant {
                        rhs -= g * v[l];
                    }
                }
            }
            b[lk] -= rhs;
        }
    }

    /// Each terminal's charge at the solved `x` into `q`, and its charge
    /// current `alpha q + hist` into `i`.
    pub(crate) fn charge_end(&self, x: &[f64], bnd: &Bnd, alpha: f64, hist: &[f64], q: &mut [f64], i: &mut [f64], seed: bool) {
        let v = self.voltages(x, bnd);
        let mut e = Eval::ZERO;
        self.eval_k(&v[..K::T], &self.state, self.regime, Want { jacobian: false, charge: true }, &mut e);
        for k in 0..K::T {
            q[k] = e.q[k];
            let rest = seed && hist[k] == 0.0 && self.k.rests_at_seed(k);
            i[k] = if rest { 0.0 } else { alpha * e.q[k] + hist[k] };
        }
    }

    /// N12 item 1: with every pin fixed (`fixed(node)`), its charge
    /// current per terminal where its nodes move at `rate(node)` V/s:
    /// `dq/dt = C(v) dv/dt` at the published voltages. The ideal sources
    /// that fix its nodes carry its charge with them, so this is exact; a
    /// step's impulse is not published, as a fixed-pair capacitor's is not
    /// (rule 2a). `None` for a memoryless device or one with a free pin.
    #[cold]
    #[inline(never)]
    fn fixed_charge_currents(&self, voltages: &[f64], fixed: &dyn Fn(usize) -> bool, rate: &dyn Fn(usize) -> f64) -> Option<[f64; MAX_T]> {
        if !self.dynamic() || !self.pins[..K::T].iter().all(|q| fixed(q.node)) {
            return None;
        }
        let v = self.voltages_global(voltages);
        let mut e = Eval::ZERO;
        self.eval_k(&v[..K::T], &self.state, self.regime, Want { jacobian: false, charge: true }, &mut e);
        let mut iq = [0.0; MAX_T];
        for (t, i) in iq.iter_mut().enumerate().take(K::T) {
            *i = (0..K::T).map(|u| e.c[t][u] * rate(self.pins[u].node)).sum();
        }
        Some(iq)
    }

    /// The evaluation at the published voltages with the committed charge
    /// currents `iq` (one per terminal) added to its terminal currents.
    fn eval_global_with(&self, voltages: &[f64], iq: Option<&[f64]>) -> ([f64; MAX_T], Eval) {
        let (v, mut e) = self.eval_global(voltages);
        if let Some(iq) = iq {
            for k in 0..K::T {
                e.i[k] += iq[k];
            }
        }
        (v, e)
    }

    /// Every terminal's node and current at the published voltages, for the
    /// source KCL.
    pub(crate) fn for_each_terminal_current(&self, voltages: &[f64], mut f: impl FnMut(usize, f64)) {
        let (_, e) = self.eval_global(voltages);
        for t in 0..K::T {
            f(self.pins[t].node, e.i[t]);
        }
    }
}

/// `a x = b` for the leading `n` x `n` block (a device's capacitance, `n <=
/// MAX_T`) by Gaussian elimination with partial pivoting; a column with no
/// pivot (a floating terminal's gauge, a terminal no charge reaches) leaves
/// its unknown at 0 (N7 item 2).
fn solve_small(mut a: [[f64; MAX_T]; MAX_T], mut b: [f64; MAX_T], n: usize) -> [f64; MAX_T] {
    let scale = (0..n).flat_map(|r| (0..n).map(move |c| (r, c))).map(|(r, c)| a[r][c].abs()).fold(0.0, f64::max);
    let mut pivot_of = [usize::MAX; MAX_T];
    let mut row = 0;
    for col in 0..n {
        if row == n {
            break;
        }
        let p = (row..n).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs())).expect("a row");
        if !(a[p][col].abs() > 1e-12 * scale) {
            continue;
        }
        a.swap(row, p);
        b.swap(row, p);
        for r in 0..n {
            if r != row && a[r][col] != 0.0 {
                let f = a[r][col] / a[row][col];
                for c in col..n {
                    a[r][c] -= f * a[row][c];
                }
                b[r] -= f * b[row];
            }
        }
        pivot_of[col] = row;
        row += 1;
    }
    let mut x = [0.0; MAX_T];
    for col in 0..n {
        if pivot_of[col] != usize::MAX {
            let r = pivot_of[col];
            x[col] = b[r] / a[r][col];
        }
    }
    x
}

/// One branch of a dynamic kernel's charge network in a branch solve (N5
/// item 4): its current, an unknown, flows into terminal slot `t` (a
/// partition's kernel charge slots, from 0) and out of `u` (`None`: to a
/// fixed node), and it holds the voltage `v` across `pin_t` and `pin_u`;
/// `c` its capacitance about the solve's `x`, which splits a current the
/// branch shares with another held branch in a loop (N6 item 1).
#[derive(Debug, Clone, Copy)]
pub(crate) struct ChargeBranch {
    pub t: usize,
    pub u: Option<usize>,
    pub pin_t: DynPin,
    pub pin_u: Option<DynPin>,
    pub v: f64,
    pub c: f64,
}

/// The charge companion of one integration stage (D-K 1.2): the charge
/// current `i_q = alpha q + hist` and its Jacobian `alpha C`, with `hist`
/// the stage's history term per terminal. Backward Euler is `alpha = 1/h`,
/// `hist = -q_prev/h`; the trapezoid `alpha = 2/h`, `hist = -2 q_prev/h -
/// i_prev`; a TR-BDF2 stage its own pair, as `stepped.rs` sequences them for
/// a capacitor. N2 calls it from the stepped stamp; it folds into `e` before
/// [`Placed::stamp`]'s row assembly reads `i` and `g`.
#[allow(dead_code)] // N2's call site
pub(crate) fn apply_charge(e: &mut Eval, t: usize, alpha: f64, hist: &[f64]) {
    for k in 0..t {
        e.i[k] += alpha * e.q[k] + hist[k];
        for l in 0..t {
            e.g[k][l] += alpha * e.c[k][l];
        }
    }
}

/// The backward-Euler history term of one terminal.
#[allow(dead_code)] // N2's call site
pub(crate) fn be_hist(q_prev: f64, h: f64) -> f64 {
    -q_prev / h
}

/// The trapezoid history term of one terminal, from its last accepted charge
/// current.
#[allow(dead_code)] // N2's call site
pub(crate) fn trap_hist(q_prev: f64, i_prev: f64, h: f64) -> f64 {
    -2.0 * q_prev / h - i_prev
}

/// Statically dispatched solver entries (R120): a solver generic over this
/// marker compiles a `NoKernels` body that holds no kernel code, and a
/// `WithKernels` one that stamps the partition's [`KernelSet`].
pub(crate) trait KernelMode {
    const ON: bool;
}

pub(crate) struct NoKernels;
pub(crate) struct WithKernels;

impl KernelMode for NoKernels {
    const ON: bool = false;
}

impl KernelMode for WithKernels {
    const ON: bool = true;
}

/// A kernel family: one per [`KernelSet`] field, for a KCL term to name the
/// `Vec` it indexes. `Clone` and the heap walk are written by hand: with no
/// family compiled in the enum is empty, and the generated walk's match on
/// `&Self` would not be exhaustive.
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum KernelFamily {
    /// W3-T1: `bjt_npn` and `bjt_pnp` (one law, the kind sets its polarity).
    Bjt,
    /// W3-T2: `nmos` and `pmos` (one law, the kind sets its polarity).
    Mos,
    #[cfg(test)]
    TestDiode,
    #[cfg(test)]
    TestVccs,
    #[cfg(test)]
    TestExp,
    #[cfg(test)]
    TestCharge,
    #[cfg(test)]
    TestPole,
    #[cfg(test)]
    TestTriangle,
    #[cfg(test)]
    TestClamp,
    #[cfg(test)]
    TestComparator,
    /// W3-C: the lm393 (a regime kind) and the tl431 (smooth).
    Lm393,
    Tl431,
    /// W3-O: the lm358, mcp6002 and lm386 (smooth, one family).
    OpAmp,
    /// W3-R: `linear_reg` and `lm317`, one regime kernel (`devices::regulator`).
    Regulator,
    /// W3-F: `njfet` and `pjfet` (one law, the kind sets its polarity), `opto_npn`,
    /// `scr`, `triac` (regime kinds), `analog_switch` (a regime kind).
    Jfet,
    Opto,
    Scr,
    Triac,
    AnalogSwitch,
    /// W3-X: `dcdc_converter` (`devices::dcdc`).
    Dcdc,
    /// FLOATSRC2: a floating ideal source (`devices::floating_source`).
    FloatingSource,
}

impl Clone for KernelFamily {
    fn clone(&self) -> Self {
        *self
    }
}

impl Copy for KernelFamily {}

impl crate::snapshot::HeapBytes for KernelFamily {
    fn heap_bytes(&self, _: &mut crate::snapshot::Walk) -> usize {
        0
    }
}

/// Where a dynamic device's charge currents come from at one instant: a
/// stepped partition's committed ones (`committed(device)`), or with every
/// pin fixed `C(v) dv/dt` at the rate its nodes move (`fixed(node)`,
/// `rate(node)`). N13 item 4 (N12V): read per placement as a walk reaches
/// it, so a walk over every device is one pass.
pub(crate) struct ChargeAt<'a> {
    pub committed: &'a dyn Fn(usize) -> Option<[f64; MAX_T]>,
    pub fixed: &'a dyn Fn(usize) -> bool,
    pub rate: &'a dyn Fn(usize) -> f64,
}

impl ChargeAt<'_> {
    fn of<K: DeviceKernel>(&self, p: &Placed<K>, voltages: &[f64]) -> Option<[f64; MAX_T]> {
        p.fixed_charge_currents(voltages, self.fixed, self.rate).or_else(|| (self.committed)(p.device as usize))
    }
}

/// Every placed kernel device of one scope (a partition, or a solver's KCL
/// list), one shared slice per family: the placement is immutable once
/// built, so a snapshot or a fork clones a pointer per family (N1V item 4),
/// as `junctions` does. With no family compiled in (a build with no kernel
/// kind, today's release) it is empty and costs nothing.
#[derive(Debug, Clone, Default)]
pub(crate) struct KernelSet {
    pub bjts: Shared<[Placed<Bjt>]>,
    pub moss: Shared<[Placed<Mos>]>,
    #[cfg(test)]
    pub test_diodes: Shared<[Placed<TestDiode>]>,
    #[cfg(test)]
    pub test_vccs: Shared<[Placed<TestVccs>]>,
    #[cfg(test)]
    pub test_exp: Shared<[Placed<TestExpDiode>]>,
    #[cfg(test)]
    pub test_charges: Shared<[Placed<TestCharge>]>,
    #[cfg(test)]
    pub test_poles: Shared<[Placed<TestPole>]>,
    #[cfg(test)]
    pub test_triangles: Shared<[Placed<TestTriangle>]>,
    #[cfg(test)]
    pub test_clamps: Shared<[Placed<TestClamp>]>,
    #[cfg(test)]
    pub test_comparators: Shared<[Placed<TestComparator>]>,
    pub lm393: Shared<[Placed<Lm393>]>,
    pub tl431: Shared<[Placed<Tl431>]>,
    pub opamp: Shared<[Placed<OpAmp>]>,
    pub regulators: Shared<[Placed<Regulator>]>,
    pub jfets: Shared<[Placed<Jfet>]>,
    pub optos: Shared<[Placed<Opto>]>,
    pub scrs: Shared<[Placed<Scr>]>,
    pub triacs: Shared<[Placed<Triac>]>,
    pub analog_switches: Shared<[Placed<AnalogSwitch>]>,
    pub dcdc: Shared<[Placed<Dcdc>]>,
    pub floating_sources: Shared<[Placed<FloatingSource>]>,
}

/// Runs `$body` once per placed device of every family in `$set`, with
/// `$p` bound to a `&Placed<K>` of that family's concrete `K` (one
/// monomorphised loop per family, no per-element match).
macro_rules! for_each_kernel {
    ($set:expr, $p:ident => $body:block) => {{
        let _set = $set;
        for $p in _set.bjts.iter() $body
        for $p in _set.moss.iter() $body
        #[cfg(test)]
        {
            for $p in _set.test_diodes.iter() $body
            for $p in _set.test_vccs.iter() $body
            for $p in _set.test_exp.iter() $body
            for $p in _set.test_charges.iter() $body
            for $p in _set.test_poles.iter() $body
            for $p in _set.test_triangles.iter() $body
            for $p in _set.test_clamps.iter() $body
            for $p in _set.test_comparators.iter() $body
        }
        for $p in _set.lm393.iter() $body
        for $p in _set.tl431.iter() $body
        for $p in _set.opamp.iter() $body
        for $p in _set.regulators.iter() $body
        for $p in _set.jfets.iter() $body
        for $p in _set.optos.iter() $body
        for $p in _set.scrs.iter() $body
        for $p in _set.triacs.iter() $body
        for $p in _set.analog_switches.iter() $body
        for $p in _set.dcdc.iter() $body
        for $p in _set.floating_sources.iter() $body
    }};
}

/// W3-G: runs `$body` with `$p` a `&mut Placed<K>` for every placed device
/// of every family whose kind is a regime kind (`REGIMES > 1`); a smooth
/// family is skipped whole, its shared slice never copied
/// ([`regime_family_mut`]).
macro_rules! for_each_regime_mut {
    ($set:expr, $p:ident => $body:block) => {{
        let _set = $set;
        regime_family_mut(&mut _set.bjts, |$p| $body);
        regime_family_mut(&mut _set.moss, |$p| $body);
        #[cfg(test)]
        {
            regime_family_mut(&mut _set.test_diodes, |$p| $body);
            regime_family_mut(&mut _set.test_vccs, |$p| $body);
            regime_family_mut(&mut _set.test_exp, |$p| $body);
            regime_family_mut(&mut _set.test_charges, |$p| $body);
            regime_family_mut(&mut _set.test_poles, |$p| $body);
            regime_family_mut(&mut _set.test_triangles, |$p| $body);
            regime_family_mut(&mut _set.test_clamps, |$p| $body);
            regime_family_mut(&mut _set.test_comparators, |$p| $body);
        }
        regime_family_mut(&mut _set.lm393, |$p| $body);
        regime_family_mut(&mut _set.tl431, |$p| $body);
        regime_family_mut(&mut _set.opamp, |$p| $body);
        regime_family_mut(&mut _set.regulators, |$p| $body);
        regime_family_mut(&mut _set.jfets, |$p| $body);
        regime_family_mut(&mut _set.optos, |$p| $body);
        regime_family_mut(&mut _set.scrs, |$p| $body);
        regime_family_mut(&mut _set.triacs, |$p| $body);
        regime_family_mut(&mut _set.analog_switches, |$p| $body);
        regime_family_mut(&mut _set.dcdc, |$p| $body);
        regime_family_mut(&mut _set.floating_sources, |$p| $body);
    }};
}

/// One family's devices, mutably, when its kind has regimes: the slice is
/// copied on write (`Shared`), so a snapshot holding the old pointer keeps
/// the old regimes. A smooth family returns at once (`K::REGIMES` is a
/// constant, so the test folds away).
fn regime_family_mut<K: DeviceKernel>(set: &mut crate::shared::Shared<[Placed<K>]>, mut f: impl FnMut(&mut Placed<K>)) {
    if K::REGIMES > 1 {
        for p in set.iter_mut() {
            f(p);
        }
    }
}

/// Whether `p`'s kind has per-solve active sets (W3-R2).
#[inline]
fn shutdown_regime<K: DeviceKernel>(_: &Placed<K>) -> Option<u8> {
    K::SHUTDOWN
}

fn active_sets_of<K: DeviceKernel>(_: &Placed<K>) -> bool {
    K::ACTIVE_SETS
}

/// Whether `p`'s kind is a regime kind (D-K 1.5).
#[inline]
fn is_regime<K: DeviceKernel>(_: &Placed<K>) -> bool {
    K::REGIMES > 1
}

/// W3-G: at most this many signed boundary distances per regime device
/// ([`DeviceKernel::switching`]'s `out`).
pub(crate) const SWITCHING_MAX: usize = 4;
#[allow(unused_imports)] // the stepped and hub stamps (N2) walk a set from outside this module
pub(crate) use for_each_kernel;

/// The kernel family a kind code compiles to, `None` for every other kind.
/// W3-T1's BJTs are the first catalog kinds; the rest land with their packages.
#[inline]
pub(crate) fn family_of(kind: u32) -> Option<KernelFamily> {
    match kind {
        crate::kinds::BJT_NPN | crate::kinds::BJT_PNP => Some(KernelFamily::Bjt),
        crate::kinds::NMOS | crate::kinds::PMOS => Some(KernelFamily::Mos),
        #[cfg(test)]
        TEST_DIODE_KIND => Some(KernelFamily::TestDiode),
        #[cfg(test)]
        TEST_VCCS_KIND => Some(KernelFamily::TestVccs),
        #[cfg(test)]
        TEST_EXP_KIND => Some(KernelFamily::TestExp),
        #[cfg(test)]
        TEST_CHARGE_KIND => Some(KernelFamily::TestCharge),
        #[cfg(test)]
        TEST_POLE_KIND => Some(KernelFamily::TestPole),
        #[cfg(test)]
        TEST_TRIANGLE_KIND => Some(KernelFamily::TestTriangle),
        #[cfg(test)]
        TEST_CLAMP_KIND => Some(KernelFamily::TestClamp),
        #[cfg(test)]
        TEST_COMPARATOR_KIND => Some(KernelFamily::TestComparator),
        crate::kinds::LM393 => Some(KernelFamily::Lm393),
        crate::kinds::TL431 => Some(KernelFamily::Tl431),
        crate::kinds::LM358 | crate::kinds::MCP6002 | crate::kinds::LM386 => Some(KernelFamily::OpAmp),
        crate::kinds::LINEAR_REG | crate::kinds::LM317 => Some(KernelFamily::Regulator),
        crate::kinds::NJFET | crate::kinds::PJFET => Some(KernelFamily::Jfet),
        crate::kinds::OPTO_NPN => Some(KernelFamily::Opto),
        crate::kinds::SCR => Some(KernelFamily::Scr),
        crate::kinds::TRIAC => Some(KernelFamily::Triac),
        crate::kinds::ANALOG_SWITCH => Some(KernelFamily::AnalogSwitch),
        crate::kinds::DCDC_CONVERTER => Some(KernelFamily::Dcdc),
        crate::kinds::FLOATING_SOURCE => Some(KernelFamily::FloatingSource),
        _ => None,
    }
}

/// N14 item 1: a kernel record that is a plain capacitor, its `C`: two
/// terminals, linear (no current, `g` 0), a constant charge whose matrix is
/// `[[c, -c], [-c, c]]` with `c > 0`. On a bench supply's hub rail it joins
/// the rail capacitors as its catalog twin does (`solve` places it as a
/// fixed-pair capacitor of the rail beside its kernel). `None` for any other
/// record.
pub(crate) fn capacitor_kernel(device: &Device) -> Option<f64> {
    #[allow(dead_code)]
    fn cap_of<K: DeviceKernel>(k: K) -> Option<f64> {
        if K::T != 2 || !K::DYNAMIC || !k.linear() || !k.constant_charge() {
            return None;
        }
        let mut e = Eval::ZERO;
        k.eval(&[1.0, 0.0], &K::State::default(), 0, Want { jacobian: true, charge: true }, &mut e);
        let c = e.c[0][0];
        let pure = e.i[..2].iter().chain(e.g[0][..2].iter()).chain(e.g[1][..2].iter()).all(|&x| x == 0.0) && e.c[0][1] == -c && e.c[1][0] == -c && e.c[1][1] == c;
        (pure && c > 0.0 && c.is_finite()).then_some(c)
    }
    #[allow(unused_variables)]
    let params = &device.params;
    match family_of(device.kind)? {
        #[cfg(test)]
        KernelFamily::TestCharge => cap_of(TestCharge::from_params(params)),
        #[allow(unreachable_patterns)]
        _ => None,
    }
}

/// Whether `kind` is a kernel kind.
#[inline]
pub(crate) fn is_kernel_kind(kind: u32) -> bool {
    family_of(kind).is_some()
}

/// W3-G: whether `kind`'s kernel is a regime kind (`REGIMES > 1`).
/// FLOATSRC2: whether a kernel kind is exempt from `KERNEL_DECLINE_SLIDING`:
/// linear, stateless, regime-free and charge-free (`floating_source`; the
/// test VCCS), so its stamp does not depend on a sliding chip's power state.
pub(crate) fn is_sliding_exempt_kind(kind: u32) -> bool {
    let exempt = match family_of(kind) {
        Some(KernelFamily::FloatingSource) => true,
        #[cfg(test)]
        Some(KernelFamily::TestVccs) => true,
        _ => false,
    };
    exempt && !is_regime_kind(kind) && !is_dynamic_kind(kind)
}

pub(crate) fn is_regime_kind(kind: u32) -> bool {
    match family_of(kind) {
        #[cfg(test)]
        Some(KernelFamily::TestDiode) => TestDiode::REGIMES > 1,
        #[cfg(test)]
        Some(KernelFamily::TestVccs) => TestVccs::REGIMES > 1,
        #[cfg(test)]
        Some(KernelFamily::TestExp) => TestExpDiode::REGIMES > 1,
        #[cfg(test)]
        Some(KernelFamily::TestCharge) => TestCharge::REGIMES > 1,
        #[cfg(test)]
        Some(KernelFamily::TestPole) => TestPole::REGIMES > 1,
        #[cfg(test)]
        Some(KernelFamily::TestTriangle) => TestTriangle::REGIMES > 1,
        #[cfg(test)]
        Some(KernelFamily::TestClamp) => TestClamp::REGIMES > 1,
        #[cfg(test)]
        Some(KernelFamily::TestComparator) => TestComparator::REGIMES > 1,
        Some(KernelFamily::Lm393) => Lm393::REGIMES > 1,
        Some(KernelFamily::Tl431) => Tl431::REGIMES > 1,
        Some(KernelFamily::Regulator) => Regulator::REGIMES > 1,
        Some(KernelFamily::Jfet) => Jfet::REGIMES > 1,
        Some(KernelFamily::Opto) => Opto::REGIMES > 1,
        Some(KernelFamily::Scr) => Scr::REGIMES > 1,
        Some(KernelFamily::Triac) => Triac::REGIMES > 1,
        Some(KernelFamily::AnalogSwitch) => AnalogSwitch::REGIMES > 1,
        Some(KernelFamily::FloatingSource) => FloatingSource::REGIMES > 1,
        Some(KernelFamily::Dcdc) => Dcdc::REGIMES > 1,
        Some(KernelFamily::Bjt) => Bjt::REGIMES > 1,
        Some(KernelFamily::OpAmp) => OpAmp::REGIMES > 1,
        Some(KernelFamily::Mos) => Mos::REGIMES > 1,
        None => false,
    }
}

/// W3-G2: how many regimes `kind`'s kernel has (1 for a smooth kind or a
/// kind that is no kernel), the carry's bound on a regime record.
pub(crate) fn regime_count(kind: u32) -> u8 {
    match family_of(kind) {
        #[cfg(test)]
        Some(KernelFamily::TestDiode) => TestDiode::REGIMES,
        #[cfg(test)]
        Some(KernelFamily::TestVccs) => TestVccs::REGIMES,
        #[cfg(test)]
        Some(KernelFamily::TestExp) => TestExpDiode::REGIMES,
        #[cfg(test)]
        Some(KernelFamily::TestCharge) => TestCharge::REGIMES,
        #[cfg(test)]
        Some(KernelFamily::TestPole) => TestPole::REGIMES,
        #[cfg(test)]
        Some(KernelFamily::TestTriangle) => TestTriangle::REGIMES,
        #[cfg(test)]
        Some(KernelFamily::TestClamp) => TestClamp::REGIMES,
        #[cfg(test)]
        Some(KernelFamily::TestComparator) => TestComparator::REGIMES,
        Some(KernelFamily::Lm393) => Lm393::REGIMES,
        Some(KernelFamily::Tl431) => Tl431::REGIMES,
        Some(KernelFamily::Regulator) => Regulator::REGIMES,
        Some(KernelFamily::Jfet) => Jfet::REGIMES,
        Some(KernelFamily::Opto) => Opto::REGIMES,
        Some(KernelFamily::Scr) => Scr::REGIMES,
        Some(KernelFamily::Triac) => Triac::REGIMES,
        Some(KernelFamily::AnalogSwitch) => AnalogSwitch::REGIMES,
        Some(KernelFamily::FloatingSource) => FloatingSource::REGIMES,
        Some(KernelFamily::Dcdc) => Dcdc::REGIMES,
        Some(KernelFamily::Bjt) => Bjt::REGIMES,
        Some(KernelFamily::OpAmp) => OpAmp::REGIMES,
        Some(KernelFamily::Mos) => Mos::REGIMES,
        None => 1,
    }
}

/// ITEM1B: whether every charge of kind `kind` rests at the seed
/// ([`DeviceKernel::rests_at_seed`]): an internal node with no memory of
/// its own (an op-amp's pole node, its compensation capacitor's voltage), so
/// a DC operating point solves it as the load's seed does instead of holding
/// the voltage a carry gives it. Kept in step with `rests_at_seed`.
pub(crate) fn charges_rest_at_op(kind: u32) -> bool {
    matches!(family_of(kind), Some(KernelFamily::OpAmp))
}

/// ITEM1B: the regime a DC operating point starts from for `device` held
/// in `regime`, `v` its terminal voltages at the instant if known (an
/// op-amp's, [`OpAmp::regime_at_rest`]); every other kind's as it is.
pub(crate) fn regime_at_rest(device: &Device, regime: u8, v: Option<&[f64]>) -> u8 {
    match family_of(device.kind) {
        Some(KernelFamily::OpAmp) => OpAmp::from_params(device.kind, &device.params).regime_at_rest(regime, v),
        _ => regime,
    }
}

/// PSUNL (N21 item 2.1): whether `device` is a kernel whose charges are
/// conserved pairs between its terminals ([`DeviceKernel::charge_pair`]),
/// linear or not: two terminals (PSUNL2 item 2.2: with a current beside its
/// charge, too) or (item 2.3) more. On a bench supply's hub rail, every
/// other terminal on a still fixed node, such a kernel joins the rail
/// capacitors at its rail row `dq_r/dv_r` (a plain capacitor's constant `c`,
/// [`capacitor_kernel`]), re-read as the rail moves
/// ([`KernelSet::rail_charge`]).
pub(crate) fn charge_pair(device: &Device) -> bool {
    #[allow(dead_code)]
    fn pair_of<K: DeviceKernel>(k: K) -> bool {
        K::T >= 2 && K::INTERNAL == 0 && K::DYNAMIC && k.charge_pair()
    }
    #[allow(unused_variables)]
    let params = &device.params;
    match family_of(device.kind) {
        #[cfg(test)]
        Some(KernelFamily::TestCharge) => pair_of(TestCharge::from_params(params)),
        #[cfg(test)]
        Some(KernelFamily::TestTriangle) => pair_of(TestTriangle::from_params(params)),
        #[allow(unreachable_patterns)]
        _ => false,
    }
}

/// PSUNL (N21 item 2.1): a [`charge_pair`] kernel's rail row `dq_r/dv_r`
/// with every terminal at 0 V (the load's discharged state), terminal `r`
/// the rail's, from its record, before any placement: `None` for any other
/// record.
pub(crate) fn pair_capacitance_of(device: &Device, r: usize) -> Option<f64> {
    #[allow(dead_code)]
    fn c_of<K: DeviceKernel>(k: K, r: usize) -> Option<f64> {
        if K::T < 2 || K::INTERNAL != 0 || !K::DYNAMIC || !k.charge_pair() || r >= K::T {
            return None;
        }
        let mut e = Eval::ZERO;
        k.eval(&[0.0; MAX_T][..K::T], &K::State::default(), 0, Want { jacobian: true, charge: true }, &mut e);
        Some(e.c[r][r])
    }
    #[allow(unused_variables)]
    let params = &device.params;
    match family_of(device.kind)? {
        #[cfg(test)]
        KernelFamily::TestCharge => c_of(TestCharge::from_params(params), r),
        #[cfg(test)]
        KernelFamily::TestTriangle => c_of(TestTriangle::from_params(params), r),
        #[allow(unreachable_patterns)]
        _ => None,
    }
}

/// Whether `kind`'s kernel has charges (its partition steps).
#[allow(dead_code)] // no dynamic family yet; N2's classification reads it
pub(crate) fn is_dynamic_kind(kind: u32) -> bool {
    match family_of(kind) {
        #[cfg(test)]
        Some(KernelFamily::TestDiode) => TestDiode::DYNAMIC,
        #[cfg(test)]
        Some(KernelFamily::TestVccs) => TestVccs::DYNAMIC,
        #[cfg(test)]
        Some(KernelFamily::TestExp) => TestExpDiode::DYNAMIC,
        #[cfg(test)]
        Some(KernelFamily::TestCharge) => TestCharge::DYNAMIC,
        #[cfg(test)]
        Some(KernelFamily::TestPole) => TestPole::DYNAMIC,
        #[cfg(test)]
        Some(KernelFamily::TestTriangle) => TestTriangle::DYNAMIC,
        #[cfg(test)]
        Some(KernelFamily::TestClamp) => TestClamp::DYNAMIC,
        #[cfg(test)]
        Some(KernelFamily::TestComparator) => TestComparator::DYNAMIC,
        Some(KernelFamily::Lm393) => Lm393::DYNAMIC,
        Some(KernelFamily::Tl431) => Tl431::DYNAMIC,
        Some(KernelFamily::Regulator) => Regulator::DYNAMIC,
        Some(KernelFamily::Jfet) => Jfet::DYNAMIC,
        Some(KernelFamily::Opto) => Opto::DYNAMIC,
        Some(KernelFamily::Scr) => Scr::DYNAMIC,
        Some(KernelFamily::Triac) => Triac::DYNAMIC,
        Some(KernelFamily::AnalogSwitch) => AnalogSwitch::DYNAMIC,
        Some(KernelFamily::FloatingSource) => FloatingSource::DYNAMIC,
        Some(KernelFamily::Dcdc) => Dcdc::DYNAMIC,
        Some(KernelFamily::Bjt) => Bjt::DYNAMIC,
        Some(KernelFamily::OpAmp) => OpAmp::DYNAMIC,
        Some(KernelFamily::Mos) => Mos::DYNAMIC,
        None => false,
    }
}

/// The terminal count (`DeviceKernel::T`: pins, then internal unknowns) of
/// `kind`'s kernel, `None` for every other kind: the length of its charge
/// carry record (N5 item 3), which the writer emits one per terminal.
pub(crate) fn terminal_count(kind: u32) -> Option<usize> {
    match family_of(kind)? {
        #[cfg(test)]
        KernelFamily::TestDiode => Some(TestDiode::T),
        #[cfg(test)]
        KernelFamily::TestVccs => Some(TestVccs::T),
        #[cfg(test)]
        KernelFamily::TestExp => Some(TestExpDiode::T),
        #[cfg(test)]
        KernelFamily::TestCharge => Some(TestCharge::T),
        #[cfg(test)]
        KernelFamily::TestPole => Some(TestPole::T),
        #[cfg(test)]
        KernelFamily::TestTriangle => Some(TestTriangle::T),
        #[cfg(test)]
        KernelFamily::TestClamp => Some(TestClamp::T),
        #[cfg(test)]
        KernelFamily::TestComparator => Some(TestComparator::T),
        KernelFamily::Lm393 => Some(Lm393::T),
        KernelFamily::Tl431 => Some(Tl431::T),
        KernelFamily::Regulator => Some(Regulator::T),
        KernelFamily::Jfet => Some(Jfet::T),
        KernelFamily::Opto => Some(Opto::T),
        KernelFamily::Scr => Some(Scr::T),
        KernelFamily::Triac => Some(Triac::T),
        KernelFamily::AnalogSwitch => Some(AnalogSwitch::T),
        KernelFamily::FloatingSource => Some(FloatingSource::T),
        KernelFamily::Dcdc => Some(Dcdc::T),
        KernelFamily::Bjt => Some(Bjt::T),
        KernelFamily::OpAmp => Some(OpAmp::T),
        KernelFamily::Mos => Some(Mos::T),
    }
}

/// W3-O2: a kind's internal unknown count (`DeviceKernel::INTERNAL`), 0
/// for every kind that is not a kernel.
pub(crate) fn internal_count(kind: u32) -> usize {
    match terminal_count(kind) {
        Some(t) => t - pin_count(kind),
        None => 0,
    }
}

fn pin_count(kind: u32) -> usize {
    match family_of(kind) {
        #[cfg(test)]
        Some(KernelFamily::TestDiode) => TestDiode::PINS,
        #[cfg(test)]
        Some(KernelFamily::TestVccs) => TestVccs::PINS,
        #[cfg(test)]
        Some(KernelFamily::TestExp) => TestExpDiode::PINS,
        #[cfg(test)]
        Some(KernelFamily::TestCharge) => TestCharge::PINS,
        #[cfg(test)]
        Some(KernelFamily::TestPole) => TestPole::PINS,
        #[cfg(test)]
        Some(KernelFamily::TestTriangle) => TestTriangle::PINS,
        #[cfg(test)]
        Some(KernelFamily::TestClamp) => TestClamp::PINS,
        #[cfg(test)]
        Some(KernelFamily::TestComparator) => TestComparator::PINS,
        Some(KernelFamily::Lm393) => Lm393::PINS,
        Some(KernelFamily::Tl431) => Tl431::PINS,
        Some(KernelFamily::OpAmp) => OpAmp::PINS,
        Some(KernelFamily::Regulator) => Regulator::PINS,
        Some(KernelFamily::Bjt) => Bjt::PINS,
        Some(KernelFamily::Mos) => Mos::PINS,
        Some(KernelFamily::Jfet) => Jfet::PINS,
        Some(KernelFamily::Opto) => Opto::PINS,
        Some(KernelFamily::Scr) => Scr::PINS,
        Some(KernelFamily::Triac) => Triac::PINS,
        Some(KernelFamily::AnalogSwitch) => AnalogSwitch::PINS,
        Some(KernelFamily::FloatingSource) => FloatingSource::PINS,
        Some(KernelFamily::Dcdc) => Dcdc::PINS,
        None => 0,
    }
}

#[allow(unused_variables, unused_mut)]
impl KernelSet {
    /// W3X3: every dc-dc converter's input edges (`Dcdc::input_edges`),
    /// with its `in+` and `in-` nodes.
    pub(crate) fn dcdc_input_edges(&self) -> Vec<(usize, usize, f64)> {
        self.dcdc.iter().flat_map(|p| p.k.input_edges().map(move |w| (p.pins[crate::devices::dcdc::IP].node, p.pins[crate::devices::dcdc::IN].node, w))).collect()
    }

    pub(crate) fn is_empty(&self) -> bool {
        let mut empty = true;
        for_each_kernel!(self, _p => { empty = false; });
        empty
    }

    /// Every placed device as `(family, index in its Vec, its pins' nodes)`,
    /// in family order then placement order: the order KCL terms are
    /// numbered in.
    pub(crate) fn terminals(&self) -> Vec<(KernelFamily, u32, Vec<usize>)> {
        #[allow(unused_mut)]
        let mut out = Vec::new();
        for (i, p) in self.bjts.iter().enumerate() {
            out.push((KernelFamily::Bjt, i as u32, p.pins[..Bjt::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.moss.iter().enumerate() {
            out.push((KernelFamily::Mos, i as u32, p.pins[..Mos::T].iter().map(|q| q.node).collect()));
        }
        #[cfg(test)]
        {
            for (i, p) in self.test_diodes.iter().enumerate() {
                out.push((KernelFamily::TestDiode, i as u32, p.pins[..TestDiode::T].iter().map(|q| q.node).collect()));
            }
            for (i, p) in self.test_vccs.iter().enumerate() {
                out.push((KernelFamily::TestVccs, i as u32, p.pins[..TestVccs::T].iter().map(|q| q.node).collect()));
            }
            for (i, p) in self.test_exp.iter().enumerate() {
                out.push((KernelFamily::TestExp, i as u32, p.pins[..TestExpDiode::T].iter().map(|q| q.node).collect()));
            }
            for (i, p) in self.test_charges.iter().enumerate() {
                out.push((KernelFamily::TestCharge, i as u32, p.pins[..TestCharge::T].iter().map(|q| q.node).collect()));
            }
            for (i, p) in self.test_poles.iter().enumerate() {
                out.push((KernelFamily::TestPole, i as u32, p.pins[..TestPole::T].iter().map(|q| q.node).collect()));
            }
            for (i, p) in self.test_triangles.iter().enumerate() {
                out.push((KernelFamily::TestTriangle, i as u32, p.pins[..TestTriangle::T].iter().map(|q| q.node).collect()));
            }
            for (i, p) in self.test_clamps.iter().enumerate() {
                out.push((KernelFamily::TestClamp, i as u32, p.pins[..TestClamp::T].iter().map(|q| q.node).collect()));
            }
            for (i, p) in self.test_comparators.iter().enumerate() {
                out.push((KernelFamily::TestComparator, i as u32, p.pins[..TestComparator::T].iter().map(|q| q.node).collect()));
            }
        }
        for (i, p) in self.lm393.iter().enumerate() {
            out.push((KernelFamily::Lm393, i as u32, p.pins[..Lm393::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.tl431.iter().enumerate() {
            out.push((KernelFamily::Tl431, i as u32, p.pins[..Tl431::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.opamp.iter().enumerate() {
            out.push((KernelFamily::OpAmp, i as u32, p.pins[..OpAmp::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.regulators.iter().enumerate() {
            out.push((KernelFamily::Regulator, i as u32, p.pins[..Regulator::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.jfets.iter().enumerate() {
            out.push((KernelFamily::Jfet, i as u32, p.pins[..Jfet::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.optos.iter().enumerate() {
            out.push((KernelFamily::Opto, i as u32, p.pins[..Opto::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.scrs.iter().enumerate() {
            out.push((KernelFamily::Scr, i as u32, p.pins[..Scr::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.triacs.iter().enumerate() {
            out.push((KernelFamily::Triac, i as u32, p.pins[..Triac::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.analog_switches.iter().enumerate() {
            out.push((KernelFamily::AnalogSwitch, i as u32, p.pins[..AnalogSwitch::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.floating_sources.iter().enumerate() {
            out.push((KernelFamily::FloatingSource, i as u32, p.pins[..FloatingSource::T].iter().map(|q| q.node).collect()));
        }
        for (i, p) in self.dcdc.iter().enumerate() {
            out.push((KernelFamily::Dcdc, i as u32, p.pins[..Dcdc::T].iter().map(|q| q.node).collect()));
        }
        out
    }

    /// The current into terminal `t` of device `index` of `family`, at the
    /// published voltages (a set placed globally).
    #[allow(unused_variables)]
    pub(crate) fn terminal_current(&self, family: KernelFamily, index: u32, t: usize, voltages: &[f64]) -> f64 {
        match family {
            #[cfg(test)]
            KernelFamily::TestDiode => self.test_diodes[index as usize].terminal_current(t, voltages),
            #[cfg(test)]
            KernelFamily::TestVccs => self.test_vccs[index as usize].terminal_current(t, voltages),
            #[cfg(test)]
            KernelFamily::TestExp => self.test_exp[index as usize].terminal_current(t, voltages),
            #[cfg(test)]
            KernelFamily::TestCharge => self.test_charges[index as usize].terminal_current(t, voltages),
            #[cfg(test)]
            KernelFamily::TestPole => self.test_poles[index as usize].terminal_current(t, voltages),
            #[cfg(test)]
            KernelFamily::TestTriangle => self.test_triangles[index as usize].terminal_current(t, voltages),
            #[cfg(test)]
            KernelFamily::TestClamp => self.test_clamps[index as usize].terminal_current(t, voltages),
            #[cfg(test)]
            KernelFamily::TestComparator => self.test_comparators[index as usize].terminal_current(t, voltages),
            KernelFamily::Lm393 => self.lm393[index as usize].terminal_current(t, voltages),
            KernelFamily::Tl431 => self.tl431[index as usize].terminal_current(t, voltages),
            KernelFamily::Regulator => self.regulators[index as usize].terminal_current(t, voltages),
            KernelFamily::Jfet => self.jfets[index as usize].terminal_current(t, voltages),
            KernelFamily::Opto => self.optos[index as usize].terminal_current(t, voltages),
            KernelFamily::Scr => self.scrs[index as usize].terminal_current(t, voltages),
            KernelFamily::Triac => self.triacs[index as usize].terminal_current(t, voltages),
            KernelFamily::AnalogSwitch => self.analog_switches[index as usize].terminal_current(t, voltages),
            KernelFamily::FloatingSource => self.floating_sources[index as usize].terminal_current(t, voltages),
            KernelFamily::Dcdc => self.dcdc[index as usize].terminal_current(t, voltages),
            KernelFamily::Bjt => self.bjts[index as usize].terminal_current(t, voltages),
            KernelFamily::OpAmp => self.opamp[index as usize].terminal_current(t, voltages),
            KernelFamily::Mos => self.moss[index as usize].terminal_current(t, voltages),
        }
    }

    /// Stamps every device about the iterate `x` (a set placed against one
    /// partition).
    pub(crate) fn stamp(&self, size: usize, a: &mut [f64], b: &mut [f64], x: &[f64], bnd: &Bnd) {
        for_each_kernel!(self, p => { p.stamp(size, a, b, x, bnd); });
    }

    /// Every terminal's pin, current and gross terms at a partition iterate
    /// `x` (resolved through `bnd` as the stamp's are): a hub residual summed
    /// element by element (`hub_residual_exact`) and its rounding floor
    /// (`curvature::floors`). The gross terms `|i_k| + sum_l |g_kl v_l|`
    /// are what the terminal's row rounds by: its companion offset `i_k -
    /// sum_l g_kl v_l` (N2V item 6, the junction's `g (vtn + |v|)`), and
    /// `|i_k|` an exponential's cancellation near 0 V, so a steep kernel
    /// cannot pass `REFINE_GATE` on a floor that leaves it out.
    pub(crate) fn for_each_terminal_at(&self, x: &[f64], bnd: &Bnd, mut f: impl FnMut(&DynPin, f64, f64)) {
        for_each_kernel!(self, p => {
            let v = p.voltages(x, bnd);
            let mut e = Eval::ZERO;
            p.eval_k(&v[..p.t()], &p.state, p.regime, Want::STAMP, &mut e);
            for k in 0..p.t() {
                let gross = e.i[k].abs() + (0..p.t()).map(|l| (e.g[k][l] * v[l]).abs()).sum::<f64>();
                f(&p.pins[k], e.i[k], gross);
            }
        });
    }

    /// Every terminal's pin, in family then placement order.
    pub(crate) fn pins(&self) -> Vec<DynPin> {
        #[allow(unused_mut)]
        let mut out = Vec::new();
        for_each_kernel!(self, p => { out.extend_from_slice(&p.pins[..p.t()]); });
        out
    }

    /// Each device's terminal nodes and currents at the published voltages
    /// (a set placed globally), one call per device, a dynamic device's
    /// charge currents `charge(device)` added (N7 item 1; `None`: its
    /// memoryless currents alone): a walk that filters by device (the
    /// charge's source terms).
    pub(crate) fn for_each_device_currents(&self, voltages: &[f64], charge: &dyn Fn(usize) -> Option<[f64; MAX_T]>, mut f: impl FnMut(&[DynPin], &[f64])) {
        for_each_kernel!(self, p => {
            let iq = if p.dynamic() { charge(p.device as usize) } else { None };
            let (_, e) = p.eval_global_with(voltages, iq.as_ref().map(|q| &q[..]));
            f(&p.pins[..p.t()], &e.i[..p.t()]);
        });
    }

    /// Device `device`'s power, `sum v_k i_k` over its terminals at the
    /// published voltages, a dynamic device's charge currents `charge(device)`
    /// included (N11 item 2: its thermal drive, D-K 1.3); `None` when it is
    /// not in the set. Not clamped at 0 as a junction's `V I(V)` is (which
    /// is never negative but for GMIN's rounding): a charge current returns
    /// stored energy, and a one-pole drive averages it.
    pub(crate) fn device_power(&self, device: usize, voltages: &[f64], charge: &ChargeAt) -> Option<f64> {
        let mut out = None;
        for_each_kernel!(self, p => {
            if p.device as usize == device {
                let iq = if p.dynamic() { charge.of(p, voltages) } else { None };
                let (v, e) = p.eval_global_with(voltages, iq.as_ref().map(|q| &q[..]));
                out = Some(if p.forced { 0.0 } else { p.k.power(&v[..p.t()], &p.state, p.regime).unwrap_or_else(|| (0..p.t()).map(|t| v[t] * e.i[t]).sum()) });
            }
        });
        out
    }

    /// Device `device`'s `elementI` at the published voltages, a dynamic
    /// device's charge currents `charge(device)` included, as
    /// [`Self::publish_element_currents_charged`] publishes it; `None` when
    /// it is not in the set. W3-T2c: the transistors' overcurrent warning
    /// reads it (classic's `ctx.elementCurrent`, SC:714).
    pub(crate) fn device_element_current(&self, device: usize, voltages: &[f64], charge: &ChargeAt) -> Option<f64> {
        let mut out = None;
        for_each_kernel!(self, p => {
            if p.device as usize == device {
                let iq = if p.dynamic() { charge.of(p, voltages) } else { None };
                let (v, e) = p.eval_global_with(voltages, iq.as_ref().map(|q| &q[..]));
                out = Some(p.k.element_current(&v[..p.t()], &e));
            }
        });
        out
    }

    /// The current into terminal `t` of device `device` at the published
    /// voltages, a dynamic device's charge currents included, as
    /// [`Self::add_leaving_charged`] sums it into the sources' KCL; `None`
    /// when it is not in the set or has no such terminal.
    pub(crate) fn device_terminal_current(&self, device: usize, t: usize, voltages: &[f64], charge: &ChargeAt) -> Option<f64> {
        let mut out = None;
        for_each_kernel!(self, p => {
            if p.device as usize == device && t < p.t() {
                let iq = if p.dynamic() { charge.of(p, voltages) } else { None };
                out = Some(p.eval_global_with(voltages, iq.as_ref().map(|q| &q[..])).1.i[t]);
            }
        });
        out
    }

    /// The draw of the direct rail devices `devices` (ascending device
    /// indices) at rail `u` ([`Placed::rail_draw`]), summed in family then
    /// placement order, with its slope; `far(node, g)` per far terminal.
    pub(crate) fn rail_draw(&self, devices: &[u32], voltages: &[f64], rail: usize, u: f64, mut far: impl FnMut(usize, f64)) -> (f64, f64) {
        let (mut i, mut g) = (0.0, 0.0);
        for_each_kernel!(self, p => {
            if devices.binary_search(&p.device).is_ok() {
                let (di, dg) = p.rail_draw(voltages, rail, u, &mut far);
                i += di;
                g += dg;
            }
        });
        (i, g)
    }

    /// Every device's index and terminal nodes, in family then placement
    /// order.
    pub(crate) fn device_terminals(&self) -> Vec<(u32, Vec<usize>)> {
        let mut out = Vec::new();
        for_each_kernel!(self, p => {
            out.push((p.device, p.pins[..p.t()].iter().map(|q| q.node).collect()));
        });
        out
    }

    /// Device `device`'s terminal nodes, `None` when it is not in the set.
    pub(crate) fn device_nodes(&self, device: usize) -> Option<Vec<usize>> {
        let mut out = None;
        for_each_kernel!(self, p => {
            if p.device as usize == device {
                out = Some(p.pins[..p.t()].iter().map(|q| q.node).collect());
            }
        });
        out
    }

    /// [`Self::publish_element_currents_charged`] of the devices `keep`
    /// takes (by device index) alone.
    pub(crate) fn publish_element_currents_where(&self, voltages: &[f64], currents: &mut [f64], charge: &dyn Fn(usize) -> Option<[f64; MAX_T]>, keep: &dyn Fn(usize) -> bool) {
        for_each_kernel!(self, p => {
            if keep(p.device as usize) {
                let iq = if p.dynamic() { charge(p.device as usize) } else { None };
                let (v, e) = p.eval_global_with(voltages, iq.as_ref().map(|q| &q[..]));
                currents[p.device as usize] = p.k.element_current(&v[..p.t()], &e);
            }
        });
    }

    /// Every device's Newton limiting on one iterate, in family then
    /// placement order (N1V item 2): `new` the solved iterate, `old` the one
    /// it was solved about, both resolved through `bnd` as the stamp's are
    /// (`None`: `new` is the starting iterate, each kind's `start`).
    /// Returns whether any device moved it.
    pub(crate) fn limit(&self, new: &mut [f64], old: Option<&[f64]>, bnd: &Bnd) -> bool {
        self.limit_below(new, old, bnd, new.len())
    }

    /// [`Self::limit`] writing only unknowns below `writable`: a joint
    /// solve's state block (`new` that state's nodes and the rail after
    /// them, the rail read only).
    pub(crate) fn limit_below(&self, new: &mut [f64], old: Option<&[f64]>, bnd: &Bnd, writable: usize) -> bool {
        let mut moved = false;
        for_each_kernel!(self, p => { moved |= p.limit(new, old, bnd, writable); });
        moved
    }

    /// Adds every terminal current at the published voltages to `leaving`
    /// (a set placed globally): the source KCL's kernel terms.
    pub(crate) fn add_leaving(&self, voltages: &[f64], leaving: &mut [f64]) {
        for_each_kernel!(self, p => {
            p.for_each_terminal_current(voltages, |node, i| leaving[node] += i);
        });
    }

    /// Writes every device's `elementI` at the published voltages into
    /// `currents` (a set placed globally).
    pub(crate) fn publish_element_currents(&self, voltages: &[f64], currents: &mut [f64]) {
        for_each_kernel!(self, p => {
            currents[p.device as usize] = p.element_current(voltages);
        });
    }

    /// How many charge slots the set's dynamic devices take in a stepped
    /// partition's state (N4 item 2): one per terminal of each, in family
    /// then placement order.
    pub(crate) fn charge_slots(&self) -> usize {
        let mut n = 0;
        for_each_kernel!(self, p => {
            if p.dynamic() {
                n += p.t();
            }
        });
        n
    }

    /// Stamps every dynamic device's charge companion about `x`: slot `s`'s
    /// history `hist[s]`, every slot's `alpha`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn stamp_charges(&self, size: usize, a: &mut [f64], b: &mut [f64], x: &[f64], bnd: &Bnd, alpha: f64, hist: &[f64], seed: bool) {
        let mut s = 0;
        for_each_kernel!(self, p => {
            if p.dynamic() {
                p.stamp_charge(size, a, b, x, bnd, alpha, &hist[s..s + p.t()], seed);
                s += p.t();
            }
        });
    }

    /// [`Self::stamp_charges`] of the devices `keep` takes (by device
    /// index), the others' slots skipped.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn stamp_charges_where(&self, size: usize, a: &mut [f64], b: &mut [f64], x: &[f64], bnd: &Bnd, alpha: f64, hist: &[f64], keep: &dyn Fn(usize) -> bool, seed: bool) {
        let mut s = 0;
        for_each_kernel!(self, p => {
            if p.dynamic() {
                if keep(p.device as usize) {
                    p.stamp_charge(size, a, b, x, bnd, alpha, &hist[s..s + p.t()], seed);
                }
                s += p.t();
            }
        });
    }

    /// Local node `l` as the free terminal of a linear dynamic device whose
    /// charge couples it to fixed nodes alone (N6 item 5): that terminal's
    /// charge slot and its self-capacitance `c_tt` (the node moves by `dq /
    /// c_tt` while the fixed nodes hold).
    pub(crate) fn linear_plate(&self, l: usize) -> Option<(usize, f64)> {
        let mut s = 0;
        let mut out = None;
        for_each_kernel!(self, p => {
            if p.dynamic() {
                if out.is_none() && p.k.linear() {
                    out = p.plate(l).map(|(t, c)| (s + t, c));
                }
                s += p.t();
            }
        });
        out
    }

    /// Local node `l` as a local terminal of a linear dynamic device whose
    /// local block of `C` is invertible ([`Placed::plate_row`], N10 item 1):
    /// that device's first charge slot and its terminal's row of `C_LL^-1`
    /// (the node moves by `sum_u row[u] dq_u` while the fixed nodes hold).
    pub(crate) fn linear_plate_row(&self, l: usize) -> Option<(usize, [f64; MAX_T])> {
        let mut s = 0;
        let mut out = None;
        for_each_kernel!(self, p => {
            if p.dynamic() {
                if out.is_none() && p.k.linear() {
                    out = p.plate_row(l).map(|row| (s, row));
                }
                s += p.t();
            }
        });
        out
    }

    /// Whether the set is one linear two-terminal dynamic device and nothing
    /// else dynamic (its charge one state, N6 item 5) whose charge is one,
    /// `q_1 = -q_0` (N10 item 1, N7 item 5: a capacitance from a terminal to
    /// the datum makes it two, and the one-state affine map read its nodes
    /// 5e-4 V off; such a pair's nodes are its charges' map instead,
    /// [`Self::linear_plate_row`]).
    pub(crate) fn one_linear_pair(&self) -> bool {
        let (mut n, mut pair) = (0, true);
        for_each_kernel!(self, p => {
            if p.dynamic() {
                n += 1;
                pair &= p.k.linear() && p.t() == 2 && p.one_charge();
            }
        });
        n == 1 && pair
    }

    /// Dynamic device `device`'s terminal voltages at the published
    /// `voltages` (a carry record's, N6 item 4). Internal unknowns have no
    /// published node: they wait for the package that places them
    /// (`Placed::new` asserts none).
    pub(crate) fn terminal_voltages(&self, device: usize, voltages: &[f64]) -> Option<Vec<f64>> {
        let mut out = None;
        for_each_kernel!(self, p => {
            if p.dynamic() && p.device as usize == device {
                out = Some(p.voltages_global(voltages)[..p.t()].to_vec());
            }
        });
        out
    }

    /// N13 item 1: each dynamic device with every pin fixed (`fixed(node)`:
    /// a direct device, on live or ramped sources or a cell's rail) as its
    /// family 11 record, `[kind, T, v_t x T]` (`kinds` each device's kind
    /// code), as a stepped partition writes its kernels'. Its charge is its
    /// nodes', so the record seeds nothing; it is there so that every
    /// charged part reaches the host's carry, as its twin capacitor's
    /// record does.
    #[cold]
    #[inline(never)]
    pub(crate) fn carry_direct_charges(&self, voltages: &[f64], kinds: &[u32], fixed: &dyn Fn(usize) -> bool, out: &mut Vec<(usize, u32, Vec<f64>)>) {
        for_each_kernel!(self, p => {
            if p.dynamic() && p.pins[..p.t()].iter().all(|q| fixed(q.node)) {
                let mut values = vec![kinds[p.device as usize] as f64, p.t() as f64];
                values.extend_from_slice(&p.voltages_global(voltages)[..p.t()]);
                out.push((p.device as usize, crate::carry::FAMILY_KERNEL_CHARGE, values));
            }
        });
    }

    /// PSUNL (N21 item 2.1, PSUNL2 items 1 and 2.3): a [`charge_pair`] kernel's
    /// charge into its terminal on `rail` and its rail row `dq_r/dv_r`, the
    /// rail at `x` and every other terminal at `voltages`: `(q_r, c_rr)`.
    pub(crate) fn rail_charge(&self, device: usize, voltages: &[f64], rail: usize, x: f64) -> Option<(f64, f64)> {
        let mut out = None;
        for_each_kernel!(self, p => {
            if p.dynamic() && p.device as usize == device {
                if let Some(r) = (0..p.t()).find(|&t| p.pins[t].node == rail) {
                    let mut v = p.voltages_global(voltages);
                    v[r] = x;
                    let mut e = Eval::ZERO;
                    p.eval_k(&v[..p.t()], &p.state, p.regime, Want { jacobian: true, charge: true }, &mut e);
                    out = Some((e.q[r], e.c[r][r]));
                }
            }
        });
        out
    }

    /// Dynamic device `device`'s terminal charges at terminal voltages `v`,
    /// by its own law (a carried record's seed, N6 item 4).
    pub(crate) fn charges_at(&self, device: usize, v: &[f64]) -> Option<[f64; MAX_T]> {
        let mut out = None;
        for_each_kernel!(self, p => {
            if p.dynamic() && p.device as usize == device && v.len() >= p.t() {
                let mut e = Eval::ZERO;
                p.eval_k(&v[..p.t()], &p.state, p.regime, Want { jacobian: false, charge: true }, &mut e);
                out = Some(e.q);
            }
        });
        out
    }

    /// W3-O2: the charge slots whose terminal rests at the seed
    /// (`DeviceKernel::rests_at_seed`).
    pub(crate) fn rest_slots(&self) -> Vec<usize> {
        #[allow(unused_mut)]
        let mut out = Vec::new();
        let mut s = 0;
        for_each_kernel!(self, p => {
            if p.dynamic() {
                for t in 0..p.t() {
                    if p.k.rests_at_seed(t) {
                        out.push(s + t);
                    }
                }
                s += p.t();
            }
        });
        out
    }

    /// Every charge slot's charge and charge current at the solved `x`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn charge_ends(&self, x: &[f64], bnd: &Bnd, alpha: f64, hist: &[f64], q: &mut [f64], i: &mut [f64], seed: bool) {
        let mut s = 0;
        for_each_kernel!(self, p => {
            if p.dynamic() {
                let t = p.t();
                p.charge_end(x, bnd, alpha, &hist[s..s + t], &mut q[s..s + t], &mut i[s..s + t], seed);
                s += t;
            }
        });
    }

    /// Every dynamic device's index and its slots' range, in slot order.
    pub(crate) fn charge_devices(&self) -> Vec<(usize, std::ops::Range<usize>)> {
        #[allow(unused_mut)]
        let mut out = Vec::new();
        let mut s = 0;
        for_each_kernel!(self, p => {
            if p.dynamic() {
                out.push((p.device as usize, s..s + p.t()));
                s += p.t();
            }
        });
        out
    }

    /// [`Self::add_leaving`] with each dynamic device's charge currents
    /// (`charge`, one per terminal) added: a set placed globally, the
    /// source KCL.
    pub(crate) fn add_leaving_charged(&self, voltages: &[f64], leaving: &mut [f64], charge: &ChargeAt) {
        for_each_kernel!(self, p => {
            let iq = if p.dynamic() { charge.of(p, voltages) } else { None };
            let (_, e) = p.eval_global_with(voltages, iq.as_ref().map(|q| &q[..]));
            for t in 0..p.t() {
                leaving[p.pins[t].node] += e.i[t];
            }
        });
    }

    /// [`Self::publish_element_currents`] with the committed charge currents
    /// in each dynamic device's `elementI`.
    pub(crate) fn publish_element_currents_charged(&self, voltages: &[f64], currents: &mut [f64], charge: &ChargeAt) {
        for_each_kernel!(self, p => {
            let iq = if p.dynamic() { charge.of(p, voltages) } else { None };
            let (v, e) = p.eval_global_with(voltages, iq.as_ref().map(|q| &q[..]));
            currents[p.device as usize] = p.k.element_current(&v[..p.t()], &e);
        });
    }

    /// Every device as a junction (`DeviceKernel::junction_law`), in family
    /// then placement order, for the hub's band; `None` where any device is
    /// not junction-shaped.
    pub(crate) fn as_junctions(&self) -> Option<Vec<crate::solve::DynJunction>> {
        let mut out = Vec::new();
        let mut all = true;
        for_each_kernel!(self, p => {
            match p.k.junction_law() {
                Some(law) if p.t() == 2 && (!p.dynamic() || p.k.constant_charge()) => out.push(crate::solve::DynJunction { anode: p.pins[0], cathode: p.pins[1], law }),
                _ => all = false,
            }
        });
        all.then_some(out)
    }

    /// W3-D1d: the currents a nonlinear device's step is judged on (the
    /// stepped partition's `junction_partition_currents`), coarse `xc`
    /// against fine `xf`, as `f(coarse, fine, coarse - fine)`: a
    /// junction-shaped kind's law current, read as a junction's is (no GMIN,
    /// its change from the voltage's, `JunctionLaw::current_change`), so a
    /// kernel junction takes the junction partition's steps; any other
    /// nonlinear kind's memoryless terminal currents. Linear kinds are not
    /// judged here (their partitions do not iterate; their charges are
    /// judged as charges).
    pub(crate) fn for_each_judged_current(&self, xc: &[f64], xf: &[f64], bnd: &Bnd, mut f: impl FnMut(f64, f64, f64)) {
        for_each_kernel!(self, p => {
            if !p.k.linear() {
                let (vc, vf) = (p.voltages(xc, bnd), p.voltages(xf, bnd));
                match p.k.junction_law() {
                    Some(law) if p.t() == 2 => {
                        let (a, b) = (vc[0] - vc[1], vf[0] - vf[1]);
                        f(law.current(a), law.current(b), law.current_change(a, b));
                    }
                    _ => {
                        let (mut ec, mut ef) = (Eval::ZERO, Eval::ZERO);
                        p.k.eval(&vc[..p.t()], &p.state, p.regime, Want::CURRENT, &mut ec);
                        p.k.eval(&vf[..p.t()], &p.state, p.regime, Want::CURRENT, &mut ef);
                        for k in 0..p.t() {
                            f(ec.i[k], ef.i[k], ec.i[k] - ef.i[k]);
                        }
                    }
                }
            }
        });
    }

    /// Whether every device's kind is linear ([`DeviceKernel::linear`]).
    pub(crate) fn linear(&self) -> bool {
        let mut all = true;
        for_each_kernel!(self, p => { all &= p.k.linear(); });
        all
    }

    /// Every dynamic device's charge as pairwise capacitances about `x`
    /// (`Placed::charge_caps`), for a linear set's rate bound; `false` where
    /// one is not a capacitor network.
    pub(crate) fn charge_caps(&self, x: &[f64], bnd: &Bnd, out: &mut Vec<(Option<usize>, Option<usize>, f64, f64)>) -> bool {
        let mut ok = true;
        for_each_kernel!(self, p => {
            if p.dynamic() {
                ok &= p.charge_caps(x, bnd, out);
            }
        });
        ok
    }

    /// FLOATSRC3 item 2: the current leaving node `node` into the floating
    /// sources with a terminal on it, at the published voltages (a set placed
    /// globally): each source's branch current `x` into its `pos`, out of its
    /// `neg`. An exact hub's rail KCL counts it (`exact_rail_draw`).
    pub(crate) fn floating_current_from(&self, node: usize, voltages: &[f64]) -> f64 {
        use crate::devices::floating_source as fs;
        let mut out = 0.0;
        for p in self.floating_sources.iter() {
            for t in [fs::POS, fs::NEG] {
                if p.pins[t].node == node {
                    out += p.terminal_current(t, voltages);
                }
            }
        }
        out
    }

    /// FLOATSRC3 item 1: every floating source's tie as local indices
    /// `(pos, neg, x)` (`None`: a node the partition does not solve), for the
    /// rate bound's reduction (`stepped::fastest_rate_bound`): its branch row
    /// ties `pos` to `neg`, and its branch unknown `x` carries no state.
    pub(crate) fn branch_ties(&self, bnd: &Bnd) -> Vec<(Option<usize>, Option<usize>, Option<usize>)> {
        use crate::devices::floating_source as fs;
        self.floating_sources.iter().map(|p| (bnd.local(&p.pins[fs::POS]), bnd.local(&p.pins[fs::NEG]), bnd.local(&p.pins[fs::X]))).collect()
    }

    /// Every dynamic device's charge topology (N8 item 3): `f(device, end,
    /// end)` per coupling, ends as local indices (`None`: a non-free node or
    /// the datum). N9 item 3: only a device whose charge about `x` is
    /// conserved ([`Placed::charge_conserved`]); one that is not is left
    /// out, its companion kept where a caller cancels theirs.
    pub(crate) fn charge_topology(&self, x: &[f64], bnd: &Bnd, mut f: impl FnMut(usize, Option<usize>, Option<usize>)) {
        for_each_kernel!(self, p => {
            if p.dynamic() && p.charge_conserved(x, bnd) {
                let d = p.device as usize;
                p.charge_topology(bnd, |a, b| f(d, a, b));
            }
        });
    }

    /// Every dynamic device's charge as branches of a branch solve, slots
    /// in [`Self::charge_slots`]' order; `None` where one is not a
    /// capacitor network.
    pub(crate) fn charge_branches(&self, x: &[f64], bnd: &Bnd, q_prev: Option<&[f64]>) -> Option<Vec<ChargeBranch>> {
        let mut out = Vec::new();
        let (mut ok, mut s) = (true, 0);
        for_each_kernel!(self, p => {
            if p.dynamic() {
                ok &= p.charge_branches(x, bnd, s, q_prev.map(|q| &q[s..s + p.t()]), &mut out);
                s += p.t();
            }
        });
        ok.then_some(out)
    }

    /// Every device index in the set.
    pub(crate) fn devices(&self) -> Vec<usize> {
        #[allow(unused_mut)]
        let mut out = Vec::new();
        for_each_kernel!(self, p => { out.push(p.device as usize); });
        out
    }

    /// W3-G: whether the set holds a device of a regime kind. False for every
    /// set a release build places (no regime family is compiled in).
    pub(crate) fn has_regimes(&self) -> bool {
        #[allow(unused_mut)]
        let mut any = false;
        for_each_kernel!(self, p => { any |= is_regime(p); });
        any
    }

    /// W3-G: every regime device's held regime, in set order (the journal's
    /// and the snapshot's record).
    pub(crate) fn regimes_into(&self, out: &mut Vec<crate::solve::regime::Held>) {
        out.clear();
        for_each_kernel!(self, p => { if is_regime(p) { out.push(p.held()); } });
    }

    /// W3-G: every regime device as `(device, held regime)`, in set order.
    pub(crate) fn regime_devices(&self) -> Vec<(u32, crate::solve::regime::Held)> {
        #[allow(unused_mut)]
        let mut out = Vec::new();
        for_each_kernel!(self, p => { if is_regime(p) { out.push((p.device, p.held())); } });
        out
    }

    /// W3-G2: holds `h` (a regime and its hold's duty) for `device`.
    pub(crate) fn set_held(&mut self, device: u32, h: crate::solve::regime::Held) {
        for_each_regime_mut!(self, p => {
            if p.device == device {
                p.set_held(h);
            }
        });
    }

    /// W3X6: regime device `device`'s first boundary distance at the
    /// published `voltages` (a hub's slide fits its hold's duty on it).
    pub(crate) fn distance_global(&self, device: u32, voltages: &[f64]) -> Option<f64> {
        #[allow(unused_mut)]
        let mut out = None;
        for_each_kernel!(self, p => {
            if is_regime(p) && p.device == device {
                out = Some(p.distance_global(voltages));
            }
        });
        out
    }

    /// W3-G2: regime device `device`'s distance at `x` to the boundary its
    /// hold `h` sits on (FLOORFLIP2: [`DeviceKernel::hold_boundary`]) and the
    /// regime its law takes there from `h.regime`.
    pub(crate) fn distance_of(&self, device: u32, x: &[f64], bnd: &Bnd, h: crate::solve::regime::Held) -> Option<(f64, u8)> {
        #[allow(unused_mut)]
        let mut out = None;
        for_each_kernel!(self, p => {
            if is_regime(p) && p.device == device {
                out = Some((p.distance_at(x, bnd, h.regime, h.to), p.regime_from(x, bnd, h.regime)));
            }
        });
        out
    }

    /// FLOORFLIP2: whether regime device `device`'s hold `h` at `x` sits on
    /// its power-on level.
    pub(crate) fn holds_supply_edge_of(&self, device: u32, x: &[f64], bnd: &Bnd, h: crate::solve::regime::Held) -> bool {
        #[allow(unused_mut)]
        let mut out = false;
        for_each_kernel!(self, p => {
            if is_regime(p) && p.device == device {
                out = p.holds_supply_edge(x, bnd, h.regime, h.to);
            }
        });
        out
    }

    /// W3-C5: regime device `device`'s supply and power-on level at `x`
    /// ([`DeviceKernel::supply_floor`]).
    pub(crate) fn supply_floor_of(&self, device: u32, x: &[f64], bnd: &Bnd) -> Option<(f64, f64)> {
        #[allow(unused_mut)]
        let mut out = None;
        for_each_kernel!(self, p => {
            if is_regime(p) && p.device == device {
                out = p.supply_floor_at(x, bnd);
            }
        });
        out
    }

    /// W3-G: puts back regimes [`Self::regimes_into`] took, in its order.
    pub(crate) fn restore_regimes(&mut self, regimes: &[crate::solve::regime::Held]) {
        let mut i = 0;
        for_each_regime_mut!(self, p => {
            p.set_held(regimes[i]);
            i += 1;
        });
        debug_assert_eq!(i, regimes.len(), "a regime record of another set");
    }

    /// W3-G: holds `regime` for `device` (every placement of it in the set).
    pub(crate) fn set_regime(&mut self, device: u32, regime: u8) {
        for_each_regime_mut!(self, p => {
            if p.device == device {
                (p.regime, p.duty, p.duty_to) = (regime, 0.0, 0);
            }
        });
    }

    /// W3R5 item 3: device `device`'s thermal shutdown flag `on` (a pure
    /// function of the slow state: `apply_stamp`). On, it is held in its
    /// kind's [`DeviceKernel::SHUTDOWN`] regime; off, it keeps that regime
    /// until its law takes it out (classic's restart: `reg` was committed 3,
    /// and `regulatorRegime` leaves OFF by the headroom). Whether the flag
    /// changed here.
    pub(crate) fn set_shutdown(&mut self, device: u32, on: bool) -> bool {
        #[allow(unused_mut)]
        let mut changed = false;
        for_each_regime_mut!(self, p => {
            if p.device == device && p.forced != on {
                if let Some(r) = shutdown_regime(p) {
                    if on {
                        (p.regime, p.duty, p.duty_to) = (r, 0.0, 0);
                    }
                    p.forced = on;
                    changed = true;
                }
            }
        });
        changed
    }

    /// W3-G: every regime device's signed boundary distances at the iterate
    /// `x`, `SWITCHING_MAX` per device in set order.
    pub(crate) fn switching_at(&self, x: &[f64], bnd: &Bnd, out: &mut Vec<f64>) {
        out.clear();
        for_each_kernel!(self, p => {
            if is_regime(p) {
                let mut d = [0.0; SWITCHING_MAX];
                p.switching_at(x, bnd, &mut d);
                out.extend_from_slice(&d);
            }
        });
    }

    /// W3-O2: `(device, regime)` for every free regime device that is
    /// outside its held regime at `x` (a boundary distance negative) and
    /// whose law there takes another.
    pub(crate) fn outside_at(&self, x: &[f64], bnd: &Bnd, out: &mut Vec<(u32, u8)>) {
        out.clear();
        for_each_kernel!(self, p => {
            if is_regime(p) && p.duty == 0.0 {
                let mut d = [0.0; SWITCHING_MAX];
                p.switching_at(x, bnd, &mut d);
                if d.iter().any(|&v| v < 0.0) {
                    let r = p.regime_at(x, bnd);
                    if r != p.regime {
                        out.push((p.device, r));
                    }
                }
            }
        });
    }

    /// W3-R2: `to` filtered by `device`'s per-solve active set
    /// ([`DeviceKernel::within_solve`]); `to` for a device not in the set.
    pub(crate) fn admit(&self, device: u32, first: bool, seen: u32, to: u8) -> u8 {
        #[allow(unused_mut)]
        let mut out = to;
        for_each_kernel!(self, p => {
            if is_regime(p) && p.device == device {
                out = p.admit(first, seen, to);
            }
        });
        out
    }

    /// W3-R2: whether `device` is of a kind with per-solve active sets
    /// ([`DeviceKernel::ACTIVE_SETS`]).
    pub(crate) fn active_sets(&self, device: u32) -> bool {
        #[allow(unused_mut)]
        let mut out = false;
        for_each_kernel!(self, p => {
            if is_regime(p) && p.device == device {
                out = active_sets_of(p);
            }
        });
        out
    }

    /// W3-G: `(device, regime)` for every regime device whose law at the
    /// iterate `x` leaves its held regime ([`DeviceKernel::regime_of`]).
    pub(crate) fn proposals_at(&self, x: &[f64], bnd: &Bnd, out: &mut Vec<(u32, u8)>) {
        out.clear();
        for_each_kernel!(self, p => {
            if is_regime(p) {
                let r = p.regime_at(x, bnd);
                if r != p.regime {
                    out.push((p.device, r));
                }
            }
        });
    }
}

/// Places every kernel device of `program` that `owns` (by its device) with
/// pins resolved by `resolve`; `None` when there is none.
pub(crate) fn place_all(program: &crate::program::Program, owns: impl Fn(&Device) -> bool, resolve: impl Fn(usize) -> DynPin) -> Option<Box<KernelSet>> {
    #[derive(Default)]
    struct Vecs {
        bjts: Vec<Placed<Bjt>>,
        moss: Vec<Placed<Mos>>,
        #[cfg(test)]
        test_diodes: Vec<Placed<TestDiode>>,
        #[cfg(test)]
        test_vccs: Vec<Placed<TestVccs>>,
        #[cfg(test)]
        test_exp: Vec<Placed<TestExpDiode>>,
        #[cfg(test)]
        test_charges: Vec<Placed<TestCharge>>,
        #[cfg(test)]
        test_poles: Vec<Placed<TestPole>>,
        #[cfg(test)]
        test_triangles: Vec<Placed<TestTriangle>>,
        #[cfg(test)]
        test_clamps: Vec<Placed<TestClamp>>,
        #[cfg(test)]
        test_comparators: Vec<Placed<TestComparator>>,
        lm393: Vec<Placed<Lm393>>,
        tl431: Vec<Placed<Tl431>>,
        opamp: Vec<Placed<OpAmp>>,
        regulators: Vec<Placed<Regulator>>,
        jfets: Vec<Placed<Jfet>>,
        optos: Vec<Placed<Opto>>,
        scrs: Vec<Placed<Scr>>,
        triacs: Vec<Placed<Triac>>,
        analog_switches: Vec<Placed<AnalogSwitch>>,
        floating_sources: Vec<Placed<FloatingSource>>,
        dcdc: Vec<Placed<Dcdc>>,
    }
    #[allow(unused_mut)]
    let mut v = Vecs::default();
    for (d, device) in program.devices.iter().enumerate() {
        if is_kernel_kind(device.kind) && owns(device) {
            match family_of(device.kind) {
                Some(KernelFamily::Bjt) => v.bjts.push(Placed::new(d, device, Bjt::from_device(device, program.options.ambient_c), &resolve)),
                Some(KernelFamily::Mos) => v.moss.push(Placed::new(d, device, Mos::from_device(device, program.options.ambient_c), &resolve)),
                #[cfg(test)]
                Some(KernelFamily::TestDiode) => v.test_diodes.push(Placed::new(d, device, TestDiode::from_params(&device.params), &resolve)),
                #[cfg(test)]
                Some(KernelFamily::TestVccs) => v.test_vccs.push(Placed::new(d, device, TestVccs::from_params(&device.params), &resolve)),
                #[cfg(test)]
                Some(KernelFamily::TestExp) => v.test_exp.push(Placed::new(d, device, TestExpDiode::from_params(&device.params), &resolve)),
                #[cfg(test)]
                Some(KernelFamily::TestCharge) => v.test_charges.push(Placed::new(d, device, TestCharge::from_params(&device.params), &resolve)),
                #[cfg(test)]
                Some(KernelFamily::TestPole) => v.test_poles.push(Placed::new(d, device, TestPole::from_params(&device.params), &resolve)),
                #[cfg(test)]
                Some(KernelFamily::TestTriangle) => v.test_triangles.push(Placed::new(d, device, TestTriangle::from_params(&device.params), &resolve)),
                #[cfg(test)]
                Some(KernelFamily::TestClamp) => v.test_clamps.push(Placed::new(d, device, TestClamp::from_params(&device.params), &resolve)),
                #[cfg(test)]
                Some(KernelFamily::TestComparator) => v.test_comparators.push(Placed::new(d, device, TestComparator::from_params(&device.params), &resolve)),
                Some(KernelFamily::Lm393) => v.lm393.push(Placed::new(d, device, Lm393::from_device(device), &resolve)),
                Some(KernelFamily::Tl431) => v.tl431.push(Placed::new(d, device, Tl431::from_params(&device.params), &resolve)),
                Some(KernelFamily::OpAmp) => v.opamp.push(Placed::new(d, device, OpAmp::from_params(device.kind, &device.params), &resolve)),
                Some(KernelFamily::Regulator) => v.regulators.push(Placed::new(d, device, Regulator::from_params(&device.params), &resolve)),
                Some(KernelFamily::Jfet) => v.jfets.push(Placed::new(d, device, Jfet::from_device(device, program.options.ambient_c), &resolve)),
                Some(KernelFamily::Opto) => v.optos.push(Placed::new(d, device, Opto::from_device(device, program.options.ambient_c), &resolve)),
                Some(KernelFamily::Scr) => v.scrs.push(Placed::new(d, device, Scr::from_params(&device.params, program.options.ambient_c), &resolve)),
                Some(KernelFamily::Triac) => v.triacs.push(Placed::new(d, device, Triac::from_params(&device.params, program.options.ambient_c), &resolve)),
                Some(KernelFamily::AnalogSwitch) => v.analog_switches.push(Placed::new(d, device, AnalogSwitch::from_params(&device.params), &resolve)),
                Some(KernelFamily::FloatingSource) => v.floating_sources.push(Placed::new(d, device, FloatingSource, &resolve)),
                Some(KernelFamily::Dcdc) => v.dcdc.push(Placed::new(d, device, Dcdc::from_params(&device.params), &resolve)),
                None => {}
            }
        }
    }
    #[cfg(test)]
    let set = KernelSet { bjts: v.bjts.into(), moss: v.moss.into(), test_diodes: v.test_diodes.into(), test_vccs: v.test_vccs.into(), test_exp: v.test_exp.into(), test_charges: v.test_charges.into(), test_poles: v.test_poles.into(), test_triangles: v.test_triangles.into(), test_clamps: v.test_clamps.into(), test_comparators: v.test_comparators.into(), lm393: v.lm393.into(), tl431: v.tl431.into(), opamp: v.opamp.into(), regulators: v.regulators.into(), jfets: v.jfets.into(), optos: v.optos.into(), scrs: v.scrs.into(), triacs: v.triacs.into(), analog_switches: v.analog_switches.into(), dcdc: v.dcdc.into(), floating_sources: v.floating_sources.into() };
    #[cfg(not(test))]
    let set = KernelSet { bjts: v.bjts.into(), moss: v.moss.into(), lm393: v.lm393.into(), tl431: v.tl431.into(), opamp: v.opamp.into(), regulators: v.regulators.into(), jfets: v.jfets.into(), optos: v.optos.into(), scrs: v.scrs.into(), triacs: v.triacs.into(), analog_switches: v.analog_switches.into(), dcdc: v.dcdc.into(), floating_sources: v.floating_sources.into() };
    (!set.is_empty()).then(|| Box::new(set))
}

// ---- Test families ---------------------------------------------------------

/// Test kind codes, far outside the catalog's range (`kinds.rs` is the
/// orchestrator's; these never reach a record).
#[cfg(test)]
pub(crate) const TEST_DIODE_KIND: u32 = 0xFFFF_0D10;
#[cfg(test)]
pub(crate) const TEST_VCCS_KIND: u32 = 0xFFFF_0CC5;
/// N2's test kinds: a bare-exponential diode (no tangent, so its law
/// overflows past about 18 V unless `limit` holds the iterate) and a
/// two-terminal charge (a capacitor's `q = C v`, `DYNAMIC`).
#[cfg(test)]
pub(crate) const TEST_EXP_KIND: u32 = 0xFFFF_0E1D;
#[cfg(test)]
pub(crate) const TEST_CHARGE_KIND: u32 = 0xFFFF_0C4A;
/// N5's: a kind with an internal unknown (`TestPole`), for the charge
/// record's layout (pins then internal terminals).
#[cfg(test)]
pub(crate) const TEST_POLE_KIND: u32 = 0xFFFF_0901;
/// N8's: a three-terminal charge (`TestTriangle`), for a seed's loops of
/// held branches inside one device.
#[cfg(test)]
pub(crate) const TEST_TRIANGLE_KIND: u32 = 0xFFFF_0C43;
/// W3-G's: a synthetic regime device (`TestClamp`), checked against a
/// closed form.
#[cfg(test)]
pub(crate) const TEST_CLAMP_KIND: u32 = 0xFFFF_0C1A;

/// W3-G's synthetic clamp, two pins (`a`, `k`), params `[vc, r_on, g_off]`:
/// regime 0 (open) is the leak `g_off (v_a - v_k)`; regime 1 (clamping) adds
/// `(v_a - v_k - vc) / r_on`. The two agree at `v = vc`, so a crossing
/// located there is continuous. Its one boundary is `v - vc` in either
/// regime (in regime 1, the clamp current's sign); `regime_of` closes at
/// `v > vc` and opens at `v < vc`, no hysteresis.
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct TestClamp {
    pub vc: f64,
    pub r_on: f64,
    pub g_off: f64,
}

#[cfg(test)]
impl TestClamp {
    fn from_params(p: &[f64]) -> Self {
        TestClamp { vc: p[0], r_on: p[1], g_off: p[2] }
    }
}

#[cfg(test)]
impl DeviceKernel for TestClamp {
    const PINS: usize = 2;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 2;
    type State = ();
    fn eval(&self, v: &[f64], _st: &(), regime: u8, want: Want, out: &mut Eval) {
        let u = v[0] - v[1];
        let (i, g) = match regime {
            0 => (self.g_off * u, self.g_off),
            _ => (self.g_off * u + (u - self.vc) / self.r_on, self.g_off + 1.0 / self.r_on),
        };
        out.i[0] = i;
        out.i[1] = -i;
        if want.jacobian {
            out.g[0][0] = g;
            out.g[0][1] = -g;
            out.g[1][0] = -g;
            out.g[1][1] = g;
        }
    }
    fn regime_of(&self, v: &[f64], _st: &(), now: u8) -> u8 {
        let u = v[0] - v[1];
        match now {
            0 if u > self.vc => 1,
            1 if u < self.vc => 0,
            r => r,
        }
    }
    fn switching(&self, v: &[f64], _st: &(), _regime: u8, out: &mut [f64]) {
        out[0] = v[0] - v[1] - self.vc;
    }
    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        e.i[0]
    }
}

/// W3-G2's: a synthetic step-output regime device (`TestComparator`).
#[cfg(test)]
pub(crate) const TEST_COMPARATOR_KIND: u32 = 0xFFFF_0C2B;

/// W3-G2's synthetic comparator, three pins (`in`, `out`, `gnd`), params
/// `[vth, v_hi, r_out, invert]`: regime 1 is asserted (`in > vth`), regime 0
/// not; the output is a Thevenin `r_out` to `v_hi` when asserted XOR
/// `invert`, to `gnd` otherwise, so the output STEPS at a flip (an algebraic
/// jump, unlike the clamp's continuous law). The input draws nothing. Its
/// one boundary is `v_in - vth`; no hysteresis.
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct TestComparator {
    pub vth: f64,
    pub v_hi: f64,
    pub r_out: f64,
    pub invert: bool,
}

#[cfg(test)]
impl TestComparator {
    fn from_params(p: &[f64]) -> Self {
        TestComparator { vth: p[0], v_hi: p[1], r_out: p[2], invert: p[3] != 0.0 }
    }
}

#[cfg(test)]
impl DeviceKernel for TestComparator {
    const PINS: usize = 3;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 2;
    type State = ();
    fn eval(&self, v: &[f64], _st: &(), regime: u8, want: Want, out: &mut Eval) {
        let high = (regime == 1) != self.invert;
        let target = if high { self.v_hi } else { 0.0 };
        let g = 1.0 / self.r_out;
        let i = (v[1] - v[2] - target) * g;
        out.i[1] = i;
        out.i[2] = -i;
        if want.jacobian {
            out.g[1][1] = g;
            out.g[1][2] = -g;
            out.g[2][1] = -g;
            out.g[2][2] = g;
        }
    }
    fn regime_of(&self, v: &[f64], _st: &(), now: u8) -> u8 {
        let u = v[0] - v[2];
        match now {
            0 if u > self.vth => 1,
            1 if u < self.vth => 0,
            r => r,
        }
    }
    fn switching(&self, v: &[f64], _st: &(), _regime: u8, out: &mut [f64]) {
        out[0] = v[0] - v[2] - self.vth;
    }
    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        e.i[1]
    }
}

/// SPICE3's `pnjlim`: a junction voltage's step past `vcrit` taken on the
/// logarithm of the current, so `exp(v / vt)` grows at most by about `e`
/// per iterate.
pub(crate) fn pnjlim(vnew: f64, vold: f64, vt: f64, vcrit: f64) -> f64 {
    if vnew > vcrit && (vnew - vold).abs() > 2.0 * vt {
        if vold > 0.0 {
            let arg = 1.0 + (vnew - vold) / vt;
            if arg > 0.0 { vold + vt * arg.ln() } else { vcrit }
        } else {
            vt * (vnew / vt).ln()
        }
    } else {
        vnew
    }
}

/// The junction current past which [`TestExpDiode::start`] treats a
/// starting iterate as outside the law's domain.
#[cfg(test)]
const START_I_MAX: f64 = 1e3;

/// `i = Is (exp(vd / vt) - 1) + GMIN vd`, no tangent: params `[vt, is,
/// limiting]`, `limiting = 0` turning `limit` off (the test's control).
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct TestExpDiode {
    pub vt: f64,
    pub is: f64,
    pub limiting: bool,
}

#[cfg(test)]
impl TestExpDiode {
    fn from_params(p: &[f64]) -> Self {
        TestExpDiode { vt: p[0], is: p[1], limiting: p[2] != 0.0 }
    }

    fn vcrit(&self) -> f64 {
        self.vt * (self.vt / (std::f64::consts::SQRT_2 * self.is)).ln()
    }
}

#[cfg(test)]
impl DeviceKernel for TestExpDiode {
    const PINS: usize = 2;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 1;
    type State = ();
    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        use crate::devices::led::GMIN_D;
        let vd = v[0] - v[1];
        let e = (vd / self.vt).exp();
        let i = self.is * (e - 1.0) + GMIN_D * vd;
        out.i[0] = i;
        out.i[1] = -i;
        if want.jacobian {
            let g = self.is * e / self.vt + GMIN_D;
            out.g[0][0] = g;
            out.g[0][1] = -g;
            out.g[1][0] = -g;
            out.g[1][1] = g;
        }
    }
    fn limit(&self, new: &mut [f64], old: &[f64], free: &[bool]) -> bool {
        if !self.limiting {
            return false;
        }
        let vcrit = self.vcrit();
        let want = new[0] - new[1];
        let vd = pnjlim(want, old[0] - old[1], self.vt, vcrit);
        if vd == want {
            return false;
        }
        // Through the anode when it is an unknown, else the cathode.
        if free[0] {
            new[0] = new[1] + vd;
        } else if free[1] {
            new[1] = new[0] - vd;
        } else {
            return false;
        }
        true
    }
    /// A start past [`START_I_MAX`]'s voltage, a current no board carries,
    /// is taken as one `pnjlim` step from `vcrit`, so the first stamp is
    /// finite whatever a cold guess or an uncharged node put across it. A
    /// warm start at any real operating point (49 A at 0.93 V here) is left
    /// alone: limiting it from `vcrit` would only cost iterations.
    fn start(&self, v: &mut [f64], free: &[bool]) -> bool {
        if !self.limiting {
            return false;
        }
        let want = v[0] - v[1];
        if want <= self.vt * (START_I_MAX / self.is + 1.0).ln() {
            return false;
        }
        let vcrit = self.vcrit();
        let vd = pnjlim(want, vcrit, self.vt, vcrit);
        if vd == want {
            return false;
        }
        if free[0] {
            v[0] = v[1] + vd;
        } else if free[1] {
            v[1] = v[0] - vd;
        } else {
            return false;
        }
        true
    }
    /// The bare exponential up to where `exp` would overflow, its tangent
    /// past that (N5 item 7): `vsat = INFINITY` read `inf * 0 = NaN` in
    /// `JunctionLaw::current`'s tangent term once `exp` overflowed. Beyond
    /// 700 `vt` (about 18 V) the kind's own law is no current a board
    /// carries; the band's `f'' <= f' / vt` holds on the tangent too.
    fn junction_law(&self) -> Option<crate::devices::led::JunctionLaw> {
        Some(crate::devices::led::JunctionLaw::shockley(self.vt, self.is, 700.0 * self.vt))
    }
    fn element_current(&self, v: &[f64], _e: &Eval) -> f64 {
        self.is * (((v[0] - v[1]) / self.vt).exp() - 1.0)
    }
}

/// A capacitor as a kernel: `q = C (v0 - v1)`, params `[c]`; with `[c, vtn,
/// is, vsat]` a junction diode (`led::JunctionLaw`, GMIN included as the
/// companion's) with that junction capacitance across it (N4 item 2's
/// charged diode). `DYNAMIC`, so its partition steps and integrates its
/// charge.
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct TestCharge {
    pub c: f64,
    pub law: Option<crate::devices::led::JunctionLaw>,
    /// N5 item 7: `q = c v + c1 v^2` (a voltage-dependent capacitance
    /// `c + 2 c1 v`), the fifth param; 0 for the plain capacitance.
    pub c1: f64,
    /// N9 item 3: pin 1's charge is `-q0 - skew v`, the third param of
    /// `[c, c1, skew]`: `c[1][0] = c[0][1] - skew`, an asymmetric matrix
    /// whose rows still sum to zero (no datum coupling) but whose charge is
    /// not conserved. 0: a capacitor network.
    pub skew: f64,
    /// N10: `cg` from pin 0 to the absolute datum (`q_0 += cg v_0`, a row
    /// of `C` that does not sum to zero), the fourth param of `[c, c1, skew,
    /// cg, skew_w, datum]`: a charge that leaves the device.
    pub cg: f64,
    /// N10 item 4: a state-dependent asymmetry: with `skew_w > 0` the skew
    /// holds near `v = 0` alone, `c[1][0] = c[0][1] - skew / (1 + (v /
    /// skew_w)^2)` (pin 1's charge `-q0 - skew skew_w atan(v / skew_w)`),
    /// symmetric to rounding a few thousand widths away.
    pub skew_w: f64,
    /// N10 item 3: its topology declares pin 0's coupling to the datum
    /// (`charge_couples(0, None)`); 0 leaves `cg` undeclared.
    pub datum: bool,
}

#[cfg(test)]
impl TestCharge {
    fn from_params(p: &[f64]) -> Self {
        // N10: `[c, c1, skew, cg, skew_w, datum]`, no junction law.
        if p.len() == 6 {
            return TestCharge { c: p[0], law: None, c1: p[1], skew: p[2], cg: p[3], skew_w: p[4], datum: p[5] != 0.0 };
        }
        let law = (p.len() >= 4).then(|| crate::devices::led::JunctionLaw::shockley(p[1], p[2], p[3]));
        // N8 item 3: `[c, c1]` is the plain law's `q = c v + c1 v^2`; N9
        // item 3: `[c, c1, skew]`.
        let c1 = if matches!(p.len(), 2 | 3) { p[1] } else { p.get(4).copied().unwrap_or(0.0) };
        let skew = if p.len() == 3 { p[2] } else { 0.0 };
        TestCharge { c: p[0], law, c1, skew, cg: 0.0, skew_w: 0.0, datum: false }
    }
}

#[cfg(test)]
impl DeviceKernel for TestCharge {
    const PINS: usize = 2;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = true;
    const REGIMES: u8 = 1;
    type State = ();
    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        let vd = v[0] - v[1];
        if let Some(law) = self.law {
            use crate::devices::led::GMIN_D;
            let i = law.current(vd) + GMIN_D * vd;
            out.i[0] = i;
            out.i[1] = -i;
            if want.jacobian {
                let (g, _) = law.companion(vd);
                out.g[0][0] = g;
                out.g[0][1] = -g;
                out.g[1][0] = -g;
                out.g[1][1] = g;
            }
        }
        if want.charge {
            let c = self.c + 2.0 * self.c1 * vd;
            out.q[0] = self.c * vd + self.c1 * vd * vd;
            let (sq, sc) = if self.skew_w > 0.0 {
                let w = self.skew_w;
                (self.skew * w * (vd / w).atan(), self.skew / (1.0 + (vd / w) * (vd / w)))
            } else {
                (self.skew * vd, self.skew)
            };
            out.q[1] = -out.q[0] - sq;
            out.c[0][0] = c;
            out.c[0][1] = -c;
            out.c[1][0] = -c - sc;
            out.c[1][1] = c + sc;
            out.q[0] += self.cg * v[0];
            out.c[0][0] += self.cg;
        }
    }
    fn junction_law(&self) -> Option<crate::devices::led::JunctionLaw> {
        self.law
    }
    /// A bare constant capacitor is linear; with a junction law or `c1` it
    /// is not.
    fn linear(&self) -> bool {
        self.law.is_none() && self.c1 == 0.0 && self.skew_w == 0.0
    }
    fn constant_charge(&self) -> bool {
        self.c1 == 0.0 && self.skew_w == 0.0
    }
    /// No skew and no charge to the datum: `q = c v + c1 v^2` across its
    /// pins (PSUNL2: its junction law's current, if any, beside it).
    fn charge_pair(&self) -> bool {
        self.skew == 0.0 && self.cg == 0.0
    }
    /// Pairs only, `skew` or not (N9 item 3: a kind whose topology claims
    /// what its matrix does not hold); pin 0 to the datum where `datum`
    /// declares it (N10 item 3).
    fn charge_couples(&self, t: usize, u: Option<usize>) -> bool {
        u.is_some() || (t == 0 && self.datum)
    }
    /// The terminal current into pin 0, the charge current included (the
    /// published `e` carries it): a capacitor's series current, a diode's
    /// GMIN-free law plus that.
    fn element_current(&self, v: &[f64], e: &Eval) -> f64 {
        match self.law {
            Some(_) => e.i[0] - crate::devices::led::GMIN_D * (v[0] - v[1]),
            None => e.i[0],
        }
    }
}

/// Three capacitors as one kernel (N8 item 2c): `c[0]` from pin 0 to pin 1,
/// `c[1]` from 1 to 2, `c[2]` from 2 to 0, params `[c01, c12, c20]`: its
/// charge network is a loop of three pairs, the third of which closes a
/// loop of held branches in a seed's branch solve.
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct TestTriangle {
    pub c: [f64; 3],
    /// N11 item 3: a fourth param, nonzero, declares only the pairs its
    /// bits name (`charge_couples`; 1: `0 - 1`, 2: `1 - 2`, 4: `0 - 2`),
    /// whatever `c` couples. 0 declares every pair.
    pub declared: u8,
}

#[cfg(test)]
impl TestTriangle {
    /// `[c01, c12, c20]`, then `declared` (N11 item 3), 0 when absent.
    fn from_params(p: &[f64]) -> Self {
        TestTriangle { c: [p[0], p[1], p[2]], declared: p.get(3).map_or(0, |&f| f as u8) }
    }
}

#[cfg(test)]
impl DeviceKernel for TestTriangle {
    const PINS: usize = 3;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = true;
    const REGIMES: u8 = 1;
    type State = ();
    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        if want.charge {
            let (mut q, mut cm) = ([0.0; 3], [[0.0; 3]; 3]);
            for (k, &c) in self.c.iter().enumerate() {
                let (a, b) = (k, (k + 1) % 3);
                q[a] += c * (v[a] - v[b]);
                q[b] -= c * (v[a] - v[b]);
                cm[a][a] += c;
                cm[b][b] += c;
                cm[a][b] -= c;
                cm[b][a] -= c;
            }
            for t in 0..3 {
                out.q[t] = q[t];
                out.c[t][..3].copy_from_slice(&cm[t]);
            }
        }
    }
    fn linear(&self) -> bool {
        true
    }
    fn constant_charge(&self) -> bool {
        true
    }
    /// PSUNL2 (N21 item 2.3): three conserved pairs, every pair declared
    /// (a kind declaring fewer than its matrix couples stays off the rail).
    fn charge_pair(&self) -> bool {
        self.declared == 0
    }
    fn charge_couples(&self, t: usize, u: Option<usize>) -> bool {
        let bit = match (t.min(u.unwrap_or(t)), t.max(u.unwrap_or(t))) {
            (0, 1) => 1,
            (1, 2) => 2,
            (0, 2) => 4,
            _ => 0,
        };
        u.is_some() && (self.declared == 0 || self.declared & bit != 0)
    }
    /// The terminal current into pin 0, its charge current (the published
    /// `e` carries it).
    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        e.i[0]
    }
}

/// A one-pole low-pass with its pole as an internal unknown (D-K 1.5's
/// op-amp pole, reduced): pins `in`, `ref`, internal `p`; `g (v_in - v_p)`
/// flows from `in` into `p`, whose charge `C (v_p - v_ref)` it charges.
/// Params `[g, c]`. N5 item 3: its charge record is three terminals long,
/// two pins and one internal. Placing it waits for internal unknowns
/// (`Placed::new` asserts `INTERNAL == 0`).
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct TestPole {
    pub g: f64,
    pub c: f64,
}

#[cfg(test)]
impl TestPole {
    fn from_params(p: &[f64]) -> Self {
        TestPole { g: p[0], c: p[1] }
    }
}

#[cfg(test)]
impl DeviceKernel for TestPole {
    const PINS: usize = 2;
    const INTERNAL: usize = 1;
    const DYNAMIC: bool = true;
    const REGIMES: u8 = 1;
    type State = ();
    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        let i = self.g * (v[0] - v[2]);
        out.i[0] = i;
        out.i[2] = -i;
        if want.jacobian {
            out.g[0][0] = self.g;
            out.g[0][2] = -self.g;
            out.g[2][0] = -self.g;
            out.g[2][2] = self.g;
        }
        if want.charge {
            out.q[2] = self.c * (v[2] - v[1]);
            out.q[1] = -out.q[2];
            out.c[2][2] = self.c;
            out.c[2][1] = -self.c;
            out.c[1][2] = -self.c;
            out.c[1][1] = self.c;
        }
    }
    fn linear(&self) -> bool {
        true
    }
    /// Its one capacitance, from the pole (terminal 2) to `ref` (1).
    fn charge_couples(&self, t: usize, u: Option<usize>) -> bool {
        (t, u) == (1, Some(2))
    }
    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        e.i[0]
    }
}

/// A two-terminal junction (anode, cathode) with an LED's law: params
/// `[vtn, is, vsat]` (`led::JunctionLaw`). The current into the anode is
/// `I(v) + GMIN_D v`, the companion's; `elementI` excludes GMIN, as an LED's.
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct TestDiode {
    pub law: crate::devices::led::JunctionLaw,
}

#[cfg(test)]
impl TestDiode {
    fn from_params(p: &[f64]) -> Self {
        TestDiode { law: crate::devices::led::JunctionLaw::shockley(p[0], p[1], p[2]) }
    }
}

#[cfg(test)]
impl DeviceKernel for TestDiode {
    const PINS: usize = 2;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 1;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        use crate::devices::led::GMIN_D;
        let vd = v[0] - v[1];
        let i = self.law.current(vd) + GMIN_D * vd;
        out.i[0] = i;
        out.i[1] = -i;
        if want.jacobian {
            let vc = if vd > self.law.vsat { self.law.vsat } else { vd };
            let g = (self.law.is * (vc / self.law.vtn).exp()) / self.law.vtn + GMIN_D;
            out.g[0][0] = g;
            out.g[0][1] = -g;
            out.g[1][0] = -g;
            out.g[1][1] = g;
        }
    }

    fn junction_law(&self) -> Option<crate::devices::led::JunctionLaw> {
        Some(self.law)
    }

    fn element_current(&self, v: &[f64], _e: &Eval) -> f64 {
        self.law.current(v[0] - v[1])
    }
}

/// A three-terminal transconductor (ctrl, out, ref): `gm (v_ctrl - v_ref)`
/// flows into `out` and back out of `ref`; `ctrl` draws nothing. Params
/// `[gm]`. `elementI` is the `out` current.
#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct TestVccs {
    pub gm: f64,
}

#[cfg(test)]
impl TestVccs {
    fn from_params(p: &[f64]) -> Self {
        TestVccs { gm: p[0] }
    }
}

#[cfg(test)]
impl DeviceKernel for TestVccs {
    const PINS: usize = 3;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 1;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        let i = self.gm * (v[0] - v[2]);
        out.i[1] = i;
        out.i[2] = -i;
        if want.jacobian {
            out.g[1][0] = self.gm;
            out.g[1][2] = -self.gm;
            out.g[2][0] = -self.gm;
            out.g[2][2] = self.gm;
        }
    }

    fn linear(&self) -> bool {
        true
    }

    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        e.i[1]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A linear capacitor as a dynamic kernel would report it, `q = C v`.
    fn cap_eval(c: f64, v: [f64; 2]) -> Eval {
        let mut e = Eval::ZERO;
        e.q[0] = c * (v[0] - v[1]);
        e.q[1] = -e.q[0];
        e.c[0][0] = c;
        e.c[0][1] = -c;
        e.c[1][0] = -c;
        e.c[1][1] = c;
        e
    }

    #[test]
    fn the_be_charge_companion_is_the_capacitor_companion() {
        let (c, h, v_prev, v) = (1e-6, 1e-4, 1.25, 2.0);
        let mut e = cap_eval(c, [v, 0.0]);
        let q_prev = c * v_prev;
        apply_charge(&mut e, 2, 1.0 / h, &[be_hist(q_prev, h), be_hist(-q_prev, h)]);
        // BE: i = C (v - v_prev) / h, G = C / h.
        assert!((e.i[0] - c * (v - v_prev) / h).abs() <= 1e-15 * (c * v / h));
        assert_eq!(e.i[1], -e.i[0]);
        // `alpha C` rounds once more than `C / h`.
        assert!((e.g[0][0] - c / h).abs() <= 1e-15 * (c / h));
        assert_eq!(e.g[0][1], -e.g[0][0]);
    }

    #[test]
    fn the_trapezoid_charge_companion_is_the_capacitor_companion() {
        let (c, h, v_prev, v, i_prev) = (1e-6, 1e-4, 1.25, 2.0, 3e-3);
        let mut e = cap_eval(c, [v, 0.0]);
        let q_prev = c * v_prev;
        apply_charge(&mut e, 2, 2.0 / h, &[trap_hist(q_prev, i_prev, h), trap_hist(-q_prev, -i_prev, h)]);
        // Trapezoid: i = 2 C (v - v_prev) / h - i_prev, G = 2 C / h.
        let want = 2.0 * c * (v - v_prev) / h - i_prev;
        assert!((e.i[0] - want).abs() <= 1e-15 * (2.0 * c * v / h), "{} vs {want}", e.i[0]);
        assert!((e.g[0][0] - 2.0 * c / h).abs() <= 1e-15 * (2.0 * c / h));
    }

    #[test]
    fn limit_moves_a_free_cathode_when_the_anode_is_on_a_boundary() {
        // N2V item 1: the anode reads 50 V off the boundary, the cathode is
        // unknown 0. The first iterate puts 50 V across the junction; the
        // kind limits through the cathode, the one terminal it may move.
        let k = TestExpDiode { vt: 0.02585, is: 1e-14, limiting: true };
        let pins = {
            let mut pins = [DynPin { local: None, node: 0 }; MAX_T];
            pins[0] = DynPin { local: None, node: 1 };
            pins[1] = DynPin { local: Some(0), node: 2 };
            pins
        };
        let p = Placed { device: 0, pins, k, state: (), regime: 0, forced: false, duty: 0.0, duty_to: 0 };
        let voltages = [0.0, 50.0, 0.0];
        let bnd = Bnd::new(&voltages);
        let (mut new, old) = ([0.0], [49.4]);
        assert!(p.limit(&mut new, Some(&old), &bnd, 1), "the kind limited");
        let vd = 50.0 - new[0];
        assert!(vd > 0.6 && vd < 0.9, "the junction moved about one e-fold past 0.6 V, not to 50 V: {vd}");
        // Neither terminal free (the cathode an unknown past `writable`):
        // nothing to move, no limit.
        let mut new = [0.0];
        assert!(!p.limit(&mut new, Some(&old), &bnd, 0));
        assert_eq!(new, [0.0]);
    }

    #[test]
    fn n9_a_seeded_nonlinear_charge_branch_holds_the_voltage_its_carried_charge_holds() {
        // N9 item 1: a seed holds a kernel branch at the voltage where its
        // charge equals the carried one, `q(v) = q_prev`. One Newton step
        // `C dv = q(x) - q_prev` from `x` is that voltage only for a linear
        // charge. `q = c1 v^2` (TestCharge's `c1`) from `a` (unknown 0) to
        // ground: (x at a, carried charge, the voltage it holds).
        let c1 = 1e-3;
        let k = TestCharge { c: 0.0, law: None, c1, skew: 0.0, cg: 0.0, skew_w: 0.0, datum: false };
        let mut pins = [DynPin { local: None, node: 0 }; MAX_T];
        pins[0] = DynPin { local: Some(0), node: 1 };
        let p = Placed { device: 0, pins, k, state: (), regime: 0, forced: false, duty: 0.0, duty_to: 0 };
        let voltages = [0.0, 0.0];
        let bnd = Bnd::new(&voltages);
        let cases = [
            // Uncharged (0 V) with x at 5 V: one step held 2.5 V.
            ("uncharged, x at 5 V", 5.0, 0.0, 0.0),
            // Charged at 3 V, x at 5 V: one step held 3.4 V.
            ("3 V, x at 5 V", 5.0, c1 * 9.0, 3.0),
            // Charged at 5 V, x at 0 V where C is 0: the step was 0 (and
            // the network read at x had no branch).
            ("5 V, x at 0 V", 0.0, c1 * 25.0, 5.0),
        ];
        for (what, x, q, want) in cases {
            let mut out = Vec::new();
            assert!(p.charge_branches(&[x], &bnd, 0, Some(&[q, -q]), &mut out), "{what}: a capacitor network");
            let held: Vec<f64> = out.iter().map(|br| br.v).collect();
            println!("N9 item 1 {what}: held {held:?}, want {want}");
            if want == 0.0 && out.is_empty() {
                continue;
            }
            assert_eq!(out.len(), 1, "{what}: one branch: {out:?}");
            assert!((out[0].v - want).abs() <= 1e-9, "{what}: the branch holds {} V, its charge {want} V", out[0].v);
        }
    }

    #[test]
    fn n10_a_carried_charge_no_voltage_reaches_reports_it_and_holds_no_branch() {
        // N10 item 2 (N9V): `held_voltages` solves `q(v) = q_prev` by Newton
        // and returned its last iterate whether or not it got there. `q = c1
        // v^2` from `a` to ground has no voltage below its vertex's charge
        // (0): carried at `-c1` (as if from -1 V squared), the iterates wander
        // about the vertex and the 80th can sit on the `C > 0` side, where
        // the network read there makes a branch held at a voltage that does
        // not carry `q_prev`. Reported, the device's branches decline (as a
        // matrix that is no capacitor network does) and the split keeps its
        // companion; a charge a voltage does reach still holds its branch.
        let c1 = 1e-3;
        let k = TestCharge { c: 0.0, law: None, c1, skew: 0.0, cg: 0.0, skew_w: 0.0, datum: false };
        let mut pins = [DynPin { local: None, node: 0 }; MAX_T];
        pins[0] = DynPin { local: Some(0), node: 1 };
        let p = Placed { device: 0, pins, k, state: (), regime: 0, forced: false, duty: 0.0, duty_to: 0 };
        let voltages = [0.0, 0.0];
        let bnd = Bnd::new(&voltages);
        for x in [5.0, 0.3, -2.0, 0.0] {
            let mut out = Vec::new();
            let ok = p.charge_branches(&[x], &bnd, 0, Some(&[-c1, c1]), &mut out);
            println!("N10 item 2 x {x}: ok {ok}, branches {out:?}");
            assert!(!ok, "x at {x} V: no voltage carries -c1, yet the device held {out:?}");
        }
        let mut out = Vec::new();
        assert!(p.charge_branches(&[5.0], &bnd, 0, Some(&[4.0 * c1, -4.0 * c1]), &mut out), "2 V's charge is reached");
        assert!(out.len() == 1 && (out[0].v.abs() - 2.0).abs() <= 1e-9, "held at +-2 V: {out:?}");
    }

    #[test]
    fn n12_a_roundoff_level_coupling_needs_no_declared_pair_but_a_real_one_does() {
        // N12 item 3a (N11V): symmetry and row sums are judged to 1e-12 of
        // their row's scale, an undeclared pair's coupling exactly against
        // 0. A triangle `[1 nF, k nF, 1 nF]` on (a, b, c), declaring a-b and
        // c-a, couples b-c by `k nF`: at k = 1e-14 that is a roundoff of
        // both rows' 2 nF (conserved, as its row sum would be), at k = 1e-6
        // a coupling (not). (N13 item 3: c needs a charge of its own, the
        // c-a nF, or the coupling is all of its row.)
        let mut pins = [DynPin { local: None, node: 0 }; MAX_T];
        for (t, pin) in pins.iter_mut().take(3).enumerate() {
            *pin = DynPin { local: Some(t), node: t + 1 };
        }
        let voltages = [0.0; 4];
        let bnd = Bnd::new(&voltages);
        for (k, want) in [(1e-14, true), (1e-6, false), (0.0, true)] {
            let p = Placed { device: 0, pins, k: TestTriangle { c: [1e-9, k * 1e-9, 1e-9], declared: 1 | 4 }, state: (), regime: 0, forced: false, duty: 0.0, duty_to: 0 };
            assert_eq!(p.charge_conserved(&[1.0, 2.0, 3.0], &bnd), want, "b-c coupled by {k:e} of a-b");
        }
    }

    #[test]
    fn n13_a_small_node_coupled_to_a_large_one_is_judged_at_the_small_rows_scale() {
        // N13 item 3 (N12V): `[1 F, 1 fF, 0]` couples c (1 fF of charge,
        // all of it to b) to b (1 F to a). At b's scale (2 F) 1 fF is
        // roundoff, at c's it is the whole row: the undeclared b-c pair
        // carries c's charge out of {a, b}, so it is not conserved.
        let mut pins = [DynPin { local: None, node: 0 }; MAX_T];
        for (t, pin) in pins.iter_mut().take(3).enumerate() {
            *pin = DynPin { local: Some(t), node: t + 1 };
        }
        let voltages = [0.0; 4];
        let bnd = Bnd::new(&voltages);
        // With 1 F of c's own to a (declared), the same 1 fF is roundoff of
        // both rows.
        for (c, declared, want) in [([1.0, 1e-15, 0.0], 1, false), ([1.0, 1e-15, 1.0], 1 | 4, true), ([1.0, 0.0, 0.0], 1, true)] {
            let p = Placed { device: 0, pins, k: TestTriangle { c, declared }, state: (), regime: 0, forced: false, duty: 0.0, duty_to: 0 };
            assert_eq!(p.charge_conserved(&[1.0, 2.0, 3.0], &bnd), want, "triangle {c:?}, pairs {declared} declared");
        }
    }

    #[test]
    fn a_production_build_has_only_the_landed_kernel_kinds_in_the_catalog_range() {
        // W3-C landed the lm393 and the tl431, W3-T1 the BJTs, W3-O the op-amps, W3-T2 the MOSFETs, W3-R the regulators, W3-X the dc-dc converter,
        // W3-F the JFETs, the opto, the thyristors and the analog switch, FLOATSRC2 the floating source (internal, never read from a
        // program); every other kind waits for its package.
        let landed = [crate::kinds::LM393, crate::kinds::TL431, crate::kinds::BJT_NPN, crate::kinds::BJT_PNP, crate::kinds::LM358, crate::kinds::MCP6002, crate::kinds::LM386, crate::kinds::NMOS, crate::kinds::PMOS, crate::kinds::LINEAR_REG, crate::kinds::LM317, crate::kinds::NJFET, crate::kinds::PJFET, crate::kinds::OPTO_NPN, crate::kinds::SCR, crate::kinds::TRIAC, crate::kinds::ANALOG_SWITCH, crate::kinds::DCDC_CONVERTER, crate::kinds::FLOATING_SOURCE];
        for kind in 0..1000u32 {
            assert_eq!(is_kernel_kind(kind), landed.contains(&kind), "kind {kind} must not be a kernel until its package lands");
        }
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Eval {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.q, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Want {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.jacobian, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.charge, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for ChargeBranch {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pin_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pin_u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for KernelSet {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bjts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.moss, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.test_diodes, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.test_vccs, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.test_exp, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.test_charges, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.test_poles, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.test_triangles, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.test_clamps, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.test_comparators, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lm393, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.tl431, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.opamp, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.regulators, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.jfets, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.optos, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.scrs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.triacs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.analog_switches, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dcdc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.floating_sources, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for TestClamp {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.r_on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g_off, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for TestComparator {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vth, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v_hi, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.r_out, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.invert, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for TestExpDiode {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vt, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.is, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.limiting, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for TestCharge {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.law, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c1, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.skew, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cg, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.skew_w, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.datum, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for TestTriangle {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.declared, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for TestPole {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for TestDiode {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.law, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for TestVccs {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.gm, w); }
        n
    }
}

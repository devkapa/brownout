//! LINEXP: the exact step of a linear stepped partition.
//!
//! Between source edges such a partition (resistors, switch contacts, Norton
//! and fixed sources, capacitors with or without esr, windings and coupled
//! pairs; no junction, kernel, thermistor, IC pin, rail or crossing watch) is
//! `s' = A s + b(t)` in its states `s` (the engine's `vc` layout: capacitor
//! voltages, winding currents, coupled pair currents), with `b` affine in the
//! boundary nodes. Its solution over a step is exact: the certified modal
//! kernel ([`crate::solve::modal`], EXSTEP slice 1) for a constant or ramping
//! boundary, and the same plus the sine's closed-form particular solution for
//! a running sine. The trapezoid needed about 100 steps per falling edge to
//! hold a decay within W0 (P0MAG5); this takes one step per source edge or
//! host stop.
//!
//! The system is read from the engine's own linear stamps
//! ([`crate::solve::linear_elements`], the node shunts) with each state as
//! its companion's `h -> 0` limit: a winding is a current source of its own
//! current, a capacitor with esr is `1 / esr` behind its voltage, an esr-0
//! capacitor an MNA voltage branch. `A` is the derivative at unit states with
//! the boundary at zero and every injection off; `b(t)` the derivative at
//! zero states with the boundary at `t`. The assembled matrix is the cache
//! key: a switch flip or live edit changes it, and a declined system (the
//! modal kernel cannot certify it, a C-loop leaves the matrix singular) is
//! remembered so the trapezoid takes it.
use super::*;
use crate::lu::lu_factor;
use crate::solve::modal::{self, Modal, Workspace};

#[cfg(test)]
thread_local! {
    /// Test seam: the trapezoid path for every partition (fail-first runs).
    pub(crate) static LINEXP_OFF: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Test seam: exact steps taken.
    pub(crate) static LINEXP_STEPS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// One partition's cached system.
#[derive(Debug, Clone)]
pub(super) struct ExactSys {
    /// The assembled `big x big` matrix the rest was built from.
    key: Vec<f64>,
    size: usize,
    big: usize,
    n: usize,
    /// Of `key`, with each island of `cut` grounded at a node.
    lu: Option<LuFactorization>,
    /// `big x n`, column `k` the unknowns at unit state `k` (boundary zero).
    xs: Vec<f64>,
    /// `n x n`, row-major.
    a: Vec<f64>,
    modal: Option<Modal>,
    ws: Option<Workspace>,
    /// The sines' particular solutions `(w, beta, Re P, Im P)`, `(jwI - A) P = beta`
    /// (at most [`SINE_CACHE`]).
    sines: Vec<(f64, Vec<f64>, Vec<f64>, Vec<f64>)>,
    /// Per moving boundary node, `db / du` (the system is affine in the boundary).
    betas: Vec<(usize, Vec<f64>)>,
    /// The step's IC pieces (`ic_pieces`), set by each `attempt`: their
    /// conductances are in `key`, their injections read by `instant`.
    ic: Vec<Branch>,
    /// The parts of the partition only windings lead out of, if any ([`Cut`]).
    cut: Option<Box<Cut>>,
}

/// The parts of a partition ("islands") with no conductance or capacitor to
/// the boundary or to each other: only windings lead out. Kirchhoff's current
/// law makes the winding currents into such an island an algebraic equation,
/// not a state: they sum to what its current sources inject. Left as a state
/// (the sum over the node shunts' 1e-12 S is the island's voltage) it is a
/// rate near `1e12 / L`, 1e16 per second, and every other rate loses its
/// digits beside it ([`modes_hold`]). So `a` and `b` are the system on the
/// currents that satisfy the law. An island's own voltage `v` is the one that
/// keeps them doing so: `c' (ds + reach v) = 0`, with `c` the windings'
/// incidence on the islands, `reach = L^-1 c` how the windings answer an
/// island's volt, and `stiff = (c' reach)^-1`. States that break the law
/// (a switch has just opened on a current) go to the nearest that keep it in
/// stored energy, `s - reach stiff c' s`: the flux round every loop of windings
/// is conserved, where the shunts took them within 1e-15 s.
#[derive(Debug, Clone)]
struct Cut {
    /// Each island's nodes, as locals, and the windings on it as `(state,
    /// sign)`, `+1` where the winding's first pin is there.
    islands: Vec<(Vec<usize>, Vec<(usize, f64)>)>,
    /// Groups of islands that no winding ties to the boundary either, each
    /// group's nodes. One island of each is not in `islands` (its law follows
    /// from the others'); the shunts settle the group's mean voltage.
    adrift: Vec<Vec<usize>>,
    /// The windings that no current can flow in, having no way back: those to
    /// a free end, and those alone between two parts of the board.
    dead: Vec<usize>,
    /// The factor `U` of the energy, `s' W s = |U s|^2`, as each state's
    /// `(row's diagonal, its entry on the next state)`.
    root: Vec<(f64, f64)>,
    /// `n x islands`, row-major.
    reach: Vec<f64>,
    /// `(c' reach)^-1`.
    stiff: Vec<f64>,
    /// The derivative at unit states with each island's first node grounded.
    grounded: Vec<f64>,
    /// The currents the step's current sources force round the windings (set
    /// by each `attempt`, as `ic`): the modal states are `s - forced`.
    forced: Vec<f64>,
}

impl Cut {
    /// The islands of a linear partition, and a node of each to ground.
    /// `None` without one that a winding leaves.
    fn find(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic: &[Branch], bnd: &Bnd, n: usize) -> Option<(Cut, Vec<usize>)> {
        let windings: Vec<(usize, &DynPin, &DynPin)> = {
            let (nc, nl) = (shape.capacitors.len(), shape.capacitors.len() + shape.inductors.len());
            let coils = shape.inductors.iter().enumerate().map(|(k, l)| (nc + k, &l.pins[0], &l.pins[1]));
            coils.chain(shape.coupled.iter().enumerate().flat_map(|(k, m)| [(nl + 2 * k, &m.pins[0], &m.pins[1]), (nl + 2 * k + 1, &m.pins[2], &m.pins[3])])).collect()
        };
        if windings.is_empty() {
            return None;
        }
        // Each node's root in `up`; the boundary is one node, the last.
        let edge = shape.n;
        fn root(up: &[usize], mut i: usize) -> usize {
            while up[i] != i {
                i = up[i];
            }
            i
        }
        let at = |p: &DynPin| bnd.local(p).unwrap_or(edge);
        let join = |up: &mut Vec<usize>, a: &DynPin, b: &DynPin| {
            let (a, b) = (root(up, at(a)), root(up, at(b)));
            up[a.min(b)] = a.max(b);
        };
        let mut up: Vec<usize> = (0..=edge).collect();
        crate::solve::linear_elements(shape, live_params, |a, b, g, _| if g != 0.0 { join(&mut up, a, b) });
        ic.iter().filter(|b| b.2 != 0.0).for_each(|(a, b, _, _)| join(&mut up, a, b));
        shape.capacitors.iter().for_each(|c| join(&mut up, &c.pins[0], &c.pins[1]));
        let mut group = up.clone();
        windings.iter().for_each(|(_, a, b)| join(&mut group, a, b));
        let (mut islands, mut adrift, mut ground) = (Vec::new(), Vec::new(), Vec::new());
        for r in (0..edge).filter(|&r| up[r] == r) {
            let nodes: Vec<usize> = (0..edge).filter(|&l| root(&up, l) == r).collect();
            ground.push(nodes[0]);
            if group[r] == r {
                adrift.push((0..edge).filter(|&l| root(&group, l) == r).collect());
                continue;
            }
            let on = |p: &DynPin| root(&up, at(p)) == r;
            let coils = windings.iter().filter(|(_, a, b)| on(a) != on(b)).map(|&(k, a, _)| (k, if on(a) { 1.0 } else { -1.0 })).collect();
            islands.push((nodes, coils));
        }
        // A winding no loop runs through: without it its ends are apart.
        let dead = (0..windings.len()).filter(|&w| {
            let mut rest = up.clone();
            windings.iter().enumerate().filter(|(j, _)| *j != w).for_each(|(_, (_, a, b))| join(&mut rest, a, b));
            root(&rest, at(windings[w].1)) != root(&rest, at(windings[w].2))
        });
        let dead = dead.map(|w| windings[w].0).collect();
        (!islands.is_empty()).then(|| (Cut { islands, adrift, dead, root: energy_root(shape), reach: Vec::new(), stiff: Vec::new(), grounded: vec![0.0; n * n], forced: vec![0.0; n] }, ground))
    }

    /// `reach` and `stiff` from the shape's own derivative at an island's volt.
    fn tie(&mut self, shape: &DynShape, size: usize, big: usize, n: usize, ideal: &[Option<usize>], zero: &Bnd) -> Option<()> {
        let m = self.islands.len();
        let (mut reach, mut sums, zeros) = (vec![0.0; n * m], vec![0.0; m * m], vec![0.0; n]);
        for (j, (nodes, _)) in self.islands.iter().enumerate() {
            let (mut y, mut ds, mut io) = (vec![0.0; big], vec![0.0; n], vec![0.0; n]);
            nodes.iter().for_each(|&l| y[l] = 1.0);
            derive(shape, zero, size, ideal, &y, &zeros, &mut ds, &mut io);
            (0..n).for_each(|i| reach[i * m + j] = ds[i]);
            self.sums(&ds).iter().enumerate().for_each(|(i, v)| sums[i * m + j] = *v);
        }
        let lu = lu_factor(sums, m).ok()?;
        let mut stiff = vec![0.0; m * m];
        for j in 0..m {
            let mut col = vec![0.0; m];
            col[j] = 1.0;
            lu.solve(&mut col).ok()?;
            (0..m).for_each(|i| stiff[i * m + j] = col[i]);
        }
        (self.reach, self.stiff) = (reach, stiff);
        Some(())
    }

    /// `c' v`: what the windings carry out of each island.
    fn sums(&self, v: &[f64]) -> Vec<f64> {
        self.islands.iter().map(|(_, coils)| coils.iter().map(|&(k, sign)| sign * v[k]).sum()).collect()
    }

    /// The islands' volts that answer the sums `q`.
    fn volts(&self, q: &[f64]) -> Vec<f64> {
        self.stiff.chunks_exact(q.len()).map(|row| row.iter().zip(q).map(|(a, b)| a * b).sum()).collect()
    }

    /// `v += scale reach volts`.
    fn push(&self, v: &mut [f64], volts: &[f64], scale: f64) {
        v.iter_mut().zip(self.reach.chunks_exact(volts.len())).for_each(|(x, row)| *x += scale * row.iter().zip(volts).map(|(r, u)| r * u).sum::<f64>());
    }

    /// The part of `v` that carries nothing out of an island. Twice over: the
    /// first pass leaves the rounding of the whole `v` in the sums, and that
    /// is an island's volt too, so it goes from every winding together. What
    /// is then left in a `dead` winding is made the zero it is, because the
    /// balancing of the modes and the checks of the forcing go by ratios.
    fn lawful(&self, v: &mut [f64]) {
        for _ in 0..2 {
            self.push(v, &self.volts(&self.sums(v)), -1.0);
        }
        self.dead.iter().for_each(|&k| v[k] = 0.0);
    }

    /// A bound on the rounding [`Cut::lawful`] leaves of a derivative whose
    /// terms were as large as `terms`.
    fn rounding(&self, terms: &[f64]) -> Vec<f64> {
        let m = self.islands.len();
        let sums: Vec<f64> = self.islands.iter().map(|(_, coils)| coils.iter().map(|&(k, _)| terms[k]).sum()).collect();
        let volts: Vec<f64> = self.stiff.chunks_exact(m).map(|row| row.iter().zip(&sums).map(|(a, q)| a.abs() * q).sum()).collect();
        terms.iter().zip(self.reach.chunks_exact(m)).map(|(t, row)| 16.0 * f64::EPSILON * (t + row.iter().zip(&volts).map(|(r, u)| r.abs() * u).sum::<f64>())).collect()
    }

    /// The states `v` in units of energy, `U v`: where the modes are found and
    /// stepped. There a network of resistances is symmetric and its modes at
    /// right angles, whatever the windings' sizes and couplings; on the
    /// currents, two windings coupled at 0.9999 share every mode, and its
    /// digits with it.
    fn to_energy(&self, v: &mut [f64]) {
        for (k, &(d, next)) in self.root.iter().enumerate() {
            v[k] = d * v[k] + if next == 0.0 { 0.0 } else { next * v[k + 1] };
        }
    }

    /// The states of `v` in units of energy, `U^-1 v`.
    fn from_energy(&self, v: &mut [f64]) {
        for (k, &(d, next)) in self.root.iter().enumerate().rev() {
            v[k] = (v[k] - if next == 0.0 { 0.0 } else { next * v[k + 1] }) / d;
        }
    }

    /// Unit vectors at right angles that span what [`Cut::lawful`] takes away,
    /// `reach`, in units of energy (Gram and Schmidt, each twice over).
    fn unlawful(&self) -> Vec<Vec<f64>> {
        let mut out: Vec<Vec<f64>> = Vec::new();
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
        for j in 0..self.islands.len() {
            let mut v: Vec<f64> = self.reach.iter().skip(j).step_by(self.islands.len()).copied().collect();
            self.to_energy(&mut v);
            for q in out.iter().chain(&out) {
                let along = dot(q, &v);
                v.iter_mut().zip(q).for_each(|(v, q)| *v -= along * q);
            }
            let size = dot(&v, &v).sqrt();
            v.iter_mut().for_each(|v| *v /= size);
            out.push(v);
        }
        out
    }

    /// Takes what current sources put into each adrift group, which only the
    /// node shunts can sink, evenly off its nodes' currents; returns it.
    fn sink(&self, rhs: &mut [f64]) -> Vec<f64> {
        let sink = |nodes: &Vec<usize>| {
            let each = nodes.iter().map(|&l| rhs[l]).sum::<f64>() / nodes.len() as f64;
            nodes.iter().for_each(|&l| rhs[l] -= each);
            each
        };
        self.adrift.iter().map(sink).collect()
    }

    /// The unknowns `y` solved with the islands grounded, moved to the
    /// islands' own voltages; `ds` is the derivative there and `sunk` what
    /// each node shunt of an adrift group sinks.
    fn float(&self, y: &mut [f64], ds: &[f64], sunk: &[f64]) {
        for ((nodes, _), v) in self.islands.iter().zip(self.volts(&self.sums(ds))) {
            nodes.iter().for_each(|&l| y[l] -= v);
        }
        for (nodes, sunk) in self.adrift.iter().zip(sunk) {
            let mean = nodes.iter().map(|&l| y[l]).sum::<f64>() / nodes.len() as f64;
            nodes.iter().for_each(|&l| y[l] += sunk / crate::solve::static_part::NODE_RSHUNT_G - mean);
        }
    }
}

/// The most particular solutions kept per system.
const SINE_CACHE: usize = 4;

/// How the boundary moves over a step.
enum Drive {
    /// Constant or a straight line (every ramp's span covers the step).
    Line,
    /// One or more running sines, with or without straight ramps: the sine
    /// nodes as `(node, source, sign)` and the ramping nodes.
    Waves { sines: Vec<(usize, usize, f64)>, lines: Vec<usize> },
}

/// The shape and context half of qualification (the plan adds watches, IC
/// pins and holds): a linear partition holding a state, off every rail.
pub(super) fn qualifies(shape: &DynShape, ic_ctx: &IcStampCtx, n_states: usize) -> bool {
    #[cfg(test)]
    if LINEXP_OFF.with(|f| f.get()) || std::env::var_os("LINEXP_OFF").is_some() {
        return false;
    }
    let n = shape.capacitors.len() + shape.inductors.len() + 2 * shape.coupled.len();
    // CAPF1: a capacitor-only partition reading a running sine takes the
    // exact step too. The trapezoid held its voltage to W0 at four steps a
    // period, but its current, `(v_s - v_c) / R` behind a large `R`, moved
    // with where the host's frames cut the steps (board 93: 0.8 mV of `v_c`,
    // 14 W0 of current, at frames of one period).
    // EXACT-R2 round 1: and under a constant or ramping boundary as well. A
    // mode faster than the stepper's floor (`H_MIN`, 10 ns: a pin's 20 pF
    // behind its 50 ohm, a decoupling capacitor behind 10 ohm) was one
    // backward Euler step at that floor, 2.4e4 W0 of current at 5 tau on
    // `switch-2c-fast` (the closed-form gate); the exponential has no floor.
    n > 0
        && !shape.iterates()
        && shape.junctions.is_empty()
        && shape.kernels.is_none()
        && shape.thermistors.is_empty()
        && n == n_states
        && n <= modal::MAX_N
        && ic_ctx.cc.is_none()
        && ic_ctx.rail.is_none()
        && ic_ctx.exact.is_none()
        // EXACT-R2 round 2: a free IC supply alone no longer declines (it is
        // what makes such a partition `iterated`, the shape's own iterating
        // stamps declined above); `ic_pieces` admits its ICs one by one.
        && (!ic_ctx.iterated || ic_ctx.free_supply)
        && !ic_ctx.keep_lu
        && ic_ctx.bnd.ext.is_none()
        && ic_ctx.bnd.lin.is_none()
}

/// EXACT-R2 round 2: why an IC's stamp in the partition is not a fixed
/// piece over the step (the census's IC-pin and free-supply declines).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum IcDecline {
    /// A floating input's pull (`digital::floating::pull`): its target moves
    /// with time and the supply.
    Pull,
    /// An IC with its supply in the partition whose `R_out` is on the
    /// middle piece of `power::r_out_curve` (`vs / (4 io_max)`, the TTL
    /// current limit), held or sliding on its power edge, or driving
    /// through a stage other than a plain logic output or an MCU pull-up.
    FreeSupply,
}

/// An IC with its supply in the partition, whose branches are fixed only
/// while its supply difference stays on one constant piece of its `R_out`
/// curve and on one side of its power window: `(position in ics, vcc, gnd,
/// kinks, piece, powered)`, checked at the step's sample points.
type SupplyGuard = (usize, DynPin, DynPin, [f64; 2], usize, bool);

/// The IC branches the exact step stamps, each a fixed Thevenin piece over
/// the step, and the guards that keep them fixed.
pub(super) struct IcPieces {
    branches: Vec<Branch>,
    guards: Vec<SupplyGuard>,
}

fn piece_index(kinks: [f64; 2], vs: f64) -> usize {
    if vs <= kinks[0] {
        0
    } else if vs <= kinks[1] {
        1
    } else {
        2
    }
}

/// EXACT-R2 round 2 (EXACT1 DESIGN point 2b): the partition's IC and MCU
/// pins as fixed Thevenin pieces. Every branch `solve::ic_elements` stamps
/// is read once at the step start's local solution `x0`: a driver is a
/// conductance from its pin to its IC's `vcc` or `gnd` node, which is
/// linear in the partition's unknowns whatever the supply does as long as
/// the conductance holds. With a fixed supply it holds over the whole step
/// (a level change or driver commit is an event that ends the step). With
/// the supply in the partition (a USB board's 5V net) it holds while `vs`
/// stays on a constant piece of `r_out_curve` (an MCU pin's 50 ohm always;
/// a logic IC's 50 ohm floor or 1 kohm ceiling) and on one side of the
/// power window; the middle piece declines (round 5), and a kink crossed
/// inside the step declines it too until round 3's watches cut it there.
pub(super) fn ic_pieces(ic_ctx: &IcStampCtx, x0: &[f64]) -> Result<IcPieces, IcDecline> {
    let (mut branches, mut guards) = (Vec::new(), Vec::new());
    if ic_ctx.ics.is_empty() {
        return Ok(IcPieces { branches, guards });
    }
    let mine = |node: usize| matches!(ic_ctx.node_owner.get(&node), Some(&(p, _)) if p == ic_ctx.p_idx);
    let pin = |node: usize| match ic_ctx.node_owner.get(&node) {
        Some(&(p, l)) if p == ic_ctx.p_idx => DynPin { local: Some(l), node },
        _ => DynPin { local: None, node },
    };
    for (pos, (device, ic)) in ic_ctx.ics.iter().enumerate() {
        if ic.logic.iter().any(|p| p.open && p.floating_input && !p.open_high && mine(p.node)) {
            return Err(IcDecline::Pull);
        }
        if !(mine(ic.vcc.node) || mine(ic.gnd.node)) {
            continue;
        }
        let stages_fixed = ic_ctx.drivers.iter().filter(|d| d.device == *device).all(|d| matches!(d.stage, crate::drivers::DriverStage::Logic | crate::drivers::DriverStage::Pullup));
        let free_hold = matches!(ic_ctx.bnd.hold(*device).kind, digital::power::HoldKind::Free) && !ic_ctx.slides.get(*device).copied().unwrap_or(false);
        let (vcc, gnd) = (pin(ic.vcc.node), pin(ic.gnd.node));
        let (v_vcc, v_gnd) = (pin_voltage(&vcc, x0, &ic_ctx.bnd), pin_voltage(&gnd, x0, &ic_ctx.bnd));
        let vs = (v_vcc - v_gnd).max(0.0);
        let curve = digital::power::r_out_curve(ic);
        let piece = piece_index(curve.kinks, vs);
        if !stages_fixed || !free_hold || curve.pieces[piece].1 != 0.0 {
            return Err(IcDecline::FreeSupply);
        }
        guards.push((pos, vcc, gnd, curve.kinks, piece, digital::power::powered(ic, v_vcc, v_gnd)));
    }
    crate::solve::ic_elements(ic_ctx.now, ic_ctx.drivers, ic_ctx.ics, ic_ctx.node_owner, &ic_ctx.bnd, ic_ctx.p_idx, x0, |pa, pb, g, ieq| branches.push((*pa, *pb, g, ieq)));
    Ok(IcPieces { branches, guards })
}

fn ideal_slots(shape: &DynShape, size: usize) -> Vec<Option<usize>> {
    let mut next = size;
    shape
        .capacitors
        .iter()
        .map(|c| {
            (c.esr == 0.0).then(|| {
                next += 1;
                next - 1
            })
        })
        .collect()
}

fn winding_dcr(r: f64) -> f64 {
    if r.is_finite() { r.max(0.0) } else { 0.0 }
}

/// The network at an instant: `mat y = rhs` with the states `s` as their
/// companions' `h -> 0` limits. `inj` false leaves the sources' own
/// injections out (the homogeneous solves).
#[allow(clippy::too_many_arguments)]
#[allow(clippy::too_many_arguments)]
fn assemble(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic: &[Branch], bnd: &Bnd, size: usize, big: usize, ideal: &[Option<usize>], s: &[f64], inj: bool, mat: &mut [f64], rhs: &mut [f64]) {
    assemble_with(shape, Lin::Live(live_params), bnd, size, big, ideal, s, inj, mat, rhs);
    // EXACT-R2 round 2: the IC pieces (`ic_pieces`), in the key with the rest.
    ic.iter().for_each(|(pa, pb, g, i)| stamp_two_terminal(big, mat, rhs, pa, pb, *g, if inj { *i } else { 0.0 }, bnd));
}

/// A linear element's branch, `(pin_a, pin_b, g, injection)`, as
/// `solve::linear_elements` hands it.
type Branch = (DynPin, DynPin, f64, f64);

/// Where [`assemble_with`] reads the linear elements: walked from the live
/// parameters, or collected once for a step (LINEXP6: the Rosenbrock step
/// assembles eight to twelve times over one set of parameters, and each walk
/// allocated every device's stamp and looked its parameters up).
enum Lin<'a> {
    Live(&'a HashMap<usize, Vec<f64>>),
    Pre(&'a [Branch]),
}

fn branches(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>) -> Vec<Branch> {
    let mut out = Vec::new();
    crate::solve::linear_elements(shape, live_params, |pa, pb, g, i| out.push((*pa, *pb, g, i)));
    out
}

#[allow(clippy::too_many_arguments)]
fn assemble_with(shape: &DynShape, lin: Lin<'_>, bnd: &Bnd, size: usize, big: usize, ideal: &[Option<usize>], s: &[f64], inj: bool, mat: &mut [f64], rhs: &mut [f64]) {
    mat.iter_mut().for_each(|v| *v = 0.0);
    rhs.iter_mut().for_each(|v| *v = 0.0);
    for l in 0..shape.n {
        mat[l * big + l] += crate::solve::static_part::NODE_RSHUNT_G;
    }
    match lin {
        Lin::Live(live_params) => crate::solve::linear_elements(shape, live_params, |pa, pb, g, i| stamp_two_terminal(big, mat, rhs, pa, pb, g, if inj { i } else { 0.0 }, bnd)),
        Lin::Pre(list) => list.iter().for_each(|(pa, pb, g, i)| stamp_two_terminal(big, mat, rhs, pa, pb, *g, if inj { *i } else { 0.0 }, bnd)),
    }
    for (k, cap) in shape.capacitors.iter().enumerate() {
        let (pa, pb) = (&cap.pins[0], &cap.pins[1]);
        match ideal[k] {
            None => {
                let g = 1.0 / cap.esr;
                stamp_two_terminal(big, mat, rhs, pa, pb, g, -g * s[k], bnd);
            }
            Some(r) => {
                match bnd.local(pa) {
                    Some(la) => {
                        mat[la * big + r] += 1.0;
                        mat[r * big + la] += 1.0;
                    }
                    None => rhs[r] -= bnd.get(pa.node),
                }
                match bnd.local(pb) {
                    Some(lb) => {
                        mat[lb * big + r] -= 1.0;
                        mat[r * big + lb] -= 1.0;
                    }
                    None => rhs[r] += bnd.get(pb.node),
                }
                rhs[r] += s[k];
            }
        }
    }
    let nc = shape.capacitors.len();
    for (k, ind) in shape.inductors.iter().enumerate() {
        stamp_two_terminal(big, mat, rhs, &ind.pins[0], &ind.pins[1], 0.0, s[nc + k], bnd);
    }
    let nl = nc + shape.inductors.len();
    for (k, m) in shape.coupled.iter().enumerate() {
        stamp_two_terminal(big, mat, rhs, &m.pins[0], &m.pins[1], 0.0, s[nl + 2 * k], bnd);
        stamp_two_terminal(big, mat, rhs, &m.pins[2], &m.pins[3], 0.0, s[nl + 2 * k + 1], bnd);
    }
    let _ = size;
}

/// `ds / dt` from the solved unknowns `y` and the states `s`, and the step's
/// `i` slots (a capacitor's series current, a winding's terminal voltage).
fn derive(shape: &DynShape, bnd: &Bnd, size: usize, ideal: &[Option<usize>], y: &[f64], s: &[f64], ds: &mut [f64], iout: &mut [f64]) {
    let across = |pa: &DynPin, pb: &DynPin| pin_voltage(pa, &y[..size], bnd) - pin_voltage(pb, &y[..size], bnd);
    for (k, cap) in shape.capacitors.iter().enumerate() {
        let i = match ideal[k] {
            None => (across(&cap.pins[0], &cap.pins[1]) - s[k]) / cap.esr,
            Some(r) => y[r],
        };
        ds[k] = i / cap.c;
        iout[k] = i;
    }
    let nc = shape.capacitors.len();
    for (k, ind) in shape.inductors.iter().enumerate() {
        use crate::kinds::inductor_param::{DCR, L};
        let v = across(&ind.pins[0], &ind.pins[1]);
        ds[nc + k] = (v - winding_dcr(ind.params[DCR]) * s[nc + k]) / ind.params[L].max(1e-30);
        iout[nc + k] = v;
    }
    let nl = nc + shape.inductors.len();
    for (k, m) in shape.coupled.iter().enumerate() {
        use crate::kinds::coupled_param::{DCR1, DCR2, L1, L2};
        let slot = nl + 2 * k;
        let (v1, v2) = (across(&m.pins[0], &m.pins[1]), across(&m.pins[2], &m.pins[3]));
        let e1 = v1 - winding_dcr(m.params[DCR1]) * s[slot];
        let e2 = v2 - winding_dcr(m.params[DCR2]) * s[slot + 1];
        let (l1, l2, mm) = (m.params[L1].max(1e-12), m.params[L2].max(1e-12), passives::coupled_mutual(&m.params));
        let det = l1 * l2 - mm * mm;
        ds[slot] = (l2 * e1 - mm * e2) / det;
        ds[slot + 1] = (l1 * e2 - mm * e1) / det;
        iout[slot] = v1;
        iout[slot + 1] = v2;
    }
}

/// The size of the terms [`derive`] takes each winding's rate from at the
/// unknowns `y` and zero states: its pins' volts, which cancel where no
/// current can flow, through its inverse inductances.
fn reached(shape: &DynShape, bnd: &Bnd, y: &[f64]) -> Vec<f64> {
    use crate::kinds::{coupled_param, inductor_param};
    let pins = |a: &DynPin, b: &DynPin| pin_voltage(a, y, bnd).abs() + pin_voltage(b, y, bnd).abs();
    let mut out = vec![0.0; shape.capacitors.len()];
    out.extend(shape.inductors.iter().map(|l| pins(&l.pins[0], &l.pins[1]) / l.params[inductor_param::L].max(1e-30)));
    for m in &shape.coupled {
        let (v1, v2) = (pins(&m.pins[0], &m.pins[1]), pins(&m.pins[2], &m.pins[3]));
        let (l1, l2, mm) = (m.params[coupled_param::L1].max(1e-12), m.params[coupled_param::L2].max(1e-12), passives::coupled_mutual(&m.params).abs());
        let det = l1 * l2 - mm * mm;
        out.extend([(l2 * v1 + mm * v2) / det, (l1 * v2 + mm * v1) / det]);
    }
    out
}

/// The energy the states `s` hold, twice over: `C v^2` of each capacitor and
/// `i L i` of each winding and coupled pair.
fn energy(shape: &DynShape, s: &[f64]) -> f64 {
    use crate::kinds::{coupled_param, inductor_param};
    let (nc, nl) = (shape.capacitors.len(), shape.capacitors.len() + shape.inductors.len());
    let caps = shape.capacitors.iter().zip(s).map(|(c, v)| c.c * v * v).sum::<f64>();
    let coils = shape.inductors.iter().zip(&s[nc..]).map(|(l, i)| l.params[inductor_param::L] * i * i).sum::<f64>();
    let pairs = shape.coupled.iter().zip(s[nl..].chunks_exact(2)).map(|(m, i)| m.params[coupled_param::L1] * i[0] * i[0] + m.params[coupled_param::L2] * i[1] * i[1] + 2.0 * passives::coupled_mutual(&m.params) * i[0] * i[1]);
    caps + coils + pairs.sum::<f64>()
}

/// [`energy`]'s factor, for [`Cut::root`].
fn energy_root(shape: &DynShape) -> Vec<(f64, f64)> {
    use crate::kinds::{coupled_param, inductor_param};
    let caps = shape.capacitors.iter().map(|c| (c.c.sqrt(), 0.0));
    let coils = shape.inductors.iter().map(|l| (l.params[inductor_param::L].max(1e-30).sqrt(), 0.0));
    let pairs = shape.coupled.iter().flat_map(|m| {
        let (l1, l2, mm) = (m.params[coupled_param::L1].max(1e-12), m.params[coupled_param::L2].max(1e-12), passives::coupled_mutual(&m.params));
        [(l1.sqrt(), mm / l1.sqrt()), ((l2 - mm * mm / l1).sqrt(), 0.0)]
    });
    caps.chain(coils).chain(pairs).collect()
}

/// How far a mode's rate may be off, relative to the rate itself: a tenth of
/// W0's 1e-3 on the current or voltage it carries.
const RATE_TOL: f64 = 1e-4;
/// The slowest rate [`RATE_TOL`] is held to, per second: under it a mode
/// does not move in any run, and its rate's rounding has nothing to be
/// relative to.
const RATE_FLOOR: f64 = 1e-2;
/// The same for the error that rounding might have made, which
/// [`modes_hold`] estimates from above, beside the one it finds: of a loop
/// without resistance, whose rate is zero, 1e-3 per second.
const ROUND_FLOOR: f64 = 10.0;
/// What rounding alone may leave on the real part of a rate that is zero or
/// turns without loss, of the rate and per second (an e-fold in 11 days).
const GROWTH_TOL: f64 = 1e-12;
const GROWTH_FLOOR: f64 = 1e-6;

/// Whether every mode of `a = S D S^-1` keeps its own digits. The modal
/// kernel certifies the factorisation relative to `|a|`, its fastest rate. A
/// node that only windings tie down has the node shunt as its conductance
/// and so a rate near `1e12 / L`, 1e16 per second: rates of 1e2 to 1e4, the
/// ones a circuit is made of, can then be wrong by more than themselves and
/// still pass (a board with no source of gain grew at 2.7e4 per second). So
/// the modes are put back through `a`: `S^-1 a S - D` is each rate's own
/// error on its diagonal and the modes' false coupling off it, held to
/// [`RATE_TOL`] of the faster of the two rates, in units of stored energy
/// (volts and amps have no common scale; with a [`Cut`], `in_energy`, `a` is in
/// them already). And none may grow: the network is
/// resistances, and sources that only force. For the linear step alone; the
/// Rosenbrock step, which builds a system a step, has [`ALGEBRAIC_RATE`].
fn modes_hold(shape: &DynShape, md: &Modal, a: &[f64], in_energy: bool) -> bool {
    let n = md.n();
    let (s, sinv, d) = (md.s(), md.s_inv(), md.d());
    let pair = |i: usize, j: usize| j < n && (d[i * n + j] != 0.0 && d[j * n + i] != 0.0);
    let rate = |i: usize| -> f64 {
        let other = if pair(i, i + 1) { i + 1 } else if i > 0 && pair(i, i - 1) { i - 1 } else { i };
        let turn = if other == i { 0.0 } else { (d[i * n + other] * d[other * n + i]).abs() };
        (d[i * n + i] * d[i * n + i] + turn).sqrt()
    };
    let rates: Vec<f64> = (0..n).map(|i| rate(i).max(RATE_FLOOR)).collect();
    let size = |v: Vec<f64>| if in_energy { v.iter().map(|x| x * x).sum() } else { energy(shape, &v).max(0.0) };
    let size: Vec<f64> = (0..n).map(|j| size((0..n).map(|i| s[i * n + j]).collect()).sqrt()).collect();
    if (0..n).any(|i| d[i * n + i] > GROWTH_TOL * rates[i] + GROWTH_FLOOR) {
        return false;
    }
    // The rounding of `a` itself counts as an error of one eps, and of
    // `1 / (1 - k^2)` eps on a coupled pair's rows, which take the difference
    // of two volts through the inverse of a near-singular inductance matrix.
    let nl = shape.capacitors.len() + shape.inductors.len();
    let lost = |k: usize| k.checked_sub(nl).map_or(1.0, |c| 1.0 / (1.0 - shape.coupled[c / 2].params[crate::kinds::coupled_param::K].powi(2)));
    let mut off = vec![0.0; n * n];
    for j in 0..n {
        let (mut as_j, mut mag_j) = (vec![0.0; n], vec![0.0; n]);
        for i in 0..n {
            for k in 0..n {
                let v = a[i * n + k] * s[k * n + j];
                as_j[i] += v;
                mag_j[i] += v.abs() * lost(i);
            }
        }
        for i in 0..n {
            let (mut r, mut mag) = (-d[i * n + j], 0.0);
            for k in 0..n {
                r += sinv[i * n + k] * as_j[k];
                mag += sinv[i * n + k].abs() * mag_j[k];
            }
            let round = f64::EPSILON * mag * (rates[i].max(rates[j]) / ROUND_FLOOR).min(1.0);
            off[i * n + j] = (r.abs() + round) * size[i] / size[j];
        }
    }
    // Through a third mode `f` an error counts by `f`'s own coupling (its
    // merged block's, or another error) over its rate.
    let tied = |i: usize, j: usize| if i == j { 0.0 } else { d[i * n + j].abs() * size[i] / size[j] };
    let mut ahead = off.clone();
    for i in 0..n {
        for j in 0..n {
            ahead[i * n + j] += (0..n).map(|f| off[i * n + f] * (tied(f, j) + off[f * n + j]) / rates[f]).sum::<f64>();
        }
    }
    let mut worst = 0.0f64;
    for i in 0..n {
        for j in 0..n {
            let all = ahead[i * n + j] + (0..n).map(|f| tied(i, f) * ahead[f * n + j] / rates[f]).sum::<f64>();
            let share = all / rates[i].max(rates[j]);
            worst = if share.is_finite() { worst.max(share) } else { f64::INFINITY };
        }
    }
    worst <= RATE_TOL
}

impl ExactSys {
    /// The system and its modes, `modal` staying `None` where they fail.
    #[allow(clippy::too_many_arguments)]
    fn build(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic: Vec<Branch>, key: Vec<f64>, size: usize, big: usize, n: usize, ideal: &[Option<usize>], zero: &Bnd, linear: bool) -> ExactSys {
        let mut sys = ExactSys::network(shape, live_params, ic, key, size, big, n, ideal, zero, linear);
        if sys.lu.is_none() {
            return sys;
        }
        let mut eye = vec![0.0; n * n];
        (0..n).for_each(|k| eye[k * n + k] = 1.0);
        if let Some(md) = modal::decompose(&sys.a, &eye, n, n).ok().filter(|md| !linear || modes_hold(shape, md, &sys.a, sys.cut.is_some())) {
            sys.ws = Some(md.workspace());
            sys.modal = Some(md);
        }
        sys
    }

    /// The system without its modes, `lu` staying `None` where it fails.
    #[allow(clippy::too_many_arguments)]
    fn network(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic: Vec<Branch>, key: Vec<f64>, size: usize, big: usize, n: usize, ideal: &[Option<usize>], zero: &Bnd, linear: bool) -> ExactSys {
        let mut sys = ExactSys { key, size, big, n, lu: None, xs: vec![0.0; big * n], a: vec![0.0; n * n], modal: None, ws: None, sines: Vec::new(), betas: Vec::new(), ic, cut: None };
        let mut mat = sys.key.clone();
        if let Some((mut cut, ground)) = Cut::find(shape, live_params, &sys.ic, zero, n).filter(|_| linear) {
            if cut.tie(shape, size, big, n, ideal, zero).is_none() {
                return sys;
            }
            ground.iter().for_each(|&l| mat[l * big + l] += 1.0);
            sys.cut = Some(Box::new(cut));
        }
        let Ok(lu) = lu_factor(mat, big) else { return sys };
        let (mut mat, mut rhs) = (vec![0.0; big * big], vec![0.0; big]);
        let (mut e, mut ds, mut io) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
        for k in 0..n {
            e.iter_mut().for_each(|v| *v = 0.0);
            e[k] = 1.0;
            assemble(shape, live_params, &sys.ic, zero, size, big, ideal, &e, false, &mut mat, &mut rhs);
            if lu.solve(&mut rhs).is_err() {
                return sys;
            }
            derive(shape, zero, size, ideal, &rhs, &e, &mut ds, &mut io);
            if let Some(cut) = sys.cut.as_deref_mut() {
                (0..n).for_each(|r| cut.grounded[r * n + k] = ds[r]);
                cut.float(&mut rhs, &ds, &vec![0.0; cut.adrift.len()]);
            }
            for r in 0..big {
                sys.xs[r * n + k] = rhs[r];
            }
            for r in 0..n {
                sys.a[r * n + k] = ds[r];
            }
        }
        if let Some(cut) = sys.cut.as_deref() {
            // `a` on the lawful states, in units of energy. The rest, which no
            // step holds, decay from the network's own fastest (no entry
            // passes that), so that they cost no digits either, and along
            // directions at right angles, which keeps `a` symmetric, each at
            // its own rate, which keeps them from being one block.
            let state = |k: usize| {
                let mut e: Vec<f64> = (0..n).map(|i| f64::from(i == k)).collect();
                cut.from_energy(&mut e);
                e
            };
            for k in 0..n {
                let mut e = state(k);
                cut.lawful(&mut e);
                let mut col: Vec<f64> = cut.grounded.chunks_exact(n).map(|row| row.iter().zip(&e).map(|(a, v)| a * v).sum()).collect();
                cut.lawful(&mut col);
                cut.to_energy(&mut col);
                (0..n).for_each(|r| sys.a[r * n + k] = col[r]);
            }
            let fastest = sys.a.iter().fold(1.0f64, |w, v| w.max(v.abs()));
            for (j, q) in cut.unlawful().iter().enumerate() {
                let rate = fastest * (1 + j) as f64;
                (0..n * n).for_each(|x| sys.a[x] -= rate * q[x / n] * q[x % n]);
            }
        }
        if !sys.a.iter().chain(&sys.xs).all(|v| v.is_finite()) {
            return sys;
        }
        sys.lu = Some(lu);
        sys
    }

    /// The angular frequencies the system rings at, fastest first.
    pub(super) fn rings(&self) -> Vec<f64> {
        let mut rings = self.modal.as_ref().map_or_else(Vec::new, |md| md.frequencies());
        rings.sort_by(|a, b| b.total_cmp(a));
        rings
    }

    /// The unknowns at zero states and the forcing `b(t)` at `bnd`.
    fn instant(&self, shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, bnd: &Bnd, ideal: &[Option<usize>]) -> Option<(Vec<f64>, Vec<f64>)> {
        self.instant_rounded(shape, live_params, bnd, ideal).map(|(y, b, _)| (y, b))
    }

    /// [`ExactSys::instant`], and with a [`Cut`] a bound on the forcing's rounding.
    #[allow(clippy::type_complexity)]
    fn instant_rounded(&self, shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, bnd: &Bnd, ideal: &[Option<usize>]) -> Option<(Vec<f64>, Vec<f64>, Vec<f64>)> {
        let (mut mat, mut y) = (vec![0.0; self.big * self.big], vec![0.0; self.big]);
        let zeros = vec![0.0; self.n];
        assemble(shape, live_params, &self.ic, bnd, self.size, self.big, ideal, &zeros, true, &mut mat, &mut y);
        let sunk = self.cut.as_deref().map(|cut| cut.sink(&mut y)).unwrap_or_default();
        self.lu.as_ref()?.solve(&mut y).ok()?;
        let (mut b, mut io) = (vec![0.0; self.n], vec![0.0; self.n]);
        derive(shape, bnd, self.size, ideal, &y, &zeros, &mut b, &mut io);
        let mut round = vec![0.0; self.n];
        if let Some(cut) = self.cut.as_deref() {
            let mut terms = reached(shape, bnd, &y);
            cut.float(&mut y, &b, &sunk);
            for ((b, t), row) in b.iter_mut().zip(&mut terms).zip(cut.grounded.chunks_exact(self.n)) {
                row.iter().zip(&cut.forced).for_each(|(a, s)| (*b, *t) = (*b + a * s, *t + (a * s).abs()));
            }
            cut.lawful(&mut b);
            cut.to_energy(&mut b);
            round = cut.rounding(&terms);
            (0..self.n).for_each(|k| round[k] = cut.root[k].0 * round[k] + cut.root[k].1.abs() * round.get(k + 1).unwrap_or(&0.0));
        }
        b.iter().all(|v| v.is_finite()).then_some((y, b, round))
    }

    /// The modal states of `s`: itself, or with a [`Cut`] what is left of it
    /// on the lawful states beside the forced currents, in units of energy.
    fn modal_states(&self, s: &[f64]) -> Vec<f64> {
        let mut z = s.to_vec();
        if let Some(cut) = self.cut.as_deref() {
            cut.lawful(&mut z);
            cut.to_energy(&mut z);
        }
        z
    }

    /// The step's current sources, for a [`Cut`]'s islands: the windings
    /// carry their sum, shared out as the islands' volts would.
    fn force(&mut self, shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, zero: &Bnd, ideal: &[Option<usize>]) {
        let (n, big) = (self.n, self.big);
        let Some(mut cut) = self.cut.take() else { return };
        let (mut mat, mut inj) = (vec![0.0; big * big], vec![0.0; big]);
        assemble(shape, live_params, &self.ic, zero, self.size, big, ideal, &vec![0.0; n], true, &mut mat, &mut inj);
        cut.sink(&mut inj);
        let sums: Vec<f64> = cut.islands.iter().map(|(nodes, _)| nodes.iter().map(|&l| inj[l]).sum()).collect();
        let mut forced = vec![0.0; n];
        cut.push(&mut forced, &cut.volts(&sums), 1.0);
        cut.forced = forced;
        self.cut = Some(cut);
    }

    /// The step's result at modal states `s` ([`ExactSys::modal_states`]) from
    /// the instant's zero-state unknowns `y0`.
    fn result(&self, shape: &DynShape, bnd: &Bnd, ideal: &[Option<usize>], y0: &[f64], mut s: Vec<f64>) -> StepResult {
        let n = self.n;
        if let Some(cut) = self.cut.as_deref() {
            cut.from_energy(&mut s);
            // The modes keep the joints' laws only to their own digits.
            cut.lawful(&mut s);
            s.iter_mut().zip(&cut.forced).for_each(|(s, f)| *s += f);
        }
        let mut y = y0.to_vec();
        for (r, yr) in y.iter_mut().enumerate() {
            *yr += (0..n).map(|k| self.xs[r * n + k] * s[k]).sum::<f64>();
        }
        let (mut ds, mut i) = (vec![0.0; n], vec![0.0; n]);
        derive(shape, bnd, self.size, ideal, &y, &s, &mut ds, &mut i);
        y.truncate(self.size);
        StepResult { x: y, vc: s, i, lu: None, u: None, rail_q: None, stage: None, two: None, own: None, rail_gain: None, fine_end: None }
    }

    /// `(jwI - A) P = beta` as a real `2n` system, cached per `w` and `beta`.
    fn particular(&mut self, w: f64, beta: &[f64]) -> Option<(Vec<f64>, Vec<f64>)> {
        for (cw, cb, pr, pi) in &self.sines {
            if cw.to_bits() == w.to_bits() && cb.iter().zip(beta).all(|(a, b)| a.to_bits() == b.to_bits()) {
                return Some((pr.clone(), pi.clone()));
            }
        }
        let n = self.n;
        let m = 2 * n;
        let mut k = vec![0.0; m * m];
        for r in 0..n {
            for c in 0..n {
                k[r * m + c] = -self.a[r * n + c];
                k[(n + r) * m + n + c] = -self.a[r * n + c];
            }
            k[r * m + n + r] = -w;
            k[(n + r) * m + r] = w;
        }
        let mut rhs = vec![0.0; m];
        rhs[..n].copy_from_slice(beta);
        let sol = crate::lu::solve(k, m, rhs).ok()?;
        if !sol.iter().all(|v| v.is_finite()) {
            return None;
        }
        let (pr, pi) = (sol[..n].to_vec(), sol[n..].to_vec());
        if self.sines.len() >= SINE_CACHE {
            self.sines.clear();
        }
        self.sines.push((w, beta.to_vec(), pr.clone(), pi.clone()));
        Some((pr, pi))
    }

    /// `db / du` for boundary node `node`: the zero-state derivative at that
    /// node 1 V and every other boundary node 0, less all at 0. Cached.
    fn node_beta(&mut self, shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ideal: &[Option<usize>], n_values: usize, node: usize) -> Option<Vec<f64>> {
        if let Some((_, b)) = self.betas.iter().find(|(k, _)| *k == node) {
            return Some(b.clone());
        }
        let mut u = vec![0.0; n_values];
        let (_, b0) = self.instant(shape, live_params, &Bnd::new(&u), ideal)?;
        *u.get_mut(node)? = 1.0;
        let (_, b1) = self.instant(shape, live_params, &Bnd::new(&u), ideal)?;
        let beta: Vec<f64> = b1.iter().zip(&b0).map(|(e, s)| e - s).collect();
        self.betas.push((node, beta.clone()));
        Some(beta)
    }
}

/// Every boundary node a stamp of the partition reads.
pub(super) fn boundary_nodes(shape: &DynShape, bnd: &Bnd) -> Vec<usize> {
    let mut out: Vec<usize> = Vec::new();
    let mut add = |p: &DynPin| {
        if bnd.local(p).is_none() && !out.contains(&p.node) {
            out.push(p.node);
        }
    };
    shape.stamped.iter().for_each(|s| s.pins.iter().for_each(&mut add));
    shape.capacitors.iter().for_each(|c| c.pins.iter().for_each(&mut add));
    shape.inductors.iter().for_each(|l| l.pins.iter().for_each(&mut add));
    shape.coupled.iter().for_each(|m| m.pins.iter().for_each(&mut add));
    out
}

fn drive_over(shape: &DynShape, bnd: &Bnd, ramps: Option<&RampEval>, t0: f64, t1: f64) -> Option<Drive> {
    let Some(ramps) = ramps.filter(|r| r.any_ramping()) else { return Some(Drive::Line) };
    let (mut lines, mut sines) = (Vec::new(), Vec::new());
    for node in boundary_nodes(shape, bnd) {
        if !ramps.ramping.get(node).copied().unwrap_or(false) {
            continue;
        }
        if let Some((w, sign)) = ramps.sine_term(node) {
            sines.push((node, w, sign));
            continue;
        }
        match ramps.node_ramp_span(node) {
            Some((_, start, end)) if start <= t0 && t1 <= end + 4.0 * f64::EPSILON * end.abs() => lines.push(node),
            _ => return None,
        }
    }
    if sines.is_empty() {
        Some(Drive::Line)
    } else {
        Some(Drive::Waves { sines, lines })
    }
}

/// How far from `t0` the boundary's running ramps stay straight: the
/// earliest span end among the ramping boundary nodes (infinite when none
/// ramps), so the exact step ends at a ramp's corner rather than spanning it.
pub(super) fn ramp_reach(shape: &DynShape, bnd: &Bnd, ramps: Option<&RampEval>, t0: f64) -> f64 {
    let Some(ramps) = ramps.filter(|r| r.any_ramping()) else { return f64::INFINITY };
    boundary_nodes(shape, bnd)
        .into_iter()
        .filter_map(|node| ramps.node_ramp_span(node))
        .filter(|&(_, start, end)| start <= t0 && end > t0)
        .fold(f64::INFINITY, |r, (_, _, end)| r.min(end - t0))
}

/// The exact step over `[t0, t0 + h]` from the states `s0`, with its mid
/// point; `None` sends the plan to the trapezoid.
#[allow(clippy::too_many_arguments)]
#[allow(clippy::too_many_arguments)]
pub(super) fn attempt(cache: &mut Option<Box<ExactSys>>, shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic_ctx: &IcStampCtx, ic: IcPieces, n_values: usize, t0: f64, h: f64, s0: &[f64]) -> Option<(StepResult, StepResult)> {
    if !(h > 0.0) || !h.is_finite() {
        return None;
    }
    let IcPieces { branches, guards } = ic;
    let size = shape.n;
    let ideal = ideal_slots(shape, size);
    let big = size + ideal.iter().flatten().count();
    let n = s0.len();
    let zeros = vec![0.0; n_values];
    let zero = Bnd::new(&zeros);
    let (mut key, mut rhs) = (vec![0.0; big * big], vec![0.0; big]);
    assemble(shape, live_params, &branches, &zero, size, big, &ideal, &vec![0.0; n], false, &mut key, &mut rhs);
    let hit = cache.as_ref().is_some_and(|c| c.big == big && c.n == n && c.key.iter().zip(&key).all(|(a, b)| a.to_bits() == b.to_bits()));
    if hit {
        // Same conductances; a pull-free IC piece has no injection, but the
        // list is the step's own either way.
        cache.as_deref_mut()?.ic = branches;
    } else {
        *cache = Some(Box::new(ExactSys::build(shape, live_params, branches, key, size, big, n, &ideal, &zero, true)));
    }
    let sys = cache.as_deref_mut()?;
    sys.modal.as_ref()?;
    sys.force(shape, live_params, &zero, &ideal);
    let s0 = &sys.modal_states(s0)[..];
    let t1 = t0 + h;
    let tm = t0 + 0.5 * h;
    let at = |t: f64| ic_ctx.bnd.at_time(ic_ctx.ramps, t);
    let drive = drive_over(shape, &ic_ctx.bnd, ic_ctx.ramps, t0, t1)?;
    let (y0a, b0, r0) = sys.instant_rounded(shape, live_params, &at(t0), &ideal)?;
    let (y1, b1, r1) = sys.instant_rounded(shape, live_params, &at(t1), &ideal)?;
    let (ym, bm, rm) = sys.instant_rounded(shape, live_params, &at(tm), &ideal)?;
    let _ = y0a;
    // What the instants' own rounding excuses in the checks below.
    let slack: Vec<f64> = (0..n).map(|k| r0[k] + r1[k] + rm[k]).collect();
    let (mut s1, mut sm) = (vec![0.0; n], vec![0.0; n]);
    match drive {
        Drive::Line => {
            let du: Vec<f64> = b1.iter().zip(&b0).map(|(e, s)| (e - s) / h).collect();
            let (md, ws) = (sys.modal.as_ref()?, sys.ws.as_mut()?);
            md.at(s0, &b0, &du, h, ws, &mut s1).ok()?;
            md.at(s0, &b0, &du, 0.5 * h, ws, &mut sm).ok()?;
            // The line through the ends must hold at the mid point (the
            // boundary really is straight over the step).
            for k in 0..n {
                let lin = 0.5 * (b0[k] + b1[k]);
                if (bm[k] - lin).abs() > 1e-9 * (bm[k].abs() + b0[k].abs() + b1[k].abs()) + slack[k] + 1e-300 {
                    return None;
                }
            }
        }
        Drive::Waves { sines, lines } => {
            use crate::kinds::signal_gen_param::*;
            let ramps = ic_ctx.ramps?;
            // b(t) = b0 + du (t - t0) + sum_w beta_w (s_w(t) - s_w(t0)): the
            // ramps' slopes and each sine source's gain through `db / du`.
            let mut du = vec![0.0; n];
            for &node in &lines {
                let (slope, _) = ramps.node_ramp(node)?;
                let beta = sys.node_beta(shape, live_params, &ideal, n_values, node)?;
                du.iter_mut().zip(&beta).for_each(|(d, b)| *d += b * slope);
            }
            let mut waves: Vec<(usize, Vec<f64>)> = Vec::new();
            for &(node, w, sign) in &sines {
                let beta = sys.node_beta(shape, live_params, &ideal, n_values, node)?;
                let at_w = match waves.iter().position(|(v, _)| *v == w) {
                    Some(i) => i,
                    None => {
                        waves.push((w, vec![0.0; n]));
                        waves.len() - 1
                    }
                };
                waves[at_w].1.iter_mut().zip(&beta).for_each(|(g, b)| *g += sign * b);
            }
            let mut base = b0.clone();
            // Each sine: s(t) = off + amp sin(theta(t)), particular solution
            // y_p = amp (Re P sin theta + Im P cos theta), (jwI - A) P = beta.
            let mut parts: Vec<(f64, f64, f64, Vec<f64>, Vec<f64>)> = Vec::new();
            for (w, beta) in &waves {
                let src = &ramps.sources[*w];
                let crate::solve::live::Schedule::SignalGen(g) = &src.schedule else { return None };
                let p = &g.params;
                let (amp, off, f, phase) = (p[AMPLITUDE], p[OFFSET], p[FREQUENCY], p[PHASE_DEG] * std::f64::consts::PI / 180.0);
                if !(f > 0.0) || p[WAVEFORM] as u32 != SHAPE_SINE || t0 < p[DELAY] {
                    return None;
                }
                let om = 2.0 * std::f64::consts::PI * f;
                let v0 = src.value_at(t0);
                base.iter_mut().zip(beta).for_each(|(c, b)| *c += b * (off - v0));
                let (pr, pi) = sys.particular(om, beta)?;
                parts.push((amp, om, phase - om * p[DELAY], pr, pi));
            }
            // The decomposition must give the boundary's own b at both ends
            // and the mid point.
            for (t, bt) in [(tm, &bm), (t1, &b1)] {
                for k in 0..n {
                    let mut rec = b0[k] + du[k] * (t - t0);
                    for (w, beta) in &waves {
                        let src = &ramps.sources[*w];
                        rec += beta[k] * (src.value_at(t) - src.value_at(t0));
                    }
                    if (bt[k] - rec).abs() > 1e-9 * (bt[k].abs() + b0[k].abs() + rec.abs()) + slack[k] + 1e-300 {
                        return None;
                    }
                }
            }
            let yp = |t: f64| -> Vec<f64> {
                let mut y = vec![0.0; n];
                for (amp, om, ph, pr, pi) in &parts {
                    let th = om * t + ph;
                    y.iter_mut().enumerate().for_each(|(k, v)| *v += amp * (pr[k] * th.sin() + pi[k] * th.cos()));
                }
                y
            };
            let z0: Vec<f64> = s0.iter().zip(yp(t0)).map(|(s, p)| s - p).collect();
            let (md, ws) = (sys.modal.as_ref()?, sys.ws.as_mut()?);
            md.at(&z0, &base, &du, h, ws, &mut s1).ok()?;
            md.at(&z0, &base, &du, 0.5 * h, ws, &mut sm).ok()?;
            s1.iter_mut().zip(yp(t1)).for_each(|(s, p)| *s += p);
            sm.iter_mut().zip(yp(tm)).for_each(|(s, p)| *s += p);
        }
    }
    if !s1.iter().chain(&sm).all(|v| v.is_finite()) {
        return None;
    }
    let end = sys.result(shape, &at(t1), &ideal, &y1, s1);
    let mid = sys.result(shape, &at(tm), &ideal, &ym, sm);
    // EXACT-R2 round 2 (orchestrator review): an IC whose supply is in the
    // partition (`guards`) declines the step. Its piece and power verdict
    // hold only while the supply stays off every kink, and the supply over a
    // step of n modes can turn up to n times between samples (EXACT1 DESIGN
    // round 2: "until then the decline is the guard"); a sampled check is not
    // a proof, and a missed crossing would be a silent wrong answer. Round 3's
    // crossing search (Rolle recursion on `Modal::terms`) admits these.
    if !guards.is_empty() {
        return None;
    }
    #[cfg(test)]
    LINEXP_STEPS.with(|c| c.set(c.get() + 1));
    Some((end, mid))
}

/// Whether capacitors without resistance, the boundary one node, close a loop:
/// how a current divides among them is then no instant's to say.
fn ideal_loop(shape: &DynShape, bnd: &Bnd) -> bool {
    let mut at: Vec<usize> = (0..=shape.n).collect();
    shape.capacitors.iter().filter(|c| c.esr == 0.0).any(|c| {
        let [a, b] = [0, 1].map(|p| at[bnd.local(&c.pins[p]).unwrap_or(shape.n)]);
        at.iter_mut().filter(|x| **x == a).for_each(|x| *x = b);
        a == b
    })
}

/// The unknowns and the `i` slots of a linear partition with a [`Cut`] at the
/// instant of its seed, from the states `s` and the seed's own unknowns `x0`.
/// A seed is a step of 1 ps, over which a joint's windings take up what its
/// node shunt draws: picoamps, but through `L / 1 ps` volts (at 1 H, half the
/// joint's own). `None` leaves the seed: no such joint, an [`ideal_loop`], or
/// windings that carry what the joint cannot, whose jump is the next step's.
pub(super) fn joint_instant(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic_ctx: &IcStampCtx, x0: &[f64], s: &[f64]) -> Option<(Vec<f64>, Vec<f64>)> {
    if shape.inductors.is_empty() && shape.coupled.is_empty() || !qualifies(shape, ic_ctx, s.len()) {
        return None;
    }
    let IcPieces { branches, guards } = ic_pieces(ic_ctx, x0).ok()?;
    let zeros = vec![0.0; ic_ctx.bnd.values.len()];
    let (zero, size, n) = (Bnd::new(&zeros), shape.n, s.len());
    if !guards.is_empty() || ideal_loop(shape, &zero) || Cut::find(shape, live_params, &branches, &zero, n).is_none() {
        return None;
    }
    let ideal = ideal_slots(shape, size);
    let big = size + ideal.iter().flatten().count();
    let (mut key, mut rhs) = (vec![0.0; big * big], vec![0.0; big]);
    assemble(shape, live_params, &branches, &zero, size, big, &ideal, &vec![0.0; n], false, &mut key, &mut rhs);
    let mut sys = ExactSys::network(shape, live_params, branches, key, size, big, n, &ideal, &zero, true);
    sys.force(shape, live_params, &zero, &ideal);
    let (y0, _) = sys.instant(shape, live_params, &ic_ctx.bnd, &ideal)?;
    let at = sys.result(shape, &ic_ctx.bnd, &ideal, &y0, sys.modal_states(s));
    let most = s[shape.capacitors.len()..].iter().fold(0.0f64, |m, i| m.max(i.abs()));
    let held = at.vc.iter().zip(s).all(|(a, b)| (a - b).abs() <= 1e-9 + 1e-6 * most);
    (held && at.x.iter().chain(&at.i).all(|v| v.is_finite())).then_some((at.x, at.i))
}

/// CAPF2: `node`'s mean over `[t0, t1]` as the boundary moves it in an exact
/// step: held, a straight ramp (the step ends at a ramp's corner,
/// [`ramp_reach`]), or past its delay a running sine `c + b sin(theta)`,
/// whose mean is `c + b sin(theta_mid) sinc(w h / 2)` (the closed form, in
/// the form that keeps its digits at a short step).
pub(super) fn mean_value(bnd: &Bnd, ramps: Option<&RampEval>, node: usize, t0: f64, t1: f64) -> f64 {
    let v0 = bnd.at_time(ramps, t0).get(node);
    let Some(r) = ramps.filter(|r| r.ramping.get(node).copied().unwrap_or(false)) else { return v0 };
    if let Some((b, om, d, phi)) = r.sine_motion(node, t0) {
        let (th0, half) = (om * (t0 - d) + phi, 0.5 * om * (t1 - t0));
        let sinc = if half.abs() < 1e-4 { 1.0 - half * half / 6.0 } else { half.sin() / half };
        return v0 + b * ((th0 + half).sin() * sinc - th0.sin());
    }
    0.5 * (v0 + bnd.at_time(ramps, t1).get(node))
}

/// CAPF2: an exact step's mean over `[t0, t0 + h]`, from `s0` to the `s1` it
/// reached, for the charge: every current of the partition is affine in its
/// states and its boundary, so its integral over the step is `h` times its
/// value at the mean states under the mean boundary ([`mean_value`]). The
/// states' mean comes from the ODE itself, `A mean(s) = (s1 - s0) / h -
/// mean(b)`, so each capacitor's mean current is its `C (vc1 - vc0) / h` and
/// every other current is the closed form's integral, where the trapezoid
/// over the step's mid point and end (what the charge weighed before) was
/// not. `None` where `A` is singular or the system is not the step's (the
/// charge then weighs the step's points as before; the step is untouched).
#[allow(clippy::too_many_arguments)]
pub(super) fn mean(cache: &mut Option<Box<ExactSys>>, shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic_ctx: &IcStampCtx, n_values: usize, t0: f64, h: f64, s0: &[f64], s1: &[f64]) -> Option<StepResult> {
    let sys = cache.as_deref()?;
    let n = s0.len();
    if !(h > 0.0) || sys.n != n || s1.len() != n || sys.modal.is_none() {
        return None;
    }
    let ideal = ideal_slots(shape, shape.n);
    let mut vm = vec![0.0; n_values];
    for node in boundary_nodes(shape, &ic_ctx.bnd) {
        *vm.get_mut(node)? = mean_value(&ic_ctx.bnd, ic_ctx.ramps, node, t0, t0 + h);
    }
    let bm = Bnd::new(&vm);
    let (ym, b) = sys.instant(shape, live_params, &bm, &ideal)?;
    let (s0, s1) = (&sys.modal_states(s0)[..], sys.modal_states(s1));
    let rhs: Vec<f64> = (0..n).map(|k| (s1[k] - s0[k]) / h - b[k]).collect();
    // EXACT-R4 (ruling 53 R4 item 2): a rate whose `|l h|` is under
    // `PHI_SWITCH` (a loop of windings with no resistance, a floating
    // capacitor island: a zero or all but zero eigenvalue) is not divided
    // by; its mode's mean is the closed form's own integral. Only a real
    // rate is singular there: a pair's diagonal is its real part, all but
    // zero for a lossless LC, yet the pair is regular. The phi form needs
    // the modal split and a straight-line drive; any other step keeps
    // CAPF2's solve, as it had before (a sine-driven island included).
    let slow = sys.modal.as_ref().filter(|md| md.blocks().iter().any(|blk| blk.kind == modal::BlockKind::Real && (md.d()[blk.start * n + blk.start] * h).abs() < PHI_SWITCH));
    let line = match slow {
        Some(md) if matches!(drive_over(shape, &ic_ctx.bnd, ic_ctx.ramps, t0, t0 + h), Some(Drive::Line)) => Some(md),
        _ => None,
    };
    let sm = if let Some(md) = line {
        let at = |t: f64| ic_ctx.bnd.at_time(ic_ctx.ramps, t);
        let b0 = sys.instant(shape, live_params, &at(t0), &ideal)?.1;
        let b1 = sys.instant(shape, live_params, &at(t0 + h), &ideal)?.1;
        let du: Vec<f64> = b1.iter().zip(&b0).map(|(e, s)| (e - s) / h).collect();
        match modal_mean(md, s0, &b0, &du, &rhs, h) {
            Some(m) => m,
            None => crate::lu::solve(sys.a.clone(), n, rhs).ok()?,
        }
    } else {
        crate::lu::solve(sys.a.clone(), n, rhs).ok()?
    };
    sm.iter().all(|v| v.is_finite()).then(|| sys.result(shape, &bm, &ideal, &ym, sm))
}

/// EXACT-R4: below this `|l h|` a mode's mean is its closed form's integral
/// ([`modal_mean`]); above it, `(y1 - y0) / h` less the forcing's mean over
/// `l`, whose rounding (`eps |y| / |l h|`, 2.2e-10 of the state here) the
/// switch keeps far under W0. Steps with no such mode keep the solve they
/// had (CAPF2), bit for bit.
const PHI_SWITCH: f64 = 1e-6;

/// EXACT-R4: the states' mean over `[0, h]` in the modal coordinates of
/// `md` (`x = S y`, `y' = D y + S^-1 (b0 + du t)`), per block. A real rate
/// with `|z| = |l h| < PHI_SWITCH` integrates its closed form, `mean y =
/// phi_1(z) y0 + h phi_2(z) g0 + h^2 phi_3(z) g1` (`integral of t^k phi_k(l
/// t) dt = h^(k+1) phi_(k+1)(l h)`), finite at `l = 0`; every other block
/// solves `D_j mean y = S^-1 rhs` (`rhs = (s1 - s0) / h - mean b`, the
/// identity CAPF2 solved whole). `None` where a pair or merged block is
/// singular (its own solve fails), as CAPF2's whole solve was.
fn modal_mean(md: &modal::Modal, s0: &[f64], b0: &[f64], du: &[f64], rhs: &[f64], h: f64) -> Option<Vec<f64>> {
    let n = s0.len();
    let (s, sinv, d) = (md.s(), md.s_inv(), md.d());
    let map = |v: &[f64]| -> Vec<f64> { (0..n).map(|i| (0..n).map(|k| sinv[i * n + k] * v[k]).sum()).collect() };
    let (y0, g0, g1, r) = (map(s0), map(b0), map(du), map(rhs));
    let mut my = vec![0.0; n];
    for blk in md.blocks() {
        let j = blk.start;
        let k = blk.size;
        if blk.kind == modal::BlockKind::Real {
            let z = d[j * n + j] * h;
            if z.abs() < PHI_SWITCH {
                let [_, p1, p2] = modal::real_exp_phi(z);
                // phi_3 = 1/6 + z/24 + z^2/120 + ...: the next term is under
                // 1e-21 of it at |z| < 1e-6.
                let p3 = 1.0 / 6.0 + z * (1.0 / 24.0 + z / 120.0);
                my[j] = p1 * y0[j] + h * p2 * g0[j] + h * h * p3 * g1[j];
            } else {
                my[j] = r[j] / d[j * n + j];
            }
            continue;
        }
        let blk_d: Vec<f64> = (0..k * k).map(|e| d[(j + e / k) * n + j + e % k]).collect();
        let sol = crate::lu::solve(blk_d, k, r[j..j + k].to_vec()).ok()?;
        my[j..j + k].copy_from_slice(&sol);
    }
    Some((0..n).map(|i| (0..n).map(|k| s[i * n + k] * my[k]).sum()).collect())
}

/// LINEXP5: whether a partition holding a winding and a junction (or a
/// kernel) may take the exponential Rosenbrock-Euler step
/// ([`attempt_rosenbrock`]): as [`qualifies`], with the junctions and kernels
/// allowed, and no esr-0 capacitor (its MNA branch is not the device stamps'
/// layout).
pub(super) fn rosenbrock_qualifies(shape: &DynShape, ic_ctx: &IcStampCtx, n_states: usize) -> bool {
    #[cfg(test)]
    if ROSENBROCK_OFF.with(|f| f.get()) || std::env::var_os("ROSENBROCK_OFF").is_some() {
        return false;
    }
    let n = shape.capacitors.len() + shape.inductors.len() + 2 * shape.coupled.len();
    (!shape.inductors.is_empty() || !shape.coupled.is_empty())
        && shape.iterates()
        && shape.thermistors.is_empty()
        && shape.capacitors.iter().all(|c| c.esr > 0.0)
        && n == n_states
        && n <= modal::MAX_N
        && ic_ctx.cc.is_none()
        && ic_ctx.rail.is_none()
        && ic_ctx.exact.is_none()
        && !ic_ctx.free_supply
        && !ic_ctx.keep_lu
        && ic_ctx.bnd.ext.is_none()
        && ic_ctx.bnd.lin.is_none()
}

#[cfg(test)]
thread_local! {
    /// Test seam: no Rosenbrock step (fail-first runs).
    pub(super) static ROSENBROCK_OFF: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Test seam: Rosenbrock steps accepted.
    pub(super) static ROSENBROCK_STEPS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// The defect's share of W0 per step. P0MAG5 npn boards against the lx4
/// 0.5 us references (10 s ops): at W0 / 8 the motor read 2.28 W0 (L1, stop
/// 80) at 104422 Mops; at W0 / 32, 0.975 W0 at 133402 Mops (boost 0.043 W0
/// at 106645, relay 0.001 at 449).
const TOL_DIV: f64 = 32.0;
#[cfg(test)]
fn tol_div() -> f64 {
    std::env::var("ROSEN_TOLDIV").ok().and_then(|v| v.parse().ok()).unwrap_or(TOL_DIV)
}
#[cfg(not(test))]
fn tol_div() -> f64 {
    TOL_DIV
}


/// A winding whose own rate is this many times the step floor's is no state at
/// any step the engine takes, and the Rosenbrock step leaves its partition to
/// the pair. It is one behind a blocked junction (1e-12 S: 1e17 /s with 10 uH),
/// whose current only follows its node. The modal kernel's rounding on such a
/// rate (1e-16 of it, 10 /s) is as large as the slow modes beside it: a 10 uF
/// capacitor charging through 10 kohm next to one stopped at 7.5 V of 10.9 V.
/// And the node's voltage is the solve's rounding over 1e-12 S, which the
/// defect read as an error and held the steps to 10 to 40 ns. The pair solves
/// the winding as the algebraic equation it is. At this limit the rounding is
/// 1e-5 /s. A conducting junction's winding is far under it (2.5e9 /s with
/// 10 uH at 1 uA).
const ALGEBRAIC_RATE: f64 = 1e3;
/// But a ring this fast against the step floor (radians in 10 ns: periods
/// under 4 us) stays with the Rosenbrock step, which takes it exactly. The pair
/// follows it at the floor, where backward Euler damps it: 10 uH and 1 nF
/// (628 ns) kept 7 mA of 33 mA after ten periods. The slow modes beside such a
/// ring keep the rounding above. A step over its error bound goes to the pair
/// rather than being shortened: the bound reads the blocked node's rounding,
/// at any step, for as long as the coil is off and the ring long gone.
const FAST_RING: f64 = 0.015;

/// The junctions' and kernels' Newton companions at `x`.
fn stamp_devices(shape: &DynShape, size: usize, a: &mut [f64], b: &mut [f64], x: &[f64], bnd: &Bnd) {
    crate::solve::stamp_junctions(&shape.junctions, size, a, b, x, bnd);
    crate::solve::stamp_shape_kernels(shape, size, a, b, x, bnd);
}

/// A device stamp entry's regime: conducting above 1e-9 S.
fn regime(g: f64) -> bool {
    g.abs() > 1e-9
}

/// LINEXP5 (DESIGN.md option A): the exponential Rosenbrock-Euler step of a
/// partition holding a winding and a junction over `[t0, t0 + h]` from the
/// committed states `s0` and unknowns `y0`. The junctions and kernels are
/// linearised at `y0` (their Newton companions, boundary at `t0`) into the
/// winding network's `h -> 0` system, `s' = A0 s + b0(t)`, which the modal
/// kernel steps exactly; the end's unknowns are Newton's on the nonlinear
/// network at the end states (warm from the linear prediction, polished until
/// a solve moves nothing by 0.1 uV, as LINEXP4's loop), so the published
/// currents close KCL. The error is the end defect, `(h / 2) |F(s1) - A0 s1 -
/// b0(t1)|` per state against W0 / `TOL_DIV` (a winding current 1 nA + 1e-3 |i|, a
/// capacitor voltage 100 uV + 1e-3 |v|), returned as a ratio (at most 1 to
/// accept). `None` declines the step to the trapezoid pair: a moving
/// boundary, a system the modal kernel cannot certify, an end Newton that
/// does not converge, a winding too fast to be a state ([`ALGEBRAIC_RATE`],
/// unless [`FAST_RING`] keeps it and the step is within its bound), or a
/// device stamp entry that crossed 1e-9 S (a junction switching inside the
/// step: the trapezoid pair and its crossing search take the edge).
#[allow(clippy::too_many_arguments)]
pub(super) fn attempt_rosenbrock(
    cache: &mut Option<Box<ExactSys>>,
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    ic_ctx: &IcStampCtx,
    n_values: usize,
    t0: f64,
    h: f64,
    s0: &[f64],
    y0: &[f64],
    iters: &mut u64,
) -> Option<(StepResult, f64)> {
    if !(h > 0.0) || !h.is_finite() || ic_ctx.ramps.is_some_and(|r| r.any_ramping()) {
        return None;
    }
    let size = shape.n;
    let n = s0.len();
    if y0.len() < size {
        return None;
    }
    let ideal = vec![None; shape.capacitors.len()];
    let zeros = vec![0.0; n_values];
    let zero = Bnd::new(&zeros);
    let t1 = t0 + h;
    let (bnd0, bnd1) = (ic_ctx.bnd.at_time(ic_ctx.ramps, t0), ic_ctx.bnd.at_time(ic_ctx.ramps, t1));
    // The devices' companions at the step's start.
    let (mut aj, mut bj) = (vec![0.0; size * size], vec![0.0; size]);
    stamp_devices(shape, size, &mut aj, &mut bj, &y0[..size], &bnd0);
    let (mut key, mut rhs) = (vec![0.0; size * size], vec![0.0; size]);
    let lin = branches(shape, live_params);
    assemble_with(shape, Lin::Pre(&lin), &zero, size, size, &ideal, &vec![0.0; n], false, &mut key, &mut rhs);
    key.iter_mut().zip(&aj).for_each(|(k, a)| *k += a);
    let hit = cache.as_ref().is_some_and(|c| c.big == size && c.n == n && c.key.iter().zip(&key).all(|(a, b)| a.to_bits() == b.to_bits()));
    if !hit {
        *cache = Some(Box::new(ExactSys::build(shape, live_params, Vec::new(), key, size, size, n, &ideal, &zero, false)));
    }
    let sys = cache.as_deref_mut()?;
    sys.modal.as_ref()?;
    let algebraic = (shape.capacitors.len()..n).any(|k| sys.a[k * n + k].abs() * H_MIN > ALGEBRAIC_RATE);
    if algebraic && sys.rings().first().is_none_or(|w| w * H_MIN < FAST_RING) {
        return None;
    }
    // The unknowns at zero states and the forcing at `bnd`, the devices'
    // companions held at the start.
    let instant = |sys: &ExactSys, bnd: &Bnd| -> Option<(Vec<f64>, Vec<f64>)> {
        let (mut mat, mut y) = (vec![0.0; size * size], vec![0.0; size]);
        assemble_with(shape, Lin::Pre(&lin), bnd, size, size, &ideal, &vec![0.0; n], true, &mut mat, &mut y);
        y.iter_mut().zip(&bj).for_each(|(v, b)| *v += b);
        sys.lu.as_ref()?.solve(&mut y).ok()?;
        let (mut b, mut io) = (vec![0.0; n], vec![0.0; n]);
        derive(shape, bnd, size, &ideal, &y, &vec![0.0; n], &mut b, &mut io);
        b.iter().all(|v| v.is_finite()).then_some((y, b))
    };
    let (_, b0) = instant(sys, &bnd0)?;
    let (y1, b1) = instant(sys, &bnd1)?;
    let du: Vec<f64> = b1.iter().zip(&b0).map(|(e, s)| (e - s) / h).collect();
    let mut s1 = vec![0.0; n];
    {
        let (md, ws) = (sys.modal.as_ref()?, sys.ws.as_mut()?);
        md.at(s0, &b0, &du, h, ws, &mut s1).ok()?;
    }
    if !s1.iter().all(|v| v.is_finite()) {
        return None;
    }
    // The linear prediction at the end states.
    let mut y_lin = y1;
    for (r, yr) in y_lin.iter_mut().enumerate() {
        *yr += (0..n).map(|k| sys.xs[r * n + k] * s1[k]).sum::<f64>();
    }
    // The end: Newton on the nonlinear network at the end states, then
    // LINEXP4's polish, on until a solve moves nothing by 0.1 uV.
    let end_solve = |s: &[f64], guess: &[f64], polish: bool, iters: &mut u64| -> Option<Vec<f64>> {
        let mut stamp = |x: &[f64], a: &mut [f64], b: &mut [f64]| {
            assemble_with(shape, Lin::Pre(&lin), &bnd1, size, size, &ideal, s, true, a, b);
            stamp_devices(shape, size, a, b, x, &bnd1);
        };
        let solved = match &shape.kernels {
            Some(set) => newton::solve_limited_on(size, size, guess, false, false, None, &mut stamp, |new, old| set.limit(new, old, &bnd1)),
            None => newton::solve_keeping_factors_on(size, size, guess, false, false, None, &mut stamp),
        };
        let (mut r, _) = solved.ok()?;
        *iters += r.iterations as u64;
        if !r.converged {
            return None;
        }
        const POLISH_SETTLED: f64 = 1e-7;
        let more = if !polish { 0 } else if shape.kernels.is_some() { 64 } else { 4 };
        for _ in 0..more {
            let (next, _) = newton::solve_keeping_factors_on(size, size, &r.x, true, false, None, &mut stamp).ok()?;
            *iters += next.iterations as u64;
            let moved = next.x.iter().zip(&r.x).any(|(a, b)| (a - b).abs() > POLISH_SETTLED + 4.0 * f64::EPSILON * a.abs().max(b.abs()).max(1.0));
            r.x = next.x;
            if !moved {
                break;
            }
        }
        r.x.iter().all(|v| v.is_finite()).then_some(r.x)
    };
    let mut y_end = end_solve(&s1, &y_lin, false, iters)?;
    let (mut ds, mut ds_lin, mut i_end, mut io) = (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    derive(shape, &bnd1, size, &ideal, &y_end, &s1, &mut ds, &mut i_end);
    derive(shape, &bnd1, size, &ideal, &y_lin, &s1, &mut ds_lin, &mut io);
    let nc = shape.capacitors.len();
    let mut ratio = 0.0f64;
    for k in 0..n {
        let tol = (if k < nc { 100e-6 + 1e-3 * s1[k].abs() } else { 1e-9 + 1e-3 * s1[k].abs() }) / tol_div();
        ratio = ratio.max(0.5 * h * (ds[k] - ds_lin[k]).abs() / tol);
    }
    if !ratio.is_finite() || (algebraic && ratio > 1.0) {
        return None;
    }
    // EXPRB32's correction: `2 h phi3(h A0) d`, the defect `d` grown as
    // `(t / h)^2` over the step through the linear system (the forcing taken
    // in four straight pieces, 3 % off the square's integral, a correction to
    // a correction). It makes the step third order locally; the estimate above
    // stays the uncorrected step's, so the control is conservative. Without
    // it the freewheel's winding current fell 1.6 W0 behind by its knee.
    let d: Vec<f64> = ds.iter().zip(&ds_lin).map(|(a, b)| a - b).collect();
    let mut z = vec![0.0; n];
    {
        let (md, ws) = (sys.modal.as_ref()?, sys.ws.as_mut()?);
        const PIECES: usize = 4;
        let dt = h / PIECES as f64;
        let mut next = vec![0.0; n];
        for j in 0..PIECES {
            let (fa, fb) = ((j as f64 / PIECES as f64).powi(2), ((j + 1) as f64 / PIECES as f64).powi(2));
            let c0: Vec<f64> = d.iter().map(|v| v * fa).collect();
            let c1: Vec<f64> = d.iter().map(|v| v * (fb - fa) / dt).collect();
            md.at(&z, &c0, &c1, dt, ws, &mut next).ok()?;
            z.copy_from_slice(&next);
        }
    }
    s1.iter_mut().zip(&z).for_each(|(s, c)| *s += c);
    y_end = end_solve(&s1, &y_end, true, iters)?;
    derive(shape, &bnd1, size, &ideal, &y_end, &s1, &mut ds, &mut i_end);
    // A device that switched inside the step: the trapezoid pair takes it.
    let (mut aj1, mut bj1) = (vec![0.0; size * size], vec![0.0; size]);
    stamp_devices(shape, size, &mut aj1, &mut bj1, &y_end, &bnd1);
    if aj.iter().zip(&aj1).any(|(a, b)| regime(*a) != regime(*b)) {
        return None;
    }
    if !i_end.iter().all(|v| v.is_finite()) {
        return None;
    }
    let step = StepResult { x: y_end, vc: s1, i: i_end, lu: None, u: None, rail_q: None, stage: None, two: None, own: None, rail_gain: None, fine_end: None };
    Some((step, ratio))
}

// ---- EXACT-R3 (ruling 53 R3, EXACT1 DESIGN point 3): crossings on the closed form ----

/// The most terms (polynomial orders plus exponentials) the crossing search
/// takes; a watched partition with more declines the exact step.
pub(super) const CROSS_TERMS_MAX: usize = 16;

/// `f(t) = p0 + p1 t + p2 t^2 + sum_j w_j e^(l_j t)` at `t`, with the sum of
/// the terms' magnitudes (the rounding scale of the value).
pub(super) fn exp_eval(p: &[f64; 3], w: &[f64], l: &[f64], t: f64) -> (f64, f64) {
    let (a, b, c) = (p[0], p[1] * t, p[2] * t * t);
    let (mut v, mut s) = (a + b + c, a.abs() + b.abs() + c.abs());
    for (wj, lj) in w.iter().zip(l) {
        let e = wj * (lj * t).exp();
        v += e;
        s += e.abs();
    }
    (v, s)
}

/// The value within which `f` counts as touching zero, not on a side of it
/// (EXACT1 DESIGN point 3, "Rounding": 64 ulp of the terms' scale).
fn touch_band(scale: f64) -> f64 {
    64.0 * f64::EPSILON * scale + 1e-300
}

/// Narrows `[a, b]`, where `f - target` changes sign, by the Illinois
/// regula falsi (bisection whenever it stalls) until `done(lo, hi, f(hi))`
/// or the bracket is down to rounding; returns `(lo, hi)` with `lo` on the
/// side `f(a)` was on.
fn narrow(f: &dyn Fn(f64) -> f64, mut a: f64, mut b: f64, target: f64, done: &dyn Fn(f64, f64, f64) -> bool) -> (f64, f64) {
    let (mut fa, mut fb) = (f(a) - target, f(b) - target);
    let mut side = 0i8;
    for it in 0..200 {
        if done(a, b, fb + target) || (b - a).abs() <= 4.0 * f64::EPSILON * a.abs().max(b.abs()) {
            break;
        }
        let mut m = if it % 4 == 3 { 0.5 * (a + b) } else { b - fb * (b - a) / (fb - fa) };
        if !(m > a.min(b) && m < a.max(b)) {
            m = 0.5 * (a + b);
        }
        let fm = f(m) - target;
        if fm == 0.0 {
            return (m, m);
        }
        if (fm > 0.0) == (fb > 0.0) {
            b = m;
            fb = fm;
            if side == 1 {
                fa *= 0.5;
            }
            side = 1;
        } else {
            a = m;
            fa = fm;
            if side == -1 {
                fb *= 0.5;
            }
            side = -1;
        }
    }
    (a, b)
}

/// Every sign change of `f(t) = p0 + p1 t + p2 t^2 + sum_j w_j e^(l_j t)` on
/// `[0, h]` (real rates, any order), as brackets `(a, b, rising)` in time
/// order, each holding exactly one zero of `f` with `f(a)` and `f(b)` on its
/// two sides beyond the touching band. Complete by construction (EXACT1
/// DESIGN point 3, the Rolle recursion): the polynomial is differentiated
/// away and each exponential removed by `(e^(-l t) f)' = e^(-l t) (f' - l f)`,
/// down to a single term, which has no zero; unwinding, the zeros of level
/// `k + 1` cut `[0, h]` into pieces on which `e^(-l t) f_k` (or `f_k`, after a
/// plain derivative) is monotone, so each piece holds at most one zero of
/// `f_k` and its end signs decide it. `None` past [`CROSS_TERMS_MAX`] terms
/// or on a non-finite value.
pub(super) fn sign_changes(p: [f64; 3], w: &[f64], l: &[f64], h: f64) -> Option<Vec<(f64, f64, bool)>> {
    // Merge equal rates, drop zero weights and zero rates (into p0).
    let mut p = p;
    let (mut ws, mut ls): (Vec<f64>, Vec<f64>) = (Vec::new(), Vec::new());
    for (&wj, &lj) in w.iter().zip(l) {
        if !wj.is_finite() || !lj.is_finite() || !p.iter().all(|v| v.is_finite()) {
            return None;
        }
        if lj == 0.0 {
            p[0] += wj;
        } else if let Some(k) = ls.iter().position(|&x| x == lj) {
            ws[k] += wj;
        } else if wj != 0.0 {
            ws.push(wj);
            ls.push(lj);
        }
    }
    let poly_terms = |p: &[f64; 3]| p.iter().rposition(|&v| v != 0.0).map_or(0, |d| d + 1);
    if poly_terms(&p) + ws.len() > CROSS_TERMS_MAX {
        return None;
    }
    // The levels, f_0 = f first.
    let mut levels: Vec<([f64; 3], Vec<f64>, Vec<f64>)> = vec![(p, ws, ls)];
    loop {
        let (p, w, l) = levels.last().unwrap();
        if poly_terms(p) + w.iter().filter(|&&v| v != 0.0).count() <= 1 {
            break;
        }
        let next = if poly_terms(p) > 0 {
            ([p[1], 2.0 * p[2], 0.0], w.iter().zip(l).map(|(a, b)| a * b).collect(), l.clone())
        } else {
            let lk = *l.last().unwrap();
            let k = l.len() - 1;
            (p.map(|_| 0.0), w[..k].iter().zip(&l[..k]).map(|(a, b)| a * (b - lk)).collect(), l[..k].to_vec())
        };
        levels.push(next);
    }
    let mut cuts: Vec<f64> = Vec::new();
    let mut out = Vec::new();
    for (depth, (p, w, l)) in levels.iter().enumerate().rev() {
        let f = |t: f64| exp_eval(p, w, l, t).0;
        let mut ends = Vec::with_capacity(cuts.len() + 2);
        ends.push(0.0);
        ends.extend(cuts.iter().copied().filter(|&c| c > 0.0 && c < h));
        ends.push(h);
        let mut next = Vec::new();
        let mut prev: Option<(f64, f64)> = None;
        for &t in &ends {
            let (v, s) = exp_eval(p, w, l, t);
            if !v.is_finite() {
                return None;
            }
            let v = if v.abs() <= touch_band(s) { 0.0 } else { v };
            if let Some((a, va)) = prev {
                if va != 0.0 && v != 0.0 && (va > 0.0) != (v > 0.0) {
                    if depth == 0 {
                        out.push((a, t, v > 0.0));
                    } else {
                        let (lo, hi) = narrow(&f, a, t, 0.0, &|_, _, _| false);
                        next.push(0.5 * (lo + hi));
                    }
                }
            }
            // A touching end is passed over: the side before it carries on.
            if v != 0.0 || prev.is_none() {
                prev = Some((t, v));
            }
        }
        cuts = next;
    }
    Some(out)
}

/// The landing instant in a bracket from [`sign_changes`]: the first point
/// past the zero where `f` is beyond it by at most `tol` (the stepper's
/// `CROSS_TOLERANCE_V`, aimed at half of it), or the bracket's far end once
/// it is `t_floor` wide.
pub(super) fn landing(p: &[f64; 3], w: &[f64], l: &[f64], a: f64, b: f64, rising: bool, tol: f64, t_floor: f64) -> f64 {
    let f = |t: f64| exp_eval(p, w, l, t).0;
    let sign = if rising { 1.0 } else { -1.0 };
    let done = |lo: f64, hi: f64, fh: f64| (sign * fh > 0.0 && sign * fh <= tol) || hi - lo <= t_floor;
    let (_, hi) = narrow(&f, a, b, 0.5 * sign * tol, &done);
    // `hi` is on the far side of the aimed level, so past the zero.
    hi
}

/// EXACT-R3: node `local`'s voltage over the exact step `attempt` just took
/// from `s0` at `t0` over `h`, as `p0 + p1 tau + sum_j w_j e^(l_j tau)` in
/// `tau = t - t0` (`Modal::terms` on the node's row of the unknowns at unit
/// state, plus the zero-state unknowns' line). `None` unless the boundary is
/// a line over the step and every rate is real (a winding's pair or a merged
/// block declines: no per-step count bound, EXACT1 DESIGN point 3).
#[allow(clippy::too_many_arguments)]
pub(super) fn node_terms(cache: &mut Option<Box<ExactSys>>, shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic_ctx: &IcStampCtx, t0: f64, h: f64, s0: &[f64], local: usize) -> Option<([f64; 3], Vec<f64>, Vec<f64>)> {
    let sys = cache.as_deref_mut()?;
    let ideal = ideal_slots(shape, shape.n);
    let t1 = t0 + h;
    let at = |t: f64| ic_ctx.bnd.at_time(ic_ctx.ramps, t);
    if !matches!(drive_over(shape, &ic_ctx.bnd, ic_ctx.ramps, t0, t1)?, Drive::Line) {
        return None;
    }
    let (y0, b0) = sys.instant(shape, live_params, &at(t0), &ideal)?;
    let (y1, b1) = sys.instant(shape, live_params, &at(t1), &ideal)?;
    let n = sys.n;
    if local >= sys.size || s0.len() != n {
        return None;
    }
    let forced = sys.cut.as_deref().map_or(0.0, |cut| (0..n).map(|k| sys.xs[local * n + k] * cut.forced[k]).sum());
    let s0 = &sys.modal_states(s0)[..];
    let du: Vec<f64> = b1.iter().zip(&b0).map(|(e, s)| (e - s) / h).collect();
    let mut c: Vec<f64> = (0..n).map(|k| sys.xs[local * n + k]).collect();
    if let Some(cut) = sys.cut.as_deref() {
        // The states are `U^-1` of the modal ones, so `c` goes by `U^-T`.
        for (k, &(d, next)) in cut.root.iter().enumerate() {
            c[k] /= d;
            if next != 0.0 {
                c[k + 1] -= next * c[k];
            }
        }
    }
    let md = sys.modal.as_ref()?;
    let mut terms = md.terms_buffer();
    md.terms(&c, s0, &b0, &du, &mut terms).ok()?;
    let (mut w, mut l) = (Vec::with_capacity(terms.len), Vec::with_capacity(terms.len));
    for j in 0..terms.len {
        if terms.lambda[j].1 != 0.0 || terms.w[j].1 != 0.0 {
            return None;
        }
        w.push(terms.w[j].0);
        l.push(terms.lambda[j].0);
    }
    Some(([terms.c0 + y0[local] + forced, terms.q + (y1[local] - y0[local]) / h, 0.0], w, l))
}

#[cfg(test)]
mod cross_tests {
    use super::{exp_eval, landing, sign_changes};

    /// The brute-force reference: every sign change of `f` on a 1 ns grid
    /// over `[0, h]`, as the grid cell holding it.
    fn scan(p: &[f64; 3], w: &[f64], l: &[f64], h: f64) -> Vec<(f64, f64)> {
        let n = (h / 1e-9).round() as usize;
        let mut out = Vec::new();
        let mut prev = exp_eval(p, w, l, 0.0).0;
        for k in 1..=n {
            let t = (k as f64 * 1e-9).min(h);
            let v = exp_eval(p, w, l, t).0;
            if (prev > 0.0) != (v > 0.0) && prev != 0.0 && v != 0.0 {
                out.push((t - 1e-9, t));
            }
            if v != 0.0 {
                prev = v;
            }
        }
        out
    }

    /// EXACT-R3: the Rolle recursion finds every crossing the 1 ns scan
    /// finds, no more, each in the scan's own cell, on three closed forms:
    /// the RC-RC ladder's second node against a 74HC14's VT+ (2.7 V) and
    /// VT- (1.6 V) at 5 V (rising and falling back inside one 10 ms step),
    /// three rates under a ramp against a moving (parabolic) threshold, and a
    /// node that turns just short of its threshold (no crossing).
    #[test]
    fn the_rolle_search_finds_every_crossing_a_1ns_scan_finds() {
        // Ladder: C1 4.7 uF at 5 V, R1 300 ohm, C2 1 uF from 0 V, R2 1 kohm;
        // v2(t) = k (e^(l1 t) - e^(l2 t)), l the eigenvalues of
        // [[-1/(R1 C1), 1/(R1 C1)], [1/(R1 C2), -(1/R1 + 1/R2)/C2]].
        let (r1, r2, c1, c2): (f64, f64, f64, f64) = (300.0, 1000.0, 4.7e-6, 1e-6);
        let (a, b, c, d) = (-1.0 / (r1 * c1), 1.0 / (r1 * c1), 1.0 / (r1 * c2), -(1.0 / r1 + 1.0 / r2) / c2);
        let (tr, det) = (a + d, a * d - b * c);
        let disc = (tr * tr / 4.0 - det).sqrt();
        let (l1, l2) = (tr / 2.0 + disc, tr / 2.0 - disc);
        let k = 5.0 * c / (l1 - l2);
        let h = 1e-2;
        let mut cases: Vec<([f64; 3], Vec<f64>, Vec<f64>, usize)> = Vec::new();
        for th in [2.7, 1.6] {
            cases.push(([-th, 0.0, 0.0], vec![k, -k], vec![l1, l2], 2));
        }
        // Three rates, a ramp, a parabolic threshold: f = 0.4 + 30 t - 2e5 t^2
        // - 1.0 e^(-2e3 t) + 0.7 e^(-9e3 t) - 0.05 e^(-4e4 t) over 1 ms.
        cases.push(([0.4, 30.0, -2e5], vec![-1.0, 0.7, -0.05], vec![-2e3, -9e3, -4e4], usize::MAX));
        // The ladder's node against a level 1 mV above its peak: none.
        let peak = (0..200_000).map(|i| exp_eval(&[0.0; 3], &[k, -k], &[l1, l2], i as f64 * 5e-8).0).fold(f64::MIN, f64::max);
        cases.push(([-(peak + 1e-3), 0.0, 0.0], vec![k, -k], vec![l1, l2], 0));
        for (i, (p, w, l, want)) in cases.iter().enumerate() {
            let h = if i == 2 { 1e-3 } else { h };
            let oracle = scan(p, w, l, h);
            let found = sign_changes(*p, w, l, h).expect("searchable");
            if *want != usize::MAX {
                assert_eq!(oracle.len(), *want, "case {i}: the scan's own count");
            }
            assert!(!oracle.is_empty() || *want == 0, "case {i}: a case with crossings");
            assert_eq!(found.len(), oracle.len(), "case {i}: search {found:?} vs scan {oracle:?}");
            for ((lo, hi, up), (s0, s1)) in found.iter().zip(&oracle) {
                let t = landing(p, w, l, *lo, *hi, *up, 1e-9, 1e-11);
                let v = exp_eval(p, w, l, t).0;
                assert!(t >= *s0 - 1e-12 && t <= *s1 + 1e-12, "case {i}: landing {t} outside the scan's cell [{s0}, {s1}]");
                assert!(if *up { v > 0.0 && v <= 1e-9 } else { v < 0.0 && v >= -1e-9 }, "case {i}: landed {v} past the zero");
            }
            eprintln!("EXACTR3 scan case {i}: {} crossings, search and scan agree", found.len());
        }
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for ExactSys {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.key, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.size, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.big, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.n, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lu, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.xs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.modal, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ws, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sines, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.betas, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cut, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Cut {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.islands, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.adrift, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dead, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.root, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reach, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stiff, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.grounded, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.forced, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for IcDecline {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            IcDecline::Pull => 0,
            IcDecline::FreeSupply => 0,
        }
    }
}

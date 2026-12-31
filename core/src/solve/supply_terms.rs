//! Whether a bench supply can be proved to source without its whole KCL.
//!
//! `check_back_drive` declines a board whose circuit pushes more than
//! `BACK_DRIVE_SINK_A` into a bench supply. The sink it judges is the KCL of
//! the whole program on copies of every voltage and current, at every publish
//! between two host stops: a fifth of a bench supply SAP-1's running time,
//! on a supply that delivers a third of an amp.
//!
//! Every term of the supply's own row but a capacitor's and an injection's is
//! a current through a passive branch, so it leaves the supply unless the
//! branch's far node stands beyond the supply's node. With no far node beyond
//! it, those terms are all of one sign, exactly so in floating point too (a
//! rounded product of a rounded difference keeps its sign), and only the
//! capacitors and injections can push current in.
//!
//! The margin is not chosen. Rounded addition is monotone in each operand, so
//! the KCL's rounded sum is at least the rounded sum of the same terms with
//! every outgoing one put to zero: the sink it reads is at most what the
//! incoming terms alone sum to ([`IncomingSum::proves_sourcing`]). A supply
//! that this does not prove sourcing is judged by its KCL, as ever.

use crate::devices::led::LawForm;
use super::*;

#[cfg(test)]
thread_local! {
    /// The checks between host stops that summed the KCL.
    pub(crate) static FULL_CHECKS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// The most the sum of `LAZY_TERM_LIMIT` terms of one sign can differ,
/// relative, between two orders of adding them: each addition rounds by at
/// most half an epsilon, in either order.
const ORDER_SLACK: f64 = LAZY_TERM_LIMIT as f64 * f64::EPSILON;

/// The largest saturation current of a junction with a series resistance taken
/// as passive: its rounding at 0 V, 1e-16 of this, is nothing beside
/// `BACK_DRIVE_SINK_A`. An LED's own is 1e-10 A or less at room temperature.
const RESISTIVE_IS_MAX_A: f64 = 1.0;

/// A capacitor or an inductor on a supply's node, its published current
/// signed `+1` where it leaves the node.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Reactive {
    /// Across two fixed nodes: a closed form of time, by its index in
    /// `fixed_pair_capacitors`.
    FixedPair(u32, f64),
    /// A stepped partition's: its published current stands between steps.
    Published(u32, f64),
}

/// What the KCL row of one bench supply holds, found once a load.
#[derive(Debug, Clone, PartialEq)]
struct SupplyRow {
    device: usize,
    node: usize,
    /// `+1` where a sourcing supply holds its node above what it feeds, `-1`
    /// where below (a negative setpoint, or a supply wired by its other end).
    sign: f64,
    /// The far node of every branch on the supply's node, each once, without
    /// the datum.
    far: Vec<u32>,
    /// Those a closed-form partition owns, `(node, partition, local)`: their
    /// published values lag between two events, so they are read off their
    /// segments. In no other list.
    far_cf: Vec<(u32, u32, u32)>,
    reactive: Vec<Reactive>,
    /// Positions in `kcl_devices` of the devices here that can inject.
    injecting: Vec<u32>,
}

/// Every bench supply's row, or `None` for one whose row holds a term the
/// proof does not cover; for the driver table of `drivers` entries.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct SupplyRows {
    drivers: usize,
    rows: Vec<Option<SupplyRow>>,
}

/// The incoming terms of one row, summed.
struct IncomingSum(f64);

impl IncomingSum {
    fn add(&mut self, leaving: f64) {
        // A NaN term proves nothing.
        if !(leaving >= 0.0) {
            self.0 += if leaving.is_nan() { f64::INFINITY } else { -leaving };
        }
    }

    /// Whether the KCL cannot read more than `BACK_DRIVE_SINK_A` into the
    /// supply, whatever the outgoing terms are.
    fn proves_sourcing(&self) -> bool {
        self.0 * (1.0 + ORDER_SLACK) <= BACK_DRIVE_SINK_A
    }
}

impl PartitionedSolver {
    /// Whether every bench supply `judged` names is proved to source at
    /// `now`, reading what `fresh_supply_currents` would.
    pub(super) fn supplies_proved_sourcing(&mut self, now: f64, judged: impl Fn(usize) -> bool) -> bool {
        // A sliding chip's pins carry two states' currents, a rail capacitor
        // in a current limit carries its share of the limit's, and a fixed
        // thermistor's temperature is a trajectory each read advances.
        if self.holds_active > 0 || self.hub.as_ref().is_some_and(|h| h.state.cap_seg.is_some()) || !self.fixed_pair_thermistors.is_empty() {
            return false;
        }
        let drivers = self.driver_snapshot.len();
        if self.supply_rows.as_ref().is_none_or(|r| r.drivers != drivers) {
            self.supply_rows = Some(Rc::new(self.build_supply_rows()));
        }
        let rows = self.supply_rows.as_ref().expect("built above");
        (0..self.back_drive.len()).all(|k| !judged(self.back_drive[k].0) || rows.rows[k].as_ref().is_some_and(|r| self.row_proved_sourcing(r, now)))
    }

    fn row_proved_sourcing(&self, r: &SupplyRow, now: f64) -> bool {
        let u = r.sign * self.voltages[r.node];
        // The datum is a far node of every row (the node's own shunt).
        if !(u >= 0.0) {
            return false;
        }
        if !r.far.iter().all(|&n| r.sign * self.voltages[n as usize] <= u) {
            return false;
        }
        let at = |&(n, p, l): &(u32, u32, u32)| self.closed_form.published_at(p as usize, l as usize, now).unwrap_or(self.voltages[n as usize]);
        if !r.far_cf.iter().all(|c| r.sign * at(c) <= u) {
            return false;
        }
        let mut incoming = IncomingSum(0.0);
        for c in &r.reactive {
            let (i, s) = match *c {
                Reactive::FixedPair(k, s) => (self.fixed_pair_capacitors[k as usize].current_at(now), s),
                Reactive::Published(d, s) => (self.currents[d as usize], s),
            };
            incoming.add(r.sign * s * i);
        }
        for &k in &r.injecting {
            for &(a, b, _, inj) in &self.kcl_devices[k as usize].contributions {
                if inj != 0.0 {
                    // Its conductive part leaves; the injection flows `a -> b`.
                    if a == r.node {
                        incoming.add(r.sign * inj);
                    } else if b == r.node {
                        incoming.add(-r.sign * inj);
                    }
                }
            }
        }
        incoming.proves_sourcing()
    }

    fn build_supply_rows(&self) -> SupplyRows {
        SupplyRows { drivers: self.driver_snapshot.len(), rows: self.back_drive.iter().map(|&(d, dir)| self.build_supply_row(d, dir)).collect() }
    }

    fn build_supply_row(&self, device: usize, dir: f64) -> Option<SupplyRow> {
        let r = self.resolved.iter().find(|r| r.device_index == device)?;
        let node = r.child_node;
        // A source that hangs off the supply's node feeds its own node's
        // currents through this row.
        if self.resolved.iter().any(|o| o.parent_node == node) {
            return None;
        }
        if self.coupled_devices.iter().any(|(_, n)| n.contains(&node)) || self.kernels.device_terminals().iter().any(|(_, n)| n.contains(&node)) {
            return None;
        }
        let mut far = Vec::new();
        let mut injecting = Vec::new();
        for (k, kd) in self.kcl_devices.iter().enumerate() {
            // Every node of the device: a live one's branches change with its
            // params.
            if kd.nodes.contains(&node) {
                far.extend_from_slice(&kd.nodes);
                if matches!(kd.kind, kinds::CURRENT_SOURCE | kinds::SIGNAL_GEN) {
                    // Shorted on the node, it enters the KCL's sum and leaves
                    // it again, to a rounding.
                    if kd.nodes.iter().all(|&n| n == node) {
                        return None;
                    }
                    injecting.push(k as u32);
                }
            }
        }
        for j in &self.junctions {
            if j.anode == node || j.cathode == node {
                // A breakdown law is not passive: its reverse knee carries
                // `-Iz e^(-Vz / Vt)` at 0 V, over the threshold at a low Vz.
                // Nor is a saturation current below 0, from a negative rated
                // current: it conducts from cathode to anode.
                // Behind a series resistance 0 V reads 0 A to a few roundings
                // of `Is`, so an absurd one is left to the KCL.
                let passive = match j.law.form {
                    LawForm::Shockley => j.law.is >= 0.0,
                    LawForm::Resistive(_) => (0.0..=RESISTIVE_IS_MAX_A).contains(&j.law.is),
                    LawForm::Breakdown(_) | LawForm::Symmetric(_) => false,
                };
                if !passive {
                    return None;
                }
                far.extend([j.anode, j.cathode]);
            }
        }
        for (pos, (_, ic)) in self.ics.iter().enumerate() {
            // A floating pin's pull ends at a level of its own, not a node.
            if ic.logic.iter().any(|p| p.open && p.node == node) {
                return None;
            }
            let supplies = [ic.vcc.node, ic.gnd.node];
            for &id in &self.ic_driver_ids[pos] {
                let d = &self.driver_snapshot[id as usize];
                if supplies.contains(&node) || d.node == node || d.lo_node == node {
                    far.extend(supplies);
                    far.extend([d.node, d.lo_node]);
                }
            }
        }
        let mut reactive = Vec::new();
        for &(d, a, b) in &self.cap_devices {
            if a != node && b != node {
                continue;
            }
            let s = if a == node { 1.0 } else { -1.0 };
            if let Some(k) = self.fixed_pair_capacitors.iter().position(|c| c.device_index == d) {
                // On a cell's rail it follows the rail (`cell_cap_rate`).
                if self.hub.as_ref().is_some_and(|h| h.device != device && h.caps.iter().any(|&(c, _)| c as usize == k)) {
                    return None;
                }
                reactive.push(Reactive::FixedPair(k as u32, s));
            } else if self.fixed_pair_inductors.iter().any(|l| l.device_index == d) {
                return None;
            } else {
                // A closed form's capacitor current moves between two events
                // with its nodes. Asked of the closed-form solver, not of the
                // partition's kind: one that steps now may be a closed form
                // at the next check (`cc_switch`).
                if self.closed_form.owner_of(if a == node { b } else { a }).is_some() {
                    return None;
                }
                reactive.push(Reactive::Published(d as u32, s));
            }
        }
        if reactive.len() + injecting.len() > LAZY_TERM_LIMIT {
            return None;
        }
        far.sort_unstable();
        far.dedup();
        far.retain(|&n| n != 0 && n != node);
        let far_cf: Vec<_> = far.iter().filter_map(|&n| self.closed_form.owner_of(n).map(|(p, l)| (n as u32, p as u32, l as u32))).collect();
        let far = far.into_iter().filter(|&n| self.closed_form.owner_of(n).is_none()).map(|n| n as u32).collect();
        Some(SupplyRow { device, node, sign: if r.parent_is_pos { -dir } else { dir }, far, far_cf, reactive, injecting })
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Reactive {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Reactive::FixedPair(f0, f1) => crate::snapshot::HeapBytes::heap_bytes(f0, w) + crate::snapshot::HeapBytes::heap_bytes(f1, w),
            Reactive::Published(f0, f1) => crate::snapshot::HeapBytes::heap_bytes(f0, w) + crate::snapshot::HeapBytes::heap_bytes(f1, w),
        }
    }
}

impl crate::snapshot::HeapBytes for SupplyRow {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sign, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.far, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.far_cf, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reactive, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.injecting, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for SupplyRows {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.drivers, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rows, w); }
        n
    }
}

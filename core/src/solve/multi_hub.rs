//! W3-H H1 (D-K 2.2 (b)): hub rails in separate components, each solved alone
//! by today's one-hub [`PartitionedSolver`]. `partition::hub_sections` splits
//! the program; each section's solver is built from a sub-program with the
//! program's own node and device numbering, every other section's device an
//! inert placeholder (a resistor from node 0 to node 0), so device, driver and
//! node ids pass through unmapped. Only partition ids move (each section's are
//! offset by its base) and a rail event's version, which carries its section
//! in the top byte. A single-hub board never builds one of these
//! (`Engine::load_program`), so its path is unchanged bit for bit.
//!
//! Voltages are merged after every call that can move them, node by node from
//! the owning section; currents and channels at `prepare_readout`, device by
//! device (a channel slot has one writer, so the other sections hold 0 there).
//! W3-H2 closed H1's composite gaps: a carry is split by device owner, a
//! charge spanning sections is armed on each owner and merged in armed order,
//! records merge by latch time then device, and stat 3 counts each node once.

use std::cell::Cell;
use std::rc::Rc;

use super::*;

const SECTION_SHIFT: u32 = 56;
const VERSION_MASK: u64 = (1 << SECTION_SHIFT) - 1;

#[derive(Clone)]
pub(crate) struct MultiHubSolver {
    parts: Vec<PartitionedSolver>,
    /// Section `s`'s partitions are `base[s]..base[s + 1]`.
    base: Vec<u32>,
    device_section: Rc<[u32]>,
    node_section: Rc<[u32]>,
    voltages: Vec<f64>,
    currents: Vec<f64>,
    channels: Vec<f64>,
    holds: Vec<digital::power::PowerHold>,
    /// The section whose rail event `rail_current` last answered for: the
    /// kernel asks it right before `rail_event`, which names none.
    rail_section: Cell<usize>,
    /// The armed charge's devices, in armed order: each one's section.
    charge_armed: Vec<u32>,
    /// The bucket boundaries scheduled and not yet run, `(time bits,
    /// section)`: the kernel holds one `Bucket` event per time, and runs it
    /// on the sections that asked.
    buckets: Vec<(u64, u32)>,
}

/// The sub-program section `s` solves: the program with every device of
/// another section replaced by a resistor from node 0 to node 0, which joins
/// nothing, stamps nothing and carries no current.
fn section_program(program: &Program, sections: &partition::HubSections, s: u32) -> Program {
    let devices = program
        .devices
        .iter()
        .zip(sections.device_section.iter())
        .map(|(d, &owner)| {
            if owner == s {
                d.clone()
            } else {
                let pin = crate::program::PinRecord { node: 0, flags: 0, open_hash: 0, dead_hash: 0 };
                crate::program::Device { kind: kinds::RESISTOR, component_index: d.component_index, pins: vec![pin, pin], params: vec![1.0], blob: Vec::new() }
            }
        })
        .collect();
    Program { node_count: program.node_count, options: program.options, digital_slot_count: program.digital_slot_count, channel_slot_count: program.channel_slot_count, devices, carry: Vec::new() }
}

impl MultiHubSolver {
    pub(crate) fn build(program: &Program, sections: partition::HubSections) -> Result<Self, BoError> {
        // W2c: each section seeds the records of its own devices.
        let records = crate::carry::records(&program.carry).map_err(BoError::malformed)?;
        let mut parts = Vec::with_capacity(sections.count);
        let mut base = vec![0u32];
        for s in 0..sections.count as u32 {
            let mut solver = PartitionedSolver::build(&section_program(program, &sections, s))?;
            let (mut block, mut at) = (Vec::new(), 0);
            for r in &records {
                let len = crate::carry::HEADER + r.values.len();
                if sections.device_section.get(r.device) == Some(&s) {
                    block.extend_from_slice(&program.carry[at..at + len]);
                }
                at += len;
            }
            if !block.is_empty() {
                solver.seed_carry(&block).map_err(BoError::malformed)?;
            }
            base.push(base[s as usize] + solver.partition_count() as u32);
            parts.push(solver);
        }
        let mut m = MultiHubSolver {
            voltages: vec![0.0; program.node_count],
            currents: parts[0].currents.clone(),
            channels: parts[0].channels.clone(),
            parts,
            base,
            device_section: sections.device_section.into(),
            node_section: sections.node_section.into(),
            holds: Vec::new(),
            rail_section: Cell::new(0),
            charge_armed: Vec::new(),
            buckets: Vec::new(),
        };
        m.merge_voltages();
        Ok(m)
    }

    pub(crate) fn partition_count(&self) -> usize {
        *self.base.last().unwrap() as usize
    }

    pub(crate) fn static_solve_count(&self) -> usize {
        self.parts.iter().map(|p| p.static_solve_count()).sum()
    }

    pub(crate) fn largest_partition(&self) -> usize {
        self.parts.iter().map(|p| p.largest_partition()).max().unwrap_or(0)
    }

    /// Contract stat 3, each node from its owning section (node 0 and the
    /// nodes no device touches from section 0): node 0 counts once.
    pub(crate) fn fixed_count(&self) -> usize {
        (0..self.voltages.len())
            .filter(|&n| {
                let s = self.node_section[n];
                let p = &self.parts[if s == u32::MAX { 0 } else { s as usize }];
                p.local_index.get(n).is_some_and(|x| x.is_none()) && p.hub.as_ref().map(|h| h.node) != Some(n)
            })
            .count()
    }

    pub(crate) fn multi_capacitor_linear_partitions(&self) -> f64 {
        self.parts.iter().map(|p| p.multi_capacitor_linear_partitions()).sum()
    }

    fn device_owner(&self, device: usize) -> usize {
        self.device_section.get(device).map_or(0, |&s| s as usize)
    }

    fn local(&self, p: PartitionId) -> (usize, PartitionId) {
        let s = self.base.partition_point(|&b| b <= p.0) - 1;
        (s, PartitionId(p.0 - self.base[s]))
    }

    fn lift(&self, s: usize, ids: Vec<PartitionId>) -> Vec<PartitionId> {
        let b = self.base[s];
        ids.into_iter().map(|p| PartitionId(p.0 + b)).collect()
    }

    /// After every call that can move a section: its voltages, its power
    /// holds, and its currents and channels where its readout pass is not
    /// owed (the rest at `prepare_readout`).
    fn merge_voltages(&mut self) {
        for (n, v) in self.voltages.iter_mut().enumerate() {
            let s = self.node_section[n];
            *v = if s == u32::MAX { 0.0 } else { self.parts[s as usize].voltages[n] };
        }
        self.merge_holds();
        if self.parts.iter().all(|p| !p.derived_dirty) {
            self.merge_readout();
        }
    }

    fn merge_readout(&mut self) {
        let len = self.parts[0].currents.len();
        self.currents.resize(len, 0.0);
        for d in 0..len {
            let s = if d < self.device_section.len() { self.device_section[d] as usize } else { 0 };
            self.currents[d] = self.parts[s].currents.get(d).copied().unwrap_or(0.0);
        }
        self.channels.clear();
        self.channels.resize(self.parts[0].channels.len(), 0.0);
        for p in &self.parts {
            for (c, x) in self.channels.iter_mut().zip(p.channels.iter()) {
                *c += x;
            }
        }
    }

    /// `triples` split by the section owning each device, in order.
    fn split(&self, triples: &[(usize, usize, f64)]) -> Vec<Vec<(usize, usize, f64)>> {
        let mut out = vec![Vec::new(); self.parts.len()];
        for &t in triples {
            out[self.device_owner(t.0)].push(t);
        }
        out
    }

    /// Runs `f` on every section, lifting and concatenating what it returns.
    fn each<R>(&mut self, mut f: impl FnMut(&mut PartitionedSolver) -> Result<(Vec<PartitionId>, Vec<DeviceId>), R>) -> Result<(Vec<PartitionId>, Vec<DeviceId>), R> {
        let (mut parts, mut readers) = (Vec::new(), Vec::new());
        for s in 0..self.parts.len() {
            let (p, r) = f(&mut self.parts[s])?;
            parts.extend(self.lift(s, p));
            readers.extend(r);
        }
        self.merge_voltages();
        Ok((parts, readers))
    }

    fn sum<const N: usize>(&self, f: impl Fn(&PartitionedSolver) -> [f64; N]) -> [f64; N] {
        let mut out = [0.0; N];
        for p in &self.parts {
            for (o, x) in out.iter_mut().zip(f(p)) {
                *o += x;
            }
        }
        out
    }
}

impl PartitionSolver for MultiHubSolver {
    fn resolve_dirty(&mut self, dirty: &[PartitionId], now: f64, drivers: &[Driver]) -> Result<Vec<DeviceId>, String> {
        let mut out = Vec::new();
        self.resolve_dirty_into(dirty, now, drivers, &mut out)?;
        Ok(out)
    }

    fn resolve_dirty_into(&mut self, dirty: &[PartitionId], now: f64, drivers: &[Driver], out: &mut Vec<DeviceId>) -> Result<(), String> {
        let mut by = vec![Vec::new(); self.parts.len()];
        for &p in dirty {
            let (s, l) = self.local(p);
            by[s].push(l);
        }
        for (s, ids) in by.iter().enumerate().filter(|(_, ids)| !ids.is_empty()) {
            self.parts[s].resolve_dirty_into(ids, now, drivers, out)?;
        }
        self.merge_voltages();
        Ok(())
    }

    fn voltages(&self) -> &[f64] {
        &self.voltages
    }

    fn currents(&self) -> &[f64] {
        &self.currents
    }

    fn channels(&self) -> &[f64] {
        &self.channels
    }

    fn prepare_readout(&mut self) {
        for p in &mut self.parts {
            p.prepare_readout();
        }
        self.merge_readout();
    }

    fn snapshot(&self) -> (Vec<f64>, Vec<f64>) {
        (self.voltages.clone(), self.currents.clone())
    }

    fn restore(&mut self, snapshot: (Vec<f64>, Vec<f64>)) {
        for p in &mut self.parts {
            p.restore(snapshot.clone());
        }
        (self.voltages, self.currents) = snapshot;
    }

    fn set_no_solution_cache(&mut self, off: bool) {
        self.parts.iter_mut().for_each(|p| p.set_no_solution_cache(off));
    }

    fn cache_hits(&self) -> f64 {
        self.parts.iter().map(|p| p.cache_hits()).sum()
    }

    fn closed_form_segments(&self) -> f64 {
        self.parts.iter().map(|p| p.closed_form_segments()).sum()
    }

    fn crossings(&self) -> f64 {
        self.parts.iter().map(|p| p.crossings()).sum()
    }

    fn stepped_steps(&self) -> f64 {
        self.parts.iter().map(|p| p.stepped_steps()).sum()
    }

    fn trap_fallbacks(&self) -> f64 {
        self.parts.iter().map(|p| p.trap_fallbacks()).sum()
    }

    fn charge_kcl_approximate(&self) -> f64 {
        self.parts.iter().map(|p| p.charge_kcl_approximate()).sum()
    }

    fn newton_iterations(&self) -> f64 {
        self.parts.iter().map(|p| p.newton_iterations()).sum()
    }

    fn validate_params(&self, triples: &[(usize, usize, f64)]) -> Result<(), String> {
        for (s, t) in self.split(triples).iter().enumerate().filter(|(_, t)| !t.is_empty()) {
            self.parts[s].validate_params(t)?;
        }
        Ok(())
    }

    fn apply_params(&mut self, triples: &[(usize, usize, f64)]) -> Vec<PartitionId> {
        let mut out = Vec::new();
        for (s, t) in self.split(triples).into_iter().enumerate().filter(|(_, t)| !t.is_empty()) {
            let ids = self.parts[s].apply_params(&t);
            out.extend(self.lift(s, ids));
        }
        self.merge_voltages();
        out
    }

    fn param_value(&self, device_index: usize, param_index: usize) -> Option<f64> {
        self.parts[self.device_owner(device_index)].param_value(device_index, param_index)
    }

    fn apply_source_params(&mut self, triples: &[(usize, usize, f64)], now: f64) -> Result<(Vec<PartitionId>, Vec<DeviceId>), String> {
        let split = self.split(triples);
        let mut k = 0;
        self.each(|p| {
            let t = &split[k];
            k += 1;
            if t.is_empty() { Ok((Vec::new(), Vec::new())) } else { p.apply_source_params(t, now) }
        })
    }

    fn arm_observer(&mut self, observer: Option<crate::observe::Observer>) {
        for p in &mut self.parts {
            p.arm_observer(observer.clone());
        }
    }

    fn observe(&mut self, t: f64, inclusive: bool, now: f64) {
        self.parts.iter_mut().for_each(|p| p.observe(t, inclusive, now));
    }

    /// Every section read at the same instants on the same grid, so their
    /// blocks agree but for the columns: each node's from its owner
    /// (`Observer::take`'s layout: 4 header values, one fallback count per
    /// node, the times, then a column per node).
    fn take_samples(&mut self, out: &mut Vec<f64>) -> bool {
        let Some(nodes) = self.parts[0].observer.as_ref().map(|o| o.nodes().to_vec()) else { return false };
        let mut blocks = Vec::with_capacity(self.parts.len());
        for p in &mut self.parts {
            let mut b = Vec::new();
            p.take_samples(&mut b);
            blocks.push(b);
        }
        let n = nodes.len();
        let count = blocks[0][0] as usize;
        out.clear();
        out.extend_from_slice(&blocks[0][..4]);
        out[1] = blocks.iter().map(|b| b[1]).fold(0.0, f64::max);
        out[2] = blocks.iter().map(|b| b[2]).fold(0.0, f64::max);
        out[3] = blocks.iter().map(|b| b[3]).fold(0.0, f64::max);
        let owner = |j: usize| {
            let s = self.node_section.get(nodes[j]).copied().unwrap_or(u32::MAX);
            if s == u32::MAX { 0 } else { s as usize }
        };
        for j in 0..n {
            out.push(blocks[owner(j)][4 + j]);
        }
        out.extend_from_slice(&blocks[0][4 + n..4 + n + count]);
        for j in 0..n {
            let at = 4 + n + count + j * count;
            out.extend_from_slice(&blocks[owner(j)][at..at + count]);
        }
        true
    }

    fn reobserve_at(&mut self, now: f64) {
        self.parts.iter_mut().for_each(|p| p.reobserve_at(now));
    }

    /// Each device is armed on its own section, in the order given; a
    /// section with none is disarmed.
    fn arm_charge(&mut self, devices: Option<&[usize]>, now: f64) {
        self.charge_armed = devices.unwrap_or(&[]).iter().map(|&d| self.device_owner(d) as u32).collect();
        for s in 0..self.parts.len() {
            let mine: Vec<usize> = devices.unwrap_or(&[]).iter().copied().filter(|&d| self.device_owner(d) == s).collect();
            self.parts[s].arm_charge((!mine.is_empty()).then_some(&mine[..]), now);
        }
    }

    /// Every armed section's take, merged into the armed order: `[t0, t1,
    /// blocks, final times, flags]`, `t1` the latest section's.
    fn take_charge(&mut self, now: f64, out: &mut Vec<f64>) -> bool {
        if self.charge_armed.is_empty() {
            return false;
        }
        let mut takes: Vec<Option<(Vec<f64>, Vec<usize>)>> = vec![None; self.parts.len()];
        for s in 0..self.parts.len() {
            if !self.charge_armed.contains(&(s as u32)) {
                continue;
            }
            let widths = self.parts[s].charge_widths();
            let mut buf = Vec::new();
            if !self.parts[s].take_charge(now, &mut buf) {
                return false;
            }
            takes[s] = Some((buf, widths));
        }
        out.clear();
        let first = takes.iter().flatten().next().expect("an armed section");
        out.push(first.0[0]);
        out.push(takes.iter().flatten().map(|t| t.0[1]).fold(f64::NEG_INFINITY, f64::max));
        // Per section: where its next block, final time and flag start.
        let mut at: Vec<[usize; 4]> = takes
            .iter()
            .map(|t| t.as_ref().map_or([0; 4], |(_, w)| {
                let blocks: usize = w.iter().sum();
                [2, 2 + blocks, 2 + blocks + w.len(), 0]
            }))
            .collect();
        for &s in &self.charge_armed {
            let (buf, w) = takes[s as usize].as_ref().expect("armed");
            let a = &mut at[s as usize];
            let width = w[a[3]];
            out.extend_from_slice(&buf[a[0]..a[0] + width]);
            a[0] += width;
            a[3] += 1;
        }
        for k in [1, 2] {
            for &s in &self.charge_armed {
                let (buf, _) = takes[s as usize].as_ref().expect("armed");
                out.push(buf[at[s as usize][k]]);
                at[s as usize][k] += 1;
            }
        }
        true
    }

    fn dynamic_snapshot(&self) -> Box<dyn std::any::Any> {
        Box::new(self.parts.iter().map(|p| p.dynamic_snapshot()).collect::<Vec<_>>())
    }

    fn dynamic_restore(&mut self, snapshot: Box<dyn std::any::Any>) {
        let snaps = *snapshot.downcast::<Vec<Box<dyn std::any::Any>>>().expect("a multi-hub snapshot");
        for (p, s) in self.parts.iter_mut().zip(snaps) {
            p.dynamic_restore(s);
        }
        self.merge_voltages();
    }

    fn driver_changing(&mut self, idx: usize) {
        self.parts.iter_mut().for_each(|p| p.driver_changing(idx));
    }

    fn driver_committed(&mut self, idx: usize) {
        self.parts.iter_mut().for_each(|p| p.driver_committed(idx));
    }

    fn begin_host_step(&mut self, t_start: f64, t_end: f64) {
        self.parts.iter_mut().for_each(|p| p.begin_host_step(t_start, t_end));
    }

    fn begin_instant(&mut self) -> Box<dyn std::any::Any> {
        Box::new(self.parts.iter_mut().map(|p| p.begin_instant()).collect::<Vec<_>>())
    }

    fn end_instant(&mut self, checkpoint: Box<dyn std::any::Any>) {
        let cps = *checkpoint.downcast::<Vec<Box<dyn std::any::Any>>>().expect("a multi-hub checkpoint");
        for (p, c) in self.parts.iter_mut().zip(cps) {
            p.end_instant(c);
        }
    }

    fn rollback_instant(&mut self, checkpoint: Box<dyn std::any::Any>) {
        let cps = *checkpoint.downcast::<Vec<Box<dyn std::any::Any>>>().expect("a multi-hub checkpoint");
        for (p, c) in self.parts.iter_mut().zip(cps) {
            p.rollback_instant(c);
        }
        self.merge_voltages();
    }

    fn take_scheduled(&mut self) -> Vec<(f64, EventKind)> {
        let mut out = Vec::new();
        for s in 0..self.parts.len() {
            let b = self.base[s];
            for (t, e) in self.parts[s].take_scheduled() {
                let e = match e {
                    EventKind::Crossing { partition, version } => EventKind::Crossing { partition: PartitionId(partition.0 + b), version },
                    EventKind::Step { partition, version } => EventKind::Step { partition: PartitionId(partition.0 + b), version },
                    EventKind::Rail { version } => {
                        debug_assert!(version <= VERSION_MASK);
                        EventKind::Rail { version: version | ((s as u64) << SECTION_SHIFT) }
                    }
                    // Every section asks for the same bucket boundary; the
                    // composite answers it for all of them at once.
                    EventKind::Bucket => {
                        let first = !self.buckets.iter().any(|&(b, _)| b == t.to_bits());
                        if !self.buckets.contains(&(t.to_bits(), s as u32)) {
                            self.buckets.push((t.to_bits(), s as u32));
                        }
                        if !first {
                            continue;
                        }
                        e
                    }
                    other => other,
                };
                out.push((t, e));
            }
        }
        out
    }

    fn is_current(&self, partition: PartitionId, is_crossing: bool, version: Version) -> bool {
        let (s, l) = self.local(partition);
        self.parts[s].is_current(l, is_crossing, version)
    }

    fn handle_dynamic_event(&mut self, partition: PartitionId, now: f64, is_crossing: bool) -> Result<Vec<DeviceId>, String> {
        let mut out = Vec::new();
        self.handle_dynamic_event_into(partition, now, is_crossing, &mut out)?;
        Ok(out)
    }

    fn handle_dynamic_event_into(&mut self, partition: PartitionId, now: f64, is_crossing: bool, out: &mut Vec<DeviceId>) -> Result<(), String> {
        let (s, l) = self.local(partition);
        let r = self.parts[s].handle_dynamic_event_into(l, now, is_crossing, out);
        self.merge_voltages();
        r
    }

    fn sync_dynamic_to(&mut self, t_end: f64) -> Result<Vec<DeviceId>, String> {
        let mut out = Vec::new();
        for p in &mut self.parts {
            out.extend(p.sync_dynamic_to(t_end)?);
        }
        self.merge_voltages();
        Ok(out)
    }

    fn partition_of_node(&self, node: usize) -> Option<PartitionId> {
        let s = self.node_section.get(node).copied().unwrap_or(u32::MAX);
        let s = if s == u32::MAX { 0 } else { s as usize };
        self.parts[s].partition_of_node(node).map(|p| PartitionId(p.0 + self.base[s]))
    }

    fn ic_powered(&self, device: usize) -> bool {
        self.parts[self.device_owner(device)].ic_powered(device)
    }

    fn bucket_boundary(&mut self, now: f64) -> (Vec<PartitionId>, Vec<DeviceId>) {
        // The sections that scheduled this boundary; every one when none did
        // (a boundary the kernel runs on its own account).
        let due: Vec<u32> = self.buckets.iter().filter(|&&(b, _)| b == now.to_bits()).map(|&(_, s)| s).collect();
        self.buckets.retain(|&(b, _)| b != now.to_bits());
        let (mut parts, mut readers) = (Vec::new(), Vec::new());
        for s in 0..self.parts.len() {
            if due.is_empty() || due.contains(&(s as u32)) {
                let (p, r) = self.parts[s].bucket_boundary(now);
                parts.extend(self.lift(s, p));
                readers.extend(r);
            }
        }
        self.merge_voltages();
        (parts, readers)
    }

    fn rail_current(&self, version: Version) -> bool {
        let s = (version >> SECTION_SHIFT) as usize;
        self.rail_section.set(s);
        s < self.parts.len() && self.parts[s].rail_current(version & VERSION_MASK)
    }

    fn rail_event(&mut self, now: f64) -> Result<(Vec<PartitionId>, Vec<DeviceId>), String> {
        let s = self.rail_section.get();
        let (p, r) = self.parts[s].rail_event(now)?;
        self.merge_voltages();
        Ok((self.lift(s, p), r))
    }

    fn source_current(&self, device: DeviceId, version: Version) -> bool {
        self.parts[self.device_owner(device.0 as usize)].source_current(device, version)
    }

    fn source_edge(&mut self, device: DeviceId, version: Version, now: f64) -> Result<(Vec<PartitionId>, Vec<DeviceId>), String> {
        let s = self.device_owner(device.0 as usize);
        let (p, r) = self.parts[s].source_edge(device, version, now)?;
        self.merge_voltages();
        Ok((self.lift(s, p), r))
    }

    fn device_state(&self, device: usize, now: f64, out: &mut Vec<f64>) -> Option<usize> {
        self.parts[self.device_owner(device)].device_state(device, now, out)
    }

    fn take_settle_change(&mut self) -> bool {
        self.parts.iter_mut().fold(false, |any, p| p.take_settle_change() | any)
    }

    fn source_slots(&self, out: &mut Vec<(usize, f64)>) {
        self.parts.iter().for_each(|p| p.source_slots(out));
    }

    fn rail_stats(&self) -> [f64; 7] {
        self.sum(|p| p.rail_stats())
    }

    fn set_rail_act_eps(&mut self, eps: f64) {
        self.parts.iter_mut().for_each(|p| p.set_rail_act_eps(eps));
    }

    fn set_law_keyed_cache(&mut self, on: bool) {
        self.parts.iter_mut().for_each(|p| p.set_law_keyed_cache(on));
    }

    fn rail_node(&self) -> Option<usize> {
        self.parts[0].rail_node()
    }

    fn slow_settle(&mut self, now: f64, drivers: &[Driver]) -> Result<Option<Vec<PartitionId>>, String> {
        let mut out: Option<Vec<PartitionId>> = None;
        for s in 0..self.parts.len() {
            if let Some(ids) = self.parts[s].slow_settle(now, drivers)? {
                out.get_or_insert_with(Vec::new).extend(self.lift(s, ids));
            }
        }
        self.merge_voltages();
        Ok(out)
    }

    fn slow_is_current(&self, device: DeviceId, token: u32) -> bool {
        self.parts[self.device_owner(device.0 as usize)].slow_is_current(device, token)
    }

    fn handle_slow_anchor(&mut self, device: DeviceId, now: f64) -> Result<Vec<PartitionId>, String> {
        let s = self.device_owner(device.0 as usize);
        let ids = self.parts[s].handle_slow_anchor(device, now)?;
        self.merge_voltages();
        Ok(self.lift(s, ids))
    }

    fn handle_slow_event(&mut self, device: DeviceId, now: f64) -> Result<Vec<PartitionId>, String> {
        let s = self.device_owner(device.0 as usize);
        let ids = self.parts[s].handle_slow_event(device, now)?;
        self.merge_voltages();
        Ok(self.lift(s, ids))
    }

    fn has_relay_flips(&self) -> bool {
        self.parts.iter().any(|p| p.has_relay_flips())
    }

    fn may_flip_relays(&self) -> bool {
        self.parts.iter().any(|p| p.may_flip_relays())
    }

    fn take_relay_flips(&mut self) -> Vec<PartitionId> {
        let mut out = Vec::new();
        for s in 0..self.parts.len() {
            let ids = self.parts[s].take_relay_flips();
            out.extend(self.lift(s, ids));
        }
        out
    }

    fn reset_failures(&mut self, now: f64) -> Result<Vec<PartitionId>, String> {
        let mut out = Vec::new();
        for s in 0..self.parts.len() {
            let ids = self.parts[s].reset_failures(now)?;
            out.extend(self.lift(s, ids));
        }
        self.merge_voltages();
        Ok(out)
    }

    fn take_fixed_republish(&mut self) -> bool {
        self.parts.iter_mut().fold(false, |any, p| p.take_fixed_republish() | any)
    }

    /// One solver's order across sections: channel 2 (tripped PTCs) by
    /// device; the latch-ordered channels merged by `(since, device)`, each
    /// section's own order kept.
    fn collect_records(&mut self, channel: u32, now: f64, out: &mut Vec<f64>) -> bool {
        use crate::slow::failures::RECORD_LEN;
        out.clear();
        let mut known = false;
        let mut lists: Vec<Vec<f64>> = Vec::with_capacity(self.parts.len());
        for p in &mut self.parts {
            let mut part = Vec::new();
            known |= p.collect_records(channel, now, &mut part);
            lists.push(part);
        }
        let mut heads = vec![0usize; lists.len()];
        let key = |r: &[f64]| if channel == 2 { (r[0], 0.0) } else { (r[3], r[0]) };
        loop {
            let next = (0..lists.len()).filter(|&s| heads[s] < lists[s].len()).min_by(|&a, &b| {
                let (ka, kb) = (key(&lists[a][heads[a]..]), key(&lists[b][heads[b]..]));
                ka.partial_cmp(&kb).unwrap_or(std::cmp::Ordering::Equal)
            });
            let Some(s) = next else { break };
            out.extend_from_slice(&lists[s][heads[s]..heads[s] + RECORD_LEN]);
            heads[s] += RECORD_LEN;
        }
        known
    }

    fn slow_device_state(&self, device: usize, now: f64, out: &mut Vec<f64>) -> Option<usize> {
        self.parts[self.device_owner(device)].slow_device_state(device, now, out)
    }

    fn slow_stats(&self) -> [f64; 4] {
        self.sum(|p| p.slow_stats())
    }

    /// Device-indexed (`PartitionedSolver::holds`): each held entry from its
    /// owner. A section's table holds every other section's devices as
    /// placeholders, never held, so the first non-empty table's foreign
    /// entries are the free value.
    fn power_holds(&self) -> &[digital::power::PowerHold] {
        &self.holds
    }

    #[cfg(feature = "avr")]
    fn set_board_watches(&mut self, device: DeviceId, pins: u32) {
        let s = self.device_owner(device.0 as usize);
        self.parts[s].set_board_watches(device, pins);
    }

    fn board_event_node(&self, node: usize) -> bool {
        let s = self.node_section.get(node).copied().unwrap_or(u32::MAX);
        self.parts[if s == u32::MAX { 0 } else { s as usize }].board_event_node(node)
    }

    fn latch_supply_overvoltage(&mut self, device: DeviceId, now: f64, value: f64, limit: f64) {
        let s = self.device_owner(device.0 as usize);
        self.parts[s].latch_supply_overvoltage(device, now, value, limit);
    }

    /// None: the kernel then reads `power_holds` every time, which the
    /// composite keeps merged.
    fn holds_flag(&self) -> Option<Rc<std::cell::Cell<bool>>> {
        None
    }

    fn clone_box(&self) -> Box<dyn PartitionSolver> {
        Box::new(self.clone())
    }

    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        crate::snapshot::HeapBytes::heap_bytes(self, w)
    }

    /// Each section's records of its own devices, stably by device.
    fn carry_take(&self, now: f64, out: &mut Vec<f64>) {
        let mut all: Vec<(usize, Vec<f64>)> = Vec::new();
        for (s, p) in self.parts.iter().enumerate() {
            let mut buf = Vec::new();
            p.carry_take(now, &mut buf);
            let records = crate::carry::records(&buf).expect("a solver's own carry");
            let mut at = 0;
            for r in records {
                let len = crate::carry::HEADER + r.values.len();
                if self.device_owner(r.device) == s {
                    all.push((r.device, buf[at..at + len].to_vec()));
                }
                at += len;
            }
        }
        all.sort_by_key(|(d, _)| *d);
        all.into_iter().for_each(|(_, words)| out.extend(words));
    }

    #[cfg(test)]
    fn clear_test_logs(&mut self) {
        self.parts.iter_mut().for_each(|p| p.clear_test_logs());
    }

    fn drop_power_holds(&mut self) -> (Vec<PartitionId>, Vec<DeviceId>) {
        let r: Result<_, ()> = self.each(|p| Ok(p.drop_power_holds()));
        r.unwrap()
    }

    fn hold_stats(&self) -> [f64; 2] {
        self.sum(|p| p.hold_stats())
    }

    #[cfg(test)]
    fn hold_power(&mut self, device: usize, hold: digital::power::PowerHold) -> Vec<PartitionId> {
        let s = self.device_owner(device);
        let ids = self.parts[s].hold_power(device, hold);
        self.merge_holds();
        self.lift(s, ids)
    }
}

impl MultiHubSolver {
    fn merge_holds(&mut self) {
        let tables: Vec<&[digital::power::PowerHold]> = self.parts.iter().map(|p| p.power_holds()).collect();
        let Some(first) = tables.iter().position(|t| !t.is_empty()) else {
            self.holds.clear();
            return;
        };
        let mut merged = tables[first].to_vec();
        for (d, h) in merged.iter_mut().enumerate() {
            let s = self.device_section.get(d).map_or(first, |&s| s as usize);
            if s != first && !tables[s].is_empty() {
                *h = tables[s][d];
            }
        }
        self.holds = merged;
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for MultiHubSolver {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.parts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.base, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device_section, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node_section, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.voltages, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.currents, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.channels, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.holds, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_section, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.charge_armed, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.buckets, w); }
        n
    }
}

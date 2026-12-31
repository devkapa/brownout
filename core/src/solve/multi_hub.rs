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
//!
//! W3-H3 stage 1b (D-K 2.2 (b)): a component holding two or more hubs whose
//! partitions are all static is one joint section ([`JointRails`]). Its
//! solver is built with each hub replaced by an ideal source on the hub's own
//! pins (a `voltage_source` at the rail's value, so device ids still pass
//! through), and the rails are solved together: the section's draws and
//! their `k x k` slopes at the rails (`RAIL_DELTA` steps of the sources, the
//! sensitivity the one-hub path takes too) feed `rails::settle_rails` in the
//! rail graph's dependency order, and the sources are set to its answer until
//! the draws agree with the linear model. A joint component needing a
//! closed-form or stepped partition, a capacitor, inductor or thermistor between fixed
//! nodes, an IC or a stacked return declines naming "W3-H stage 2".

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
    /// W3-H3 stage 1b: section -> its joint rails (two or more hubs).
    joint: Vec<Option<Box<JointRails>>>,
    /// FLOATSRC6 (A): the readings at the reading instant where a section's
    /// are not its working arrays (BANDQ1, a cell rail read on its line),
    /// merged as the working arrays are; `readout_on` is false where no
    /// section's are, and the readings are the merged working arrays.
    readout_v: Vec<f64>,
    readout_i: Vec<f64>,
    readout_c: Vec<f64>,
    readout_on: bool,
}

/// How many re-linearisations a joint rail settle takes at most: a linear
/// section agrees at the second, each nonlinear one moves the slopes.
const JOINT_NEWTON_MAX: usize = 32;

/// W3-H3 stage 1b: the rails of a joint section, each solved by its source
/// (a cell's `u = e - r i`, a supply's CV or CC) from the section's draws.
#[derive(Clone, Debug)]
pub(crate) struct JointRails {
    /// The hubs (devices), in the rail graph's order.
    devices: Vec<usize>,
    /// A cell's model, `None` for a bench supply.
    models: Vec<Option<crate::devices::battery::BatteryModel>>,
    soc: Vec<crate::devices::battery::BatteryState>,
    /// A supply's setpoint and limit (0 for a cell).
    psu: Vec<(f64, f64)>,
    reg: Vec<crate::devices::sources::Regime>,
    /// The rail graph's dependency order.
    order: Vec<usize>,
    /// Each rail's value (its pin 0 over its pin 1) and draw out of pin 0.
    u: Vec<f64>,
    draw: Vec<f64>,
    /// When the cells' charge was last advanced.
    t: f64,
    /// The latest settle; a rail event carries it.
    version: u64,
    /// When the cells' drift next moves a rail `RAIL_DRIFT_V`, not yet
    /// handed to the kernel.
    due: Option<f64>,
}

/// The device kinds a joint section may hold in stage 1b: resistive parts,
/// switches, junctions and sources (the records naming a device ride along).
fn joint_kind(kind: u32) -> bool {
    matches!(
        kind,
        kinds::RESISTOR
            | kinds::VOLTAGE_SOURCE
            | kinds::SWITCH
            | kinds::PUSH_BUTTON
            | kinds::SPDT_SWITCH
            | kinds::DIP_SWITCH
            | kinds::POTENTIOMETER
            | kinds::TRIMMER
            | kinds::RESISTOR_ARRAY
            | kinds::PUSH_DPDT
            | kinds::BATTERY_PACK
            | kinds::BENCH_PSU
            | kinds::SECTION_ANCHOR
            | kinds::CURRENT_SOURCE
            | kinds::LED
            | kinds::RGB_LED
            | kinds::BICOLOR_LED
            | kinds::SEG7_CC
            | kinds::SEG7_CA
            | kinds::RATING
            | kinds::THERMAL
    )
}

impl JointRails {
    /// Section `s`'s joint rails, or the stage 2 decline.
    fn new(program: &Program, sections: &partition::HubSections, s: u32, graphs: &[crate::rail_graph::RailGraph]) -> Result<Self, BoError> {
        let graph = graphs
            .iter()
            .find(|g| sections.device_section.get(g.hubs[0].device) == Some(&s))
            .ok_or_else(|| partition::joint_decline("no rail graph"))?;
        if graph.stacked || graph.cycle {
            return Err(partition::joint_decline("a stacked return (one hub's return on another's rail)"));
        }
        for (d, device) in program.devices.iter().enumerate() {
            if sections.device_section[d] == s && !joint_kind(device.kind) {
                let name = kinds::shape(device.kind).map_or("an unsupported part", |k| k.name);
                return Err(partition::joint_decline(&format!("a {name} (device {d})")));
            }
        }
        let k = graph.k();
        let mut j = JointRails {
            devices: graph.hubs.iter().map(|h| h.device).collect(),
            models: Vec::with_capacity(k),
            soc: Vec::with_capacity(k),
            psu: Vec::with_capacity(k),
            reg: vec![crate::devices::sources::Regime::Cv; k],
            order: graph.order.clone(),
            u: graph.hubs.iter().map(|h| h.nominal).collect(),
            draw: vec![0.0; k],
            // W3-H4: a host reloads at its previous time (`startTimeS`): the
            // cells' charge advances from there, not from 0.
            t: program.options.start_time,
            version: 0,
            due: None,
        };
        for h in &graph.hubs {
            let device = &program.devices[h.device];
            if device.kind == kinds::BATTERY_PACK {
                let m = crate::devices::battery::BatteryModel::from_record(&device.params, &device.blob);
                j.soc.push(crate::devices::battery::BatteryState::initial(&m));
                j.models.push(Some(m));
                j.psu.push((0.0, 0.0));
            } else {
                j.soc.push(crate::devices::battery::BatteryState { soc: 0.0, discharged: 0.0, rejected: 0.0 });
                j.models.push(None);
                j.psu.push((device.params[0], device.params[1]));
            }
        }
        Ok(j)
    }

    /// The section program with each hub an ideal source at its rail's
    /// value, on the hub's own pins.
    fn substitute(&self, mut program: Program) -> Program {
        for (j, &d) in self.devices.iter().enumerate() {
            let device = &mut program.devices[d];
            device.kind = kinds::VOLTAGE_SOURCE;
            device.pins.truncate(2);
            device.params = vec![self.u[j]];
            device.blob = Vec::new();
        }
        program
    }

    /// Stage 1b solves static partitions only.
    fn check(solver: &PartitionedSolver) -> Result<(), BoError> {
        if solver.partition_kinds.iter().any(|&k| k != PartitionKind::Static) {
            return Err(partition::joint_decline("a closed-form or stepped partition"));
        }
        if !solver.fixed_pair_capacitors.is_empty() || !solver.fixed_pair_inductors.is_empty() || !solver.fixed_pair_thermistors.is_empty() {
            return Err(partition::joint_decline("a capacitor, inductor or thermistor between fixed nodes (a rail capacitor)"));
        }
        Ok(())
    }

    fn sources(&self) -> Vec<crate::rails::RailSource> {
        (0..self.devices.len())
            .map(|j| match &self.models[j] {
                Some(m) => crate::rails::RailSource::Battery { e: m.emf(self.soc[j].soc), r: m.resistance(self.soc[j].soc) },
                None => crate::rails::RailSource::Psu { v: self.psu[j].0, i_limit: self.psu[j].1 },
            })
            .collect()
    }

    /// The section solved with its sources at `u`: each hub's draw out of
    /// its pin 0.
    fn probe(&self, inner: &mut PartitionedSolver, u: &[f64], now: f64, readers: &mut Vec<DeviceId>) -> Result<Vec<f64>, String> {
        let triples: Vec<(usize, usize, f64)> = self.devices.iter().zip(u).map(|(&d, &v)| (d, 0, v)).collect();
        let (dirty, r) = inner.apply_source_params(&triples, now)?;
        readers.extend(r);
        let drivers = Rc::clone(&inner.driver_snapshot);
        inner.resolve_dirty_into(&dirty, now, &drivers, readers)?;
        inner.prepare_readout();
        // A source's current is reported into its pin 0: the draw is out.
        Ok(self.devices.iter().map(|&d| -inner.currents[d]).collect())
    }

    /// Advances the cells to `now` on the draws held since the last settle,
    /// then settles the rails (`rails::settle_rails`) and leaves the section
    /// solved at them.
    fn settle(&mut self, inner: &mut PartitionedSolver, now: f64, readers: &mut Vec<DeviceId>) -> Result<(), String> {
        let dt = now - self.t;
        if dt > 0.0 {
            for j in 0..self.devices.len() {
                if let Some(m) = &self.models[j] {
                    self.soc[j] = m.advance(&self.soc[j], self.draw[j] * dt).state;
                }
            }
            self.t = now;
        }
        let src = self.sources();
        let k = self.devices.len();
        let none = |_: f64| (0.0, 0.0);
        let direct: Vec<&dyn crate::rails::Direct> = vec![&none; k];
        let mut u = self.u.clone();
        let mut d0 = self.probe(inner, &u, now, readers)?;
        let mut settled = false;
        for _ in 0..JOINT_NEWTON_MAX {
            let mut g = vec![0.0; k * k];
            for m in 0..k {
                let mut up = u.clone();
                up[m] += crate::rails::RAIL_DELTA;
                let dm = self.probe(inner, &up, now, readers)?;
                for j in 0..k {
                    g[j * k + m] = (dm[j] - d0[j]) / crate::rails::RAIL_DELTA;
                }
            }
            let a: Vec<f64> = (0..k).map(|j| d0[j] - (0..k).map(|m| g[j * k + m] * u[m]).sum::<f64>()).collect();
            let next = crate::rails::settle_rails(&src, &mut self.reg, &self.order, &a, &g, &direct, &u)?;
            let d1 = self.probe(inner, &next, now, readers)?;
            let agree = (0..k).all(|j| {
                let model = a[j] + (0..k).map(|m| g[j * k + m] * next[m]).sum::<f64>();
                (d1[j] - model).abs() <= 1e-12 + 1e-9 * d1[j].abs()
            });
            u = next;
            d0 = d1;
            if agree {
                settled = true;
                break;
            }
        }
        if !settled {
            return Err(format!("rail: the joint rails did not settle within {JOINT_NEWTON_MAX} linearisations"));
        }
        self.u = u;
        self.draw = d0;
        self.version += 1;
        self.due = self.next_drift(now);
        Ok(())
    }

    /// When the cells' charge next moves a rail by `RAIL_DRIFT_V` at the
    /// present draws (their EMF and resistance by charge), if ever.
    fn next_drift(&self, now: f64) -> Option<f64> {
        let mut due = f64::INFINITY;
        for j in 0..self.devices.len() {
            let (Some(m), i) = (&self.models[j], self.draw[j]) else { continue };
            let (soc, cap) = (self.soc[j].soc, m.capacity_coulombs());
            let lo = (soc - 1e-6).max(0.0);
            if !(i > 0.0 && cap > 0.0 && lo < soc) {
                continue;
            }
            let dv = (m.emf(soc) - m.emf(lo)).abs() + i * (m.resistance(lo) - m.resistance(soc)).abs();
            let rate = dv / ((soc - lo) * cap) * i;
            if rate > 0.0 {
                due = due.min(now + crate::rails::RAIL_DRIFT_V / rate);
            }
        }
        due.is_finite().then_some(due)
    }

    /// W3-H4: a joint cell's state in the README's battery layout (classic's
    /// `getBatteryState`), projected to `now` on the held draw and committed
    /// nowhere, as `hub_device_state` does for a one-hub cell. `None` for a
    /// device that is not a joint cell.
    fn cell_state(&self, device: usize, now: f64, out: &mut Vec<f64>) -> Option<usize> {
        let j = self.devices.iter().position(|&d| d == device)?;
        let m = self.models[j].as_ref()?;
        let state = m.advance(&self.soc[j], self.draw[j] * (now - self.t).max(0.0)).state;
        out.clear();
        out.extend([state.soc, m.emf(state.soc), m.resistance(state.soc), m.capacity_coulombs() * state.soc, state.discharged, state.rejected]);
        Some(out.len())
    }

    /// W3-H4: a carried battery record's counters for a joint cell (its
    /// charge came in as the record's `soc0`, `carry::with_carried_soc`).
    fn seed_cell(&mut self, device: usize, v: &[f64]) {
        if let Some(j) = self.devices.iter().position(|&d| d == device).filter(|&j| self.models[j].is_some()) {
            self.soc[j].discharged = v[4];
            self.soc[j].rejected = v[5];
        }
    }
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
        let graphs = if sections.joint.iter().any(|&j| j) { crate::rail_graph::rail_graphs(program) } else { Vec::new() };
        let mut joint = Vec::with_capacity(sections.count);
        for s in 0..sections.count as u32 {
            let mut rails = if sections.joint[s as usize] { Some(Box::new(JointRails::new(program, &sections, s, &graphs)?)) } else { None };
            if let Some(j) = rails.as_mut() {
                for r in records.iter().filter(|r| crate::carry::known(r) && r.family == crate::carry::FAMILY_BATTERY) {
                    j.seed_cell(r.device, r.values);
                }
            }
            let sub = section_program(program, &sections, s);
            let sub = match &rails {
                Some(j) => j.substitute(sub),
                None => sub,
            };
            let mut solver = PartitionedSolver::build(&sub)?;
            if rails.is_some() {
                JointRails::check(&solver)?;
            }
            joint.push(rails);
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
            joint,
            readout_v: Vec::new(),
            readout_i: Vec::new(),
            readout_c: Vec::new(),
            readout_on: false,
        };
        // A joint section's partitions solve once at the nominal rails, so
        // its first draws are read from a solve, then its rails settle.
        let mut readers = Vec::new();
        let t0 = program.options.start_time;
        for s in 0..m.parts.len() {
            if m.joint[s].is_some() {
                let p = &mut m.parts[s];
                let all: Vec<PartitionId> = (0..p.partition_count() as u32).map(PartitionId).collect();
                let drivers = Rc::clone(&p.driver_snapshot);
                p.resolve_dirty_into(&all, t0, &drivers, &mut readers).map_err(BoError::unsupported_topology)?;
                m.settle_joint(s, t0, &mut readers).map_err(BoError::unsupported_topology)?;
            }
        }
        m.merge_voltages();
        Ok(m)
    }

    /// W3-H3 stage 1b: section `s`'s rails settled at `now`, when joint.
    fn settle_joint(&mut self, s: usize, now: f64, readers: &mut Vec<DeviceId>) -> Result<(), String> {
        let Some(mut j) = self.joint[s].take() else { return Ok(()) };
        let r = j.settle(&mut self.parts[s], now, readers);
        self.joint[s] = Some(j);
        r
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
            // A joint section's draws moved: its rails settle again.
            self.settle_joint(s, now, out)?;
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

    /// FLOATSRC6 (A): each section brings its readings to `now` (BANDQ1,
    /// ruling (b)), merged by the sections' node and device maps as
    /// `merge_voltages` and `merge_readout` merge the working arrays. Before
    /// this the sections' lines were never read here, so a cell's rail read
    /// as last solved in a program with a second hub and on its line alone:
    /// an unrelated island moved its readings (ruling 57's anchor stability).
    fn build_readout(&mut self, now: f64) {
        self.readout_on = false;
        let mut any = false;
        for p in &mut self.parts {
            p.build_readout(now);
            any |= p.readout_on;
        }
        if !any {
            return;
        }
        let mut v = std::mem::take(&mut self.readout_v);
        v.clear();
        v.extend(self.node_section.iter().enumerate().map(|(n, &s)| if s == u32::MAX { 0.0 } else { self.parts[s as usize].readout_voltages()[n] }));
        let len = self.parts[0].currents.len();
        let mut i = std::mem::take(&mut self.readout_i);
        i.clear();
        i.extend((0..len).map(|d| {
            let s = if d < self.device_section.len() { self.device_section[d] as usize } else { 0 };
            self.parts[s].readout_currents().get(d).copied().unwrap_or(0.0)
        }));
        let mut c = std::mem::take(&mut self.readout_c);
        c.clear();
        c.resize(self.parts[0].channels.len(), 0.0);
        for p in &self.parts {
            for (x, y) in c.iter_mut().zip(p.readout_channels().iter()) {
                *x += y;
            }
        }
        self.readout_v = v;
        self.readout_i = i;
        self.readout_c = c;
        self.readout_on = true;
    }

    fn readout_voltages(&self) -> &[f64] {
        if self.readout_on { &self.readout_v } else { &self.voltages }
    }

    fn readout_currents(&self) -> &[f64] {
        if self.readout_on { &self.readout_i } else { &self.currents }
    }

    fn readout_channels(&self) -> &[f64] {
        if self.readout_on { &self.readout_c } else { &self.channels }
    }

    fn snapshot(&self) -> (Vec<f64>, Vec<f64>) {
        (self.voltages.clone(), self.currents.clone())
    }

    fn restore(&mut self, snapshot: (Vec<f64>, Vec<f64>)) {
        for p in &mut self.parts {
            p.restore(snapshot.clone());
        }
        (self.voltages, self.currents) = snapshot;
        // The readings are built again from what is back (`build_readout`).
        self.readout_on = false;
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

    fn census_stat(&self, k: u32) -> f64 {
        // Stat 52 is a largest, every other a count.
        if k == 22 {
            self.parts.iter().map(|p| p.census_stat(k)).fold(0.0, f64::max)
        } else {
            self.parts.iter().map(|p| p.census_stat(k)).sum()
        }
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
        let (parts, mut readers) = self.each(|p| {
            let t = &split[k];
            k += 1;
            if t.is_empty() { Ok((Vec::new(), Vec::new())) } else { p.apply_source_params(t, now) }
        })?;
        for s in (0..split.len()).filter(|&s| !split[s].is_empty()) {
            self.settle_joint(s, now, &mut readers)?;
        }
        self.merge_voltages();
        Ok((parts, readers))
    }

    fn catch_up_to_edit(&mut self, triples: &[(usize, usize, f64)], now: f64) -> Result<Vec<PartitionId>, String> {
        let mut out = Vec::new();
        for (s, t) in self.split(triples).into_iter().enumerate().filter(|(_, t)| !t.is_empty()) {
            let ids = self.parts[s].catch_up_to_edit(&t, now)?;
            out.extend(self.lift(s, ids));
        }
        Ok(out)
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
        Box::new((self.parts.iter().map(|p| p.dynamic_snapshot()).collect::<Vec<_>>(), self.joint.clone()))
    }

    fn dynamic_restore(&mut self, snapshot: Box<dyn std::any::Any>) {
        let (snaps, joint) = *snapshot.downcast::<(Vec<Box<dyn std::any::Any>>, Vec<Option<Box<JointRails>>>)>().expect("a multi-hub snapshot");
        for (p, s) in self.parts.iter_mut().zip(snaps) {
            p.dynamic_restore(s);
        }
        self.joint = joint;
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
        Box::new((self.parts.iter_mut().map(|p| p.begin_instant()).collect::<Vec<_>>(), self.joint.clone()))
    }

    fn end_instant(&mut self, checkpoint: Box<dyn std::any::Any>) {
        let (cps, _) = *checkpoint.downcast::<(Vec<Box<dyn std::any::Any>>, Vec<Option<Box<JointRails>>>)>().expect("a multi-hub checkpoint");
        for (p, c) in self.parts.iter_mut().zip(cps) {
            p.end_instant(c);
        }
    }

    fn rollback_instant(&mut self, checkpoint: Box<dyn std::any::Any>) {
        let (cps, joint) = *checkpoint.downcast::<(Vec<Box<dyn std::any::Any>>, Vec<Option<Box<JointRails>>>)>().expect("a multi-hub checkpoint");
        for (p, c) in self.parts.iter_mut().zip(cps) {
            p.rollback_instant(c);
        }
        self.joint = joint;
        self.merge_voltages();
    }

    fn finish_schedules(&mut self, now: f64) {
        self.parts.iter_mut().for_each(|p| p.finish_schedules(now));
    }

    fn take_scheduled(&mut self) -> Vec<(f64, EventKind)> {
        let mut out = Vec::new();
        for s in 0..self.parts.len() {
            // A joint section's cells drift its rails: one rail event per
            // settle, carrying the settle's version.
            if let Some(j) = self.joint[s].as_mut() {
                if let Some(t) = j.due.take() {
                    out.push((t, EventKind::Rail { version: (j.version & VERSION_MASK) | ((s as u64) << SECTION_SHIFT) }));
                }
            }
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
        if let Some(j) = self.joint.get(s).and_then(|j| j.as_ref()) {
            return j.version & VERSION_MASK == version & VERSION_MASK;
        }
        s < self.parts.len() && self.parts[s].rail_current(version & VERSION_MASK)
    }

    fn rail_event(&mut self, now: f64) -> Result<(Vec<PartitionId>, Vec<DeviceId>), String> {
        let s = self.rail_section.get();
        if self.joint[s].is_some() {
            let mut readers = Vec::new();
            self.settle_joint(s, now, &mut readers)?;
            self.merge_voltages();
            return Ok((Vec::new(), readers));
        }
        let (p, r) = self.parts[s].rail_event(now)?;
        self.merge_voltages();
        Ok((self.lift(s, p), r))
    }

    fn source_current(&self, device: DeviceId, version: Version) -> bool {
        self.parts[self.device_owner(device.0 as usize)].source_current(device, version)
    }

    fn source_edge(&mut self, device: DeviceId, version: Version, now: f64) -> Result<(Vec<PartitionId>, Vec<DeviceId>), String> {
        let s = self.device_owner(device.0 as usize);
        let (p, mut r) = self.parts[s].source_edge(device, version, now)?;
        self.settle_joint(s, now, &mut r)?;
        self.merge_voltages();
        Ok((self.lift(s, p), r))
    }

    fn device_state(&self, device: usize, now: f64, out: &mut Vec<f64>) -> Option<usize> {
        let s = self.device_owner(device);
        // W3-H4: a joint cell is a voltage source inside its section; its
        // state is the joint rails'.
        if let Some(n) = self.joint[s].as_ref().and_then(|j| j.cell_state(device, now, out)) {
            return Some(n);
        }
        self.parts[s].device_state(device, now, out)
    }

    fn supply_current(&self, device: usize, now: f64, drivers: &[Driver]) -> Option<f64> {
        self.parts[self.device_owner(device)].supply_current(device, now, drivers)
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

    fn regime_key(&self) -> Option<u64> {
        self.parts.iter().filter_map(|p| p.regime_key()).reduce(|a, b| a.rotate_left(17) ^ b)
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
    fn set_board_watches(&mut self, device: DeviceId, pins: u32) -> Vec<PartitionId> {
        let s = self.device_owner(device.0 as usize);
        let added = self.parts[s].set_board_watches(device, pins);
        self.lift(s, added)
    }

    #[cfg(feature = "avr")]
    fn set_board_quiet(&mut self, device: DeviceId, from: f64, to: f64, pins: u32) {
        let s = self.device_owner(device.0 as usize);
        self.parts[s].set_board_quiet(device, from, to, pins)
    }

    fn board_event_node(&self, node: usize) -> bool {
        let s = self.node_section.get(node).copied().unwrap_or(u32::MAX);
        self.parts[if s == u32::MAX { 0 } else { s as usize }].board_event_node(node)
    }

    fn board_watchable_node(&self, node: usize) -> bool {
        let s = self.node_section.get(node).copied().unwrap_or(u32::MAX);
        self.parts[if s == u32::MAX { 0 } else { s as usize }].board_watchable_node(node)
    }

    fn keep_step_on_sample(&mut self, partition: PartitionId) {
        let (s, l) = self.local(partition);
        self.parts[s].keep_step_on_sample(l)
    }

    fn bring(&mut self, partition: PartitionId) {
        let (s, l) = self.local(partition);
        self.parts[s].bring(l)
    }

    /// Each reader is asked of its own section, which reads all it compares.
    fn behind(&self, readers: &[DeviceId], now: f64) -> Vec<PartitionId> {
        let mut out = Vec::new();
        for (s, part) in self.parts.iter().enumerate() {
            let own: Vec<DeviceId> = readers.iter().copied().filter(|d| self.device_owner(d.0 as usize) == s).collect();
            if !own.is_empty() {
                out.extend(self.lift(s, part.behind(&own, now)));
            }
        }
        out
    }

    fn board_sampled_node(&self, node: usize) -> bool {
        let s = self.node_section.get(node).copied().unwrap_or(u32::MAX);
        self.parts[if s == u32::MAX { 0 } else { s as usize }].board_sampled_node(node)
    }

    fn node_ahead(&self, node: usize, t: f64) -> Option<f64> {
        let s = self.node_section.get(node).copied().unwrap_or(u32::MAX);
        self.parts[if s == u32::MAX { 0 } else { s as usize }].node_ahead(node, t)
    }

    fn stepped_at(&self, node: usize) -> Option<f64> {
        let s = self.node_section.get(node).copied().unwrap_or(u32::MAX);
        self.parts[if s == u32::MAX { 0 } else { s as usize }].stepped_at(node)
    }

    fn source_moves(&self, node: usize) -> bool {
        let s = self.node_section.get(node).copied().unwrap_or(u32::MAX);
        self.parts[if s == u32::MAX { 0 } else { s as usize }].source_moves(node)
    }

    fn stretches(&self, device: DeviceId) -> &[crate::digital::ne555::Stretch] {
        self.parts[self.device_owner(device.0 as usize)].stretches(device)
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
            // W3-H4: a joint cell's battery record, as a one-hub cell's.
            if let Some(j) = self.joint[s].as_ref() {
                let mut state = Vec::new();
                for &d in &j.devices {
                    if j.cell_state(d, now, &mut state).is_some() {
                        let mut words = Vec::new();
                        crate::carry::push(&mut words, d, crate::carry::FAMILY_BATTERY, &state);
                        all.push((d, words));
                    }
                }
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
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.joint, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.readout_v, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.readout_i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.readout_c, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.readout_on, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for JointRails {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.devices, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.models, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.soc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.psu, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reg, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.order, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.draw, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.version, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.due, w); }
        n
    }
}

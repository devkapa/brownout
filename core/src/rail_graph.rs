//! W3-H stage 1 (D-K 2.2 (b)): the rail graph of a program's hub rails.
//!
//! A rail component is what `partition::hub_sections` joins: every pin of
//! every device but node 0, the datum. Inside one, the hubs couple when
//!
//! 1. a partition reads both rails: the free nodes (neither a rail nor the
//!    datum) joined by the non-hub devices form the partitions, and a
//!    partition reads every rail one of its devices has a pin on;
//! 2. a direct device spans both: a non-hub device whose pins all sit on
//!    rails or the datum, with a pin on each;
//! 3. one hub's return is the other's rail (a stacked hub).
//!
//! The dependency order is a topological order of "feeds" edges: a hub
//! stacked on another's rail depends on that rail (3), and of two hubs
//! coupled through a partition or a direct device (1, 2) the one of the
//! higher nominal voltage feeds the other (ties in device order). Only
//! stacked returns can close a cycle, which the graph reports.
//!
//! One component's graph is all the joint rail solve needs to know about
//! its topology: `k`, which rails a partition must border, and which hubs a
//! regime decision should settle first. A component of one hub is not
//! graphed at all (`rail_graphs` returns nothing for it), so the one-rail
//! path never meets this code.

use crate::devices::battery::{clamp_soc, BatteryModel};
use crate::kinds;
use crate::partition::{is_hub_candidate, UnionFind};
use crate::program::Program;

/// One hub of a rail component.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct RailHub {
    pub device: usize,
    pub rail: usize,
    pub ret: usize,
    /// The source's voltage at load: a PSU's setpoint, a battery's EMF at its
    /// initial state of charge.
    pub nominal: f64,
}

/// The rail graph of one component with two or more hubs.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct RailGraph {
    /// The component's hubs in device order.
    pub hubs: Vec<RailHub>,
    /// `k x k`, row-major: whether rails `i` and `j` couple (1-3 above).
    pub coupled: Vec<bool>,
    /// partition (by its smallest free node) -> the hubs whose rails it
    /// reads, ascending; only partitions reading two or more are listed.
    pub bordered: Vec<(usize, Vec<usize>)>,
    /// Hub positions (into `hubs`) in dependency order: every hub after the
    /// hubs that feed it. Partial when `cycle` is set.
    pub order: Vec<usize>,
    /// Whether the feeds edges close a cycle (stacked returns only).
    pub cycle: bool,
    /// Whether a hub's return sits on another hub's rail (D-K 2.2 (b),
    /// stacked returns: stage 2).
    pub stacked: bool,
}

impl RailGraph {
    pub fn k(&self) -> usize {
        self.hubs.len()
    }

    pub fn coupled(&self, i: usize, j: usize) -> bool {
        self.coupled[i * self.k() + j]
    }
}

fn nominal(program: &Program, device: usize) -> f64 {
    let d = &program.devices[device];
    match d.kind {
        kinds::BATTERY_PACK => {
            let model = BatteryModel::from_record(&d.params, &d.blob);
            model.emf(clamp_soc(model.soc0))
        }
        _ => d.params[0],
    }
}

/// The rail graph of every component holding two or more hub candidates, in
/// the order of each component's first hub. Empty for a program whose
/// components hold at most one hub each (the H1 sections and the one-hub
/// programs).
pub(crate) fn rail_graphs(program: &Program) -> Vec<RailGraph> {
    let hub_devices: Vec<usize> = (0..program.devices.len()).filter(|&i| is_hub_candidate(&program.devices[i]) && program.devices[i].pins[0].node != 0).collect();
    if hub_devices.len() < 2 {
        return Vec::new();
    }
    let n = program.node_count;
    // The components, as `hub_sections` joins them.
    let mut whole = UnionFind::new(n);
    for device in &program.devices {
        let mut pins = device.pins.iter().map(|p| p.node).filter(|&node| node != 0);
        if let Some(first) = pins.next() {
            for node in pins {
                whole.union(first, node);
            }
        }
    }
    let mut groups: Vec<(usize, Vec<usize>)> = Vec::new();
    for &d in &hub_devices {
        let root = whole.find(program.devices[d].pins[0].node);
        match groups.iter_mut().find(|(r, _)| *r == root) {
            Some((_, g)) => g.push(d),
            None => groups.push((root, vec![d])),
        }
    }
    // Rail nodes: hub position by node, per component below.
    let mut is_rail = vec![false; n];
    for &d in &hub_devices {
        is_rail[program.devices[d].pins[0].node] = true;
    }
    // The partitions: free nodes joined by the non-hub devices.
    let mut free = UnionFind::new(n);
    for device in program.devices.iter().filter(|d| !is_hub_candidate(d)) {
        let mut pins = device.pins.iter().map(|p| p.node).filter(|&node| node != 0 && !is_rail[node]);
        if let Some(first) = pins.next() {
            for node in pins {
                free.union(first, node);
            }
        }
    }
    let mut out = Vec::new();
    for (_, devices) in groups.into_iter().filter(|(_, g)| g.len() >= 2) {
        let hubs: Vec<RailHub> = devices
            .iter()
            .map(|&d| {
                let dev = &program.devices[d];
                RailHub { device: d, rail: dev.pins[0].node, ret: dev.pins[1].node, nominal: nominal(program, d) }
            })
            .collect();
        let k = hubs.len();
        let hub_of = |node: usize| hubs.iter().position(|h| h.rail == node);
        let mut coupled = vec![false; k * k];
        let couple = |i: usize, j: usize, c: &mut Vec<bool>| {
            c[i * k + j] = true;
            c[j * k + i] = true;
        };
        // partition root -> the rails it reads.
        let mut reads: Vec<(usize, Vec<usize>)> = Vec::new();
        for device in program.devices.iter().filter(|d| !is_hub_candidate(d)) {
            let mut rails: Vec<usize> = device.pins.iter().filter_map(|p| hub_of(p.node)).collect();
            rails.sort_unstable();
            rails.dedup();
            if rails.is_empty() {
                continue;
            }
            let part = device.pins.iter().map(|p| p.node).find(|&node| node != 0 && !is_rail[node]).map(|node| free.find(node));
            match part {
                Some(root) => match reads.iter_mut().find(|(r, _)| *r == root) {
                    Some((_, r)) => r.extend_from_slice(&rails),
                    None => reads.push((root, rails)),
                },
                // A direct device: every pin on a rail or the datum (2).
                None => {
                    for a in 0..rails.len() {
                        for b in a + 1..rails.len() {
                            couple(rails[a], rails[b], &mut coupled);
                        }
                    }
                }
            }
        }
        let mut bordered = Vec::new();
        for (root, mut rails) in reads {
            rails.sort_unstable();
            rails.dedup();
            for a in 0..rails.len() {
                for b in a + 1..rails.len() {
                    couple(rails[a], rails[b], &mut coupled);
                }
            }
            if rails.len() >= 2 {
                // Name the partition by its smallest free node.
                let first = (1..n).find(|&node| !is_rail[node] && free.find(node) == root).unwrap_or(root);
                bordered.push((first, rails));
            }
        }
        bordered.sort();
        // Feeds edges: stacked returns (3), then coupled pairs by voltage.
        let mut feeds = vec![false; k * k];
        let mut stacked = false;
        for (j, h) in hubs.iter().enumerate() {
            if let Some(i) = hub_of(h.ret).filter(|&i| i != j) {
                feeds[i * k + j] = true;
                couple(i, j, &mut coupled);
                stacked = true;
            }
        }
        for i in 0..k {
            for j in 0..k {
                if i != j && coupled[i * k + j] && !feeds[i * k + j] && !feeds[j * k + i] {
                    let (vi, vj) = (hubs[i].nominal.abs(), hubs[j].nominal.abs());
                    if vi > vj || (vi == vj && i < j) {
                        feeds[i * k + j] = true;
                    }
                }
            }
        }
        // Kahn's order, ties in device order.
        let mut indeg: Vec<usize> = (0..k).map(|j| (0..k).filter(|&i| feeds[i * k + j]).count()).collect();
        let mut order = Vec::with_capacity(k);
        let mut done = vec![false; k];
        while let Some(j) = (0..k).find(|&j| !done[j] && indeg[j] == 0) {
            done[j] = true;
            order.push(j);
            for m in 0..k {
                if feeds[j * k + m] {
                    indeg[m] -= 1;
                }
            }
        }
        let cycle = order.len() < k;
        out.push(RailGraph { hubs, coupled, bordered, order, cycle, stacked });
    }
    out
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for RailHub {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ret, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nominal, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for RailGraph {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.hubs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.coupled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bordered, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.order, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cycle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stacked, w); }
        n
    }
}

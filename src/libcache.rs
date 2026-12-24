//! Cross-process on-disk parse cache for [`crate::liberty::Lib`] (#38).
//!
//! Persists parsed Libs under `~/.vyges/cache/liberty/` so separate processes
//! (e.g. a `vyges-sta-si` run and a `vyges-power` run) that load the same library
//! skip re-parsing it. Sits behind `Lib::load_opts`, *below* the in-process cache
//! (#37): in-process → on-disk → parse.
//!
//! **On by default** (decode benchmarked ~20× faster than a Liberty re-parse); disable
//! with `VYGES_LIB_CACHE=0`. Bounded by a size cap (`VYGES_LIB_CACHE_MB`, default 512),
//! pruned oldest-first on write, so the directory can't grow without limit.
//!
//! Format: a hand-rolled little-endian binary codec (loom is std-only — no serde),
//! magic-tagged and versioned so a format change invalidates rather than misreads.
//! Content-addressed filenames `{hash}-{len}-{ccs}-{format}.vlc` (the same key as the
//! in-process cache) mean a changed library is a different entry — never a stale read.

use crate::ccs::{CcsArc, CcsWaveform};
use crate::liberty::{Arc, Cell, ClkEdge, Constraint, Dir, Lib, LibGroups, Lvf, OutEdges, Pin, PinCaps, RecvCap, Retain, Table};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

const MAGIC: &[u8; 4] = b"VLCU"; // Vyges Liberty Cache — bump the trailing digit on any format change
                                 // VLCU: Pin keeps `three_state`, `set_clr_from`, `check_from` (decoded
                                 //       as empty before: a tri-state pin read as always driving).
                                 // VLCT: Arc and Constraint gained `sdf_cond`.
                                 // VLCS: Arc gained `retain`.
                                 // VLCQ: Pin gained `clock_gate_enable`, `clock_gate_test`.
                                 // VLCP: no layout change; a latch D->Q arc's sense is read as the
                                 //       f11b4276 reference reads it (declared, else data_in by IQ/IQN),
                                 //       so entries parsed under the old rule must not be read back.
                                 // VLCO: Cell gained `is_memory`, `is_pad`, `is_level_shifter`.
                                 // VLCN: Lib gained `libraries` (name + operating_conditions, wire_load, wire_load_selection names).
                                 // VLCM: LVF early/late sigma and moments (Arc, Constraint).
                                 // VLCL: Cell gained `ports`.
                                 // VLCJ: Pin gained `clock_tree_paths`, Cell `is_macro`.
                                 // VLCI: Arc keeps its kind (`Arc::feeds` pairs edges by it: latch D->Q).
                                 // VLCH: Pin gained `is_reg_clk`, `is_reg_output`, `is_check_clk`.
                                 // VLCG: Constraint gained `clk_edge` + `related_pin`.
                                 // VLCF: Pin gained `unmodelled_checks`.
                                 // VLCE: Cell gained `dont_use`.
                                 // VLCC: bare-number table rows; tables padded to their axes.
                                 // VLCB: an arc with no timing_sense takes it from the pin's function.
                                 // VLCA: one arc per related BIT (a multi-pin / bus related_pin was one arc).
                                 // VLC9: Pin gained `caps` (rise/fall x min/max, library defaults).
                                 // VLC8: Arc gained `out_edges` (combinational_rise/_fall build one edge).
                                 // VLC7: Cell gained `clock_gating` + `scan_pins` (test_cell signal_type).
                                 // VLC5: Cell gained `async_reset_pins` (the `ff` group's clear/preset pins), for RDC.
                                 // VLC2: pin `function`, cell `cell_footprint` + `area`.
                                 // VLC3: library `Thresholds` (slew/delay measurement points).
                                 // VLC4: pin `recovery` + `removal` constraint groups.

// ── byte writer / reader (little-endian, std-only) ───────────────────────────────

#[derive(Default)]
struct W {
    b: Vec<u8>,
}
impl W {
    fn u8(&mut self, v: u8) {
        self.b.push(v);
    }
    fn u64(&mut self, v: u64) {
        self.b.extend_from_slice(&v.to_le_bytes());
    }
    fn f64(&mut self, v: f64) {
        self.b.extend_from_slice(&v.to_le_bytes());
    }
    fn s(&mut self, v: &str) {
        self.u64(v.len() as u64);
        self.b.extend_from_slice(v.as_bytes());
    }
    fn vf64(&mut self, v: &[f64]) {
        self.u64(v.len() as u64);
        for &x in v {
            self.f64(x);
        }
    }
}

struct R<'a> {
    b: &'a [u8],
    i: usize,
}
impl<'a> R<'a> {
    /// A length, then that many bytes.
    fn bytes(&mut self) -> Option<&'a [u8]> {
        let n = self.u64()? as usize;
        let end = self.i.checked_add(n)?;
        let s = self.b.get(self.i..end)?;
        self.i = end;
        Some(s)
    }
    fn u8(&mut self) -> Option<u8> {
        let v = *self.b.get(self.i)?;
        self.i += 1;
        Some(v)
    }
    fn u64(&mut self) -> Option<u64> {
        let end = self.i.checked_add(8)?;
        let s = self.b.get(self.i..end)?;
        self.i = end;
        Some(u64::from_le_bytes(s.try_into().ok()?))
    }
    fn f64(&mut self) -> Option<f64> {
        let end = self.i.checked_add(8)?;
        let s = self.b.get(self.i..end)?;
        self.i = end;
        Some(f64::from_le_bytes(s.try_into().ok()?))
    }
    fn s(&mut self) -> Option<String> {
        Some(std::str::from_utf8(self.bytes()?).ok()?.to_string())
    }
    fn vf64(&mut self) -> Option<Vec<f64>> {
        let n = self.u64()? as usize;
        let mut v = Vec::with_capacity(n.min(1 << 20));
        for _ in 0..n {
            v.push(self.f64()?);
        }
        Some(v)
    }
}

// ── per-struct encode / decode ───────────────────────────────────────────────────

fn enc_table(w: &mut W, t: &Table) {
    w.vf64(&t.index_1);
    w.vf64(&t.index_2);
    w.u64(t.values.len() as u64);
    for row in &t.values {
        w.vf64(row);
    }
}
fn dec_table(r: &mut R) -> Option<Table> {
    let index_1 = r.vf64()?;
    let index_2 = r.vf64()?;
    let n = r.u64()? as usize;
    let mut values = Vec::with_capacity(n.min(1 << 16));
    for _ in 0..n {
        values.push(r.vf64()?);
    }
    Some(Table {
        index_1,
        index_2,
        values,
    })
}

fn enc_wave(w: &mut W, x: &CcsWaveform) {
    w.f64(x.in_slew);
    w.f64(x.out_cap);
    w.f64(x.ref_time);
    w.vf64(&x.time);
    w.vf64(&x.current);
}
fn dec_wave(r: &mut R) -> Option<CcsWaveform> {
    Some(CcsWaveform {
        in_slew: r.f64()?,
        out_cap: r.f64()?,
        ref_time: r.f64()?,
        time: r.vf64()?,
        current: r.vf64()?,
    })
}

fn enc_ccs(w: &mut W, c: &CcsArc) {
    w.u64(c.rise.len() as u64);
    for x in &c.rise {
        enc_wave(w, x);
    }
    w.u64(c.fall.len() as u64);
    for x in &c.fall {
        enc_wave(w, x);
    }
}
fn dec_ccs(r: &mut R) -> Option<CcsArc> {
    let nr = r.u64()? as usize;
    let mut rise = Vec::with_capacity(nr.min(1 << 16));
    for _ in 0..nr {
        rise.push(dec_wave(r)?);
    }
    let nf = r.u64()? as usize;
    let mut fall = Vec::with_capacity(nf.min(1 << 16));
    for _ in 0..nf {
        fall.push(dec_wave(r)?);
    }
    Some(CcsArc { rise, fall })
}

fn enc_constraint(w: &mut W, c: &Constraint) {
    enc_table(w, &c.rise);
    enc_table(w, &c.fall);
    // The check's clock edge: dropped here, a negative-edge register would be checked at the
    // rising edge again on every warm-cache run.
    w.u8(match c.clk_edge {
        ClkEdge::Rise => 0,
        ClkEdge::Fall => 1,
    });
    w.s(&c.related_pin);
    w.s(&c.when);
    c.sdf_cond.iter().for_each(|s| w.s(s));
    for l in &c.lvf {
        enc_lvf(w, l);
    }
}
fn dec_constraint(r: &mut R) -> Option<Constraint> {
    Some(Constraint {
        rise: dec_table(r)?,
        fall: dec_table(r)?,
        clk_edge: if r.u8()? == 1 { ClkEdge::Fall } else { ClkEdge::Rise },
        related_pin: r.s()?,
        when: r.s()?,
        sdf_cond: [r.s()?, r.s()?],
        lvf: [dec_lvf(r)?, dec_lvf(r)?],
    })
}

fn enc_lvf(w: &mut W, l: &Lvf) {
    for t in [&l.sigma_early, &l.sigma_late, &l.std_dev, &l.mean_shift, &l.skewness] {
        enc_table(w, t);
    }
}
fn dec_lvf(r: &mut R) -> Option<Lvf> {
    Some(Lvf {
        sigma_early: dec_table(r)?,
        sigma_late: dec_table(r)?,
        std_dev: dec_table(r)?,
        mean_shift: dec_table(r)?,
        skewness: dec_table(r)?,
    })
}

fn enc_recv(w: &mut W, rc: &RecvCap) {
    enc_table(w, &rc.c1_rise);
    enc_table(w, &rc.c2_rise);
    enc_table(w, &rc.c1_fall);
    enc_table(w, &rc.c2_fall);
}
fn dec_recv(r: &mut R) -> Option<RecvCap> {
    Some(RecvCap {
        c1_rise: dec_table(r)?,
        c2_rise: dec_table(r)?,
        c1_fall: dec_table(r)?,
        c2_fall: dec_table(r)?,
    })
}

fn enc_arc(w: &mut W, a: &Arc) {
    w.s(&a.related_pin);
    w.s(&a.sense);
    enc_table(w, &a.cell_rise);
    enc_table(w, &a.cell_fall);
    enc_table(w, &a.rise_transition);
    enc_table(w, &a.fall_transition);
    enc_ccs(w, &a.ccs);
    // Whether the arc DECLARED a CCS group, which `ccs` alone cannot say once it is empty.
    w.u8(a.ccs_declared as u8);
    // The launching clock edge of a sequential arc. It MUST survive the cache: dropping it
    // here would make the arc combinational again on any warm-cache run, and the timer
    // would silently go back to letting either clock edge launch a flop.
    w.u8(match a.clk_edge {
        None => 0,
        Some(ClkEdge::Rise) => 1,
        Some(ClkEdge::Fall) => 2,
    });
    enc_table(w, &a.sigma_rise);
    enc_table(w, &a.sigma_fall);
    w.u8(match a.out_edges {
        OutEdges::Both => 0,
        OutEdges::Rise => 1,
        OutEdges::Fall => 2,
    });
    w.s(&a.kind);
    w.s(&a.when);
    a.sdf_cond.iter().for_each(|s| w.s(s));
    for l in a.lvf_cell.iter().chain(&a.lvf_transition) {
        enc_lvf(w, l);
    }
    for r in &a.retain {
        w.u8(r.is_some() as u8);
        if let Some(r) = r {
            enc_table(w, &r.delay);
            enc_table(w, &r.slew);
            enc_lvf(w, &r.lvf);
        }
    }
}
fn dec_arc(r: &mut R) -> Option<Arc> {
    let mut a = Arc {
        related_pin: r.s()?,
        related_bus_pins: String::new(),
        kind: String::new(),
        when: String::new(),
        sdf_cond: Default::default(),
        retain: [None, None],
        sense: r.s()?,
        cell_rise: dec_table(r)?,
        cell_fall: dec_table(r)?,
        rise_transition: dec_table(r)?,
        fall_transition: dec_table(r)?,
        ccs: dec_ccs(r)?,
        ccs_declared: r.u8()? != 0,
        clk_edge: match r.u8()? {
            1 => Some(ClkEdge::Rise),
            2 => Some(ClkEdge::Fall),
            _ => None,
        },
        sigma_rise: dec_table(r)?,
        sigma_fall: dec_table(r)?,
        lvf_cell: Default::default(),
        lvf_transition: Default::default(),
        no_edges: false,
        // read LAST, as it is written: a struct literal's fields are evaluated in written order
        out_edges: match r.u8()? {
            1 => OutEdges::Rise,
            2 => OutEdges::Fall,
            _ => OutEdges::Both,
        },
    };
    a.kind = r.s()?;
    a.when = r.s()?;
    a.sdf_cond = [r.s()?, r.s()?];
    a.lvf_cell = [dec_lvf(r)?, dec_lvf(r)?];
    a.lvf_transition = [dec_lvf(r)?, dec_lvf(r)?];
    for e in &mut a.retain {
        if r.u8()? != 0 {
            *e = Some(Box::new(Retain { delay: dec_table(r)?, slew: dec_table(r)?, lvf: dec_lvf(r)? }));
        }
    }
    Some(a)
}

fn dir_u8(d: Dir) -> u8 {
    match d {
        Dir::In => 0,
        Dir::Out => 1,
        Dir::Inout => 2,
        Dir::Other => 3,
    }
}
fn u8_dir(v: u8) -> Option<Dir> {
    Some(match v {
        0 => Dir::In,
        1 => Dir::Out,
        2 => Dir::Inout,
        3 => Dir::Other,
        _ => return None,
    })
}

fn enc_pin(w: &mut W, p: &Pin) {
    w.s(&p.name);
    w.u8(dir_u8(p.direction));
    w.f64(p.capacitance);
    w.f64(p.cap_f);
    match &p.recv {
        Some(rc) => {
            w.u8(1);
            enc_recv(w, rc);
        }
        None => w.u8(0),
    }
    w.u8(p.clock as u8);
    match &p.function {
        Some(f) => {
            w.u8(1);
            w.s(f);
        }
        None => w.u8(0),
    }
    w.u64(p.setup.len() as u64);
    for c in &p.setup {
        enc_constraint(w, c);
    }
    w.u64(p.hold.len() as u64);
    for c in &p.hold {
        enc_constraint(w, c);
    }
    w.u64(p.recovery.len() as u64);
    for c in &p.recovery {
        enc_constraint(w, c);
    }
    w.u64(p.removal.len() as u64);
    for c in &p.removal {
        enc_constraint(w, c);
    }
    w.u64(p.arcs.len() as u64);
    for a in &p.arcs {
        enc_arc(w, a);
    }
    // after the arcs, where `dec_pin` reads them
    for c in [p.caps.rise_min, p.caps.rise_max, p.caps.fall_min, p.caps.fall_max] {
        w.f64(c);
    }
    w.u64(p.unmodelled_checks.len() as u64);
    for c in &p.unmodelled_checks {
        w.s(c);
    }
    for b in [p.is_reg_clk, p.is_reg_output, p.is_check_clk, p.clock_gate_enable, p.clock_gate_test] {
        w.u8(b as u8);
    }
    for paths in &p.clock_tree_paths {
        w.u64(paths.len() as u64);
        for a in paths {
            enc_arc(w, a);
        }
    }
    match &p.three_state {
        Some(t) => {
            w.u8(1);
            w.s(t);
        }
        None => w.u8(0),
    }
    for names in [&p.set_clr_from, &p.check_from] {
        w.u64(names.len() as u64);
        for n in names {
            w.s(n);
        }
    }
}
fn dec_pin(r: &mut R) -> Option<Pin> {
    let name = r.s()?;
    let direction = u8_dir(r.u8()?)?;
    let capacitance = r.f64()?;
    let cap_f = r.f64()?;
    let recv = match r.u8()? {
        0 => None,
        1 => Some(dec_recv(r)?),
        _ => return None,
    };
    let clock = r.u8()? != 0;
    let function = match r.u8()? {
        0 => None,
        1 => Some(r.s()?),
        _ => return None,
    };
    let ns = r.u64()? as usize;
    let mut setup = Vec::with_capacity(ns.min(1 << 12));
    for _ in 0..ns {
        setup.push(dec_constraint(r)?);
    }
    let nh = r.u64()? as usize;
    let mut hold = Vec::with_capacity(nh.min(1 << 12));
    for _ in 0..nh {
        hold.push(dec_constraint(r)?);
    }
    let nrc = r.u64()? as usize;
    let mut recovery = Vec::with_capacity(nrc.min(1 << 12));
    for _ in 0..nrc {
        recovery.push(dec_constraint(r)?);
    }
    let nrm = r.u64()? as usize;
    let mut removal = Vec::with_capacity(nrm.min(1 << 12));
    for _ in 0..nrm {
        removal.push(dec_constraint(r)?);
    }
    let na = r.u64()? as usize;
    let mut arcs = Vec::with_capacity(na.min(1 << 12));
    for _ in 0..na {
        arcs.push(dec_arc(r)?);
    }
    let caps = PinCaps { rise_min: r.f64()?, rise_max: r.f64()?, fall_min: r.f64()?, fall_max: r.f64()? };
    let mut unmodelled_checks = Vec::new();
    for _ in 0..r.u64()? {
        unmodelled_checks.push(r.s()?);
    }
    let (is_reg_clk, is_reg_output, is_check_clk) = (r.u8()? != 0, r.u8()? != 0, r.u8()? != 0);
    let (clock_gate_enable, clock_gate_test) = (r.u8()? != 0, r.u8()? != 0);
    let mut clock_tree_paths: [Vec<Arc>; 2] = [Vec::new(), Vec::new()];
    for paths in &mut clock_tree_paths {
        for _ in 0..r.u64()? {
            paths.push(dec_arc(r)?);
        }
    }
    let three_state = match r.u8()? {
        0 => None,
        _ => Some(r.s()?),
    };
    let mut names = || -> Option<Vec<String>> { (0..r.u64()?).map(|_| r.s()).collect() };
    let (set_clr_from, check_from) = (names()?, names()?);
    Some(Pin {
        name,
        direction,
        capacitance,
        caps,
        cap_f,
        recv,
        clock,
        clock_gate_enable,
        clock_gate_test,
        function,
        three_state,
        set_clr_from,
        clock_tree_paths,
        setup,
        hold,
        recovery,
        removal,
        arcs,
        unmodelled_checks,
        is_reg_clk,
        is_reg_output,
        is_check_clk,
        check_from,
    })
}

fn enc_cell(w: &mut W, c: &Cell) {
    w.s(&c.name);
    w.u64(c.pins.len() as u64);
    for (k, p) in &c.pins {
        w.s(k);
        enc_pin(w, p);
    }
    w.u8(c.is_seq as u8);
    match &c.clock_pin {
        Some(s) => {
            w.u8(1);
            w.s(s);
        }
        None => w.u8(0),
    }
    w.u64(c.async_reset_pins.len() as u64);
    for r in &c.async_reset_pins {
        w.s(r);
    }
    w.f64(c.leakage_w);
    w.f64(c.int_energy_j);
    match &c.cell_footprint {
        Some(s) => {
            w.u8(1);
            w.s(s);
        }
        None => w.u8(0),
    }
    w.f64(c.area);
    match &c.clock_gating {
        Some(s) => {
            w.u8(1);
            w.s(s);
        }
        None => w.u8(0),
    }
    w.u64(c.scan_pins.len() as u64);
    for (k, v) in &c.scan_pins {
        w.s(k);
        w.s(v);
    }
    w.u8(c.dont_use as u8);
    w.u8(c.is_macro as u8);
    w.u8(c.is_memory as u8);
    w.u8(c.is_pad as u8);
    w.u8(c.is_level_shifter as u8);
    match &c.seq_group {
        Some(g) => {
            w.u8(1);
            w.u8(g.latch as u8);
            w.s(&g.iq);
            w.s(&g.iqn);
            w.u64(g.attrs.len() as u64);
            for (k, v) in &g.attrs {
                w.s(k);
                w.s(v);
            }
        }
        None => w.u8(0),
    }
    w.u64(c.ports.len() as u64);
    for p in &c.ports {
        w.s(&p.name);
        w.u8(p.direction as u8);
        w.u8(p.pwr_gnd as u8);
        match p.bus {
            Some((from, to)) => {
                w.u8(1);
                w.u64(from as u64);
                w.u64(to as u64);
            }
            None => w.u8(0),
        }
        w.u64(p.size as u64);
    }
}
fn dec_cell(r: &mut R) -> Option<Cell> {
    let name = r.s()?;
    let np = r.u64()? as usize;
    let mut pins = BTreeMap::new();
    for _ in 0..np {
        let k = r.s()?;
        pins.insert(k, dec_pin(r)?);
    }
    let is_seq = r.u8()? != 0;
    let clock_pin = match r.u8()? {
        0 => None,
        1 => Some(r.s()?),
        _ => return None,
    };
    let mut async_reset_pins = Vec::new();
    for _ in 0..r.u64()? {
        async_reset_pins.push(r.s()?);
    }
    let leakage_w = r.f64()?;
    let int_energy_j = r.f64()?;
    let cell_footprint = match r.u8()? {
        0 => None,
        1 => Some(r.s()?),
        _ => return None,
    };
    let area = r.f64()?;
    let clock_gating = match r.u8()? {
        0 => None,
        1 => Some(r.s()?),
        _ => return None,
    };
    let mut scan_pins = BTreeMap::new();
    for _ in 0..r.u64()? {
        let k = r.s()?;
        scan_pins.insert(k, r.s()?);
    }
    let dont_use = r.u8()? != 0;
    let is_macro = r.u8()? != 0;
    let (is_memory, is_pad, is_level_shifter) = (r.u8()? != 0, r.u8()? != 0, r.u8()? != 0);
    let seq_group = match r.u8()? {
        0 => None,
        1 => {
            let latch = r.u8()? != 0;
            let (iq, iqn) = (r.s()?, r.s()?);
            let mut attrs = BTreeMap::new();
            for _ in 0..r.u64()? {
                let k = r.s()?;
                attrs.insert(k, r.s()?);
            }
            Some(crate::liberty::SeqGroup { latch, iq, iqn, attrs })
        }
        _ => return None,
    };
    let mut ports = Vec::new();
    for _ in 0..r.u64()? {
        use crate::liberty::PortDirection as D;
        let name = r.s()?;
        let direction = match r.u8()? {
            0 => D::Input,
            1 => D::Output,
            2 => D::Tristate,
            3 => D::Bidirect,
            4 => D::Internal,
            5 => D::Unknown,
            _ => return None,
        };
        let pwr_gnd = r.u8()? != 0;
        let bus = match r.u8()? {
            0 => None,
            1 => Some((r.u64()? as i64, r.u64()? as i64)),
            _ => return None,
        };
        let size = r.u64()? as u32;
        ports.push(crate::liberty::CellPort { name, direction, pwr_gnd, bus, size });
    }
    Some(Cell {
        name,
        pins,
        is_seq,
        clock_pin,
        leakage_w,
        int_energy_j,
        cell_footprint,
        area,
        async_reset_pins,
        clock_gating,
        scan_pins,
        dont_use,
        is_macro,
        is_memory,
        is_pad,
        is_level_shifter,
        // a cached file is one library: its cells carry their own thresholds only once merged
        thresholds: None,
        seq_group,
        ports,
    })
}

/// Serialize a `Lib` to the cache byte format (magic + version + payload).
pub fn encode(lib: &Lib) -> Vec<u8> {
    let mut w = W::default();
    w.b.extend_from_slice(MAGIC);
    w.f64(lib.voltage);
    w.f64(lib.units.time_s);
    w.f64(lib.units.cap_f);
    w.f64(lib.units.current_a);
    // Thresholds: without these here, a field parsed but not cached silently reverts to
    // the default on the SECOND load — working once and then quietly not.
    let t = &lib.thresholds;
    for v in [
        t.slew_lower_rise,
        t.slew_upper_rise,
        t.slew_lower_fall,
        t.slew_upper_fall,
        t.input_rise,
        t.input_fall,
        t.output_rise,
        t.output_fall,
        t.slew_derate,
    ] {
        w.f64(v);
    }
    w.u64(lib.libraries.len() as u64);
    for g in &lib.libraries {
        w.s(&g.name);
        for names in [&g.operating_conditions, &g.wire_loads, &g.wire_load_selections] {
            w.u64(names.len() as u64);
            for n in names {
                w.s(n);
            }
        }
    }
    w.u64(lib.cells.len() as u64);
    for (k, c) in &lib.cells {
        w.s(k);
        enc_cell(&mut w, c);
    }
    w.b
}

/// Deserialize a `Lib` from cache bytes. Returns `None` on any mismatch or malformed
/// input — the caller then treats it as a cache miss and re-parses (never a stale read).
pub fn decode(bytes: &[u8]) -> Option<Lib> {
    if bytes.len() < 4 || &bytes[0..4] != MAGIC {
        return None;
    }
    let mut r = R { b: bytes, i: 4 };
    let voltage = r.f64()?;
    let units = crate::liberty::LibUnits { time_s: r.f64()?, cap_f: r.f64()?, current_a: r.f64()? };
    let thresholds = crate::liberty::Thresholds {
        slew_lower_rise: r.f64()?,
        slew_upper_rise: r.f64()?,
        slew_lower_fall: r.f64()?,
        slew_upper_fall: r.f64()?,
        input_rise: r.f64()?,
        input_fall: r.f64()?,
        output_rise: r.f64()?,
        output_fall: r.f64()?,
        slew_derate: r.f64()?,
    };
    let n = r.u64()? as usize;
    let mut libraries = Vec::with_capacity(n.min(1 << 10)); // `n` is only as good as the file
    for _ in 0..n {
        let name = r.s()?;
        let mut names = || -> Option<Vec<String>> { (0..r.u64()?).map(|_| r.s()).collect() };
        let (operating_conditions, wire_loads, wire_load_selections) = (names()?, names()?, names()?);
        libraries.push(LibGroups { name, operating_conditions, wire_loads, wire_load_selections });
    }
    let n = r.u64()? as usize;
    let mut cells = BTreeMap::new();
    for _ in 0..n {
        let k = r.s()?;
        cells.insert(k, dec_cell(&mut r)?);
    }
    Some(Lib {
        cells,
        units,
        voltage,
        thresholds,
        libraries,
    })
}

// ── on-disk cache ────────────────────────────────────────────────────────────────

/// Resolve the cache directory, or `None` when disabled or there is no HOME. On by
/// default; disable with `VYGES_LIB_CACHE` set to a falsey value (`0`/`false`/`off`/`no`).
fn cache_dir() -> Option<PathBuf> {
    if let Some(v) = std::env::var_os("VYGES_LIB_CACHE") {
        let s = v.to_string_lossy().to_ascii_lowercase();
        if matches!(s.as_str(), "0" | "false" | "off" | "no" | "") {
            return None;
        }
    }
    let home = std::env::var_os("HOME")?;
    let dir = Path::new(&home)
        .join(".vyges")
        .join("cache")
        .join("liberty");
    std::fs::create_dir_all(&dir).ok()?;
    Some(dir)
}

/// Cache size cap in bytes — `VYGES_LIB_CACHE_MB` (default 512 MB).
fn cache_cap_bytes() -> u64 {
    std::env::var("VYGES_LIB_CACHE_MB")
        .ok()
        .and_then(|s| s.parse::<u64>().ok())
        .unwrap_or(512)
        .saturating_mul(1024 * 1024)
}

/// Keep the cache directory under `cap_bytes` by deleting oldest-written `.vlc`
/// entries first. Content-addressed entries are cheap to regenerate, so evicting the
/// oldest on overflow is a safe FIFO/LRU-ish bound. Best-effort; ignores errors.
fn prune_in(dir: &Path, cap_bytes: u64) {
    let Ok(rd) = std::fs::read_dir(dir) else {
        return;
    };
    let mut entries: Vec<(std::time::SystemTime, u64, PathBuf)> = Vec::new();
    let mut total: u64 = 0;
    for e in rd.flatten() {
        let p = e.path();
        if p.extension().and_then(|x| x.to_str()) != Some("vlc") {
            continue;
        }
        let Ok(md) = e.metadata() else { continue };
        let sz = md.len();
        total = total.saturating_add(sz);
        entries.push((md.modified().unwrap_or(std::time::UNIX_EPOCH), sz, p));
    }
    if total <= cap_bytes {
        return;
    }
    entries.sort_by_key(|(t, _, _)| *t); // oldest first
    for (_, sz, p) in entries {
        if total <= cap_bytes {
            break;
        }
        if std::fs::remove_file(&p).is_ok() {
            total = total.saturating_sub(sz);
        }
    }
}

/// The entry's file, named with the format tag: two loom versions sharing the cache keep one
/// entry each instead of overwriting each other's (each then read the other's as a miss, so both
/// re-parsed on every alternate run). An old version's entries are evicted by the size cap.
fn entry_path(dir: &Path, key: (u64, u64, bool)) -> PathBuf {
    let tag = String::from_utf8_lossy(MAGIC);
    dir.join(format!("{:016x}-{}-{}-{tag}.vlc", key.0, key.1, key.2 as u8))
}

/// Look up a cached `Lib` for `key` in `dir`. `None` = miss (or corrupt/old-format).
pub fn disk_get_in(dir: &Path, key: (u64, u64, bool)) -> Option<Lib> {
    let bytes = std::fs::read(entry_path(dir, key)).ok()?;
    decode(&bytes)
}

/// Persist `lib` under `key` in `dir` (write-to-temp + atomic rename). Best-effort.
pub fn disk_put_in(dir: &Path, key: (u64, u64, bool), lib: &Lib) {
    let bytes = encode(lib);
    let tmp = dir.join(format!(".tmp-{}-{:016x}", std::process::id(), key.0));
    if std::fs::write(&tmp, &bytes).is_ok() && std::fs::rename(&tmp, entry_path(dir, key)).is_err()
    {
        let _ = std::fs::remove_file(&tmp);
    }
}

/// Disk lookup (default-on; `None` if disabled or a miss).
pub fn disk_get(key: (u64, u64, bool)) -> Option<Lib> {
    disk_get_in(&cache_dir()?, key)
}

/// Disk store (default-on; no-op if disabled). Prunes to the size cap after writing.
pub fn disk_put(key: (u64, u64, bool), lib: &Lib) {
    if let Some(dir) = cache_dir() {
        disk_put_in(&dir, key, lib);
        prune_in(&dir, cache_cap_bytes());
    }
}

#[cfg(kani)]
#[path = "proofs/libcache.rs"]
mod proofs;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::liberty::LibOpts;

    const LIB: &str = r#"
library (demo) {
  capacitive_load_unit (1, pf);
  cell (INV) {
    pin (A) {
      direction : input; capacitance : 0.004;
      receiver_capacitance () { receiver_capacitance1_rise (t) { values("0.001, 0.002"); } }
    }
    pin (Y) {
      direction : output;
      timing () {
        related_pin : "A";
        cell_rise (t) { values("0.1, 0.2"); }
        output_current_rise () {
          vector (v) { index_1("0.01"); index_2("0.005"); index_3("0.0, 0.1"); values("0.0, 0.5"); }
        }
      }
    }
  }
}
"#;

    /// A sequential arc's launching clock edge must survive the cache. Dropping it here
    /// would make the arc combinational again on any WARM-cache run, and the timer would
    /// go back to letting either clock edge launch a flop — silently, and only sometimes,
    /// which is the worst shape a correctness bug can have.
    #[test]
    fn a_sequential_arcs_clock_edge_survives_the_cache() {
        const SEQ: &str = r#"
library (seqdemo) {
  capacitive_load_unit (1, pf);
  lu_table_template (t) { variable_1 : input_net_transition; index_1 ("0.1, 0.2"); }
  cell (DFF) {
    pin (CLK) { direction : input; clock : true; capacitance : 0.001; }
    pin (Q) {
      direction : output;
      timing () { related_pin : "CLK"; timing_type : rising_edge;
        cell_rise (t) { values("0.1, 0.2"); } }
    }
  }
  cell (DFFN) {
    pin (CLK) { direction : input; clock : true; capacitance : 0.001; }
    pin (Q) {
      direction : output;
      timing () { related_pin : "CLK"; timing_type : falling_edge;
        cell_rise (t) { values("0.1, 0.2"); } }
    }
  }
  cell (BUF) {
    pin (A) { direction : input; capacitance : 0.001; }
    pin (X) {
      direction : output;
      timing () { related_pin : "A"; cell_rise (t) { values("0.1, 0.2"); } }
    }
  }
}
"#;
        let edge = |l: &Lib, cell: &str, pin: &str| l.cells[cell].pins[pin].arcs[0].clk_edge;
        let lib = Lib::parse(SEQ).unwrap();
        // parsed at all — `timing_sense` cannot supply this, these arcs declare none
        assert_eq!(edge(&lib, "DFF", "Q"), Some(ClkEdge::Rise));
        assert_eq!(edge(&lib, "DFFN", "Q"), Some(ClkEdge::Fall));
        assert_eq!(edge(&lib, "BUF", "X"), None, "a combinational arc has no clock edge");

        let back = decode(&encode(&lib)).expect("decode");
        assert_eq!(edge(&back, "DFF", "Q"), Some(ClkEdge::Rise));
        assert_eq!(edge(&back, "DFFN", "Q"), Some(ClkEdge::Fall));
        assert_eq!(edge(&back, "BUF", "X"), None);
    }

    /// A CHECK's clock edge and related pin survive the cache, as an arc's edge does: a
    /// negative-edge register read back as rising would be checked half a period wrong, and
    /// only on a warm cache.
    #[test]
    fn a_checks_clock_edge_and_related_pin_survive_the_cache() {
        const NEG: &str = r#"
library (neg) {
  capacitive_load_unit (1, pf);
  cell (DFFN) {
    pin (CLK) { direction : input; clock : true; capacitance : 0.001; }
    pin (D) {
      direction : input; capacitance : 0.001;
      timing () { related_pin : "CLK"; timing_type : setup_falling; rise_constraint (s) { values ("0.05"); } }
      timing () { related_pin : "CLK"; timing_type : hold_falling; rise_constraint (s) { values ("0.02"); } }
    }
  }
}
"#;
        let lib = Lib::parse(NEG).unwrap();
        let back = decode(&encode(&lib)).expect("decode");
        for l in [&lib, &back] {
            let d = &l.cells["DFFN"].pins["D"];
            assert_eq!((d.setup[0].clk_edge, d.setup[0].related_pin.as_str()), (ClkEdge::Fall, "CLK"));
            assert_eq!((d.hold[0].clk_edge, d.hold[0].related_pin.as_str()), (ClkEdge::Fall, "CLK"));
        }
    }

    #[test]
    fn codec_round_trips_byte_stable() {
        let lib = Lib::parse(LIB).unwrap();
        let bytes = encode(&lib);
        let back = decode(&bytes).expect("decode");
        // encode∘decode is the identity on bytes → lossless round-trip.
        assert_eq!(bytes, encode(&back));
        assert_eq!(back.cells.len(), lib.cells.len());
        for (cn, c) in &lib.cells {
            assert!(!c.ports.is_empty(), "{cn} lists its ports");
            assert_eq!(back.cells[cn].ports, c.ports, "{cn} ports lost across the cache");
        }
        assert!((back.voltage - lib.voltage).abs() < 1e-12);
        assert_eq!(back.libraries, lib.libraries);
        assert_eq!(back.units, lib.units, "units lost across the cache");
        // Thresholds must survive the cache. A field parsed but not encoded works on the
        // FIRST load and silently reverts to the default on every one after — the worst
        // shape of bug, because it passes any test that parses and uses in one breath.
        assert_eq!(
            back.thresholds, lib.thresholds,
            "thresholds lost across the cache"
        );
        // recovery/removal likewise: an async pin whose checks vanish on the second
        // load leaves the design silently unchecked, which is worse than not caching.
        for (cn, c) in &lib.cells {
            for (pn, p) in &c.pins {
                let b = &back.cells[cn].pins[pn];
                assert_eq!(
                    b.recovery.len(),
                    p.recovery.len(),
                    "{cn}/{pn} recovery lost"
                );
                assert_eq!(b.removal.len(), p.removal.len(), "{cn}/{pn} removal lost");
            }
        }
    }

    /// A clock gate's enable and test-enable pin flags survive the cache: a flag parsed but not
    /// encoded is right on the first load and lost on every one after.
    #[test]
    fn clock_gate_pin_flags_survive_the_cache() {
        let lib = Lib::parse(
            "library(k) { cell (CG) { clock_gating_integrated_cell : latch_posedge;\n\
             pin (CLK) { direction : input; clock : true; clock_gate_clock_pin : true; }\n\
             pin (E) { direction : input; clock_gate_enable_pin : true; }\n\
             pin (TE) { direction : input; clock_gate_test_pin : true; }\n\
             pin (GCLK) { direction : output; clock_gate_out_pin : true; } } }",
        )
        .unwrap();
        let back = decode(&encode(&lib)).expect("decode");
        let p = &back.cells["CG"].pins;
        assert!(p["TE"].clock_gate_test && !p["TE"].clock_gate_enable);
        assert!(p["E"].clock_gate_enable && !p["E"].clock_gate_test);
    }

    /// A pin's `three_state`, `set_clr_from` and `check_from` survive the cache. Decoded as empty, a
    /// tri-state pin read as always driving: a pad with its data input tied low was a constant 0
    /// on every load after the first, and nothing through it was timed.
    #[test]
    fn three_state_and_pin_name_lists_survive_the_cache() {
        let lib = Lib::parse(
            "library(k) { cell (P) {\n\
             pin (A) { direction : input; }\n\
             pin (OE) { direction : input; }\n\
             pin (PAD) { direction : inout; function : \"A\"; three_state : \"!OE\"; } }\n\
             cell (R) { ff (IQ, IQN) { clocked_on : \"CK\"; next_state : \"D\"; clear : \"!RN\"; }\n\
             pin (CK) { direction : input; clock : true; }\n\
             pin (D) { direction : input;\n\
               timing () { related_pin : \"CK\"; timing_type : setup_rising; rise_constraint (scalar) { values (\"0.1\"); } } }\n\
             pin (RN) { direction : input; }\n\
             pin (Q) { direction : output; function : \"IQ\";\n\
               timing () { related_pin : \"RN\"; timing_type : clear; timing_sense : positive_unate; cell_fall (scalar) { values (\"0.1\"); } } } } }",
        )
        .unwrap();
        let back = decode(&encode(&lib)).expect("decode");
        for (c, p) in [("P", "PAD"), ("R", "D"), ("R", "Q")] {
            let (a, b) = (&lib.cells[c].pins[p], &back.cells[c].pins[p]);
            assert_eq!(a.three_state, b.three_state, "{c}/{p} three_state");
            assert_eq!(a.set_clr_from, b.set_clr_from, "{c}/{p} set_clr_from");
            assert_eq!(a.check_from, b.check_from, "{c}/{p} check_from");
        }
        assert_eq!(back.cells["P"].pins["PAD"].three_state(), Some("!OE"));
        assert!(!lib.cells["R"].pins["Q"].set_clr_from.is_empty() && !lib.cells["R"].pins["D"].check_from.is_empty(), "the lists under test are not empty");
    }

    /// The cell kinds a filter reads (`is_memory`, `is_pad`, `is_level_shifter`) survive the cache.
    #[test]
    fn cell_kind_flags_survive_the_cache() {
        let lib = Lib::parse(
            "library(k) { cell (M) { memory () { type : ram; } pin (A) { direction : input; } }\n\
             cell (P) { pad_cell : true; pin (A) { direction : input; } }\n\
             cell (L) { is_level_shifter : true; pin (A) { direction : input; } } }",
        )
        .unwrap();
        let back = decode(&encode(&lib)).expect("decode");
        let f = |n: &str| (back.cells[n].is_memory, back.cells[n].is_pad, back.cells[n].is_level_shifter);
        assert_eq!((f("M"), f("P"), f("L")), ((true, false, false), (false, true, false), (false, false, true)));
    }

    #[test]
    fn a_damaged_count_is_a_miss_not_a_crash() {
        // the library count follows the magic and thirteen numbers
        let mut b = encode(&Lib::parse(&big_lib(1)).unwrap());
        let at = 4 + 13 * 8;
        assert!(decode(&b).is_some());
        b[at..at + 8].copy_from_slice(&u64::MAX.to_le_bytes());
        assert!(decode(&b).is_none());
    }

    #[test]
    fn decode_rejects_bad_magic_and_truncation() {
        assert!(decode(b"").is_none());
        assert!(decode(b"XXXX").is_none());
        let mut bytes = encode(&Lib::parse(LIB).unwrap());
        bytes.truncate(bytes.len() - 4); // chop a float → malformed
        assert!(decode(&bytes).is_none());
    }

    // Generate a large synthetic NLDM library: `cells` cells, each with a 7×7-table
    // delay arc — the shape and float-parsing cost of a real corner lib.
    fn big_lib(cells: usize) -> String {
        let idx = "0.01, 0.02, 0.04, 0.08, 0.16, 0.32, 0.64";
        let table = |name: &str, base: f64| {
            let mut t = format!(
                "        {name} (t) {{ index_1(\"{idx}\"); index_2(\"{idx}\");\n          values("
            );
            let rows: Vec<String> = (0..7)
                .map(|i| {
                    let r: Vec<String> = (0..7)
                        .map(|j| format!("{:.5}", base + i as f64 * 0.011 + j as f64 * 0.003))
                        .collect();
                    format!("\"{}\"", r.join(", "))
                })
                .collect();
            t.push_str(&rows.join(", "));
            t.push_str("); }\n");
            t
        };
        let mut s = String::from("library (big) {\n  capacitive_load_unit (1, pf);\n");
        for k in 0..cells {
            s.push_str(&format!(
                "  cell (CELL{k}) {{\n    cell_leakage_power : 1.0;\n"
            ));
            s.push_str("    pin (A) { direction : input; capacitance : 0.002; }\n");
            s.push_str(
                "    pin (Y) { direction : output;\n      timing () { related_pin : \"A\";\n",
            );
            s.push_str(&table("cell_rise", 0.10));
            s.push_str(&table("cell_fall", 0.12));
            s.push_str(&table("rise_transition", 0.03));
            s.push_str(&table("fall_transition", 0.04));
            s.push_str("      }\n    }\n  }\n");
        }
        s.push_str("}\n");
        s
    }

    #[test]
    #[ignore = "benchmark; run with: cargo test --release --lib bench_decode_vs_parse -- --ignored --nocapture"]
    fn bench_decode_vs_parse() {
        use std::time::Instant;
        let text = big_lib(2000);
        let bytes = encode(&Lib::parse(&text).unwrap());
        println!(
            "\nlib text {} KB → cache {} KB",
            text.len() / 1024,
            bytes.len() / 1024
        );
        let reps = 5;
        let mut t_parse = std::time::Duration::MAX;
        let mut t_decode = std::time::Duration::MAX;
        for _ in 0..reps {
            let a = Instant::now();
            let l = Lib::parse(&text).unwrap();
            t_parse = t_parse.min(a.elapsed());
            std::hint::black_box(l);
            let b = Instant::now();
            let l2 = decode(&bytes).unwrap();
            t_decode = t_decode.min(b.elapsed());
            std::hint::black_box(l2);
        }
        let sp = t_parse.as_secs_f64() * 1e3;
        let sd = t_decode.as_secs_f64() * 1e3;
        println!(
            "parse: {sp:.2} ms   decode: {sd:.2} ms   speedup: {:.1}×\n",
            sp / sd
        );
        assert!(sd < sp, "decode should beat re-parse");
    }

    #[test]
    fn disk_put_get_round_trips_in_dir() {
        let lib = Lib::parse(LIB).unwrap();
        let key = (0xabc_1234u64, LIB.len() as u64, false);
        let dir = std::env::temp_dir().join(format!("vyges_libcache_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();

        assert!(disk_get_in(&dir, key).is_none()); // cold miss
        disk_put_in(&dir, key, &lib);
        let got = disk_get_in(&dir, key).expect("hit after put");
        assert_eq!(got.cells.len(), lib.cells.len());
        // key includes skip_ccs → the NLDM variant is a different entry
        let nldm_key = (key.0, key.1, true);
        assert!(disk_get_in(&dir, nldm_key).is_none());
        disk_put_in(
            &dir,
            nldm_key,
            &Lib::parse_opts(LIB, LibOpts { skip_ccs: true }).unwrap(),
        );
        assert!(disk_get_in(&dir, nldm_key).is_some());

        std::fs::remove_dir_all(&dir).ok();
    }

    /// An older loom's entry for the same library sits beside this version's, under its own
    /// tag: neither overwrites the other, and an old-format file is never read as this one.
    #[test]
    fn another_format_version_keeps_its_own_entry() {
        let lib = Lib::parse(LIB).unwrap();
        let key = (0xdef_5678u64, LIB.len() as u64, false);
        let dir = std::env::temp_dir().join(format!("vyges_libcache_tag_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let old = dir.join(format!("{:016x}-{}-0-VLCL.vlc", key.0, key.1));
        std::fs::write(&old, b"VLCLold-format-bytes").unwrap();
        assert!(disk_get_in(&dir, key).is_none());
        disk_put_in(&dir, key, &lib);
        assert!(disk_get_in(&dir, key).is_some());
        assert_eq!(std::fs::read(&old).unwrap(), b"VLCLold-format-bytes");
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn prune_bounds_cache_size() {
        let lib = Lib::parse(LIB).unwrap();
        let one = encode(&lib).len() as u64;
        let dir = std::env::temp_dir().join(format!("vyges_libcache_prune_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for i in 0..6u64 {
            disk_put_in(&dir, (i, LIB.len() as u64, false), &lib);
        }
        // Cap at ~3 entries → prune must bring the directory back under the cap.
        let cap = one * 3 + one / 2;
        prune_in(&dir, cap);
        let total: u64 = std::fs::read_dir(&dir)
            .unwrap()
            .flatten()
            .filter(|e| e.path().extension().and_then(|x| x.to_str()) == Some("vlc"))
            .map(|e| e.metadata().unwrap().len())
            .sum();
        assert!(total <= cap, "pruned total {total} must be <= cap {cap}");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// Every LVF table survives the cache, early and late apart: a warm-cache run must time a
    /// setup path with the same late sigma as a cold one.
    #[test]
    fn lvf_early_late_tables_survive_the_cache() {
        let lib = Lib::parse(include_str!("../tests/fixtures/lvf_early_late.lib")).unwrap();
        let back = decode(&encode(&lib)).expect("decode");
        let v = |t: &Table| t.values.clone();
        for (cell, pin) in [("BUFL", "Z"), ("DFFL", "Q")] {
            let (a, b) = (&lib.cells[cell].pins[pin].arcs[0], &back.cells[cell].pins[pin].arcs[0]);
            for (x, y) in a.lvf_cell.iter().chain(&a.lvf_transition).zip(b.lvf_cell.iter().chain(&b.lvf_transition)) {
                assert_eq!(v(&x.sigma_early), v(&y.sigma_early));
                assert_eq!(v(&x.sigma_late), v(&y.sigma_late));
                assert_eq!(v(&x.std_dev), v(&y.std_dev));
                assert_eq!(v(&x.mean_shift), v(&y.mean_shift));
                assert_eq!(v(&x.skewness), v(&y.skewness));
            }
        }
        let (k, kb) = (&lib.cells["DFFL"].pins["D"].setup[0], &back.cells["DFFL"].pins["D"].setup[0]);
        assert_eq!(v(&k.lvf[0].sigma_late), v(&kb.lvf[0].sigma_late));
        assert!(!kb.lvf[0].sigma_late.values.is_empty());
    }
}

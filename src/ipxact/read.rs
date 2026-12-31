//! The IP-XACT reader: a component document to a [`Component`].

use super::xml::{self, Element};
use super::{
    expr, from_word, Access, AddressBlock, Bound, Component, Direction, Extra, Field, IpxactError, MemoryMap, Mode,
    NamedValue, Note, OnRead, OnWrite, Parameter, Port, Range, Register, Usage, MODES, ON_READ, ON_WRITE, VYGES_NS,
};
use std::collections::HashMap;

/// More registers than any real block; a file asking for more has a wrong array size.
const MAX_REGISTERS: usize = 100_000;
/// Register files inside register files.
const MAX_FILES: usize = 16;

/// Reads a component from a file.
pub fn load(path: &str) -> Result<(Component, Vec<Note>), IpxactError> {
    let bytes = std::fs::read(path).map_err(|e| IpxactError(format!("{path}: {e}")))?;
    let root = xml::parse_bytes(&bytes).map_err(|e| IpxactError(format!("{path}: {e}")))?;
    component(&root).map_err(|e| IpxactError(format!("{path}: {}", e.0)))
}

/// Reads a component from its text.
pub fn read(text: &str) -> Result<(Component, Vec<Note>), IpxactError> {
    component(&xml::parse(text).map_err(IpxactError)?)
}

fn component(root: &Element) -> Result<(Component, Vec<Note>), IpxactError> {
    let ns = root.own_namespace().unwrap_or_default();
    if !(ns.contains("/IPXACT/") || ns.contains("/SPIRIT/")) {
        return Err(IpxactError(format!("not an IP-XACT file (namespace '{ns}')")));
    }
    if root.name != "component" {
        return Err(IpxactError(format!("a {} document; only components are read", root.name)));
    }
    let own = |name: &str| root.text_of(name).unwrap_or_default().to_string();
    let mut r = Reader {
        values: HashMap::new(),
        notes: Vec::new(),
        extension: root.prefix_for(VYGES_NS).unwrap_or_default().to_string(),
    };
    let parameters = r.parameters(root);
    let mut c = Component {
        vendor: own("vendor"),
        library: own("library"),
        name: own("name"),
        version: own("version"),
        description: own("description"),
        parameters,
        ..Component::default()
    };
    if c.name.is_empty() {
        return Err(IpxactError("the component has no name".into()));
    }
    for p in root.at(&["model", "ports"]).into_iter().flat_map(|p| p.all("port")) {
        c.ports.extend(r.port(p));
    }
    for m in root.child("memoryMaps").into_iter().flat_map(|m| m.all("memoryMap")) {
        let map = r.memory_map(m)?;
        c.memory_maps.push(map);
    }
    for (name, what) in [
        ("busInterfaces", "bus interfaces"),
        ("indirectInterfaces", "indirect interfaces"),
        ("addressSpaces", "address spaces"),
        ("fileSets", "file sets"),
    ] {
        let n = root.child(name).map_or(0, |e| e.children.len());
        if n > 0 {
            r.note("component", format!("{n} {what} not read"));
        }
    }
    Ok((c, r.notes))
}

struct Reader {
    /// Parameter id to its number, for those that have one.
    values: HashMap<String, i128>,
    notes: Vec<Note>,
    /// The prefix of our own extension elements in this file.
    extension: String,
}

/// Where a register stands: its block's defaults and the register files around it.
#[derive(Clone)]
struct Place<'p> {
    prefix: String,
    /// In address units.
    offset: u64,
    access: Access,
    volatile: bool,
    unit: u64,
    block: &'p str,
    depth: usize,
}

impl Reader {
    fn note(&mut self, at: &str, what: impl Into<String>) {
        self.notes.push(Note::new(at, what));
    }

    fn evaluate(&self, text: &str) -> Result<i128, String> {
        expr::evaluate(text, &|name| self.values.get(name).copied())
    }

    /// A number that must be there and fit; the message names the place.
    fn need<T: TryFrom<i128>>(&self, e: &Element, name: &str, at: &str) -> Result<T, IpxactError> {
        let fail = |why: String| IpxactError(format!("line {}: {at}: {name}: {why}", e.line));
        let text = e.text_of(name).ok_or_else(|| fail("missing".into()))?;
        let v = self.evaluate(text).map_err(fail)?;
        T::try_from(v).map_err(|_| IpxactError(format!("line {}: {at}: {name}: {v} is out of range", e.line)))
    }

    /// The component's parameters, then the RTL module's that are not among them.
    fn parameters(&mut self, root: &Element) -> Vec<Parameter> {
        let model = root.child("model");
        let module = model.and_then(|m| m.child("instantiations")).into_iter().flat_map(|i| {
            i.all("componentInstantiation").filter_map(|c| c.child("moduleParameters"))
        });
        let mut found: Vec<&Element> = Vec::new();
        found.extend(root.child("parameters").into_iter().flat_map(|p| p.all("parameter")));
        found.extend(module.flat_map(|p| p.all("moduleParameter")));
        found.extend(model.and_then(|m| m.child("modelParameters")).into_iter().flat_map(|p| p.all("modelParameter")));

        let mut out: Vec<Parameter> = Vec::new();
        for e in found {
            let value = e.child("value");
            let id = e.attr("parameterId").or(value.and_then(|v| v.attr("id")));
            let name = e.text_of("name").or(id).unwrap_or_default();
            if name.is_empty() || out.iter().any(|p| p.name == name) {
                continue;
            }
            out.push(Parameter {
                name: name.into(),
                id: id.unwrap_or(name).into(),
                kind: e.attr("type").or(e.attr("dataType")).unwrap_or_default().into(),
                value: value.map(|v| v.text.trim()).unwrap_or_default().into(),
                description: e.text_of("description").unwrap_or_default().into(),
            });
        }
        self.values = settle(&out);
        out
    }

    fn port(&mut self, e: &Element) -> Option<Port> {
        let name = e.text_of("name").unwrap_or_default();
        let Some(wire) = e.child("wire") else {
            self.note(name, "not a wire (transactional or structured port), left out");
            return None;
        };
        let direction = match wire.text_of("direction") {
            Some("in") => Direction::In,
            Some("out") => Direction::Out,
            Some("inout") => Direction::InOut,
            other => {
                self.note(name, format!("direction '{}', left out", other.unwrap_or_default()));
                return None;
            }
        };
        // 2014 has <vectors><vector>, 2009 a single <vector>
        let mut ranges = Vec::new();
        for v in wire.child("vectors").unwrap_or(wire).all("vector") {
            let bound = |side: &str| {
                let text = v.text_of(side).unwrap_or("0").to_string();
                let value = self.evaluate(&text).ok();
                Bound { text, value }
            };
            ranges.push(Range { left: bound("left"), right: bound("right") });
        }
        if e.child("arrays").or(wire.child("arrays")).is_some() {
            self.note(name, "array dimensions not read");
        }
        let kind = wire.at(&["wireTypeDefs", "wireTypeDef"]).and_then(|t| t.text_of("typeName"));
        Some(Port {
            name: name.into(),
            direction,
            ranges,
            type_name: kind.unwrap_or_default().into(),
            description: e.text_of("description").unwrap_or_default().into(),
        })
    }

    fn memory_map(&mut self, e: &Element) -> Result<MemoryMap, IpxactError> {
        let name = e.text_of("name").unwrap_or_default();
        let unit = match e.child("addressUnitBits") {
            Some(_) => self.need::<u64>(e, "addressUnitBits", name)?,
            None => 8,
        };
        if unit == 0 || unit % 8 != 0 {
            return Err(IpxactError(format!("line {}: {name}: address units of {unit} bits", e.line)));
        }
        let mut map = MemoryMap {
            name: name.into(),
            description: e.text_of("description").unwrap_or_default().into(),
            blocks: Vec::new(),
        };
        for c in &e.children {
            match c.name.as_str() {
                "addressBlock" => {
                    let base = self.need(c, "baseAddress", c.text_of("name").unwrap_or("addressBlock"))?;
                    map.blocks.push(self.block(c, base, unit)?);
                }
                "bank" => self.bank(c, unit, &mut map.blocks)?,
                "subspaceMap" | "memoryRemap" => {
                    self.note(c.text_of("name").unwrap_or(name), format!("{} not read", c.name));
                }
                _ => {}
            }
        }
        Ok(map)
    }

    /// A serial bank: its blocks follow one another from the bank's base address.
    fn bank(&mut self, e: &Element, unit: u64, blocks: &mut Vec<AddressBlock>) -> Result<(), IpxactError> {
        let name = e.text_of("name").unwrap_or("bank");
        if e.attr("bankAlignment") != Some("serial") {
            self.note(name, "a parallel bank, not read");
            return Ok(());
        }
        let mut base: u64 = self.need(e, "baseAddress", name)?;
        for c in &e.children {
            match c.name.as_str() {
                "addressBlock" => {
                    let block = self.block(c, base, unit)?;
                    // whole address units again, for the next block
                    base = base.checked_add(block.range / (unit / 8)).ok_or_else(|| too_far(c, name))?;
                    blocks.push(block);
                }
                "bank" | "subspaceMap" => self.note(name, format!("a {} inside a bank, not read", c.name)),
                _ => {}
            }
        }
        Ok(())
    }

    /// `base` is in address units of `unit` bits.
    fn block(&mut self, e: &Element, base: u64, unit: u64) -> Result<AddressBlock, IpxactError> {
        let name = e.text_of("name").unwrap_or("addressBlock");
        let bytes = |v: u64| v.checked_mul(unit / 8).ok_or_else(|| too_far(e, name));
        let mut b = AddressBlock {
            name: name.into(),
            description: e.text_of("description").unwrap_or_default().into(),
            base: bytes(base)?,
            range: bytes(self.need(e, "range", name)?)?,
            width: self.need(e, "width", name)?,
            usage: match e.text_of("usage") {
                Some("memory") => Usage::Memory,
                Some("reserved") => Usage::Reserved,
                _ => Usage::Register,
            },
            access: self.access(e, Access::default(), name),
            registers: Vec::new(),
        };
        let place = Place {
            prefix: String::new(),
            offset: 0,
            access: b.access,
            volatile: e.text_of("volatile") == Some("true"),
            unit,
            block: name,
            depth: 0,
        };
        self.registers(e, &place, &mut b.registers)?;
        Ok(b)
    }

    /// The registers and register files directly inside `e`.
    fn registers(&mut self, e: &Element, place: &Place, out: &mut Vec<Register>) -> Result<(), IpxactError> {
        if place.depth > MAX_FILES {
            return Err(IpxactError(format!("line {}: register files nested too deeply", e.line)));
        }
        for c in e.children.iter().filter(|c| c.prefix == e.prefix) {
            let is_file = match c.name.as_str() {
                "register" => false,
                "registerFile" => true,
                _ => continue,
            };
            let name = format!("{}{}", place.prefix, c.text_of("name").unwrap_or_default());
            let offset: u64 = self.need(c, "addressOffset", &name)?;
            let bits = |units: u64| units.checked_mul(place.unit);
            // one element of an array takes the register's size, or the file's range
            let size: u64 = self.need(c, if is_file { "range" } else { "size" }, &name)?;
            let step = if is_file { size } else { size.div_ceil(place.unit) };
            let (indices, stride) = self.array(c, step, &name)?;
            for (i, index) in indices.iter().enumerate() {
                let here = stride
                    .checked_mul(i as u64)
                    .and_then(|s| s.checked_add(offset))
                    .and_then(|s| s.checked_add(place.offset))
                    .filter(|s| bits(*s).is_some())
                    .ok_or_else(|| too_far(c, &name))?;
                if out.len() >= MAX_REGISTERS {
                    return Err(IpxactError(format!("{}: more than {MAX_REGISTERS} registers", place.block)));
                }
                if is_file {
                    let inner = Place {
                        prefix: format!("{name}{index}_"),
                        offset: here,
                        access: self.access(c, place.access, &name),
                        depth: place.depth + 1,
                        ..place.clone()
                    };
                    self.registers(c, &inner, out)?;
                } else {
                    let size = u32::try_from(size).map_err(|_| too_far(c, &name))?;
                    let mut r = self.register(c, place, format!("{name}{index}"), size)?;
                    r.offset = here * (place.unit / 8);
                    out.push(r);
                }
            }
            if indices.is_empty() {
                self.note(&name, "an array of no elements");
            }
        }
        Ok(())
    }

    /// The name endings of an array's elements (`_0`, `_1`, …; one empty ending when it is none) and the
    /// distance between two elements.
    fn array(&self, e: &Element, step: u64, name: &str) -> Result<(Vec<String>, u64), IpxactError> {
        // 2022 has <array><dim/><stride/></array>, before it <dim> stood alone
        let holder = e.child("array").unwrap_or(e);
        let mut endings = vec![String::new()];
        for d in holder.all("dim") {
            let fail = |why: String| IpxactError(format!("line {}: {name}: dim: {why}", d.line));
            let n = self.evaluate(d.text.trim()).map_err(fail)?;
            let total = usize::try_from(n).ok().and_then(|n| n.checked_mul(endings.len()));
            let n = match total {
                Some(t) if t <= MAX_REGISTERS => n,
                _ => return Err(fail(format!("{n} elements"))),
            };
            endings = endings.iter().flat_map(|a| (0..n).map(move |i| format!("{a}_{i}"))).collect();
        }
        let stride = if holder.child("stride").is_some() { self.need(holder, "stride", name)? } else { step };
        Ok((endings, stride))
    }

    fn register(&mut self, e: &Element, place: &Place, name: String, size: u32) -> Result<Register, IpxactError> {
        let access = self.access(e, place.access, &name);
        let volatile = e.text_of("volatile").map_or(place.volatile, |v| v == "true");
        let mut r = Register {
            description: e.text_of("description").unwrap_or_default().into(),
            size,
            volatile,
            extra: self.extra(e, "register"),
            ..Register::default()
        };
        for f in e.all("field") {
            let field = self.field(f, access, &name)?;
            r.fields.push(field);
        }
        r.fields.sort_by_key(|f| f.lsb);
        // before 2014 the reset belongs to the register
        if let Some(reset) = e.child("reset") {
            let value: u128 = self.need(reset, "value", &name)?;
            for f in r.fields.iter_mut().filter(|f| f.reset.is_none()) {
                f.reset = Some(slice(value, f.lsb, f.width));
            }
            if r.fields.is_empty() {
                r.fields.push(whole(&name, size, access, Some(value)));
            }
        }
        if e.child("alternateRegisters").is_some() {
            self.note(&name, "alternate registers at the same address not read");
        }
        let mut each = r.fields.iter().filter(|f| !f.reserved).map(|f| f.access);
        r.access = match each.next() {
            None => Some(access),
            Some(first) => each.all(|a| a == first).then_some(first),
        };
        r.name = name;
        Ok(r)
    }

    fn field(&mut self, e: &Element, inherited: Access, register: &str) -> Result<Field, IpxactError> {
        let name = e.text_of("name").unwrap_or_default();
        let at = format!("{register}.{name}");
        let width: u32 = self.need(e, "bitWidth", &at)?;
        let mut f = Field {
            name: name.into(),
            description: e.text_of("description").unwrap_or_default().into(),
            lsb: self.need(e, "bitOffset", &at)?,
            width,
            access: self.access(e, inherited, &at),
            reserved: e.text_of("reserved").is_some_and(|v| matches!(v, "true" | "1")),
            extra: self.extra(e, "field"),
            ..Field::default()
        };
        // the reset without a type of its own is the hardware reset
        let mut resets = e.child("resets").into_iter().flat_map(|r| r.all("reset"));
        if let Some(reset) = resets.find(|r| matches!(r.attr("resetTypeRef"), None | Some("HARD"))) {
            f.reset = Some(self.need(reset, "value", &at)?);
            if reset.child("mask").is_some() {
                self.note(&at, "reset mask not read");
            }
        }
        // 2009: <values><value> in some writers' files, <enumeratedValues> in the standard
        for v in e.child("enumeratedValues").into_iter().flat_map(|v| v.all("enumeratedValue")) {
            f.values.push(NamedValue {
                name: v.text_of("name").unwrap_or_default().into(),
                value: self.need(v, "value", &at)?,
                description: v.text_of("description").unwrap_or_default().into(),
            });
        }
        if e.child("writeValueConstraint").is_some() {
            self.note(&at, "write value constraint not read");
        }
        Ok(f)
    }

    /// The access an element states, on top of what it inherits.
    fn access(&mut self, e: &Element, inherited: Access, at: &str) -> Access {
        // 2022 moved these into a policy
        let policy = e
            .at(&["accessPolicies", "accessPolicy"])
            .or(e.at(&["fieldAccessPolicies", "fieldAccessPolicy"]))
            .unwrap_or(e);
        let mut a = inherited;
        if let Some(word) = policy.text_of("access") {
            match from_word(&MODES, word) {
                Some(mode) => a = Access { mode, on_write: None, on_read: None },
                None => self.note(at, format!("access '{word}' not known")),
            }
        }
        if let Some(word) = policy.text_of("modifiedWriteValue") {
            a.on_write = from_word::<OnWrite>(&ON_WRITE, word);
        }
        if let Some(word) = policy.text_of("readAction") {
            a.on_read = from_word::<OnRead>(&ON_READ, word);
        }
        if a.mode == Mode::ReadOnly {
            a.on_write = None;
        }
        a
    }

    /// Our own additions to a register or field.
    fn extra(&self, e: &Element, name: &str) -> Extra {
        let ours = e.child("vendorExtensions").and_then(|v| {
            v.children.iter().find(|c| c.name == name && !self.extension.is_empty() && c.prefix == self.extension)
        });
        let Some(x) = ours else { return Extra::default() };
        let text = |k: &str| x.attr(k).unwrap_or_default().to_string();
        Extra {
            access_code: text("access"),
            shadowed: x.attr("shadowed") == Some("true"),
            regwen: text("regwen"),
            hwext: x.attr("hwext") == Some("true"),
        }
    }
}

/// The numbers of the parameters that have one, by id. Values may use each other in any order.
pub(super) fn settle(parameters: &[Parameter]) -> HashMap<String, i128> {
    let mut values: HashMap<String, i128> = HashMap::new();
    // each pass settles at least one parameter or is the last
    loop {
        let before = values.len();
        for p in parameters {
            if !values.contains_key(&p.id) {
                if let Ok(v) = expr::evaluate(&p.value, &|name| values.get(name).copied()) {
                    values.insert(p.id.clone(), v);
                }
            }
        }
        if values.len() == before {
            return values;
        }
    }
}

fn too_far(e: &Element, name: &str) -> IpxactError {
    IpxactError(format!("line {}: {name}: address or size out of range", e.line))
}

/// `width` bits of `value` from `lsb` up.
pub(super) fn slice(value: u128, lsb: u32, width: u32) -> u128 {
    let mask = if width >= 128 { u128::MAX } else { (1 << width) - 1 };
    value.checked_shr(lsb).unwrap_or(0) & mask
}

/// The field IP-XACT asks for in a register that has none: the whole register under its own name.
pub(super) fn whole(name: &str, size: u32, access: Access, reset: Option<u128>) -> Field {
    Field { name: name.into(), width: size, access, reset, ..Field::default() }
}

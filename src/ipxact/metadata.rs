//! A [`Component`] from `vyges-metadata.json` and back: name, version, parameters, ports, registers.

use super::read::{settle, slice, whole};
use super::{
    expr, Access, AddressBlock, Bound, Component, Direction, Extra, Field, IpxactError, MemoryMap, Mode, NamedValue,
    Note, OnRead, OnWrite, Parameter, Port, Range, Register, Usage,
};
use std::collections::{HashMap, HashSet};
use vyges_loom::json::{self, Value};

/// The metadata's access codes, and what each means in IP-XACT. The write-1 and write-0 codes can
/// be read, as register tools understand them. When two codes mean the same, the first is given back.
const CODES: [(&str, Mode, Option<OnWrite>, Option<OnRead>); 13] = [
    ("RW", Mode::ReadWrite, None, None),
    ("RO", Mode::ReadOnly, None, None),
    ("WO", Mode::WriteOnly, None, None),
    ("RW1C", Mode::ReadWrite, Some(OnWrite::OneToClear), None),
    ("RW1S", Mode::ReadWrite, Some(OnWrite::OneToSet), None),
    ("RW0C", Mode::ReadWrite, Some(OnWrite::ZeroToClear), None),
    ("W1C", Mode::ReadWrite, Some(OnWrite::OneToClear), None),
    ("W1S", Mode::ReadWrite, Some(OnWrite::OneToSet), None),
    ("R0W1C", Mode::WriteOnly, Some(OnWrite::OneToClear), None),
    ("RC", Mode::ReadOnly, None, Some(OnRead::Clear)),
    ("RS", Mode::ReadOnly, None, Some(OnRead::Set)),
    ("WC", Mode::ReadWrite, Some(OnWrite::Clear), None),
    ("WS", Mode::ReadWrite, Some(OnWrite::Set), None),
];

/// RTL types that say no more than the width does.
const PLAIN_TYPES: [&str; 7] = ["", "logic", "wire", "reg", "bit", "std_logic", "std_logic_vector"];

// ---------------------------------------------------------------- metadata to component

/// Reads the text of a `vyges-metadata.json`.
pub fn from_metadata(text: &str) -> Result<(Component, Vec<Note>), IpxactError> {
    let m = json::parse(text).map_err(|e| IpxactError(format!("metadata: {e}")))?;
    let full = str_of(&m, "name");
    if full.is_empty() {
        return Err(IpxactError("metadata: no name".into()));
    }
    let mut w = FromMetadata { notes: Vec::new(), values: HashMap::new(), known: HashSet::new() };
    let (space, name) = full.rsplit_once('/').unwrap_or(("", full));
    let branding = |key: &str| m.get("branding").map(|b| str_of(b, key)).unwrap_or_default();
    let vendor = [branding("provider"), space, "unknown"].into_iter().find(|v| !v.is_empty());
    let library = [branding("library"), "ip"].into_iter().find(|v| !v.is_empty());
    let version = str_of(&m, "version");
    let parameters = w.parameters(&m);
    let c = Component {
        vendor: w.name(vendor.unwrap_or_default(), "vendor"),
        library: w.name(library.unwrap_or_default(), "library"),
        name: w.name(name, "name"),
        version: if version.is_empty() { "0".into() } else { version.replace(char::is_whitespace, "_") },
        description: str_of(&m, "description").into(),
        parameters,
        ports: w.ports(&m),
        memory_maps: w.registers(&m).into_iter().collect(),
    };
    Ok((c, w.notes))
}

struct FromMetadata {
    notes: Vec<Note>,
    values: HashMap<String, i128>,
    /// The parameters that were written, so that an expression using another one is noticed.
    known: HashSet<String>,
}

impl FromMetadata {
    fn note(&mut self, at: &str, what: impl Into<String>) {
        self.notes.push(Note::new(at, what));
    }

    /// A name XML allows: letters, digits, `_`, `-`, `.`, not starting with a digit.
    fn name(&mut self, text: &str, at: &str) -> String {
        let legal = legal_name(text, |c| c.is_alphanumeric() || matches!(c, '_' | '-' | '.'));
        if legal != text {
            self.note(at, format!("'{text}' written as '{legal}'"));
        }
        legal
    }

    /// The objects of a list; anything else in it is noted.
    fn objects<'v>(&mut self, m: &'v Value, key: &str) -> Vec<&'v Value> {
        let all = m.get(key).and_then(Value::as_array).map(Vec::as_slice).unwrap_or_default();
        let (objects, rest): (Vec<_>, Vec<_>) = all.iter().partition(|v| v.as_object().is_some());
        if !rest.is_empty() {
            self.note(key, format!("{} entries are no objects, left out", rest.len()));
        }
        objects
    }

    fn parameters(&mut self, m: &Value) -> Vec<Parameter> {
        let mut out: Vec<Parameter> = Vec::new();
        for p in self.objects(m, "parameters") {
            let name = str_of(p, "name");
            let kind = match str_of(p, "type") {
                "int" | "int unsigned" => "int",
                "bool" | "bit" | "logic" => "bit",
                "real" | "float" => "real",
                "string" => "string",
                _ => "",
            };
            let value = match p.get("default").or(p.get("constraints").and_then(|c| c.get("default"))) {
                Some(Value::Num(n)) => n.to_string(),
                Some(Value::Bool(b)) => u8::from(*b).to_string(),
                Some(Value::Str(s)) if kind == "string" => format!("\"{s}\""),
                Some(Value::Str(s)) => s.clone(),
                _ => {
                    self.note(name, "parameter without a default, left out");
                    continue;
                }
            };
            if name.is_empty() || out.iter().any(|q| q.name == name) {
                self.note(name, "parameter without a name of its own, left out");
                continue;
            }
            out.push(Parameter {
                name: name.into(),
                id: name.into(),
                kind: kind.into(),
                value,
                description: str_of(p, "description").into(),
            });
        }
        self.values = settle(&out);
        // a text such as `pkg::Default` is no IP-XACT value
        out.retain(|p| {
            let has_value = self.values.contains_key(&p.id)
                || (p.kind == "string" && p.value.starts_with('"'))
                || (p.kind == "real" && p.value.parse::<f64>().is_ok());
            if !has_value {
                self.notes.push(Note::new(&p.name, format!("parameter value '{}' has no number, left out", p.value)));
            }
            has_value
        });
        self.known = out.iter().map(|p| p.id.clone()).collect();
        out
    }

    fn ports(&mut self, m: &Value) -> Vec<Port> {
        let mut out: Vec<Port> = Vec::new();
        let mut peers: Vec<&str> = Vec::new();
        for i in self.objects(m, "interfaces") {
            let signals = self.objects(i, "signals");
            if !signals.is_empty() {
                for s in signals {
                    let port = self.port(s, str_of(s, "name"), "");
                    self.add(&mut out, port);
                }
            } else if !str_of(i, "port").is_empty() {
                let port = self.port(i, str_of(i, "port"), str_of(i, "struct"));
                self.add(&mut out, port);
                peers.push(str_of(i, "peer_port"));
            } else {
                let what = [str_of(i, "name"), str_of(i, "protocol"), str_of(i, "type")];
                let at = what.into_iter().find(|t| !t.is_empty()).unwrap_or("interface");
                self.note(at, "interface names no port, left out");
            }
        }
        for p in peers {
            if !p.is_empty() && out.iter().all(|q| q.name != p) {
                self.note(p, "named only as a peer port, left out");
            }
        }
        out
    }

    fn add(&mut self, out: &mut Vec<Port>, port: Option<Port>) {
        let Some(port) = port else { return };
        match out.iter().find(|p| p.name == port.name) {
            None => out.push(port),
            Some(p) if (p.direction, &p.ranges) == (port.direction, &port.ranges) => {}
            Some(_) => self.note(&port.name, "given twice with different shapes, the first is kept"),
        }
    }

    fn port(&mut self, v: &Value, name: &str, type_name: &str) -> Option<Port> {
        let direction = match str_of(v, "direction") {
            "input" => Direction::In,
            "output" => Direction::Out,
            "inout" | "bidirectional" | "bidir" | "both" => Direction::InOut,
            other => {
                let why = match other {
                    "" => "no direction".into(),
                    "master" | "slave" => format!("a {other} bus given as one name, its wires are not listed"),
                    _ => format!("direction '{other}'"),
                };
                self.note(name, format!("{why}, left out"));
                return None;
            }
        };
        let ranges = match v.get("width") {
            None if type_name.is_empty() => {
                self.note(name, "no width given, written as one wire");
                Vec::new()
            }
            None => Vec::new(), // the type carries the width
            Some(width) => match self.ranges(width) {
                Ok(r) => r,
                Err(why) => {
                    self.note(name, format!("{why}, left out"));
                    return None;
                }
            },
        };
        for text in ranges.iter().flat_map(|r| [&r.left.text, &r.right.text]) {
            let unknown = expr::names(text).into_iter().find(|n| !self.known.contains(*n));
            if let Some(unknown) = unknown {
                self.notes.push(Note::new(name, format!("width uses {unknown}, which is no parameter in this file")));
                break;
            }
        }
        Some(Port {
            name: self.name(name, name),
            direction,
            ranges,
            type_name: type_name.into(),
            description: str_of(v, "description").into(),
        })
    }

    /// A width as the metadata gives it: `8`, `"8"`, `"DATA_WIDTH"`, `"[AW-1:0]"`, `"[1:0][7:0]"`.
    fn ranges(&self, width: &Value) -> Result<Vec<Range>, String> {
        let text = match width {
            Value::Num(n) => n.to_string(),
            Value::Str(s) => s.trim().to_string(),
            _ => return Err("width is neither a number nor a text".into()),
        };
        let bound = |text: &str| {
            let text = text.trim().to_string();
            let value = expr::evaluate(&text, &|n| self.values.get(n).copied()).ok();
            Bound { text, value }
        };
        let to_zero = |width: &str| Range { left: bound(&less_one(width.trim())), right: bound("0") };
        if !text.starts_with('[') {
            return match text.parse::<i64>() {
                Ok(1) => Ok(Vec::new()),
                Ok(n) if n < 1 => Err(format!("width {n}")),
                _ if text.is_empty() => Err("empty width".into()),
                _ => Ok(vec![to_zero(&text)]),
            };
        }
        let mut out = Vec::new();
        let mut rest = text.as_str();
        while !rest.is_empty() {
            let inner = rest.strip_prefix('[').and_then(|r| r.split_once(']'));
            let Some((inner, after)) = inner else { return Err(format!("width '{text}' not understood")) };
            out.push(match inner.rsplit_once(':') {
                Some((left, right)) => Range { left: bound(left), right: bound(right) },
                None => to_zero(inner),
            });
            rest = after.trim_start();
        }
        Ok(out)
    }

    /// The registers as one memory map: address blocks for the registers, and one for each window.
    fn registers(&mut self, m: &Value) -> Option<MemoryMap> {
        let mut found: Vec<AddressBlock> = Vec::new();
        for r in self.objects(m, "registers") {
            let name = str_of(r, "name");
            match self.entry(r, name) {
                Ok(b) => found.push(b),
                Err(why) => self.note(name, format!("{why}, left out")),
            }
        }
        found.sort_by_key(|b| b.base);
        let mut map = MemoryMap { name: "registers".into(), ..MemoryMap::default() };
        // neighbours become one block; a window between them splits it, as blocks may not overlap
        let mut end = 0;
        let mut before: Option<AddressBlock> = None;
        for b in found {
            let last = before.replace(b.clone());
            if let Some(last) = last.filter(|_| b.base < end) {
                let modes = [last.access.mode, b.access.mode];
                let read_and_write = modes.contains(&Mode::ReadOnly) && modes.contains(&Mode::WriteOnly);
                if !(read_and_write && last.base == b.base) {
                    self.note(&b.name, format!("overlaps {} at 0x{:X}", last.name, b.base));
                }
            }
            end = end.max(b.base + b.range);
            match map.blocks.last_mut().filter(|l| l.usage == Usage::Register && b.usage == Usage::Register) {
                Some(l) => join(l, b),
                None => {
                    let mut b = b;
                    if b.usage == Usage::Register {
                        // the first one starts at the block's own base address
                        if map.blocks.is_empty() {
                            move_base(&mut b, 0);
                        }
                        let n = map.blocks.iter().filter(|l| l.usage == Usage::Register).count();
                        b.name = if n == 0 { "regs".into() } else { format!("regs_{n}") };
                        b.description.clear();
                    }
                    map.blocks.push(b);
                }
            }
        }
        for b in map.blocks.iter_mut().filter(|b| b.usage == Usage::Register) {
            // the fields and registers carry their own access
            b.access = Access::default();
            // a block is a whole number of its words
            let word = u64::from(b.width.div_ceil(8)).max(1);
            let base = b.base - b.base % word;
            move_base(b, base);
            b.range = b.range.div_ceil(word) * word;
        }
        (!map.blocks.is_empty()).then_some(map)
    }

    /// One entry of `registers[]` as a block of its own: a window, or a single register.
    fn entry(&mut self, r: &Value, name: &str) -> Result<AddressBlock, String> {
        let offset = hex_of(r, "offset")?.ok_or("no offset")?;
        let offset = u64::try_from(offset).ok().filter(|o| *o < 1 << 60).ok_or("offset out of range")?;
        let width = match r.get("width") {
            None => 32,
            Some(w) => small(w).filter(|w| (1..=4096).contains(w)).ok_or("bad width")?,
        };
        let code = str_of(r, "access");
        let (access, access_code) = self.access(code, name);
        let mut b = AddressBlock {
            name: self.name(name, name),
            description: str_of(r, "description").into(),
            base: offset,
            width,
            access,
            ..AddressBlock::default()
        };
        if str_of(r, "kind") == "window" {
            let size = r.get("size_bytes").and_then(small).filter(|s| *s > 0).ok_or("a window without a size")?;
            b.range = size.into();
            b.usage = Usage::Memory;
            return Ok(b);
        }
        b.range = u64::from(width.div_ceil(8));
        let mut register = Register {
            name: b.name.clone(),
            description: b.description.clone(),
            offset: 0,
            size: width,
            access: (code != "MIXED").then_some(access),
            volatile: r.get("hwext").is_some_and(is_true),
            fields: Vec::new(),
            extra: Extra {
                access_code,
                shadowed: r.get("shadowed").is_some_and(is_true),
                regwen: str_of(r, "regwen").into(),
                hwext: r.get("hwext").is_some_and(is_true),
            },
        };
        let reset = hex_of(r, "reset")?;
        let mut taken: u128 = 0;
        for f in self.objects(r, "fields") {
            let at = format!("{name}.{}", str_of(f, "name"));
            let field = match self.field(f, &at, reset) {
                Ok(field) => field,
                Err(why) => {
                    self.note(&at, format!("{why}, left out"));
                    continue;
                }
            };
            if u64::from(field.lsb) + u64::from(field.width) > u64::from(width) {
                self.note(&at, "reaches beyond the register, left out");
                continue;
            }
            let bits = slice(u128::MAX, 0, field.width).checked_shl(field.lsb).unwrap_or(0);
            if taken & bits != 0 {
                self.note(&at, "overlaps another field");
            }
            taken |= bits;
            register.fields.push(field);
        }
        register.fields.sort_by_key(|f| f.lsb);
        match reset {
            Some(v) if register.fields.is_empty() => {
                register.fields.push(whole(&register.name, width, access, Some(v)));
            }
            Some(v) if v & !taken != 0 => {
                self.note(name, format!("reset bits 0x{:X} belong to no field", v & !taken));
            }
            _ => {}
        }
        b.registers.push(register);
        Ok(b)
    }

    fn field(&mut self, f: &Value, at: &str, register_reset: Option<u128>) -> Result<Field, String> {
        let number = |key: &str| f.get(key).and_then(small).ok_or(format!("no {key}"));
        let (lsb, width) = (number("lsb")?, number("width")?);
        if width == 0 {
            return Err("width 0".into());
        }
        let (access, access_code) = self.access(str_of(f, "access"), at);
        let mut values = Vec::new();
        for v in self.objects(f, "enum") {
            values.push(NamedValue {
                name: self.name(str_of(v, "name"), at),
                value: hex_of(v, "value")?.ok_or("a named value without its value")?,
                description: str_of(v, "description").into(),
            });
        }
        Ok(Field {
            name: self.name(str_of(f, "name"), at),
            description: str_of(f, "description").into(),
            lsb,
            width,
            access,
            reset: hex_of(f, "reset")?.or(register_reset.map(|r| slice(r, lsb, width))),
            reserved: false,
            values,
            extra: Extra { access_code, ..Extra::default() },
        })
    }

    /// An access code's meaning, and the code itself when the meaning does not give it back.
    fn access(&mut self, code: &str, at: &str) -> (Access, String) {
        let found = CODES.iter().find(|(c, ..)| *c == code);
        let Some(&(_, mode, on_write, on_read)) = found else {
            // MIXED is spelled out by the fields
            if code != "MIXED" {
                self.note(at, format!("access '{code}' has no IP-XACT form, written as read-write"));
            }
            return (Access::default(), if code == "MIXED" { String::new() } else { code.into() });
        };
        let access = Access { mode, on_write, on_read };
        let back = code_of(&access).0;
        (access, if back == code { String::new() } else { code.into() })
    }
}

/// Adds the register of `b` to the block before it.
fn join(block: &mut AddressBlock, b: AddressBlock) {
    let shift = b.base - block.base;
    block.range = block.range.max(shift + b.range);
    block.width = block.width.max(b.width);
    for mut r in b.registers {
        r.offset += shift;
        block.registers.push(r);
    }
}

/// Lets a block start earlier, its registers staying where they are.
fn move_base(b: &mut AddressBlock, base: u64) {
    let by = b.base - base;
    b.base = base;
    b.range += by;
    for r in &mut b.registers {
        r.offset += by;
    }
}

/// The text of `width - 1`.
fn less_one(width: &str) -> String {
    if let Ok(n) = width.parse::<i64>() {
        return (n.saturating_sub(1)).to_string();
    }
    let word = width.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    if word { format!("{width}-1") } else { format!("({width})-1") }
}

// ---------------------------------------------------------------- component to metadata

/// The part of a `vyges-metadata.json` a component gives, as JSON text: name, version, description,
/// parameters, interfaces, registers. The other required entries (license, maturity, target, …) are
/// not in an IP-XACT file and are for the owner to state.
///
/// The metadata holds one register map: `map` names it, otherwise the first with any content is taken.
pub fn to_metadata(c: &Component, map: Option<&str>) -> Result<(String, Vec<Note>), IpxactError> {
    let mut w = ToMetadata { notes: Vec::new() };
    let mut m: Vec<(String, Value)> = vec![
        ("name".into(), text(&c.name)),
        ("version".into(), text(&c.version)),
        ("description".into(), text(&c.description)),
    ];
    if !c.vendor.is_empty() {
        m.push(("branding".into(), object([("provider", text(&c.vendor))])));
    }
    let lists = [
        ("parameters", c.parameters.iter().map(parameter).collect()),
        ("interfaces", interfaces(&c.ports)),
        ("registers", w.registers(c, map)?),
    ];
    for (key, list) in lists {
        if !Vec::is_empty(&list) {
            m.push((key.into(), Value::Arr(list)));
        }
    }
    let mut out = String::new();
    print(&Value::Obj(m), 0, &mut out);
    out.push('\n');
    Ok((out, w.notes))
}

struct ToMetadata {
    notes: Vec<Note>,
}

impl ToMetadata {
    fn note(&mut self, at: &str, what: impl Into<String>) {
        self.notes.push(Note::new(at, what));
    }

    fn registers(&mut self, c: &Component, map: Option<&str>) -> Result<Vec<Value>, IpxactError> {
        let full = |m: &&MemoryMap| m.blocks.iter().any(|b| !b.registers.is_empty() || b.usage == Usage::Memory);
        let chosen = match map {
            Some(name) => {
                let found = c.memory_maps.iter().find(|m| m.name == name);
                Some(found.ok_or_else(|| IpxactError(format!("no memory map '{name}'")))?)
            }
            None => c.memory_maps.iter().find(full),
        };
        let Some(chosen) = chosen else { return Ok(Vec::new()) };
        for m in c.memory_maps.iter().filter(full).filter(|m| m.name != chosen.name) {
            self.note(&m.name, format!("memory map left out, only {} is taken", chosen.name));
        }
        let mut used: HashSet<String> = HashSet::new();
        let mut out = Vec::new();
        for b in &chosen.blocks {
            if b.registers.is_empty() {
                if b.usage == Usage::Memory {
                    out.push(self.window(b, &mut used));
                } else {
                    self.note(&b.name, "address block without registers, left out");
                }
            }
            for r in &b.registers {
                match b.base.checked_add(r.offset) {
                    Some(at) => out.push(self.register(r, at, &mut used)),
                    None => self.note(&r.name, "address out of range, left out"),
                }
            }
        }
        Ok(out)
    }

    /// A register name as the metadata wants it: capitals, digits, `_`, and only once.
    fn name(&mut self, name: &str, used: &mut HashSet<String>) -> String {
        let base = register_name(name);
        let mut out = base.clone();
        let mut n = 2;
        while !used.insert(out.clone()) {
            out = format!("{base}_{n}");
            n += 1;
        }
        if out != name.to_ascii_uppercase() {
            self.note(name, format!("named {out}"));
        }
        out
    }

    fn window(&mut self, b: &AddressBlock, used: &mut HashSet<String>) -> Value {
        let mut v = vec![
            ("name", text(&self.name(&b.name, used))),
            ("offset", hex(b.base.into())),
            ("access", text(&self.code(&b.access, "", &b.name))),
            ("description", text(&b.description)),
            ("kind", text("window")),
            ("size_bytes", Value::Num(b.range as f64)),
        ];
        if b.width != 32 {
            v.push(("width", Value::Num(b.width.into())));
        }
        object(v)
    }

    fn register(&mut self, r: &Register, at: u64, used: &mut HashSet<String>) -> Value {
        let code = match &r.access {
            Some(a) => self.code(a, &r.extra.access_code, &r.name),
            None if !r.extra.access_code.is_empty() => r.extra.access_code.clone(),
            None => "MIXED".into(),
        };
        let mut v = vec![
            ("name", text(&self.name(&r.name, used))),
            ("offset", hex(at.into())),
            ("access", text(&code)),
            ("description", text(&r.description)),
        ];
        if r.size != 32 {
            v.push(("width", Value::Num(r.size.into())));
        }
        if r.size > 64 {
            self.note(&r.name, format!("{} bits, more than the metadata's 64", r.size));
        }
        let shown: Vec<&Field> = r.fields.iter().filter(|f| !f.reserved).collect();
        // the register's reset, when every field has one
        let resets: Option<Vec<u128>> =
            shown.iter().map(|f| f.reset.map(|v| v.checked_shl(f.lsb).unwrap_or(0))).collect();
        if let Some(all) = resets.filter(|all| !all.is_empty()) {
            v.push(("reset", hex(all.iter().fold(0, |a, b| a | b))));
        }
        for (key, yes) in [("shadowed", r.extra.shadowed), ("hwext", r.extra.hwext)] {
            if yes {
                v.push((key, Value::Bool(true)));
            }
        }
        if !r.extra.regwen.is_empty() {
            v.push(("regwen", text(&register_name(&r.extra.regwen))));
        }
        if !stands_for_the_register(&shown, r) {
            let fields = shown.iter().map(|f| self.field(f, &r.name)).collect();
            v.push(("fields", Value::Arr(fields)));
        }
        object(v)
    }

    fn field(&mut self, f: &Field, register: &str) -> Value {
        let at = format!("{register}.{}", f.name);
        let mut v = vec![
            ("name", text(&legal_name(&f.name, |c| c.is_ascii_alphanumeric() || c == '_'))),
            ("lsb", Value::Num(f.lsb.into())),
            ("width", Value::Num(f.width.into())),
            ("access", text(&self.code(&f.access, &f.extra.access_code, &at))),
        ];
        if let Some(r) = f.reset {
            v.push(("reset", hex(r)));
        }
        if !f.description.is_empty() {
            v.push(("description", text(&f.description)));
        }
        let mut values = Vec::new();
        for n in &f.values {
            let mut one = vec![("name", text(&n.name)), ("value", hex(n.value))];
            if !n.description.is_empty() {
                one.push(("description", text(&n.description)));
            }
            values.push(object(one));
        }
        if !values.is_empty() {
            v.push(("enum", Value::Arr(values)));
        }
        object(v)
    }

    fn code(&mut self, a: &Access, kept: &str, at: &str) -> String {
        if !kept.is_empty() {
            return kept.into();
        }
        let (code, exact) = code_of(a);
        if !exact {
            self.note(at, format!("{a:?} has no code of its own, {code} is the nearest"));
        }
        code.into()
    }
}

/// The code of an access; the flag is false when it is only the nearest one.
fn code_of(a: &Access) -> (&'static str, bool) {
    if let Some((code, ..)) = CODES.iter().find(|(_, m, w, r)| (*m, *w, *r) == (a.mode, a.on_write, a.on_read)) {
        return (code, true);
    }
    let near = match a.mode {
        Mode::ReadWrite | Mode::ReadWriteOnce => "RW",
        Mode::ReadOnly => "RO",
        Mode::WriteOnly | Mode::WriteOnce => "WO",
    };
    (near, false)
}

/// Whether the only field is the one the standard asks for in a register without fields.
fn stands_for_the_register(fields: &[&Field], r: &Register) -> bool {
    match fields {
        [] => true,
        [f] => (f.lsb, f.width) == (0, r.size) && f.name == r.name && f.values.is_empty() && f.description.is_empty(),
        _ => false,
    }
}

fn parameter(p: &Parameter) -> Value {
    let value = p.value.trim_matches('"');
    let (kind, default) = match p.kind.as_str() {
        "string" => ("string", text(value)),
        "real" | "shortreal" => ("real", value.parse().map_or_else(|_| text(value), Value::Num)),
        kind => {
            let kind = if kind == "bit" { "bit" } else { "int" };
            // a plain number is one; an expression stays as it is written
            let number = expr::evaluate(value, &|_| None).ok().filter(|v| v.unsigned_abs() < 1 << 53);
            match number {
                Some(v) => (kind, Value::Num(v as f64)),
                None if p.kind.is_empty() && expr::names(value).is_empty() => ("string", text(value)),
                None => (kind, text(value)),
            }
        }
    };
    let mut v = vec![("name", text(&p.name)), ("type", text(kind)), ("default", default)];
    if !p.description.is_empty() {
        v.push(("description", text(&p.description)));
    }
    object(v)
}

/// The plain ports as one interface, and each port of a named RTL type as its own.
fn interfaces(ports: &[Port]) -> Vec<Value> {
    let mut signals = Vec::new();
    let mut typed = Vec::new();
    for p in ports {
        let direction = text(match p.direction {
            Direction::In => "input",
            Direction::Out => "output",
            Direction::InOut => "inout",
        });
        let is_plain = PLAIN_TYPES.contains(&p.type_name.as_str());
        let mut v = if is_plain {
            vec![("name", text(&p.name)), ("direction", direction), ("width", width(&p.ranges))]
        } else {
            let mut v = vec![("type", text("signal")), ("port", text(&p.name)), ("direction", direction)];
            v.push(("struct", text(&p.type_name)));
            if !p.ranges.is_empty() {
                v.push(("width", width(&p.ranges)));
            }
            v
        };
        if !p.description.is_empty() {
            v.push(("description", text(&p.description)));
        }
        if is_plain { signals.push(object(v)) } else { typed.push(object(v)) }
    }
    let mut out = Vec::new();
    if !signals.is_empty() {
        out.push(object([("type", text("signal")), ("signals", Value::Arr(signals))]));
    }
    out.extend(typed);
    out
}

/// A width: a number where the bounds are numbers, `NAME` for `[NAME-1:0]`, otherwise the ranges.
fn width(ranges: &[Range]) -> Value {
    if let [r] = ranges {
        let parametric = [&r.left, &r.right].into_iter().any(|b| !expr::names(&b.text).is_empty());
        if let (Some(l), Some(r), false) = (r.left.value, r.right.value, parametric) {
            if let Some(n) = l.checked_sub(r).and_then(|d| i64::try_from(d.unsigned_abs()).ok()) {
                return Value::Num(n as f64 + 1.0);
            }
        }
        let left: String = r.left.text.split_whitespace().collect();
        if let (Some(w), "0") = (left.strip_suffix("-1"), r.right.text.as_str()) {
            if w.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
                return text(w);
            }
            // `(A+B)-1`, but not `(A)+(B)-1`
            let inner = w.strip_prefix('(').and_then(|w| w.strip_suffix(')'));
            if let Some(inner) = inner.filter(|i| closes_only_at_the_end(i)) {
                return text(inner);
            }
        }
    }
    if ranges.is_empty() {
        return Value::Num(1.0);
    }
    let all: Vec<String> = ranges.iter().map(|r| format!("[{}:{}]", r.left.text, r.right.text)).collect();
    text(&all.concat())
}

/// Whether the parentheses inside `s` are balanced at every point.
fn closes_only_at_the_end(s: &str) -> bool {
    let mut depth = 0i32;
    for c in s.chars() {
        depth += i32::from(c == '(') - i32::from(c == ')');
        if depth < 0 {
            return false;
        }
    }
    depth == 0
}

// ---------------------------------------------------------------- small helpers

fn str_of<'v>(v: &'v Value, key: &str) -> &'v str {
    v.get(key).and_then(Value::as_str).unwrap_or_default()
}

fn is_true(v: &Value) -> bool {
    matches!(v, Value::Bool(true))
}

fn small(v: &Value) -> Option<u32> {
    v.as_int().and_then(|n| u32::try_from(n).ok())
}

/// A `0x…` text; an entry that is there but no such number is an error.
fn hex_of(v: &Value, key: &str) -> Result<Option<u128>, String> {
    let Some(entry) = v.get(key) else { return Ok(None) };
    let digits = entry.as_str().and_then(|t| t.strip_prefix("0x").or(t.strip_prefix("0X")));
    let n = digits.and_then(|d| u128::from_str_radix(&d.replace('_', ""), 16).ok());
    n.map(Some).ok_or(format!("{key} is not a 0x number"))
}

/// `name` with every character `ok` refuses replaced by `_`, and a letter or `_` in front.
fn legal_name(name: &str, ok: fn(char) -> bool) -> String {
    let mut out: String = name.chars().map(|c| if ok(c) { c } else { '_' }).collect();
    if !out.starts_with(|c: char| c.is_alphabetic() || c == '_') {
        out.insert(0, '_');
    }
    out
}

fn register_name(name: &str) -> String {
    let mut out: String =
        name.chars().map(|c| if c.is_ascii_alphanumeric() { c.to_ascii_uppercase() } else { '_' }).collect();
    if !out.starts_with(|c: char| c.is_ascii_uppercase()) {
        out.insert(0, 'R');
    }
    out
}

fn text(s: &str) -> Value {
    Value::Str(s.into())
}

fn hex(v: u128) -> Value {
    Value::Str(format!("0x{v:02X}"))
}

fn object<'k>(entries: impl IntoIterator<Item = (&'k str, Value)>) -> Value {
    Value::Obj(entries.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
}

/// Writes a value as indented JSON; objects of plain values stay on one line.
fn print(v: &Value, depth: usize, out: &mut String) {
    let nested = |v: &Value| matches!(v, Value::Arr(_) | Value::Obj(_));
    let (open, close, items): (_, _, Vec<(Option<&str>, &Value)>) = match v {
        Value::Null => return out.push_str("null"),
        Value::Bool(b) => return out.push_str(if *b { "true" } else { "false" }),
        Value::Num(n) => return out.push_str(&n.to_string()),
        Value::Str(s) => return print_text(s, out),
        Value::Arr(a) => ('[', ']', a.iter().map(|v| (None, v)).collect()),
        Value::Obj(m) => ('{', '}', m.iter().map(|(k, v)| (Some(k.as_str()), v)).collect()),
    };
    let one_line = items.iter().all(|(_, v)| !nested(v)) && depth > 0;
    out.push(open);
    for (i, (key, v)) in items.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        if one_line {
            out.push(' ');
        } else {
            out.push('\n');
            out.push_str(&"  ".repeat(depth + 1));
        }
        if let Some(key) = key {
            print_text(key, out);
            out.push_str(": ");
        }
        print(v, depth + 1, out);
    }
    if !items.is_empty() {
        if one_line {
            out.push(' ');
        } else {
            out.push('\n');
            out.push_str(&"  ".repeat(depth));
        }
    }
    out.push(close);
}

fn print_text(s: &str, out: &mut String) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\t' => out.push_str("\\t"),
            '\r' => out.push_str("\\r"),
            c if u32::from(c) < 0x20 => out.push_str(&format!("\\u{:04x}", u32::from(c))),
            c => out.push(c),
        }
    }
    out.push('"');
}

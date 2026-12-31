//! The IP-XACT writer: a [`Component`] to a 1685-2014 document. The schema fixes the order of the
//! elements; each function below writes one type in that order.

use super::read::whole;
use super::xml::escape;
use super::{
    to_word, Access, AddressBlock, Component, Direction, Extra, Field, MemoryMap, Parameter, Port, Register, Usage,
    MODES, ON_READ, ON_WRITE, VYGES_NS,
};
use std::fmt::Write;

const NS: &str = "http://www.accellera.org/XMLSchema/IPXACT/1685-2014";

/// The component as an IEEE 1685-2014 document.
pub fn write(c: &Component) -> String {
    let mut w = Out { s: String::from("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"), depth: 1 };
    let _ = writeln!(
        w.s,
        "<ipxact:component xmlns:ipxact=\"{NS}\" xmlns:vyges=\"{VYGES_NS}\"\n  \
         xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\"\n  xsi:schemaLocation=\"{NS} {NS}/index.xsd\">"
    );
    w.leaf("vendor", &c.vendor);
    w.leaf("library", &c.library);
    w.leaf("name", &c.name);
    w.leaf("version", &c.version);
    w.list("memoryMaps", &c.memory_maps, memory_map);
    if !c.ports.is_empty() {
        w.group("model", |w| w.list("ports", &c.ports, port));
    }
    w.some("description", &c.description);
    w.list("parameters", &c.parameters, parameter);
    w.s.push_str("</ipxact:component>\n");
    w.s
}

struct Out {
    s: String,
    depth: usize,
}

impl Out {
    fn indent(&mut self) {
        for _ in 0..self.depth {
            self.s.push_str("  ");
        }
    }

    fn leaf(&mut self, name: &str, text: &str) {
        self.indent();
        let _ = writeln!(self.s, "<ipxact:{name}>{}</ipxact:{name}>", escape(text));
    }

    /// A leaf, unless its text is empty.
    fn some(&mut self, name: &str, text: &str) {
        if !text.trim().is_empty() {
            self.leaf(name, text);
        }
    }

    fn group(&mut self, name: &str, inside: impl FnOnce(&mut Out)) {
        self.tagged(name, "", inside);
    }

    fn tagged(&mut self, name: &str, attrs: &str, inside: impl FnOnce(&mut Out)) {
        self.indent();
        let _ = writeln!(self.s, "<ipxact:{name}{attrs}>");
        self.depth += 1;
        inside(self);
        self.depth -= 1;
        self.indent();
        let _ = writeln!(self.s, "</ipxact:{name}>");
    }

    /// A list element with its members, or nothing for an empty list.
    fn list<T>(&mut self, name: &str, items: &[T], one: fn(&mut Out, &T)) {
        if items.is_empty() {
            return;
        }
        self.group(name, |w| {
            for i in items {
                one(w, i);
            }
        });
    }

    fn access(&mut self, a: &Access) {
        self.leaf("access", to_word(&MODES, &a.mode));
    }

    fn extra(&mut self, name: &str, x: &Extra) {
        if *x == Extra::default() {
            return;
        }
        let mut attrs = String::new();
        for (key, text) in [("access", &x.access_code), ("regwen", &x.regwen)] {
            if !text.is_empty() {
                let _ = write!(attrs, " {key}=\"{}\"", escape(text));
            }
        }
        for (key, yes) in [("shadowed", x.shadowed), ("hwext", x.hwext)] {
            if yes {
                let _ = write!(attrs, " {key}=\"true\"");
            }
        }
        self.group("vendorExtensions", |w| {
            w.indent();
            let _ = writeln!(w.s, "<vyges:{name}{attrs}/>");
        });
    }
}

fn parameter(w: &mut Out, p: &Parameter) {
    let mut attrs = format!(" parameterId=\"{}\"", escape(&p.id));
    if !p.kind.is_empty() {
        let _ = write!(attrs, " type=\"{}\"", escape(&p.kind));
    }
    w.tagged("parameter", &attrs, |w| {
        w.leaf("name", &p.name);
        w.some("description", &p.description);
        w.leaf("value", &p.value);
    });
}

fn port(w: &mut Out, p: &Port) {
    w.group("port", |w| {
        w.leaf("name", &p.name);
        w.some("description", &p.description);
        w.group("wire", |w| {
            w.leaf("direction", match p.direction {
                Direction::In => "in",
                Direction::Out => "out",
                Direction::InOut => "inout",
            });
            w.list("vectors", &p.ranges, |w, r| {
                w.group("vector", |w| {
                    w.leaf("left", &r.left.text);
                    w.leaf("right", &r.right.text);
                });
            });
            if !p.type_name.is_empty() {
                w.group("wireTypeDefs", |w| w.group("wireTypeDef", |w| w.leaf("typeName", &p.type_name)));
            }
        });
    });
}

fn memory_map(w: &mut Out, m: &MemoryMap) {
    w.group("memoryMap", |w| {
        w.leaf("name", &m.name);
        w.some("description", &m.description);
        for b in &m.blocks {
            block(w, b);
        }
        w.leaf("addressUnitBits", "8");
    });
}

fn block(w: &mut Out, b: &AddressBlock) {
    w.group("addressBlock", |w| {
        w.leaf("name", &b.name);
        w.some("description", &b.description);
        w.leaf("baseAddress", &hex(b.base.into()));
        w.leaf("range", &hex(b.range.into()));
        w.leaf("width", &b.width.to_string());
        w.leaf("usage", match b.usage {
            Usage::Register => "register",
            Usage::Memory => "memory",
            Usage::Reserved => "reserved",
        });
        // a reserved block has no access
        if b.usage != Usage::Reserved {
            w.access(&b.access);
        }
        for r in &b.registers {
            register(w, r);
        }
    });
}

fn register(w: &mut Out, r: &Register) {
    w.group("register", |w| {
        w.leaf("name", &r.name);
        w.some("description", &r.description);
        w.leaf("addressOffset", &hex(r.offset.into()));
        w.leaf("size", &r.size.to_string());
        if r.volatile {
            w.leaf("volatile", "true");
        }
        if let Some(a) = &r.access {
            w.access(a);
        }
        if r.fields.is_empty() {
            field(w, &whole(&r.name, r.size, r.access.unwrap_or_default(), None));
        }
        for f in &r.fields {
            field(w, f);
        }
        w.extra("register", &r.extra);
    });
}

fn field(w: &mut Out, f: &Field) {
    w.group("field", |w| {
        w.leaf("name", &f.name);
        w.some("description", &f.description);
        w.leaf("bitOffset", &f.lsb.to_string());
        if let Some(v) = f.reset {
            w.group("resets", |w| w.group("reset", |w| w.leaf("value", &hex(v))));
        }
        w.leaf("bitWidth", &f.width.to_string());
        w.access(&f.access);
        w.list("enumeratedValues", &f.values, |w, v| {
            w.group("enumeratedValue", |w| {
                w.leaf("name", &v.name);
                w.some("description", &v.description);
                w.leaf("value", &hex(v.value));
            });
        });
        if let Some(on) = &f.access.on_write {
            w.leaf("modifiedWriteValue", to_word(&ON_WRITE, on));
        }
        if let Some(on) = &f.access.on_read {
            w.leaf("readAction", to_word(&ON_READ, on));
        }
        if f.reserved {
            w.leaf("reserved", "true");
        }
        w.extra("field", &f.extra);
    });
}

/// SystemVerilog's hexadecimal, which 1685-2014 asks for.
fn hex(v: u128) -> String {
    format!("'h{v:X}")
}

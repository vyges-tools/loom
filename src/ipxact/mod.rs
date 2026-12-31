//! IP-XACT (IEEE 1685) components: read, written, and carried to and from `vyges-metadata.json`.
//!
//! Covered: a component's name, its ports, its parameters and its registers (memory maps, address
//! blocks, serial banks, register files, arrays, fields, resets, named values). [`read`] takes the 1685-2009,
//! -2014 and -2022 forms; [`write`] produces 1685-2014.
//!
//! Not covered: bus interfaces, file sets, views, address spaces, designs, generators. Nothing is
//! dropped silently: what a file says and the result does not is listed as a [`Note`].
#![cfg_attr(not(test), deny(clippy::unwrap_used))]

mod cli;
mod expr;
mod metadata;
mod read;
mod write;
mod xml;

pub use cli::main;
pub use metadata::{from_metadata, to_metadata};
pub use read::{load, read};
pub use write::write;

/// Namespace of our own additions inside `vendorExtensions`.
pub const VYGES_NS: &str = "https://vyges.com/ipxact";

/// Something a conversion could not carry over exactly: where, and what.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Note {
    pub at: String,
    pub what: String,
}

impl Note {
    fn new(at: impl Into<String>, what: impl Into<String>) -> Note {
        Note { at: at.into(), what: what.into() }
    }
}

impl std::fmt::Display for Note {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.at, self.what)
    }
}

/// Why a file could not be read or converted at all.
#[must_use]
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IpxactError(pub String);

impl std::fmt::Display for IpxactError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "ip-xact: {}", self.0)
    }
}

impl std::error::Error for IpxactError {}

/// One IP, as far as this library knows it.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Component {
    pub vendor: String,
    pub library: String,
    pub name: String,
    pub version: String,
    pub description: String,
    pub parameters: Vec<Parameter>,
    pub ports: Vec<Port>,
    pub memory_maps: Vec<MemoryMap>,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Parameter {
    pub name: String,
    /// What expressions call it (`parameterId`); the name when the file gives no id.
    pub id: String,
    /// The type as IP-XACT names it (`int`, `bit`, `real`, `string`, …), empty when not given.
    pub kind: String,
    /// The value as written.
    pub value: String,
    pub description: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    In,
    Out,
    InOut,
}

/// One bound of a range: its text, and its number when that is known.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Bound {
    pub text: String,
    pub value: Option<i128>,
}

/// A packed range `[left:right]`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Range {
    pub left: Bound,
    pub right: Bound,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Port {
    pub name: String,
    pub direction: Direction,
    /// Packed ranges, outermost first; none for a single wire.
    pub ranges: Vec<Range>,
    /// The RTL type, when one is named (`tl_h2d_t`).
    pub type_name: String,
    pub description: String,
}

/// Registers and memories as one bus sees them. Addresses are in bytes.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct MemoryMap {
    pub name: String,
    pub description: String,
    pub blocks: Vec<AddressBlock>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Usage {
    #[default]
    Register,
    /// A window onto a memory or a FIFO; it has no registers.
    Memory,
    Reserved,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct AddressBlock {
    pub name: String,
    pub description: String,
    pub base: u64,
    /// Size in bytes.
    pub range: u64,
    /// Data width in bits.
    pub width: u32,
    pub usage: Usage,
    pub access: Access,
    /// Register files and arrays are written out: one entry per register, named
    /// `FILE_REGISTER_0`, with its offset from the block's base.
    pub registers: Vec<Register>,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Register {
    pub name: String,
    pub description: String,
    /// Bytes from the block's base.
    pub offset: u64,
    /// Size in bits.
    pub size: u32,
    /// `None` when the fields differ.
    pub access: Option<Access>,
    pub volatile: bool,
    pub fields: Vec<Field>,
    pub extra: Extra,
}

/// What `vyges-metadata.json` says of a register or field and IP-XACT has no element for.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Extra {
    /// The access code, when IP-XACT's elements do not give it back.
    pub access_code: String,
    pub shadowed: bool,
    pub regwen: String,
    pub hwext: bool,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Field {
    pub name: String,
    pub description: String,
    pub lsb: u32,
    pub width: u32,
    pub access: Access,
    pub reset: Option<u128>,
    pub reserved: bool,
    pub values: Vec<NamedValue>,
    pub extra: Extra,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct NamedValue {
    pub name: String,
    pub value: u128,
    pub description: String,
}

/// Software access in IP-XACT's three parts.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Access {
    pub mode: Mode,
    pub on_write: Option<OnWrite>,
    pub on_read: Option<OnRead>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Mode {
    #[default]
    ReadWrite,
    ReadOnly,
    WriteOnly,
    ReadWriteOnce,
    WriteOnce,
}

/// `modifiedWriteValue`: what a write does when it does not simply store the value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OnWrite {
    OneToClear,
    OneToSet,
    OneToToggle,
    ZeroToClear,
    ZeroToSet,
    ZeroToToggle,
    Clear,
    Set,
    Modify,
}

/// `readAction`: what a read does to the value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OnRead {
    Clear,
    Set,
    Modify,
}

/// The standard's words, once, for the reader and the writer.
const MODES: [(&str, Mode); 5] = [
    ("read-write", Mode::ReadWrite),
    ("read-only", Mode::ReadOnly),
    ("write-only", Mode::WriteOnly),
    ("read-writeOnce", Mode::ReadWriteOnce),
    ("writeOnce", Mode::WriteOnce),
];
const ON_WRITE: [(&str, OnWrite); 9] = [
    ("oneToClear", OnWrite::OneToClear),
    ("oneToSet", OnWrite::OneToSet),
    ("oneToToggle", OnWrite::OneToToggle),
    ("zeroToClear", OnWrite::ZeroToClear),
    ("zeroToSet", OnWrite::ZeroToSet),
    ("zeroToToggle", OnWrite::ZeroToToggle),
    ("clear", OnWrite::Clear),
    ("set", OnWrite::Set),
    ("modify", OnWrite::Modify),
];
const ON_READ: [(&str, OnRead); 3] =
    [("clear", OnRead::Clear), ("set", OnRead::Set), ("modify", OnRead::Modify)];

fn from_word<T: Copy>(table: &[(&str, T)], word: &str) -> Option<T> {
    table.iter().find(|(w, _)| *w == word).map(|(_, v)| *v)
}

fn to_word<T: PartialEq>(table: &[(&'static str, T)], value: &T) -> &'static str {
    table.iter().find(|(_, v)| v == value).map_or("", |(w, _)| w)
}

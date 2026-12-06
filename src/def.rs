//! Unified DEF reader — parsed **once** into both views the engines need:
//!
//! - **signal `NETS`** (routed geometry in microns) → [`DefNet`] / [`Segment`],
//!   what RC **extraction** consumes;
//! - **`SPECIALNETS`** power grid (geometry in DB units) → [`NetGeom`] / [`Seg`]
//!   plus **`COMPONENTS`** placement → [`Comp`], what **PDN / IR-drop** consumes.
//!
//! Superset of the two readers the engines historically kept separately. One
//! tokenize + scale; the signal pass (µm, `f64`) and the power/components pass
//! (DBU, `i64`) run over the same token stream. `( * y )` / `( x * )` shorthand is
//! resolved in both. Pure std — unit-tested offline.

use crate::names::unescape;
use std::collections::BTreeMap;

// ─────────────────────────── signal view (extraction, µm) ──────────────────────

#[derive(Debug, Clone)]
pub struct Segment {
    pub layer: String,
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
    /// Drawn routing width (µm) when a non-default rule (NDR / `TAPERRULE`) sets
    /// one; `0.0` means "use the layer's default width" (the LEF routing width).
    pub width_um: f64,
}

impl Segment {
    /// A wire segment with the layer's default width (`width_um == 0`).
    pub fn wire(layer: impl Into<String>, x0: f64, y0: f64, x1: f64, y1: f64) -> Segment {
        Segment {
            layer: layer.into(),
            x0,
            y0,
            x1,
            y1,
            width_um: 0.0,
        }
    }

    /// Manhattan length in microns.
    pub fn len_um(&self) -> f64 {
        (self.x1 - self.x0).abs() + (self.y1 - self.y0).abs()
    }
    pub fn is_horizontal(&self) -> bool {
        (self.y1 - self.y0).abs() < 1e-9 && (self.x1 - self.x0).abs() > 1e-9
    }
    pub fn is_vertical(&self) -> bool {
        (self.x1 - self.x0).abs() < 1e-9 && (self.y1 - self.y0).abs() > 1e-9
    }
    /// Footprint rectangle (xmin, ymin, xmax, ymax) when swept by `width`.
    pub fn footprint(&self, width: f64) -> (f64, f64, f64, f64) {
        let hw = width / 2.0;
        let (xlo, xhi) = (self.x0.min(self.x1), self.x0.max(self.x1));
        let (ylo, yhi) = (self.y0.min(self.y1), self.y0.max(self.y1));
        if self.is_horizontal() {
            (xlo, ylo - hw, xhi, yhi + hw)
        } else if self.is_vertical() {
            (xlo - hw, ylo, xhi + hw, yhi)
        } else {
            (xlo, ylo, xhi, yhi)
        }
    }
}

/// A via placement inside a net's routing.
///
/// DEF states a via as a **point** plus the name of a LEF via, declared while routing on
/// `layer` — `NEW met1 ( 230690 1040230 ) M1M2_PR`. That point is a connection between two
/// layers, and it need not be an endpoint of the wire on the layer the via reaches: it very
/// often lands **mid-span** of it.
///
/// So the location is load-bearing. Keeping only a count — which is all this reader used to do
/// — leaves a consumer no way to know that a wire has to be split there, and the branch beyond
/// the via silently becomes a separate, unreachable piece of the net.
#[derive(Debug, Clone)]
pub struct ViaPoint {
    pub x: f64,
    pub y: f64,
    /// The routing layer in effect where the via was declared.
    pub layer: String,
    /// The LEF via name, e.g. `M1M2_PR`.
    pub name: String,
}

#[derive(Debug, Clone, Default)]
pub struct DefNet {
    pub name: String,
    /// The name **exactly as the DEF spelled it**, escaping intact — `CFG_REG\[0\]`, not
    /// `CFG_REG[0]`.
    ///
    /// [`name`](Self::name) is unescaped so it joins against the netlist and the SPEF, and that
    /// is the right canonical form for matching. But unescaping DESTROYS information a writer
    /// needs: `count[0]` and `CFG_REG\[0\]` unescape to names that look alike, while meaning
    /// different things — bit 0 of a bus, versus a scalar net whose own name contains brackets
    /// (what synthesis produces when it flattens a bus into `wire \CFG_REG[0] ;`).
    ///
    /// Nothing downstream can recover the distinction from the canonical name alone, so a writer
    /// that re-derives escaping gets it wrong in one direction or the other. vyges-extract emits
    /// this field verbatim into its SPEF name map; DEF and SPEF escape the same way, so
    /// round-tripping the source spelling is both correct and lossless.
    pub raw_name: String,
    pub pins: Vec<(String, String)>, // (instance, pin)
    pub segments: Vec<Segment>,
    pub vias: usize,
    /// Where each of those vias sits. See [`ViaPoint`].
    pub via_points: Vec<ViaPoint>,
}

impl DefNet {
    /// The name to WRITE into a downstream format: the source spelling when we have one,
    /// otherwise the canonical name.
    ///
    /// The fallback is what makes this safe for nets that never came from a DEF at all — the
    /// `gds → DefNet` front-end synthesises nets from traced geometry, so there is no original
    /// spelling to preserve and `raw_name` is empty. Reading the field directly would write an
    /// empty name into a SPEF name map there; a reader would take the whole file as junk.
    pub fn write_name(&self) -> &str {
        if self.raw_name.is_empty() {
            &self.name
        } else {
            &self.raw_name
        }
    }
}

// ─────────────────────────── power view (PDN, DBU) ─────────────────────────────

#[derive(Debug, Clone)]
pub struct Seg {
    pub layer: String,
    pub width_dbu: f64,
    pub x1: i64,
    pub y1: i64,
    pub x2: i64,
    pub y2: i64,
}

#[derive(Debug, Clone, Default)]
pub struct NetGeom {
    pub name: String,
    pub use_power: bool,
    pub segs: Vec<Seg>,
    pub vias: Vec<(i64, i64)>,
    /// The same vias, each with the name of the via definition that placed it.
    ///
    /// A via's resistance is the cut layer's per-cut resistance divided by the number of
    /// cuts, and **neither is knowable from the point alone** — both live in the `VIAS`
    /// definition this names (see [`ViaDef`]). Parallel to `vias`, same order.
    pub via_names: Vec<(String, i64, i64)>,
    /// Every listed coordinate with its wire layer (incl. via-only landings).
    pub points: Vec<(String, i64, i64)>,
}

/// A block terminal from the DEF `PINS` section, with its port shapes in absolute DBU.
///
/// This is where the design says **the supply actually enters the die**. A PDN analysis that
/// treats the whole top metal as an ideal source instead of these shapes understates IR drop,
/// because it removes resistance the real supply has to cross.
///
/// The rectangles as written are relative to the pin's `PLACED`/`FIXED` origin; `shapes` holds
/// them already oriented and translated, so a consumer never repeats that transform.
#[derive(Debug, Clone, Default)]
pub struct DefPin {
    pub name: String,
    /// The net it belongs to (`+ NET <name>`), which is what ties it to a power net.
    pub net: String,
    /// `+ USE POWER` or `+ USE GROUND`.
    pub use_power: bool,
    pub use_ground: bool,
    /// `(layer, x1, y1, x2, y2)` per port rectangle, absolute and normalised so x1<=x2.
    pub shapes: Vec<(String, i64, i64, i64, i64)>,
}

/// A DEF `VIAS` definition — what a via placement actually refers to.
///
/// The name carries no reliable information: a via called `via2_3_…` may bridge met1→met2.
/// `LAYERS <below> <cut> <above>` is authoritative for the cut layer, and `ROWCOL <rows>
/// <cols>` for the cut count (absent means a single cut).
#[derive(Debug, Clone, Default)]
pub struct ViaDef {
    pub name: String,
    /// The cut layer — the middle entry of `LAYERS`, whose LEF `RESISTANCE` is per cut.
    pub cut_layer: String,
    /// The routing layers it bridges (`LAYERS` first and last).
    pub below: String,
    pub above: String,
    /// Cuts in the array: `ROWCOL rows cols` multiplied out, else 1 — or, for a via given by
    /// its shapes and read with the LEF, its rectangles on the cut layer.
    pub cuts: u32,
    /// The layer of each `+ RECT` / `+ POLYGON` shape, in order (a via given by its shapes has
    /// no `LAYERS`: the LEF says which are routing and which the cut).
    pub shape_layers: Vec<String>,
}

/// A placed instance from the DEF `COMPONENTS` section.
#[derive(Debug, Clone)]
pub struct Comp {
    pub name: String,
    pub cell: String,
    /// The placement ORIGIN in DBU — the anchor DEF states, not the cell's centre.
    pub x: i64,
    pub y: i64,
    /// Placement orientation (`N`, `FS`, `E`, …). A 90-degree rotation swaps the cell's
    /// width and height, so anything deriving geometry from a LEF `SIZE` needs it.
    pub orient: String,
    /// Placement status as written: `PLACED`, `FIXED`, `COVER` or `FIRM` (an `UNPLACED`
    /// component has no location and is not listed).
    pub status: String,
    /// `+ HALO [SOFT] left bottom right top` (DBU), if given.
    pub halo: Option<Halo>,
}

/// A component's halo: how far beyond its box each side keeps other cells out. A soft halo
/// is a placement hint only.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Halo {
    pub soft: bool,
    pub left: i64,
    pub bottom: i64,
    pub right: i64,
    pub top: i64,
}

// ─────────────────────────── the unified design ────────────────────────────────

#[derive(Debug, Clone, Default)]
pub struct Def {
    /// DB units per micron (DEF `UNITS DISTANCE MICRONS`). `units_per_um` and
    /// `dbu` are the same value, named for each consumer's historical field.
    pub units_per_um: f64,
    pub dbu: f64,
    /// Signal nets (microns) — RC extraction.
    pub nets: Vec<DefNet>,
    /// Power grid special nets (DB units) — PDN.
    pub power_nets: Vec<NetGeom>,
    /// Placed instances — per-instance current loads.
    pub comps: Vec<Comp>,
    /// `VIAS` definitions, by name — the cut layer and cut count behind each via placement.
    pub via_defs: BTreeMap<String, ViaDef>,
    /// `PINS` — block terminals with their port shapes, absolute. Where supply enters the die.
    pub pins: Vec<DefPin>,
    /// Via placements in routed paths whose two layers could not be found (a LEF via read
    /// without the LEF, or an undefined via): the path stayed on its layer past them, where the
    /// reference continues on the via's other layer. Zero when every switch was known.
    pub unresolved_vias: usize,
    /// `DIEAREA` points as written, in DEF units: two points are a rectangle's corners, more
    /// are a polygon (odb `dieAreaCallback`). Empty when the DEF states none.
    pub die_area: Vec<(i64, i64)>,
    /// `ROW` statements as written, in file order.
    pub rows: Vec<Row>,
    /// `TRACKS` statements as written, in file order.
    pub tracks: Vec<Tracks>,
    /// Floorplan statements (`DIEAREA`, `ROW`, `TRACKS`) that could not be read, each with why.
    pub floorplan_problems: Vec<String>,
}

/// Direction of a `ROW`: odb makes a row vertical only when `DO x BY y` has `y` other than 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RowDir {
    Horizontal,
    Vertical,
}

/// One DEF `ROW name site x y orient [DO nx BY ny [STEP sx sy]] ;`, DEF units.
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    pub name: String,
    pub site: String,
    pub x: i64,
    pub y: i64,
    pub orient: String,
    pub dir: RowDir,
    /// Sites in the row: `nx` (horizontal) or `ny` (vertical); 1 without `DO`.
    pub num_sites: i64,
    /// The STEP along the row direction, when written.
    pub step: Option<i64>,
}

impl Row {
    /// The site pitch odb gives the row (`definRow::begin`): the STEP when written, else the site's
    /// extent along the row after orientation (the sites abut). `Err` where odb ignores the row:
    /// a site the LEF does not define, or a STEP smaller than the site extent on a row of more
    /// than one site (overlapping sites).
    pub fn site_pitch(&self, lef: &crate::lef::Lef, units_per_um: f64) -> Result<i64, String> {
        let Some((w, h)) = lef.sites.get(&self.site).and_then(|s| s.size_um) else {
            return Err(format!("row {}: undefined site {}", self.name, self.site));
        };
        let (w, h) = ((w * units_per_um).round() as i64, (h * units_per_um).round() as i64);
        // a quarter turn (E, W, FE, FW) swaps the site's width and height
        let turned = matches!(self.orient.as_str(), "E" | "W" | "FE" | "FW");
        let (dx, dy) = if turned { (h, w) } else { (w, h) };
        let extent = if self.dir == RowDir::Vertical { dy } else { dx };
        let pitch = self.step.unwrap_or(extent);
        if self.num_sites > 1 && pitch < extent {
            return Err(format!(
                "row {}: site spacing {pitch} smaller than the site extent {extent}; sites overlap",
                self.name
            ));
        }
        Ok(pitch)
    }
}

/// Axis of a `TRACKS` pattern: `X` tracks are vertical lines at x positions, `Y` horizontal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackAxis {
    X,
    Y,
}

/// One DEF `TRACKS {X|Y} start DO n STEP s [MASK m [SAMEMASK]] [LAYER l ...] ;`, DEF units.
/// odb adds the pattern to each named layer's track grid (`definTracks::tracksLayer`).
#[derive(Debug, Clone, PartialEq)]
pub struct Tracks {
    pub axis: TrackAxis,
    pub start: i64,
    pub count: i64,
    pub step: i64,
    /// `MASK m`: the mask of the first track, 0 when not written.
    pub first_mask: i64,
    pub same_mask: bool,
    pub layers: Vec<String>,
}

impl ViaDef {
    /// A via given by its shapes: its routing layers (bottom, top) and cut from the LEF stack.
    fn resolve_shapes(&mut self, lef: &crate::lef::Lef) {
        let pos = |l: &str| lef.routing_order.iter().position(|r| r == l);
        if !self.below.is_empty() {
            // A `LAYERS` via: the reference keeps the three names as written (bottom, cut, top),
            // then builds a box on each, and every box widens the via's bottom and top to the
            // lowest and highest layer in the stack. Written out of order (`LAYERS metal4
            // metal5 via4`), the via still joins metal4 and metal5, not a cut layer.
            let mut routing: Vec<&String> = [&self.below, &self.cut_layer, &self.above].into_iter().filter(|l| pos(l).is_some()).collect();
            routing.sort_by_key(|l| pos(l));
            if let [b, .., t] = routing[..] {
                (self.below, self.above) = (b.to_string(), t.to_string());
            }
            return;
        }
        if self.shape_layers.is_empty() {
            return;
        }
        let mut routing: Vec<&String> = self.shape_layers.iter().filter(|l| pos(l).is_some()).collect();
        routing.sort_by_key(|l| pos(l));
        routing.dedup();
        if let (Some(b), Some(t)) = (routing.first(), routing.last()) {
            (self.below, self.above) = (b.to_string(), t.to_string());
        }
        let cut: Vec<&String> = self.shape_layers.iter().filter(|l| pos(l).is_none() && lef.layers.contains_key(l.as_str())).collect();
        if let Some(c) = cut.first() {
            self.cut_layer = c.to_string();
            self.cuts = cut.iter().filter(|l| l == &c).count() as u32;
        }
    }
}

/// The two routing layers of a via, as the reference finds them for a path: the technology's
/// via first, then the design's (`VIAS`). A path on one of the two continues on the other.
struct Vias<'a> {
    lef: Option<&'a crate::lef::Lef>,
    defs: &'a BTreeMap<String, ViaDef>,
    /// Vias whose layers were unknown AND that a segment followed (so it may be on the wrong
    /// layer). A via that ends its path changes nothing and is not counted.
    unresolved: std::cell::Cell<usize>,
    /// The last via could not switch the layer; cleared by the next segment or a new path.
    stale: std::cell::Cell<bool>,
}

impl Vias<'_> {
    fn layers(&self, name: &str) -> Option<(String, String)> {
        if let Some(lef) = self.lef {
            if let Some(ls) = lef.vias.get(name) {
                let pos = |l: &str| lef.routing_order.iter().position(|r| r == l);
                let mut r: Vec<&String> = ls.iter().filter(|l| pos(l).is_some()).collect();
                r.sort_by_key(|l| pos(l));
                if let (Some(b), Some(t)) = (r.first(), r.last()) {
                    return Some((b.to_string(), t.to_string()));
                }
            }
        }
        self.defs.get(name).filter(|v| !v.below.is_empty() && !v.above.is_empty()).map(|v| (v.below.clone(), v.above.clone()))
    }

    /// The layer a path is on past via `name`, from `cur`: the via's other layer, or `cur`
    /// unchanged when the via's layers are unknown or do not include `cur`.
    fn exit(&self, name: &str, cur: &str) -> String {
        match self.layers(name) {
            Some((b, t)) if t == cur => b,
            Some((b, t)) if b == cur => t,
            _ => {
                self.stale.set(true);
                cur.to_string()
            }
        }
    }

    /// A segment is being added on the path's current layer.
    fn segment(&self) {
        if self.stale.replace(false) {
            self.unresolved.set(self.unresolved.get() + 1);
        }
    }

    /// A new path starts (its layer is stated).
    fn new_path(&self) {
        self.stale.set(false);
    }
}


const POWER_NAMES: &[&str] = &["VPWR", "VDD", "VCCD", "VCC", "VDDP"];

impl Def {
    /// The power net to analyze: `USE POWER`, else a known power name, else first.
    pub fn power_net(&self) -> Option<&NetGeom> {
        self.power_nets
            .iter()
            .find(|n| n.use_power)
            .or_else(|| {
                self.power_nets
                    .iter()
                    .find(|n| POWER_NAMES.contains(&n.name.as_str()))
            })
            .or_else(|| self.power_nets.first())
    }

    pub fn parse(text: &str) -> Result<Def, DefError> {
        Def::parse_inner(text, None)
    }

    /// [`Def::parse`] with the technology LEF, as the reference reads a DEF into a database that
    /// holds the technology: a routed path continues, after a via, on that via's OTHER layer —
    /// see [`Vias`] — which needs the LEF's vias and layer stack. Without it only vias the DEF
    /// itself defines by `LAYERS` can switch the layer.
    pub fn parse_with(text: &str, lef: &crate::lef::Lef) -> Result<Def, DefError> {
        Def::parse_inner(text, Some(lef))
    }

    fn parse_inner(text: &str, lef: Option<&crate::lef::Lef>) -> Result<Def, DefError> {
        let tv = tokenize(text);
        let scale = units(&tv);
        let ndr = parse_ndr(&tv, scale);
        let tref: Vec<&str> = tv.iter().map(|s| s.as_str()).collect();
        let mut via_defs = parse_vias(&tref);
        if let Some(l) = lef {
            for v in via_defs.values_mut() {
                v.resolve_shapes(l);
            }
        }
        let vias = Vias { lef, defs: &via_defs, unresolved: std::cell::Cell::new(0), stale: std::cell::Cell::new(false) };
        let nets = parse_signal(&tv, scale, &ndr, &vias)?;
        let power_nets = match section_start(&tref, "SPECIALNETS") {
            Some(s) => parse_specialnets(&tref[s + 1..section_end(&tref, "SPECIALNETS", s)], &vias),
            None => Vec::new(),
        };
        let unresolved_vias = vias.unresolved.get();
        let comps = parse_components(&tref);
        let fp = parse_floorplan(&tref);
        let pins = parse_pins(&tref);
        let mut nets = nets;
        attach_pins(&mut nets, &pins);
        connect_once(&mut nets);
        Ok(Def {
            units_per_um: scale,
            dbu: scale,
            nets,
            power_nets,
            comps,
            via_defs,
            pins,
            unresolved_vias,
            die_area: fp.die_area,
            rows: fp.rows,
            tracks: fp.tracks,
            floorplan_problems: fp.problems,
        })
    }

    pub fn load(path: &str) -> Result<Def, DefError> {
        let text = std::fs::read_to_string(path).map_err(|e| DefError(format!("{path}: {e}")))?;
        Def::parse(&text)
    }

    /// [`Def::load`] with the technology LEF — see [`Def::parse_with`].
    pub fn load_with(path: &str, lef: &crate::lef::Lef) -> Result<Def, DefError> {
        let text = std::fs::read_to_string(path).map_err(|e| DefError(format!("{path}: {e}")))?;
        Def::parse_with(&text, lef)
    }
}

#[derive(Debug)]
pub struct DefError(pub String);
impl std::fmt::Display for DefError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "def error: {}", self.0)
    }
}
impl std::error::Error for DefError {}

/// Module-level `parse`/`load` (extraction historically called `def::parse`).
pub fn parse(text: &str) -> Result<Def, DefError> {
    Def::parse(text)
}
pub fn load(path: &str) -> Result<Def, DefError> {
    Def::load(path)
}

// ─────────────────────────── shared tokenize / units ───────────────────────────

/// Tokenize DEF, treating `(`, `)`, and `;` as standalone tokens — with the reference lexer's
/// two other rules: `#` starts a comment to the end of the line, and a quoted string is ONE token
/// (its `;` and parentheses are text).
///
/// ⛔ Without them `( uE A ) # was ( uW A )` gave the net a phantom connection, and a quoted
/// property value holding `;` ended its statement early.
fn tokenize(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let flush = |cur: &mut String, out: &mut Vec<String>| {
        if !cur.is_empty() {
            out.push(std::mem::take(cur));
        }
    };
    let mut it = text.chars().peekable();
    while let Some(ch) = it.next() {
        match ch {
            '#' if cur.is_empty() => {
                for c in it.by_ref() {
                    if c == '\n' {
                        break;
                    }
                }
            }
            '"' if cur.is_empty() => {
                cur.push('"');
                for c in it.by_ref() {
                    cur.push(c);
                    if c == '"' {
                        break;
                    }
                }
                flush(&mut cur, &mut out);
            }
            '(' | ')' | ';' => {
                flush(&mut cur, &mut out);
                out.push(ch.to_string());
            }
            c if c.is_whitespace() => flush(&mut cur, &mut out),
            c => cur.push(c),
        }
    }
    flush(&mut cur, &mut out);
    out
}

/// `UNITS DISTANCE MICRONS <n>` → n; without the statement, 100 — the reference's default
/// (DEF's own), where 1000 put every coordinate ten times too small.
fn units(t: &[String]) -> f64 {
    for w in t.windows(4) {
        if w[0] == "UNITS" && w[1] == "DISTANCE" && w[2] == "MICRONS" {
            if let Ok(n) = w[3].trim_end_matches(';').parse::<f64>() {
                return n;
            }
        }
    }
    100.0
}

// ─────────────────────────── signal pass (extraction) ──────────────────────────

fn is_decoration(tok: &str) -> bool {
    matches!(tok, "TAPER" | "TAPERRULE" | "RECT" | "STYLE" | "ORIENT")
}

/// A via's rotation, written right after its name (`M2M3_PR FS`) — not a via of its own.
fn is_orient(tok: &str) -> bool {
    matches!(tok, "N" | "S" | "E" | "W" | "FN" | "FS" | "FE" | "FW")
}

fn coord(tok: &str, prev: f64, scale: f64) -> Result<f64, DefError> {
    if tok == "*" {
        Ok(prev)
    } else {
        tok.parse::<f64>()
            .map(|v| v / scale)
            .map_err(|_| DefError(format!("bad coordinate {tok:?}")))
    }
}

/// Parse the `NONDEFAULTRULES` section into `rule -> layer -> width (µm)`. A net or
/// wire that references one of these rules draws wider/narrower than the default, so
/// its resistance differs — the extractor reads the width off each segment.
fn parse_ndr(t: &[String], scale: f64) -> BTreeMap<String, BTreeMap<String, f64>> {
    let mut out: BTreeMap<String, BTreeMap<String, f64>> = BTreeMap::new();
    let Some(start) = t.iter().position(|x| x == "NONDEFAULTRULES") else {
        return out;
    };
    let end = (start..t.len())
        .find(|&i| t[i] == "END" && t.get(i + 1).map(String::as_str) == Some("NONDEFAULTRULES"))
        .unwrap_or(t.len());
    let mut rule: Option<String> = None;
    let mut pend_layer: Option<String> = None;
    let mut i = start + 1;
    while i < end {
        match t[i].as_str() {
            "-" => {
                rule = t.get(i + 1).cloned();
                pend_layer = None;
                i += 2;
            }
            "LAYER" => {
                pend_layer = t.get(i + 1).cloned();
                i += 2;
            }
            "WIDTH" => {
                if let (Some(r), Some(l)) = (&rule, &pend_layer) {
                    if let Some(w) = t
                        .get(i + 1)
                        .and_then(|s| s.trim_end_matches(';').parse::<f64>().ok())
                    {
                        out.entry(r.clone())
                            .or_default()
                            .insert(l.clone(), w / scale);
                    }
                }
                pend_layer = None;
                i += 2;
            }
            _ => i += 1,
        }
    }
    out
}

fn parse_signal(
    t: &[String],
    scale: f64,
    ndr: &BTreeMap<String, BTreeMap<String, f64>>,
    vias: &Vias,
) -> Result<Vec<DefNet>, DefError> {
    let mut nets = Vec::new();
    let tref: Vec<&str> = t.iter().map(String::as_str).collect();
    let mut i = match section_start(&tref, "NETS") {
        Some(p) => p,
        None => return Ok(nets), // no signal nets
    };
    while i < t.len() && t[i] != ";" {
        i += 1;
    }
    i += 1;

    while i < t.len() {
        if t[i] == "END" {
            break;
        }
        if t[i] != "-" {
            i += 1;
            continue;
        }
        i += 1; // consume '-'
        // ESCAPED, LIKE EVERY OTHER NAME IN THE FLOW. DEF writes a bussed net as
        // `CFG_REG\[0\]` because `[` is its BUSBITCHARS delimiter. Left escaped, the name
        // matches nothing anywhere else: the SPEF extracted from this very DEF calls the same
        // net `CFG_REG[0]`, and so does the netlist. On real designs that was 10-20% of nets —
        // every bussed one — joining to nothing, with both readers reporting success.
        // Both forms are kept: `name` canonical (so it joins), `raw_name` as written (so a writer
        // can reproduce the escaping it cannot re-derive). See [`DefNet::raw_name`].
        let raw_name = t.get(i).cloned().unwrap_or_default();
        let name = unescape(&raw_name);
        i += 1;

        let mut net = DefNet {
            name,
            raw_name,
            ..DefNet::default()
        };
        let mut in_routing = false;
        // Has any `+` attribute been seen? Past the first one, no group is a connection.
        let mut seen_plus = false;
        let mut layer: Option<String> = None;
        let mut prev: Option<(f64, f64)> = None;
        // non-default routing rule: net-level (`+ NONDEFAULTRULE r`) or per-wire
        // (`TAPERRULE r`); the per-wire override wins while it is in effect.
        let mut net_rule: Option<String> = None;
        let mut wire_rule: Option<String> = None;
        let mut virtual_next = false;
        // width (µm) for the current layer under the effective rule (0 = default)
        let width_of = |layer: &Option<String>, wire: &Option<String>, net: &Option<String>| {
            let rule = wire.as_ref().or(net.as_ref());
            match (rule, layer) {
                (Some(r), Some(l)) => ndr.get(r).and_then(|m| m.get(l)).copied().unwrap_or(0.0),
                _ => 0.0,
            }
        };

        while i < t.len() && t[i] != ";" {
            match t[i].as_str() {
                "+" => {
                    seen_plus = true;
                    let status = t.get(i + 1).map(String::as_str).unwrap_or("");
                    if matches!(status, "ROUTED" | "FIXED" | "COVER" | "NOSHIELD") {
                        in_routing = true;
                        layer = t.get(i + 2).cloned();
                        vias.new_path();
                        prev = None;
                        wire_rule = None;
                        i += 3;
                    } else if status == "NONDEFAULTRULE" {
                        net_rule = t.get(i + 2).cloned();
                        in_routing = false;
                        i += 3;
                    } else {
                        // ⛔ ANY OTHER attribute ends the wiring. `+ USE SIGNAL`, `+ SOURCE
                        // TIMING`, `+ WEIGHT 2` after the routing — where the reference's own
                        // writer puts them — were read as vias at the last point, one per word.
                        in_routing = false;
                        i += 1;
                    }
                }
                // `MASK n` colours the next segment or via; its digit is not a via
                "MASK" => i += if t.get(i + 1).is_some_and(|d| d.parse::<u32>().is_ok()) { 2 } else { 1 },
                // `VIRTUAL ( x y )` is a jump to a new point, not metal
                "VIRTUAL" => {
                    virtual_next = true;
                    i += 1;
                }
                "NEW" => {
                    layer = t.get(i + 1).cloned();
                    vias.new_path();
                    prev = None;
                    wire_rule = None;
                    i += 2;
                }
                "TAPERRULE" => {
                    wire_rule = t.get(i + 1).cloned();
                    i += 2;
                }
                // `RECT ( dx1 dy1 dx2 dy2 )` is a patch of metal stated as an OFFSET
                // rectangle from the preceding point, not a route to somewhere. Skipping the
                // keyword alone leaves its parenthesised body to be read as a coordinate —
                // and since the offsets are small signed numbers, that draws a wire from the
                // routing point to somewhere near the origin. Two of those in one net meet
                // there and tie distant parts of it together, which is a loop in the
                // extracted RC. Skip the keyword AND its group.
                //
                // The patch itself is dropped, as the reference's extraction drops it: its RC
                // network is built from the wire's paths, which hide patches, and a patch's shape
                // has no RC segment to charge — a routed design extracted with and without its
                // patches gives the same parasitics there, net for net.
                "RECT" => {
                    i += 1;
                    if t.get(i).map(String::as_str) == Some("(") {
                        while i < t.len() && t[i] != ")" {
                            i += 1;
                        }
                        i += 1; // past ')'
                    }
                }
                "(" => {
                    let mut j = i + 1;
                    let mut inner = Vec::new();
                    while j < t.len() && t[j] != ")" {
                        inner.push(t[j].clone());
                        j += 1;
                    }
                    // CONNECTIONS COME FIRST. A net statement lists its `( inst pin )`
                    // connections and only then its `+` attributes, so a parenthesised group
                    // after the first `+` belongs to that attribute — it is not a connection.
                    //
                    // Keying on "not yet routing" instead was silently wrong for any attribute
                    // that carries coordinates before the wiring does. `+ VPIN vp LAYER met2
                    // ( -50 -50 ) ( 50 50 ) PLACED ( 3000 3000 ) N` is valid DEF 5.8, and gave
                    // the net three extra pins named after its own coordinates — connectivity
                    // invented out of geometry, which extraction then builds an RC network to.
                    if !seen_plus {
                        if inner.len() >= 2 {
                            net.pins.push((unescape(&inner[0]), unescape(&inner[1])));
                        }
                    } else if in_routing && inner.len() >= 2 {
                        let (px, py) = prev.unwrap_or((0.0, 0.0));
                        let x = coord(&inner[0], px, scale)?;
                        let y = coord(&inner[1], py, scale)?;
                        let jump = std::mem::take(&mut virtual_next);
                        if let (Some(l), Some((ox, oy)), false) = (&layer, prev, jump) {
                            if (x - ox).abs() + (y - oy).abs() > 0.0 {
                                vias.segment();
                                net.segments.push(Segment {
                                    layer: l.clone(),
                                    x0: ox,
                                    y0: oy,
                                    x1: x,
                                    y1: y,
                                    width_um: width_of(&layer, &wire_rule, &net_rule),
                                });
                            }
                        }
                        prev = Some((x, y));
                    }
                    i = j + 1;
                }
                tok if is_decoration(tok) => {
                    i += 1;
                }
                tok if in_routing && is_orient(tok) && i > 0 && t[i - 1] != ")" => {
                    i += 1;
                }
                _ => {
                    if in_routing {
                        net.vias += 1;
                        // `prev` is the point the via sits at: DEF writes the coordinate first
                        // and the via name immediately after it.
                        if let (Some((x, y)), Some(l)) = (prev, &layer) {
                            net.via_points.push(ViaPoint {
                                x,
                                y,
                                layer: l.clone(),
                                name: t[i].clone(),
                            });
                        }
                        // the path goes on from the via's other layer
                        if let Some(l) = layer.as_mut() {
                            *l = vias.exit(&t[i], l);
                        }
                    }
                    i += 1;
                }
            }
        }
        nets.push(net);
        i += 1; // past ';'
    }
    Ok(nets)
}

// ─────────────────────────── power / components pass (PDN) ──────────────────────

/// Find a DEF **section header**, not merely the keyword.
///
/// A section opens as `KEYWORD <count> ;` and closes as `END KEYWORD`. Scanning the token
/// stream for the bare keyword instead finds it wherever it occurs — as a property name, a
/// component or net name, an entry in `PROPERTYDEFINITIONS`. The result is not a parse error:
/// the reader takes the boundary from the wrong place and returns a different design without
/// complaint. Measured: a `PROPERTYDEFINITIONS` entry naming `SPECIALNETS` made the COMPONENTS
/// section parse as the power grid, inventing a power net per instance — and the power grid is
/// what the extractor uses to decide which wires are shielded from each other.
///
/// Requiring the header shape costs two token comparisons and removes the whole class.
fn section_start(toks: &[&str], name: &str) -> Option<usize> {
    (0..toks.len()).find(|&i| {
        toks[i] == name
            && toks
                .get(i + 1)
                .is_some_and(|c| c.parse::<i64>().is_ok())
            && toks.get(i + 2) == Some(&";")
    })
}

/// The matching `END <name>`, searched from the header.
fn section_end(toks: &[&str], name: &str, from: usize) -> usize {
    (from..toks.len())
        .find(|&i| toks[i] == "END" && toks.get(i + 1) == Some(&name))
        .unwrap_or(toks.len())
}

#[derive(Default)]
struct Floorplan {
    die_area: Vec<(i64, i64)>,
    rows: Vec<Row>,
    tracks: Vec<Tracks>,
    problems: Vec<String>,
}

/// Sections that end at `END <name>`; a `ROW` or `TRACKS` inside one (a PROPERTYDEFINITIONS entry
/// `ROW p STRING ;`) is not a floorplan statement.
const SECTIONS: &[&str] = &[
    "PROPERTYDEFINITIONS", "VIAS", "STYLES", "NONDEFAULTRULES", "REGIONS", "COMPONENTS", "PINS",
    "PINPROPERTIES", "BLOCKAGES", "SLOTS", "FILLS", "SPECIALNETS", "NETS", "SCANCHAINS", "GROUPS",
];

/// The top-level `DIEAREA`, `ROW` and `TRACKS` statements, in file order.
fn parse_floorplan(toks: &[&str]) -> Floorplan {
    let mut fp = Floorplan::default();
    let mut i = 0;
    while i < toks.len() {
        let t = toks[i];
        if SECTIONS.contains(&t) {
            // to its `END <name>`
            i += 1;
            while i + 1 < toks.len() && !(toks[i] == "END" && toks[i + 1] == t) {
                i += 1;
            }
            i += 2;
            continue;
        }
        if t == "BEGINEXT" {
            while i < toks.len() && toks[i] != "ENDEXT" {
                i += 1;
            }
            i += 1;
            continue;
        }
        if t == "END" {
            i += 2;
            continue;
        }
        let end = toks[i..].iter().position(|x| *x == ";").map_or(toks.len(), |k| i + k);
        let stmt = &toks[i..end];
        let read = match t {
            "DIEAREA" => die_area(stmt).map(|p| fp.die_area = p),
            "ROW" => row(stmt).map(|r| fp.rows.push(r)),
            "TRACKS" => tracks(stmt).map(|r| fp.tracks.push(r)),
            _ => Ok(()),
        };
        if let Err(e) = read {
            fp.problems.push(format!("{t}: {e}: `{}`", stmt.join(" ")));
        }
        i = end + 1;
    }
    fp
}

fn int(t: &str) -> Result<i64, String> {
    // DEF numbers are integers; a number with a point is truncated, as odb's row and track
    // callbacks pass the parser's double into an `int` parameter
    t.parse::<i64>().or_else(|_| t.parse::<f64>().map(|v| v as i64)).map_err(|_| format!("`{t}` is not a number"))
}

/// `DIEAREA ( x y ) ( x y ) ...` — at least two points (odb: "missing point(s)" otherwise).
fn die_area(stmt: &[&str]) -> Result<Vec<(i64, i64)>, String> {
    let mut pts = Vec::new();
    let mut k = 1;
    while k < stmt.len() {
        match stmt[k..] {
            ["(", x, y, ")", ..] => {
                pts.push((int(x)?, int(y)?));
                k += 4;
            }
            _ => return Err(format!("unexpected `{}`", stmt[k])),
        }
    }
    if pts.len() < 2 {
        return Err("missing point(s)".to_string());
    }
    Ok(pts)
}

/// `ROW name site x y orient [DO nx BY ny [STEP sx sy]] [+ PROPERTY ...]` — direction and site
/// count as odb's `rowCallback`: horizontal with `nx` sites when `ny` is 1, else vertical with `ny`.
fn row(stmt: &[&str]) -> Result<Row, String> {
    let [_, name, site, x, y, orient, rest @ ..] = stmt else {
        return Err("too few fields".to_string());
    };
    let mut r = Row {
        name: name.to_string(),
        site: site.to_string(),
        x: int(x)?,
        y: int(y)?,
        orient: orient.to_string(),
        dir: RowDir::Horizontal,
        num_sites: 1,
        step: None,
    };
    if let ["DO", nx, "BY", ny, more @ ..] = rest {
        let (nx, ny) = (int(nx)?, int(ny)?);
        let step = match more {
            ["STEP", sx, sy, ..] => Some((int(sx)?, int(sy)?)),
            _ => None,
        };
        if ny == 1 {
            r.num_sites = nx;
            r.step = step.map(|s| s.0);
        } else {
            r.dir = RowDir::Vertical;
            r.num_sites = ny;
            r.step = step.map(|s| s.1);
        }
    }
    Ok(r)
}

/// `TRACKS {X|Y} start DO n STEP s [MASK m [SAMEMASK]] [LAYER l ...]`.
fn tracks(stmt: &[&str]) -> Result<Tracks, String> {
    let [_, axis, start, "DO", count, "STEP", step, rest @ ..] = stmt else {
        return Err("expected `TRACKS {X|Y} start DO n STEP s`".to_string());
    };
    let axis = match *axis {
        "X" => TrackAxis::X,
        "Y" => TrackAxis::Y,
        a => return Err(format!("axis `{a}` is not X or Y")),
    };
    let mut t = Tracks {
        axis,
        start: int(start)?,
        count: int(count)?,
        step: int(step)?,
        first_mask: 0,
        same_mask: false,
        layers: Vec::new(),
    };
    let mut k = 0;
    while k < rest.len() {
        match rest[k] {
            "MASK" => {
                let m = rest.get(k + 1).ok_or("MASK without a number")?;
                t.first_mask = int(m)?;
                k += 2;
            }
            "SAMEMASK" => {
                t.same_mask = true;
                k += 1;
            }
            "LAYER" => k += 1,
            name => {
                t.layers.push(name.to_string());
                k += 1;
            }
        }
    }
    Ok(t)
}

fn parse_components(toks: &[&str]) -> Vec<Comp> {
    let Some(s) = section_start(toks, "COMPONENTS") else {
        return Vec::new();
    };
    let end = section_end(toks, "COMPONENTS", s);
    let body = &toks[s + 1..end];
    let mut comps = Vec::new();
    let mut i = 0;
    while i < body.len() {
        if body[i] == "-" {
            let name = unescape(body.get(i + 1).copied().unwrap_or(""));
            let cell = unescape(body.get(i + 2).copied().unwrap_or(""));
            let mut j = i + 3;
            let mut xy = None;
            let mut orient = String::from("N");
            let mut status = String::new();
            let mut halo = None;
            while j < body.len() && body[j] != ";" && body[j] != "-" {
                if matches!(body[j], "PLACED" | "FIXED" | "COVER" | "FIRM") && body.get(j + 1) == Some(&"(") {
                    let x = body.get(j + 2).and_then(|t| t.parse().ok());
                    let y = body.get(j + 3).and_then(|t| t.parse().ok());
                    if let (Some(x), Some(y)) = (x, y) {
                        xy = Some((x, y));
                        status = body[j].to_string();
                    }
                    // `( x y ) <orient>` — the token after the closing paren
                    if let Some(o) = body.get(j + 5) {
                        if o.chars().all(|c| c.is_ascii_alphanumeric()) {
                            orient = o.to_string();
                        }
                    }
                    j += 6;
                    continue;
                }
                // + HALO [SOFT] left bottom right top
                if body[j] == "HALO" && body.get(j.wrapping_sub(1)) == Some(&"+") {
                    let soft = body.get(j + 1) == Some(&"SOFT");
                    let k = j + 1 + usize::from(soft);
                    let v: Vec<i64> = (k..k + 4).filter_map(|t| body.get(t).and_then(|t| t.parse().ok())).collect();
                    if let [left, bottom, right, top] = v[..] {
                        halo = Some(Halo { soft, left, bottom, right, top });
                    }
                    j = k + 4;
                    continue;
                }
                j += 1;
            }
            if let Some((x, y)) = xy {
                if !name.is_empty() && !cell.is_empty() {
                    comps.push(Comp {
                        name,
                        cell,
                        x,
                        y,
                        orient,
                        status,
                        halo,
                    });
                }
            }
            i += 3;
        } else {
            i += 1;
        }
    }
    comps
}

/// Apply a DEF orientation to a point, about the origin. The eight LEF/DEF orientations.
///
/// A rectangle's corners must both be transformed and then re-normalised: `S` maps a
/// lower-left corner to an upper-right one, so carrying the corners through unchanged
/// produces an inverted box that contains nothing.
fn orient_pt(x: i64, y: i64, orient: &str) -> (i64, i64) {
    match orient {
        "N" | "R0" => (x, y),
        "W" | "R90" => (-y, x),
        "S" | "R180" => (-x, -y),
        "E" | "R270" => (y, -x),
        "FN" | "MY" => (-x, y),
        "FS" | "MX" => (x, -y),
        "FW" | "MX90" | "MYR90" => (y, x),
        "FE" | "MY90" | "MXR90" => (-y, -x),
        _ => (x, y),
    }
}

/// Read the `PINS` section: block terminals and their port shapes, placed and oriented.
///
/// Shape: `- <name> + NET <net> + SPECIAL + DIRECTION … + USE POWER + PORT + LAYER <l> ( x1 y1 )
/// ( x2 y2 ) … + FIXED ( ox oy ) <orient> ;`. Several `LAYER` rectangles may share one `PORT`
/// and one placement, which is exactly how a power pin is written — so rectangles are collected
/// and the placement applied to all of them when the entry ends.
/// An instance pin is on one net. The reference connects each `( <inst> <pin> )` in file order
/// and a connection DISCONNECTS the pin from the net it was on, so a pin listed by two nets ends
/// on the later one and the earlier net loses it.
fn connect_once(nets: &mut [DefNet]) {
    let mut last: BTreeMap<(String, String), usize> = BTreeMap::new();
    for (k, n) in nets.iter().enumerate() {
        for (i, p) in &n.pins {
            if i != "PIN" && i != "*" {
                last.insert((i.clone(), p.clone()), k);
            }
        }
    }
    // ... and a connection to the net it is already on changes nothing: listed twice by one
    // net, it is there once
    for (k, n) in nets.iter_mut().enumerate() {
        let mut seen = std::collections::BTreeSet::new();
        n.pins.retain(|(i, p)| {
            i == "PIN" || i == "*" || (last.get(&(i.clone(), p.clone())) == Some(&k) && seen.insert((i.clone(), p.clone())))
        });
    }
}

/// Which nets the block terminals are on, as the reference decides it: a pin is created on the
/// net its `PINS` entry names (`+ NET`), and a `( PIN <name> )` connection in `NETS` creates the
/// pin only when no pin of that name exists — otherwise it changes nothing, so a pin stays on
/// its `PINS` net. The keyword is read without case (`( pin x )`) and kept as `PIN`.
fn attach_pins(nets: &mut [DefNet], pins: &[DefPin]) {
    let on: BTreeMap<&str, &str> = pins.iter().map(|p| (p.name.as_str(), p.net.as_str())).collect();
    for n in nets.iter_mut() {
        for c in n.pins.iter_mut() {
            if c.0 != "PIN" && c.0.eq_ignore_ascii_case("PIN") {
                c.0 = "PIN".to_string();
            }
        }
        let name = n.name.clone();
        n.pins.retain(|(i, p)| i != "PIN" || on.get(p.as_str()).is_none_or(|net| *net == name));
    }
    let index: BTreeMap<String, usize> = nets.iter().enumerate().map(|(k, n)| (n.name.clone(), k)).collect();
    for p in pins.iter().filter(|p| !p.net.is_empty()) {
        if let Some(&k) = index.get(&p.net) {
            let n = &mut nets[k];
            if !n.pins.iter().any(|(i, q)| i == "PIN" && *q == p.name) {
                n.pins.push(("PIN".to_string(), p.name.clone()));
            }
        }
    }
}

/// A `PINS` entry named `<pin>.extra<N>` (or, for a bus bit, `<bus>.extra<N>[<i>]`) is more
/// placements of the pin `<pin>` (`<bus>[<i>]`) when that pin is already defined — the
/// reference's reader adds them to it; otherwise it is a pin of its own, under its full name.
/// `None`: not an extra; `Some(None)`: one bus character without the other, which the reference
/// refuses (the statement is dropped); `Some(Some(base))`: the pin it extends.
fn extra_pin_base(name: &str) -> Option<Option<String>> {
    let k = name.find(".extra")?;
    let tail = &name[k..];
    Some(match (tail.find('['), tail.find(']')) {
        (Some(l), Some(_)) => Some(format!("{}{}", &name[..k], &tail[l..])),
        (None, None) => Some(name[..k].to_string()),
        _ => None,
    })
}

fn parse_pins(toks: &[&str]) -> Vec<DefPin> {
    let mut out = Vec::new();
    let Some(s) = section_start(toks, "PINS") else {
        return out;
    };
    let end = section_end(toks, "PINS", s);
    let mut i = s + 3; // past `PINS <n> ;`

    // rectangles as written (relative to the placement), flushed when the entry closes
    let mut cur: Option<DefPin> = None;
    let mut rel: Vec<(String, i64, i64, i64, i64)> = Vec::new();
    let mut origin = (0i64, 0i64);
    let mut orient = "N".to_string();

    // One PORT's rectangles, placed by that port's own placement. ⛔ Each `+ PORT` carries ITS
    // OWN `PLACED`/`FIXED` — a pad pin entered from several sides is several ports — and one
    // placement per pin put every port's rectangles at the last port's location.
    let place = |p: &mut DefPin, rel: &mut Vec<(String, i64, i64, i64, i64)>, origin: &mut (i64, i64), orient: &mut String| {
        for (layer, x1, y1, x2, y2) in rel.drain(..) {
            let (ax1, ay1) = orient_pt(x1, y1, orient);
            let (ax2, ay2) = orient_pt(x2, y2, orient);
            p.shapes.push((
                layer,
                ax1.min(ax2) + origin.0,
                ay1.min(ay2) + origin.1,
                ax1.max(ax2) + origin.0,
                ay1.max(ay2) + origin.1,
            ));
        }
        *origin = (0, 0);
        *orient = "N".to_string();
    };
    let flush = |cur: &mut Option<DefPin>,
                 rel: &mut Vec<(String, i64, i64, i64, i64)>,
                 origin: &mut (i64, i64),
                 orient: &mut String,
                 out: &mut Vec<DefPin>| {
        if let Some(mut p) = cur.take() {
            place(&mut p, rel, origin, orient);
            match extra_pin_base(&p.name) {
                // an unmatched bus character after `.extra`: the reference drops the statement
                Some(None) => {}
                Some(Some(base)) => match out.iter_mut().find(|q| q.name == base) {
                    Some(q) => {
                        q.shapes.append(&mut p.shapes);
                        q.use_power |= p.use_power;
                        q.use_ground |= p.use_ground;
                    }
                    None => out.push(p),
                },
                None => out.push(p),
            }
        }
        rel.clear();
        *origin = (0, 0);
        *orient = "N".to_string();
    };

    let num = |t: &str| t.parse::<i64>().ok();

    while i < end {
        match toks[i] {
            "-" => {
                flush(&mut cur, &mut rel, &mut origin, &mut orient, &mut out);
                i += 1;
                if i < end {
                    cur = Some(DefPin {
                        name: unescape(toks[i]),
                        ..Default::default()
                    });
                    i += 1;
                }
            }
            "NET" if cur.is_some() && i + 1 < end => {
                cur.as_mut().unwrap().net = unescape(toks[i + 1]);
                i += 2;
            }
            "USE" if cur.is_some() && i + 1 < end => {
                match toks[i + 1] {
                    "POWER" => cur.as_mut().unwrap().use_power = true,
                    "GROUND" => cur.as_mut().unwrap().use_ground = true,
                    _ => {}
                }
                i += 2;
            }
            // a new port: the previous one's rectangles take the previous one's placement
            "PORT" if cur.is_some() => {
                place(cur.as_mut().unwrap(), &mut rel, &mut origin, &mut orient);
                i += 1;
            }
            // + LAYER <l> [MASK n] [SPACING s | DESIGNRULEWIDTH w] ( x1 y1 ) ( x2 y2 ) — the
            // options sit between the layer and its rectangle, so the rectangle is found by
            // looking for it, not at a fixed offset (which dropped every such shape)
            "LAYER" if cur.is_some() && i + 1 < end => {
                let layer = toks[i + 1].to_string();
                let mut k = i + 2;
                while k < end && toks[k] != "(" && toks[k] != "+" && toks[k] != ";" {
                    k += 1;
                }
                if k + 7 < end && toks[k] == "(" && toks[k + 4] == "(" {
                    if let [Some(x1), Some(y1), Some(x2), Some(y2)] = [num(toks[k + 1]), num(toks[k + 2]), num(toks[k + 5]), num(toks[k + 6])] {
                        rel.push((layer, x1, y1, x2, y2));
                    }
                    i = k + 8;
                } else {
                    i = k;
                }
            }
            // + PLACED|FIXED|COVER ( x y ) <orient>
            "PLACED" | "FIXED" | "COVER" if cur.is_some() && i + 5 < end => {
                if toks[i + 1] == "(" {
                    if let (Some(x), Some(y)) = (num(toks[i + 2]), num(toks[i + 3])) {
                        origin = (x, y);
                    }
                    orient = toks[i + 5].to_string();
                }
                i += 6;
            }
            _ => i += 1,
        }
    }
    flush(&mut cur, &mut rel, &mut origin, &mut orient, &mut out);
    out
}

/// Read the `VIAS` section: name -> cut layer + cut count.
///
/// Each entry runs `- <name> + VIARULE … + LAYERS <below> <cut> <above> + ROWCOL <r> <c> … ;`.
/// Only `LAYERS` and `ROWCOL` are read; the rest (cut size, spacing, enclosure) describes
/// geometry we do not model. A `ROWCOL`-less entry is a single cut, which is the DEF default
/// and not an omission.
fn parse_vias(toks: &[&str]) -> BTreeMap<String, ViaDef> {
    let mut out = BTreeMap::new();
    let Some(s) = section_start(toks, "VIAS") else {
        return out;
    };
    let end = section_end(toks, "VIAS", s);
    let mut i = s + 1;
    // skip the count that follows `VIAS`, and its `;`
    while i < end && (toks[i] == ";" || toks[i].parse::<i64>().is_ok()) {
        i += 1;
    }
    let mut cur: Option<ViaDef> = None;
    while i < end {
        match toks[i] {
            "-" => {
                if let Some(v) = cur.take() {
                    out.insert(v.name.clone(), v);
                }
                i += 1;
                if i < end {
                    cur = Some(ViaDef {
                        name: toks[i].to_string(),
                        cuts: 1,
                        ..Default::default()
                    });
                    i += 1;
                }
            }
            "LAYERS" if cur.is_some() => {
                if i + 3 < end {
                    let v = cur.as_mut().unwrap();
                    v.below = toks[i + 1].to_string();
                    v.cut_layer = toks[i + 2].to_string();
                    v.above = toks[i + 3].to_string();
                }
                i += 4;
            }
            "RECT" | "POLYGON" if cur.is_some() && i > 0 && toks[i - 1] == "+" => {
                if let Some(l) = toks.get(i + 1) {
                    cur.as_mut().unwrap().shape_layers.push(l.to_string());
                }
                i += 2;
            }
            "ROWCOL" if cur.is_some() => {
                if i + 2 < end {
                    let r: u32 = toks[i + 1].parse().unwrap_or(1);
                    let c: u32 = toks[i + 2].parse().unwrap_or(1);
                    cur.as_mut().unwrap().cuts = (r * c).max(1);
                }
                i += 3;
            }
            _ => i += 1,
        }
    }
    if let Some(v) = cur.take() {
        out.insert(v.name.clone(), v);
    }
    out
}

/// The SPECIALNETS section, as the reference reads its wiring.
///
/// `ROUTED`, `FIXED`, `COVER` and `SHIELD <net>` all start a path (`<layer> <width>` then points
/// and vias), as does `NEW`; any OTHER `+` attribute (`SOURCE`, `USE`, `WEIGHT`, `PROPERTY`, …)
/// ends the wiring — its words are not vias. A path starts afresh: no segment joins it to the
/// previous path's last point. `+ RECT <layer> ( ) ( )` is a box, not a route; a via followed by
/// `DO n BY m STEP dx dy` is an array of n×m vias. Layer and width do not carry from one net to
/// the next.
fn parse_specialnets(body: &[&str], vias: &Vias) -> Vec<NetGeom> {
    let mut nets: Vec<NetGeom> = Vec::new();
    let mut cur: Option<NetGeom> = None;
    let mut layer = String::new();
    let mut width = 0.0f64;
    let mut last: Option<(i64, i64)> = None;
    let mut wiring = false;
    let mut i = 0;
    let int = |t: Option<&&str>| t.and_then(|v| v.parse::<i64>().ok());
    // `( x y )` at `k` (each coordinate may be `*`, the previous one), and the index past it
    let point = |k: usize, prev: (i64, i64)| -> Option<((i64, i64), usize)> {
        if body.get(k) != Some(&"(") {
            return None;
        }
        let xr = *body.get(k + 1)?;
        let yr = *body.get(k + 2)?;
        let mut j = k + 1;
        while j < body.len() && body[j] != ")" {
            j += 1;
        }
        let x = if xr == "*" { prev.0 } else { xr.parse().ok()? };
        let y = if yr == "*" { prev.1 } else { yr.parse().ok()? };
        Some(((x, y), j + 1))
    };
    while i < body.len() {
        let t = body[i];
        match t {
            "-" => {
                if let Some(n) = cur.take() {
                    nets.push(n);
                }
                let name = unescape(body.get(i + 1).copied().unwrap_or(""));
                cur = Some(NetGeom { name, ..Default::default() });
                (last, wiring, layer, width) = (None, false, String::new(), 0.0);
                i += 2;
            }
            ";" => {
                (last, wiring) = (None, false);
                i += 1;
            }
            "+" => {
                let kw = body.get(i + 1).copied().unwrap_or("");
                match kw {
                    // `<status> <layer> <width>`; ⛔ a bare `+ FIXED ;` is legal and has no path —
                    // reading on past its `;` swallowed the next net's header
                    "ROUTED" | "FIXED" | "COVER" | "SHIELD" => {
                        let at = if kw == "SHIELD" { i + 3 } else { i + 2 };
                        let word = |k: usize| body.get(k).copied().filter(|w| !matches!(*w, ";" | "+" | "-" | "("));
                        match (word(at), body.get(at + 1).and_then(|w| w.parse::<f64>().ok())) {
                            (Some(l), Some(w)) => {
                                (layer, width) = (l.to_string(), w);
                                vias.new_path();
                                (last, wiring) = (None, true);
                                i = at + 2;
                            }
                            _ => {
                                wiring = false;
                                i += 2;
                            }
                        }
                    }
                    // a path's own options, between its width and its points: the wiring goes on
                    "SHAPE" | "STYLE" | "MASK" if wiring => i += 3,
                    "USE" => {
                        if body.get(i + 2) == Some(&"POWER") {
                            if let Some(n) = cur.as_mut() {
                                n.use_power = true;
                            }
                        }
                        wiring = false;
                        i += 3;
                    }
                    // + RECT <layer> [MASK n] ( x1 y1 ) ( x2 y2 ): a box, stored as a flush wire
                    // along its long side with the short side as its width
                    "RECT" => {
                        let l = body.get(i + 2).copied().unwrap_or("").to_string();
                        let mut k = i + 3;
                        while k < body.len() && body[k] != "(" && body[k] != "+" && body[k] != ";" {
                            k += 1;
                        }
                        if let (Some(((x1, y1), k2)), true) = (point(k, (0, 0)), k < body.len()) {
                            if let Some(((x2, y2), k3)) = point(k2, (x1, y1)) {
                                let (lx, hx, ly, hy) = (x1.min(x2), x1.max(x2), y1.min(y2), y1.max(y2));
                                if let Some(n) = cur.as_mut() {
                                    let seg = if hx - lx >= hy - ly {
                                        let cy = (ly + hy) / 2;
                                        Seg { layer: l, width_dbu: (hy - ly) as f64, x1: lx, y1: cy, x2: hx, y2: cy }
                                    } else {
                                        let cx = (lx + hx) / 2;
                                        Seg { layer: l, width_dbu: (hx - lx) as f64, x1: cx, y1: ly, x2: cx, y2: hy }
                                    };
                                    n.segs.push(seg);
                                }
                                k = k3;
                            }
                        }
                        wiring = false;
                        i = k;
                    }
                    _ => {
                        // any other attribute ends the wiring; its words are not vias
                        wiring = false;
                        i += 2;
                    }
                }
            }
            "NEW" if wiring => {
                layer = body.get(i + 1).copied().unwrap_or("").to_string();
                vias.new_path();
                width = body.get(i + 2).and_then(|w| w.parse().ok()).unwrap_or(0.0);
                last = None;
                i += 3;
            }
            "(" if wiring => {
                match point(i, last.unwrap_or((0, 0))) {
                    Some(((x, y), next)) => {
                        if let Some(n) = cur.as_mut() {
                            if !layer.is_empty() {
                                n.points.push((layer.clone(), x, y));
                            }
                            if let Some((px, py)) = last {
                                if px != x || py != y {
                                    vias.segment();
                                    n.segs.push(Seg { layer: layer.clone(), width_dbu: width, x1: px, y1: py, x2: x, y2: y });
                                }
                            }
                        }
                        last = Some((x, y));
                        i = next;
                    }
                    None => {
                        while i < body.len() && body[i] != ")" {
                            i += 1;
                        }
                        i += 1;
                    }
                }
            }
            // `MASK n`: the digit colours the next shape
            "MASK" if wiring => i += 2,
            other if wiring => {
                let is_name = other.chars().next().is_some_and(|c| c.is_ascii_alphabetic());
                if is_name && !is_qualifier(other) && !is_orient(other) {
                    if let (Some(n), Some(p)) = (cur.as_mut(), last) {
                        // `<via> DO n BY m STEP dx dy` — an n×m array from the point
                        let (cols, rows, dx, dy, skip) = if body.get(i + 1) == Some(&"DO") && body.get(i + 3) == Some(&"BY") && body.get(i + 5) == Some(&"STEP") {
                            (int(body.get(i + 2)).unwrap_or(1), int(body.get(i + 4)).unwrap_or(1), int(body.get(i + 6)).unwrap_or(0), int(body.get(i + 7)).unwrap_or(0), 7)
                        } else {
                            (1, 1, 0, 0, 0)
                        };
                        for r in 0..rows.max(1) {
                            for c in 0..cols.max(1) {
                                let q = (p.0 + c * dx, p.1 + r * dy);
                                n.vias.push(q);
                                n.via_names.push((other.to_string(), q.0, q.1));
                            }
                        }
                        // the path goes on from the via's other layer
                        if !layer.is_empty() {
                            layer = vias.exit(other, &layer);
                        }
                        i += skip;
                    }
                }
                i += 1;
            }
            _ => i += 1,
        }
    }
    if let Some(n) = cur.take() {
        nets.push(n);
    }
    nets
}

fn is_qualifier(t: &str) -> bool {
    matches!(
        t,
        "SHAPE"
            | "STRIPE"
            | "FOLLOWPIN"
            | "STYLE"
            | "FIXED"
            | "COVER"
            | "POWER"
            | "GROUND"
            | "RECT"
            | "PIN"
            | "MASK"
            | "RING"
            | "BLOCKWIRE"
            | "PADRING"
            | "BLOCKAGEWIRE"
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signal_nets_in_microns() {
        let def = "\
UNITS DISTANCE MICRONS 1000 ;
NETS 1 ;
- n1 ( u1 A ) ( u2 Z )
  + ROUTED met1 ( 0 0 ) ( 1000 0 ) via1 ( 1000 0 ) ( 1000 500 ) ;
END NETS
";
        let d = Def::parse(def).unwrap();
        assert_eq!(d.units_per_um, 1000.0);
        assert_eq!(d.nets.len(), 1);
        let n = &d.nets[0];
        assert_eq!(n.name, "n1");
        assert_eq!(n.pins.len(), 2);
        assert!(n.vias >= 1);
        assert!(n.segments.iter().any(|s| (s.len_um() - 1.0).abs() < 1e-9)); // 1000 dbu = 1 um
        assert!(
            n.segments.iter().all(|s| s.width_um == 0.0),
            "default width without an NDR"
        );
    }

    /// Escaping is not noise on the way to a canonical name: it is the only thing separating two
    /// different objects. `count[0]` is bit 0 of bus `count`; `CFG_REG\[0\]` is a scalar net whose
    /// own name contains brackets, which is what synthesis emits when it flattens a bus into
    /// `wire \CFG_REG[0] ;`. Both unescape to something bracket-shaped, so a writer holding only
    /// the canonical name has to guess, and guessing is wrong half the time.
    ///
    /// So: `name` canonical for joining, `raw_name` verbatim for writing. Losing either one is a
    /// defect that shows up as a silently under-annotated SPEF, not as an error.
    #[test]
    fn a_nets_source_spelling_survives_the_canonical_name() {
        let def = "\
UNITS DISTANCE MICRONS 1000 ;
NETS 3 ;
- count[0] ( u1 A )
  + ROUTED met1 ( 0 0 ) ( 1000 0 ) ;
- CFG_REG\\[0\\] ( u2 A )
  + ROUTED met1 ( 0 0 ) ( 1000 0 ) ;
- plain_net ( u3 A )
  + ROUTED met1 ( 0 0 ) ( 1000 0 ) ;
END NETS
";
        let d = Def::parse(def).unwrap();
        let by = |n: &str| d.nets.iter().find(|x| x.name == n).expect(n).clone();

        // a real bus bit: DEF did not escape it, so neither do we
        let bus = by("count[0]");
        assert_eq!(bus.raw_name, "count[0]");
        assert_eq!(bus.write_name(), "count[0]");

        // an escaped identifier: canonical name matches the netlist, source spelling preserved
        let esc = by("CFG_REG[0]");
        assert_eq!(esc.raw_name, "CFG_REG\\[0\\]", "the DEF's own spelling, intact");
        assert_eq!(esc.write_name(), "CFG_REG\\[0\\]");
        assert_ne!(
            esc.raw_name, esc.name,
            "if these were equal the distinction would already be lost"
        );

        // nothing to escape: both forms agree, and no backslash is invented
        let plain = by("plain_net");
        assert_eq!(plain.raw_name, "plain_net");
        assert_eq!(plain.write_name(), "plain_net");

        // the fallback: a net that never came from a DEF (the gds front-end builds these)
        let synth = DefNet {
            name: "traced_net".into(),
            ..DefNet::default()
        };
        assert_eq!(
            synth.write_name(),
            "traced_net",
            "an empty raw_name must fall back, never write an empty name"
        );
    }

    #[test]
    fn a_power_pin_yields_its_port_shapes_placed_and_oriented() {
        // The VPWR pin of a real sky130 block, verbatim: ONE pin, ONE port, NINE rectangles
        // across two layers, and a single FIXED placement they all share. This is where the
        // supply actually enters the die, and a PDN analysis that instead treats the whole top
        // metal as an ideal source removes resistance the real supply has to cross.
        let d = Def::parse(
            r#"
UNITS DISTANCE MICRONS 1000 ;
PINS 1 ;
    - VPWR + NET VPWR + SPECIAL + DIRECTION INOUT + USE POWER
      + PORT
        + LAYER met5 ( -344550 -800 ) ( 344550 800 )
        + LAYER met4 ( 285610 -616890 ) ( 287210 60870 )
      + FIXED ( 349830 627530 ) N ;
END PINS
END DESIGN
"#,
        )
        .unwrap();

        assert_eq!(d.pins.len(), 1);
        let p = &d.pins[0];
        assert_eq!(p.name, "VPWR");
        assert_eq!(p.net, "VPWR");
        assert!(p.use_power && !p.use_ground);
        assert_eq!(p.shapes.len(), 2, "every LAYER rect of the port is a shape");

        // Rectangles are written RELATIVE to the placement; the reader returns them absolute,
        // so a consumer never repeats the transform (or forgets to).
        assert_eq!(
            p.shapes[0],
            ("met5".to_string(), 5280, 626730, 694380, 628330),
            "met5 strap translated by the FIXED origin"
        );
        assert_eq!(
            p.shapes[1],
            ("met4".to_string(), 635440, 10640, 637040, 688400)
        );
    }

    #[test]
    fn a_rotated_pin_keeps_a_rectangle_that_contains_something() {
        // S maps a lower-left corner to an upper-right one. Carrying the corners through a
        // rotation unchanged yields x1 > x2 — a box that contains no point, so every source
        // node inside it silently disappears and the supply is left connected by nothing.
        let d = Def::parse(
            r#"
UNITS DISTANCE MICRONS 1000 ;
PINS 1 ;
    - VPWR + NET VPWR + USE POWER
      + PORT
        + LAYER met5 ( 100 200 ) ( 500 600 )
      + FIXED ( 1000 1000 ) S ;
END PINS
END DESIGN
"#,
        )
        .unwrap();

        let (layer, x1, y1, x2, y2) = d.pins[0].shapes[0].clone();
        assert_eq!(layer, "met5");
        assert!(x1 < x2 && y1 < y2, "the rectangle is normalised, not inverted");
        // R180 about the origin then translate: (-500,-600)..(-100,-200) + (1000,1000)
        assert_eq!((x1, y1, x2, y2), (500, 400, 900, 800));
    }

    #[test]
    fn a_via_definition_yields_its_cut_layer_and_cut_count() {
        // The four PDN via definitions of a real sky130 block, verbatim. Two things here are
        // not guessable from a via placement alone, and both are why this section is read:
        //
        //  - the NAME LIES. `via2_3_…` bridges met1->met2, not met2->met3. Only `LAYERS` is
        //    authoritative, and its MIDDLE entry is the cut layer whose LEF RESISTANCE is
        //    stated per cut.
        //  - the CUT COUNT comes from `ROWCOL rows cols`. A via array of 5 cuts has a fifth
        //    of one cut's resistance, so treating every via alike is wrong by that factor.
        //    The last entry has no ROWCOL, which is a single cut by DEF default.
        let d = Def::parse(
            r#"
UNITS DISTANCE MICRONS 1000 ;
VIAS 4 ;
    - via2_3_1600_480_1_5_320_320 + VIARULE M1M2_PR + CUTSIZE 150 150  + LAYERS met1 via met2  + CUTSPACING 170 170  + ENCLOSURE 85 165 55 85  + ROWCOL 1 5  ;
    - via3_4_1600_480_1_4_400_400 + VIARULE M2M3_PR + CUTSIZE 200 200  + LAYERS met2 via2 met3  + CUTSPACING 200 200  + ENCLOSURE 40 85 65 65  + ROWCOL 1 4  ;
    - via4_5_1600_480_1_4_400_400 + VIARULE M3M4_PR + CUTSIZE 200 200  + LAYERS met3 via3 met4  + CUTSPACING 200 200  + ENCLOSURE 90 60 100 65  + ROWCOL 1 4  ;
    - via5_6_1600_1600_1_1_1600_1600 + VIARULE M4M5_PR + CUTSIZE 800 800  + LAYERS met4 via4 met5  + CUTSPACING 800 800  + ENCLOSURE 400 190 310 400  ;
END VIAS
END DESIGN
"#,
        )
        .unwrap();

        assert_eq!(d.via_defs.len(), 4, "every VIAS entry is read");

        let v = &d.via_defs["via2_3_1600_480_1_5_320_320"];
        assert_eq!(v.cut_layer, "via", "the cut layer is the MIDDLE of LAYERS");
        assert_eq!(
            (v.below.as_str(), v.above.as_str()),
            ("met1", "met2"),
            "the name says via2_3 but it bridges met1->met2 — the name is not usable"
        );
        assert_eq!(v.cuts, 5, "ROWCOL 1 5");

        assert_eq!(d.via_defs["via3_4_1600_480_1_4_400_400"].cuts, 4);
        assert_eq!(d.via_defs["via3_4_1600_480_1_4_400_400"].cut_layer, "via2");
        assert_eq!(d.via_defs["via4_5_1600_480_1_4_400_400"].cuts, 4);
        assert_eq!(d.via_defs["via4_5_1600_480_1_4_400_400"].cut_layer, "via3");

        let single = &d.via_defs["via5_6_1600_1600_1_1_1600_1600"];
        assert_eq!(single.cut_layer, "via4");
        assert_eq!(
            single.cuts, 1,
            "no ROWCOL is one cut by DEF default, not an unknown"
        );
    }

    #[test]
    fn a_special_net_via_carries_the_name_that_defines_it() {
        // A point alone cannot price a via. Without the name there is no cut layer to look up
        // and no cut count to divide by, which is exactly the gap that made a PDN extractor
        // fall back to one flat resistance for every via on the die.
        let d = Def::parse(
            r#"
UNITS DISTANCE MICRONS 1000 ;
SPECIALNETS 1 ;
    - VPWR ( * VPWR ) + USE POWER
      + ROUTED met4 1600 ( 5000 10000 ) ( 60000 10000 )
      NEW met4 1600 ( 20000 10000 ) 0 via5_6_1600_1600_1_1_1600_1600
      NEW met4 1600 ( 40000 10000 ) 0 via5_6_1600_1600_1_1_1600_1600 ;
END SPECIALNETS
END DESIGN
"#,
        )
        .unwrap();

        let n = d.power_net().unwrap();
        assert_eq!(n.vias.len(), 2);
        assert_eq!(
            n.via_names.len(),
            n.vias.len(),
            "every via keeps the name of its definition"
        );
        assert!(
            n.via_names
                .iter()
                .all(|(nm, _, _)| nm == "via5_6_1600_1600_1_1_1600_1600"),
            "the via name is recorded, not the layer or a qualifier"
        );
        assert_eq!(
            (n.via_names[0].1, n.via_names[0].2),
            (20000, 10000),
            "and it stays attached to its own location"
        );
    }

    #[test]
    fn a_via_keeps_its_location_not_just_a_tally() {
        // Real geometry, from `_00768_` of an fft control block. The two vias here are the
        // whole point: `M1M2_PR` at (230690, 1040230) sits **mid-span** of the met2 run from
        // y=1035470 to y=1043460, so it is not an endpoint of anything on met2. A consumer
        // that only knows "this net has 2 vias" cannot join those layers, and the met1 branch
        // west of it becomes an unreachable island.
        let def = "\
UNITS DISTANCE MICRONS 1000 ;
NETS 1 ;
- n1 ( a A ) ( b Y )
  + ROUTED met2 ( 230690 1035470 ) ( * 1043460 )
    NEW met1 ( 226550 1040230 ) ( 230690 * )
    NEW met1 ( 230690 1040230 ) M1M2_PR
    NEW li1 ( 226550 1040230 ) L1M1_PR_MR ;
END NETS
";
        let n = &Def::parse(def).unwrap().nets[0];
        assert_eq!(n.vias, 2);
        assert_eq!(
            n.via_points.len(),
            2,
            "every counted via keeps its location"
        );

        let m1m2 = n.via_points.iter().find(|v| v.name == "M1M2_PR").unwrap();
        assert!(
            (m1m2.x - 230.690).abs() < 1e-9,
            "microns, like the segments"
        );
        assert!((m1m2.y - 1040.230).abs() < 1e-9);
        assert_eq!(
            m1m2.layer, "met1",
            "the layer in effect where it was declared"
        );

        // and it is genuinely mid-span of the met2 wire — the case that motivated all this
        let met2 = n.segments.iter().find(|s| s.layer == "met2").unwrap();
        assert!(
            m1m2.y > met2.y0.min(met2.y1) && m1m2.y < met2.y0.max(met2.y1),
            "strictly inside, so it is an endpoint of nothing"
        );
    }

    #[test]
    fn a_rect_patch_is_not_a_route_to_the_origin() {
        // Real tail of an fft control net. `RECT ( 0 -150 390 150 )` is an offset rectangle
        // from the preceding point — a via-landing enlargement. Reading its body as a
        // coordinate draws a wire from (254.610, 899.980) to (0.000, -0.150), right across
        // the die; two of them in one net meet down there and tie distant parts of it
        // together, which shows up downstream as a loop in the extracted RC.
        let def = "\
UNITS DISTANCE MICRONS 1000 ;
NETS 1 ;
- n1 ( a A ) ( b Y )
  + ROUTED met3 ( 254380 899980 ) ( 254610 * )
    NEW met3 ( 254610 899980 ) RECT ( 0 -150 390 150 )
    NEW met3 ( 254380 1000620 ) RECT ( 0 -150 390 150 ) ;
END NETS
";
        let n = &Def::parse(def).unwrap().nets[0];
        assert_eq!(n.segments.len(), 1, "one real wire, and no phantom ones");
        assert!(
            n.segments
                .iter()
                .all(|s| s.x0 > 100.0 && s.x1 > 100.0 && s.y0 > 100.0 && s.y1 > 100.0),
            "nothing runs off toward the origin: {:?}",
            n.segments
                .iter()
                .map(|s| (s.x0, s.y0, s.x1, s.y1))
                .collect::<Vec<_>>()
        );
        assert_eq!(n.vias, 0, "a RECT patch is not a via either");
    }

    #[test]
    fn nondefault_rule_sets_segment_width() {
        // a clock net on a 2x-wide non-default rule: segments carry the NDR width;
        // a TAPERRULE reference (which used to be miscounted as a via) is honoured.
        let def = "\
UNITS DISTANCE MICRONS 1000 ;
NONDEFAULTRULES 1 ;
- DBL
  + LAYER met1 WIDTH 280
  + LAYER met2 WIDTH 280 ;
END NONDEFAULTRULES
NETS 2 ;
- clk ( u1 A ) ( u2 Z )
  + NONDEFAULTRULE DBL
  + ROUTED met1 ( 0 0 ) ( 1000 0 ) ;
- sig ( u3 A )
  + ROUTED met1 TAPERRULE DBL ( 0 0 ) ( 1000 0 ) ;
END NETS
";
        let d = Def::parse(def).unwrap();
        let clk = d.nets.iter().find(|n| n.name == "clk").unwrap();
        assert!(
            clk.segments
                .iter()
                .all(|s| (s.width_um - 0.28).abs() < 1e-9),
            "280 dbu = 0.28 um"
        );
        let sig = d.nets.iter().find(|n| n.name == "sig").unwrap();
        assert!(
            (sig.segments[0].width_um - 0.28).abs() < 1e-9,
            "TAPERRULE width applied"
        );
        assert_eq!(
            sig.vias, 0,
            "the TAPERRULE rule name must not be miscounted as a via"
        );
    }

    #[test]
    fn special_nets_and_components_in_dbu() {
        let def = "\
UNITS DISTANCE MICRONS 1000 ;
COMPONENTS 1 ;
- u1 INV_X1 + PLACED ( 100 200 ) N ;
END COMPONENTS
SPECIALNETS 1 ;
- VDD + USE POWER + ROUTED met5 1600 ( 0 0 ) ( 5000 0 ) ;
END SPECIALNETS
";
        let d = Def::parse(def).unwrap();
        assert_eq!(d.dbu, 1000.0);
        assert_eq!(d.comps.len(), 1);
        assert_eq!(d.comps[0].cell, "INV_X1");
        let p = d.power_net().expect("power net");
        assert!(p.use_power);
        assert_eq!(p.name, "VDD");
        assert!(!p.segs.is_empty());
    }

    #[test]
    fn empty_is_lenient() {
        let d = Def::parse("DESIGN top ;\n").unwrap();
        assert!(d.nets.is_empty() && d.power_nets.is_empty() && d.comps.is_empty());
        assert!(d.power_net().is_none());
    }
}

/// Signal-net wiring as the reference reads it (`definReader`, the Si2 lexer).
#[cfg(test)]
mod reference_rule_tests {
    use super::*;

    fn net(body: &str) -> DefNet {
        let def = format!("UNITS DISTANCE MICRONS 1000 ;\nNETS 1 ;\n- n1 ( u1 A ) ( u2 Z )\n{body} ;\nEND NETS\n");
        Def::parse(&def).unwrap().nets.remove(0)
    }

    /// Attributes after the wiring end it: they are not vias.
    #[test]
    fn attributes_after_the_routing_are_not_vias() {
        let n = net("  + ROUTED met1 ( 0 0 ) ( 1000 0 ) via1\n  + USE SIGNAL + SOURCE TIMING + WEIGHT 2 + PROPERTY note \"a ; b\"");
        assert_eq!(n.vias, 1);
        assert_eq!(n.via_points.len(), 1);
    }

    /// `MASK n` and a via's rotation are not vias.
    #[test]
    fn a_mask_digit_and_a_via_rotation_are_not_vias() {
        let n = net("  + ROUTED met2 ( 0 0 ) MASK 1 ( 1000 * ) M2M3_PR FS ( 1000 500 )");
        assert_eq!(n.vias, 1);
        assert_eq!(n.via_points[0].name, "M2M3_PR");
    }

    /// `VIRTUAL ( x y )` is a jump, not metal.
    #[test]
    fn a_virtual_point_is_a_jump() {
        let n = net("  + ROUTED met1 ( 0 0 ) ( 1000 0 ) VIRTUAL ( 5000 0 ) ( 6000 0 )");
        assert_eq!(n.segments.len(), 2, "no wire across the jump");
        assert!(n.segments.iter().all(|s| (s.len_um() - 1.0).abs() < 1e-9));
    }

    /// A `#` comment is not a connection.
    #[test]
    fn a_comment_is_not_a_connection() {
        let def = "UNITS DISTANCE MICRONS 1000 ;\nNETS 1 ;\n- n1 ( u1 A ) # ( u9 Z )\n ( u2 Z ) ;\nEND NETS\n";
        let n = Def::parse(def).unwrap().nets.remove(0);
        assert_eq!(n.pins.len(), 2);
        assert!(n.pins.iter().all(|(i, _)| i != "u9"));
    }

    /// Without `UNITS`, DEF's default is 100 per micron.
    #[test]
    fn the_default_unit_is_100() {
        let d = Def::parse("NETS 1 ;\n- n1 ( u1 A )\n  + ROUTED met1 ( 0 0 ) ( 100 0 ) ;\nEND NETS\n").unwrap();
        assert_eq!(d.units_per_um, 100.0);
        assert!((d.nets[0].segments[0].len_um() - 1.0).abs() < 1e-9);
    }
}

/// Pins and special wiring as the reference reads them (`definPin`, `definSNet`).
#[cfg(test)]
mod special_rule_tests {
    use super::*;

    /// Each `+ PORT` has its own placement; options before a rectangle do not drop it.
    #[test]
    fn each_port_is_placed_by_its_own_placement() {
        let def = "UNITS DISTANCE MICRONS 1000 ;\nPINS 1 ;\n- VDD + NET VDD + SPECIAL + DIRECTION INOUT + USE POWER\n\
                   + PORT + LAYER met5 ( -100 -100 ) ( 100 100 ) + FIXED ( 1000 1000 ) N\n\
                   + PORT + LAYER met5 MASK 1 ( -100 -100 ) ( 100 100 ) + FIXED ( 9000 9000 ) N ;\nEND PINS\n";
        let d = Def::parse(def).unwrap();
        let shapes: Vec<(i64, i64)> = d.pins[0].shapes.iter().map(|s| (s.1, s.2)).collect();
        assert_eq!(shapes, [(900, 900), (8900, 8900)]);
    }

    /// Reference rule (its PIN reader): `<pin>.extra<N>` — `<bus>.extra<N>[<i>]` for a bus bit —
    /// adds placements to the pin already defined under the base name; with no such pin it is a
    /// pin of its own; one bus character without the other drops the statement.
    #[test]
    fn an_extra_pin_adds_placements_to_its_base_pin() {
        let def = "UNITS DISTANCE MICRONS 1000 ;\nPINS 6 ;\n\
                   - VDD + NET VDD + USE POWER + LAYER m5 ( 0 0 ) ( 10 10 ) + FIXED ( 100 100 ) N ;\n\
                   - VDD.extra1 + NET VDD + USE POWER + LAYER m5 ( 0 0 ) ( 10 10 ) + FIXED ( 500 500 ) N ;\n\
                   - d[3] + NET d[3] + LAYER m2 ( 0 0 ) ( 10 10 ) + FIXED ( 0 0 ) N ;\n\
                   - d.extra2[3] + NET d[3] + LAYER m2 ( 0 0 ) ( 10 10 ) + FIXED ( 50 0 ) N ;\n\
                   - lone.extra1 + NET lone + LAYER m2 ( 0 0 ) ( 10 10 ) + FIXED ( 0 50 ) N ;\n\
                   - bad.extra1[2 + NET bad + LAYER m2 ( 0 0 ) ( 10 10 ) + FIXED ( 0 90 ) N ;\nEND PINS\n";
        let d = Def::parse(def).unwrap();
        let names: Vec<&str> = d.pins.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["VDD", "d[3]", "lone.extra1"]);
        let x: Vec<i64> = d.pins[0].shapes.iter().map(|s| s.1).collect();
        assert_eq!(x, [100, 500]);
        assert_eq!(d.pins[1].shapes.len(), 2);
    }

    /// Reference rule (its PIN and NET readers): a pin is on the net its `PINS` entry names; a
    /// `( PIN x )` in `NETS` creates pin x only when none exists, so it cannot move a pin to
    /// another net; the keyword is read without case.
    #[test]
    fn a_pin_is_on_the_net_its_pins_entry_names() {
        let def = "UNITS DISTANCE MICRONS 1000 ;\nPINS 3 ;\n- clk + NET clk + DIRECTION INPUT ;\n\
                   - out1 + NET out + DIRECTION OUTPUT ;\n- in + NET in ;\nEND PINS\n\
                   NETS 4 ;\n- clk ( r1 CP ) ;\n- out ( r2 Q ) ;\n- out1 ( r3 Q ) ( PIN out1 ) ;\n- in ( pin in ) ( u1 A ) ;\nEND NETS\n";
        let d = Def::parse(def).unwrap();
        let conns = |name: &str| -> Vec<(String, String)> {
            let mut v = d.nets.iter().find(|n| n.name == name).unwrap().pins.clone();
            v.sort();
            v
        };
        let c = |i: &str, p: &str| (i.to_string(), p.to_string());
        assert_eq!(conns("clk"), [c("PIN", "clk"), c("r1", "CP")]);
        assert_eq!(conns("out"), [c("PIN", "out1"), c("r2", "Q")]);
        assert_eq!(conns("out1"), [c("r3", "Q")]);
        assert_eq!(conns("in"), [c("PIN", "in"), c("u1", "A")]);
    }

    /// Reference rule (its NET reader connects, and a connection first disconnects): an instance
    /// pin listed by two nets is on the later one only, and listed twice by one net is there once.
    #[test]
    fn an_instance_pin_listed_twice_is_on_the_later_net() {
        let def = "UNITS DISTANCE MICRONS 1000 ;\nNETS 2 ;\n- x ( d0 Q ) ( u1 A ) ;\n- out ( d0 Q ) ( d0 Q ) ;\nEND NETS\n";
        let d = Def::parse(def).unwrap();
        let conns = |name: &str| d.nets.iter().find(|n| n.name == name).unwrap().pins.clone();
        assert_eq!(conns("x"), [("u1".to_string(), "A".to_string())]);
        assert_eq!(conns("out"), [("d0".to_string(), "Q".to_string())]);
    }

    fn snet(body: &str) -> NetGeom {
        let def = format!("UNITS DISTANCE MICRONS 1000 ;\nSPECIALNETS 2 ;\n- VDD ( * VDD ) + USE POWER\n{body} ;\n- VSS ( * VSS ) + USE GROUND + COVER met4 300 ( 0 0 ) ( 0 500 ) ;\nEND SPECIALNETS\n");
        Def::parse(&def).unwrap().power_nets.into_iter().find(|n| n.name == "VDD").unwrap()
    }

    /// FIXED wiring is wiring; a later path does not join the last one; trailing attributes and
    /// a box are not vias or routes.
    #[test]
    fn special_wiring_paths_boxes_and_attributes() {
        let n = snet("  + ROUTED met1 480 ( 0 0 ) ( 1000 0 )\n  + FIXED met2 300 ( 5000 5000 ) ( 5000 6000 )\n  + RECT met3 ( 0 0 ) ( 2000 100 )\n  + SOURCE NETLIST + WEIGHT 2");
        assert!(n.vias.is_empty(), "{:?}", n.via_names);
        let segs: Vec<(&str, f64, i64, i64, i64, i64)> = n.segs.iter().map(|s| (s.layer.as_str(), s.width_dbu, s.x1, s.y1, s.x2, s.y2)).collect();
        assert_eq!(segs, [("met1", 480.0, 0, 0, 1000, 0), ("met2", 300.0, 5000, 5000, 5000, 6000), ("met3", 100.0, 0, 50, 2000, 50)]);
    }

    /// A bare `+ FIXED ;` ends its net and nothing more: the next net is still read.
    #[test]
    fn a_bare_status_does_not_swallow_the_next_net() {
        let def = "UNITS DISTANCE MICRONS 1000 ;\nSPECIALNETS 2 ;\n- A ( u1 S ) + USE SIGNAL\n  + FIXED ;\n- B ( u2 S ) + USE POWER + ROUTED met1 100 ( 0 0 ) ( 10 0 ) ;\nEND SPECIALNETS\n";
        let d = Def::parse(def).unwrap();
        assert_eq!(d.power_nets.iter().map(|n| n.name.as_str()).collect::<Vec<_>>(), ["A", "B"]);
        assert_eq!(d.power_nets[1].segs.len(), 1);
    }

    /// `<via> DO n BY m STEP dx dy` is an array of vias.
    #[test]
    fn a_via_array_is_every_via() {
        let n = snet("  + ROUTED met1 480 ( 1000 2000 ) M1M2_PR DO 3 BY 2 STEP 300 400");
        assert_eq!(n.vias.len(), 6);
        assert!(n.vias.contains(&(1600, 2400)));
        assert!(n.via_names.iter().all(|v| v.0 == "M1M2_PR"));
    }
}

#[cfg(test)]
mod via_exit_layer {
    use super::*;

    const LEF: &str = "\
LAYER met1\n  TYPE ROUTING ;\n  WIDTH 0.14 ;\nEND met1\n\
LAYER via\n  TYPE CUT ;\nEND via\n\
LAYER met2\n  TYPE ROUTING ;\n  WIDTH 0.14 ;\nEND met2\n\
VIARULE M1M2_GEN GENERATE\n  LAYER met1 ;\n    ENCLOSURE 0 0 ;\n  LAYER met2 ;\n    ENCLOSURE 0 0 ;\n  LAYER via ;\n    RECT -0.05 -0.05 0.05 0.05 ;\n    SPACING 0.2 BY 0.2 ;\nEND M1M2_GEN\n\
VIA M1M2_PR DEFAULT\n  LAYER met1 ;\n    RECT -0.1 -0.1 0.1 0.1 ;\n  LAYER via ;\n    RECT -0.05 -0.05 0.05 0.05 ;\n  LAYER met2 ;\n    RECT -0.1 -0.1 0.1 0.1 ;\nEND M1M2_PR\n";

    const DEF: &str = "\
VERSION 5.8 ;\nDESIGN t ;\nUNITS DISTANCE MICRONS 1000 ;\n\
VIAS 2 ;\n\
- V_RULE + VIARULE M1M2_GEN + CUTSIZE 100 100 + LAYERS met1 via met2 + CUTSPACING 100 100 + ENCLOSURE 0 0 0 0 + ROWCOL 1 2 ;\n\
- V_RECT + RECT met2 ( -100 -100 ) ( 100 100 ) + RECT via ( -150 -50 ) ( -50 50 ) + RECT via ( 50 -50 ) ( 150 50 ) + RECT met1 ( -200 -100 ) ( 200 100 ) ;\n\
END VIAS\n\
NETS 3 ;\n\
- a ( u1 A ) ( u2 Y ) + ROUTED met1 ( 0 0 ) ( 1000 0 ) M1M2_PR ( * 2000 ) M1M2_PR ( 3000 * ) ;\n\
- b ( u3 A ) + ROUTED met2 ( 0 0 ) ( 0 1000 ) V_RULE ( 1000 * ) ;\n\
- c ( u4 A ) + ROUTED met1 ( 0 0 ) ( 1000 0 ) V_RECT ( * 1000 ) ;\n\
END NETS\nEND DESIGN\n";

    fn layers(d: &Def, net: &str) -> Vec<String> {
        d.nets.iter().find(|n| n.name == net).unwrap().segments.iter().map(|s| s.layer.clone()).collect()
    }

    /// Reference rule (its DEF reader's path via): a path on the via's top layer goes on from
    /// its bottom, one on its bottom from its top; the via is the technology's first, then the
    /// design's. A via given by shapes takes its layers from the LEF's routing stack.
    #[test]
    fn a_path_continues_on_the_vias_other_layer() {
        let lef = crate::lef::Lef::parse(LEF).unwrap();
        let d = Def::parse_with(DEF, &lef).unwrap();
        assert_eq!(layers(&d, "a"), vec!["met1", "met2", "met1"]);
        assert_eq!(layers(&d, "b"), vec!["met2", "met1"]);
        assert_eq!(layers(&d, "c"), vec!["met1", "met2"]);
        assert_eq!(d.unresolved_vias, 0);
        let v = &d.via_defs["V_RECT"];
        assert_eq!((v.below.as_str(), v.above.as_str(), v.cut_layer.as_str(), v.cuts), ("met1", "met2", "via", 2));
    }

    /// Reference rule (its via boxes): a `LAYERS` via's bottom and top are the lowest and highest
    /// of its three layers in the stack, whatever order the DEF writes them in; the cut stays
    /// the middle name as written.
    #[test]
    fn a_layers_via_written_out_of_order_joins_its_two_metals() {
        let lef = crate::lef::Lef::parse(LEF).unwrap();
        let def = DEF.replace("+ LAYERS met1 via met2", "+ LAYERS met1 met2 via");
        let d = Def::parse_with(&def, &lef).unwrap();
        let v = &d.via_defs["V_RULE"];
        assert_eq!((v.below.as_str(), v.above.as_str(), v.cut_layer.as_str()), ("met1", "met2", "met2"));
        assert_eq!(layers(&d, "b"), vec!["met2", "met1"]);
    }

    /// Without the LEF a technology via cannot switch the layer: the path stays (as before) and
    /// the reader counts it; a via the DEF defines by LAYERS still switches.
    #[test]
    fn without_the_lef_the_unknown_switches_are_counted() {
        let d = Def::parse(DEF).unwrap();
        assert_eq!(layers(&d, "a"), vec!["met1", "met1", "met1"]);
        assert_eq!(layers(&d, "b"), vec!["met2", "met1"]);
        assert_eq!(d.unresolved_vias, 3);
    }

    const FLOORPLAN_DEF: &str = "VERSION 5.8 ;\nDESIGN top ;\nUNITS DISTANCE MICRONS 1000 ;\n\
        PROPERTYDEFINITIONS\n  COMPONENT cprop STRING ;\n  ROW rowprop STRING ;\n  DESIGN TRACKS INTEGER ;\nEND PROPERTYDEFINITIONS\n\
        DIEAREA ( 0 0 ) ( 2920000 3520000 ) ;\n\
        ROW ROW_0 unithd 5520 10880 N DO 6323 BY 1 STEP 460 0 ;\n\
        ROW ROW_1 unithd 5520 13600 FS DO 6323 BY 1 ;\n\
        ROW COL_0 unithd 100 200 N DO 1 BY 40 STEP 0 2720 ;\n\
        ROW ONE unithd 0 0 N ;\n\
        ROW VCOL unithd 0 0 N DO 1 BY 5 ;\n\
        ROW BAD unithd 0 0 N DO 3 BY 1 STEP 100 0 ;\n\
        ROW ODD nosuch 0 0 N DO 3 BY 1 ;\n\
        TRACKS X 230 DO 6348 STEP 460 LAYER li1 ;\n\
        TRACKS Y 170 DO 10353 STEP 340 MASK 2 SAMEMASK LAYER met1 met2 ;\n\
        TRACKS Z 0 DO 1 STEP 1 LAYER met1 ;\n\
        COMPONENTS 0 ;\nEND COMPONENTS\nEND DESIGN\n";

    /// Rules (odb `dieAreaCallback`, `rowCallback`, `trackCallback`): DIEAREA keeps its points; a ROW
    /// is horizontal with `nx` sites when `DO nx BY ny` has ny 1, else vertical with ny sites and the
    /// y STEP; without DO it has one site; TRACKS keep axis, start, count, step, first mask,
    /// same-mask and every layer named. A ROW inside PROPERTYDEFINITIONS is not a row; a statement
    /// that cannot be read is reported and the rest are still read.
    #[test]
    fn die_area_rows_and_tracks_are_read() {
        let d = Def::parse(FLOORPLAN_DEF).unwrap();
        assert_eq!(d.die_area, [(0, 0), (2920000, 3520000)]);
        let names: Vec<&str> = d.rows.iter().map(|r| r.name.as_str()).collect();
        assert_eq!(names, ["ROW_0", "ROW_1", "COL_0", "ONE", "VCOL", "BAD", "ODD"]);
        let r0 = &d.rows[0];
        assert_eq!((r0.x, r0.y, r0.orient.as_str(), r0.dir), (5520, 10880, "N", RowDir::Horizontal));
        assert_eq!((r0.num_sites, r0.step), (6323, Some(460)));
        assert_eq!((d.rows[1].step, d.rows[1].orient.as_str()), (None, "FS"));
        let c = &d.rows[2];
        assert_eq!((c.dir, c.num_sites, c.step), (RowDir::Vertical, 40, Some(2720)));
        assert_eq!((d.rows[3].dir, d.rows[3].num_sites, d.rows[3].step), (RowDir::Horizontal, 1, None));
        assert_eq!(d.tracks.len(), 2);
        let t = &d.tracks[1];
        assert_eq!((t.axis, t.start, t.count, t.step), (TrackAxis::Y, 170, 10353, 340));
        assert_eq!((t.first_mask, t.same_mask, t.layers.clone()), (2, true, vec!["met1".to_string(), "met2".to_string()]));
        assert_eq!((d.tracks[0].first_mask, d.tracks[0].same_mask), (0, false));
        assert_eq!(d.floorplan_problems.len(), 1, "{:?}", d.floorplan_problems);
        assert!(d.floorplan_problems[0].contains("Z"));
        let one_point = Def::parse(&FLOORPLAN_DEF.replace("( 0 0 ) ( 2920000 3520000 )", "( 0 0 )")).unwrap();
        assert!(one_point.die_area.is_empty(), "odb: missing point(s)");
        assert!(one_point.floorplan_problems.iter().any(|p| p.contains("missing point")));
    }

    /// Rules (odb `definRow::begin`): the site pitch is the STEP when written, else the site's extent
    /// along the row after orientation (a quarter turn swaps width and height); a row whose site the
    /// LEF does not define, or whose STEP is below the extent with more than one site, is ignored.
    #[test]
    fn row_site_pitch_follows_the_reference() {
        let lef = crate::lef::Lef::parse(
            "SITE unithd\n  CLASS CORE ;\n  SIZE 0.46 BY 2.72 ;\nEND unithd\nLAYER m\n  TYPE ROUTING ;\nEND m\n",
        )
        .unwrap();
        let d = Def::parse(FLOORPLAN_DEF).unwrap();
        let pitch: Vec<Result<i64, String>> = d.rows.iter().map(|r| r.site_pitch(&lef, d.units_per_um)).collect();
        assert_eq!(pitch[0], Ok(460));
        assert_eq!(pitch[1], Ok(460), "no STEP: the site width");
        assert_eq!(pitch[2], Ok(2720), "vertical: the y STEP");
        assert_eq!(pitch[3], Ok(460));
        assert_eq!(pitch[4], Ok(2720), "vertical without STEP: the site height");
        assert!(pitch[5].as_ref().is_err_and(|e| e.contains("overlap")), "{:?}", pitch[5]);
        assert!(pitch[6].as_ref().is_err_and(|e| e.contains("undefined site")), "{:?}", pitch[6]);
        let mut turned = d.rows[1].clone();
        turned.orient = "E".to_string();
        assert_eq!(turned.site_pitch(&lef, d.units_per_um), Ok(2720), "a quarter turn: the site height");
        let mut one = d.rows[5].clone();
        one.num_sites = 1;
        assert_eq!(one.site_pitch(&lef, d.units_per_um), Ok(100), "one site cannot overlap");
    }
    /// Rules (DEF COMPONENTS): the status keyword before the location is kept (PLACED, FIXED,
    /// COVER, FIRM); an UNPLACED component has no location and is not listed; `+ HALO [SOFT]
    /// l b r t` may come before or after the placement.
    #[test]
    fn component_status_and_halo() {
        let toks: Vec<&str> = "COMPONENTS 5 ; - a INV + FIXED ( 1 2 ) FS + HALO 10 20 30 40 ; - b INV + HALO SOFT 1 2 3 4 + FIRM ( 5 6 ) N ; \
                               - c INV + UNPLACED ; - d INV + SOURCE DIST + PLACED ( -7 8 ) E ; - e INV + COVER ( 0 0 ) S ; END COMPONENTS"
            .split_whitespace()
            .collect();
        let c = parse_components(&toks);
        let got: Vec<(&str, &str, i64, &str, Option<Halo>)> = c.iter().map(|c| (c.name.as_str(), c.status.as_str(), c.x, c.orient.as_str(), c.halo)).collect();
        assert_eq!(
            got,
            [
                ("a", "FIXED", 1, "FS", Some(Halo { soft: false, left: 10, bottom: 20, right: 30, top: 40 })),
                ("b", "FIRM", 5, "N", Some(Halo { soft: true, left: 1, bottom: 2, right: 3, top: 4 })),
                ("d", "PLACED", -7, "E", None),
                ("e", "COVER", 0, "S", None),
            ]
        );
    }
}

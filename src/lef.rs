//! Unified tech-LEF reader — the per-layer electrical + geometric attributes the
//! engines need, parsed once. **Superset** of the views the engines historically
//! kept separately:
//!
//! - extraction needs default routing **WIDTH** + metal **THICKNESS** (edge-gap
//!   coupling + the field kernel);
//! - PDN / EM needs sheet **RESISTANCE** (`RPERSQ`), **WIDTH**, and current-density
//!   limits (`DCCURRENTDENSITY AVERAGE`, `ACCURRENTDENSITY RMS|PEAK`).
//!
//! Reads `LAYER <name> … END <name>` blocks (ignoring vias / macros / pins).
//! Pure std — fully unit-tested offline.
//!
//! The struct keeps three projections in sync at parse time so every historical
//! consumer works unchanged: `layers` (full per-layer record), and the
//! width/thickness-only maps `widths` / `thicknesses`.

use std::collections::BTreeMap;

/// Per-layer attributes (union of the timing-extraction and PDN/EM views).
#[derive(Debug, Clone, Default)]
pub struct Layer {
    pub routing: bool,     // TYPE ROUTING (vs CUT / other) — the metal stack
    pub width_um: f64,     // default routing width (um)
    pub thickness_um: f64, // metal thickness (um) — field kernel
    pub rpersq: f64,       // sheet resistance (ohm/square) — PDN + RC
    pub cpersqdist: f64,   // area capacitance to the plane below (per unit^2) — RC
    pub edge_cap: f64,     // fringe / edge capacitance (per unit length) — RC
    pub cut_res: f64,      // per-cut resistance (ohm) on a CUT layer — via RC
    pub dc_jmax: f64,      // DC average current-density limit (mA/um) — EM
    pub ac_rms: f64,       // AC RMS current-density limit (mA/um)
    pub ac_peak: f64,      // AC peak current-density limit (mA/um)
    /// Same-mask spacing rules from `PROPERTY LEF58_*` strings (the forms odb drops).
    pub same_mask: crate::lef58_samemask::SameMaskRules,
    /// `DIRECTION` — the preferred routing direction.
    pub direction: Option<Direction>,
    /// `PITCH p ;` or `PITCH px py ;` as (x, y) microns; one value sets both, as odb's `setPitch`.
    pub pitch_um: Option<(f64, f64)>,
    /// `OFFSET o ;` or `OFFSET ox oy ;` as (x, y) microns; one value sets both, as odb's `setOffset`.
    pub offset_um: Option<(f64, f64)>,
    /// `MINWIDTH` as written; see [`Layer::min_width_um`] for the value odb uses.
    pub minwidth_um: Option<f64>,
    /// `AREA a ;`, square microns: the minimum metal area. The last statement wins, as odb's
    /// `lefiLayer::setArea` keeps one value (`dbTechLayer::setArea` then stores it in dbu²).
    pub area_um2: Option<f64>,
    /// The last plain `SPACING` (no RANGE / LENGTHTHRESHOLD / ADJACENTCUTS / ENDOFLINE / LAYER).
    pub spacing_plain_um: Option<f64>,
    /// The first entry of the last `SPACINGTABLE PARALLELRUNLENGTH`.
    pub spacing_table_um: Option<f64>,
    /// `LEF58_PITCH ... FIRSTLASTPITCH f`: the pitch of the first and last tracks, which `ifp`
    /// uses to make non-uniform tracks when it is above zero.
    pub first_last_pitch_um: Option<f64>,
    /// `PROPERTY LEF58_PITCH` strings, applied over `PITCH` when the layer closes.
    lef58_pitch: Vec<String>,
    /// `PROPERTY LEF58_TYPE "TYPE <kind> ;"`: the kind as written (MIMCAP, PADMETAL, ...).
    pub lef58_type: Option<String>,
    /// `MASK n`: how many masks (colours) the layer is split over (odb `setNumMasks`).
    pub num_masks: Option<u32>,
    /// `TYPE` as written, upper case (ROUTING, CUT, MASTERSLICE, OVERLAP, IMPLANT, ...).
    pub layer_type: Option<String>,
}

/// A layer's preferred routing direction (LEF `DIRECTION`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    Horizontal,
    Vertical,
    Diag45,
    Diag135,
}

impl Layer {
    /// Apply the layer's `LEF58_PITCH` properties, in order, over its `PITCH`. odb reads layer
    /// properties right after `PITCH` (`lefinReader::layer`), so the property wins wherever the
    /// two are written. Grammar (`lefTechLayerPitchRuleParser`): `PITCH a [b] [FIRSTLASTPITCH f] ;`
    /// and nothing else; a string that does not parse sets the pitch to 0 and clears
    /// FIRSTLASTPITCH.
    fn apply_lef58_pitch(&mut self) {
        for value in std::mem::take(&mut self.lef58_pitch) {
            let spaced = value.replace(';', " ; ");
            let t: Vec<&str> = spaced.split_whitespace().collect();
            let num = |s: &str| s.parse::<f64>().ok();
            let (pitch, rest) = match t.as_slice() {
                ["PITCH", a, b, rest @ ..] if num(a).is_some() && num(b).is_some() => {
                    (num(a).zip(num(b)), rest)
                }
                ["PITCH", a, rest @ ..] => (num(a).map(|v| (v, v)), rest),
                _ => (None, &[][..]),
            };
            let first_last = match rest {
                [";"] => Some(None),
                ["FIRSTLASTPITCH", f, ";"] => num(f).map(Some),
                _ => None,
            };
            match (pitch, first_last) {
                (Some(p), Some(f)) => {
                    self.pitch_um = Some(p);
                    if f.is_some() {
                        self.first_last_pitch_um = f;
                    }
                }
                _ => {
                    self.pitch_um = Some((0.0, 0.0));
                    self.first_last_pitch_um = None;
                }
            }
        }
    }

    /// Whether odb gives this layer a routing level: a `TYPE ROUTING` layer, unless its
    /// `LEF58_TYPE` is MIMCAP or STACKEDMIMCAP, which sets the level to 0 and takes the layer out of
    /// the routing-layer count (odb `dbTechLayer::setLef58Type`). Tools that walk routing levels
    /// (the floorplanner's `make_tracks`, for one) skip a layer without one.
    pub fn has_routing_level(&self) -> bool {
        self.routing && !matches!(self.lef58_type.as_deref(), Some("MIMCAP" | "STACKEDMIMCAP"))
    }

    /// The minimum width odb uses: `MINWIDTH` when given, else, on a routing layer, `WIDTH`
    /// (odb `lefinReader::layer`). `None` when neither applies.
    pub fn min_width_um(&self) -> Option<f64> {
        self.minwidth_um.or((self.routing && self.width_um > 0.0).then_some(self.width_um))
    }

    /// The layer's minimum spacing as odb's `getSpacing` holds it: odb applies every `SPACING`
    /// statement first and every spacing table after, so a parallel-run-length table's first
    /// entry wins over a plain `SPACING` wherever the two are written.
    pub fn spacing_um(&self) -> Option<f64> {
        self.spacing_table_um.or(self.spacing_plain_um)
    }
}

/// LEF `SITE` class.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SiteClass {
    Pad,
    Core,
    Virtual,
}

/// A LEF `SITE`: the placement unit rows are made of.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Site {
    pub name: String,
    pub class: Option<SiteClass>,
    /// `SIZE w BY h` in microns.
    pub size_um: Option<(f64, f64)>,
    pub symmetry_x: bool,
    pub symmetry_y: bool,
    pub symmetry_r90: bool,
    /// `ROWPATTERN site orient ...` as (site, orientation) pairs.
    pub row_pattern: Vec<(String, String)>,
}

/// Interpret one `;`-terminated statement of a `SITE` block. Keywords match without case; site
/// names and orientations keep theirs.
fn apply_site_stmt(stmt: &[String], site: &mut Site) {
    let up: Vec<String> = stmt.iter().map(|x| x.to_ascii_uppercase()).collect();
    let t: Vec<&str> = up.iter().map(String::as_str).collect();
    match t.as_slice() {
        ["SIZE", w, "BY", h] => {
            if let (Ok(w), Ok(h)) = (w.parse::<f64>(), h.parse::<f64>()) {
                site.size_um = Some((w, h));
            }
        }
        ["CLASS", c] => {
            site.class = match *c {
                "PAD" => Some(SiteClass::Pad),
                "CORE" => Some(SiteClass::Core),
                "VIRTUAL" => Some(SiteClass::Virtual),
                _ => site.class,
            }
        }
        ["SYMMETRY", rest @ ..] => {
            for r in rest {
                match *r {
                    "X" => site.symmetry_x = true,
                    "Y" => site.symmetry_y = true,
                    "R90" => site.symmetry_r90 = true,
                    _ => {}
                }
            }
        }
        ["ROWPATTERN", ..] => {
            for pair in stmt[1..].chunks(2) {
                if let [n, o] = pair {
                    site.row_pattern.push((n.clone(), o.clone()));
                }
            }
        }
        _ => {}
    }
}

/// A `PROPERTY` statement's text is complete: its quotes are balanced and a `;` follows the last
/// quote (or ends an unquoted value).
fn property_closed(text: &str) -> bool {
    let quotes = text.matches('"').count();
    if quotes % 2 == 1 {
        return false;
    }
    let tail = match text.rfind('"') {
        Some(i) => &text[i + 1..],
        None => text,
    };
    tail.contains(';')
}

/// `PROPERTY name "value" ;` (or an unquoted value): the name and the value inside the quotes.
fn property_value(text: &str) -> Option<(&str, &str)> {
    let body = text.trim_start();
    let body = body.get(8..).filter(|_| body[..8].eq_ignore_ascii_case("PROPERTY"))?;
    let body = body.trim_start();
    let name_end = body.find(char::is_whitespace)?;
    let (name, rest) = body.split_at(name_end);
    let rest = rest.trim();
    let value = match (rest.find('"'), rest.rfind('"')) {
        (Some(a), Some(b)) if b > a => &rest[a + 1..b],
        _ => rest.trim_end_matches(';').trim(),
    };
    Some((name, value))
}

/// Accumulate a layer's tokens to its `;`-terminated statements and apply each one; a quoted
/// string (a `PROPERTY LEF58_x "...;..."` value) carries its semicolons and keywords inside.
fn feed_layer_stmt(toks: &[&str], stmt: &mut Vec<String>, in_quote: &mut bool, layer: &mut Layer) {
    for t in toks {
        if *in_quote {
            stmt.push((*t).to_string());
            if t.ends_with('"') {
                *in_quote = false;
            }
            continue;
        }
        if t.starts_with('"') && !(t.len() > 1 && t.ends_with('"')) {
            *in_quote = true;
            stmt.push((*t).to_string());
            continue;
        }
        if *t == ";" {
            apply_layer_stmt(stmt, layer);
            stmt.clear();
        } else if let Some(head) = t.strip_suffix(';') {
            if !head.is_empty() {
                stmt.push(head.to_string());
            }
            apply_layer_stmt(stmt, layer);
            stmt.clear();
        } else {
            stmt.push((*t).to_string());
        }
    }
}

/// Pin direction from a cell-LEF `MACRO`/`PIN` (`DIRECTION INPUT|OUTPUT|INOUT`).
/// Drives SPEF `*CONN` driver/load marking.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PinDir {
    #[default]
    Unknown,
    Input,
    Output,
    Inout,
}

#[derive(Debug, Clone, Default)]
pub struct MacroPin {
    pub name: String,
    pub direction: PinDir,
    /// The `PORT` shapes in LEF order, each on the layer last named before it, in the macro's
    /// own coordinates (cut layers included). [`Macro::placed`] puts one on the die.
    pub shapes: Vec<(String, ObsShape)>,
}

/// A std-cell abstract from the cell LEF `MACRO` section — the pin list, each pin's
/// direction and shapes, and the cell's footprint.
#[derive(Debug, Clone, Default)]
pub struct Macro {
    pub name: String,
    pub pins: BTreeMap<String, MacroPin>,
    /// `SIZE <w> BY <h> ;` in microns — the placed footprint.
    ///
    /// Load-bearing for power integrity: DEF places an instance by its **origin**, but a
    /// cell draws its supply through a pin that spans the cell, so current enters the rail
    /// around the cell's centre. Using the origin instead displaces every load by half a
    /// cell width, which is invisible on small cells and is not on wide ones.
    pub size_um: (f64, f64),
    /// `ORIGIN x y ;` in microns: added to every shape, it puts the macro's lower-left corner
    /// at (0, 0).
    pub origin_um: (f64, f64),
    /// The macro's `CLASS` as written (`CORE WELLTAP`, `ENDCAP PRE`, `BLOCK`, ...).
    pub class: Option<String>,
    /// Each `PROPERTY LEF58_CLASS "..."` string of the macro (not of a pin), in file order, as
    /// written inside the quotes. [`Macro::master_class`] applies them over `class`.
    pub lef58_class: Vec<String>,
    /// Where the macro was defined among this parse's macros, from 0: odb gives masters ids in
    /// the order its library creates them (`compare_by_id` orders by it).
    pub index: usize,
    /// `SITE name ;` (no site pattern): the site the macro is placed on (odb `setSite`).
    pub site: Option<String>,
    /// `SYMMETRY X Y R90`: the flips the macro allows (odb `setSymmetryX` / `Y` / `R90`).
    pub symmetry_x: bool,
    pub symmetry_y: bool,
    pub symmetry_r90: bool,
    /// The `OBS` shapes in LEF order, each on the layer last named before it (odb
    /// `dbMaster::getObstructions`; polygons are kept as written, not decomposed).
    pub obs: Vec<(String, ObsShape)>,
}

impl Macro {
    /// Where a box of this macro lands on the die, in microns, for an instance placed at `at`
    /// with a DEF orientation: DEF's point is the lower-left corner of the ORIENTED cell, so the
    /// box turns about the macro's origin and the turned cell is moved back onto that point.
    #[must_use]
    pub fn placed(&self, rect: [f64; 4], at: (f64, f64), orient: &str) -> [f64; 4] {
        let (w, h) = self.size_um;
        let turn = |x: f64, y: f64| match orient {
            "S" | "R180" => (w - x, h - y),
            "FN" | "MY" => (w - x, y),
            "FS" | "MX" => (x, h - y),
            "W" | "R90" => (h - y, x),
            "E" | "R270" => (y, w - x),
            "FW" | "MX90" | "MXR90" => (y, x),
            "FE" | "MY90" | "MYR90" => (h - y, w - x),
            _ => (x, y),
        };
        let (ox, oy) = self.origin_um;
        let (x0, y0) = turn(rect[0] + ox, rect[1] + oy);
        let (x1, y1) = turn(rect[2] + ox, rect[3] + oy);
        [x0.min(x1) + at.0, y0.min(y1) + at.1, x0.max(x1) + at.0, y0.max(y1) + at.1]
    }

    /// The class the macro ends up with, as odb's master type reads (`lefinReader::macro`): the
    /// `CLASS` first, then each `LEF58_CLASS` string over it in file order, written back as class
    /// words (`ENDCAP LEFTEDGE`, `CORE WELLTAP`). See [`lef58_class_type`] for how a string is read.
    #[must_use]
    pub fn master_class(&self) -> Option<String> {
        let mut class = self.class.clone();
        for v in &self.lef58_class {
            if let (Some(c), _) = lef58_class_type(v) {
                class = Some(c);
            }
        }
        class
    }
}

/// A `LEF58_CLASS` string read as odb's `lefMacroClassTypeParser` reads it, giving (the class
/// words it sets, whether the whole string parsed). The rules, from that grammar:
/// - `CLASS` then one family: `ENDCAP <kind>`, `COVER [BUMP]`, `RING`, `BLOCK [BLACKBOX] [SOFT]`,
///   `CORE [FEEDTHRU] [TIEHIGH] [TIELOW] [SPACER] [ANTENNACELL] [WELLTAP]`, `PAD [INPUT] [OUTPUT]
///   [INOUT] [POWER] [SPACER] [AREAIO]` (the optional words in that order), then `;`.
/// - Each keyword sets the type the moment it matches, so the LAST matched wins (`CORE SPACER
///   WELLTAP` is `CORE WELLTAP`), and a string that fails later keeps what it set (odb warns,
///   ODB-2000, and keeps the type): `(Some(..), false)`.
/// - Keywords match case-sensitively, as literal prefixes after skipped white space, with no
///   word boundary (`ENDCAP PREX ;` sets `ENDCAP PRE`, then fails at `X`).
/// - The `ENDCAP` kinds are tried in the grammar's order; no kind is a prefix of a later one.
#[must_use]
pub fn lef58_class_type(value: &str) -> (Option<String>, bool) {
    const ENDCAP: [&str; 18] = [
        "BOTTOMEDGE", "TOPEDGE", "RIGHTEDGE", "LEFTEDGE", "RIGHTBOTTOMEDGE", "LEFTBOTTOMEDGE", "RIGHTTOPEDGE",
        "LEFTTOPEDGE", "RIGHTBOTTOMCORNER", "LEFTBOTTOMCORNER", "RIGHTTOPCORNER", "LEFTTOPCORNER", "PRE", "POST",
        "TOPLEFT", "TOPRIGHT", "BOTTOMLEFT", "BOTTOMRIGHT",
    ];
    let mut rest = value;
    // a keyword after white space, as a literal prefix (qi `lit` under the `space` skipper)
    let mut lit = |w: &str| -> bool {
        let t = rest.trim_start();
        match t.strip_prefix(w) {
            Some(r) => {
                rest = r;
                true
            }
            None => false,
        }
    };
    let mut set: Option<String> = None;
    if !lit("CLASS") {
        return (None, false);
    }
    let family_ok = if lit("ENDCAP") {
        match ENDCAP.iter().find(|k| lit(k)) {
            Some(k) => {
                set = Some(format!("ENDCAP {k}"));
                true
            }
            None => false,
        }
    } else {
        let families: [(&str, &[&str]); 5] = [
            ("COVER", &["BUMP"]),
            ("RING", &[]),
            ("BLOCK", &["BLACKBOX", "SOFT"]),
            ("CORE", &["FEEDTHRU", "TIEHIGH", "TIELOW", "SPACER", "ANTENNACELL", "WELLTAP"]),
            ("PAD", &["INPUT", "OUTPUT", "INOUT", "POWER", "SPACER", "AREAIO"]),
        ];
        match families.iter().find(|(f, _)| lit(f)) {
            Some((f, subs)) => {
                set = Some((*f).to_string());
                for sub in subs.iter() {
                    if lit(sub) {
                        set = Some(format!("{f} {sub}"));
                    }
                }
                true
            }
            None => false,
        }
    };
    let ok = family_ok && lit(";") && rest.trim().is_empty();
    (set, ok)
}

/// One obstruction shape of a macro, in microns, relative to the macro origin.
#[derive(Debug, Clone, PartialEq)]
pub enum ObsShape {
    Rect([f64; 4]),
    Polygon(Vec<(f64, f64)>),
}

/// A fixed `VIA` definition (odb `lefinReader::via`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct LefVia {
    pub name: String,
    pub default: bool,
    pub resistance: Option<f64>,
    /// Per layer, in file order, its `RECT`s as (x0, y0, x1, y1) microns, min before max.
    pub shapes: Vec<(String, Vec<[f64; 4]>)>,
    /// The generated-via form (`VIARULE` + `CUTSIZE` + `LAYERS` ...), when the via uses it.
    pub params: Option<ViaParams>,
}

/// A via made from a generate rule (`VIA ... VIARULE r ; CUTSIZE ... ;`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ViaParams {
    pub rule: String,
    pub cut_size: (f64, f64),
    /// (bottom metal, cut, top metal)
    pub layers: (String, String, String),
    pub cut_spacing: (f64, f64),
    /// (bottom x, bottom y, top x, top y). odb writes an `OFFSET` over these, so when the via
    /// states one, these are its values (`lefinReader::via`).
    pub enclosure: [f64; 4],
    pub rowcol: Option<(i64, i64)>,
    pub origin: Option<(f64, f64)>,
    pub pattern: Option<String>,
}

/// One layer of a `VIARULE ... GENERATE` (odb `lefinReader::viaGenerateRule`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ViaRuleLayer {
    pub name: String,
    pub direction: Option<Direction>,
    pub enclosure: Option<(f64, f64)>,
    pub width: Option<(f64, f64)>,
    pub overhang: Option<f64>,
    pub metal_overhang: Option<f64>,
    pub rect: Option<[f64; 4]>,
    pub spacing: Option<(f64, f64)>,
    pub resistance: Option<f64>,
}

/// A `VIARULE ... GENERATE`: how a via between two metals is made for any wire width.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ViaGenerateRule {
    pub name: String,
    pub default: bool,
    pub layers: Vec<ViaRuleLayer>,
}

/// The block a top-level `VIA` or `VIARULE` header opened.
enum ViaBlock {
    Via(Box<LefVia>, Option<String>),
    Rule(ViaGenerateRule),
    /// A VIARULE without GENERATE: a list of vias, not read here.
    Other,
}

fn rect4(v: &[f64]) -> [f64; 4] {
    [v[0].min(v[2]), v[1].min(v[3]), v[0].max(v[2]), v[1].max(v[3])]
}

/// Apply one `;`-terminated statement inside a `VIA` or `VIARULE ... GENERATE` block. Keywords match
/// without case; layer and rule names keep theirs.
fn apply_via_stmt(stmt: &[String], block: &mut ViaBlock, offset: &mut Option<[f64; 4]>) {
    let up: Vec<String> = stmt.iter().map(|x| x.to_ascii_uppercase()).collect();
    let t: Vec<&str> = up.iter().map(String::as_str).collect();
    let nums: Vec<f64> = stmt.iter().skip(1).filter_map(|x| x.parse::<f64>().ok()).collect();
    match block {
        ViaBlock::Via(v, cur_layer) => {
            let p = v.params.get_or_insert_with(ViaParams::default);
            match t.as_slice() {
                ["RESISTANCE", _] => v.resistance = nums.first().copied(),
                ["LAYER", _] => {
                    *cur_layer = Some(stmt[1].clone());
                    v.shapes.push((stmt[1].clone(), Vec::new()));
                }
                ["RECT", ..] => {
                    // `RECT [MASK n] x0 y0 x1 y1`: the mask number is the first of the numbers
                    let coords = if t.get(1) == Some(&"MASK") { nums.get(1..).unwrap_or(&[]) } else { &nums[..] };
                    if let (Some(_), Some((_, rects)), 4) = (cur_layer.as_ref(), v.shapes.last_mut(), coords.len()) {
                        rects.push(rect4(coords));
                    }
                }
                ["VIARULE", _] => p.rule = stmt[1].clone(),
                ["CUTSIZE", _, _] if nums.len() == 2 => p.cut_size = (nums[0], nums[1]),
                ["LAYERS", _, _, _] => p.layers = (stmt[1].clone(), stmt[2].clone(), stmt[3].clone()),
                ["CUTSPACING", _, _] if nums.len() == 2 => p.cut_spacing = (nums[0], nums[1]),
                ["ENCLOSURE", _, _, _, _] if nums.len() == 4 => p.enclosure = [nums[0], nums[1], nums[2], nums[3]],
                ["ROWCOL", _, _] if nums.len() == 2 => p.rowcol = Some((nums[0] as i64, nums[1] as i64)),
                ["ORIGIN", _, _] if nums.len() == 2 => p.origin = Some((nums[0], nums[1])),
                ["OFFSET", _, _, _, _] if nums.len() == 4 => *offset = Some([nums[0], nums[1], nums[2], nums[3]]),
                ["PATTERN", _] => p.pattern = Some(stmt[1].clone()),
                _ => {}
            }
        }
        ViaBlock::Rule(r) => {
            if let ["LAYER", _] = t.as_slice() {
                r.layers.push(ViaRuleLayer { name: stmt[1].clone(), ..ViaRuleLayer::default() });
                return;
            }
            let Some(l) = r.layers.last_mut() else { return };
            match t.as_slice() {
                ["DIRECTION", "HORIZONTAL"] => l.direction = Some(Direction::Horizontal),
                ["DIRECTION", "VERTICAL"] => l.direction = Some(Direction::Vertical),
                ["ENCLOSURE", _, _] if nums.len() == 2 => l.enclosure = Some((nums[0], nums[1])),
                ["WIDTH", _, "TO", _] if nums.len() == 2 => l.width = Some((nums[0], nums[1])),
                ["OVERHANG", _] => l.overhang = nums.first().copied(),
                ["METALOVERHANG", _] => l.metal_overhang = nums.first().copied(),
                ["RECT", _, _, _, _] if nums.len() == 4 => l.rect = Some(rect4(&nums)),
                ["SPACING", _, "BY", _] if nums.len() == 2 => l.spacing = Some((nums[0], nums[1])),
                ["RESISTANCE", _] => l.resistance = nums.first().copied(),
                _ => {}
            }
        }
        ViaBlock::Other => {}
    }
}

#[derive(Debug, Clone, Default)]
pub struct Lef {
    pub layers: BTreeMap<String, Layer>,
    /// Cell abstracts (MACRO section) — empty for a pure tech LEF.
    pub macros: BTreeMap<String, Macro>,
    /// routing layers in LEF **declaration order** (the metal stack, bottom→top) —
    /// so consumers that index by stack position (e.g. an OpenRCX captable's
    /// `Metal N`) map correctly even when names don't sort (metal2 vs metal10).
    pub routing_order: Vec<String>,
    /// Every layer in LEF declaration order (the whole stack: wells, cuts, metals, ...).
    pub layer_order: Vec<String>,
    /// layer → default routing width (um) — projection of `layers`.
    pub widths: BTreeMap<String, f64>,
    /// layer → metal thickness (um) — projection of `layers`.
    pub thicknesses: BTreeMap<String, f64>,
    /// via name → the layers its `VIA` block lists, in declaration order.
    ///
    /// A DEF net states a via by name at a point; only the LEF says which two routing
    /// layers that via actually joins. Everything else is inference — the routing layer
    /// in effect when the via is declared can be either side of the pair, so a consumer
    /// guessing from that alone will connect the wrong two layers wherever three meet.
    /// The list includes the cut layer, since a tech LEF is what tells routing from cut.
    pub vias: BTreeMap<String, Vec<String>>,
    /// `UNITS` conversion factors this reader did NOT apply, as `(quantity, factor)`.
    ///
    /// LEF states its electrical units in a `UNITS` block — `CAPACITANCE PICOFARADS 1 ;`,
    /// `RESISTANCE OHMS 1 ;`. The factor is 1 in every PDK we have seen, and this reader
    /// assumes it. If a file says otherwise, every resistance and capacitance we report is
    /// scaled wrong, and nothing about the numbers would look unusual — so the assumption is
    /// recorded rather than made silently. See [`Lef::health`].
    pub unapplied_units: Vec<(String, f64)>,
    /// `MANUFACTURINGGRID` in microns.
    pub manufacturing_grid_um: Option<f64>,
    /// `UNITS DATABASE MICRONS n` as written.
    pub database_microns: Option<f64>,
    /// `SITE` blocks by name; a repeated name keeps the first, as odb's `lefinReader::site`.
    pub sites: BTreeMap<String, Site>,
    /// Top-level `VIA` definitions in full, by name; a repeated name keeps the first (odb ignores a
    /// duplicate). [`Lef::vias`] is the older layers-only view, which keeps the last.
    pub via_defs: BTreeMap<String, LefVia>,
    /// `VIARULE ... GENERATE` rules by name; a repeated name keeps the first (odb ignores it).
    pub via_generate_rules: BTreeMap<String, ViaGenerateRule>,
}

/// Interpret ONE complete `;`-terminated statement from a `LAYER` block.
///
/// The statement is the whole construct, so its first token names it unambiguously: a
/// `SPACINGTABLE ... WIDTH 3 0.28` arrives here as one `SPACINGTABLE` statement and matches
/// nothing, where a line-based reader would have seen a bare `WIDTH 3 0.28` row.
fn apply_layer_stmt(stmt: &[String], l: &mut Layer) {
    // keywords match without case, as the reference's lexer matches them; a number is unchanged
    let up: Vec<String> = stmt.iter().map(|x| x.to_ascii_uppercase()).collect();
    let t: Vec<&str> = up.iter().map(String::as_str).collect();
    let num = |s: &str| s.parse::<f64>().ok();
    match t.as_slice() {
        ["WIDTH", w] => {
            if let Some(v) = num(w) {
                l.width_um = v;
            }
        }
        ["THICKNESS", x] => {
            if let Some(v) = num(x) {
                l.thickness_um = v;
            }
        }
        ["TYPE", kind] => {
            l.routing = *kind == "ROUTING";
            l.layer_type = Some(kind.to_string());
        }
        ["RESISTANCE", "RPERSQ", v] => {
            if let Some(x) = num(v) {
                l.rpersq = x;
            }
        }
        // plain RESISTANCE <ohm> on a CUT layer = per-cut via resistance
        ["RESISTANCE", v] => {
            if let Some(x) = num(v) {
                l.cut_res = x;
            }
        }
        ["CAPACITANCE", "CPERSQDIST", v] => {
            if let Some(x) = num(v) {
                l.cpersqdist = x;
            }
        }
        ["EDGECAPACITANCE", v] => {
            if let Some(x) = num(v) {
                l.edge_cap = x;
            }
        }
        ["DCCURRENTDENSITY", "AVERAGE", v] => {
            if let Some(x) = num(v) {
                l.dc_jmax = x;
            }
        }
        ["ACCURRENTDENSITY", "RMS", v] => {
            if let Some(x) = num(v) {
                l.ac_rms = x;
            }
        }
        // `PROPERTY LEF58_x "…"`: the value is the quoted string, keywords and semicolons
        // inside it; the raw tokens are used, since the reader matches keywords itself
        ["PROPERTY", name, ..] if name.starts_with("LEF58_") => {
            let value = stmt[2..].join(" ");
            let value = value.trim().trim_matches('"');
            if *name == "LEF58_PITCH" {
                l.lef58_pitch.push(value.to_string());
            }
            // `TYPE <kind> ;` — odb sets the kind as soon as it reads it (lefTechLayerTypeParser)
            if *name == "LEF58_TYPE" {
                let spaced = value.replace(';', " ; ");
                if let ["TYPE", kind, ..] = spaced.split_whitespace().collect::<Vec<_>>().as_slice() {
                    l.lef58_type = Some(kind.to_string());
                }
            }
            l.same_mask.read_property(name, value);
        }
        ["ACCURRENTDENSITY", "PEAK", v] => {
            if let Some(x) = num(v) {
                l.ac_peak = x;
            }
        }
        ["DIRECTION", d] => {
            l.direction = match *d {
                "HORIZONTAL" => Some(Direction::Horizontal),
                "VERTICAL" => Some(Direction::Vertical),
                "DIAG45" => Some(Direction::Diag45),
                "DIAG135" => Some(Direction::Diag135),
                _ => l.direction,
            }
        }
        ["PITCH", p] => {
            if let Some(v) = num(p) {
                l.pitch_um = Some((v, v));
            }
        }
        ["PITCH", px, py] => {
            if let (Some(x), Some(y)) = (num(px), num(py)) {
                l.pitch_um = Some((x, y));
            }
        }
        ["OFFSET", o] => {
            if let Some(v) = num(o) {
                l.offset_um = Some((v, v));
            }
        }
        ["OFFSET", ox, oy] => {
            if let (Some(x), Some(y)) = (num(ox), num(oy)) {
                l.offset_um = Some((x, y));
            }
        }
        ["MASK", n] => {
            if let Ok(v) = n.parse::<u32>() {
                l.num_masks = Some(v);
            }
        }
        ["MINWIDTH", w] => {
            if let Some(v) = num(w) {
                l.minwidth_um = Some(v);
            }
        }
        ["AREA", a] => {
            if let Some(v) = num(a) {
                l.area_um2 = Some(v);
            }
        }
        // odb sets the layer spacing only from a SPACING that is none of the qualified forms
        ["SPACING", v, rest @ ..] => {
            let qualified = rest.iter().any(|k| {
                matches!(*k, "RANGE" | "LENGTHTHRESHOLD" | "ADJACENTCUTS" | "ENDOFLINE" | "LAYER")
            });
            if let (Some(x), false) = (num(v), qualified) {
                l.spacing_plain_um = Some(x);
            }
        }
        // PARALLELRUNLENGTH l... WIDTH w s s ... — odb takes the entry at width 0, length 0
        ["SPACINGTABLE", "PARALLELRUNLENGTH", rest @ ..] => {
            if let Some(i) = rest.iter().position(|k| *k == "WIDTH") {
                if let Some(x) = rest.get(i + 2).and_then(|v| num(v)) {
                    l.spacing_table_um = Some(x);
                }
            }
        }
        _ => {}
    }
}

impl Lef {
    /// One line on whether the read can be trusted, or `None` when nothing looks wrong.
    pub fn health(&self) -> Option<String> {
        let mut notes = Vec::new();
        for (q, f) in &self.unapplied_units {
            notes.push(format!(
                "UNITS {q} conversion factor is {f}, not 1 — this reader does not apply it, so                  every {} value it reports is scaled by {f}",
                q.to_ascii_lowercase()
            ));
        }
        // A **cell** LEF is macros with no LAYER blocks, and a **PDN** LEF names layers with no
        // attributes at all — both perfectly normal. Only a file that carries per-layer
        // ELECTRICAL data, and therefore means to be a tech LEF, is suspect without a routing
        // stack: that is the one whose numbers we would go on to use.
        let has_electrical = self
            .layers
            .values()
            .any(|l| l.width_um > 0.0 || l.rpersq > 0.0 || l.thickness_um > 0.0);
        if has_electrical && self.routing_order.is_empty() {
            notes.push(
                "layers carry electrical data but none is TYPE ROUTING — nothing to extract on"
                    .to_string(),
            );
        }
        (!notes.is_empty()).then(|| notes.join("; "))
    }
}

#[derive(Debug)]
pub struct LefError(pub String);
impl std::fmt::Display for LefError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "lef error: {}", self.0)
    }
}
impl std::error::Error for LefError {}

/// One OBS or PORT shape statement (`RECT [MASK n] x1 y1 x2 y2 ;` or `POLYGON [MASK n] x y ... ;`),
/// tokens with the `;` still attached or separate. `ITERATE` forms and anything unreadable
/// give `None` (dropped, not guessed at).
fn obs_shape(words: &[String]) -> Option<ObsShape> {
    let mut nums: Vec<f64> = Vec::new();
    let mut it = words.iter().skip(1).map(|w| w.trim_end_matches(';')).filter(|w| !w.is_empty()).peekable();
    if it.peek() == Some(&"MASK") {
        it.next();
        it.next();
    }
    for w in it {
        nums.push(w.parse().ok()?);
    }
    match words.first().map(String::as_str) {
        Some("RECT") if nums.len() == 4 => Some(ObsShape::Rect([nums[0], nums[1], nums[2], nums[3]])),
        Some("POLYGON") if nums.len() >= 6 && nums.len().is_multiple_of(2) => {
            Some(ObsShape::Polygon(nums.chunks(2).map(|p| (p[0], p[1])).collect()))
        }
        _ => None,
    }
}

impl Lef {
    /// Parse LEF text. Errors when no `LAYER` blocks are found (a LEF with no
    /// layers is almost always a wrong/empty file). Consumers that want a lenient
    /// "no LEF" path use `Lef::default()` instead of parsing an empty string.
    pub fn parse(text: &str) -> Result<Lef, LefError> {
        let mut layers: BTreeMap<String, Layer> = BTreeMap::new();
        let mut routing_order: Vec<String> = Vec::new();
        let mut layer_order: Vec<String> = Vec::new();
        let mut cur: Option<(String, Layer)> = None;
        let mut macros: BTreeMap<String, Macro> = BTreeMap::new();
        // Macro-section state. While inside a MACRO we must NOT treat its inner
        // `LAYER <m> ;` (PIN PORT geometry) lines as tech-layer starts.
        let mut cur_macro: Option<Macro> = None;
        let mut cur_pin: Option<MacroPin> = None;
        // inside a macro's OBS block: the layer the shapes go on, and a shape statement
        // still open (a POLYGON may span lines; it ends at `;`)
        let mut obs: Option<(String, Vec<String>)> = None;
        // the same for the current pin's PORT shapes
        let mut port: (String, Vec<String>) = (String::new(), Vec::new());
        // a macro `PROPERTY` statement still open: the raw text so far (a quoted string may span
        // lines, and nothing inside it is a keyword)
        let mut macro_prop: Option<String> = None;
        let mut vias: BTreeMap<String, Vec<String>> = BTreeMap::new();
        // VIA / VIARULE blocks carry their own `LAYER <l> ;` lines. Those are not tech-layer
        // declarations and must not be read as such, so the block is shielded the same way
        // a MACRO is. VIA blocks additionally record what they join; VIARULE is generated
        // geometry and only needs shielding.
        let mut cur_via: Option<(String, Vec<String>, bool)> = None;
        let mut via_block: Option<ViaBlock> = None;
        let mut via_offset: Option<[f64; 4]> = None;
        let mut via_defs: BTreeMap<String, LefVia> = BTreeMap::new();
        let mut via_generate_rules: BTreeMap<String, ViaGenerateRule> = BTreeMap::new();
        let mut in_propdefs = false;
        let mut shield: Option<String> = None;
        let mut cur_site: Option<Site> = None;
        let mut sites: BTreeMap<String, Site> = BTreeMap::new();
        let mut manufacturing_grid_um: Option<f64> = None;
        let mut database_microns: Option<f64> = None;
        // A LEF statement is `;`-terminated and may span lines; these carry the partial one.
        let mut stmt: Vec<String> = Vec::new();
        let mut in_quote = false;
        let mut in_units = false;
        let mut unapplied_units: Vec<(String, f64)> = Vec::new();
        for raw in text.lines() {
            let line = match raw.find('#') {
                Some(i) => &raw[..i],
                None => raw,
            };
            // ⛔ KEYWORDS WITHOUT CASE, as the reference reads them: IHP writes `Via`, and a cell
            // LEF in lower case (`macro` / `size` / `pin`) is legal. Matched as written, IHP's tech
            // LEF gave none of its 300 vias. Only keywords are folded — a name keeps its case.
            let words: Vec<String> = line
                .split_whitespace()
                .enumerate()
                .map(|(k, w)| {
                    let u = w.to_ascii_uppercase();
                    if k == 0 || matches!(u.as_str(), "BY" | "UNITS" | "PROPERTYDEFINITIONS" | "LIBRARY") {
                        u
                    } else {
                        w.to_string()
                    }
                })
                .collect();
            let toks: Vec<&str> = words.iter().map(String::as_str).collect();

            // ⛔ INSIDE A QUOTED STRING NOTHING IS A KEYWORD: the reference's lexer reads a quoted
            // string as one token. gscl45nm's via1 carries a `LEF58_SPACINGTABLE "…` string with a
            // line `LAYER metal1 NOSTACK`; matched as a line, it opened a layer and via1 was lost.
            if in_quote {
                if let Some((_, l)) = cur.as_mut() {
                    feed_layer_stmt(&toks, &mut stmt, &mut in_quote, l);
                    continue;
                }
            }

            // ---- shielded blocks: NONDEFAULTRULE and SITE, to their `END <name>` ----
            // A NONDEFAULTRULE carries its own `LAYER met1 … END met1`; read as a tech layer, it
            // REPLACED met1 with the rule's width, losing the layer's resistance and thickness.
            // ---- site mode: SIZE / CLASS / SYMMETRY / ROWPATTERN to `END <name>` ----
            if let Some(site) = cur_site.as_mut() {
                if let ["END", e, ..] = toks.as_slice() {
                    if *e == site.name {
                        stmt.clear();
                        if let Some(done) = cur_site.take() {
                            // odb: a site already seen is skipped, so the first one stands
                            sites.entry(done.name.clone()).or_insert(done);
                        }
                        continue;
                    }
                }
                // the raw words: the line fold above would upper-case a ROWPATTERN site name
                // that starts a continuation line
                for t in line.split_whitespace() {
                    match t.strip_suffix(';') {
                        Some(head) => {
                            if !head.is_empty() {
                                stmt.push(head.to_string());
                            }
                            apply_site_stmt(&stmt, site);
                            stmt.clear();
                        }
                        None => stmt.push(t.to_string()),
                    }
                }
                continue;
            }
            if let Some(n) = &shield {
                if let ["END", e, ..] = toks.as_slice() {
                    if e == n {
                        shield = None;
                    }
                }
                continue;
            }
            // a block HEADER ends no statement: `NONDEFAULTRULE ndr1` alone on its line — not the
            // `NONDEFAULTRULE ndrsp STRING ;` a PROPERTYDEFINITIONS block declares
            let header = !line.trim_end().ends_with(';');
            if header && cur_macro.is_none() && cur.is_none() && cur_via.is_none() && !in_propdefs && !in_units {
                match toks.as_slice() {
                    ["NONDEFAULTRULE", name, ..] => {
                        shield = Some(name.to_string());
                        continue;
                    }
                    ["SITE", name, ..] => {
                        stmt.clear();
                        cur_site = Some(Site { name: name.to_string(), ..Site::default() });
                        continue;
                    }
                    _ => {}
                }
            }

            // ---- via mode: record the layers a VIA joins, shield tech parsing ----
            if let Some((name, ls, record)) = cur_via.as_mut() {
                match toks.as_slice() {
                    ["LAYER", l, ..] if *record => ls.push(l.trim_end_matches(';').to_string()),
                    ["END", n, ..] if n == name => {
                        let (n, ls, record) = cur_via.take().unwrap();
                        if record {
                            vias.insert(n.clone(), ls);
                        }
                        stmt.clear();
                        match via_block.take() {
                            Some(ViaBlock::Via(mut v, _)) => {
                                // odb skips the rectangles of a layer it does not know (ODB-0209)
                                v.shapes.retain(|(l, _)| layers.contains_key(l));
                                if let Some(p) = v.params.as_mut() {
                                    if let Some(o) = via_offset.take() {
                                        p.enclosure = o;
                                    }
                                }
                                if v.params.as_ref().is_some_and(|p| p.rule.is_empty()) {
                                    v.params = None;
                                }
                                via_defs.entry(n).or_insert(*v);
                            }
                            Some(ViaBlock::Rule(mut r)) => {
                                // odb stops the rule at a layer it does not know (ODB-0218)
                                if let Some(k) = r.layers.iter().position(|l| !layers.contains_key(&l.name)) {
                                    r.layers.truncate(k);
                                }
                                via_generate_rules.entry(n).or_insert(r);
                            }
                            _ => {}
                        }
                        via_offset = None;
                        continue;
                    }
                    _ => {}
                }
                if let Some(block) = via_block.as_mut() {
                    for w in line.split_whitespace() {
                        match w.strip_suffix(';') {
                            Some(head) => {
                                if !head.is_empty() {
                                    stmt.push(head.to_string());
                                }
                                apply_via_stmt(&stmt, block, &mut via_offset);
                                stmt.clear();
                            }
                            None => stmt.push(w.to_string()),
                        }
                    }
                }
                continue;
            }
            // ---- property-definition mode: shield tech parsing ----
            // `PROPERTYDEFINITIONS` legally contains `LAYER <property-name> STRING ;`, a line
            // shaped exactly like the start of a tech layer — and sky130's own tech LEF has one.
            // Without the shield the reader opens a layer named after the property; today it
            // survives only because the next real `LAYER` overwrites it before it is inserted,
            // which is luck, not a rule.
            if in_propdefs {
                if let ["END", "PROPERTYDEFINITIONS", ..] = toks.as_slice() {
                    in_propdefs = false;
                }
                continue;
            }
            match toks.as_slice() {
                ["PROPERTYDEFINITIONS", ..] => {
                    in_propdefs = true;
                    continue;
                }
                ["UNITS", ..] => {
                    in_units = true;
                    continue;
                }
                ["MANUFACTURINGGRID", g, ..] if cur_macro.is_none() && cur.is_none() => {
                    manufacturing_grid_um = g.trim_end_matches(';').parse::<f64>().ok();
                    continue;
                }
                // ⛔ A TOP-LEVEL via definition only. Inside a MACRO, `VIA 0.3 0.3 M1M2_PR ;` is a
                // port's or an obstruction's via; read as a definition it opened via mode, which
                // never closed, and every macro after it was lost.
                ["VIA", name, rest @ ..] if cur_macro.is_none() => {
                    cur_via = Some((name.to_string(), Vec::new(), true));
                    let default = rest.iter().any(|w| w.eq_ignore_ascii_case("DEFAULT"));
                    let v = LefVia { name: name.to_string(), default, ..LefVia::default() };
                    via_block = Some(ViaBlock::Via(Box::new(v), None));
                    stmt.clear();
                    continue;
                }
                ["VIARULE", name, rest @ ..] if cur_macro.is_none() => {
                    cur_via = Some((name.to_string(), Vec::new(), false));
                    let has = |k: &str| rest.iter().any(|w| w.eq_ignore_ascii_case(k));
                    via_block = Some(if has("GENERATE") {
                        ViaBlock::Rule(ViaGenerateRule { name: name.to_string(), default: has("DEFAULT"), layers: Vec::new() })
                    } else {
                        ViaBlock::Other
                    });
                    stmt.clear();
                    continue;
                }
                _ => {}
            }

            // ---- units mode: record the conversion factors, shield tech parsing ----
            if in_units {
                match toks.as_slice() {
                    ["END", "UNITS", ..] => in_units = false,
                    ["DATABASE", m, v, ..] if m.eq_ignore_ascii_case("MICRONS") => {
                        database_microns = v.trim_end_matches(';').parse::<f64>().ok();
                    }
                    [q @ ("CAPACITANCE" | "RESISTANCE"), _unit, f, ..] => {
                        if let Ok(v) = f.trim_end_matches(';').parse::<f64>() {
                            if (v - 1.0).abs() > 1e-12 {
                                unapplied_units.push((q.to_string(), v));
                            }
                        }
                    }
                    _ => {}
                }
                continue;
            }

            // ---- macro mode: consume MACRO/PIN/DIRECTION, shield tech parsing ----
            if let Some(m) = cur_macro.as_mut() {
                if let Some((layer, open)) = obs.as_mut() {
                    if open.is_empty() {
                        match toks.as_slice() {
                            ["END", ..] => {
                                obs = None;
                                continue;
                            }
                            // LAYER <name> [EXCEPTPGNET] [SPACING s | DESIGNRULEWIDTH w] ;
                            ["LAYER", name, ..] => {
                                *layer = name.trim_end_matches(';').to_string();
                                continue;
                            }
                            _ => {}
                        }
                    }
                    open.extend(toks.iter().map(|t| t.to_string()));
                    if open.last().is_some_and(|t| t.ends_with(';')) {
                        let words: Vec<String> = std::mem::take(open);
                        if let Some(shape) = obs_shape(&words) {
                            m.obs.push((layer.clone(), shape));
                        }
                    }
                    continue;
                }
                // `PROPERTY name "..." ;` read whole, from the raw text (a string keeps its case)
                if macro_prop.is_none() && toks.first() == Some(&"PROPERTY") {
                    macro_prop = Some(String::new());
                }
                if let Some(p) = macro_prop.as_mut() {
                    p.push_str(line);
                    p.push('\n');
                    if property_closed(p) {
                        let text = macro_prop.take().expect("open: set above");
                        if let Some(("LEF58_CLASS", v)) = property_value(&text) {
                            if cur_pin.is_none() {
                                m.lef58_class.push(v.to_string());
                            }
                        }
                    }
                    continue;
                }
                if let Some(p) = cur_pin.as_mut() {
                    let (layer, open) = &mut port;
                    if !open.is_empty() || matches!(toks.first(), Some(&("RECT" | "POLYGON"))) {
                        open.extend(toks.iter().map(|t| t.to_string()));
                        if open.last().is_some_and(|t| t.ends_with(';')) {
                            if let Some(shape) = obs_shape(&std::mem::take(open)) {
                                p.shapes.push((layer.clone(), shape));
                            }
                        }
                        continue;
                    }
                    if let ["LAYER", name, ..] = toks.as_slice() {
                        *layer = name.trim_end_matches(';').to_string();
                        continue;
                    }
                }
                match toks.as_slice() {
                    ["OBS", ..] if cur_pin.is_none() => {
                        obs = Some((String::new(), Vec::new()));
                    }
                    ["PIN", name, ..] => {
                        cur_pin = Some(MacroPin {
                            name: name.to_string(),
                            direction: PinDir::default(),
                            shapes: Vec::new(),
                        });
                        port = (String::new(), Vec::new());
                    }
                    ["DIRECTION", d, ..] => {
                        if let Some(p) = cur_pin.as_mut() {
                            p.direction =
                                match d.trim_end_matches(';').to_ascii_uppercase().as_str() {
                                    "INPUT" => PinDir::Input,
                                    "OUTPUT" | "OUTPUT_TRISTATE" => PinDir::Output,
                                    "INOUT" => PinDir::Inout,
                                    _ => PinDir::Unknown,
                                };
                        }
                    }
                    ["END", name, ..] => {
                        if cur_pin.as_ref().map(|p| &p.name == name).unwrap_or(false) {
                            let p = cur_pin.take().unwrap();
                            m.pins.insert(p.name.clone(), p);
                        } else if &m.name == name {
                            let mut done = cur_macro.take().unwrap();
                            // odb keeps the first of a duplicate MACRO (ODB-0406, "ignoring")
                            if !macros.contains_key(&done.name) {
                                done.index = macros.len();
                                macros.insert(done.name.clone(), done);
                            }
                        }
                    }
                    // the macro's own CLASS; a PORT's `CLASS` sits inside a PIN
                    ["CLASS", rest @ ..] if cur_pin.is_none() => {
                        let c = rest.join(" ");
                        let c = c.trim_end_matches(';').trim();
                        m.class = Some(c.to_ascii_uppercase());
                    }
                    // `SITE name ;`; a `SITE name x y orient DO ...` pattern is not the macro's site
                    ["SITE", rest @ ..] if cur_pin.is_none() => {
                        let words: Vec<&str> =
                            rest.iter().map(|w| w.trim_end_matches(';')).filter(|w| !w.is_empty()).collect();
                        if let [name] = words.as_slice() {
                            m.site = Some(name.to_string());
                        }
                    }
                    ["SYMMETRY", rest @ ..] if cur_pin.is_none() => {
                        for w in rest.iter().map(|w| w.trim_end_matches(';')) {
                            match w {
                                "X" => m.symmetry_x = true,
                                "Y" => m.symmetry_y = true,
                                "R90" => m.symmetry_r90 = true,
                                _ => {}
                            }
                        }
                    }
                    // SIZE <w> BY <h> ;
                    ["SIZE", w, "BY", h, ..] => {
                        if let (Ok(w), Ok(h)) =
                            (w.parse::<f64>(), h.trim_end_matches(';').parse::<f64>())
                        {
                            m.size_um = (w, h);
                        }
                    }
                    // ORIGIN <x> <y> ;
                    ["ORIGIN", x, y, ..] if cur_pin.is_none() => {
                        if let (Ok(x), Ok(y)) = (x.parse::<f64>(), y.trim_end_matches(';').parse::<f64>()) {
                            m.origin_um = (x, y);
                        }
                    }
                    _ => {} // FOREIGN/PORT/VIA... ignored
                }
                continue;
            }
            if let ["MACRO", name, ..] = toks.as_slice() {
                cur_macro = Some(Macro {
                    name: name.to_string(),
                    pins: BTreeMap::new(),
                    size_um: (0.0, 0.0),
                    ..Macro::default()
                });
                cur_pin = None;
                continue;
            }

            match toks.as_slice() {
                ["LAYER", name, ..] => {
                    stmt.clear();
                    in_quote = false;
                    cur = Some((name.to_string(), Layer::default()));
                }
                // `END <name>` closes a block and carries no `;`. Anything still buffered is
                // an unterminated statement — dropped, not guessed at.
                ["END", name, ..] if cur.as_ref().map(|(n, _)| n == name).unwrap_or(false) => {
                    stmt.clear();
                    in_quote = false;
                    if let Some((n, mut l)) = cur.take() {
                        // odb ignores a LAYER whose name it already has (ODB-0180): the first stands
                        if let std::collections::btree_map::Entry::Vacant(slot) = layers.entry(n.clone()) {
                            l.apply_lef58_pitch();
                            if l.routing {
                                routing_order.push(n.clone());
                            }
                            layer_order.push(n);
                            slot.insert(l);
                        }
                    }
                }
                rest => {
                    if let Some((_, l)) = cur.as_mut() {
                        // ---- STATEMENTS, NOT LINES ----
                        //
                        // A LEF statement ends at `;`, and may span many lines. `SPACINGTABLE`
                        // is one statement whose body carries `WIDTH 0 0.15` / `WIDTH 3 0.28`
                        // rows; read line by line, those look exactly like the layer's own
                        // `WIDTH 0.14 ;`, and last-write-wins once made met1 report a routing
                        // width of 3 um in the middle of a correlation study.
                        //
                        // Matching per line makes every such row a candidate and leaves the
                        // reader guarding each collision by hand — a generated sweep over the
                        // grammar found 422 of 423 keywords able to smuggle a wrong value in
                        // this way. Accumulating to the `;` instead dissolves the whole class:
                        // a nested construct is ONE statement, its first token names it, and
                        // nothing inside it is ever mistaken for an attribute of the layer.
                        //
                        // Quotes are respected, because a `PROPERTY LEF58_x "...;..."` string
                        // legally contains semicolons that do not end anything.
                        feed_layer_stmt(rest, &mut stmt, &mut in_quote, l);
                    }
                }
            }
        }
        // A pure cell LEF has MACROs but no LAYER blocks — that's valid. Only a LEF
        // with neither (a wrong/empty file) is an error.
        if layers.is_empty() && macros.is_empty() {
            return Err(LefError("no LAYER or MACRO blocks found".into()));
        }
        let mut widths = BTreeMap::new();
        let mut thicknesses = BTreeMap::new();
        for (n, l) in &layers {
            if l.width_um != 0.0 {
                widths.insert(n.clone(), l.width_um);
            }
            if l.thickness_um != 0.0 {
                thicknesses.insert(n.clone(), l.thickness_um);
            }
        }
        Ok(Lef {
            layers,
            macros,
            routing_order,
            layer_order,
            widths,
            thicknesses,
            vias,
            unapplied_units,
            manufacturing_grid_um,
            database_microns,
            sites,
            via_defs,
            via_generate_rules,
        })
    }

    pub fn load(path: &str) -> Result<Lef, LefError> {
        let text = std::fs::read_to_string(path).map_err(|e| LefError(format!("{path}: {e}")))?;
        Lef::parse(&text)
    }

    /// Direction of `pin` on cell `cell` from the MACRO section (Unknown if absent).
    pub fn pin_dir(&self, cell: &str, pin: &str) -> PinDir {
        self.macros
            .get(cell)
            .and_then(|m| m.pins.get(pin))
            .map(|p| p.direction)
            .unwrap_or(PinDir::Unknown)
    }

    /// Database units per micron as odb sets them from this LEF: `UNITS DATABASE MICRONS`, at
    /// least 1000 ("historically the database was always stored in nm"), 1000 when absent.
    pub fn dbu_per_micron(&self) -> f64 {
        self.database_microns.map_or(1000.0, |d| d.max(1000.0))
    }

    /// Default routing width for a layer (0.0 if unknown).
    pub fn width(&self, layer: &str) -> f64 {
        self.widths.get(layer).copied().unwrap_or(0.0)
    }

    /// Metal thickness for a layer (0.0 if unknown).
    pub fn thickness(&self, layer: &str) -> f64 {
        self.thicknesses.get(layer).copied().unwrap_or(0.0)
    }
}

#[cfg(test)]
mod tests {

    /// A cell's footprint is read, because power integrity needs where a cell *sits*, not
    /// where DEF happens to anchor it.
    ///
    /// DEF places an instance by its origin — the lower-left corner. The cell draws supply
    /// through a rail-spanning pin, so current enters around the middle. On `dfstp_2`, a
    /// 9.66 um cell, that is a 4.83 um displacement; measured against PDNSim it moved the
    /// along-rail IR drop by ~10% on a block of wide cells.
    /// Reference rule (its LEF lexer): a quoted string is one token, so a line inside it that
    /// begins with `LAYER` (a `LEF58_SPACINGTABLE` row, as gscl45nm's via1 writes) opens nothing
    /// and the layer that holds it is kept.
    #[test]
    fn a_keyword_inside_a_quoted_property_opens_nothing() {
        let l = Lef::parse(
            "\
LAYER metal1\n  TYPE ROUTING ;\n  WIDTH 0.065 ;\nEND metal1\n\
LAYER via1\n  TYPE CUT ;\n  PROPERTY LEF58_SPACINGTABLE\n  \"SPACINGTABLE DEFAULT 0.12\n    LAYER metal1 NOSTACK\n    VIA x ;\n  \" ;\nEND via1\n\
LAYER metal2\n  TYPE ROUTING ;\n  WIDTH 0.07 ;\nEND metal2\n",
        )
        .unwrap();
        assert!(l.layers.contains_key("via1"), "{:?}", l.layers.keys().collect::<Vec<_>>());
        assert_eq!(l.routing_order, vec!["metal1", "metal2"]);
        assert_eq!(l.width("metal1"), 0.065);
        assert!(l.vias.is_empty());
    }

    #[test]
    fn a_macro_keeps_its_size() {
        let l = Lef::parse(
            "\
MACRO sky130_fd_sc_hd__dfstp_2
  CLASS CORE ;
  ORIGIN 0.000000 0.000000 ;
  SIZE 9.660000 BY 2.720000 ;
  SITE unithd ;
  PIN VPWR
    DIRECTION INOUT ;
    USE POWER ;
  END VPWR
END sky130_fd_sc_hd__dfstp_2
",
        )
        .unwrap();
        let m = &l.macros["sky130_fd_sc_hd__dfstp_2"];
        assert_eq!(m.size_um, (9.66, 2.72));
        assert!(m.pins.contains_key("VPWR"), "pins still read alongside SIZE");
    }

    /// A macro with no SIZE reads as zero rather than failing — a consumer must be able to
    /// tell "not stated" from a real footprint and fall back, not silently place a cell at
    /// the origin of nothing.
    #[test]
    fn a_macro_without_size_reads_as_zero() {
        let l = Lef::parse(
            "\
MACRO nosize
  PIN A
    DIRECTION INPUT ;
  END A
END nosize
",
        )
        .unwrap();
        assert_eq!(l.macros["nosize"].size_um, (0.0, 0.0));
    }
    use super::*;

    #[test]
    fn parses_extraction_and_pdn_fields_from_one_lef() {
        let text = "\
LAYER met1
  TYPE ROUTING ;
  WIDTH 0.14 ;
  THICKNESS 0.36 ;
  RESISTANCE RPERSQ 0.125 ;
  DCCURRENTDENSITY AVERAGE 1.5 ;
  ACCURRENTDENSITY RMS 2.0 ;
  ACCURRENTDENSITY PEAK 4.0 ;
END met1
";
        let lef = Lef::parse(text).unwrap();
        let l = lef.layers.get("met1").expect("met1");
        assert_eq!(l.width_um, 0.14);
        assert_eq!(l.thickness_um, 0.36);
        assert_eq!(l.rpersq, 0.125);
        assert_eq!(l.dc_jmax, 1.5);
        assert_eq!(l.ac_rms, 2.0);
        assert_eq!(l.ac_peak, 4.0);
        // projections kept in sync
        assert_eq!(lef.width("met1"), 0.14);
        assert_eq!(lef.thickness("met1"), 0.36);
        assert_eq!(lef.widths.get("met1"), Some(&0.14));
    }

    #[test]
    fn empty_errors() {
        assert!(Lef::parse("# no layers here\n").is_err());
    }

    #[test]
    fn a_spacing_table_does_not_overwrite_the_routing_width() {
        // Verbatim shape from `sky130_fd_sc_hd__nom.tlef`. The SPACINGTABLE rows are
        // (width, spacing) pairs, not width declarations; taking the last WIDTH seen made
        // met1 3 um wide, which silently multiplied every coupling capacitance on the block.
        let lef = "\
LAYER met1
  TYPE ROUTING ;
  WIDTH 0.14 ;
  SPACING 0.14 ;
  SPACINGTABLE
    PARALLELRUNLENGTH 0
    WIDTH 0 0.14
    WIDTH 3 0.28 ;
  THICKNESS 0.35 ;
END met1
";
        let l = Lef::parse(lef).unwrap();
        assert_eq!(
            l.widths["met1"], 0.14,
            "the declared routing width, not a table row"
        );
        assert!((l.thicknesses["met1"] - 0.35).abs() < 1e-9);
    }

    #[test]
    fn a_via_block_records_what_it_joins_and_does_not_leak_into_the_layers() {
        // Verbatim from a sky130 tech LEF. The `LAYER via ;` / `LAYER met1 ;` lines inside a
        // VIA block are not tech-layer declarations, and a reader that treats them as such
        // parses a via's geometry into a layer record.
        let lef = "\
LAYER met1
  TYPE ROUTING ;
  WIDTH 0.14 ;
END met1
VIA M1M2_PR DEFAULT
  LAYER via ;
  RECT -0.075 -0.075 0.075 0.075 ;
  LAYER met1 ;
  RECT -0.16 -0.13 0.16 0.13 ;
  LAYER met2 ;
  RECT -0.13 -0.16 0.13 0.16 ;
END M1M2_PR
VIARULE via1_rule GENERATE
  LAYER met1 ;
  LAYER met2 ;
END via1_rule
LAYER met2
  TYPE ROUTING ;
  WIDTH 0.14 ;
END met2
";
        let l = Lef::parse(lef).unwrap();
        assert_eq!(
            l.vias.get("M1M2_PR").map(|v| v.as_slice()),
            Some(["via", "met1", "met2"].map(String::from).as_slice()),
            "the layers the via joins, cut included"
        );
        assert!(
            !l.vias.contains_key("via1_rule"),
            "VIARULE is generated geometry, not a placeable via"
        );
        // and the real layers came through untouched, on both sides of the via blocks
        assert_eq!(l.routing_order, vec!["met1", "met2"]);
        assert!((l.widths["met1"] - 0.14).abs() < 1e-9);
        assert!(
            !l.layers.contains_key("via"),
            "a via cut is not a tech layer here"
        );
    }

    #[test]
    fn parses_macro_pins_with_direction() {
        // cell LEF: MACRO/PIN with DIRECTION, incl. a PORT `LAYER` that must NOT be
        // mistaken for a tech layer.
        let text = "\
MACRO INV_X1
  SIZE 1.2 BY 2.0 ;
  PIN A
    DIRECTION INPUT ;
    PORT
      LAYER met1 ;
      RECT 0.1 0.1 0.2 0.3 ;
    END
  END A
  PIN Y
    DIRECTION OUTPUT ;
    PORT
      LAYER met1 ;
    END
  END Y
END INV_X1
MACRO DFF_X1
  PIN CK
    DIRECTION INPUT ;
  END CK
  PIN Q
    DIRECTION OUTPUT ;
  END Q
END DFF_X1
";
        let lef = Lef::parse(text).unwrap();
        assert_eq!(lef.layers.len(), 0); // PORT `LAYER met1` did NOT leak into layers
        assert_eq!(lef.macros.len(), 2);
        assert_eq!(lef.pin_dir("INV_X1", "A"), PinDir::Input);
        assert_eq!(lef.pin_dir("INV_X1", "Y"), PinDir::Output);
        assert_eq!(lef.pin_dir("DFF_X1", "Q"), PinDir::Output);
        assert_eq!(lef.pin_dir("INV_X1", "ZZ"), PinDir::Unknown);
    }
}

/// Blocks and keywords as the reference's LEF reader takes them.
#[cfg(test)]
mod reference_rule_tests {
    use super::*;

    const TECH: &str = "VERSION 5.8 ;\nUNITS\n  DATABASE MICRONS 1000 ;\nEND UNITS\n\
        LAYER met1\n  TYPE ROUTING ;\n  WIDTH 0.14 ;\n  RESISTANCE RPERSQ 0.125 ;\nEND met1\n\
        LAYER via1\n  TYPE CUT ;\nEND via1\n\
        LAYER met2\n  TYPE ROUTING ;\n  WIDTH 0.14 ;\nEND met2\n\
        VIA M1M2_PR DEFAULT\n  LAYER met1 ;\n  RECT -0.1 -0.1 0.1 0.1 ;\n  LAYER via1 ;\n  RECT -0.05 -0.05 0.05 0.05 ;\n  LAYER met2 ;\n  RECT -0.1 -0.1 0.1 0.1 ;\nEND M1M2_PR\n";

    /// A VIA inside a MACRO is geometry, not a definition: the macros after it are kept.
    #[test]
    fn a_via_inside_a_macro_does_not_swallow_the_file() {
        let cells = "MACRO A\n  SIZE 1 BY 2 ;\n  PIN Y\n    DIRECTION OUTPUT ;\n    PORT\n      VIA 0.3 0.3 M1M2_PR ;\n    END\n  END Y\nEND A\n\
                     MACRO B\n  SIZE 3 BY 2 ;\nEND B\n";
        let l = Lef::parse(&format!("{TECH}{cells}")).unwrap();
        assert!(l.macros.contains_key("A") && l.macros.contains_key("B"));
        assert_eq!(l.macros["B"].size_um, (3.0, 2.0));
    }

    /// Keywords without case (IHP writes `Via`); a name keeps its case.
    #[test]
    fn keywords_match_without_case() {
        let mixed = TECH.replace("VIA M1M2_PR DEFAULT", "Via M1M2_PR DEFAULT").replace("  TYPE ROUTING ;\n  WIDTH 0.14 ;\n  RESISTANCE", "  type routing ;\n  width 0.14 ;\n  resistance");
        let l = Lef::parse(&format!("{mixed}macro Lower\n  size 2 by 4 ;\n  pin A\n    direction input ;\n  end A\nend Lower\n")).unwrap();
        assert!(l.vias.contains_key("M1M2_PR"));
        assert_eq!(l.widths.get("met1"), Some(&0.14));
        assert_eq!(l.macros["Lower"].size_um, (2.0, 4.0));
        assert!(l.macros["Lower"].pins.contains_key("A"));
    }

    /// A NONDEFAULTRULE's LAYER is the rule's, not the tech layer.
    #[test]
    fn a_nondefault_rule_does_not_replace_the_layer() {
        let ndr = "NONDEFAULTRULE wide\n  LAYER met1\n    WIDTH 0.28 ;\n  END met1\nEND wide\n";
        let l = Lef::parse(&format!("{TECH}{ndr}")).unwrap();
        assert_eq!(l.widths.get("met1"), Some(&0.14));
        assert!(l.routing_order.contains(&"met1".to_string()));
    }

    /// Same-mask rules come from the layer's quoted LEF58 strings, which may span lines and hold
    /// several statements; the rest of the layer reads as before.
    #[test]
    fn same_mask_rules_are_read_from_the_layer_properties() {
        let lef = "LAYER M1\n  TYPE ROUTING ;\n  MASK 2 ;\n  WIDTH 0.05 ;\n\
                   \x20 PROPERTY LEF58_SPACING \"\n    SPACING 0.12 SAMEMASK ;\n    SPACING 0.07 ENDOFLINE 0.06 WITHIN 0.02 SAMEMASK ;\n  \" ;\n\
                   \x20 PROPERTY LEF58_SPACINGTABLE \"SPACINGTABLE TWOWIDTHS SAMEMASK WIDTH 0 0.13 0.15 WIDTH 0.08 PRL 0.2 0.15 0.17 ;\" ;\n\
                   \x20 SPACING 0.05 ;\nEND M1\n";
        let l = Lef::parse(lef).unwrap();
        let m1 = &l.layers["M1"];
        assert_eq!(m1.width_um, 0.05);
        assert_eq!(m1.same_mask.spacing, vec![0.12]);
        assert_eq!(m1.same_mask.two_widths.len(), 1);
        assert_eq!(m1.same_mask.min_spacing(), Some(0.13));
        assert!(m1.same_mask.unread.is_empty());
    }

    const GRID_LEF: &str = "UNITS\n  DATABASE MICRONS 2000 ;\nEND UNITS\nMANUFACTURINGGRID 0.005 ;\n\
        SITE unithd\n  SYMMETRY Y ;\n  CLASS CORE ;\n  SIZE 0.46 BY 2.72 ;\nEND unithd\n\
        SITE unithd\n  CLASS PAD ;\n  SIZE 9 BY 9 ;\nEND unithd\n\
        SITE pat\n  CLASS core ;\n  SIZE 0.46 by 5.44 ;\n  ROWPATTERN unithd N\n    unithd FS ;\nEND pat\n\
        LAYER met1\n  TYPE ROUTING ;\n  DIRECTION HORIZONTAL ;\n  PITCH 0.34 ;\n  OFFSET 0.17 ;\n\
          WIDTH 0.14 ;\n  SPACING 0.14 ;\n  SPACING 0.28 RANGE 3 100 ;\nEND met1\n\
        LAYER met2\n  TYPE ROUTING ;\n  DIRECTION VERTICAL ;\n  PITCH 0.46 0.48 ;\n  OFFSET 0.23 0.24 ;\n\
          WIDTH 0.14 ;\n  MINWIDTH 0.12 ;\n\
          SPACINGTABLE\n    PARALLELRUNLENGTH 0 1\n    WIDTH 0 0.15 0.15\n    WIDTH 3 0.15 0.28 ;\n\
          SPACING 0.2 ;\nEND met2\n\
        LAYER via\n  TYPE CUT ;\n  WIDTH 0.15 ;\nEND via\n";

    /// Rules (odb `lefinReader::layer`): a one-value PITCH or OFFSET sets both x and y (`setPitch`,
    /// `setOffset`); two values set x and y; DIRECTION is the preferred direction.
    #[test]
    fn pitch_offset_and_direction_per_layer() {
        let l = Lef::parse(GRID_LEF).unwrap();
        let m1 = &l.layers["met1"];
        assert_eq!(m1.direction, Some(Direction::Horizontal));
        assert_eq!((m1.pitch_um, m1.offset_um), (Some((0.34, 0.34)), Some((0.17, 0.17))));
        let m2 = &l.layers["met2"];
        assert_eq!(m2.direction, Some(Direction::Vertical));
        assert_eq!((m2.pitch_um, m2.offset_um), (Some((0.46, 0.48)), Some((0.23, 0.24))));
        assert_eq!(l.layers["via"].pitch_um, None);
    }

    /// Rules (odb `lefinReader::layer`, `lefTechLayerPitchRuleParser`): LEF58_PITCH is applied
    /// after PITCH wherever it is written, one value setting both x and y; FIRSTLASTPITCH is kept;
    /// a later property without FIRSTLASTPITCH keeps the earlier one; a string that does not parse
    /// sets the pitch to 0 and clears FIRSTLASTPITCH. Seen on asap7 M2.
    #[test]
    fn lef58_pitch_overrides_pitch() {
        let layer = |props: &str| {
            let text = format!("{props}LAYER M2\n  TYPE ROUTING ;\n  PITCH 0.045 0.036 ;\nEND M2\n");
            Lef::parse(&text).unwrap().layers["M2"].clone()
        };
        let one = "PROPERTY LEF58_PITCH \"\n PITCH 0.036 FIRSTLASTPITCH 0.045 ;\n \" ;\n";
        let with = |props: &str| {
            let text = format!("LAYER M2\n  TYPE ROUTING ;\n{props}  PITCH 0.045 0.036 ;\nEND M2\n");
            Lef::parse(&text).unwrap().layers["M2"].clone()
        };
        let m2 = with(one);
        assert_eq!((m2.pitch_um, m2.first_last_pitch_um), (Some((0.036, 0.036)), Some(0.045)));
        let two = format!("{one}PROPERTY LEF58_PITCH \"PITCH 0.05 0.06 ;\" ;\n");
        let m2 = with(&two);
        assert_eq!((m2.pitch_um, m2.first_last_pitch_um), (Some((0.05, 0.06)), Some(0.045)));
        let bad = format!("{one}PROPERTY LEF58_PITCH \"PITCH 0.05 EXTRA ;\" ;\n");
        let m2 = with(&bad);
        assert_eq!((m2.pitch_um, m2.first_last_pitch_um), (Some((0.0, 0.0)), None));
        assert_eq!(layer("").pitch_um, Some((0.045, 0.036)), "no property: PITCH stands");
    }

    const VIA_LEF: &str = "LAYER met1\n  TYPE ROUTING ;\nEND met1\nLAYER via\n  TYPE CUT ;\nEND via\n\
        LAYER met2\n  TYPE ROUTING ;\nEND met2\n\
        VIA M1M2_PR DEFAULT\n  RESISTANCE 4.5 ;\n  LAYER met1 ;\n    RECT 0.16 0.13 -0.16 -0.13 ;\n\
          LAYER via ;\n    RECT MASK 2 -0.075 -0.075 0.075 0.075 ;\n  LAYER nosuch ;\n    RECT 0 0 1 1 ;\n\
          LAYER met2 ;\n    RECT -0.15 -0.13\n      0.15 0.13 ;\nEND M1M2_PR\n\
        VIA M1M2_PR\n  LAYER met1 ;\n    RECT 0 0 9 9 ;\nEND M1M2_PR\n\
        VIA gen1\n  VIARULE M1M2GEN ;\n  CUTSIZE 0.15 0.15 ;\n  LAYERS met1 via met2 ;\n  CUTSPACING 0.17 0.17 ;\n\
          ENCLOSURE 0.085 0.055 0.055 0.085 ;\n  ROWCOL 2 3 ;\n  OFFSET 0.01 0.02 0.03 0.04 ;\nEND gen1\n\
        VIARULE M1M2GEN GENERATE DEFAULT\n  LAYER met1 ;\n    ENCLOSURE 0.085 0.055 ;\n    WIDTH 0.14 TO 5 ;\n\
          LAYER via ;\n    RECT -0.075 -0.075 0.075 0.075 ;\n    SPACING 0.32 BY 0.32 ;\n    RESISTANCE 4.5 ;\n\
          LAYER met2 ;\n    ENCLOSURE 0.055 0.085 ;\nEND M1M2GEN\n\
        VIARULE M1M2GEN GENERATE\n  LAYER met1 ;\n    ENCLOSURE 9 9 ;\nEND M1M2GEN\n\
        VIARULE BAD GENERATE\n  LAYER met1 ;\n    ENCLOSURE 1 1 ;\n  LAYER nosuch ;\n  LAYER met2 ;\nEND BAD\n\
        VIARULE LIST\n  LAYER met1 ;\n  VIA M1M2_PR ;\nEND LIST\n\
        MACRO tap\n  CLASS CORE WELLTAP ;\n  SIZE 0.46 BY 2.72 ;\n  PIN VPB\n    DIRECTION INOUT ;\n    PORT\n      CLASS CORE ;\n\
              LAYER met1 ;\n    END\n  END VPB\nEND tap\n\
        MACRO inv\n  SIZE 1 BY 2.72 ;\nEND inv\n";

    /// Rules (odb `lefinReader::via`): a VIA keeps DEFAULT, RESISTANCE and its RECTs per layer in file
    /// order (min before max, a RECT's MASK number not a coordinate, a statement may span lines); a
    /// layer odb does not know is skipped (ODB-0209); a second VIA of the same name is ignored. A
    /// generated-style via keeps its rule, cut size, layers, cut spacing and rows/columns, and an
    /// OFFSET is written over its enclosures. The older layers-only `vias` view is unchanged.
    #[test]
    fn vias_are_read_as_the_reference_reads_them() {
        let l = Lef::parse(VIA_LEF).unwrap();
        let v = &l.via_defs["M1M2_PR"];
        assert!(v.default);
        assert_eq!(v.resistance, Some(4.5));
        let names: Vec<&str> = v.shapes.iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(names, ["met1", "via", "met2"]);
        assert_eq!(v.shapes[0].1, [[-0.16, -0.13, 0.16, 0.13]]);
        assert_eq!(v.shapes[1].1, [[-0.075, -0.075, 0.075, 0.075]]);
        assert_eq!(v.shapes[2].1, [[-0.15, -0.13, 0.15, 0.13]]);
        assert!(v.params.is_none());
        let g = l.via_defs["gen1"].params.clone().unwrap();
        assert_eq!((g.rule.as_str(), g.cut_size, g.cut_spacing), ("M1M2GEN", (0.15, 0.15), (0.17, 0.17)));
        assert_eq!(g.layers, ("met1".to_string(), "via".to_string(), "met2".to_string()));
        assert_eq!((g.rowcol, g.enclosure), (Some((2, 3)), [0.01, 0.02, 0.03, 0.04]));
        assert_eq!(l.vias["M1M2_PR"], ["met1"], "the older view keeps the last, as before");
    }

    /// Rules (odb `lefinReader::viaGenerateRule`): per layer ENCLOSURE, WIDTH min TO max, RECT,
    /// SPACING x BY y, RESISTANCE; DEFAULT kept; a duplicate rule is ignored; a layer odb does not
    /// know stops the rule there (ODB-0218); a VIARULE without GENERATE is not a generate rule.
    #[test]
    fn via_generate_rules_are_read_as_the_reference_reads_them() {
        let l = Lef::parse(VIA_LEF).unwrap();
        let r = &l.via_generate_rules["M1M2GEN"];
        assert!(r.default);
        assert_eq!(r.layers.len(), 3);
        assert_eq!((r.layers[0].enclosure, r.layers[0].width), (Some((0.085, 0.055)), Some((0.14, 5.0))));
        assert_eq!(r.layers[1].rect, Some([-0.075, -0.075, 0.075, 0.075]));
        assert_eq!((r.layers[1].spacing, r.layers[1].resistance), (Some((0.32, 0.32)), Some(4.5)));
        assert_eq!(r.layers[2].enclosure, Some((0.055, 0.085)));
        let names: Vec<&str> = l.via_generate_rules["BAD"].layers.iter().map(|x| x.name.as_str()).collect();
        assert_eq!(names, ["met1"]);
        assert!(!l.via_generate_rules.contains_key("LIST"));
    }

    /// Rules (odb `lefinReader::macro`): a macro keeps its `SITE` (a site pattern is not it) and
    /// each flip `SYMMETRY` allows; a macro without them has none.
    /// Rules (odb lefin, MACRO OBS): each RECT / POLYGON goes on the layer last named in the
    /// block, in LEF order; `MASK n` before the coordinates is skipped; a POLYGON may span
    /// lines; a PIN PORT's LAYER/RECT is not an obstruction.
    #[test]
    fn macro_obstructions() {
        let lef = Lef::parse(
            "MACRO m\n  CLASS BLOCK ;\n  SIZE 20 BY 14 ;\n  PIN a\n    PORT\n      LAYER metal1 ;\n        RECT 0 0 1 1 ;\n    END\n  END a\n\
             OBS\n    LAYER OVERLAP ;\n      POLYGON 0 0 10 0 10 7\n        20 7 20 14 0 14 ;\n    LAYER metal1 SPACING 0.1 ;\n      RECT MASK 2 1 2 3 4 ;\n      RECT 5 6 7 8 ;\n  END\nEND m\n",
        )
        .unwrap();
        let obs = &lef.macros["m"].obs;
        assert_eq!(
            obs,
            &[
                ("OVERLAP".to_string(), ObsShape::Polygon(vec![(0.0, 0.0), (10.0, 0.0), (10.0, 7.0), (20.0, 7.0), (20.0, 14.0), (0.0, 14.0)])),
                ("metal1".to_string(), ObsShape::Rect([1.0, 2.0, 3.0, 4.0])),
                ("metal1".to_string(), ObsShape::Rect([5.0, 6.0, 7.0, 8.0])),
            ]
        );
        assert!(lef.macros["m"].pins.contains_key("a"), "the macro still closes its pins");
    }

    /// Rules (LEF MACRO PIN): each PORT shape is kept on the layer last named in the pin; `MASK n`
    /// is skipped; a POLYGON may span lines; an antenna line that names a layer is not a layer.
    #[test]
    fn macro_pin_shapes() {
        let lef = Lef::parse(
            "MACRO m\n  ORIGIN 1 2 ;\n  SIZE 4 BY 10 ;\n  PIN a\n    DIRECTION INPUT ;\n    ANTENNAGATEAREA 0.1 LAYER metal2 ;\n    PORT\n      LAYER metal1 ;\n        RECT MASK 2 0 0 1 1 ;\n\
             POLYGON 0 0 2 0\n 2 2 0 2 ;\n      LAYER via1 ;\n        RECT 0 0 0.5 0.5 ;\n    END\n  END a\n  PIN b\n    PORT\n      LAYER metal3 ;\n        RECT 1 1 2 2 ;\n    END\n  END b\nEND m\n",
        )
        .unwrap();
        let m = &lef.macros["m"];
        assert_eq!(
            m.pins["a"].shapes,
            [
                ("metal1".to_string(), ObsShape::Rect([0.0, 0.0, 1.0, 1.0])),
                ("metal1".to_string(), ObsShape::Polygon(vec![(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)])),
                ("via1".to_string(), ObsShape::Rect([0.0, 0.0, 0.5, 0.5])),
            ]
        );
        assert_eq!(m.pins["b"].shapes, [("metal3".to_string(), ObsShape::Rect([1.0, 1.0, 2.0, 2.0]))]);
        assert_eq!(m.origin_um, (1.0, 2.0));
    }

    /// Rules (DEF COMPONENTS): the placement point is the lower-left corner of the cell after it
    /// is turned, for all eight orientations; ORIGIN is added to a shape first.
    #[test]
    fn a_shape_is_placed_with_its_cell() {
        let m = Macro { size_um: (4.0, 10.0), origin_um: (0.5, 0.0), ..Macro::default() };
        // the box is (1,1)-(2,3) from the cell's lower-left corner
        let at = |o: &str| m.placed([0.5, 1.0, 1.5, 3.0], (100.0, 200.0), o);
        assert_eq!(at("N"), [101.0, 201.0, 102.0, 203.0]);
        assert_eq!(at("S"), [102.0, 207.0, 103.0, 209.0]);
        assert_eq!(at("FN"), [102.0, 201.0, 103.0, 203.0]);
        assert_eq!(at("FS"), [101.0, 207.0, 102.0, 209.0]);
        assert_eq!(at("W"), [107.0, 201.0, 109.0, 202.0]);
        assert_eq!(at("E"), [101.0, 202.0, 103.0, 203.0]);
        assert_eq!(at("FW"), [101.0, 201.0, 103.0, 202.0]);
        assert_eq!(at("FE"), [107.0, 202.0, 109.0, 203.0]);
    }

    #[test]
    fn macro_site_and_symmetry() {
        let l = Lef::parse("MACRO a\n  CLASS CORE ;\n  SITE unithd ;\n  SYMMETRY X Y ;\n  SIZE 1 BY 2 ;\nEND a\n\
            MACRO b\n  SYMMETRY R90 ;\n  SITE core 0 0 N DO 2 BY 1 STEP 1 0 ;\nEND b\nMACRO c\n  SIZE 1 BY 1 ;\nEND c\n").unwrap();
        let (a, b, c) = (&l.macros["a"], &l.macros["b"], &l.macros["c"]);
        assert_eq!((a.site.as_deref(), a.symmetry_x, a.symmetry_y, a.symmetry_r90), (Some("unithd"), true, true, false));
        assert_eq!((b.site.as_deref(), b.symmetry_x, b.symmetry_y, b.symmetry_r90), (None, false, false, true));
        assert_eq!((c.site.as_deref(), c.symmetry_x || c.symmetry_y || c.symmetry_r90), (None, false));
    }

    /// Rule: a macro keeps its own CLASS; a PORT's CLASS inside a PIN is not the macro's.
    #[test]
    fn macro_class_is_the_macros_own() {
        let l = Lef::parse(VIA_LEF).unwrap();
        assert_eq!(l.macros["tap"].class.as_deref(), Some("CORE WELLTAP"));
        assert_eq!(l.macros["inv"].class, None);
        assert_eq!(l.macros["tap"].size_um, (0.46, 2.72));
    }

    /// Rule (odb `dbTechLayer::setLef58Type`): a routing layer whose LEF58_TYPE is MIMCAP or
    /// STACKEDMIMCAP has no routing level; any other LEF58_TYPE, or none, leaves it routing.
    #[test]
    fn a_mimcap_routing_layer_has_no_routing_level() {
        let lay = |prop: &str| {
            let text = format!("LAYER T\n  TYPE ROUTING ;\n  PITCH 9.6 ;\n{prop}END T\n");
            Lef::parse(&text).unwrap().layers["T"].clone()
        };
        let mim = lay("  PROPERTY LEF58_TYPE \"\n    TYPE MIMCAP ; \" ;\n");
        assert_eq!(mim.lef58_type.as_deref(), Some("MIMCAP"));
        assert!(mim.routing && !mim.has_routing_level());
        assert!(!lay("  PROPERTY LEF58_TYPE \"TYPE STACKEDMIMCAP ;\" ;\n").has_routing_level());
        assert!(lay("  PROPERTY LEF58_TYPE \"TYPE PADMETAL ;\" ;\n").has_routing_level());
        assert!(lay("").has_routing_level());
        let cut = Lef::parse("LAYER V\n  TYPE CUT ;\nEND V\n").unwrap();
        assert!(!cut.layers["V"].has_routing_level(), "a cut layer has none");
    }

    /// Rule: every layer keeps its TYPE, and the stack keeps declaration order, wells and cuts
    /// included (odb lists tech layers in that order).
    #[test]
    fn the_whole_stack_keeps_type_and_order() {
        let l = Lef::parse("LAYER nwell\n  TYPE MASTERSLICE ;\nEND nwell\nLAYER met1\n  TYPE ROUTING ;\nEND met1\n\
            LAYER via\n  TYPE CUT ;\nEND via\nLAYER met2\n  TYPE ROUTING ;\nEND met2\n").unwrap();
        assert_eq!(l.layer_order, ["nwell", "met1", "via", "met2"]);
        assert_eq!(l.routing_order, ["met1", "met2"]);
        assert_eq!(l.layers["nwell"].layer_type.as_deref(), Some("MASTERSLICE"));
        assert_eq!(l.layers["via"].layer_type.as_deref(), Some("CUT"));
        assert!(!l.layers["via"].routing && l.layers["met1"].routing);
        // odb ignores a repeated LAYER (ODB-0180): the first definition stands, listed once
        let d = Lef::parse("LAYER m\n  TYPE ROUTING ;\n  WIDTH 1 ;\nEND m\nLAYER m\n  TYPE ROUTING ;\n  WIDTH 2 ;\nEND m\n").unwrap();
        assert_eq!((d.layer_order.len(), d.routing_order.len(), d.layers["m"].width_um), (1, 1, 1.0));
    }

    /// Rule (odb `lefinReader::layer`): `MASK n` on a layer is its mask count (`setNumMasks`).
    #[test]
    fn a_layer_keeps_its_mask_count() {
        let l = Lef::parse("LAYER M1\n  TYPE ROUTING ;\n  MASK 2 ;\nEND M1\nLAYER M2\n  TYPE ROUTING ;\nEND M2\n").unwrap();
        assert_eq!((l.layers["M1"].num_masks, l.layers["M2"].num_masks), (Some(2), None));
    }

    /// Rules (odb `lefinReader::layer`): the layer spacing comes from a SPACING that has none of the
    /// qualified forms (RANGE etc.), and the spacing tables are applied after every SPACING, so a
    /// PARALLELRUNLENGTH table's width-0 length-0 entry wins even when a SPACING is written later.
    #[test]
    fn spacing_follows_the_reference_precedence() {
        let l = Lef::parse(GRID_LEF).unwrap();
        assert_eq!(l.layers["met1"].spacing_um(), Some(0.14), "RANGE spacing does not set it");
        let m2 = &l.layers["met2"];
        assert_eq!((m2.spacing_plain_um, m2.spacing_table_um), (Some(0.2), Some(0.15)));
        assert_eq!(m2.spacing_um(), Some(0.15), "the table is applied last");
    }

    /// Rule (odb `lefinReader::layer`): MINWIDTH when given, else a routing layer's WIDTH; a cut
    /// layer without MINWIDTH has none.
    #[test]
    fn min_width_falls_back_to_width_on_routing_layers() {
        let l = Lef::parse(GRID_LEF).unwrap();
        assert_eq!(l.layers["met1"].min_width_um(), Some(0.14));
        assert_eq!(l.layers["met2"].min_width_um(), Some(0.12));
        assert_eq!(l.layers["via"].min_width_um(), None);
    }

    /// Rule (odb `lefiLayer::setArea`, `lefinReader::layer`): a layer's `AREA` is one value, the
    /// last statement's; a qualified statement that contains AREA (`MINENCLOSEDAREA`, a spacing's
    /// `AREA` field) is not it.
    #[test]
    fn min_area_is_the_last_area_statement() {
        let t = "LAYER m1\n  TYPE ROUTING ;\n  AREA 0.083 ;\n  MINENCLOSEDAREA 0.2 ;\n  AREA 0.0675 ;\nEND m1\n\
                 LAYER m2\n  TYPE ROUTING ;\n  SPACING 0.1 AREA 0.3 ;\nEND m2\n";
        let l = Lef::parse(t).unwrap();
        assert_eq!(l.layers["m1"].area_um2, Some(0.0675));
        assert_eq!(l.layers["m2"].area_um2, None);
    }

    /// Rules: MANUFACTURINGGRID and UNITS DATABASE MICRONS are read; odb's database units are the
    /// LEF's, at least 1000 (`lefinReader::units`), and 1000 when the LEF states none.
    #[test]
    fn manufacturing_grid_and_database_units() {
        let l = Lef::parse(GRID_LEF).unwrap();
        assert_eq!((l.manufacturing_grid_um, l.database_microns), (Some(0.005), Some(2000.0)));
        assert_eq!(l.dbu_per_micron(), 2000.0);
        let small = Lef::parse(&GRID_LEF.replace("MICRONS 2000", "MICRONS 100")).unwrap();
        assert_eq!(small.dbu_per_micron(), 1000.0);
        let none = Lef::parse("LAYER m\n  TYPE ROUTING ;\nEND m\n").unwrap();
        assert_eq!((none.manufacturing_grid_um, none.dbu_per_micron()), (None, 1000.0));
    }

    /// Rules (odb `lefinReader::site`): a site keeps SIZE, CLASS, SYMMETRY and ROWPATTERN (which
    /// may span lines); a second site of the same name is skipped, so the first stands; a SITE
    /// reference inside a MACRO is not a site; the site block does not leak into the layers.
    #[test]
    fn sites_are_read_and_the_first_of_a_name_stands() {
        let text = format!("{GRID_LEF}MACRO inv\n  CLASS CORE ;\n  SITE other ;\n  SIZE 1 BY 2.72 ;\nEND inv\n");
        let l = Lef::parse(&text).unwrap();
        let names: Vec<&str> = l.sites.keys().map(String::as_str).collect();
        assert_eq!(names, ["pat", "unithd"]);
        let u = &l.sites["unithd"];
        assert_eq!((u.class, u.size_um), (Some(SiteClass::Core), Some((0.46, 2.72))));
        assert_eq!((u.symmetry_x, u.symmetry_y, u.symmetry_r90), (false, true, false));
        let p = &l.sites["pat"];
        assert_eq!((p.class, p.size_um), (Some(SiteClass::Core), Some((0.46, 5.44))));
        let want = [("unithd", "N"), ("unithd", "FS")].map(|(a, b)| (a.to_string(), b.to_string()));
        assert_eq!(p.row_pattern, want);
        assert_eq!(l.routing_order, ["met1", "met2"]);
        assert_eq!(l.macros["inv"].size_um, (1.0, 2.72));
    }
}

#[cfg(test)]
mod lef58_class_tests {
    use super::*;

    /// Rules (odb `lefMacroClassTypeParser`, `lefinReader::macro`): each keyword sets the type as
    /// it matches, so the last matched wins and a string that fails later keeps what it set;
    /// keywords are case-sensitive literal prefixes with no word boundary; `;` must end it.
    #[test]
    fn lef58_class_strings_as_odb_reads_them() {
        let t = |v: &str| lef58_class_type(v);
        assert_eq!(t("CLASS ENDCAP LEFTEDGE ;"), (Some("ENDCAP LEFTEDGE".into()), true));
        assert_eq!(t("\n  CLASS ENDCAP RIGHTBOTTOMEDGE ;\n"), (Some("ENDCAP RIGHTBOTTOMEDGE".into()), true));
        assert_eq!(t("CLASS ENDCAP RIGHTTOPCORNER;"), (Some("ENDCAP RIGHTTOPCORNER".into()), true));
        assert_eq!(t("CLASS ENDCAP BOTTOMRIGHT ;"), (Some("ENDCAP BOTTOMRIGHT".into()), true));
        assert_eq!(t("CLASS CORE SPACER WELLTAP ;"), (Some("CORE WELLTAP".into()), true), "last matched wins");
        assert_eq!(t("CLASS CORE WELLTAP SPACER ;"), (Some("CORE WELLTAP".into()), false), "optional words in order");
        assert_eq!(t("CLASS ENDCAP PREX ;"), (Some("ENDCAP PRE".into()), false), "a prefix, no word boundary");
        assert_eq!(t("CLASS ENDCAP ;"), (None, false));
        assert_eq!(t("CLASS endcap LEFTEDGE ;"), (None, false), "case-sensitive");
        assert_eq!(t("CLASS ENDCAP LEFTEDGE"), (Some("ENDCAP LEFTEDGE".into()), false), "no ;");
        assert_eq!(t("CLASS ENDCAP LEFTEDGE ; x"), (Some("ENDCAP LEFTEDGE".into()), false), "text after ;");
        assert_eq!(t("CLASS BLOCK SOFT ;"), (Some("BLOCK SOFT".into()), true));
        assert_eq!(t("CLASS PAD INOUT ;"), (Some("PAD INOUT".into()), true));
        assert_eq!(t("TYPE ENDCAP ;"), (None, false));
    }

    /// Rules: LEF58_CLASS is applied after CLASS (odb sets the CLASS type, then reads the
    /// properties), over it, in file order; a string that sets nothing leaves the class, one that
    /// sets a type and then fails keeps it (ODB-2000 is a warning); a pin's
    /// property is not the macro's; inside a quoted string spanning lines, a line starting
    /// `CLASS` is not the macro's CLASS.
    #[test]
    fn macro_lef58_class_over_class() {
        let lef = "MACRO a\n  CLASS ENDCAP PRE ;\n  PROPERTY LEF58_CLASS \"CLASS ENDCAP LEFTEDGE ;\" ;\n  SIZE 1 BY 2 ;\nEND a\n\
                   MACRO b\n  PROPERTY LEF58_CLASS \"\n    CLASS ENDCAP TOPEDGE ;\n  \" ;\n  CLASS CORE ;\n  SIZE 1 BY 2 ;\nEND b\n\
                   MACRO c\n  CLASS CORE ;\n  PROPERTY LEF58_CLASS \"CLASS ENDCAP ;\" ;\n  PROPERTY LEF58_CLASS \"CLASS ENDCAP POST ;\" ;\nEND c\n\
                   MACRO e\n  CLASS CORE ;\n  PROPERTY LEF58_CLASS \"CLASS ENDCAP RIGHTEDGE\" ;\nEND e\n\
                   MACRO d\n  CLASS CORE ;\n  PIN A\n    PROPERTY LEF58_CLASS \"CLASS ENDCAP PRE ;\" ;\n  END A\n  PROPERTY other 3 ;\nEND d\n";
        let l = Lef::parse(lef).expect("parses");
        let mc = |n: &str| l.macros[n].master_class();
        assert_eq!(l.macros["a"].class.as_deref(), Some("ENDCAP PRE"), "CLASS kept as written");
        assert_eq!(mc("a").as_deref(), Some("ENDCAP LEFTEDGE"));
        assert_eq!(l.macros["b"].class.as_deref(), Some("CORE"), "the string's CLASS line is not the macro's");
        assert_eq!(mc("b").as_deref(), Some("ENDCAP TOPEDGE"), "applied after CLASS whatever the file order");
        assert_eq!(mc("c").as_deref(), Some("ENDCAP POST"), "an empty result leaves it; the next applies");
        assert_eq!(mc("e").as_deref(), Some("ENDCAP RIGHTEDGE"), "a failed string keeps what it set (odb warns)");
        assert_eq!(l.macros["d"].lef58_class.len(), 0, "a pin's property is not the macro's");
        assert_eq!(mc("d").as_deref(), Some("CORE"));
        assert!(l.macros["d"].pins.contains_key("A"), "the pin is still read");
    }

    /// Rules (odb `lefinReader::macro`, ODB-0406): a MACRO whose name the library already has is
    /// ignored, the first one stands; masters are numbered in the order they are created.
    #[test]
    fn duplicate_macro_first_stands_and_order_is_kept() {
        let lef = "MACRO z\n  CLASS CORE ;\n  SIZE 1 BY 2 ;\nEND z\nMACRO a\n  CLASS BLOCK ;\nEND a\n\
                   MACRO z\n  CLASS PAD ;\n  SIZE 9 BY 9 ;\nEND z\nMACRO m\n  CLASS RING ;\nEND m\n";
        let l = Lef::parse(lef).expect("parses");
        assert_eq!(l.macros["z"].class.as_deref(), Some("CORE"), "the first definition stands");
        assert_eq!(l.macros["z"].size_um, (1.0, 2.0));
        let order: Vec<(&str, usize)> = l.macros.values().map(|m| (m.name.as_str(), m.index)).collect();
        assert_eq!(order, [("a", 1), ("m", 2), ("z", 0)], "a duplicate takes no index");
    }
}

//! Dumps a DEF's die area, rows and tracks as odb holds them after `read_def` (database units,
//! odb orientation names, rows odb would drop left out, tracks one line per layer in DEF units, as
//! odb's `write_def` writes them back), so the two
//! can be diffed per design.
//! `DEF_FP_LEFS=<a.lef>:<b.lef> DEF_FP_DEF=<x.def> cargo test --test def_floorplan_odb -- --ignored --nocapture`

use vyges_loom::def::{Def, RowDir, TrackAxis};
use vyges_loom::lef::Lef;

/// DEF orientation to odb's name (`definReader::translate_orientation`).
fn odb_orient(o: &str) -> &str {
    match o {
        "N" => "R0",
        "S" => "R180",
        "W" => "R90",
        "E" => "R270",
        "FN" => "MY",
        "FS" => "MX",
        "FW" => "MXR90",
        "FE" => "MYR90",
        other => other,
    }
}

#[test]
#[ignore = "needs DEF_FP_LEFS and DEF_FP_DEF; compared against the odb dump on the box"]
fn dump_floorplan_for_odb_compare() {
    let lefs = std::env::var("DEF_FP_LEFS").expect("DEF_FP_LEFS lists the LEFs, colon separated");
    let text: String = lefs.split(':').map(|p| std::fs::read_to_string(p).expect("LEF reads")).collect();
    let lef = Lef::parse(&text).expect("the LEFs read");
    let path = std::env::var("DEF_FP_DEF").expect("DEF_FP_DEF names the DEF");
    let def = Def::load_with(&path, &lef).expect("the DEF reads");
    let f = (lef.dbu_per_micron() / def.units_per_um).round() as i64;
    let xs: Vec<i64> = def.die_area.iter().map(|p| p.0 * f).collect();
    let ys: Vec<i64> = def.die_area.iter().map(|p| p.1 * f).collect();
    if !xs.is_empty() {
        let (x0, x1) = (xs.iter().min().copied().unwrap_or(0), xs.iter().max().copied().unwrap_or(0));
        let (y0, y1) = (ys.iter().min().copied().unwrap_or(0), ys.iter().max().copied().unwrap_or(0));
        println!("DUMP D {x0} {y0} {x1} {y1}");
    }
    for r in &def.rows {
        let Ok(pitch) = r.site_pitch(&lef, def.units_per_um) else { continue };
        let dir = if r.dir == RowDir::Vertical { "VERTICAL" } else { "HORIZONTAL" };
        println!(
            "DUMP R {} {} {} {} {} {dir} {} {}",
            r.name, r.site, r.x * f, r.y * f, odb_orient(&r.orient), r.num_sites, pitch * f
        );
    }
    let mut tracks = Vec::new();
    for t in &def.tracks {
        let axis = if t.axis == TrackAxis::X { "X" } else { "Y" };
        for l in t.layers.iter().filter(|l| lef.layers.contains_key(*l)) {
            tracks.push(format!(
                "DUMP T {l} {axis} {} {} {} {} {}",
                t.start, t.count, t.step, t.first_mask, t.same_mask as u8
            ));
        }
    }
    tracks.sort();
    for t in tracks {
        println!("{t}");
    }
}

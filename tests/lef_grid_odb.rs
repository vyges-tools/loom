//! Dumps the floorplan-grid view of a LEF (database units, routing layers, sites) in the line format
//! the reference oracle script prints from odb, so the two can be diffed per kit.
//! `LEF_GRID_DUMP=<tech.lef> cargo test --test lef_grid_odb -- --ignored --nocapture`

use vyges_loom::lef::{Direction, Lef, SiteClass};

#[test]
#[ignore = "needs LEF_GRID_DUMP=<lef path>; compared against the odb dump on the box"]
fn dump_grid_for_odb_compare() {
    let path = std::env::var("LEF_GRID_DUMP").expect("LEF_GRID_DUMP names the LEF to dump");
    let lef = Lef::load(&path).expect("the LEF reads");
    let dbu = lef.dbu_per_micron();
    // odb stores every distance as lround(value * dbu)
    let d = |v: f64| (v * dbu).round() as i64;
    println!("DUMP dbu {}", dbu as i64);
    println!("DUMP mgrid {}", lef.manufacturing_grid_um.map_or(0, d));
    for name in &lef.routing_order {
        let l = &lef.layers[name];
        let dir = match l.direction {
            Some(Direction::Horizontal) => "HORIZONTAL",
            Some(Direction::Vertical) => "VERTICAL",
            Some(Direction::Diag45) => "DIAG45",
            Some(Direction::Diag135) => "DIAG135",
            None => "NONE",
        };
        let (px, py) = l.pitch_um.map_or((0, 0), |(x, y)| (d(x), d(y)));
        let (ox, oy) = l.offset_um.map_or((0, 0), |(x, y)| (d(x), d(y)));
        println!(
            "DUMP L {name} {dir} {px} {py} {ox} {oy} {} {} {} {} {}",
            l.min_width_um().map_or(0, d),
            l.spacing_um().map_or(0, d),
            d(l.width_um),
            l.first_last_pitch_um.map_or(-1, d),
            l.num_masks.unwrap_or(1)
        );
    }
    // C's %.6e: mantissa, then a signed exponent of at least two digits
    let ce = |v: f64| {
        let s = format!("{v:.6e}");
        let (m, e) = s.split_once('e').expect("{:e} always writes an exponent");
        let e: i32 = e.parse().expect("the exponent is an integer");
        format!("{m}e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs())
    };
    for name in lef.routing_order.iter().filter(|n| lef.layers[*n].has_routing_level()) {
        let l = &lef.layers[name];
        // odb keeps these as given in the LEF (ohm/sq, pF/um^2, pF/um)
        println!("DUMP W {name} {} {} {}", ce(l.rpersq), ce(l.cpersqdist), ce(l.edge_cap));
    }
    for name in &lef.layer_order {
        let t = lef.layers[name].layer_type.as_deref().unwrap_or("NONE");
        println!("DUMP Y {name} {t}");
    }
    for s in lef.sites.values() {
        let class = match s.class {
            Some(SiteClass::Core) => "CORE",
            Some(SiteClass::Pad) => "PAD",
            Some(SiteClass::Virtual) => "VIRTUAL",
            None => "NONE",
        };
        let (w, h) = s.size_um.map_or((0, 0), |(w, h)| (d(w), d(h)));
        println!(
            "DUMP S {} {class} {w} {h} {} {} {}",
            s.name, s.symmetry_x as u8, s.symmetry_y as u8, s.symmetry_r90 as u8
        );
    }
}

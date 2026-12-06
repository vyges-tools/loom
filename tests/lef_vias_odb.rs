//! Dumps a kit's vias, via generate rules and macro classes in the line format the reference
//! oracle script prints from odb (database units), so the two can be diffed per kit.
//! `LEF_VIA_DUMP=<a.lef>:<b.lef> cargo test --test lef_vias_odb -- --ignored --nocapture`

use vyges_loom::lef::{Direction, Lef};

#[test]
#[ignore = "needs LEF_VIA_DUMP; compared against the odb dump on the box"]
fn dump_vias_for_odb_compare() {
    let paths = std::env::var("LEF_VIA_DUMP").expect("LEF_VIA_DUMP lists the LEFs, colon separated");
    let text: String = paths.split(':').map(|p| std::fs::read_to_string(p).expect("LEF reads")).collect();
    let lef = Lef::parse(&text).expect("the LEFs read");
    let dbu = lef.dbu_per_micron();
    let d = |v: f64| (v * dbu).round() as i64;
    let mut out = Vec::new();
    for v in lef.via_defs.values() {
        out.push(format!("DUMP V {} {}", v.name, v.default as u8));
        for (layer, rects) in &v.shapes {
            for r in rects {
                out.push(format!("DUMP VB {} {layer} {} {} {} {}", v.name, d(r[0]), d(r[1]), d(r[2]), d(r[3])));
            }
        }
        if let Some(p) = &v.params {
            let e = p.enclosure;
            out.push(format!(
                "DUMP VP {} {} {} {} {} {} {} {} {}",
                v.name, d(p.cut_size.0), d(p.cut_size.1), d(p.cut_spacing.0), d(p.cut_spacing.1),
                d(e[0]), d(e[1]), d(e[2]), d(e[3])
            ));
        }
    }
    for r in lef.via_generate_rules.values() {
        out.push(format!("DUMP G {} {} {}", r.name, r.default as u8, r.layers.len()));
        for (i, l) in r.layers.iter().enumerate() {
            let enc = l.enclosure.map_or("-".to_string(), |(a, b)| format!("{} {}", d(a), d(b)));
            let rect = l.rect.map_or("-".to_string(), |q| format!("{} {} {} {}", d(q[0]), d(q[1]), d(q[2]), d(q[3])));
            let sp = l.spacing.map_or("-".to_string(), |(a, b)| format!("{} {}", d(a), d(b)));
            let dir = match l.direction {
                Some(Direction::Horizontal) => "HORIZONTAL",
                Some(Direction::Vertical) => "VERTICAL",
                _ => "NONE",
            };
            out.push(format!("DUMP GL {} {i} {} {dir} enc {enc} width {} rect {rect} sp {sp}", r.name, l.name, l.width.is_some() as u8));
        }
    }
    for m in lef.macros.values() {
        let class = m.class.as_deref().map_or("NONE".to_string(), |c| c.replace(' ', "_"));
        out.push(format!(
            "DUMP M {} {class} {} {}{}{}",
            m.name,
            m.site.as_deref().unwrap_or("-"),
            m.symmetry_x as u8,
            m.symmetry_y as u8,
            m.symmetry_r90 as u8
        ));
    }
    out.sort();
    for l in out {
        println!("{l}");
    }
}

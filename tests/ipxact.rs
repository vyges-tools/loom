//! IP-XACT components: the three editions read, metadata carried out and back, bad files refused.

use vyges_loom::ipxact::{from_metadata, load, read, to_metadata, write, Component, Mode, OnRead, OnWrite, Usage};
use vyges_loom::json::{parse, Value};

fn component(file: &str) -> Component {
    let (c, notes) = load(&format!("{}/tests/data/ipxact/{file}", env!("CARGO_MANIFEST_DIR"))).expect("reads");
    assert_eq!(notes, []);
    c
}

const UART: &str = include_str!("data/ipxact/uart-metadata.json");

#[test]
fn edition_2009_puts_the_reset_on_the_register() {
    let c = component("timer-2009.xml");
    let b = &c.memory_maps[0].blocks[0];
    assert_eq!((b.base, b.range), (0x100, 4096));
    let fields: Vec<_> = b.registers[0].fields.iter().map(|f| (f.name.as_str(), f.lsb, f.reset)).collect();
    assert_eq!(fields, [("EN", 0, Some(1)), ("MODE", 4, Some(3))]);
    assert_eq!(c.ports[0].ranges[0].left.value, Some(15));
    let (json, _) = to_metadata(&c, None).expect("converts");
    let m = parse(&json).expect("valid JSON");
    let r = &m.get("registers").and_then(Value::as_array).expect("registers")[0];
    // the block's base is added, the reset is put together from the fields
    assert_eq!(r.get("offset").and_then(Value::as_str), Some("0x104"));
    assert_eq!(r.get("reset").and_then(Value::as_str), Some("0x31"));
}

#[test]
fn register_files_are_written_out_and_parameters_may_come_in_any_order() {
    let c = component("dma-2014.xml");
    let r = &c.memory_maps[0].blocks[0].registers;
    let places: Vec<_> = r.iter().map(|r| (r.name.as_str(), r.offset)).collect();
    assert_eq!(places, [("CH_0_STATUS", 0x48), ("CH_1_STATUS", 0x58)]);
    assert_eq!(r[0].access, None, "its fields differ");
    assert_eq!(r[0].fields[0].access.on_write, Some(OnWrite::OneToClear));
    assert_eq!(r[0].fields[0].reset, Some(1));
    assert_eq!(r[0].fields[1].access.mode, Mode::ReadOnly);
    assert_eq!(c.ports[0].ranges[0].left.value, Some(31));
}

#[test]
fn edition_2022_has_policies_and_strides() {
    let c = component("gpio-2022.xml");
    let r = &c.memory_maps[0].blocks[0].registers;
    let places: Vec<_> = r.iter().map(|r| (r.name.as_str(), r.offset)).collect();
    assert_eq!(places, [("PIN_0", 0), ("PIN_1", 8)]);
    assert_eq!(r[0].fields[0].access.mode, Mode::ReadOnly, "inherited from the block");
    assert_eq!(r[0].fields[1].access.on_read, Some(OnRead::Clear));
}

#[test]
fn metadata_survives_the_way_out_and_back() {
    let (c, notes) = from_metadata(UART).expect("converts");
    assert_eq!(notes, []);
    let blocks: Vec<_> = c.memory_maps[0].blocks.iter().map(|b| (b.base, b.range, b.usage)).collect();
    let (reg, mem) = (Usage::Register, Usage::Memory);
    assert_eq!(blocks, [(0, 8, reg), (0x40, 64, mem), (0x80, 4, reg)], "the window splits the registers");

    let xml = write(&c);
    let (back, notes) = read(&xml).expect("reads its own output");
    assert_eq!(notes, []);
    assert_eq!(write(&back), xml, "the same text again");

    let (json, notes) = to_metadata(&back, None).expect("converts back");
    assert_eq!(notes, []);
    let (was, is) = (parse(UART).expect("fixture"), parse(&json).expect("valid JSON"));
    for key in ["description", "branding", "parameters", "interfaces"] {
        assert_eq!(format!("{:?}", was.get(key)), format!("{:?}", is.get(key)), "{key}");
    }
    let registers = |m: &Value| m.get("registers").and_then(Value::as_array).cloned().expect("registers");
    for (a, b) in registers(&was).iter().zip(registers(&is)) {
        for (key, value) in a.as_object().expect("an object") {
            assert_eq!(format!("{:?}", Some(value)), format!("{:?}", b.get(key)), "{key}");
        }
    }
    assert_eq!(registers(&was).len(), registers(&is).len());
}

#[test]
fn what_cannot_be_carried_over_is_said() {
    let text = r#"{"name": "a/b", "version": "1", "interfaces": ["x",
        {"type": "bus", "port": "axi", "direction": "master"},
        {"type": "signal", "signals": [{"name": "d", "direction": "input", "width": "W"}]}],
        "registers": [{"name": "R", "offset": "4", "access": "RW"},
                      {"name": "S", "offset": "0x0", "access": "ODD"}]}"#;
    let (c, notes) = from_metadata(text).expect("converts");
    let at: Vec<_> = notes.iter().map(|n| n.at.as_str()).collect();
    assert_eq!(at, ["interfaces", "axi", "d", "R", "S"]);
    assert_eq!(c.ports.len(), 1);
    // an unknown code still comes back
    let (json, _) = to_metadata(&read(&write(&c)).expect("reads").0, None).expect("converts back");
    assert!(json.contains("\"access\": \"ODD\""), "{json}");
}

#[test]
fn bad_files_are_errors_not_panics() {
    let whole = include_str!("data/ipxact/dma-2014.xml");
    for cut in (0..whole.trim_end().len()).filter(|i| whole.is_char_boundary(*i)) {
        assert!(read(&whole[..cut]).is_err(), "cut at {cut}");
    }
    // every number in turn made absurd: an answer or an error, never a crash
    for bad in ["-1", "99999999999999999999999999999999999999", "1/0", "'hFFFFFFFFFFFFFFFF", "", "x"] {
        for tag in ["dim", "addressOffset", "range", "width", "size", "bitOffset", "bitWidth", "baseAddress", "value"] {
            let (open, close) = (format!("<ipxact:{tag}>"), format!("</ipxact:{tag}>"));
            let mut from = 0;
            while let Some(a) = whole[from..].find(&open).map(|a| a + from + open.len()) {
                let b = a + whole[a..].find(&close).expect("closed");
                let text = format!("{}{bad}{}", &whole[..a], &whole[b..]);
                if let Ok((c, _)) = read(&text) {
                    let _ = (write(&c), to_metadata(&c, None).map(|(json, _)| parse(&json).expect("valid JSON")));
                }
                from = b;
            }
        }
    }
    assert!(read("<a/>").is_err());
    assert!(from_metadata("{}").is_err());
    assert!(from_metadata("[1]").is_err());
}

#[test]
fn a_named_memory_map_must_exist() {
    assert!(to_metadata(&component("dma-2014.xml"), Some("other")).is_err());
}

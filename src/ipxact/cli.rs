//! `vyges loom ipxact …`

use super::{from_metadata, load, to_metadata, write, Component, IpxactError, Note};

const HELP: &str = "\
vyges loom ipxact — IP-XACT (IEEE 1685) components: ports, parameters and registers

usage:
  vyges loom ipxact info   <component.xml>                      what the file holds
  vyges loom ipxact import <component.xml> [-o OUT] [--map M]   to vyges-metadata.json entries
  vyges loom ipxact export <vyges-metadata.json> [-o OUT]       to an IEEE 1685-2014 component

  -o OUT      write to a file (default: standard output)
  --map M     the memory map to take, when the component has several (default: the first)
  --strict    exit with 1 when anything could not be carried over

Reads the 2009, 2014 and 2022 forms. What a conversion leaves out is listed on standard error.
import gives name, version, description, parameters, interfaces and registers; license, maturity,
target and the other required entries are not in an IP-XACT file.
";

struct Options<'a> {
    file: &'a str,
    out: Option<&'a str>,
    map: Option<&'a str>,
    strict: bool,
}

/// Runs the command; returns the exit code: 0 done, 1 something left out under `--strict`, 2 failed.
pub fn main(args: &[String]) -> i32 {
    let Some((command, rest)) = args.split_first() else {
        eprint!("{HELP}");
        return 2;
    };
    if args.iter().any(|a| a == "-h" || a == "--help") {
        print!("{HELP}");
        return 0;
    }
    match options(rest).and_then(|o| run(command, &o)) {
        Ok(code) => code,
        Err(e) => {
            eprintln!("error: {e}");
            2
        }
    }
}

fn options(args: &[String]) -> Result<Options<'_>, IpxactError> {
    let mut o = Options { file: "", out: None, map: None, strict: false };
    let mut args = args.iter().map(String::as_str);
    while let Some(a) = args.next() {
        match a {
            "-o" | "--map" => {
                let v = Some(args.next().ok_or_else(|| IpxactError(format!("{a} needs a value")))?);
                if a == "-o" { o.out = v } else { o.map = v }
            }
            "--strict" => o.strict = true,
            _ if a.starts_with('-') => return Err(IpxactError(format!("unknown option {a}"))),
            _ if o.file.is_empty() => o.file = a,
            _ => return Err(IpxactError(format!("one file at a time, '{a}' is a second"))),
        }
    }
    if o.file.is_empty() {
        return Err(IpxactError("no file given".into()));
    }
    Ok(o)
}

fn run(command: &str, o: &Options) -> Result<i32, IpxactError> {
    let (text, notes) = match command {
        "info" => {
            let (c, notes) = load(o.file)?;
            (summary(&c), notes)
        }
        "import" => {
            let (c, mut notes) = load(o.file)?;
            let (text, more) = to_metadata(&c, o.map)?;
            notes.extend(more);
            (text, notes)
        }
        "export" => {
            let text = std::fs::read_to_string(o.file).map_err(|e| IpxactError(format!("{}: {e}", o.file)))?;
            let (c, notes) = from_metadata(&text)?;
            (write(&c), notes)
        }
        _ => return Err(IpxactError(format!("no command '{command}' (info, import, export)"))),
    };
    match o.out {
        Some(path) => std::fs::write(path, text).map_err(|e| IpxactError(format!("{path}: {e}")))?,
        None => print!("{text}"),
    }
    for n in &notes {
        eprintln!("note: {n}");
    }
    Ok(i32::from(o.strict && !Vec::<Note>::is_empty(&notes)))
}

fn summary(c: &Component) -> String {
    let mut s = format!("{}:{}:{}:{}\n", c.vendor, c.library, c.name, c.version);
    s.push_str(&format!("  {} parameters, {} ports\n", c.parameters.len(), c.ports.len()));
    for m in &c.memory_maps {
        s.push_str(&format!("  memory map {}\n", m.name));
        for b in &m.blocks {
            let fields: usize = b.registers.iter().map(|r| r.fields.len()).sum();
            s.push_str(&format!(
                "    0x{:X} {} ({} bytes, {} bits wide): {} registers, {fields} fields\n",
                b.base,
                b.name,
                b.range,
                b.width,
                b.registers.len()
            ));
        }
    }
    s
}

//! `vyges-loom` — the loom binary (the data-plane front end).
//!
//! Hosts the **common, design-wide commands** that operate on the shared design
//! database: parse the standard formats once and inspect / validate them.
//! Tool-specific verbs (timing, power, extraction, LVS, …) belong to the
//! **engines**, which build on the `vyges_loom` library and, in the two-utility
//! packaging, attach here as `vyges-loom <engine>` subcommands.
//!
//! Conventions mirror the rest of the toolchain: a leading subcommand,
//! `--json` machine output, `-q/-v` verbosity, `-h/--help`, `-V/--version`. The
//! version line bakes the git commit (via `build.rs`) exactly like `vyges` does,
//! so a bug report names the precise build.
//!
//! Output contract: **data → stdout**, **diagnostics → stderr**.

use std::process::ExitCode;
use vyges_loom::{verbosity, Design, COPYRIGHT, GIT_SHA, VERSION};

const BUG_URL: &str = "https://github.com/vyges/community/issues/new?labels=bug";
const FEATURE_URL: &str = "https://github.com/vyges/community/issues/new?labels=enhancement";

/// `vyges-loom <ver> (<sha>)` — same shape as `vyges -V`.
fn version_line() -> String {
    format!("vyges-loom {VERSION} ({GIT_SHA})")
}

fn print_help() {
    println!(
        "{ver}

The shared design-data foundation — the \"loom\" the engines weave on. Parses the
standard formats once into a shared in-memory design database. Common, design-wide
commands live here; tool-specific verbs (timing, power, extraction, …) belong to
the engines (built on the vyges_loom library).

USAGE:
  vyges loom <command> [files...] [options]

COMMANDS:
  inspect <files...>   parse files into the design DB and summarize
  check   <files...>   parse-validate files; non-zero exit on any parse error
  fst <file.fst> ...   query an FST waveform: --info, --list, transitions, --sample_at
  fst-write <in> -o <out.fst>   VCD -> FST, or a window/signal subset of an FST
  fst-to-vcd <in.fst> -o <out.vcd> --start T --end T <signals...>   bounded export

  ⛔ Never convert an FST to VCD to inspect it: the VCD can fill the disk and an agent's
     context. Query the FST in place (vyges loom fst <file> --help).
  ipxact info|import|export <file>   IP-XACT components: ports, parameters and registers,
                       to and from vyges-metadata.json (vyges loom ipxact --help)
  version              print version
  help                 print this help

FILE TYPES (by extension):
  .v / .sv   netlist       .json  netlist (Yosys write_json)
  .lib       liberty       .sdc   constraints
  .spef      parasitics    .lef/.tlef  tech-LEF   .def  DEF

OPTIONS:
  --json        machine-readable output (inspect)
  -q, --quiet   fewer diagnostics (repeatable)
  -v, --verbose more diagnostics (repeatable)
  -h, --help    this help
  -V, --version version

Report a bug:      {bug}
Request a feature: {feat}
{copy}",
        ver = version_line(),
        bug = BUG_URL,
        feat = FEATURE_URL,
        copy = COPYRIGHT,
    );
}

/// Load every file into a fresh design (by extension). Returns the design and any
/// per-file errors (does not stop at the first — loom reports all, no silent skip).
fn load_all(files: &[String]) -> (Design, Vec<String>) {
    let mut d = Design::new();
    let mut errs = Vec::new();
    for f in files {
        match d.load(f) {
            Ok(kind) => verbosity::info(&format!("loaded {kind}: {f}")),
            Err(e) => errs.push(e.to_string()),
        }
    }
    (d, errs)
}

// On Linux the whole binary (Rust, C and C++) allocates through TCMalloc, as the reference does: naming
// the crate links it in place of `malloc` and `operator new`. See Cargo.toml for the pin.
// Not when this file is built into the library as `cli_main` (feature `suite`): the suite's binaries link
// it themselves.
#[cfg(all(feature = "tcmalloc", not(feature = "suite")))]
extern crate vyges_tcmalloc_lib;

pub fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();

    // Tool-level contract. Declares the descriptor format this binary speaks, so a caller can tell
    // an old build from a current one instead of guessing — `vyges modules` reports it, and a
    // release gate refuses to ship an engine that stops declaring.
    //
    // Deliberately carries no `invocation`: loom is a multi-command tool (inspect / check), and a
    // descriptor naming one of them would narrow an MCP router to that single command while
    // hiding the other. Without one, the router keeps full passthrough — which is the wider
    // surface, not the poorer one.
    if args.iter().any(|a| a == "--describe") {
        const DESCRIBE: &str = r#"{
  "schema": "vyges-tool-descriptor/1.1",
  "kind": "multi-command",
  "name": "loom",
  "summary": "shared design-data foundation — parse netlist / Liberty / SDC / SPEF / LEF / DEF into the design DB; query FST waveforms in place (fst: --info, --list, a --start/--end window, --limit, --sample_at). Never convert an FST to VCD to inspect it: the VCD can exhaust the disk and an agent's context; fst-to-vcd is bounded to a window and a signal list. ipxact converts IP-XACT components (ports, parameters, registers) to and from vyges-metadata.json.",
  "maturity": "structured",
  "commands": ["inspect", "check", "fst", "fst-write", "fst-to-vcd", "ipxact"],
  "assertion": { "not_applicable": true },
  "provenance_limitations": [
      "Reports what the named files contain; it does not verify that they describe the same design, nor that they are the files a flow actually consumed."
  ]
}"#;
        println!("{DESCRIBE}");
        return ExitCode::SUCCESS;
    }

    // Takes its own flags too, and needs no feature.
    if args.first().is_some_and(|a| a == "ipxact") {
        return ExitCode::from(vyges_loom::ipxact::main(&args[1..]).clamp(0, 255) as u8);
    }

    // The FST commands take their own flags (the fst_query contract), so they dispatch before
    // the generic option parser rejects them.
    #[cfg(feature = "fst")]
    if let Some(first) = args.first() {
        let rest = &args[1..];
        let rc = match first.as_str() {
            "fst" => Some(vyges_loom::fst_query::fst_main(rest)),
            "fst-write" => Some(vyges_loom::fst_query::fst_write_main(rest)),
            "fst-to-vcd" => Some(vyges_loom::fst_query::fst_to_vcd_main(rest)),
            _ => None,
        };
        if let Some(rc) = rc {
            return ExitCode::from(rc.clamp(0, 255) as u8);
        }
    }

    // -V/--version short-circuits anywhere.
    if args.iter().any(|a| a == "-V" || a == "--version") {
        println!("{}", version_line());
        return ExitCode::SUCCESS;
    }

    let mut verbose = 0u8;
    let mut quiet = 0u8;
    let mut json = false;
    let mut want_help = false;
    let mut positional: Vec<String> = Vec::new();
    for a in &args {
        match a.as_str() {
            "-h" | "--help" => want_help = true,
            "--json" => json = true,
            "--verbose" => verbose += 1,
            "--quiet" => quiet += 1,
            s => {
                let vc = verbosity::short_flag(s, b'v');
                let qc = verbosity::short_flag(s, b'q');
                if vc > 0 {
                    verbose += vc;
                } else if qc > 0 {
                    quiet += qc;
                } else if s.starts_with('-') {
                    eprintln!("vyges-loom: unknown option '{s}' (try --help)");
                    return ExitCode::from(2);
                } else {
                    positional.push(s.to_string());
                }
            }
        }
    }
    verbosity::init(verbose, quiet);

    if want_help {
        print_help();
        return ExitCode::SUCCESS;
    }

    let (cmd, files) = match positional.split_first() {
        Some((c, rest)) => (c.as_str(), rest),
        None => {
            print_help();
            return ExitCode::SUCCESS;
        }
    };

    match cmd {
        "version" => {
            println!("{}", version_line());
            println!("{COPYRIGHT}");
            ExitCode::SUCCESS
        }
        "help" => {
            print_help();
            ExitCode::SUCCESS
        }
        "inspect" => {
            if files.is_empty() {
                eprintln!("vyges-loom inspect: no files given (try --help)");
                return ExitCode::from(2);
            }
            let (d, errs) = load_all(files);
            for e in &errs {
                verbosity::error(&format!("error: {e}"));
            }
            if json {
                println!("{}", d.to_json());
            } else {
                print!("{}", d.summary());
            }
            if errs.is_empty() { ExitCode::SUCCESS } else { ExitCode::FAILURE }
        }
        "check" => {
            if files.is_empty() {
                eprintln!("vyges-loom check: no files given (try --help)");
                return ExitCode::from(2);
            }
            let (_d, errs) = load_all(files);
            for e in &errs {
                verbosity::error(&format!("error: {e}"));
            }
            if errs.is_empty() {
                println!("PASS — {} file(s) parsed clean", files.len());
                ExitCode::SUCCESS
            } else {
                println!("FAIL — {}/{} file(s) failed to parse", errs.len(), files.len());
                ExitCode::FAILURE
            }
        }
        other => {
            eprintln!("vyges-loom: unknown command '{other}' (try --help)");
            ExitCode::from(2)
        }
    }
}

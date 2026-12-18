//! Rule-deck reader: the first two stages of running a foundry rule deck as written.
//!
//! 1. [`preprocess`] — conditional directives (`#DEFINE name [value]`, `#UNDEFINE`, `#IFDEF` / `#IFNDEF name
//!    [value]`, `#ELSE`, `#ENDIF`), where a name starting `$` reads an option from the caller's environment map,
//!    and `INCLUDE path` (with `$NAME` expanded) read in place, the directive state carried across files in
//!    include order. Comments (`//` to end of line, `/* ... */`) are dropped first.
//! 2. [`statements`] — the active text cut into statements: a statement ends at a newline unless a parenthesis
//!    is still open; `NAME {` opens a rule check whose body runs to the matching `}`; inside a body a line
//!    starting `@` is the rule's description.
//!
//!
//! A file whose first line is `#! tvf` is a script: a Tcl program whose run writes the rule text. Stage 1 runs
//! it ([`run_script`]: the system's Tcl interpreter with the Vyges implementation of the script commands,
//! `deck_tvf.tcl`) and reads what it wrote as it reads a file, each line keeping the script file and line that
//! wrote it.
//!
//! Each stage is one function and the driver ([`read_deck`]) only calls them in order.

#![cfg_attr(not(test), deny(clippy::unwrap_used))]

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};

/// One active line of the deck, with where it came from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Line {
    pub file: String,
    pub no: usize,
    pub text: String,
}

/// What the preprocessor could not settle, reported rather than guessed.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Unsettled {
    /// `$NAME` options tested but not in the environment map (each tests as unset), with how often.
    pub unset_options: BTreeMap<String, usize>,
    /// `INCLUDE` targets that do not exist (after `$NAME` expansion).
    pub missing_includes: Vec<String>,
    /// Directives left open at the end of a file (an `#IFDEF` without its `#ENDIF`).
    pub unclosed: Vec<String>,
    /// Encrypted blocks (`#DECRYPT` ... `#ENDCRYPT`), each as `file:line` of its start: text only the vendor
    /// tool can read. Their lines are not read (not reported as statements or problems); the count says how
    /// much of the deck went unread.
    pub encrypted: Vec<String>,
    /// With encrypted blocks in the deck, the undefined-name findings: a name the readable text never defines
    /// may be defined in an encrypted block, so these are not deck problems the reader can stand behind.
    pub maybe_encrypted_names: Vec<String>,
    /// Names defined (`name = ...`, `LAYER name`, `VARIABLE name`) only on lines a directive left out under the
    /// options given: an undefined name among them is an option setting, not a deck or reader fault.
    pub inactive_defs: std::collections::BTreeSet<String>,
    /// The undefined-name findings whose name is defined only on lines the options left out.
    pub option_names: Vec<String>,
    /// Files that are scripts (first line `#! tvf`): a Tcl program that writes rules. Each was read by running
    /// it (see [`run_script`]) and reading the rule text it wrote.
    pub scripts: Vec<String>,
    /// What running a script could not do as the deck asked (a command or tool package the reader does not
    /// have, a script error), each with the deck file and line; read as deck problems.
    pub script_problems: Vec<String>,
    /// The same, for a command run while the rule text it wrote, on both sides of the call, was in a part
    /// the options leave out (`#IFDEF` false): what the command would have given cannot reach a rule in this
    /// run, so it is not a deck problem here. Each is the problem text, then the directive that leaves the
    /// part out (`(left out by #IFDEF NAME)`), so a reader of the log can judge it; shown, not hidden.
    pub inactive_script_problems: Vec<String>,
}

/// A statement of the active deck.
#[derive(Debug, Clone, PartialEq)]
pub enum Stmt {
    /// A rule check: its name, description lines, and the statements of its body.
    Rule { name: String, desc: Vec<String>, body: Vec<Vec<Tok>>, at: (String, usize) },
    /// A macro definition `DMACRO name params... { body }`: its name, parameter names and body statements
    /// (layer operations, or a device property block `[ PROPERTY ... ]`), expanded where `CMACRO name args`
    /// calls it.
    Macro { name: String, params: Vec<String>, body: Vec<Vec<Tok>>, at: (String, usize) },
    /// Any other statement, as tokens (`LAYER ...`, `X = ...`, specification statements).
    Plain { toks: Vec<Tok>, at: (String, usize) },
}

/// A token of a statement.
#[derive(Debug, Clone, PartialEq)]
pub enum Tok {
    Word(String),
    Num(f64),
    Str(String),
    Open,
    Close,
    /// `==`, `!=`, `<`, `<=`, `>`, `>=`, `=`, `[`, `]`, `,`, `+`, `-`, `*`, `/`, `!`, `&&`, `||`, `:`
    Sym(String),
}

/// Strip `//` and `/* */` comments, keeping quoted strings intact; `in_block` carries an open block comment
/// from one line to the next.
fn strip_comments(line: &str, in_block: &mut bool) -> String {
    let b: Vec<char> = line.chars().collect();
    let mut out = String::with_capacity(line.len());
    let (mut i, mut in_str) = (0, false);
    while i < b.len() {
        let next = b.get(i + 1).copied();
        if *in_block {
            if b[i] == '*' && next == Some('/') {
                *in_block = false;
                i += 2;
            } else {
                i += 1;
            }
            continue;
        }
        if in_str {
            out.push(b[i]);
            in_str = b[i] != '"';
            i += 1;
            continue;
        }
        match (b[i], next) {
            ('/', Some('/')) => break,
            ('/', Some('*')) => {
                *in_block = true;
                i += 2;
            }
            (c, _) => {
                in_str = c == '"';
                out.push(c);
                i += 1;
            }
        }
    }
    out
}

/// `#IFDEF` argument truth: `name` alone is "defined"; `name value` compares, case-insensitively and with
/// quotes dropped. A `$NAME` reads the environment map; an unset option tests false and is recorded.
fn truth(args: &str, env: &HashMap<String, String>, defs: &HashMap<String, Option<String>>, un: &mut Unsettled) -> bool {
    let mut t = args.split_whitespace();
    let Some(name) = t.next() else { return false };
    let want = t.next().map(|v| v.trim_matches('"').to_ascii_uppercase());
    let have: Option<Option<String>> = if let Some(opt) = name.strip_prefix('$') {
        match env.get(opt) {
            Some(v) => Some(Some(v.clone())),
            None => {
                *un.unset_options.entry(opt.to_string()).or_default() += 1;
                return false;
            }
        }
    } else {
        defs.get(name).cloned()
    };
    match (have, want) {
        (None, _) => false,
        (Some(_), None) => true,
        (Some(v), Some(w)) => v.unwrap_or_default().trim_matches('"').to_ascii_uppercase() == w,
    }
}

fn expand(p: &str, env: &HashMap<String, String>) -> String {
    let mut out = String::new();
    let mut it = p.trim_matches('"').chars().peekable();
    while let Some(c) = it.next() {
        if c != '$' {
            out.push(c);
            continue;
        }
        let mut n = String::new();
        while let Some(&d) = it.peek() {
            if d.is_ascii_alphanumeric() || d == '_' {
                n.push(d);
                it.next();
            } else {
                break;
            }
        }
        match env.get(&n) {
            Some(v) => out.push_str(v),
            None => {
                out.push('$');
                out.push_str(&n);
            }
        }
    }
    out
}

/// Directive keyword of a line (`#ifdef` -> "IFDEF"), and its argument text.
fn directive(s: &str) -> Option<(String, &str)> {
    let r = s.strip_prefix('#')?;
    let end = r.find(char::is_whitespace).unwrap_or(r.len());
    Some((r[..end].to_ascii_uppercase(), r[end..].trim()))
}

/// Stage 1: the active lines of the deck rooted at `top`, includes read in place.
pub fn preprocess(top: &Path, env: &HashMap<String, String>) -> std::io::Result<(Vec<Line>, Unsettled)> {
    let mut st = Pre { env, defs: HashMap::new(), out: Vec::new(), un: Unsettled::default() };
    st.file(top, true)?;
    Ok((st.out, st.un))
}

struct Pre<'a> {
    env: &'a HashMap<String, String>,
    defs: HashMap<String, Option<String>>,
    out: Vec<Line>,
    un: Unsettled,
}

impl Pre<'_> {
    fn file(&mut self, path: &Path, top: bool) -> std::io::Result<()> {
        let bytes = std::fs::read(path)?;
        let text = String::from_utf8_lossy(&bytes);
        let name = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let first = text.lines().map(str::trim).find(|l| !l.is_empty()).unwrap_or("");
        if first.strip_prefix("#!").is_some_and(|r| r.trim().eq_ignore_ascii_case("tvf")) {
            let (lines, problems) = run_script_placed(path, self.env)?;
            self.un.scripts.push(name.clone());
            let mut trace = Vec::new();
            let blank: Vec<bool> = lines.iter().map(|l| l.text.trim().is_empty()).collect();
            self.lines(&name, lines.into_iter().map(|l| (l.file, l.no, l.text)), top, Some(&mut trace))?;
            for (k, p) in problems {
                if let Some(cause) = switched_off(&trace, &blank, k) {
                    self.un.inactive_script_problems.push(format!("{p} (left out by {cause})"));
                } else {
                    self.un.script_problems.push(p);
                }
            }
            return Ok(());
        }
        self.lines(&name, text.lines().enumerate().map(|(no, raw)| (name.clone(), no + 1, raw.to_string())), top, None)
    }

    /// The directive and include pass over one file's lines (a script's lines: the rule text it wrote).
    /// `trace`, for a script's lines: before each line (entry `k` is the state after line `k - 1`), then at
    /// the end, `None` where the text is active, else the directive that leaves it out (the outermost false
    /// one), so a problem the script reported after `k` lines can be placed in the rule text.
    fn lines(&mut self, name: &str, raw: impl Iterator<Item = (String, usize, String)>, top: bool,
             mut trace: Option<&mut Vec<Option<String>>>) -> std::io::Result<()> {
        // (parent active, this branch taken)
        let mut stack: Vec<(bool, bool)> = Vec::new();
        // beside it: the directive as written, and whether this branch's own condition holds
        let mut conds: Vec<(String, bool)> = Vec::new();
        let cause = |act: bool, conds: &[(String, bool)]| {
            (!act).then(|| conds.iter().find(|c| !c.1).map_or_else(|| "a directive".to_string(), |c| c.0.clone()))
        };
        let (mut act, mut depth, mut in_block, mut crypt) = (true, 0i64, false, false);
        for (file, no, raw) in raw {
            if let Some(t) = trace.as_deref_mut() {
                t.push(cause(act, &conds));
            }
            // an encrypted block: skipped whole, to its #ENDCRYPT (its payload may hold anything, comment marks
            // included)
            if crypt || raw.trim_start().get(..8).is_some_and(|h| h.eq_ignore_ascii_case("#DECRYPT")) {
                if !crypt && act {
                    self.un.encrypted.push(format!("{file}:{no}"));
                }
                crypt = !raw.trim_start().get(..9).is_some_and(|h| h.eq_ignore_ascii_case("#ENDCRYPT"));
                continue;
            }
            let line = strip_comments(&raw, &mut in_block);
            let s = line.trim();
            if s.is_empty() {
                continue;
            }
            if let Some((d, arg)) = directive(s) {
                match d.as_str() {
                    "IFDEF" | "IFNDEF" => {
                        let v = truth(arg, self.env, &self.defs, &mut self.un) == (d == "IFDEF");
                        stack.push((act, v));
                        conds.push((format!("#{d} {}", arg.trim()), v));
                        act = act && v;
                        continue;
                    }
                    "ELSE" => {
                        if let Some(top) = stack.last_mut() {
                            let (par, taken) = *top;
                            *top = (par, true);
                            act = par && !taken;
                            if let Some(c) = conds.last_mut() {
                                *c = (format!("#ELSE of {}", c.0), !taken);
                            }
                        }
                        continue;
                    }
                    "ENDIF" => {
                        if let Some((par, _)) = stack.pop() {
                            act = par;
                            conds.pop();
                        }
                        continue;
                    }
                    _ => {}
                }
                if !act {
                    continue;
                }
                match d.as_str() {
                    "DEFINE" => {
                        let mut t = arg.splitn(2, char::is_whitespace);
                        if let Some(n) = t.next().filter(|n| !n.is_empty()) {
                            let v = t.next().map(str::trim).filter(|v| !v.is_empty()).map(String::from);
                            self.defs.insert(n.to_string(), v);
                        }
                    }
                    "UNDEFINE" => {
                        if let Some(n) = arg.split_whitespace().next() {
                            self.defs.remove(n);
                        }
                    }
                    _ => {} // other directives (#PRAGMA ...) carry no state here
                }
                continue;
            }
            if !act {
                let w: Vec<&str> = s.split_whitespace().take(3).collect();
                match w.as_slice() {
                    [n, "=", ..] => {
                        self.un.inactive_defs.insert(n.to_string());
                    }
                    [h, n, ..] if h.eq_ignore_ascii_case("LAYER") || h.eq_ignore_ascii_case("VARIABLE") || h.eq_ignore_ascii_case("DMACRO") => {
                        self.un.inactive_defs.insert(n.to_string());
                    }
                    _ => {}
                }
                continue;
            }
            let head = s.split_whitespace().next().unwrap_or("");
            if depth == 0 && head.eq_ignore_ascii_case("INCLUDE") {
                let p = expand(s[head.len()..].trim(), self.env);
                let pb = PathBuf::from(&p);
                if pb.exists() {
                    self.file(&pb, false)?;
                } else {
                    self.un.missing_includes.push(p);
                }
                continue;
            }
            depth = (depth + s.matches('{').count() as i64 - s.matches('}').count() as i64).max(0);
            self.out.push(Line { file, no, text: line.trim_end().to_string() });
        }
        if let Some(t) = trace {
            t.push(cause(act, &conds));
        }
        if !stack.is_empty() {
            self.un.unclosed.push(format!("{name}: {} open", stack.len()));
        }
        let _ = top;
        Ok(())
    }
}

/// The Vyges implementation of the script commands (Tcl), run with the deck by the system's Tcl interpreter.
const TVF_RUNTIME: &str = include_str!("deck_tvf.tcl");

/// Stage 1 for a script file: run it with the system's Tcl interpreter (`VYGES_TCLSH`, else `tclsh` on PATH)
/// and the Vyges script commands, and return the rule text it wrote, line by line with the script file and
/// line that wrote it, and what the run could not do (each a problem with its place). The options map is the
/// run's environment, as the tool's own run reads its options from the environment. No interpreter: an
/// error that says so, never an empty deck.
pub fn run_script(path: &Path, env: &HashMap<String, String>) -> std::io::Result<(Vec<Line>, Vec<String>)> {
    run_script_placed(path, env).map(|(l, p)| (l, p.into_iter().map(|(_, p)| p).collect()))
}

/// A script problem with how many rule-text lines the script had written when it was reported.
type Placed = (usize, String);

/// [`run_script`], each problem placed (see [`Placed`]).
fn run_script_placed(path: &Path, env: &HashMap<String, String>) -> std::io::Result<(Vec<Line>, Vec<Placed>)> {
    let tclsh = std::env::var("VYGES_TCLSH").unwrap_or_else(|_| "tclsh".to_string());
    run_script_with(&tclsh, path, env)
}

/// The directive that leaves a script problem out, if any: a script problem reported after `k` rule-text
/// lines is in a switched-off part when the text is inactive
/// where it was reported (after line `k - 1`) and stays so through the next non-blank line the script wrote
/// (which carries the command's result, e.g. a `SETLAYER` line). Both, not one: a result kept in a variable
/// past an `#ENDIF` reaches the active side. Blank lines (a `VERBATIM` block's own line breaks) are skipped.
fn switched_off(trace: &[Option<String>], blank: &[bool], k: usize) -> Option<String> {
    let next = (k..blank.len()).find(|&j| !blank[j]);
    let here = trace.get(k)?.clone()?;
    next.is_none_or(|j| trace.get(j + 1).is_none_or(|a| a.is_some())).then_some(here)
}

fn run_script_with(tclsh: &str, path: &Path, env: &HashMap<String, String>) -> std::io::Result<(Vec<Line>, Vec<Placed>)> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    static RUNS: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!("vyges-deck-tvf-{}-{}", std::process::id(), RUNS.fetch_add(1, Ordering::Relaxed)));
    std::fs::create_dir_all(&dir)?;
    let (rt, out) = (dir.join("deck_tvf.tcl"), dir.join("out.txt"));
    std::fs::write(&rt, TVF_RUNTIME)?;
    let run = std::process::Command::new(tclsh)
        .arg(&rt)
        .arg(path)
        .arg(&out)
        .envs(env)
        .stdin(std::process::Stdio::null())
        .output();
    let result = match run {
        Err(e) => Err(std::io::Error::new(
            e.kind(),
            format!(
                "{}: a script deck (first line `#! tvf`) is a Tcl program and reading it needs a Tcl interpreter; `{tclsh}` could not be run ({e}); install tclsh or set VYGES_TCLSH",
                path.display()
            ),
        )),
        Ok(o) if !o.status.success() => Err(std::io::Error::other(format!(
            "{}: the script run failed ({}): {}",
            path.display(),
            o.status,
            String::from_utf8_lossy(&o.stderr).lines().last().unwrap_or("")
        ))),
        Ok(_) => std::fs::read(&out).map(|b| {
            let (mut lines, mut problems) = (Vec::new(), Vec::new());
            for rec in String::from_utf8_lossy(&b).lines() {
                let mut f = rec.splitn(4, '\t');
                let (Some(kind), Some(file), Some(no), Some(text)) = (f.next(), f.next(), f.next(), f.next()) else {
                    problems.push((lines.len(), format!("{}: script run record not read: {rec}", path.display())));
                    continue;
                };
                let no: usize = no.parse().unwrap_or(0);
                match kind {
                    "T" => lines.push(Line { file: file.to_string(), no, text: text.to_string() }),
                    _ => problems.push((lines.len(), format!("{file}:{no} {text}"))),
                }
            }
            (lines, problems)
        }),
    };
    let _ = std::fs::remove_dir_all(&dir);
    result
}

/// Cut one statement's text into tokens.
pub fn tokens(s: &str) -> Vec<Tok> {
    let b: Vec<char> = s.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        if c.is_whitespace() {
            i += 1;
        } else if c == '(' {
            out.push(Tok::Open);
            i += 1;
        } else if c == ')' {
            out.push(Tok::Close);
            i += 1;
        } else if c == '"' {
            let j = (i + 1..b.len()).find(|&j| b[j] == '"').unwrap_or(b.len());
            out.push(Tok::Str(b[i + 1..j].iter().collect()));
            i = j + 1;
        } else if c.is_ascii_digit() || (c == '.' && b.get(i + 1).is_some_and(char::is_ascii_digit)) {
            let mut j = i;
            while j < b.len() && (b[j].is_ascii_digit() || b[j] == '.') {
                j += 1;
            }
            // an exponent: 1e-3
            if j < b.len() && (b[j] == 'e' || b[j] == 'E') && b.get(j + 1).is_some_and(|d| d.is_ascii_digit() || *d == '-' || *d == '+') {
                j += 2;
                while j < b.len() && b[j].is_ascii_digit() {
                    j += 1;
                }
            }
            // a name that starts with a digit (`3PU_x`) is a word, not a number
            if j < b.len() && (b[j].is_ascii_alphabetic() || b[j] == '_') {
                let mut k = j;
                while k < b.len() && (b[k].is_ascii_alphanumeric() || b[k] == '_' || b[k] == '.') {
                    k += 1;
                }
                out.push(Tok::Word(b[i..k].iter().collect()));
                i = k;
                continue;
            }
            let t: String = b[i..j].iter().collect();
            out.push(t.parse::<f64>().map(Tok::Num).unwrap_or(Tok::Word(t)));
            i = j;
        } else if c.is_ascii_alphabetic() || c == '_' || c == '$' {
            let mut j = i + 1;
            while j < b.len() && (b[j].is_ascii_alphanumeric() || b[j] == '_' || b[j] == '.' || b[j] == ':') {
                j += 1;
            }
            out.push(Tok::Word(b[i..j].iter().collect()));
            i = j;
        } else {
            let two: String = b[i..(i + 2).min(b.len())].iter().collect();
            if ["==", "!=", "<=", ">=", "&&", "||"].contains(&two.as_str()) {
                out.push(Tok::Sym(two));
                i += 2;
            } else {
                out.push(Tok::Sym(c.to_string()));
                i += 1;
            }
        }
    }
    out
}

fn opens(s: &str) -> i64 {
    depth(s).0
}

/// Open parentheses and open square brackets of a statement's text, outside quoted strings.
fn depth(s: &str) -> (i64, i64) {
    let (mut p, mut b) = (0, 0);
    let mut in_str = false;
    for c in s.chars() {
        match c {
            '"' => in_str = !in_str,
            '(' if !in_str => p += 1,
            ')' if !in_str => p -= 1,
            '[' if !in_str => b += 1,
            ']' if !in_str => b -= 1,
            _ => {}
        }
    }
    (p, b)
}

/// Collect one statement starting at line `i`, joining lines while a parenthesis or a square bracket is open.
/// A line starting `}` ends an open parenthesis (it closes the enclosing block), but not an open bracket: a
/// property block `[ ... ]` holds its own braced `IF (...) { ... } ELSE { ... }` branches.
fn gather(lines: &[Line], i: &mut usize) -> (String, (String, usize)) {
    let at = (lines[*i].file.clone(), lines[*i].no);
    let mut s = lines[*i].text.trim().to_string();
    loop {
        let (p, b) = depth(&s);
        let Some(next) = lines.get(*i + 1).map(|l| l.text.trim()) else { break };
        // a line starting `[` is the property block of the statement before it (DEVICE, DFM PROPERTY,
        // NET AREA RATIO): no statement starts with a bracket
        // RECTANGLE ENCLOSURE writes its GOOD / BAD conditions on the lines after the operation (the deck
        // language's own layout for it); GOOD and BAD begin no statement, so such a line continues it
        let first = next.split_whitespace().next().unwrap_or("").to_ascii_uppercase();
        let cond = (first == "GOOD" || first == "BAD") && {
            let u = s.to_ascii_uppercase();
            u.contains("RECTANGLE ENC")
        };
        if !(b > 0 || (p > 0 && !next.starts_with('}')) || next.starts_with('[') || cond) {
            break;
        }
        *i += 1;
        s.push(' ');
        s.push_str(next);
    }
    *i += 1;
    (s, at)
}

/// The byte position of the brace that closes the block in a statement holding more `}` than `{`: the first
/// `}` where the running count goes below zero.
fn closing_brace(s: &str) -> Option<usize> {
    let mut n = 0i64;
    for (k, c) in s.char_indices() {
        match c {
            '{' => n += 1,
            '}' => {
                n -= 1;
                if n < 0 {
                    return Some(k);
                }
            }
            _ => {}
        }
    }
    None
}

/// A block body after its opener line: description lines (`@ ...`) and statements up to the matching `}`.
/// Returns (description, body, closed).
fn block_body(lines: &mut Vec<Line>, i: &mut usize) -> (Vec<String>, Vec<Vec<Tok>>, bool) {
    let (mut desc, mut body) = (Vec::new(), Vec::new());
    while *i < lines.len() {
        let t = lines[*i].text.trim();
        if t == "}" {
            *i += 1;
            return (desc, body, true);
        }
        if let Some(d) = t.strip_prefix('@') {
            desc.push(d.trim().to_string());
            *i += 1;
            continue;
        }
        let (raw, at) = gather(lines, i);
        // the block closes on this statement when it closes one brace more than it opens (`]}` after a
        // property block spanning lines, `X = A }`)
        let net: i64 = raw.chars().map(|c| match c {
            '{' => 1,
            '}' => -1,
            _ => 0,
        }).sum();
        let ended = net < 0 && raw.ends_with('}');
        // the block may close mid-line with a statement of the deck after the brace (`COPY A } NEXT ...`): the
        // part before the closing brace ends the body, the rest goes back as a line of its own
        if net < 0 && !ended {
            if let Some(cut) = closing_brace(&raw) {
                let (head, tail) = (raw[..cut].trim_end().to_string(), raw[cut + 1..].trim().to_string());
                if !head.is_empty() {
                    body.push(tokens(&head));
                }
                if !tail.is_empty() {
                    lines.insert(*i, Line { file: at.0, no: at.1, text: tail });
                }
                return (desc, body, true);
            }
        }
        let st = if ended { raw[..raw.len() - 1].trim_end().to_string() } else { raw };
        if !st.is_empty() {
            body.push(tokens(&st));
        }
        if ended {
            return (desc, body, true);
        }
    }
    (desc, body, false)
}

/// The rule-check opener `NAME {` (optionally followed by an `@` description on the same line).
/// What follows `NAME {` on its own line.
enum Rest {
    Nothing,
    Desc(String),
    /// A body statement on the opener line (and the rule may close on it too).
    Body(String),
}

/// A rule-check name: one word of letters, digits and `_.:-`.
fn rule_name(name: &str) -> bool {
    !name.is_empty() && name.chars().all(|c| c.is_ascii_alphanumeric() || "_.:-".contains(c))
}

fn rule_open(s: &str) -> Option<(String, Rest)> {
    let (name, rest) = s.split_once('{')?;
    let name = name.trim();
    if !rule_name(name) {
        return None;
    }
    let rest = rest.trim();
    Some((name.to_string(), match rest.strip_prefix('@') {
        _ if rest.is_empty() => Rest::Nothing,
        Some(d) => Rest::Desc(d.trim().to_string()),
        None => Rest::Body(rest.to_string()),
    }))
}

/// `DMACRO name params... {` (a body statement may follow the brace): name, parameters, the rest after `{`.
fn macro_open(s: &str) -> Option<(String, Vec<String>, String)> {
    let (head, rest) = s.split_once('{')?;
    let mut w = head.split_whitespace();
    if !w.next()?.eq_ignore_ascii_case("DMACRO") {
        return None;
    }
    let name = w.next()?.to_string();
    Some((name, w.map(String::from).collect(), rest.trim().to_string()))
}

/// Stage 2: the active lines cut into statements, rule checks and macro definitions.
pub fn statements(lines: &[Line]) -> (Vec<Stmt>, Vec<String>) {
    let mut lines = lines.to_vec();
    let lines = &mut lines;
    let mut out = Vec::new();
    let mut problems = Vec::new();
    let mut i = 0;
    while i < lines.len() {
        let s = lines[i].text.trim();
        if let Some((name, params, rest)) = macro_open(s) {
            let at = (lines[i].file.clone(), lines[i].no);
            i += 1;
            let (desc, body, closed) = match rest.strip_suffix('}') {
                Some(st) => (Vec::new(), if st.trim().is_empty() { Vec::new() } else { vec![tokens(st)] }, true),
                None => {
                    // a statement opened on the opener line (`{[` starting a property block) goes on in the lines
                    // after it: joined to the next line, read as one statement
                    let joined = !rest.trim().is_empty() && depth(&rest) != (0, 0) && i < lines.len();
                    if joined {
                        lines[i].text = format!("{} {}", rest.trim(), lines[i].text.trim());
                    }
                    let (d, mut b, c) = block_body(lines, &mut i);
                    if !rest.is_empty() && !joined {
                        b.insert(0, tokens(&rest));
                    }
                    (d, b, c)
                }
            };
            if !desc.is_empty() {
                problems.push(format!("{}:{} macro {name}: description lines in a macro body", at.0, at.1));
            }
            if !closed {
                problems.push(format!("{}:{} macro {name}: no closing brace", at.0, at.1));
            }
            out.push(Stmt::Macro { name, params, body, at });
            continue;
        }
        // `NAME {` on one line, or `NAME` alone with the brace opening the next line
        let next_brace = lines.get(i + 1).map(|l| l.text.trim()).filter(|n| rule_name(s) && n.starts_with('{'));
        let opener = match next_brace {
            Some(n) => rule_open(&format!("{s} {n}")).map(|o| (o, 2)),
            None => rule_open(s).map(|o| (o, 1)),
        };
        if let Some(((name, rest), used)) = opener {
            let at = (lines[i].file.clone(), lines[i].no);
            let mut desc: Vec<String> = Vec::new();
            let mut body = Vec::new();
            let mut closed = false;
            match rest {
                Rest::Nothing => {}
                Rest::Desc(d) => desc.push(d),
                Rest::Body(b) => {
                    let st = b.strip_suffix('}').map(str::trim_end);
                    closed = st.is_some();
                    let st = st.unwrap_or(&b);
                    if opens(st) != 0 {
                        problems.push(format!("{}:{} rule {name}: statement on the opener line spans lines", at.0, at.1));
                    }
                    if !st.is_empty() {
                        body.push(tokens(st));
                    }
                }
            }
            i += used;
            if !closed {
                let (d, b, c) = block_body(lines, &mut i);
                desc.extend(d);
                body.extend(b);
                closed = c;
            }
            if !closed {
                problems.push(format!("{}:{} rule {name}: no closing brace", at.0, at.1));
            }
            out.push(Stmt::Rule { name, desc, body, at });
            continue;
        }
        let (st, at) = gather(lines, &mut i);
        let (p, b) = depth(&st);
        if p != 0 {
            problems.push(format!("{}:{} unbalanced parentheses", at.0, at.1));
        }
        if b != 0 {
            problems.push(format!("{}:{} unbalanced square brackets", at.0, at.1));
        }
        let toks = tokens(&st);
        if let Some(Tok::Sym(h)) = toks.first().filter(|t| matches!(t, Tok::Sym(h) if ["[", "]", "{", "}"].contains(&h.as_str()))) {
            problems.push(format!("{}:{} statement starts with `{h}`: not a statement the reader knows", at.0, at.1));
        }
        out.push(Stmt::Plain { toks, at });
    }
    (out, problems)
}

/// The names an expression may use as operands: layers declared by `LAYER name ...`, derived layers (the left
/// side of `name = ...`, in the deck or inside any rule body), and `VARIABLE name value` numbers.
#[derive(Debug, Default, Clone)]
pub struct Symbols {
    pub layers: std::collections::HashSet<String>,
    pub variables: std::collections::HashSet<String>,
}

fn word(t: &Tok) -> Option<&str> {
    if let Tok::Word(w) = t { Some(w) } else { None }
}

/// Stage 3a: the operand names of the whole deck.
pub fn symbols(stmts: &[Stmt]) -> Symbols {
    let mut sy = Symbols::default();
    let mut take = |toks: &[Tok]| match (toks.first().and_then(word), toks.get(1)) {
        (Some(n), Some(Tok::Sym(e))) if e == "=" => {
            sy.layers.insert(n.to_string());
        }
        (Some(h), Some(Tok::Word(n))) if h.eq_ignore_ascii_case("LAYER") && !n.eq_ignore_ascii_case("MAP") => {
            sy.layers.insert(n.clone());
        }
        (Some(h), Some(Tok::Word(n))) if h.eq_ignore_ascii_case("VARIABLE") => {
            sy.variables.insert(n.clone());
        }
        _ => {}
    };
    for st in stmts {
        match st {
            Stmt::Plain { toks, .. } => take(toks),
            Stmt::Rule { body, .. } | Stmt::Macro { body, .. } => body.iter().for_each(|t| take(t)),
        }
    }
    // a macro whose body assigns to one of its parameters (`P_OUT = ...`) defines, at each CMACRO call, the
    // layer its argument names there
    let outputs: HashMap<&str, Vec<usize>> = stmts
        .iter()
        .filter_map(|st| {
            let Stmt::Macro { name, params, body, .. } = st else { return None };
            let outs: Vec<usize> = params
                .iter()
                .enumerate()
                .filter(|(_, p)| body.iter().any(|t| matches!((t.first(), t.get(1)), (Some(Tok::Word(w)), Some(Tok::Sym(e))) if w == *p && e == "=")))
                .map(|(i, _)| i)
                .collect();
            (!outs.is_empty()).then_some((name.as_str(), outs))
        })
        .collect();
    let calls = stmts.iter().flat_map(|st| match st {
        Stmt::Plain { toks, .. } => vec![&toks[..]],
        Stmt::Rule { body, .. } | Stmt::Macro { body, .. } => body.iter().map(|b| &b[..]).collect(),
    });
    for t in calls {
        if let (Some(Tok::Word(c)), Some(Tok::Word(m))) = (t.first(), t.get(1)) {
            if c.eq_ignore_ascii_case("CMACRO") {
                for &i in outputs.get(m.as_str()).into_iter().flatten() {
                    if let Some(Tok::Word(a)) = t.get(2 + i) {
                        sy.layers.insert(a.clone());
                    }
                }
            }
        }
    }
    sy
}

/// One item of an expression, classified by the symbol table rather than by a keyword list: a word that names
/// a layer is an operand, a word that names a variable is a value, and a run of any other words is one
/// keyword phrase (`NOT INSIDE`, `SINGULAR REGION`, `COIN INSIDE EDGE`).
#[derive(Debug, Clone, PartialEq)]
pub enum Item {
    Layer(String),
    Num(f64),
    Var(String),
    /// A quoted string (a cell or property name, or a layer named in quotes).
    Str(String),
    Words(Vec<String>),
    /// `<`, `<=`, `>`, `>=`, `==`, `!=`
    Cmp(String),
    /// A parenthesised sub-expression.
    Group(Vec<Item>),
    /// `[ ... ]` (edge and property brackets), kept as items.
    Bracket(Vec<Item>),
    /// Any other symbol (`,`, `+`, `-`, ...).
    Sym(String),
}

/// A keyword in its short spelling: the long and short spellings name the same operation (observed in public
/// decks and in a public translator's table).
fn canonical_word(w: &str) -> String {
    match w {
        "EXTERNAL" => "EXT",
        "INTERNAL" => "INT",
        "ENCLOSURE" => "ENC",
        "COINCIDENT" => "COIN",
        "PROJECTING" => "PROJ",
        "PARALLEL" => "PARA",
        "PERPENDICULAR" => "PERP",
        other => other,
    }
    .to_string()
}

/// Stage 3b: the items of one expression (tokens after `name =`, or a rule-body statement).
pub fn items(toks: &[Tok], sy: &Symbols) -> Vec<Item> {
    fn level(toks: &[Tok], i: &mut usize, sy: &Symbols, close: Option<&str>) -> Vec<Item> {
        let mut out: Vec<Item> = Vec::new();
        while *i < toks.len() {
            let t = &toks[*i];
            *i += 1;
            match t {
                Tok::Close if close == Some(")") => return out,
                Tok::Sym(c) if c == "]" && close == Some("]") => return out,
                Tok::Open => out.push(Item::Group(level(toks, i, sy, Some(")")))),
                Tok::Sym(c) if c == "[" => out.push(Item::Bracket(level(toks, i, sy, Some("]")))),
                Tok::Num(n) => out.push(Item::Num(*n)),
                Tok::Str(s) => out.push(Item::Str(s.clone())),
                Tok::Word(w) if sy.layers.contains(w) => out.push(Item::Layer(w.clone())),
                Tok::Word(w) if sy.variables.contains(w) => out.push(Item::Var(w.clone())),
                Tok::Word(w) => {
                    let k = canonical_word(&w.to_ascii_uppercase());
                    match out.last_mut() {
                        Some(Item::Words(run)) => run.push(k),
                        _ => out.push(Item::Words(vec![k])),
                    }
                }
                Tok::Sym(c) if ["<", "<=", ">", ">=", "==", "!="].contains(&c.as_str()) => out.push(Item::Cmp(c.clone())),
                Tok::Sym(c) => out.push(Item::Sym(c.clone())),
                Tok::Close => out.push(Item::Sym(")".into())), // unbalanced: kept visible
            }
        }
        out
    }
    let mut i = 0;
    level(toks, &mut i, sy, None)
}

/// The shape of an expression: layers as `L`, values as `n`, groups as `(..)` (their own shape inside).
pub fn signature(items: &[Item]) -> String {
    let mut v = Vec::new();
    for it in items {
        v.push(match it {
            Item::Layer(_) => "L".to_string(),
            Item::Num(_) | Item::Var(_) => "n".to_string(),
            Item::Str(_) => "s".to_string(),
            Item::Words(w) => w.join(" "),
            Item::Cmp(c) => c.clone(),
            Item::Group(g) => format!("({})", signature(g)),
            Item::Bracket(g) => format!("[{}]", signature(g)),
            Item::Sym(c) => c.clone(),
        });
    }
    v.join(" ")
}

/// A word that cannot be an operation keyword: it holds an underscore. (Keywords may hold digits, as
/// `CONVEX EDGE L ANGLE1 == 90 ANGLE2 == 90` shows, but none seen in the decks holds an underscore.)
fn name_like(w: &str) -> bool {
    w.contains('_')
}

/// What the undefined-name check reads of a statement: its label, expressions, local names and place.
type StmtView<'a> = (String, Vec<&'a [Tok]>, &'a [String], &'a (String, usize));

/// Stage 3c: names an expression uses that nothing defines. Expressions are the right side of an assignment
/// and each statement of a rule or macro body (a macro's parameters are defined inside it); a device property
/// block is not an expression. Only name-like words are judged (see [`name_like`]): a letters-only word is
/// indistinguishable from a keyword without a keyword list.
pub fn undefined(stmts: &[Stmt], sy: &Symbols) -> Vec<String> {
    let macros: std::collections::HashSet<&str> =
        stmts.iter().filter_map(|st| if let Stmt::Macro { name, .. } = st { Some(name.as_str()) } else { None }).collect();
    let expr = |toks: &[Tok], local: &[String], out: &mut Vec<String>| {
        if matches!(toks.first(), Some(Tok::Sym(b)) if b == "[") {
            return;
        }
        let body = match (toks.first(), toks.get(1)) {
            (Some(Tok::Word(_)), Some(Tok::Sym(e))) if e == "=" => &toks[2..],
            _ => toks,
        };
        // statements whose words are device, model, property, net or function names and tolerances, not layers:
        // TRACE PROPERTY, LVS ..., DFM FUNCTION definitions
        let head: Vec<String> = toks.iter().take(2).filter_map(|t| if let Tok::Word(w) = t { Some(w.to_ascii_uppercase()) } else { None }).collect();
        if matches!(head.first().map(String::as_str), Some("TRACE" | "LVS")) || head == ["DFM", "FUNCTION"] {
            return;
        }
        // after PRINT or RDB, the first word no symbol defines is the report file a DENSITY or NET AREA RATIO
        // writes; after NET (not NET AREA), words no symbol defines are net names (`NET L LVS_POWER_NAME`)
        let (mut file, mut nets) = (false, false);
        // a bracket of a device statement (LVS ..., DEVICE, TRACE PROPERTY) or one opening with PROPERTY holds a
        // property program: its names are properties and its own locals, not layers
        let device = matches!(body.first(), Some(Tok::Word(h)) if ["LVS", "DEVICE", "TRACE"].iter().any(|d| h.eq_ignore_ascii_case(d)));
        let (mut depth, mut skip_at) = (0usize, None::<usize>);
        for (k, t) in body.iter().enumerate() {
            match t {
                Tok::Sym(b) if b == "[" => {
                    depth += 1;
                    // a property program: in a device statement, opening with PROPERTY, or opening with an
                    // assignment `[ name = ... ]` (DFM PROPERTY's property definitions)
                    let program = device
                        || matches!(body.get(k + 1), Some(Tok::Word(p)) if p.eq_ignore_ascii_case("PROPERTY"))
                        || matches!((body.get(k + 1), body.get(k + 2)), (Some(Tok::Word(_)), Some(Tok::Sym(e))) if e == "=");
                    if skip_at.is_none() && program {
                        skip_at = Some(depth);
                    }
                    continue;
                }
                Tok::Sym(b) if b == "]" => {
                    if skip_at == Some(depth) {
                        skip_at = None;
                    }
                    depth = depth.saturating_sub(1);
                    continue;
                }
                _ => {}
            }
            if skip_at.is_some() {
                continue;
            }
            let Tok::Word(w) = t else { continue };
            let defined = sy.layers.contains(w) || sy.variables.contains(w) || macros.contains(w.as_str()) || local.contains(w);
            if w.eq_ignore_ascii_case("PRINT") || w.eq_ignore_ascii_case("RDB") {
                file = true;
                continue;
            }
            if w.eq_ignore_ascii_case("NET") {
                nets = !matches!(body.get(k + 1), Some(Tok::Word(a)) if a.eq_ignore_ascii_case("AREA"));
                continue;
            }
            if !defined && file {
                file = false;
                continue;
            }
            if name_like(w) && !defined && !nets && !out.contains(w) {
                out.push(w.clone());
            }
        }
    };
    let mut problems = Vec::new();
    for st in stmts {
        let (what, bodies, local, at): StmtView = match st {
            Stmt::Plain { toks, at } if matches!(toks.get(1), Some(Tok::Sym(e)) if e == "=") => (String::new(), vec![&toks[..]], &[], at),
            Stmt::Plain { .. } => continue,
            Stmt::Rule { name, body, at, .. } => (format!(" rule {name}"), body.iter().map(|b| &b[..]).collect(), &[], at),
            Stmt::Macro { name, params, body, at } => (format!(" macro {name}"), body.iter().map(|b| &b[..]).collect(), &params[..], at),
        };
        let mut names: Vec<String> = Vec::new();
        for b in bodies {
            expr(b, local, &mut names);
        }
        for n in names {
            problems.push(format!("{}:{}{what}: undefined name `{n}` (no LAYER, derived layer, VARIABLE or macro defines it)", at.0, at.1));
        }
    }
    problems
}

/// Split undefined-name findings into those whose name the options left out of the deck (defined only on
/// inactive lines) and the rest.
pub fn split_option_names(found: Vec<String>, inactive: &std::collections::BTreeSet<String>) -> (Vec<String>, Vec<String>) {
    found.into_iter().partition(|p| p.split('`').nth(1).is_some_and(|n| inactive.contains(n)))
}

/// The two stages in order.
pub fn read_deck(top: &Path, env: &HashMap<String, String>) -> std::io::Result<(Vec<Stmt>, Unsettled, Vec<String>)> {
    let (lines, un) = preprocess(top, env)?;
    let (stmts, problems) = statements(&lines);
    let mut problems = [un.script_problems.clone(), problems].concat();
    let mut un = un;
    let names = undefined(&stmts, &symbols(&stmts));
    let (opt, names) = split_option_names(names, &un.inactive_defs);
    un.option_names = opt;
    if un.encrypted.is_empty() {
        problems.extend(names);
    } else {
        un.maybe_encrypted_names = names;
    }
    Ok((stmts, un, problems))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Test-only printer: statements back to rule text, one statement per line, for the round-trip check.
    fn print(stmts: &[Stmt]) -> String {
        fn line(toks: &[Tok]) -> String {
            let w: Vec<String> = toks
                .iter()
                .map(|t| match t {
                    Tok::Word(w) => w.clone(),
                    Tok::Num(v) => format!("{v}"),
                    Tok::Str(s) => format!("\"{s}\""),
                    Tok::Open => "(".to_string(),
                    Tok::Close => ")".to_string(),
                    Tok::Sym(s) => s.clone(),
                })
                .collect();
            w.join(" ")
        }
        let mut out = String::new();
        for st in stmts {
            match st {
                Stmt::Plain { toks, .. } => out += &format!("{}\n", line(toks)),
                Stmt::Macro { name, params, body, .. } => {
                    out += &format!("DMACRO {name} {} {{\n", params.join(" "));
                    for b in body {
                        out += &format!("{}\n", line(b));
                    }
                    out += "}\n";
                }
                Stmt::Rule { name, desc, body, .. } => {
                    out += &format!("{name} {{\n");
                    for d in desc {
                        out += &format!("@ {d}\n");
                    }
                    for b in body {
                        out += &format!("{}\n", line(b));
                    }
                    out += "}\n";
                }
            }
        }
        out
    }

    /// A statement without its source position: rule name (None for a plain statement), description, bodies.
    type Shape<'a> = (Option<&'a str>, &'a [String], Vec<&'a [Tok]>);

    /// The statements without their source positions.
    fn shape(stmts: &[Stmt]) -> Vec<Shape<'_>> {
        stmts
            .iter()
            .map(|st| match st {
                Stmt::Plain { toks, .. } => (None, &[][..], vec![&toks[..]]),
                Stmt::Rule { name, desc, body, .. } => (Some(name.as_str()), &desc[..], body.iter().map(|b| &b[..]).collect()),
                Stmt::Macro { name, params, body, .. } => (Some(name.as_str()), &params[..], body.iter().map(|b| &b[..]).collect()),
            })
            .collect()
    }

    /// Read printed text back as statements.
    fn reread(text: &str) -> (Vec<Stmt>, Vec<String>) {
        let lines: Vec<Line> =
            text.lines().enumerate().map(|(i, t)| Line { file: "printed".into(), no: i + 1, text: t.to_string() }).collect();
        statements(&lines)
    }

    /// Rule: reading is lossless up to layout: parse -> print -> parse gives the same statements (names,
    /// descriptions, bodies, tokens), whatever the original's line breaks, comments and spacing.
    #[test]
    fn parse_print_parse_round_trip() {
        let top = deck(&[(
            "rt.cal",
            "LAYER M1 15\nLAYER M2 16\nLAYER MAP 15 DATATYPE == 2 1015 // a comment\nVARIABLE S 0.05\n\
             X = (M1 AND\n  (M1 NOT M2)) INTERACT \"q n\" /* block */\n\
             R.1 { @ first line\n @ second line\n EXT X < S ABUT < 90 SINGULAR\n Y = SIZE X BY -0.01\n AREA Y < 1e-3\n}\n\
             R.2 { INT X <= 0.1 OPPOSITE }\n3PU_a = X OR M1\n",
        )]);
        let (a, _, problems) = read_deck(&top, &HashMap::new()).unwrap();
        assert!(problems.is_empty(), "{problems:?}");
        assert_eq!(a.len(), 8, "{a:?}");
        let (b, problems) = reread(&print(&a));
        assert!(problems.is_empty(), "{problems:?}");
        assert_eq!(shape(&a), shape(&b), "printed:\n{}", print(&a));
    }

    /// The round trip over a whole deck, for a real deck on the machine (not in the repo):
    /// `DECK_ROUNDTRIP_TOP=top.cal [DECK_ROUNDTRIP_ENV=file of NAME=VALUE lines] cargo test -- --ignored`.
    #[test]
    #[ignore = "needs a deck on disk"]
    fn parse_print_parse_round_trip_on_a_deck() {
        let top = std::env::var("DECK_ROUNDTRIP_TOP").expect("DECK_ROUNDTRIP_TOP names the deck");
        let mut env = HashMap::new();
        if let Ok(f) = std::env::var("DECK_ROUNDTRIP_ENV") {
            for l in std::fs::read_to_string(f).unwrap().lines() {
                if let Some((k, v)) = l.split_once('=') {
                    env.insert(k.trim().to_string(), v.trim().to_string());
                }
            }
        }
        let (a, _, _) = read_deck(Path::new(&top), &env).unwrap();
        let (b, problems) = reread(&print(&a));
        assert!(problems.is_empty(), "{:?}", &problems[..problems.len().min(5)]);
        let (sa, sb) = (shape(&a), shape(&b));
        let first = sa.iter().zip(&sb).position(|(x, y)| x != y);
        assert!(sa.len() == sb.len() && first.is_none(), "{} vs {} statements; first differing {:?}", sa.len(), sb.len(),
            first.map(|i| (&sa[i], &sb[i])));
        eprintln!("round trip: {} statements equal", sa.len());
    }

    fn deck(files: &[(&str, &str)]) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("deck-test-{}-{}", std::process::id(), files[0].1.len()));
        std::fs::create_dir_all(&dir).unwrap();
        for (n, t) in files {
            std::fs::write(dir.join(n), t.replace("@DIR", dir.to_str().unwrap())).unwrap();
        }
        dir.join(files[0].0)
    }

    fn env(kv: &[(&str, &str)]) -> HashMap<String, String> {
        kv.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect()
    }

    fn rules(top: &Path, e: &HashMap<String, String>) -> Vec<String> {
        read_deck(top, e).unwrap().0.into_iter().filter_map(|s| if let Stmt::Rule { name, .. } = s { Some(name) } else { None }).collect()
    }

    /// Rule: `#IFDEF $OPT value` compares the option case-insensitively; `#ELSE` takes the other branch;
    /// nested blocks inside an inactive branch stay inactive whatever their own test says; an unset option
    /// tests false and is reported.
    #[test]
    fn conditionals_follow_options_and_nesting() {
        let top = deck(&[("top.cal", "#IFDEF $STACK a\nRA {\n}\n#ELSE\nRB {\n}\n#IFDEF $OTHER\nRX {\n}\n#ENDIF\n#ENDIF\n#IFNDEF $STACK\nRC {\n}\n#ENDIF\n")]);
        assert_eq!(rules(&top, &env(&[("STACK", "A")])), ["RA"], "value compare is case-insensitive");
        assert_eq!(rules(&top, &env(&[("STACK", "b"), ("OTHER", "1")])), ["RB", "RX"]);
        assert_eq!(rules(&top, &env(&[("STACK", "a"), ("OTHER", "1")])), ["RA"], "RX sits in the inactive #ELSE branch");
        let (_, un, _) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(un.unset_options.get("STACK"), Some(&2));
        // an #ELSE inside an inactive outer block stays inactive
        let t2 = deck(&[("t1b.cal", "#IFDEF $NO\n#IFDEF $ALSO_NO\nR1 {\n}\n#ELSE\nR2 {\n}\n#ENDIF\n#ENDIF\nR3 {\n}\n")]);
        assert_eq!(rules(&t2, &env(&[])), ["R3"], "R2's #ELSE sits under an inactive #IFDEF");
    }

    /// Rule: `#DEFINE` state set in one file is seen by the files included after it (include order), and
    /// `#UNDEFINE` clears it; `INCLUDE` expands `$NAME` from the environment.
    #[test]
    fn defines_carry_across_includes_in_order() {
        let top = deck(&[
            ("t2.cal", "#DEFINE FAST\nINCLUDE $D/a.cal\n#UNDEFINE FAST\nINCLUDE \"$D/a.cal\"\n"),
            ("a.cal", "#IFDEF FAST\nR1 {\n}\n#ELSE\nR2 {\n}\n#ENDIF\n"),
        ]);
        let d = top.parent().unwrap().to_str().unwrap().to_string();
        assert_eq!(rules(&top, &env(&[("D", &d)])), ["R1", "R2"]);
        let (_, un, _) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(un.missing_includes.len(), 2, "unexpanded $D: both includes reported missing");
    }

    /// Rule: comments go before anything else (a `{` in a comment opens nothing; `//` inside a string is text);
    /// a statement continues while a parenthesis is open; a rule body ends at its `}`; `@` lines are the
    /// description.
    #[test]
    fn statements_join_open_parens_and_bodies() {
        let top = deck(&[("t3.cal", "X = (A AND // {\n B)\nR1 { @ first\n  @ second\n  Y = A OR B\n  INT Y < 0.05 ABUT < 90 /* { */\n}\nLAYER M1 \"m1//x\" 10\n")]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 3);
        let Stmt::Plain { toks, .. } = &st[0] else { panic!() };
        assert_eq!(toks.len(), 7, "X = ( A AND B ): {toks:?}");
        let Stmt::Rule { name, desc, body, .. } = &st[1] else { panic!() };
        assert_eq!((name.as_str(), desc.len(), body.len()), ("R1", 2, 2));
        assert_eq!(body[1][3], Tok::Num(0.05));
        let Stmt::Plain { toks, .. } = &st[2] else { panic!() };
        assert_eq!(toks[2], Tok::Str("m1//x".into()), "a string keeps its //");
    }

    /// Rule: a RECTANGLE ENCLOSURE statement takes the GOOD / BAD lines after it (each begins with a keyword
    /// no statement starts with); a GOOD line after any other statement is not joined.
    #[test]
    fn rectangle_enclosure_good_lines_join() {
        let top = deck(&[("re.cal", "R1 {\n  X = RECTANGLE ENC A B ABUT<90 OUTSIDE ALSO\n  GOOD 0.01 OPPOSITE 0.04 OPPOSITE\n  good 0.02 0.02 0.02 0.02\n  Y = X OR A\n}\nZ = A OR B\nGOOD 1\n")]);
        let (st, _, _) = read_deck(&top, &env(&[])).unwrap();
        let Stmt::Rule { body, .. } = &st[0] else { panic!() };
        assert_eq!(body.len(), 2, "{body:?}");
        assert_eq!(body[0].len(), 21, "{:?}", body[0]);
        assert!(st.len() == 3, "{st:?}");
    }

    /// Rule: comment stripping walks characters, so non-ASCII text in a comment or string is kept or dropped
    /// whole (no byte-boundary panic).
    #[test]
    fn non_ascii_in_comments_and_strings() {
        let mut b = false;
        assert_eq!(strip_comments("A \"µm//\" // naïve {", &mut b), "A \"µm//\" ");
        assert_eq!(strip_comments("X /* é */ Y", &mut b), "X  Y");
    }

    /// Rule (from the decks; the tool runs a script deck and compiles the rule text it writes): a file whose
    /// first non-empty line is `#! tvf` is a Tcl program; its run writes the deck. RULECHECK writes `name {`,
    /// its body's statements and `}`; SETLAYER writes `name = expr`; OUTLAYER writes its words (a quoted word is
    /// rule text, not a string); `@` a description; VERBATIM its text as is, and directives in it act as in
    /// any file; the commands answer in lower case too; loops and conditions are Tcl's; the options map is the
    /// run's environment. Each rule keeps the script file and the line of the Tcl that wrote it.
    #[test]
    fn script_decks_are_run_and_read() {
        let top = deck(&[
            ("t5.cal", "INCLUDE $D/s.cal\nR1 {\n INT M1 < 1\n}\n"),
            (
                "s.cal",
                "\n#!  TVF\nnamespace import tvf::*\nVERBATIM {\n#DEFINE FAST\nLAYER M1 10\n}\n\
                 foreach i {1 2} {\n  RULECHECK R.$i {\n    @ spacing $i\n    SETLAYER X = M1 AND M1\n    OUTLAYER \"EXT X < 0.$i\"\n  }\n}\n\
                 if {$env(STACK) ne \"a\"} { RULECHECK R.no { OUTLAYER M1 } }\n\
                 rulecheck R.lc { setlayer Y = M1 NOT M1\n  OUTLAYER Y }\n\
                 VERBATIM {\n#IFDEF FAST\nR.v { INT M1 < 0.1 }\n#ENDIF\n}\nputs \"a transcript line, not rule text\"\n",
            ),
        ]);
        let d = top.parent().unwrap().to_str().unwrap().to_string();
        let (st, un, probs) = read_deck(&top, &env(&[("D", &d), ("STACK", "a")])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(un.scripts, ["s.cal"]);
        let names: Vec<(&str, &str, usize)> = st
            .iter()
            .filter_map(|s| if let Stmt::Rule { name, at, .. } = s { Some((name.as_str(), at.0.as_str(), at.1)) } else { None })
            .collect();
        assert_eq!(names, [("R.1", "s.cal", 9), ("R.2", "s.cal", 9), ("R.lc", "s.cal", 16), ("R.v", "s.cal", 20), ("R1", "t5.cal", 2)]);
        let Stmt::Rule { desc, body, .. } = &st[1] else { panic!("{:?}", st[1]) };
        assert_eq!(desc, &["spacing 1"]);
        assert_eq!(body[1], tokens("EXT X < 0.1"), "a quoted OUTLAYER word is rule text");
        assert!(matches!(&st[0], Stmt::Plain { toks, at } if toks[0] == Tok::Word("LAYER".into()) && at.1 == 6), "{:?}", st[0]);
        let (st, _, _) = read_deck(&top, &env(&[("D", &d), ("STACK", "b")])).unwrap();
        assert!(st.iter().any(|s| matches!(s, Stmt::Rule { name, .. } if name == "R.no")), "the option reaches the script");
    }

    /// Rule (from the tool's own expansion of a public script deck, compared line by line): `@` writes its
    /// words in Tcl list form, so a braced word keeps its braces and a lone bracket comes out quoted.
    #[test]
    fn script_description_words_in_list_form() {
        let top = deck(&[("t15.cal", "#! tvf\nnamespace import tvf::*\nRULECHECK A {\n@ inside the {SIZE x BY 2um} area \\[ a > 2 \\]\nOUTLAYER M1\n}\n")]);
        let (st, _, _) = read_deck(&top, &env(&[])).unwrap();
        let Stmt::Rule { desc, .. } = &st[0] else { panic!("{st:?}") };
        assert_eq!(desc, &["inside the {SIZE x BY 2um} area {[} a > 2 \\]"]);
    }

    /// Rule: what a script run cannot do is a problem with its place, never a silent gap: a command the
    /// reader does not have, a tool package, and a script error (the text written before it is still read).
    #[test]
    fn script_problems_have_places() {
        let top = deck(&[(
            "t12.cal",
            "#! tvf\nnamespace import tvf::*\nRULECHECK A { OUTLAYER \"INT M1 < 1\" }\nVENDOR_THING x\npackage require ToolPkg\nVERBATIM {LAYER M1 1}\nerror boom\nRULECHECK B { OUTLAYER M1 }\n",
        )]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(probs.len(), 3, "{probs:?}");
        assert!(probs[0].starts_with("t12.cal:4 ") && probs[0].contains("`VENDOR_THING`"), "{probs:?}");
        assert!(probs[1].starts_with("t12.cal:5 ") && probs[1].contains("`ToolPkg`"), "{probs:?}");
        assert!(probs[2].starts_with("t12.cal:7 ") && probs[2].contains("boom"), "{probs:?}");
        assert_eq!(st.len(), 2, "A and the LAYER statement, nothing after the error: {st:?}");
    }

    /// Rule: a script command the reader does not have, run while the rule text on both sides of it is in a
    /// switched-off part (`#IFDEF` false under the options given), is not a deck problem: its result cannot
    /// reach a rule. It is kept apart (counted), and with the option on it is a deck problem again. The shape
    /// is a foundry deck's optional device-measurement section: `#IFDEF` written by `VERBATIM`, a tool
    /// package, and derived layers set from that package's commands.
    #[test]
    fn script_problems_in_switched_off_text_are_set_apart() {
        let script = "#! tvf\nnamespace import tvf::*\nVERBATIM {LAYER M1 1}\nVERBATIM {\n#IFDEF $MEASURE_ON\n}\n\
                      package require ToolPkg\nSETLAYER m_end = [ tool::measure -base M1 ]\nVERBATIM {\n#ENDIF\n}\n\
                      VENDOR_THING x\nRULECHECK A { OUTLAYER M1 }\n";
        let top = deck(&[("t16.cal", script)]);
        let (_, un, probs) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(un.inactive_script_problems.len(), 2, "the package and its command: {:?}", un.inactive_script_problems);
        assert!(un.inactive_script_problems[0].starts_with("t16.cal:7 ") && un.inactive_script_problems[0].contains("`ToolPkg`"));
        assert!(un.inactive_script_problems.iter().all(|p| p.ends_with("(left out by #IFDEF $MEASURE_ON)")), "{:?}", un.inactive_script_problems);
        assert!(un.inactive_script_problems[1].starts_with("t16.cal:8 ") && un.inactive_script_problems[1].contains("`tool::measure`"));
        assert_eq!(probs.len(), 1, "only the command outside the switched-off part: {probs:?}");
        assert!(probs[0].starts_with("t16.cal:12 ") && probs[0].contains("`VENDOR_THING`"), "{probs:?}");
        let top = deck(&[("t16b.cal", script)]);
        let (_, un, probs) = read_deck(&top, &env(&[("MEASURE_ON", "1")])).unwrap();
        assert!(un.inactive_script_problems.is_empty(), "{:?}", un.inactive_script_problems);
        assert_eq!(probs.len(), 3, "switched on, all three are deck problems: {probs:?}");
        // a result kept in a variable and written after the `#ENDIF` does reach the rules: the command is
        // the last thing before the part ends, so it stays a deck problem
        let kept = "#! tvf\nnamespace import tvf::*\nVERBATIM {\n#IFDEF $MEASURE_ON\n}\nset w [ tool::width ]\n\
                    VERBATIM {\n#ENDIF\n}\nVERBATIM \"LAYER M1 1$w\"\n";
        let top = deck(&[("t16c.cal", kept)]);
        let (_, un, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(un.inactive_script_problems.is_empty(), "{:?}", un.inactive_script_problems);
        assert!(probs.len() == 1 && probs[0].starts_with("t16c.cal:6 ") && probs[0].contains("`tool::width`"), "{probs:?}");
        // the #ELSE branch of a true option is the part left out, and the message says so
        let other = "#! tvf\nnamespace import tvf::*\nVERBATIM {\n#IFDEF $MEASURE_ON\nLAYER M1 1\n#ELSE\n}\n\
                     package require ToolPkg\nVERBATIM {\nLAYER M1 2\n#ENDIF\n}\n";
        let top = deck(&[("t16d.cal", other)]);
        let (_, un, probs) = read_deck(&top, &env(&[("MEASURE_ON", "1")])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(un.inactive_script_problems.len(), 1, "{:?}", un.inactive_script_problems);
        assert!(un.inactive_script_problems[0].ends_with("(left out by #ELSE of #IFDEF $MEASURE_ON)"), "{:?}", un.inactive_script_problems);
    }

    /// Rule: without a Tcl interpreter a script deck is refused with an error that says so; it is never
    /// read as an empty deck.
    #[test]
    fn script_without_an_interpreter_is_refused() {
        let top = deck(&[("t13.cal", "#! tvf\nRULECHECK A { OUTLAYER M1 }\n")]);
        let e = run_script_with("/nonexistent/vyges-no-tclsh", &top, &env(&[])).unwrap_err();
        assert!(e.to_string().contains("needs a Tcl interpreter"), "{e}");
    }

    /// Rule (from usage; no spec is public): a word is an operand when the deck declares it as a layer, derives
    /// it (also inside a rule body), and a value when it is a VARIABLE; every other run of words is one keyword
    /// phrase; parentheses nest.
    #[test]
    fn items_classify_by_symbols() {
        let top = deck(&[("t6.cal", "LAYER M1 10\nVARIABLE S 0.05\nW = M1 NOT INSIDE (SIZE M1 BY S)\nR { X = M1 AND W\n EXT X M1 < S ABUT < 90 SINGULAR REGION }\n")]);
        let (st, _, _) = read_deck(&top, &env(&[])).unwrap();
        let sy = symbols(&st);
        let sig = |toks: &[Tok]| signature(&items(toks, &sy));
        let Stmt::Plain { toks, .. } = &st[2] else { panic!() };
        assert_eq!(sig(&toks[2..]), "L NOT INSIDE (SIZE L BY n)");
        let Stmt::Rule { body, .. } = &st[3] else { panic!() };
        assert_eq!(sig(&body[1]), "EXT L L < n ABUT < n SINGULAR REGION", "X is a rule-local layer");
        assert!(sy.layers.contains("X") && sy.variables.contains("S"));
        assert_eq!(sig(&crate::deck::tokens("external X M1 < S projecting > 0")), "EXT L L < n PROJ > n", "long spellings read as short");
    }

    /// Rule (from the decks: the LVS ERC checks of a public kit are written this way): a rule check's opening
    /// brace may stand on the line after its name; `NAME` alone followed by a line starting `{` opens the rule
    /// just as `NAME {` does, with the rest of the brace line read as on an opener line.
    #[test]
    fn rule_opener_brace_on_the_next_line() {
        let top = deck(&[("t7.cal", "X = A AND B\nerc_a\n{\n @ first\n X NOT C\n}\nerc_b\n{ @ second\n (A NOT B) NOT C\n}\n")]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 3, "{st:?}");
        let Stmt::Rule { name, desc, body, at } = &st[1] else { panic!("{:?}", st[1]) };
        assert_eq!((name.as_str(), desc.len(), body.len(), at.1), ("erc_a", 1, 1, 2));
        let Stmt::Rule { name, desc, body, .. } = &st[2] else { panic!("{:?}", st[2]) };
        assert_eq!((name.as_str(), desc[0].as_str(), body.len()), ("erc_b", "second", 1));
    }

    /// Rule: a statement cannot start with a bracket or a brace; one that does is text the reader did not
    /// take in (a body whose opener it missed) and is reported, never dropped silently. (A bracket line after
    /// a statement is that statement's property block; only one with no statement before it stands alone.)
    #[test]
    fn statements_starting_with_a_bracket_or_brace_are_problems() {
        let top = deck(&[("t8.cal", "[ PROPERTY W\n]\nX = A\n}\n{ Y = B }\n")]);
        let (_, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(probs.len(), 3, "`}}`, `[ ... ]` (joined while open) and `{{` each reported: {probs:?}");
        assert!(probs.iter().all(|p| p.contains("starts with")), "{probs:?}");
    }

    /// Rule: script global variables (set / exists / get) hold values for the run; the reader runs one deck, so
    /// a variable exists only once the deck sets it, and a deck testing one first takes its other branch.
    /// Invented names.
    #[test]
    fn script_global_variables() {
        let top = deck(&[("t14.cal", "#! tvf\nnamespace import tvf::*\nset A_W 1\nif { [ tvf::exists_global_variable G_ONE ] } { set A_W [ tvf::get_global_variable G_ONE ] }\ntvf::set_global_variable G_TWO 3\nif { [ tvf::exists_global_variable G_TWO ] } { VERBATIM \"LAYER L_[tvf::get_global_variable G_TWO] $A_W\" }\n")]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 1, "{st:?}");
        let Stmt::Plain { toks, .. } = &st[0] else { panic!("{:?}", st[0]) };
        assert_eq!(toks, &tokens("LAYER L_3 1"));
    }

    /// Rule (from the decks): a macro whose property block opens on the opener line (`DMACRO M p {[`) reads the
    /// block as one statement through to `]}`. Invented names.
    #[test]
    fn property_block_opening_on_the_macro_line() {
        let top = deck(&[("t22.cal", "LAYER A_1 1\nDMACRO M_P dev_a {[\n  PROPERTY w\n  w = PERIM_X(dev_a, dev_a) / 2\n]}\nX_1 = A_1 OR A_1\n")]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 3, "{st:?}");
    }

    /// Rule (from the decks): a rule check may close mid-line with a deck statement after its brace
    /// (`COPY A_1 } ERC SELECT CHECK R_ONE`); the statement after the brace is the deck's, not the rule's.
    /// Invented names.
    #[test]
    fn block_closing_mid_line() {
        let top = deck(&[("t21.cal", "LAYER A_1 1\nR_ONE {@ text\n COPY A_1 } X_1 = A_1 OR A_1\nY_1 = X_1 AND A_1\n")]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 4, "{st:?}");
    }

    /// Rule (from the decks): a macro whose body assigns to one of its parameters defines, at each CMACRO call,
    /// the layer its argument names. Invented names.
    #[test]
    fn cmacro_output_parameters_define_layers() {
        let top = deck(&[("t19.cal", "LAYER A_1 1\nDMACRO M_O p_in p_out {\n p_out = p_in OR p_in\n}\nCMACRO M_O A_1 B_OUT\nC_1 = B_OUT AND A_1\nCONNECT B_OUT A_1\n")]);
        let (_, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
    }

    /// Rule: a name defined only in a branch the options leave out is an option setting, not a deck problem:
    /// its uses are set apart. Invented names.
    #[test]
    fn names_defined_only_under_unset_options() {
        let top = deck(&[("t18.cal", "LAYER A_1 1\n#IFDEF $OPT_Z\nX_1 = A_1 OR A_1\n#ENDIF\nY_1 = X_1 AND A_1\nZ_1 = B_9 OR A_1\n")]);
        let (_, un, probs) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(probs.len(), 1, "{probs:?}");
        assert!(probs[0].contains("B_9"), "{probs:?}");
        assert_eq!(un.option_names.len(), 1, "{un:?}");
    }

    /// Rule (from the decks): a bracket opening with an assignment (`[ p_n = AREA(A_1) ]`, DFM PROPERTY's
    /// property definitions) is a property program: the name it assigns is a property, not a layer. Invented.
    #[test]
    fn bracket_assignments_are_property_programs() {
        let top = deck(&[("t17.cal", "LAYER A_1 1\nX_1 = DFM PROPERTY A_1 [ p_n = AREA(A_1) ]\n   [ q_n = p_n * 2 ]\nY_1 = INT [ B_9 ] < 0.1\n")]);
        let (_, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(probs.len(), 1, "{probs:?}");
        assert!(probs[0].contains("B_9"), "{probs:?}");
    }

    /// Rule: TRACE PROPERTY, LVS and DFM FUNCTION statements name devices, models, properties and tolerances,
    /// not layers; with encrypted blocks in the deck an undefined name may be defined in one, so it is set apart,
    /// not reported as a problem. Invented names.
    #[test]
    fn device_statements_and_names_hidden_by_encryption() {
        let top = deck(&[("t15.cal", "LAYER A_1 1\nDMACRO M_D dev_a {\nTRACE PROPERTY dev_a(m_x) l l TOL_V ABSOLUTE\n}\nLVS REDUCE dev_a(m_x) SERIES YES\nX_1 = A_1 OR B_9\n")]);
        let (_, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(probs.len(), 1, "{probs:?}");
        assert!(probs[0].contains("B_9"), "{probs:?}");
        let top = deck(&[("t16.cal", "LAYER A_1 1\n#DECRYPT 'zz\n#ENDCRYPT\nX_1 = A_1 OR B_9\n")]);
        let (_, un, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(un.maybe_encrypted_names.len(), 1, "{un:?}");
    }

    /// Rule: an encrypted block (`#DECRYPT` ... `#ENDCRYPT`) is readable only by the vendor tool: its lines
    /// are skipped and the block counted, not read as statements with unbalanced brackets. Invented payload.
    #[test]
    fn encrypted_blocks_are_counted_not_read() {
        let top = deck(&[("t13.cal", "LAYER A 1\n#DECRYPT 'x[(]9!\n![[(\"q\n(]]//*z\n#ENDCRYPT\nX = A OR A\n")]);
        let (st, un, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 2, "{st:?}");
        assert_eq!(un.encrypted.len(), 1, "{un:?}");
    }

    /// Rule (from the decks): a macro body may close on the line that ends a property block spanning lines
    /// (`]}`); the statements after it are the deck's again. Invented names.
    #[test]
    fn block_closes_after_a_property_block_on_its_last_line() {
        let top = deck(&[("t11.cal", "DMACRO P_A dev_a term_b rest_c {\n[\n   PROPERTY l, w\n   w = PERIM_CO( rest_c ,  term_b )\n   l = AREA( dev_a )/ w\n]}\nX_Y = A OR B\n")]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 2, "{st:?}");
    }

    /// Rule (from the decks): the bracket of a device statement (LVS PROPERTY / LVS REDUCE, DEVICE, TRACE
    /// PROPERTY), or a bracket opening with PROPERTY, holds a property program whose names are its own; a
    /// layer-expression bracket (`INT [ L ] ...`) is still checked. Invented names.
    #[test]
    fn property_programs_are_not_layer_expressions() {
        let top = deck(&[("t12.cal", "DMACRO P_B dev_t dev_n {\nLVS PROPERTY INITIALIZE dev_t(dev_n) [\n   property l, cpp\n   in_l = IN_VAL(l)\n   l = in_l\n]\nLVS REDUCE dev_t(dev_n) PARALLEL YES [ TOLERANCE p_la 0 ]\n}\nLAYER A_1 1\nX = INT [ A_1 ] < 0.1\nY = INT [ NO_SUCH ] < 0.1\n")]);
        let (_, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(probs.len(), 1, "{probs:?}");
        assert!(probs[0].contains("NO_SUCH"), "{probs:?}");
    }

    /// Rule (from the decks): `DMACRO name params... { body }` defines a macro: its body statements are layer
    /// operations or a device property block, read as statements of the macro, not of the deck.
    #[test]
    fn dmacro_is_read_as_a_macro() {
        let top = deck(&[("t9.cal", "DMACRO M_ENC LAY_A LAY_B D {\n X = LAY_A INSIDE EDGE LAY_B\n ENC LAY_A X < D\n}\n             DMACRO P_W seed sd {\n  [PROPERTY W,L\n  W = PERIM_CO(seed,sd)/2\n  L = AREA(seed)/W\n  ]\n}\nR { CMACRO M_ENC A B 0.1 }\n")]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 3, "{st:?}");
        let Stmt::Macro { name, params, body, at } = &st[0] else { panic!("{:?}", st[0]) };
        assert_eq!((name.as_str(), params.len(), body.len(), at.1), ("M_ENC", 3, 2, 1));
        let Stmt::Macro { name, body, .. } = &st[1] else { panic!("{:?}", st[1]) };
        assert_eq!((name.as_str(), body.len()), ("P_W", 1), "the property block is one statement");
        assert_eq!(body[0].first(), Some(&Tok::Sym("[".into())));
        let (b, problems) = reread(&print(&st));
        assert!(problems.is_empty(), "{problems:?}");
        assert_eq!(shape(&st), shape(&b));
    }

    /// Rule (from the decks): a DEVICE statement's property block `[ PROPERTY ... ]` may start on the next line
    /// and span lines, holding braced `IF (...) { ... } ELSE { ... }` branches; the whole block belongs to the
    /// DEVICE statement.
    #[test]
    fn device_property_block_on_following_lines() {
        let top = deck(&[("t10.cal", "DEVICE D(d1) dio A(POS) B(NEG)\n   [PROPERTY A, P\n   A = area(B)\n   IF (A == 0) {\n P = 0\n }ELSE{\n P = perimeter(B)\n }\n   ]\nZ = A OR B\n")]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 2, "{st:?}");
        let Stmt::Plain { toks, .. } = &st[0] else { panic!() };
        assert_eq!(toks.last(), Some(&Tok::Sym("]".into())));
    }

    /// Rule: a word in an expression that holds an underscore cannot be an operation keyword, so it
    /// names an operand; when no LAYER, derived layer, VARIABLE or macro parameter defines it, the reader reports
    /// it (an undefined layer would otherwise read as part of a keyword phrase and the rule go wrong silently).
    #[test]
    fn undefined_operand_names_are_problems() {
        let top = deck(&[("t11.cal", "LAYER PO_LS 10\nLAYER M1 11\nVARIABLE S_1 0.1\nR {\n X = AA_LS OR PO_LS\n EXT X < S_1 ABUT<90\n}\n             DMACRO E LAY_A D {\n ENC LAY_A M1 < D\n}\nY = M1 AND M2_X\n")]);
        let (_, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert_eq!(probs.len(), 2, "{probs:?}");
        assert!(probs[0].contains("t11.cal:4 rule R") && probs[0].contains("`AA_LS`"), "{probs:?}");
        assert!(probs[1].contains("t11.cal:11") && probs[1].contains("`M2_X`"), "{probs:?}");
    }

    /// Rule (from the decks): keywords may hold digits (`ANGLE1`, `ANGLE2` of CONVEX EDGE); the first word no
    /// symbol defines after PRINT (DENSITY, NET AREA RATIO) or RDB is a report file name; words after NET are
    /// net names (`NET L LVS_POWER_NAME`). None is an undefined name.
    #[test]
    fn keywords_with_digits_and_report_files_are_not_names() {
        let top = deck(&[(
            "t14.cal",
            "LAYER M1 1\nE = CONVEX EDGE M1 ANGLE1 == 90 ANGLE2 == 270\nD { DENSITY M1 < 0.2 WINDOW 100 PRINT dens_M1_D_1.log }\n\
             A { NET AREA RATIO M1 > 250\n RDB AR_1.rep M1 }\nLAYER A1_18 2\nB { NET AREA RATIO M1 > 1\n NET AREA RATIO PRINT A1_18 M1_18.rpt }\n\
             P = NET M1 LVS_POWER_NAME\nQ { M1 NOT NET VDD_A }\n",
        )]);
        let (_, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
    }

    /// Rule (from the decks and the tool's expansion of one): a property block `[ ... ]` starting on the line
    /// after its statement belongs to it, in a rule body (`NET AREA RATIO ... > n` then `[ AREA(a) / AREA(b) ]`)
    /// as at the top level (`X = DFM PROPERTY a` then `[ P = AREA(a) ]`).
    #[test]
    fn property_block_on_the_next_line_joins_its_statement() {
        let top = deck(&[(
            "t16.cal",
            "LAYER PO 1
LAYER GATE 2
AR_1 {
 NET AREA RATIO PO GATE > 250
 [ AREA(PO) / AREA(GATE) ]
 RDB AR_1.rep PO GATE
}
             X = DFM PROPERTY PO
  [ P = AREA(PO) ]
",
        )]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        let Stmt::Rule { body, .. } = &st[2] else { panic!("{st:?}") };
        assert_eq!(body.len(), 2, "{body:?}");
        assert_eq!(body[0].last(), Some(&Tok::Sym("]".into())));
        assert_eq!(st.len(), 4, "{st:?}");
    }

    /// Rule: a closing brace on the last body line ends the rule; a name starting with a digit is a word.
    #[test]
    fn tokens_and_inline_close() {
        let top = deck(&[("t4.cal", "LAYER 3PU_A 1\nR9 {\n  3PU_A NOT B }\nZ = C\n")]);
        let (st, _, probs) = read_deck(&top, &env(&[])).unwrap();
        assert!(probs.is_empty(), "{probs:?}");
        assert_eq!(st.len(), 3);
        let Stmt::Rule { body, .. } = &st[1] else { panic!() };
        assert_eq!(body[0], vec![Tok::Word("3PU_A".into()), Tok::Word("NOT".into()), Tok::Word("B".into())]);
    }
}

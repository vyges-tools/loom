//! What every Vyges waiver obeys, whatever it waives and whatever syntax its file is written in:
//! ONE waiver record ([`Record`]), one set of rules on it, and one report ([`Row`]) every tool
//! gives the same way. Only the input syntax differs per tool: `sdc_waivers` reads
//! `waive_finding`, the layout checker reads `waive_drc`; both produce [`Record`]s.
//!
//! A waiver file is plain Tcl, one command per waiver, so it travels with the scripts a flow
//! already sources. The rules:
//!
//! - **Reading**: commands are split as the SDC reader splits them, words by Tcl's rules for
//!   braces, quotes and backslashes ([`read_commands`]). A command that is not the tool's waiver
//!   command, has an option it does not know or one with no value, has no `-id`, or a date that is
//!   not a day of the calendar (`-expires`, `-approved_on`, `YYYY-MM-DD`; `2026-02-31` is refused)
//!   is **malformed**: reported, with why, and the other commands still apply.
//! - **Ids**: the first waiver of an id is used; a later one is a **duplicate**, reported.
//! - **What waives**: a waiver with a reason that is not past its `-expires` day (it applies
//!   through that day itself). One with no reason (**no-reason**) or past its day (**expired**)
//!   waives nothing, and says so when it would have.
//! - **Stale**: a waiver that matched nothing. The tool counts, per waiver, what it matched
//!   ([`Ledger::hit`]); one that matched nothing is reported, so a fix is not hidden by an old
//!   waiver.
//! - `-owner`, `-approved_by` and `-approved_on` record who decided; nothing here depends on them.

#![cfg_attr(not(test), deny(clippy::unwrap_used))]

use std::fmt;

/// A rectangle in microns, corners in any order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Region {
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
}

/// What a waiver covers.
#[derive(Debug, Clone, PartialEq)]
pub enum Scope {
    /// One constraint-lint finding, matched by `finding_id` only; `code` and `objects` are for the
    /// reader of the file.
    Sdc { finding_id: String, code: String, objects: Vec<String> },
    /// Layout-check results: of `rules` (`*`: every rule), touching `regions` (microns; in the
    /// coordinates of `cell` when it is given, at every placement of it), or the shapes drawn on
    /// `layer` (layer, datatype), or the cell's extent; neither: every result of the rules.
    Drc {
        rules: Vec<String>,
        cell: Option<String>,
        regions: Vec<Region>,
        layer: Option<(i16, i16)>,
    },
}

impl Scope {
    /// `sdc` or `drc`: the scope's kind, as the report names it.
    #[must_use]
    pub fn kind(&self) -> &'static str {
        match self {
            Scope::Sdc { .. } => "sdc",
            Scope::Drc { .. } => "drc",
        }
    }
}

/// One waiver, whatever file syntax it came from.
#[derive(Debug, Clone, PartialEq)]
pub struct Record {
    pub id: String,
    pub scope: Scope,
    pub reason: String,
    pub owner: Option<String>,
    pub approved_by: Option<String>,
    /// `YYYY-MM-DD`.
    pub approved_on: Option<String>,
    /// `YYYY-MM-DD`: the last day it applies.
    pub expires: Option<String>,
    /// The waiver file, as the tool names it (empty when read from text).
    pub source: String,
    /// The command's position in the file, from 1.
    pub index: usize,
}

/// What a waiver does on a given day.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub enum Verdict {
    Waives,
    NoReason,
    Expired,
}

impl Record {
    /// What every waiver must have to be read at all: an id, and dates that are days of the
    /// calendar.
    pub fn check(&self) -> Result<(), String> {
        if self.id.is_empty() {
            return Err("no `-id`".into());
        }
        for (opt, d) in [("-expires", &self.expires), ("-approved_on", &self.approved_on)] {
            if let Some(d) = d.as_deref().filter(|d| !is_date(d)) {
                return Err(format!("`{opt} {d}` is not a YYYY-MM-DD date"));
            }
        }
        Ok(())
    }

    /// The verdict on `today` (`YYYY-MM-DD`, UTC): no reason first, then the date.
    pub fn verdict(&self, today: &str) -> Verdict {
        if self.reason.trim().is_empty() {
            Verdict::NoReason
        } else if self.expires.as_deref().is_some_and(|e| today > e) {
            Verdict::Expired
        } else {
            Verdict::Waives
        }
    }
}

/// A command that is not a valid waiver: its position, its id when it is a waiver command (empty
/// when it has none), and why.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Malformed {
    pub index: usize,
    pub id: Option<String>,
    pub why: String,
}

impl fmt::Display for Malformed {
    /// `command 3 (W-0001): why`; `command 3 (no id): why`; `command 3: why` for another command.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.id.as_deref() {
            None => write!(f, "command {}: {}", self.index, self.why),
            Some("") => write!(f, "command {} (no id): {}", self.index, self.why),
            Some(id) => write!(f, "command {} ({id}): {}", self.index, self.why),
        }
    }
}

/// One report about the waivers, for a tool to give as a finding (a warning) of its own:
/// `waiver-malformed`, `waiver-duplicate`, `waiver-no-reason`, `waiver-expired`, `waiver-stale`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Note {
    pub code: &'static str,
    pub message: String,
}

/// One command read: its position, its options (in order, values as written, a repeated option
/// kept each time) and, when it is malformed, why.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Command {
    pub index: usize,
    pub options: Vec<(String, String)>,
    pub bad: Option<String>,
}

impl Command {
    /// The last value of option `name` (`-id`), as [`word`] reads it.
    #[must_use]
    pub fn last(&self, name: &str) -> Option<String> {
        self.options.iter().rev().find(|(k, _)| k == name).map(|(_, v)| word(v))
    }

    /// Every value of a repeatable option, as written.
    #[must_use]
    pub fn all(&self, name: &str) -> Vec<&str> {
        self.options.iter().filter(|(k, _)| k == name).map(|(_, v)| v.as_str()).collect()
    }
}

/// Read every command of a waiver file. A command named `name` is read as option/value pairs, each
/// option one of `allowed`; reading stops at the first option that is unknown or has no value, and
/// the command is marked bad with why (the options before it are kept, so its id can be named). A
/// command of another name is malformed: the second list.
#[must_use]
pub fn read_commands(text: &str, name: &str, allowed: &[&str]) -> (Vec<Command>, Vec<Malformed>) {
    let mut out = Vec::new();
    let mut other = Vec::new();
    for (k, cmd) in crate::sdc::logical_lines(text).iter().enumerate() {
        let index = k + 1;
        let toks = words(cmd);
        let Some(head) = toks.first() else { continue };
        if head != name {
            let why = format!("`{head}` is not `{name}`");
            other.push(Malformed { index, id: None, why });
            continue;
        }
        let mut c = Command { index, ..Command::default() };
        let mut i = 1;
        while i < toks.len() {
            let Some(v) = toks.get(i + 1) else {
                c.bad = Some(format!("`{}` has no value", toks[i]));
                break;
            };
            if !allowed.contains(&toks[i].as_str()) {
                c.bad = Some(format!("`{}` is not an option of `{name}`", toks[i]));
                break;
            }
            c.options.push((toks[i].clone(), v.clone()));
            i += 2;
        }
        out.push(c);
    }
    (out, other)
}

/// A waiver's status in the report.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Status {
    /// It waived `results` results.
    Applied { results: usize },
    /// It matched nothing.
    Stale,
    /// It matched `results` results and waived none: past its `-expires` day.
    Expired { results: usize },
    /// It matched `results` results and waived none: no reason.
    NoReason { results: usize },
    Malformed { why: String },
    /// Its id is used by an earlier waiver; it is not used.
    Duplicate,
}

impl Status {
    /// `applied`, `stale`, `expired`, `no-reason`, `malformed`, `duplicate`.
    #[must_use]
    pub fn tag(&self) -> &'static str {
        match self {
            Status::Applied { .. } => "applied",
            Status::Stale => "stale",
            Status::Expired { .. } => "expired",
            Status::NoReason { .. } => "no-reason",
            Status::Malformed { .. } => "malformed",
            Status::Duplicate => "duplicate",
        }
    }

    /// The results it waived (applied) or matched without waiving (expired, no-reason).
    #[must_use]
    pub fn results(&self) -> usize {
        match self {
            Status::Applied { results }
            | Status::Expired { results }
            | Status::NoReason { results } => *results,
            _ => 0,
        }
    }
}

/// One waiver in the report: the same shape from every tool.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Row {
    /// Empty for a malformed command with no id.
    pub id: String,
    /// `sdc`, `drc`.
    pub scope: &'static str,
    pub status: Status,
    pub source: String,
    /// The command's position in the file, from 1.
    pub index: usize,
}

impl Row {
    /// The row as a JSON object: `id`, `scope`, `status`, `results`, `why` (malformed only),
    /// `source`, `command`.
    #[must_use]
    pub fn to_json(&self) -> String {
        let why = match &self.status {
            Status::Malformed { why } => format!(",\"why\":{}", json_string(why)),
            _ => String::new(),
        };
        format!(
            "{{\"id\":{},\"scope\":\"{}\",\"status\":\"{}\",\"results\":{}{why},\"source\":{},\
             \"command\":{}}}",
            json_string(&self.id),
            self.scope,
            self.status.tag(),
            self.status.results(),
            json_string(&self.source),
            self.index
        )
    }
}

/// The report as a JSON array, one object per waiver ([`Row::to_json`]).
#[must_use]
pub fn report_json(rows: &[Row]) -> String {
    let objs: Vec<String> = rows.iter().map(Row::to_json).collect();
    format!("[{}]", objs.join(","))
}

/// `s` as a JSON string, quotes included.
#[must_use]
pub fn json_string(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out += "\\\"",
            '\\' => out += "\\\\",
            '\n' => out += "\\n",
            '\r' => out += "\\r",
            '\t' => out += "\\t",
            c if (c as u32) < 0x20 => out += &format!("\\u{:04x}", c as u32),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// A tool's waivers being applied: the records to use (the first of each id), the duplicates and
/// malformed commands, and per usable record how many results it matched.
#[derive(Debug, Clone)]
pub struct Ledger<'r> {
    pub records: &'r [Record],
    /// Positions in `records` of the waivers used, in file order.
    pub usable: Vec<usize>,
    /// Positions in `records` of later waivers of an id used before.
    pub duplicates: Vec<usize>,
    pub malformed: Vec<Malformed>,
    /// The scope kind a malformed command is reported under.
    pub kind: &'static str,
    pub source: String,
    today: String,
    counts: Vec<usize>,
    first: Vec<usize>,
}

impl<'r> Ledger<'r> {
    /// `records` as read, the `malformed` commands of the same file, the scope `kind` the file is
    /// for, and the day (`YYYY-MM-DD`, UTC) the expiry dates are compared with.
    #[must_use]
    pub fn new(
        records: &'r [Record],
        malformed: Vec<Malformed>,
        kind: &'static str,
        source: &str,
        today: &str,
    ) -> Ledger<'r> {
        let (mut usable, mut duplicates) = (Vec::new(), Vec::new());
        for (k, r) in records.iter().enumerate() {
            if usable.iter().any(|&u: &usize| records[u].id == r.id) {
                duplicates.push(k);
            } else {
                usable.push(k);
            }
        }
        let n = usable.len();
        Ledger {
            records,
            usable,
            duplicates,
            malformed,
            kind,
            source: source.to_string(),
            today: today.to_string(),
            counts: vec![0; n],
            first: Vec::new(),
        }
    }

    /// The `k`-th usable record.
    #[must_use]
    pub fn record(&self, k: usize) -> &'r Record {
        &self.records[self.usable[k]]
    }

    /// The `k`-th usable record matched one more result; whether it waives it.
    pub fn hit(&mut self, k: usize) -> bool {
        if self.counts[k] == 0 {
            self.first.push(k);
        }
        self.counts[k] += 1;
        self.record(k).verdict(&self.today) == Verdict::Waives
    }

    /// How many results the `k`-th usable record matched.
    #[must_use]
    pub fn hits(&self, k: usize) -> usize {
        self.counts[k]
    }

    /// The reports, in this order: malformed commands; duplicates; per waiver that matched, in
    /// the order they first matched, no-reason or expired when it waived nothing; per waiver that
    /// matched nothing, in file order, stale. `noun` names a result (`finding`, `result`).
    #[must_use]
    pub fn notes(&self, noun: &str) -> Vec<Note> {
        let mut out = Vec::new();
        for m in &self.malformed {
            let message = format!("waiver file {m}; it waives nothing");
            out.push(Note { code: "waiver-malformed", message });
        }
        for &d in &self.duplicates {
            let r = &self.records[d];
            let message = format!(
                "waiver `{}` (command {}) repeats an earlier waiver of the same id; only the first \
                 is used",
                r.id, r.index
            );
            out.push(Note { code: "waiver-duplicate", message });
        }
        for &k in &self.first {
            let r = self.record(k);
            match r.verdict(&self.today) {
                Verdict::NoReason => out.push(Note {
                    code: "waiver-no-reason",
                    message: format!("waiver `{}` has no -reason, so it waives nothing", r.id),
                }),
                Verdict::Expired => out.push(Note {
                    code: "waiver-expired",
                    message: format!(
                        "waiver `{}` expired on {}, so it waives nothing",
                        r.id,
                        r.expires.as_deref().unwrap_or("")
                    ),
                }),
                Verdict::Waives => {}
            }
        }
        for k in 0..self.usable.len() {
            if self.counts[k] == 0 {
                let r = self.record(k);
                let message = format!(
                    "waiver `{}` (command {}) matches no {noun}: what it waived was fixed or has \
                     changed",
                    r.id, r.index
                );
                out.push(Note { code: "waiver-stale", message });
            }
        }
        out
    }

    /// The report: one row per command of the file, in file order.
    #[must_use]
    pub fn report(&self) -> Vec<Row> {
        let mut rows = Vec::new();
        for (k, &u) in self.usable.iter().enumerate() {
            let r = &self.records[u];
            let results = self.counts[k];
            let status = match r.verdict(&self.today) {
                _ if results == 0 => Status::Stale,
                Verdict::Waives => Status::Applied { results },
                Verdict::Expired => Status::Expired { results },
                Verdict::NoReason => Status::NoReason { results },
            };
            rows.push(self.row(r, status));
        }
        for &d in &self.duplicates {
            rows.push(self.row(&self.records[d], Status::Duplicate));
        }
        for m in &self.malformed {
            rows.push(Row {
                id: m.id.clone().unwrap_or_default(),
                scope: self.kind,
                status: Status::Malformed { why: m.why.clone() },
                source: self.source.clone(),
                index: m.index,
            });
        }
        rows.sort_by_key(|r| r.index);
        rows
    }

    fn row(&self, r: &Record, status: Status) -> Row {
        let source = if r.source.is_empty() { self.source.clone() } else { r.source.clone() };
        Row { id: r.id.clone(), scope: r.scope.kind(), status, source, index: r.index }
    }
}

/// One command's words, by Tcl's rules: a braced word runs to its matching brace (a
/// backslash-escaped brace does not count) and keeps its text as written; a quoted word runs to
/// the next unescaped quote; any other word runs to a blank. Brackets are not run: they are text.
#[must_use]
pub fn words(cmd: &str) -> Vec<String> {
    let cs: Vec<char> = cmd.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < cs.len() {
        if cs[i].is_whitespace() {
            i += 1;
            continue;
        }
        let mut w = String::new();
        match cs[i] {
            '{' => {
                let mut depth = 1;
                i += 1;
                while i < cs.len() {
                    match cs[i] {
                        '\\' if i + 1 < cs.len() => {
                            w.push(cs[i]);
                            w.push(cs[i + 1]);
                            i += 2;
                            continue;
                        }
                        '{' => depth += 1,
                        '}' => {
                            depth -= 1;
                            if depth == 0 {
                                break;
                            }
                        }
                        _ => {}
                    }
                    w.push(cs[i]);
                    i += 1;
                }
                i += 1;
            }
            '"' => {
                i += 1;
                while i < cs.len() && cs[i] != '"' {
                    if cs[i] == '\\' && i + 1 < cs.len() {
                        w.push(cs[i]);
                        i += 1;
                    }
                    w.push(cs[i]);
                    i += 1;
                }
                i += 1;
            }
            _ => {
                while i < cs.len() && !cs[i].is_whitespace() {
                    w.push(cs[i]);
                    i += 1;
                }
            }
        }
        out.push(w);
    }
    out
}

/// A word's text with the escapes a writer puts in a braced word undone (`\{`, `\}`, `\\`).
#[must_use]
pub fn word(t: &str) -> String {
    let mut out = String::new();
    let mut cs = t.chars().peekable();
    while let Some(c) = cs.next() {
        match (c, cs.peek()) {
            ('\\', Some('{' | '}' | '\\')) => out.extend(cs.next()),
            _ => out.push(c),
        }
    }
    out
}

/// The elements of a Tcl list, each as [`words`] reads it.
#[must_use]
pub fn list(t: &str) -> Vec<String> {
    words(t).iter().map(|x| word(x)).collect()
}

/// `YYYY-MM-DD` and a day the calendar has (`2026-02-31` is refused; leap years count).
#[must_use]
pub fn is_date(s: &str) -> bool {
    let b = s.as_bytes();
    let digits = |r: std::ops::Range<usize>| b[r].iter().all(u8::is_ascii_digit);
    if b.len() != 10 || b[4] != b'-' || b[7] != b'-' {
        return false;
    }
    if !digits(0..4) || !digits(5..7) || !digits(8..10) {
        return false;
    }
    let num = |r: std::ops::Range<usize>| s[r].parse::<u32>().unwrap_or(0);
    let (y, m, d) = (num(0..4), num(5..7), num(8..10));
    let leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    let days = match m {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if leap => 29,
        2 => 28,
        _ => return false,
    };
    (1..=days).contains(&d)
}

/// Today's date in UTC, `YYYY-MM-DD`: what `-expires` is compared with.
#[must_use]
pub fn utc_today() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    civil(i64::try_from(secs / 86_400).unwrap_or(0))
}

/// The civil date of a day count since 1970-01-01 (the proleptic Gregorian calendar's
/// days-to-civil conversion).
#[must_use]
pub fn civil(days: i64) -> String {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!("{y:04}-{m:02}-{d:02}")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rec(id: &str, reason: &str, expires: Option<&str>, index: usize) -> Record {
        Record {
            id: id.into(),
            scope: Scope::Drc { rules: vec!["*".into()], cell: None, regions: vec![], layer: None },
            reason: reason.into(),
            owner: None,
            approved_by: None,
            approved_on: None,
            expires: expires.map(Into::into),
            source: String::new(),
            index,
        }
    }

    /// Rule: a date is `YYYY-MM-DD` and a day the calendar has; the pattern alone would let
    /// 2026-02-31 through. Leap years: 2024-02-29 and 2000-02-29 are days, 2026-02-29 and
    /// 2100-02-29 are not.
    #[test]
    fn a_day_the_calendar_lacks_is_not_a_date() {
        for ok in ["2024-02-29", "2000-02-29", "2026-12-31", "2026-04-30", "2026-01-01"] {
            assert!(is_date(ok), "{ok}");
        }
        for bad in ["2026-02-31", "2026-02-29", "2100-02-29", "2026-04-31", "2026-13-01",
            "2026-00-10", "2026-01-00", "2026-1-01", "tomorrow", "2026/01/01"]
        {
            assert!(!is_date(bad), "{bad}");
        }
    }

    /// Rule: a waiver is read only with an id, and with each date (`-expires`, `-approved_on`) a
    /// day of the calendar.
    #[test]
    fn a_waiver_needs_an_id_and_real_dates() {
        assert_eq!(rec("", "r", None, 1).check(), Err("no `-id`".into()));
        assert!(rec("a", "r", Some("2027-06-30"), 1).check().is_ok());
        let e = rec("a", "r", Some("2026-02-31"), 1).check().unwrap_err();
        assert_eq!(e, "`-expires 2026-02-31` is not a YYYY-MM-DD date");
        let mut x = rec("a", "r", None, 1);
        x.approved_on = Some("2026-13-01".into());
        assert!(x.check().unwrap_err().contains("-approved_on"), "{x:?}");
    }

    /// Rule: a waiver with no reason (blanks are none) waives nothing; nor one past its
    /// `-expires` day; through that day itself it waives.
    #[test]
    fn no_reason_or_past_its_day_waives_nothing() {
        assert_eq!(rec("a", "  ", None, 1).verdict("2026-01-01"), Verdict::NoReason);
        assert_eq!(rec("a", "", Some("2020-01-01"), 1).verdict("2026-01-01"), Verdict::NoReason);
        let dated = rec("a", "ok", Some("2026-11-06"), 1);
        assert_eq!(dated.verdict("2026-11-06"), Verdict::Waives);
        assert_eq!(dated.verdict("2026-11-07"), Verdict::Expired);
        assert_eq!(rec("a", "ok", None, 1).verdict("2999-12-31"), Verdict::Waives);
    }

    /// Rule: the first waiver of an id is used; each later one is a duplicate, reported and
    /// not used.
    #[test]
    fn a_repeated_id_is_a_duplicate_and_the_first_is_used() {
        let rs = [rec("a", "1", None, 1), rec("b", "2", None, 2), rec("a", "3", None, 3)];
        let l = Ledger::new(&rs, vec![], "drc", "w.tcl", "2026-01-01");
        let got: Vec<&str> = (0..l.usable.len()).map(|k| l.record(k).reason.as_str()).collect();
        assert_eq!(got, ["1", "2"]);
        assert_eq!(l.duplicates, [2]);
        let n = l.notes("result");
        assert_eq!(n[0].code, "waiver-duplicate");
        assert!(n[0].message.contains("(command 3)"), "{n:?}");
    }

    /// Rule: a waiver that matched nothing is stale; one that matched but has no reason or has
    /// expired waives nothing and says so (in the order the waivers first matched), and is not
    /// stale; malformed commands are reported first, and the rest still apply.
    #[test]
    fn the_ledger_reports_stale_no_reason_expired_and_malformed() {
        let rs = [rec("a", "ok", None, 1), rec("b", "", None, 2),
            rec("c", "ok", Some("2020-01-01"), 3), rec("d", "ok", None, 4)];
        let bad = vec![Malformed { index: 5, id: Some(String::new()), why: "no `-id`".into() }];
        let mut l = Ledger::new(&rs, bad, "drc", "w.tcl", "2026-11-07");
        assert!(!l.hit(2), "expired: matched, not waived");
        assert!(l.hit(0));
        assert!(!l.hit(1), "no reason: matched, not waived");
        assert!(!l.hit(1), "a second match is reported once, not twice");
        assert!(l.hit(0));
        assert_eq!((l.hits(0), l.hits(3)), (2, 0));
        let n = l.notes("result");
        let codes: Vec<&str> = n.iter().map(|x| x.code).collect();
        let want = ["waiver-malformed", "waiver-expired", "waiver-no-reason", "waiver-stale"];
        assert_eq!(codes, want);
        assert_eq!(n[0].message, "waiver file command 5 (no id): no `-id`; it waives nothing");
        assert!(n[3].message.contains("`d` (command 4) matches no result"), "{n:?}");
    }

    /// Rule: the report has one row per command, in file order, the same shape from every tool:
    /// id, scope kind, status (applied with the results it waived, stale, expired or no-reason
    /// with what it matched, malformed with why, duplicate), source and position.
    #[test]
    fn the_report_has_one_row_per_command_in_file_order() {
        let mut s = rec("s", "ok", None, 2);
        let finding_id = "x:000000000000".into();
        s.scope = Scope::Sdc { finding_id, code: "x".into(), objects: vec![] };
        let rs = [rec("a", "ok", None, 1), s, rec("c", "", None, 4), rec("a", "ok", None, 5),
            rec("e", "ok", None, 6)];
        let bad = vec![Malformed { index: 3, id: None, why: "`set` is not `waive_drc`".into() }];
        let mut l = Ledger::new(&rs, bad, "drc", "w.tcl", "2026-11-07");
        let _ = l.hit(0);
        let _ = l.hit(0);
        let _ = l.hit(1);
        let _ = l.hit(2);
        let rows = l.report();
        let shape = |r: &Row| (r.id.clone(), r.scope, r.status.tag(), r.status.results(), r.index);
        let got: Vec<(String, &str, &str, usize, usize)> = rows.iter().map(shape).collect();
        let got: Vec<(&str, &str, &str, usize, usize)> =
            got.iter().map(|g| (g.0.as_str(), g.1, g.2, g.3, g.4)).collect();
        assert_eq!(got, [("a", "drc", "applied", 2, 1), ("s", "sdc", "applied", 1, 2),
            ("", "drc", "malformed", 0, 3), ("c", "drc", "no-reason", 1, 4),
            ("a", "drc", "duplicate", 0, 5), ("e", "drc", "stale", 0, 6)]);
        assert_eq!(rows[2].to_json(), "{\"id\":\"\",\"scope\":\"drc\",\"status\":\"malformed\",\
            \"results\":0,\"why\":\"`set` is not `waive_drc`\",\"source\":\"w.tcl\",\
            \"command\":3}");
        let back = crate::json::parse(&report_json(&rows)).unwrap();
        assert_eq!(back.as_array().map(Vec::len), Some(6));
    }

    /// Rule: commands are read by Tcl's rules; a command of another name is malformed; an unknown
    /// option, or one with no value, marks the command bad while the options before it are kept;
    /// a repeated option is kept each time and the last value is the one a single option reads.
    #[test]
    fn commands_are_read_by_tcl_rules() {
        let text = "# a comment\n\
            waive_x -id {A 1} -rule {r1 r2} \\\n    -region {0 0 1 1} -region {2 2 3 3}\n\
            set x 1\n\
            waive_x -id B -size 3\n\
            waive_x -id C -rule\n\
            waive_x -id D -id E\n";
        let (cs, other) = read_commands(text, "waive_x", &["-id", "-rule", "-region"]);
        assert_eq!(other.len(), 1);
        assert_eq!(other[0].to_string(), "command 2: `set` is not `waive_x`");
        assert_eq!(cs.len(), 4);
        assert_eq!(cs[0].last("-id").as_deref(), Some("A 1"));
        assert_eq!(list(&cs[0].last("-rule").unwrap_or_default()), ["r1", "r2"]);
        assert_eq!(cs[0].all("-region"), ["0 0 1 1", "2 2 3 3"]);
        assert_eq!(cs[0].bad, None);
        assert_eq!(cs[1].bad.as_deref(), Some("`-size` is not an option of `waive_x`"));
        assert_eq!(cs[1].last("-id").as_deref(), Some("B"));
        assert_eq!(cs[2].bad.as_deref(), Some("`-rule` has no value"));
        assert_eq!(cs[3].last("-id").as_deref(), Some("E"));
        let m = Malformed { index: 4, id: Some("W-1".into()), why: "x".into() };
        assert_eq!(m.to_string(), "command 4 (W-1): x");
    }

    /// Rule: an escaped brace in a braced word does not nest, and reads back without its
    /// backslash.
    #[test]
    fn an_escaped_brace_does_not_nest() {
        assert_eq!(words("a {b \\} c} d"), ["a", "b \\} c", "d"]);
        assert_eq!(word("b \\} c \\\\"), "b } c \\");
        assert_eq!(words("x \"q \\\" r\" y"), ["x", "q \\\" r", "y"]);
    }

    /// Rule: a string written by `json_string` reads back as itself.
    #[test]
    fn a_written_string_reads_back() {
        let s = "a \"q\" \\ b\nc\td\u{1}é";
        assert_eq!(json_string("\t\n"), "\"\\t\\n\"", "control characters are escaped");
        match crate::json::parse(&json_string(s)).unwrap() {
            crate::json::Value::Str(back) => assert_eq!(back, s),
            v => panic!("{v:?}"),
        }
    }

    /// Rule: the civil date of a day count, leap days included.
    #[test]
    fn the_civil_date_of_a_day_count() {
        assert_eq!(civil(0), "1970-01-01");
        assert_eq!(civil(19_782), "2024-02-29");
        assert_eq!(civil(19_783), "2024-03-01");
        assert_eq!(civil(-1), "1969-12-31");
        assert!(is_date(&utc_today()));
    }
}

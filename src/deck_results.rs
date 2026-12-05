//! Reader for the plain-text results database a rule-deck run writes: per rule check, its counts, its
//! description lines and its results (polygons or edge pairs), so a run's results can be compared, check by
//! check, with another engine's.
//!
//! Layout, as observed in result files:
//!
//! ```text
//! TOP 1000                      top cell, database units per micron
//! R.1                           a rule check
//! 2 2 1 <date>                  results found, results before any filtering, description line count, date
//! description line
//! p 1 4                         result 1: a polygon of 4 vertices
//! CN TOP c 1 0 0 1 0 0 0        optional property lines (here: the cell the result is in)
//! 0 0                           x y, one line per vertex
//! ...
//! e 2 2                         result 2: 2 edges
//! 0 0 100 0                     x1 y1 x2 y2, one line per edge
//! ```
//!
//! A check's first count can exceed the results listed (a run caps the results it writes), so both are
//! kept. A malformed line is reported with its line number and the reader goes on with the next result.

#![cfg_attr(not(test), deny(clippy::unwrap_used))]

/// One result of a check.
#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    /// A polygon, its vertices in database units.
    Polygon(Vec<(i64, i64)>),
    /// Edges, each `(x1, y1, x2, y2)` in database units (an edge pair is two of them).
    Edges(Vec<[i64; 4]>),
}

/// One listed result.
#[derive(Debug, Clone, PartialEq)]
pub struct Item {
    pub ordinal: usize,
    pub shape: Shape,
    /// Property lines between the result's header and its coordinates, as written.
    pub props: Vec<String>,
}

/// One rule check.
#[derive(Debug, Clone, PartialEq)]
pub struct Check {
    pub name: String,
    /// The number of results the run found (the first count).
    pub count: usize,
    /// The second count, as written.
    pub original: usize,
    pub text: Vec<String>,
    /// The results listed (may be fewer than `count`).
    pub items: Vec<Item>,
    /// The line the check starts on (1-based).
    pub line: usize,
}

/// A whole results database.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Results {
    pub top: String,
    /// Database units per micron.
    pub precision: f64,
    pub checks: Vec<Check>,
}

/// A result header: `p n k` or `e n k`.
fn header(l: &str) -> Option<(char, usize, usize)> {
    let t: Vec<&str> = l.split_whitespace().collect();
    if t.len() != 3 {
        return None;
    }
    let kind = match t[0] {
        "p" => 'p',
        "e" => 'e',
        _ => return None,
    };
    Some((kind, t[1].parse().ok()?, t[2].parse().ok()?))
}

/// A line of exactly `n` integers.
fn ints(l: &str, n: usize) -> Option<Vec<i64>> {
    let v: Option<Vec<i64>> = l.split_whitespace().map(|w| w.parse().ok()).collect();
    v.filter(|v| v.len() == n)
}

/// Does a check start at line `i`: a one-word name followed by a counts line (three counts, then a date)?
fn check_start(lines: &[&str], i: usize) -> bool {
    let Some(l) = lines.get(i) else { return false };
    let c: Vec<usize> = lines
        .get(i + 1)
        .map(|n| n.split_whitespace().take(3).map_while(|w| w.parse().ok()).collect())
        .unwrap_or_default();
    l.split_whitespace().count() == 1 && c.len() == 3
}

/// Read a results database. Returns what could be read and the problems met, each with its line number.
pub fn parse(text: &str) -> (Results, Vec<String>) {
    let lines: Vec<&str> = text.lines().collect();
    let mut problems = Vec::new();
    let mut out = Results::default();
    let mut i = 0;
    while i < lines.len() && lines[i].trim().is_empty() {
        i += 1;
    }
    let Some(first) = lines.get(i) else {
        problems.push("empty results file".to_string());
        return (out, problems);
    };
    let t: Vec<&str> = first.split_whitespace().collect();
    match (t.first(), t.get(1).and_then(|p| p.parse::<f64>().ok())) {
        (Some(top), Some(p)) if t.len() == 2 => {
            out.top = top.to_string();
            out.precision = p;
        }
        _ => problems.push(format!("line {}: expected `<top cell> <precision>`", i + 1)),
    }
    i += 1;
    while i < lines.len() {
        let name = lines[i].trim();
        if name.is_empty() {
            i += 1;
            continue;
        }
        let at = i + 1;
        // the counts line: two counts, the description line count, then a date
        let counts: Vec<usize> = lines
            .get(i + 1)
            .map(|l| l.split_whitespace().take(3).map_while(|w| w.parse().ok()).collect())
            .unwrap_or_default();
        if counts.len() < 3 {
            problems.push(format!("line {at}: `{name}` is not followed by a counts line"));
            i += 1;
            continue;
        }
        let mut check = Check {
            name: name.to_string(),
            count: counts[0],
            original: counts[1],
            text: Vec::new(),
            items: Vec::new(),
            line: at,
        };
        i += 2;
        for _ in 0..counts[2] {
            match lines.get(i) {
                Some(l) => check.text.push(l.trim_end().to_string()),
                None => problems.push(format!("line {at}: `{name}` ends inside its description")),
            }
            i += 1;
        }
        // results, until a line that is not a result header
        while let Some((kind, ordinal, k)) = lines.get(i).and_then(|l| header(l)) {
            let hl = i + 1;
            i += 1;
            let mut props = Vec::new();
            let width = if kind == 'p' { 2 } else { 4 };
            while let Some(l) = lines.get(i) {
                if ints(l, width).is_some() || header(l).is_some() {
                    break;
                }
                // a property line, unless it is the next check
                if check_start(&lines, i) {
                    break;
                }
                props.push(l.trim_end().to_string());
                i += 1;
            }
            let mut coords = Vec::with_capacity(k);
            for _ in 0..k {
                match lines.get(i).and_then(|l| ints(l, width)) {
                    Some(v) => {
                        coords.push(v);
                        i += 1;
                    }
                    None => break,
                }
            }
            if coords.len() != k {
                problems.push(format!(
                    "line {hl}: `{name}` result {ordinal}: {} of {k} coordinate lines readable",
                    coords.len()
                ));
                // skip the rest of this result: to the next result or check
                while i < lines.len() && header(lines[i]).is_none() && !check_start(&lines, i) {
                    i += 1;
                }
                continue;
            }
            let shape = if kind == 'p' {
                Shape::Polygon(coords.iter().map(|v| (v[0], v[1])).collect())
            } else {
                Shape::Edges(coords.iter().map(|v| [v[0], v[1], v[2], v[3]]).collect())
            };
            check.items.push(Item { ordinal, shape, props });
        }
        out.checks.push(check);
    }
    (out, problems)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = "TOP 1000\n\
        R.W\n\
        1 1 2 Jan 1 00:00:00 2026   \n\
        Rule file: deck\n\
        width below 0.1\n\
        p 1 4\n\
        CN TOP c 1 0 0 1 0 0 0\n\
        0 0\n100 0\n100 50\n0 50\n\
        R.S\n\
        1000 1200 1 Jan 1 00:00:00 2026\n\
        spacing below 0.1\n\
        e 1 2\n\
        CN TOP c 1 0 0 1 0 0 0\n\
        0 0 100 0\n0 90 100 90\n\
        e 2 2\n\
        0 200 100 200\n0 290 100 290\n\
        R.EMPTY\n\
        0 0 1 Jan 1 00:00:00 2026\n\
        nothing here\n";

    /// Rule (observed result files): a header line, then per check its name, a counts line (found, original,
    /// description lines, date), the description, and its results; property lines sit between a result's
    /// header and its coordinates; the first count can exceed the results listed.
    #[test]
    fn reads_checks_counts_and_results() {
        let (r, problems) = parse(SAMPLE);
        assert!(problems.is_empty(), "{problems:?}");
        assert_eq!((r.top.as_str(), r.precision), ("TOP", 1000.0));
        let names: Vec<&str> = r.checks.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["R.W", "R.S", "R.EMPTY"]);
        let w = &r.checks[0];
        assert_eq!((w.count, w.original, w.text.len(), w.line), (1, 1, 2, 2));
        assert_eq!(w.items[0].shape, Shape::Polygon(vec![(0, 0), (100, 0), (100, 50), (0, 50)]));
        assert_eq!(w.items[0].props, ["CN TOP c 1 0 0 1 0 0 0"]);
        let s = &r.checks[1];
        assert_eq!((s.count, s.original, s.items.len()), (1000, 1200, 2), "a capped check lists fewer than it found");
        assert_eq!(s.items[1].shape, Shape::Edges(vec![[0, 200, 100, 200], [0, 290, 100, 290]]));
        assert!(s.items[1].props.is_empty());
        assert_eq!((r.checks[2].count, r.checks[2].items.len()), (0, 0));
    }

    /// Rule: a bad result is reported with its line and the reader goes on to the next result and check.
    #[test]
    fn a_bad_result_is_reported_and_reading_goes_on() {
        let bad = SAMPLE.replace("100 0\n100 50", "100 zero\n100 50");
        let (r, problems) = parse(&bad);
        assert_eq!(problems.len(), 1, "{problems:?}");
        assert!(problems[0].contains("R.W") && problems[0].contains("result 1"), "{problems:?}");
        let names: Vec<&str> = r.checks.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["R.W", "R.S", "R.EMPTY"], "the later checks are still read");
        assert_eq!(r.checks[1].items.len(), 2);

        // a result cut off right before the next check: the check is still read, not taken as properties
        let cut = SAMPLE.replace("e 2 2\n0 200 100 200\n0 290 100 290\n", "e 2 2\n");
        let (r, problems) = parse(&cut);
        assert_eq!(problems.len(), 1, "{problems:?}");
        let names: Vec<&str> = r.checks.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["R.W", "R.S", "R.EMPTY"]);
    }
}

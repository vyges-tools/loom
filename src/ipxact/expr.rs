//! The number expressions of IP-XACT: SystemVerilog constant expressions (1685-2014 and later) and the
//! older plain numbers (`0x40`, `#40`, `4K`).

/// Nesting allowed in one expression.
const MAX_DEPTH: usize = 64;

/// The value of `text`. `lookup` gives the value of a parameter by its id.
pub fn evaluate(text: &str, lookup: &dyn Fn(&str) -> Option<i128>) -> Result<i128, String> {
    let mut p = Parser { s: text.as_bytes(), i: 0, depth: 0, lookup };
    let v = p.conditional()?;
    p.space();
    if p.i < p.s.len() {
        return Err(format!("'{text}': not understood from character {}", p.i + 1));
    }
    Ok(v)
}

/// The names (parameters) an expression uses, in order.
pub fn names(text: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let word = |c: char| c.is_ascii_alphanumeric() || matches!(c, '_' | '$' | '\'' | '#');
    for w in text.split(|c| !word(c)) {
        if w.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_') {
            out.push(w);
        }
    }
    out
}

/// Binary operators, loosest first; within a level the longer spelling comes first.
const LEVELS: [&[&str]; 10] = [
    &["||"],
    &["&&"],
    &["|"],
    &["^"],
    &["&"],
    &["==", "!="],
    &["<=", ">=", "<", ">"],
    &["<<", ">>"],
    &["+", "-"],
    &["*", "/", "%"],
];

struct Parser<'e> {
    s: &'e [u8],
    i: usize,
    depth: usize,
    lookup: &'e dyn Fn(&str) -> Option<i128>,
}

impl Parser<'_> {
    fn space(&mut self) {
        while self.s.get(self.i).is_some_and(u8::is_ascii_whitespace) {
            self.i += 1;
        }
    }

    fn take(&mut self, what: &str) -> bool {
        self.space();
        let yes = self.s.get(self.i..).is_some_and(|r| r.starts_with(what.as_bytes()));
        if yes {
            self.i += what.len();
        }
        yes
    }

    fn conditional(&mut self) -> Result<i128, String> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err("expression nested too deeply".into());
        }
        let c = self.binary(0)?;
        let v = if self.take("?") {
            let yes = self.conditional()?;
            if !self.take(":") {
                return Err("'?' without ':'".into());
            }
            let no = self.conditional()?;
            if c != 0 { yes } else { no }
        } else {
            c
        };
        self.depth -= 1;
        Ok(v)
    }

    /// The operator of `level` that stands here, if any.
    fn operator(&mut self, level: usize) -> Option<&'static str> {
        self.space();
        let rest = self.s.get(self.i..)?;
        let found = LEVELS[level].iter().copied().find(|op| rest.starts_with(op.as_bytes()))?;
        let next = rest.get(found.len()).copied();
        // `|` is not `||`, `<` is not `<<`, and `*` is not `**`
        let longer = match found {
            "|" | "&" | "<" | ">" | "*" => next == Some(found.as_bytes()[0]),
            _ => false,
        };
        if longer {
            return None;
        }
        self.i += found.len();
        Some(found)
    }

    fn binary(&mut self, level: usize) -> Result<i128, String> {
        if level == LEVELS.len() {
            return self.power();
        }
        let mut a = self.binary(level + 1)?;
        while let Some(op) = self.operator(level) {
            let b = self.binary(level + 1)?;
            let r = match op {
                "||" => Some(i128::from(a != 0 || b != 0)),
                "&&" => Some(i128::from(a != 0 && b != 0)),
                "|" => Some(a | b),
                "^" => Some(a ^ b),
                "&" => Some(a & b),
                "==" => Some(i128::from(a == b)),
                "!=" => Some(i128::from(a != b)),
                "<=" => Some(i128::from(a <= b)),
                ">=" => Some(i128::from(a >= b)),
                "<" => Some(i128::from(a < b)),
                ">" => Some(i128::from(a > b)),
                "<<" => shift(a, b, i128::checked_mul),
                ">>" => shift(a, b, i128::checked_div),
                "+" => a.checked_add(b),
                "-" => a.checked_sub(b),
                "*" => a.checked_mul(b),
                "/" => a.checked_div(b),
                _ => a.checked_rem(b),
            };
            a = r.ok_or_else(|| format!("{a} {op} {b} has no value"))?;
        }
        Ok(a)
    }

    fn power(&mut self) -> Result<i128, String> {
        let mut a = self.unary()?;
        while self.take("**") {
            let b = self.unary()?;
            let e = u32::try_from(b).ok();
            a = e.and_then(|e| a.checked_pow(e)).ok_or_else(|| format!("{a} ** {b} has no value"))?;
        }
        Ok(a)
    }

    fn unary(&mut self) -> Result<i128, String> {
        // a run of signs is walked, not recursed into
        let mut ops = Vec::new();
        loop {
            self.space();
            match self.s.get(self.i) {
                Some(&c @ (b'-' | b'+' | b'~' | b'!')) => {
                    ops.push(c);
                    self.i += 1;
                }
                _ => break,
            }
        }
        let mut v = self.primary()?;
        for op in ops.into_iter().rev() {
            v = match op {
                b'-' => v.checked_neg().ok_or("negation has no value")?,
                b'~' => !v,
                b'!' => i128::from(v == 0),
                _ => v,
            };
        }
        Ok(v)
    }

    fn primary(&mut self) -> Result<i128, String> {
        if self.take("(") {
            let v = self.conditional()?;
            return if self.take(")") { Ok(v) } else { Err("')' is missing".into()) };
        }
        let start = self.i;
        while self.s.get(self.i).is_some_and(|c| c.is_ascii_alphanumeric() || b"_$'#.".contains(c)) {
            self.i += 1;
        }
        // the bytes taken are ASCII, so this cannot fail
        let word = std::str::from_utf8(&self.s[start..self.i]).unwrap_or_default();
        match word.as_bytes().first() {
            None => Err("a value is missing".into()),
            Some(b'$') => self.function(word),
            Some(c) if c.is_ascii_alphabetic() || *c == b'_' => {
                (self.lookup)(word).ok_or_else(|| format!("'{word}' has no known value"))
            }
            Some(_) => number(word),
        }
    }

    fn function(&mut self, name: &str) -> Result<i128, String> {
        if !self.take("(") {
            return Err(format!("{name} without '('"));
        }
        let mut args = vec![self.conditional()?];
        while self.take(",") {
            args.push(self.conditional()?);
        }
        if !self.take(")") {
            return Err(format!("{name}: ')' is missing"));
        }
        match (name, args.as_slice()) {
            ("$clog2", [v]) if *v >= 0 => Ok(match v {
                0 | 1 => 0,
                v => i128::from(128 - (v - 1).leading_zeros()),
            }),
            ("$min", [a, b]) => Ok(*a.min(b)),
            ("$max", [a, b]) => Ok(*a.max(b)),
            ("$pow", [a, b]) => u32::try_from(*b)
                .ok()
                .and_then(|b| a.checked_pow(b))
                .ok_or_else(|| "$pow has no value".into()),
            _ => Err(format!("{name} is not supported")),
        }
    }
}

/// `a` shifted by `b` places, by `step` with a power of two; no value when bits would be lost.
fn shift(a: i128, b: i128, step: fn(i128, i128) -> Option<i128>) -> Option<i128> {
    let by = u32::try_from(b).ok()?;
    step(a, 1i128.checked_shl(by).filter(|p| *p > 0)?)
}

/// One literal: `10`, `1_000`, `0x1F`, `#1F`, `'h1F`, `8'b0101`, `4K`.
fn number(word: &str) -> Result<i128, String> {
    let bad = || format!("'{word}' is not a number");
    let w: String = word.chars().filter(|c| *c != '_').collect();
    let (digits, radix) = if let Some((_size, based)) = w.split_once('\'') {
        let based = based.strip_prefix(['s', 'S']).unwrap_or(based);
        match based.get(..1).map(str::to_ascii_lowercase).as_deref() {
            Some("h") => (&based[1..], 16),
            Some("d") => (&based[1..], 10),
            Some("o") => (&based[1..], 8),
            Some("b") => (&based[1..], 2),
            _ => (based, 2), // '0 and '1
        }
    } else if let Some(hex) = w.strip_prefix("0x").or(w.strip_prefix("0X")).or(w.strip_prefix('#')) {
        (hex, 16)
    } else {
        let scale: i128 = match w.chars().last().map(|c| c.to_ascii_uppercase()) {
            Some('K') => 1 << 10,
            Some('M') => 1 << 20,
            Some('G') => 1 << 30,
            Some('T') => 1 << 40,
            _ => 1,
        };
        let digits = if scale == 1 { w.as_str() } else { &w[..w.len() - 1] };
        let v: i128 = digits.parse().map_err(|_| bad())?;
        return v.checked_mul(scale).ok_or_else(bad);
    };
    i128::from_str_radix(digits, radix).map_err(|_| bad())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn value(text: &str) -> Result<i128, String> {
        evaluate(text, &|n| (n == "WIDTH").then_some(32))
    }

    #[test]
    fn numbers_in_every_spelling() {
        for (text, v) in [
            ("16", 16),
            ("0x1F", 31),
            ("#1f", 31),
            ("'h1F", 31),
            ("32'hFFFF_0000", 0xFFFF_0000),
            ("8'sb0101", 5),
            ("'1", 1),
            ("4K", 4096),
            (" 1_000 ", 1000),
        ] {
            assert_eq!(value(text), Ok(v), "{text}");
        }
    }

    #[test]
    fn operators_bind_as_in_systemverilog() {
        for (text, v) in [
            ("2**10", 1024),
            ("WIDTH-1", 31),
            ("(WIDTH/8)-1", 3),
            ("1+2*3", 7),
            ("10-3-2", 5),
            ("1<<4|1", 17),
            ("$clog2(WIDTH)", 5),
            ("$clog2(33)", 6),
            ("WIDTH==32 ? 7 : 3", 7),
            ("WIDTH>=64 || 0", 0),
            ("-1+2", 1),
            ("~0&15", 15),
            ("$max(3, WIDTH)", 32),
        ] {
            assert_eq!(value(text), Ok(v), "{text}");
        }
    }

    #[test]
    fn what_has_no_value_is_an_error() {
        let deep = format!("{}1{}", "(".repeat(100_000), ")".repeat(100_000));
        for text in [
            "", "1+", "1 2", "DEPTH", "1/0", "1%0", "1<<200", "2**999", "2**-1", "8'hxx", "'", "1.5", "$foo(1)",
            "$clog2(", "1?2", "K", "\u{e9}", "\"text\"", "99999999999999999999999999999999999999999999", &deep,
        ] {
            assert!(value(text).is_err(), "{:?}", &text[..text.len().min(20)]);
        }
        assert_eq!(value(&format!("{}1", "-".repeat(100_000))), Ok(1), "signs are not recursion");
    }

    #[test]
    fn names_used() {
        assert_eq!(names("$clog2(DEPTH)-1 + 8'hAB + WIDTH*0x1F"), ["DEPTH", "WIDTH"]);
    }
}

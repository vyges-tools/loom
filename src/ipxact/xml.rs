//! A small XML 1.0 reader and the escaping the writer needs, std-only.
//!
//! It reads what IP-XACT files contain: elements, attributes, text, CDATA, comments, processing
//! instructions and a document type without definitions of its own. Entities a file defines itself are
//! refused, never expanded, so a file cannot grow in memory or reach other files.

/// Elements nested deeper than this are refused (IP-XACT needs about 20 levels).
const MAX_DEPTH: usize = 256;

/// One element: its name split at the prefix, its attributes as written, its child elements and its
/// own text (children's text not included).
#[derive(Debug, Clone, Default)]
pub struct Element {
    pub prefix: String,
    pub name: String,
    pub attrs: Vec<(String, String)>,
    pub children: Vec<Element>,
    pub text: String,
    /// Line of the start tag, for messages.
    pub line: usize,
}

impl Element {
    /// The first child of this name with this element's own prefix (so that a vendor's extension
    /// of the same name is not taken for the standard's).
    pub fn child(&self, name: &str) -> Option<&Element> {
        self.children.iter().find(|c| c.name == name && c.prefix == self.prefix)
    }

    /// All children of this name with this element's own prefix.
    pub fn all<'e>(&'e self, name: &'e str) -> impl Iterator<Item = &'e Element> {
        self.children.iter().filter(move |c| c.name == name && c.prefix == self.prefix)
    }

    /// The first element reached by following `path` through first children.
    pub fn at(&self, path: &[&str]) -> Option<&Element> {
        let mut e = self;
        for name in path {
            e = e.child(name)?;
        }
        Some(e)
    }

    /// Text of a child, white space at the ends removed; `None` when absent or empty.
    pub fn text_of(&self, name: &str) -> Option<&str> {
        let t = self.child(name)?.text.trim();
        if t.is_empty() { None } else { Some(t) }
    }

    /// An attribute by its name without prefix (2009 files write `spirit:id`, 2014 ones `parameterId`).
    pub fn attr(&self, name: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k.rsplit(':').next() == Some(name))
            .map(|(_, v)| v.as_str())
    }

    /// The namespace this element's prefix stands for, as declared on the element itself (IP-XACT
    /// declares its namespaces on the root).
    pub fn own_namespace(&self) -> Option<&str> {
        let want = if self.prefix.is_empty() { "xmlns".into() } else { format!("xmlns:{}", self.prefix) };
        self.attrs.iter().find(|(k, _)| *k == want).map(|(_, v)| v.as_str())
    }

    /// The prefix declared on this element for a namespace.
    pub fn prefix_for(&self, namespace: &str) -> Option<&str> {
        let (k, _) = self.attrs.iter().find(|(k, v)| k.starts_with("xmlns:") && v == namespace)?;
        k.strip_prefix("xmlns:")
    }
}

/// Reads a file's bytes: UTF-8, or ISO-8859-1 when the file declares it.
pub fn parse_bytes(bytes: &[u8]) -> Result<Element, String> {
    if bytes.starts_with(&[0xFE, 0xFF]) || bytes.starts_with(&[0xFF, 0xFE]) {
        return Err("UTF-16 file: save it as UTF-8".into());
    }
    let head = String::from_utf8_lossy(&bytes[..bytes.len().min(200)]).to_ascii_lowercase();
    let declared = head.split("?>").next().unwrap_or_default();
    if declared.starts_with("<?xml") && declared.contains("iso-8859-1") {
        let text: String = bytes.iter().map(|&b| char::from(b)).collect();
        return parse(&text);
    }
    match std::str::from_utf8(bytes) {
        Ok(text) => parse(text),
        Err(e) => Err(format!("not UTF-8 at byte {}", e.valid_up_to())),
    }
}

/// Reads a document and returns its root element.
pub fn parse(text: &str) -> Result<Element, String> {
    let mut r = Reader { s: text.strip_prefix('\u{feff}').unwrap_or(text), i: 0, line: 1 };
    let mut open: Vec<Element> = Vec::new();
    let mut root: Option<Element> = None;
    loop {
        let run = r.until("<");
        match open.last_mut() {
            Some(e) => e.text.push_str(&r.unescape(run)?),
            None if !run.trim().is_empty() => return Err(r.fail("text outside the root element")),
            None => {}
        }
        if r.rest().is_empty() {
            break;
        }
        if r.take("<!--") {
            r.skip_past("-->", "comment")?;
        } else if r.take("<![CDATA[") {
            let data = r.skip_past("]]>", "CDATA section")?;
            match open.last_mut() {
                Some(e) => e.text.push_str(data),
                None => return Err(r.fail("CDATA outside the root element")),
            }
        } else if r.take("<?") {
            r.skip_past("?>", "processing instruction")?;
        } else if r.take("<!DOCTYPE") {
            let d = r.skip_past(">", "document type")?;
            if d.contains('[') {
                return Err(r.fail("a document type with definitions of its own is not read"));
            }
        } else if r.take("</") {
            let name = r.skip_past(">", "end tag")?.trim();
            let Some(e) = open.pop() else {
                return Err(r.fail(&format!("</{name}> closes nothing")));
            };
            let full = if e.prefix.is_empty() { e.name.clone() } else { format!("{}:{}", e.prefix, e.name) };
            if full != name {
                return Err(r.fail(&format!("<{full}> of line {} is closed by </{name}>", e.line)));
            }
            close(e, &mut open, &mut root);
        } else {
            r.advance(1);
            if root.is_some() {
                return Err(r.fail("a second root element"));
            }
            if open.len() >= MAX_DEPTH {
                return Err(r.fail("elements nested too deeply"));
            }
            let (e, empty) = r.start_tag()?;
            if empty {
                close(e, &mut open, &mut root);
            } else {
                open.push(e);
            }
        }
    }
    if let Some(e) = open.last() {
        return Err(format!("<{}> of line {} is never closed", e.name, e.line));
    }
    root.ok_or_else(|| "no element in the file".into())
}

/// Puts a finished element where it belongs: into the one still open, or as the root.
fn close(e: Element, open: &mut [Element], root: &mut Option<Element>) {
    match open.last_mut() {
        Some(parent) => parent.children.push(e),
        None => *root = Some(e),
    }
}

struct Reader<'t> {
    s: &'t str,
    i: usize,
    line: usize,
}

impl<'t> Reader<'t> {
    fn rest(&self) -> &'t str {
        self.s.get(self.i..).unwrap_or_default()
    }

    fn fail(&self, what: &str) -> String {
        format!("line {}: {what}", self.line)
    }

    fn advance(&mut self, n: usize) {
        let taken = self.rest().get(..n).unwrap_or_default();
        self.line += taken.bytes().filter(|&b| b == b'\n').count();
        self.i += n;
    }

    fn take(&mut self, what: &str) -> bool {
        let yes = self.rest().starts_with(what);
        if yes {
            self.advance(what.len());
        }
        yes
    }

    /// Everything before `mark` (or to the end), leaving the mark.
    fn until(&mut self, mark: &str) -> &'t str {
        let rest = self.rest();
        let run = &rest[..rest.find(mark).unwrap_or(rest.len())];
        self.advance(run.len());
        run
    }

    /// Everything before `mark`, the mark taken too.
    fn skip_past(&mut self, mark: &str, what: &str) -> Result<&'t str, String> {
        if !self.rest().contains(mark) {
            return Err(self.fail(&format!("{what} without its end")));
        }
        let run = self.until(mark);
        self.advance(mark.len());
        Ok(run)
    }

    fn space(&mut self) {
        let rest = self.rest();
        self.advance(rest.len() - rest.trim_start().len());
    }

    fn name(&mut self) -> Result<&'t str, String> {
        let rest = self.rest();
        let end = rest
            .find(|c: char| c.is_whitespace() || matches!(c, '=' | '>' | '/' | '<' | '"' | '\''))
            .unwrap_or(rest.len());
        if end == 0 {
            return Err(self.fail("a name is missing"));
        }
        self.advance(end);
        Ok(&rest[..end])
    }

    /// A start tag after its `<`; the flag says it was an empty element (`<a/>`).
    fn start_tag(&mut self) -> Result<(Element, bool), String> {
        let line = self.line;
        let full = self.name()?;
        let (prefix, name) = full.split_once(':').unwrap_or(("", full));
        let mut e = Element { prefix: prefix.into(), name: name.into(), line, ..Element::default() };
        loop {
            self.space();
            if self.take("/>") {
                return Ok((e, true));
            }
            if self.take(">") {
                return Ok((e, false));
            }
            let key = self.name()?;
            self.space();
            if !self.take("=") {
                return Err(self.fail(&format!("attribute {key} has no value")));
            }
            self.space();
            let quote = if self.take("\"") {
                "\""
            } else if self.take("'") {
                "'"
            } else {
                return Err(self.fail(&format!("the value of attribute {key} is not quoted")));
            };
            let raw = self.skip_past(quote, "attribute value")?;
            if e.attrs.iter().any(|(k, _)| k == key) {
                return Err(self.fail(&format!("attribute {key} is given twice")));
            }
            let value = self.unescape(raw)?;
            e.attrs.push((key.into(), value));
        }
    }

    fn unescape(&self, raw: &str) -> Result<String, String> {
        let mut out = String::with_capacity(raw.len());
        let mut rest = raw;
        while let Some(at) = rest.find('&') {
            out.push_str(&rest[..at]);
            let tail = &rest[at + 1..];
            let Some((entity, after)) = tail.split_once(';') else {
                return Err(self.fail("'&' starts no entity"));
            };
            let c = match entity {
                "amp" => Some('&'),
                "lt" => Some('<'),
                "gt" => Some('>'),
                "quot" => Some('"'),
                "apos" => Some('\''),
                _ => entity.strip_prefix('#').and_then(|n| {
                    let code = match n.strip_prefix('x') {
                        Some(hex) => u32::from_str_radix(hex, 16),
                        None => n.parse(),
                    };
                    code.ok().and_then(char::from_u32)
                }),
            };
            let Some(c) = c else {
                let short: String = entity.chars().take(20).collect();
                return Err(self.fail(&format!("unknown entity &{short};")));
            };
            out.push(c);
            rest = after;
        }
        out.push_str(rest);
        Ok(out)
    }
}

/// Text as it may stand between tags or in a quoted attribute. Characters XML 1.0 cannot hold become
/// spaces.
pub fn escape(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\n' | '\t' => out.push(c),
            c if c.is_control() || matches!(c, '\u{fffe}' | '\u{ffff}') => out.push(' '),
            c => out.push(c),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_elements_attributes_text_and_entities() {
        let r = parse(
            "<?xml version=\"1.0\"?><!-- c --><a:x xmlns:a='urn:n' a:id=\"1 &lt; 2\">\n t&#x41;&amp;\
             <a:y/><b:y>other</b:y><![CDATA[<raw>]]></a:x>",
        )
        .unwrap();
        assert_eq!((r.prefix.as_str(), r.name.as_str()), ("a", "x"));
        assert_eq!(r.attr("id"), Some("1 < 2"));
        assert_eq!(r.own_namespace(), Some("urn:n"));
        assert_eq!(r.text.trim(), "tA&<raw>");
        assert_eq!(r.all("y").count(), 1, "b:y belongs to another namespace");
        assert_eq!(r.children[0].line, 2);
    }

    #[test]
    fn bad_documents_are_refused_with_a_reason() {
        for (text, why) in [
            ("", "no element"),
            ("<a>", "never closed"),
            ("<a></b>", "closed by"),
            ("</a>", "closes nothing"),
            ("<a/><b/>", "second root"),
            ("<a b></a>", "no value"),
            ("<a b=1/>", "not quoted"),
            ("<a b='1' b='2'/>", "twice"),
            ("<a>&nope;</a>", "unknown entity"),
            ("<a>& b</a>", "starts no entity"),
            ("<a><!-- x</a>", "without its end"),
            ("<!DOCTYPE a [<!ENTITY x 'y'>]><a/>", "definitions of its own"),
            ("x<a/>", "outside the root"),
            ("<", "name is missing"),
        ] {
            let e = parse(text).unwrap_err();
            assert!(e.contains(why), "{text:?} gave {e:?}");
        }
        assert!(parse(&"<a>".repeat(MAX_DEPTH + 1)).unwrap_err().contains("too deeply"));
        assert!(parse_bytes(&[0xFF, 0xFE, b'<', 0]).unwrap_err().contains("UTF-16"));
        assert!(parse_bytes(b"<a>\xE9</a>").unwrap_err().contains("not UTF-8"));
    }

    #[test]
    fn latin_1_is_read_when_declared() {
        let r = parse_bytes(b"<?xml version='1.0' encoding='ISO-8859-1'?><a>\xE9</a>").unwrap();
        assert_eq!(r.text, "\u{e9}");
    }

    #[test]
    fn escaped_text_comes_back_the_same() {
        let text = "a < b && c > \"d\" 'e'\nf";
        let r = parse(&format!("<a k=\"{0}\">{0}</a>", escape(text))).unwrap();
        assert_eq!((r.text.as_str(), r.attr("k")), (text, Some(text)));
        assert_eq!(escape("\u{1}"), " ");
    }

    /// Every cut of a valid document is refused or read, never a panic.
    #[test]
    fn cut_documents_do_not_panic() {
        let text = "<?xml version='1.0'?><a:x k='\u{e9}&amp;'><![CDATA[\u{e9}]]><!-- \u{e9} --><b/></a:x>";
        for n in (0..text.len()).filter(|&n| text.is_char_boundary(n)) {
            assert!(parse(&text[..n]).is_err(), "cut at {n}");
        }
    }
}

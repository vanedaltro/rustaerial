//! Turns XML text into a [`Document`].

use std::borrow::Cow;
use std::collections::HashSet;

use roxmltree::{Error, NodeType, ParsingOptions};

use crate::document::{Document, Element, NodeId};
use crate::report::{Message, Place, Report};

/// How deep elements may be nested, over all included files. MuJoCo allows 498
/// in one file.
pub(crate) const MAX_DEPTH: usize = 500;

/// How many elements, texts and comments a model may have, with all its files.
pub(crate) const MAX_NODES: usize = 4_000_000;

/// How many namespaces a file may declare. Each element that declares one gets a
/// copy of all those around it, so the time grows with the square of the number.
const MAX_NAMESPACES: usize = 2000;

/// The name of the custom text that holds the aerial block.
pub(crate) const BLOCK_NAME: &str = "rustaerial";

/// What a custom text begins with that names a file instead of holding the block.
const FILE: &str = "file:";

/// Reads a text that begins at `start`. This is the first character of a file,
/// or a place within one for XML inside XML. Aerial blocks in custom texts are
/// read as well, but not those that have their own file.
///
/// Only the first mistake in the XML itself is reported, because what follows it
/// has no sure meaning.
pub(crate) fn parse(text: &str, start: &Place, report: &mut Report) -> Option<Document> {
    parse_at(text, Locator::new(text, start), true, report)
}

/// The same for an aerial block, in which a custom text means nothing. This also
/// keeps blocks in blocks in blocks from filling the stack.
pub(crate) fn parse_block(text: &str, start: &Place, report: &mut Report) -> Option<Document> {
    parse_at(text, Locator::new(text, start), false, report)
}

/// The file that a custom text names for the aerial block.
pub(crate) fn block_file(element: Element<'_>) -> Option<&str> {
    let data = element.value("data").filter(|_| is_block_text(element))?;
    data.trim().strip_prefix(FILE).map(str::trim)
}

/// Whether this element of `<custom>` is meant to hold an aerial block.
pub(crate) fn is_block_text(element: Element<'_>) -> bool {
    element.name() == "text" && element.value("name") == Some(BLOCK_NAME)
}

fn parse_at(
    text: &str,
    mut locator: Locator<'_>,
    has_blocks: bool,
    report: &mut Report,
) -> Option<Document> {
    // MuJoCo accepts hyphens inside comments, which XML forbids and many files
    // have. Replacing them does not move anything.
    let cleaned = without_hyphens_in_comments(text);
    let cleaned = without_late_declaration(cleaned);
    if text.matches("xmlns").count() > MAX_NAMESPACES {
        let problem = format!("the file has more than {MAX_NAMESPACES} XML namespaces");
        report.add(Message::error(locator.place(0), problem));
        return None;
    }
    let tree = match parse_tree(&cleaned) {
        Ok(tree) => tree,
        Err((problem, line, column)) => {
            let place = locator.place(offset_of(text, line, column));
            report.add(Message::error(place, format!("the XML is malformed: {problem}")));
            return None;
        }
    };
    let root = tree.root_element();
    let first = root.range().start;
    let mut document = Document::new(name_at(text, first + 1), locator.place(first));
    let root_id = document.root_id();
    add_attributes(&mut document, root_id, root, text, &mut locator);
    // The open elements, with the end of their text.
    let mut open = vec![(root_id, root.range().end)];

    for node in root.descendants().skip(1) {
        let start = node.range().start;
        while open.len() > 1 && open.last().is_some_and(|(_, end)| *end <= start) {
            open.pop();
        }
        let parent = open.last().map_or(root_id, |(id, _)| *id);
        match node.node_type() {
            NodeType::Element => {
                if open.len() >= MAX_DEPTH {
                    let problem = format!("elements are nested more than {MAX_DEPTH} deep");
                    report.add(Message::error(locator.place(start), problem));
                    return None;
                }
                let place = locator.place(start);
                let id = document.add_element(parent, name_at(text, start + 1), place);
                add_attributes(&mut document, id, node, text, &mut locator);
                if has_blocks && document.element(id).is_some_and(is_block_text) {
                    add_block_of_attribute(&mut document, id, node, text, report);
                }
                open.push((id, node.range().end));
            }
            NodeType::Comment => {
                let place = locator.place(start);
                document.add_comment(parent, comment_text(text, node), place);
            }
            NodeType::Text => {
                let rest = (text, start);
                add_texts(&mut document, parent, rest, &mut locator, has_blocks, report);
            }
            NodeType::PI => {
                let problem = "MuJoCo refuses processing instructions inside a model";
                report.add(Message::error(locator.place(start), problem));
            }
            NodeType::Root => {}
        }
    }

    let (mut before, mut after) = (Vec::new(), Vec::new());
    for node in tree.root().children().filter(roxmltree::Node::is_comment) {
        let comments = if node.range().start < first { &mut before } else { &mut after };
        comments.push(comment_text(text, node));
    }
    document.set_outer_comments(before, after);
    Some(document)
}

/// The parsed text, or the problem with its line and column.
fn parse_tree(text: &str) -> Result<roxmltree::Document<'_>, (String, u32, u32)> {
    let parse = |allow_dtd| {
        let nodes_limit = u32::try_from(MAX_NODES).unwrap_or(u32::MAX);
        let options = ParsingOptions { allow_dtd, nodes_limit, ..ParsingOptions::default() };
        roxmltree::Document::parse_with_options(text, options)
    };
    let mut result = parse(false);
    if matches!(result, Err(Error::DtdDetected)) {
        // MuJoCo skips a document type. Entities would put text into the model
        // that stands somewhere else, so they are refused. Some files of JSBSim declare them
        // but use none.
        if text.contains("<!ENTITY")
            && let Some(offset) = own_entity(text)
        {
            let before = &text[..offset];
            let line = before.matches('\n').count() + 1;
            let column = before[before.rfind('\n').map_or(0, |end| end + 1)..].chars().count() + 1;
            let count = |number: usize| u32::try_from(number).unwrap_or(u32::MAX);
            let text = "entities that the file declares itself are not supported; write what \
                        this one stands for"
                .into();
            return Err((text, count(line), count(column)));
        }
        result = parse(true);
    }
    result.map_err(|error| {
        let position = error.pos();
        // The place is reported in our own way.
        let text = error.to_string().replace(&format!(" at {position}"), "");
        (text, position.row, position.col)
    })
}

/// Where a text uses an entity that is not one of those that XML has always.
fn own_entity(text: &str) -> Option<usize> {
    const KNOWN: [&str; 6] = ["lt;", "gt;", "amp;", "quot;", "apos;", "#"];
    let uses = text.match_indices('&').map(|(offset, _)| offset);
    uses.into_iter().find(|offset| !KNOWN.iter().any(|name| text[offset + 1..].starts_with(name)))
}

/// Where a line and column of a text are, both counted from 1.
fn offset_of(text: &str, line: u32, column: u32) -> usize {
    let before = (line as usize).saturating_sub(1);
    let start: usize = text.split_inclusive('\n').take(before).map(str::len).sum();
    let mut letters = text[start..].char_indices().map(|(offset, _)| start + offset);
    letters.nth((column as usize).saturating_sub(1)).unwrap_or(text.len())
}

/// The name that begins here, with its prefix, which the parser takes apart.
fn name_at(text: &str, start: usize) -> &str {
    let rest = &text[start..];
    let ends = |c: char| c.is_ascii_whitespace() || matches!(c, '/' | '>' | '=');
    &rest[..rest.find(ends).unwrap_or(rest.len())]
}

fn comment_text(text: &str, node: roxmltree::Node<'_, '_>) -> String {
    let comment = &text[node.range()];
    let comment = comment.strip_prefix("<!--").unwrap_or(comment);
    with_plain_line_ends(comment.strip_suffix("-->").unwrap_or(comment))
}

/// XML has only one kind of line end, whatever the file has.
fn with_plain_line_ends(text: &str) -> String {
    text.replace("\r\n", "\n").replace('\r', "\n")
}

fn add_attributes(
    document: &mut Document,
    id: NodeId,
    node: roxmltree::Node<'_, '_>,
    text: &str,
    locator: &mut Locator<'_>,
) {
    // The parser keeps declared prefixes apart from the attributes. They stay
    // needed when the document is written.
    let around = node.parent_element().map(|parent| parent.namespaces());
    // Its own come first, and one can replace another with the same prefix.
    let is_first = |other: Option<&_>| node.namespaces().next() == other;
    let has_same = around.clone().map_or(node.namespaces().len() == 0, |mut around| {
        node.namespaces().len() == around.len() && is_first(around.next())
    });
    if !has_same {
        let around = around.into_iter().flatten();
        let known: HashSet<_> =
            around.map(|namespace| (namespace.name(), namespace.uri())).collect();
        let is_new = |namespace: &&roxmltree::Namespace<'_>| {
            let name = namespace.name();
            name != Some("xml") && !known.contains(&(name, namespace.uri()))
        };
        for namespace in node.namespaces().filter(is_new) {
            let name = namespace.name().map_or("xmlns".into(), |name| format!("xmlns:{name}"));
            let place = locator.place(node.range().start);
            document.push_attribute(id, &name, namespace.uri().to_owned(), place);
        }
    }
    for attribute in node.attributes() {
        let start = attribute.range().start;
        let name = name_at(text, start);
        let place = locator.place(start);
        document.push_attribute(id, name, attribute.value().to_owned(), place);
    }
}

/// Reads the aerial block of a custom text that is in its attribute `data`.
fn add_block_of_attribute(
    document: &mut Document,
    id: NodeId,
    node: roxmltree::Node<'_, '_>,
    text: &str,
    report: &mut Report,
) {
    let Some(data) = node.attribute_node("data") else { return };
    // The place in a file with escaped text is known only for the attribute.
    let Some(place) = document.element(id).and_then(|text| text.attribute("data")) else { return };
    let mut locator = Locator::new(&text[data.range()], &place.place);
    if data.value().trim().is_empty() || data.value().trim_start().starts_with(FILE) {
        return;
    }
    let range = data.range();
    let quote = text[range.clone()].find(['"', '\'']).unwrap_or(0);
    let start = range.start + quote + 1;
    let raw = &text[start..(range.end - 1).max(start)];
    let (decoded, shifts) = decode(raw);
    let mut inside = Locator::new(raw, &locator.place(start - range.start));
    inside.shifts = shifts;
    if let Some(block) = parse_at(&decoded, inside, false, report) {
        document.set_block(id, block);
    }
}

/// Replaces `&lt;` and the like in the value of an attribute. Also returns how
/// places in the result belong to places in `raw`: pairs of offsets from which on
/// both advance together. The parser does the same, but does not say where.
fn decode(raw: &str) -> (String, Vec<(usize, usize)>) {
    let mut decoded = String::with_capacity(raw.len());
    let mut shifts = Vec::new();
    let mut rest = raw;
    while let Some(start) = rest.find('&') {
        let length = rest[start..].find(';').map_or(rest.len() - start, |end| end + 1);
        let reference = &rest[start..start + length];
        decoded.push_str(&rest[..start]);
        let number = |digits: &str, base| u32::from_str_radix(digits, base).ok();
        let letter = match reference.trim_start_matches('&').trim_end_matches(';') {
            "lt" => Some('<'),
            "gt" => Some('>'),
            "amp" => Some('&'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            other => other
                .strip_prefix("#x")
                .map_or_else(|| number(other.strip_prefix('#')?, 10), |digits| number(digits, 16))
                .and_then(char::from_u32),
        };
        // The parser has refused everything else already.
        decoded.extend(letter);
        rest = &rest[start + length..];
        shifts.push((decoded.len(), raw.len() - rest.len()));
    }
    decoded.push_str(rest);
    (decoded, shifts)
}

/// Adds the text from an offset up to the next element or comment. The parser
/// joins plain text and CDATA, but MuJoCo treats them differently.
fn add_texts(
    document: &mut Document,
    parent: NodeId,
    (text, start): (&str, usize),
    locator: &mut Locator<'_>,
    has_blocks: bool,
    report: &mut Report,
) {
    const OPEN: &str = "<![CDATA[";
    let is_free = |element: Element<'_>| is_block_text(element) && element.block().is_none();
    let mut at = start;
    while let Some(rest) = text.get(at..).filter(|rest| !rest.is_empty()) {
        if let Some(cdata) = rest.strip_prefix(OPEN) {
            let length = cdata.find("]]>").unwrap_or(cdata.len());
            let cdata = &cdata[..length];
            let place = locator.place(at + OPEN.len());
            if has_blocks
                && document.element(parent).is_some_and(is_free)
                && let Some(block) = parse_block(cdata, &place, report)
            {
                document.set_block(parent, block);
            }
            document.add_text(parent, with_plain_line_ends(cdata), true, place);
            at += OPEN.len() + length + "]]>".len();
        } else {
            let plain = &rest[..rest.find('<').unwrap_or(rest.len())];
            if plain.is_empty() {
                break;
            }
            if !plain.trim().is_empty() {
                // Only the parser knows how to replace `&lt;` and the like.
                let wrapped = format!("<a>{plain}</a>");
                let tree = roxmltree::Document::parse(&wrapped);
                let value =
                    tree.ok().and_then(|tree| tree.root_element().text().map(str::to_owned));
                let value = value.unwrap_or_else(|| plain.to_owned());
                // `&#10;` is only white space as well.
                if !value.trim().is_empty() {
                    document.add_text(parent, value, false, locator.place(at));
                }
            }
            at += plain.len();
        }
    }
}

/// Writes `_` for the hyphens within comments.
fn without_hyphens_in_comments(text: &str) -> Cow<'_, str> {
    let mut cleaned = String::new();
    let mut copied = 0;
    let mut at = 0;
    while let Some(found) = text[at..].find("<!") {
        at += found;
        let rest = &text[at..];
        if rest.starts_with("<![CDATA[") {
            at += rest.find("]]>").unwrap_or(rest.len());
        } else if let Some(comment) = rest.strip_prefix("<!--") {
            let Some(length) = comment.find("-->") else { break };
            let body = at + "<!--".len();
            if comment[..length].contains('-') {
                cleaned.push_str(&text[copied..body]);
                cleaned.push_str(&comment[..length].replace('-', "_"));
                copied = body + length;
            }
            at = body + length;
        } else {
            at += "<!".len();
        }
    }
    if copied == 0 {
        return Cow::Borrowed(text);
    }
    cleaned.push_str(&text[copied..]);
    Cow::Owned(cleaned)
}

/// Writes spaces for an XML declaration after white space. XML allows it only as
/// the first thing in a file, but MuJoCo does not mind.
fn without_late_declaration(text: Cow<'_, str>) -> Cow<'_, str> {
    let start = text.len() - text.trim_start_matches(['\u{feff}', ' ', '\t', '\r', '\n']).len();
    let is_late = start > 0 && text[start..].starts_with("<?xml ");
    let Some(length) = text[start..].find("?>").filter(|_| is_late) else { return text };
    let end = start + length + "?>".len();
    let keep_lines = |byte| if matches!(byte, b'\r' | b'\n') { char::from(byte) } else { ' ' };
    let mut cleaned = text[..start].to_owned();
    cleaned.extend(text[start..end].bytes().map(keep_lines));
    cleaned.push_str(&text[end..]);
    Cow::Owned(cleaned)
}

/// Finds line and column of offsets, which must not decrease much: going
/// forward costs only the way since the last one, going back begins again.
struct Locator<'t> {
    text: &'t str,
    start: Place,
    offset: usize,
    line: u32,
    column: u32,
    /// If the offsets are not those of `text`: see [`decode`].
    shifts: Vec<(usize, usize)>,
}

impl<'t> Locator<'t> {
    fn new(text: &'t str, start: &Place) -> Self {
        let Place { line, column, .. } = *start;
        Self { text, start: start.clone(), offset: 0, line, column, shifts: Vec::new() }
    }

    fn place(&mut self, offset: usize) -> Place {
        let before = self.shifts.partition_point(|(shifted, _)| *shifted <= offset);
        let offset = match before.checked_sub(1).map(|index| self.shifts[index]) {
            Some((shifted, original)) => original + (offset - shifted),
            None => offset,
        };
        if offset < self.offset {
            (self.offset, self.line, self.column) = (0, self.start.line, self.start.column);
        }
        for c in self.text[self.offset..offset].chars() {
            if c == '\n' {
                (self.line, self.column) = (self.line.saturating_add(1), 1);
            } else if c != '\u{feff}' {
                self.column = self.column.saturating_add(1);
            }
        }
        self.offset = offset;
        Place { file: self.start.file.clone(), line: self.line, column: self.column }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::Node;

    fn read(text: &str) -> (Option<Document>, Report) {
        let mut report = Report::default();
        (parse(text, &Place::start_of("a.xml"), &mut report), report)
    }

    #[test]
    fn everything_keeps_its_place_and_order() {
        let text = "\u{feff}<!-- one -- two --->\r\n<m a='1'\r\n   b = \"x &lt; y\">\n  é<k:c/>\n\
                    <t>x &amp; y<![CDATA[<z>]]> <!--in--></t></m><!--end-->";
        // The prefix of `k:c` has no namespace, which XML does not allow.
        let (_, report) = read(text);
        assert!(report.to_string().contains("a.xml:4:"), "{report}");

        let (document, report) = read(&text.replace("k:c", "c"));
        assert!(report.is_empty(), "{report}");
        let document = document.unwrap();
        let (before, after) = document.outer_comments(document.root_id());
        assert_eq!((before, after), (&[" one -- two -".to_owned()][..], &["end".to_owned()][..]));
        let root = document.root();
        assert_eq!(root.place().to_string(), "a.xml:2:1");
        let b = root.attribute("b").unwrap();
        assert_eq!((b.value.as_str(), b.place.to_string()), ("x < y", "a.xml:3:4".into()));
        let children: Vec<_> = root.children().collect();
        assert_eq!(children[0].place().to_string(), "a.xml:4:4");
        let inside: Vec<_> = children[1]
            .nodes()
            .map(|node| match node {
                Node::Text { text, is_cdata, place } => format!("{text}|{is_cdata}|{place}"),
                Node::Comment(text) => format!("comment {text}"),
                Node::Element(element) => element.name().to_owned(),
            })
            .collect();
        assert_eq!(inside, ["x & y|false|a.xml:5:4", "<z>|true|a.xml:5:22", "comment in"]);
    }

    #[test]
    fn a_text_within_a_file_has_places_of_that_file() {
        let mut report = Report::default();
        let start = Place { file: "b.xml".into(), line: 10, column: 5 };
        let document = parse("<a>\n<b/></a>", &start, &mut report).unwrap();
        assert_eq!(document.root().place().to_string(), "b.xml:10:5");
        let child = document.root().children().next().unwrap();
        assert_eq!(child.place().to_string(), "b.xml:11:1");
        for (text, place) in [("<a></b>", "b.xml:10:8"), ("<a>\n </b>", "b.xml:11:2")] {
            let mut report = Report::default();
            assert!(parse(text, &start, &mut report).is_none());
            assert_eq!(report.messages()[0].place.to_string(), place, "{report}");
        }
    }

    #[test]
    fn a_block_in_a_custom_text_has_places_of_the_file() {
        let block = "<aerial v='1'>\n <a b='&lt;'/></aerial>";
        let escaped = "&#60;aerial v=&quot;1&quot;>\n &lt;a b='&amp;lt;'/&gt;&#x3C;/aerial>";
        for (text, inner, value) in [
            (format!("<m><text name='rustaerial'> <![CDATA[{block}]]></text></m>"), "2:2", "2:5"),
            (format!("<m><text name='rustaerial' data = \"{escaped}\"/></m>"), "2:2", "2:8"),
        ] {
            let (document, report) = read(&text);
            assert!(report.is_empty(), "{report}");
            let document = document.unwrap();
            let holder = document.root().children().next().unwrap();
            assert_eq!(holder.children().count(), 0);
            let block = holder.block().unwrap();
            assert_eq!(block.parent().map(|text| text.name()), Some("text"));
            let start = &text[..usize::try_from(block.place().column).unwrap() - 1];
            assert!(start.ends_with("[CDATA[") || start.ends_with("data = \""), "{start}");
            let v = block.attribute("v").unwrap();
            assert!(text[usize::try_from(v.place.column).unwrap() - 1..].starts_with("v="));
            let a = block.children().next().unwrap();
            assert_eq!(a.place().to_string(), format!("a.xml:{inner}"));
            let b = a.attribute("b").unwrap();
            assert_eq!((b.value.as_str(), b.place.to_string()), ("<", format!("a.xml:{value}")));
        }
        // Mistakes as well.
        let (_, report) = read("<m><text name='rustaerial' data='&lt;a>\n&lt;b>&lt;/a>'/></m>");
        assert_eq!(report.messages()[0].place.to_string(), "a.xml:2:7", "{report}");
    }

    #[test]
    fn what_is_not_xml_gives_one_mistake() {
        let deep = "<a>".repeat(501) + &"</a>".repeat(501);
        let bomb = "<!DOCTYPE m [<!ENTITY a 'b'>]><m x='&a;'/>";
        for text in ["", " ", "<", "<a", "<a>", "a", "<a/><b/>", "<a b='1' b='2'/>", &deep, bomb] {
            let (document, report) = read(text);
            assert!(document.is_none(), "{text}");
            assert_eq!(report.messages().len(), 1, "{text}: {report}");
        }
        assert!(read(&("<a>".repeat(500) + &"</a>".repeat(500))).0.is_some());
        assert!(read("<!DOCTYPE m><m/>").0.is_some());
        // What is declared but not used changes nothing.
        assert!(read("<!DOCTYPE m [<!ENTITY a 'b'>]><m x='&lt;&#65;'/>").0.is_some());
        let (_, report) = read("<!DOCTYPE m [\n<!ENTITY a 'b'>]>\n<m x='&a;'/>");
        assert_eq!(report.messages()[0].place.to_string(), "a.xml:3:7", "{report}");
        let (document, _) = read("\u{feff}\n <?xml version='1.0'\n?>\n<m><a b=''/></m>");
        let place =
            document.unwrap().root().children().next().unwrap().attributes()[0].place.clone();
        assert_eq!(place.to_string(), "a.xml:4:7");
        assert!(read("<!--a--><?xml version='1.0'?><m/>").0.is_none());
        assert!(read("<m><?pi a?></m>").1.has_errors());
    }
}

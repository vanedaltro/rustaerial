//! Writes a description as XML, and moves the aerial block between its forms.
//!
//! Elements, attributes, texts and comments keep their order. Indentation and
//! empty lines are ours, except inside texts.

use std::collections::BTreeSet;

use crate::document::{Attribute, Document, Element, Node, NodeId};
use crate::paths;
use crate::xml::{BLOCK_NAME, is_block_text};

/// Where a model file has its aerial block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Form {
    /// In a custom text, which MuJoCo accepts and keeps.
    Portable,
    /// As an element of its own, which is easier to edit. MuJoCo refuses it.
    Plain,
}

/// A file of a model, to be written.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WrittenFile {
    /// Where it was read from.
    pub path: String,
    /// Its new content.
    pub text: String,
}

impl Document {
    /// The main file as XML. An `include` stays one, so its file is needed too.
    ///
    /// Line ends are `\n`. The XML declaration and a document type are not kept.
    #[must_use]
    pub fn to_xml(&self) -> String {
        self.file_text(self.root_id(), self.root())
    }

    /// The model with its aerial block in another form. The models that it attaches
    /// can have blocks too, which stay as they are: see
    /// [`Loader::convert_file`](crate::Loader::convert_file).
    ///
    /// The first file is the main one. Others follow if they had the block and
    /// therefore change. Files that are not in the list stay as they are.
    ///
    /// For the portable form, a plain block goes into CDATA. `]]>` would end that,
    /// so in comments of the block it becomes `]] >`. A block in a custom text or
    /// in its own file stays there, because MuJoCo opens that too. For the plain
    /// form it is taken from there, and its own file is then unused.
    #[must_use]
    pub fn converted(&self, form: Form) -> Vec<WrittenFile> {
        self.changed_to(form).0
    }

    /// The same, and whether the block had another form before.
    pub(crate) fn changed_to(&self, form: Form) -> (Vec<WrittenFile>, bool) {
        let mut document = self.clone();
        let changed = match form {
            Form::Portable => document.make_portable(),
            Form::Plain => document.make_plain(),
        };
        let mut files = vec![WrittenFile {
            path: document.root().place().file.to_string(),
            text: document.to_xml(),
        }];
        let includes = document.includes();
        for include in includes.into_iter().filter(|include| changed.contains(&include.id())) {
            if let Some(root) = include.included_root() {
                let text = document.file_text(root.id(), include);
                files.push(WrittenFile { path: root.place().file.to_string(), text });
            }
        }
        (files, !changed.is_empty())
    }

    /// The `include` elements of the model outside of aerial blocks.
    fn includes(&self) -> Vec<Element<'_>> {
        let mut found = Vec::new();
        let mut waiting = vec![self.root()];
        while let Some(element) = waiting.pop() {
            if element.name() == "include" {
                found.push(element);
            }
            waiting.extend(element.nodes().filter_map(|node| match node {
                Node::Element(element) => Some(element),
                _ => None,
            }));
        }
        found
    }

    /// Moves plain blocks into custom texts. Returns the elements that changed
    /// inside.
    fn make_portable(&mut self) -> Vec<NodeId> {
        let blocks = self.root().children_named("aerial");
        let blocks: Vec<_> = blocks.map(|block| (block.id(), block.place().clone())).collect();
        let mut changed = Vec::new();
        for (block, place) in blocks {
            changed.extend(self.parent_id(block));
            self.declare_prefixes(block);
            let custom = self.new_element("custom", place.clone());
            self.replace(block, &[custom]);
            let text = self.add_element(custom, "text", place.clone());
            self.set_attribute(text, "name", BLOCK_NAME.into(), place);
            self.move_block(text, block);
        }
        changed
    }

    /// Copies the declarations of the XML prefixes that a block uses from around it.
    /// In CDATA it is a document of its own, which must have them.
    fn declare_prefixes(&mut self, block: NodeId) {
        let Some(element) = self.element(block) else { return };
        let mut prefixes = BTreeSet::new();
        let mut waiting = vec![element];
        while let Some(element) = waiting.pop() {
            let attributes = element.attributes().iter().map(|attribute| attribute.name.as_str());
            let names = attributes.chain([element.name()]);
            prefixes.extend(names.filter_map(|name| Some(name.split_once(':')?.0)));
            waiting.extend(element.nodes().filter_map(|node| match node {
                // What an `include` holds stays in its own file.
                Node::Element(inside) if element.name() != "include" => Some(inside),
                _ => None,
            }));
        }
        let mut found = Vec::new();
        for prefix in prefixes {
            let name = format!("xmlns:{prefix}");
            let mut around = Some(element);
            while let Some(element) = around {
                // The file of the block ends here.
                let root = element.included_root();
                if let Some(declaration) = root.unwrap_or(element).attribute(&name) {
                    found.push(declaration.clone());
                    break;
                }
                around = element.parent().filter(|_| root.is_none());
            }
        }
        for Attribute { name, value, place } in found {
            self.set_attribute(block, &name, value, place);
        }
    }

    /// Moves blocks out of custom texts. Returns the elements that changed inside.
    fn make_plain(&mut self) -> Vec<NodeId> {
        let sections = self.root().children_named("custom");
        let texts =
            sections.flat_map(|section| section.children()).filter(|text| is_block_text(*text));
        let moves: Vec<_> = texts
            .filter_map(|text| Some((text.id(), text.holder()?.id(), text.block()?.id())))
            .collect();
        let mut changed = Vec::new();
        for (text, section, block) in moves {
            let place = self.element(block).map(|block| block.place().clone());
            let (before, after) = self.outer_comments(block);
            let (before, after) = (before.to_vec(), after.to_vec());
            if let Some(section) = self.element(section) {
                let folder = paths::folder(&section.place().file).to_owned();
                self.move_paths(block, &folder);
            }
            let mut moved = Vec::new();
            for comment in before {
                moved.extend(place.clone().map(|place| self.new_comment(comment, place)));
            }
            moved.push(block);
            for comment in after {
                moved.extend(place.clone().map(|place| self.new_comment(comment, place)));
            }

            // Comments beside the CDATA stay where the text was.
            let comments: Vec<_> = self
                .child_ids(text)
                .iter()
                .copied()
                .filter(|id| matches!(self.node(*id), Some(Node::Comment(_))))
                .collect();
            let mut around = self.parent_id(text);
            changed.extend(around);
            self.replace(text, &comments);
            // An `include` that adds nothing is an error, and an empty section is
            // of no use.
            while let Some(id) = around.filter(|id| *id != section && !self.has_elements(*id)) {
                around = self.parent_id(id);
                changed.extend(around);
                self.replace(id, &[]);
            }
            changed.extend(self.parent_id(section));
            if self.child_ids(section).is_empty() {
                self.replace(section, &moved);
            } else {
                moved.insert(0, section);
                self.replace(section, &moved);
            }
        }
        changed
    }

    /// Changes the paths in a block that moves into a file in `folder`, so that
    /// they still lead to the same files.
    fn move_paths(&mut self, block: NodeId, folder: &str) {
        let main_folder = paths::folder(&self.root().place().file).to_owned();
        let mut waiting: Vec<_> = self.element(block).into_iter().collect();
        let mut changes = Vec::new();
        while let Some(element) = waiting.pop() {
            waiting.extend(element.nodes().filter_map(|node| match node {
                // What an `include` holds stays in its own file.
                Node::Element(inside) if element.name() != "include" => Some(inside),
                _ => None,
            }));
            let Some(file) = element.attribute("file") else { continue };
            let written = file.value.trim();
            // An `include` looks beside the main file first.
            let (path, folder) = match element.included_root() {
                Some(root) => (root.place().file.to_string(), main_folder.as_str()),
                None => (paths::join(paths::folder(&element.place().file), written), folder),
            };
            if paths::join(folder, written) != path
                && let Some(new) = relative(folder, &path)
            {
                changes.push((element.id(), new, file.place.clone()));
            }
        }
        for (id, path, place) in changes {
            self.set_attribute(id, "file", path, place);
        }
    }

    fn has_elements(&self, id: NodeId) -> bool {
        self.child_ids(id).iter().any(|child| self.element(*child).is_some())
    }

    /// A file with this root element and the content of `content`, which for an
    /// included file is the `include`.
    fn file_text(&self, root: NodeId, content: Element<'_>) -> String {
        let Some(root) = self.element(root) else { return String::new() };
        let (before, after) = self.outer_comments(root.id());
        let mut writer = Writer::default();
        for comment in before {
            writer.comment(comment, 0);
        }
        writer.element(root, content);
        for comment in after {
            writer.comment(comment, 0);
        }
        writer.text
    }

    /// A block as the content of CDATA.
    fn block_text(&self, block: Element<'_>) -> String {
        let mut writer = Writer { is_in_cdata: true, ..Writer::default() };
        let (before, after) = self.outer_comments(block.id());
        for comment in before {
            writer.comment(comment, 0);
        }
        writer.element(block, block);
        for comment in after {
            writer.comment(comment, 0);
        }
        writer.text
    }
}

/// How `path` is written in a file in `folder`. `None` if there is no way to say
/// it: from an absolute folder to a path in the current one, for example.
fn relative(folder: &str, path: &str) -> Option<String> {
    let folder = paths::reduce(folder);
    let mut from: Vec<_> = folder.split(paths::is_separator).collect();
    // What is behind the last separator is the name of a file.
    from.pop();
    let mut to: Vec<_> = path.split(paths::is_separator).collect();
    let shared = from.iter().zip(&to).take_while(|(a, b)| a == b).count();
    let up = from.len() - shared;
    let result = std::iter::repeat_n("..", up).chain(to.drain(shared..)).collect::<Vec<_>>();
    let result = result.join("/");
    (paths::join(&folder, &result) == path).then_some(result)
}

#[derive(Default)]
struct Writer {
    text: String,
    /// Whether the result will stand in CDATA, which `]]>` would end.
    is_in_cdata: bool,
}

/// What is still to be written. A list of this instead of functions that call
/// themselves keeps the stack small for deep files.
enum Step<'a> {
    Open(Node<'a>, usize),
    /// The end of an element, in its own line at this depth or without one.
    Close(&'a str, Option<usize>),
}

/// The depth of what stands in a line with text, where new lines would add to the
/// text.
const IN_LINE: usize = usize::MAX;

impl Writer {
    /// Writes `element` with what is inside `content`.
    fn element(&mut self, element: Element<'_>, content: Element<'_>) {
        let mut waiting = Vec::new();
        self.open(element, content, 0, &mut waiting);
        while let Some(step) = waiting.pop() {
            match step {
                Step::Open(Node::Element(element), depth) => {
                    self.open(element, element, depth, &mut waiting);
                }
                Step::Open(Node::Comment(text), depth) => self.comment(text, depth),
                Step::Open(Node::Text { text, is_cdata, .. }, _) => self.add_text(text, is_cdata),
                Step::Close(name, depth) => {
                    if let Some(depth) = depth {
                        self.indent(depth);
                    }
                    self.text.push_str("</");
                    self.text.push_str(name);
                    self.text.push('>');
                }
            }
            // The end of a line belongs to what is in it, except in texts.
            let is_open = waiting.last().is_some_and(|next| match next {
                Step::Open(_, depth) => *depth == IN_LINE,
                Step::Close(_, depth) => depth.is_none(),
            });
            if !is_open && !self.text.ends_with('\n') {
                self.text.push('\n');
            }
        }
        if !self.text.ends_with('\n') {
            self.text.push('\n');
        }
    }

    /// Writes the start of an element and plans the rest.
    fn open<'a>(
        &mut self,
        element: Element<'a>,
        content: Element<'a>,
        depth: usize,
        waiting: &mut Vec<Step<'a>>,
    ) {
        self.indent(depth);
        self.text.push('<');
        self.text.push_str(element.name());
        for attribute in element.attributes() {
            self.text.push(' ');
            self.text.push_str(&attribute.name);
            self.text.push_str("=\"");
            self.escaped(&attribute.value, true);
            self.text.push('"');
        }
        let nodes: Vec<_> =
            if element.name() == "include" { Vec::new() } else { content.nodes().collect() };
        let moved = element.block().filter(|_| nodes.is_empty() && element.value("data").is_none());
        if let Some(block) = moved {
            self.text.push_str("><![CDATA[\n");
            self.text.push_str(&block.document().block_text(block));
            self.indent(depth);
            self.text.push_str("]]>");
            waiting.push(Step::Close(element.name(), None));
            return;
        }
        if nodes.is_empty() {
            self.text.push_str("/>");
            return;
        }
        self.text.push('>');
        let has_text = nodes.iter().any(|node| matches!(node, Node::Text { .. }));
        let is_in_line = has_text || depth == IN_LINE;
        if !is_in_line {
            self.text.push('\n');
        }
        waiting.push(Step::Close(element.name(), (!is_in_line).then_some(depth)));
        let inside = if is_in_line { IN_LINE } else { depth + 1 };
        waiting.extend(nodes.into_iter().rev().map(|node| Step::Open(node, inside)));
    }

    fn comment(&mut self, text: &str, depth: usize) {
        self.indent(depth);
        self.text.push_str("<!--");
        if self.is_in_cdata {
            self.text.push_str(&text.replace("]]>", "]] >"));
        } else {
            self.text.push_str(text);
        }
        self.text.push_str("-->");
        if depth == 0 {
            self.text.push('\n');
        }
    }

    fn add_text(&mut self, text: &str, is_cdata: bool) {
        if is_cdata && !self.is_in_cdata {
            self.text.push_str("<![CDATA[");
            self.text.push_str(text);
            self.text.push_str("]]>");
        } else {
            self.escaped(text, false);
        }
    }

    /// Writes a text so that reading gives the same. `>` is always replaced, which
    /// XML does not ask for, so that `]]>` cannot occur.
    fn escaped(&mut self, text: &str, is_attribute: bool) {
        for letter in text.chars() {
            match letter {
                '&' => self.text.push_str("&amp;"),
                '<' => self.text.push_str("&lt;"),
                '>' => self.text.push_str("&gt;"),
                '\r' => self.text.push_str("&#13;"),
                '"' if is_attribute => self.text.push_str("&quot;"),
                // These would be read as spaces.
                '\n' if is_attribute => self.text.push_str("&#10;"),
                '\t' if is_attribute => self.text.push_str("&#9;"),
                _ => self.text.push(letter),
            }
        }
    }

    fn indent(&mut self, depth: usize) {
        if depth != IN_LINE {
            self.text.extend(std::iter::repeat_n("  ", depth));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paths_are_seen_from_another_folder() {
        for (folder, path, expected) in [
            ("", "a/b.csv", Some("a/b.csv")),
            ("m/", "m/a/b.csv", Some("a/b.csv")),
            ("m/n/", "m/a/b.csv", Some("../a/b.csv")),
            ("m/", "b.csv", Some("../b.csv")),
            ("/m/", "/n/b.csv", Some("../n/b.csv")),
            ("", "/n/b.csv", Some("/n/b.csv")),
            ("m/", "/n/b.csv", None),
            ("../m/", "b.csv", None),
            (r"\\?\C:\m\n\", r"\\?\C:\m\a\b.csv", Some("../a/b.csv")),
        ] {
            assert_eq!(relative(folder, path).as_deref(), expected, "{folder} {path}");
        }
    }
}

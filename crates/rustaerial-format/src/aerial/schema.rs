//! Writes the table of elements as an XML schema, for editors.

use std::collections::BTreeMap;

use super::table::{AERIAL, DEFAULT, Entry, Field, Need, VERSION, Value};
use super::units::{Per, Quantity};
use crate::document::{Document, NodeId};
use crate::report::Place;

/// The aerial block as an XML schema (XSD 1.0). `schema/aerial.xsd` is this text.
///
/// It allows some things that loading refuses, because a schema cannot say them:
/// names that do not exist, attributes that must be there but can come from a
/// default class, elements that can occur only once, and the sign of numbers.
#[must_use]
pub fn aerial_schema() -> String {
    Schema::default().write()
}

/// A schema has no places.
fn nowhere() -> Place {
    Place::whole_file("")
}

struct Schema {
    document: Document,
    /// Types of values that are used, by name, with their pattern.
    patterns: BTreeMap<String, String>,
}

impl Default for Schema {
    fn default() -> Self {
        Self { document: Document::new("xs:schema", nowhere()), patterns: BTreeMap::new() }
    }
}

impl Schema {
    fn write(mut self) -> String {
        let root = self.document.root_id();
        self.set(root, "xmlns:xs", "http://www.w3.org/2001/XMLSchema");
        let about = format!(
            " The aerial block of rustaerial, version {VERSION}. Do not edit: \
             crates/rustaerial-format/examples/schema.rs writes it. "
        );
        self.document.add_comment(root, about, nowhere());
        let block = self.add(root, "xs:element", &[("name", AERIAL.name), ("type", AERIAL.name)]);
        self.describe(
            block,
            "The block in a MuJoCo file, or the root of a file that a MuJoCo file names",
        );

        // What is in a default class has other attributes, so it is another type.
        let mut waiting = vec![(&AERIAL, false)];
        let mut written = Vec::new();
        while let Some((entry, in_defaults)) = waiting.pop() {
            let name = type_name(entry, in_defaults);
            if written.contains(&name) {
                continue;
            }
            self.add_type(entry, in_defaults, &name);
            written.push(name);
            let in_defaults = in_defaults || entry.name == DEFAULT.name;
            waiting.extend(entry.children.iter().rev().map(|child| (*child, in_defaults)));
        }

        let include = self.add(root, "xs:complexType", &[("name", "include")]);
        self.describe(include, "Its place is taken by what is inside the root element of a file");
        self.add(
            include,
            "xs:attribute",
            &[("name", "file"), ("type", "xs:string"), ("use", "required")],
        );
        for (name, pattern) in std::mem::take(&mut self.patterns) {
            let value = self.add(root, "xs:simpleType", &[("name", &name)]);
            let value = self.add(value, "xs:restriction", &[("base", "xs:string")]);
            self.add(value, "xs:pattern", &[("value", &pattern)]);
        }
        self.document.to_xml()
    }

    fn add_type(&mut self, entry: &'static Entry, in_defaults: bool, name: &str) {
        let root = self.document.root_id();
        let element = self.add(root, "xs:complexType", &[("name", name)]);
        self.describe(element, entry.about);
        if entry.is_foreign() {
            let choice = self.add(element, "xs:sequence", &[]);
            let limits = [("minOccurs", "0"), ("maxOccurs", "unbounded")];
            let any = self.add(choice, "xs:any", &limits);
            self.set(any, "processContents", "skip");
        }
        if !entry.children.is_empty() {
            let limits = [("minOccurs", "0"), ("maxOccurs", "unbounded")];
            let choice = self.add(element, "xs:choice", &limits);
            for child in entry.children {
                let child_type = type_name(child, in_defaults || entry.name == DEFAULT.name);
                self.add(choice, "xs:element", &[("name", child.name), ("type", &child_type)]);
            }
            self.add(choice, "xs:element", &[("name", "include"), ("type", "include")]);
        }
        for field in entry.fields(in_defaults) {
            self.add_attribute(element, field);
        }
        if entry.name == AERIAL.name {
            // Such as the one that names this schema.
            let others = [("namespace", "##other"), ("processContents", "skip")];
            self.add(element, "xs:anyAttribute", &others);
        }
    }

    fn add_attribute(&mut self, element: NodeId, field: &Field) {
        let attribute = self.add(element, "xs:attribute", &[("name", field.name)]);
        let mut about = field.about.to_owned();
        match field.need {
            Need::Here => self.set(attribute, "use", "required"),
            Need::Somewhere => about += ". It is needed here or in a default class",
            Need::Optional => {}
        }
        let restriction = |schema: &mut Self, base| {
            schema.describe(attribute, &about);
            let value = schema.add(attribute, "xs:simpleType", &[]);
            schema.add(value, "xs:restriction", &[("base", base)])
        };
        let simple = match field.value {
            Value::Word(words) => {
                let value = restriction(self, "xs:string");
                for word in words {
                    self.add(value, "xs:enumeration", &[("value", word)]);
                }
                return;
            }
            Value::Whole(least, most) => {
                let value = restriction(self, "xs:integer");
                self.add(value, "xs:minInclusive", &[("value", &least.to_string())]);
                self.add(value, "xs:maxInclusive", &[("value", &most.to_string())]);
                return;
            }
            Value::Name
            | Value::Class
            | Value::Battery
            | Value::Rotor
            | Value::Reference(_)
            | Value::File => "xs:string".to_owned(),
            Value::Version => self.pattern("version", format!(r"0*{VERSION}(\.[0-9]+)?")),
            Value::Numbers(quantity, count, _) => {
                if let Some((unit, _)) = quantity.units().first() {
                    about = format!("{about}. In {unit} if there is no unit behind it");
                }
                let name = quantity.name().replace(' ', "_");
                let name = if count == 1 { name } else { format!("{name}_{count}") };
                self.pattern(&name, pattern(&[quantity], Per::One, &[count]))
            }
            Value::Vector(quantity, _) => {
                if let Some((unit, _)) = quantity.units().first() {
                    about = format!("{about}. In {unit} if there is no unit behind it");
                }
                let name = format!("{}_or_3", quantity.name().replace(' ', "_"));
                self.pattern(&name, pattern(&[quantity], Per::One, &[1, 3]))
            }
            Value::Measured(per, counts, _) => {
                let unit = match per {
                    Per::One => "reading",
                    Per::RootHertz => "reading_per_root_hertz",
                    Per::RootSecond => "reading_per_root_second",
                };
                let counts: Vec<_> = counts.to_vec();
                let name = counts.iter().map(usize::to_string).collect::<Vec<_>>().join("_or_");
                let name = format!("{unit}_{name}");
                self.pattern(&name, pattern(&Quantity::MEASURED, per, &counts))
            }
        };
        self.set(attribute, "type", &simple);
        self.describe(attribute, &about);
    }

    /// Keeps the pattern of a type for later, and returns the name of the type.
    fn pattern(&mut self, name: &str, pattern: String) -> String {
        self.patterns.insert(name.to_owned(), pattern);
        name.to_owned()
    }

    fn add(&mut self, parent: NodeId, name: &str, attributes: &[(&str, &str)]) -> NodeId {
        let id = self.document.add_element(parent, name, nowhere());
        for (name, value) in attributes {
            self.set(id, name, value);
        }
        id
    }

    fn set(&mut self, id: NodeId, name: &str, value: &str) {
        self.document.set_attribute(id, name, value.to_owned(), nowhere());
    }

    fn describe(&mut self, id: NodeId, text: &str) {
        let annotation = self.add(id, "xs:annotation", &[]);
        let documentation = self.add(annotation, "xs:documentation", &[]);
        self.document.add_text(documentation, format!("{text}."), false, nowhere());
    }
}

fn type_name(entry: &Entry, in_defaults: bool) -> String {
    // A class is the same everywhere.
    let is_other = in_defaults && entry.name != DEFAULT.name;
    if is_other { format!("{}_default", entry.name) } else { entry.name.to_owned() }
}

/// What [`units::parse`](super::units::parse) accepts, except that numbers which
/// are too large match as well. The unit can be that of any of the quantities.
fn pattern(quantities: &[Quantity], per: Per, counts: &[usize]) -> String {
    let number = r"[+\-]?([0-9]+\.?[0-9]*|\.[0-9]+)([eE][+\-]?[0-9]+)?";
    let more = |count: usize| format!(r"(\s+{number}){{{}}}", count - 1);
    let more = match counts {
        [] | [1] => String::new(),
        [1, count] => format!("({})?", more(*count)),
        [count, ..] => more(*count),
    };
    let escaped = |text: &str| {
        text.chars().fold(String::new(), |all, c| {
            let is_special = matches!(c, '*' | '(' | ')');
            if is_special { format!(r"{all}\{c}") } else { format!("{all}{c}") }
        })
    };
    let mut units: Vec<_> = quantities
        .iter()
        .flat_map(|quantity| quantity.units())
        .map(|(unit, _)| escaped(unit))
        .collect();
    // Several can have the same unit.
    let mut seen = std::collections::HashSet::new();
    units.retain(|unit| seen.insert(unit.clone()));
    let units = units.join("|");
    let unit = match escaped(per.ending()) {
        _ if units.is_empty() => String::new(),
        ending if ending.is_empty() => format!(r"(\s+({units}))?"),
        ending => format!(r"(\s+({units}){ending})?"),
    };
    format!(r"\s*{number}{more}{unit}\s*")
}

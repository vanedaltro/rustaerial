//! Default classes: attributes that elements take over.

use std::collections::{BTreeMap, HashMap, HashSet};

use crate::document::{Document, Element};
use crate::report::Report;
use crate::value::Layers;

/// How many default elements may act on one element. More would make loading
/// slow, and no sensible file comes near.
const MAX_LAYERS: usize = 1000;

/// The tags that share their defaults, as all actuators do in MuJoCo.
const ACTUATORS: [&str; 12] = [
    "general",
    "motor",
    "position",
    "velocity",
    "intvelocity",
    "orientation",
    "pid",
    "damper",
    "cylinder",
    "muscle",
    "adhesion",
    "dcmotor",
];

/// Which elements share their defaults with this one. An equality of joints has the name of a
/// joint, so it counts where the element is.
fn kind(element: Element<'_>) -> &str {
    let tag = element.name();
    let is_equality = |parent: Element<'_>| parent.name() == "equality";
    match tag {
        "joint" | "tendon" if element.parent().is_some_and(is_equality) => "equality",
        _ if ACTUATORS.contains(&tag) => "actuator",
        "connect" | "weld" => "equality",
        "spatial" | "fixed" => "tendon",
        _ => tag,
    }
}

/// A class of a [`Classes`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct ClassId(usize);

impl ClassId {
    /// The class that everything has that names no other.
    pub(crate) const MAIN: Self = Self(0);
}

/// All default classes of a model.
#[derive(Clone, Debug)]
pub(crate) struct Classes<'a> {
    /// Sorted, so that suggestions do not depend on chance.
    numbers: BTreeMap<&'a str, ClassId>,
    /// By [`ClassId`].
    all: Vec<Class<'a>>,
    /// Default elements, each with the next weaker one of the same kind. Classes
    /// share them, so that a copy of a class costs little.
    layers: Vec<Layer<'a>>,
}

#[derive(Clone, Copy, Debug)]
struct Layer<'a> {
    element: Element<'a>,
    weaker: Option<usize>,
    depth: usize,
}

/// The strongest default element of each kind.
type Class<'a> = HashMap<&'a str, usize>;

impl<'a> Classes<'a> {
    pub(crate) fn read(document: &'a Document, report: &mut Report) -> Self {
        Self::inside(document.root(), report)
    }

    /// The classes of the `default` elements directly inside `root`.
    pub(crate) fn inside(root: Element<'a>, report: &mut Report) -> Self {
        let mut classes = Self {
            numbers: BTreeMap::from([("main", ClassId::MAIN)]),
            all: vec![HashMap::new()],
            layers: Vec::new(),
        };
        // Several sections at the top continue the same class.
        for section in root.children_named("default") {
            if !matches!(section.value("class"), None | Some("" | "main")) {
                let text = "the outermost default class is always 'main' and has no other name";
                report.error_at(section, "class", text);
            }
            let mut waiting = vec![(ClassId::MAIN, section)];
            while let Some((class, section)) = waiting.pop() {
                classes.fill(class, section, report);
                classes.add_inside(class, section, &mut waiting, report);
            }
        }
        classes
    }

    /// Reads a section into a class, but not the classes inside it.
    fn fill(&mut self, class: ClassId, section: Element<'a>, report: &mut Report) {
        let mut seen = HashSet::new();
        for element in section.children().filter(|element| element.name() != "default") {
            let kind = kind(element);
            let weaker = self.all[class.0].get(kind).copied();
            let depth = weaker.map_or(1, |layer| self.layers[layer].depth + 1);
            if depth > MAX_LAYERS {
                let text = format!("more than {MAX_LAYERS} defaults act on the same elements");
                report.error(element, text);
                continue;
            }
            // The check of the names reports two elements with the same tag.
            if !seen.insert(element.name()) {
                continue;
            }
            self.all[class.0].insert(kind, self.layers.len());
            self.layers.push(Layer { element, weaker, depth });
        }
    }

    /// Makes the classes inside a section, which still have to be read. As in
    /// MuJoCo they come last: they start as copies of everything else in it.
    fn add_inside(
        &mut self,
        class: ClassId,
        section: Element<'a>,
        waiting: &mut Vec<(ClassId, Element<'a>)>,
        report: &mut Report,
    ) {
        for section in section.children_named("default") {
            let name = section.value("class").unwrap_or_default();
            let id = ClassId(self.all.len());
            if name.is_empty() {
                report.error(section, "a default class inside another needs a name in 'class'");
            } else if self.numbers.contains_key(name) {
                report.error_at(section, "class", format!("the class '{name}' exists already"));
            } else {
                self.numbers.insert(name, id);
            }
            // Read also after a mistake, to find those inside.
            self.all.push(self.all[class.0].clone());
            waiting.push((id, section));
        }
    }

    /// The class that an attribute names, `otherwise` if the element does not
    /// have it. An unknown name is a mistake, also an empty one.
    pub(crate) fn named(
        &self,
        element: Element<'_>,
        attribute: &str,
        otherwise: ClassId,
        report: &mut Report,
    ) -> ClassId {
        let Some(name) = element.value(attribute) else { return otherwise };
        if let Some(&class) = self.numbers.get(name) {
            return class;
        }
        let text = format!("there is no default class '{name}'");
        report.unknown(element, attribute, name, self.numbers.keys().copied(), text);
        otherwise
    }

    /// An element with its defaults: those of its own `class`, or of `around` if
    /// it names none.
    pub(crate) fn layers(
        &self,
        element: Element<'a>,
        around: ClassId,
        report: &mut Report,
    ) -> Layers<'a> {
        let class = self.named(element, "class", around, report);
        let mut layers = vec![element];
        let mut next = self.all[class.0].get(kind(element)).copied();
        while let Some(layer) = next {
            layers.push(self.layers[layer].element);
            next = self.layers[layer].weaker;
        }
        layers.reverse();
        Layers::new(layers)
    }

    /// All default elements. Their values are checked even if nothing uses them.
    pub(crate) fn elements(&self) -> impl Iterator<Item = Element<'a>> {
        self.layers.iter().map(|layer| layer.element)
    }
}

//! Reads aerial blocks into the scene.
//!
//! Elements refer to parts of the MuJoCo model by name. When `replicate` or
//! `attach` made several copies of such a part, the element is copied with it, as
//! MuJoCo does with actuators.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::rc::Rc;

use rustaerial_model::scene::{
    Battery, Coefficient, Drag, Motor, Rotor, RotorCommand, RotorMount, Spin,
};

use super::check;
use super::table::{AERIAL, Entry, Need, POWER_TABLE, THRUST_TABLE, Value};
use crate::compile::Context;
use crate::defaults::{ClassId, Classes};
use crate::document::{Document, Element, NodeId};
use crate::names::{Affixes, Kind};
use crate::paths;
use crate::report::{Place, Report};

/// The change that simulates what is read here.
const CHANGE: &str = "add-rotor-propulsion";

/// Reads the blocks, each with the number of its source. They are checked
/// already, so wrong values are only skipped.
pub(super) fn read<'a>(context: &mut Context<'a, '_>, blocks: &[(usize, Element<'a>)]) {
    let (mut names, mut replaced) = (HashMap::new(), HashMap::new());
    for &(source, block) in blocks {
        let classes = Classes::inside(block, context.report);
        let document = context.sources[source].document;
        let mut reader = Reader {
            context: &mut *context,
            source,
            classes,
            batteries: HashMap::new(),
            insides: HashMap::new(),
            written: if source > 0 { names_in(document) } else { HashSet::new() },
            names: &mut names,
            replaced: &mut replaced,
        };
        // Rotors refer to batteries, which can stand anywhere.
        for element in block.children_named("battery") {
            reader.battery(element);
        }
        for element in block.children_named("rotor") {
            reader.rotor(element);
        }
        for element in block.children_named("drag") {
            reader.drag(element);
        }
    }
}

struct Reader<'x, 'a, 'c> {
    context: &'x mut Context<'a, 'c>,
    source: usize,
    classes: Classes<'a>,
    /// By the names in the block.
    batteries: HashMap<&'a str, Copies<'a>>,
    /// What is inside of rotors and their defaults that were read so far.
    insides: HashMap<NodeId, Inside<'a>>,
    /// The names in the file of an attached model, of which maybe only a part is
    /// attached.
    written: HashSet<(Kind, &'a str)>,
    /// Which full names are taken, by the kind of element.
    names: &'x mut HashMap<(&'static str, String), Place>,
    /// The rotors that replace actuators, by the number of the actuator.
    replaced: &'x mut HashMap<usize, Place>,
}

/// The compiled copies of a battery.
#[derive(Default)]
struct Copies<'a> {
    /// What to add when a vehicle needs its own. Only for a battery without a body.
    original: Option<(Element<'a>, Battery)>,
    /// By prefix and suffix.
    made: HashMap<(String, String), usize>,
    /// The lengths of these suffixes.
    suffixes: BTreeSet<usize>,
}

impl Copies<'_> {
    fn add(&mut self, (affixes, index): ((String, String), usize)) {
        self.suffixes.insert(affixes.1.len());
        self.made.insert(affixes, index);
    }
}

/// What is directly inside a rotor or one of its defaults.
#[derive(Clone, Copy, Default)]
struct Inside<'a> {
    motor: Option<Element<'a>>,
    thrust: Option<Element<'a>>,
    power: Option<Element<'a>>,
}

/// An element with its defaults.
struct Item<'a> {
    entry: &'static Entry,
    /// The weakest default first, the element itself last.
    layers: Vec<Element<'a>>,
}

impl<'a> Item<'a> {
    /// The strongest value of an attribute, with the element that has it.
    fn given(&self, name: &str) -> Option<(Element<'a>, &'a str)> {
        self.layers.iter().rev().find_map(|layer| Some((*layer, layer.value(name)?)))
    }

    fn word(&self, name: &str) -> Option<&'a str> {
        self.given(name).map(|(_, value)| value)
    }

    fn numbers(&self, name: &str) -> Option<Vec<f64>> {
        check::numbers(self.entry.field(name, false)?, self.word(name)?).ok()
    }

    fn number(&self, name: &str) -> Option<f64> {
        self.numbers(name)?.first().copied()
    }

    fn whole(&self, name: &str) -> Option<u32> {
        check::whole(self.entry.field(name, false)?, self.word(name)?).ok()
    }

    /// Reports needed attributes that neither the element nor its defaults have,
    /// at the element that should have them.
    fn check_needs(&self, place: Element<'_>, report: &mut Report) {
        for field in self.entry.fields(false).filter(|field| field.need == Need::Somewhere) {
            if self.given(field.name).is_none() {
                let (name, field) = (self.entry.name, field.name);
                let text = if place.name() == name {
                    format!("attribute '{field}' is missing")
                } else {
                    format!("its <{name}> needs the attribute '{field}'")
                };
                report.error(place, text);
            }
        }
    }
}

impl<'a> Reader<'_, 'a, '_> {
    /// An element of the block with its defaults.
    fn item(&mut self, element: Element<'a>) -> Option<Item<'a>> {
        let entry = AERIAL.children.iter().find(|entry| entry.name == element.name())?;
        let layers = self.classes.layers(element, ClassId::MAIN, self.context.report);
        let layers = self.context.limited(layers, element);
        let item = Item { entry, layers: layers.elements().to_vec() };
        item.check_needs(element, self.context.report);
        Some(item)
    }

    fn warn(&mut self, element: Element<'_>, what: &str, consequence: &str) {
        let text = format!("{what} read but not simulated yet{consequence}; {CHANGE} brings it");
        self.context.report.warn(element, text);
    }

    fn battery(&mut self, element: Element<'a>) {
        let Some(item) = self.item(element) else { return };
        self.warn(element, "this battery is", "");
        let mut battery = Battery {
            name: String::new(),
            body: None,
            cells: item.whole("cells").unwrap_or_default(),
            capacity: item.number("capacity").unwrap_or_default(),
            resistance: item.number("resistance").unwrap_or_default(),
        };
        let mut copies = Copies::default();
        if item.word("body").is_some() {
            for (body, affixes) in self.targets(element, &item, "body") {
                battery.body = Some(body);
                if let Some(made) = self.add_battery(element, &battery, &affixes) {
                    copies.add(made);
                }
            }
        } else {
            // One for each copy of a vehicle: see `battery_for`.
            if self.source == 0 {
                let affixes = Affixes::default();
                if let Some(made) = self.add_battery(element, &battery, &affixes) {
                    copies.add(made);
                }
            }
            copies.original = Some((element, battery));
        }
        if let Some(name) = element.value("name").filter(|name| !name.is_empty()) {
            self.batteries.entry(name).or_insert(copies);
        }
    }

    fn add_battery(
        &mut self,
        element: Element<'_>,
        battery: &Battery,
        affixes: &Affixes,
    ) -> Option<((String, String), usize)> {
        // The affixes are kept beside the name.
        let Context { names, report, .. } = &mut *self.context;
        if !names.has_room(affixes.letters(), element, report) || !self.context.count(element) {
            return None;
        }
        let name = self.name("battery", element, affixes);
        let batteries = &mut self.context.scene.aerial.batteries;
        batteries.push(Battery { name, ..battery.clone() });
        Some(((affixes.prefix.clone(), affixes.suffix.clone()), batteries.len() - 1))
    }

    fn rotor(&mut self, element: Element<'a>) {
        let Some(item) = self.item(element) else { return };
        let insides: Vec<_> = item.layers.iter().map(|layer| self.inside(*layer)).collect();
        let motors = insides.iter().filter_map(|inside| inside.motor).collect();
        let motor = self.motor(element, &item, motors);
        let thrusts = insides.iter().map(|inside| inside.thrust);
        let powers = insides.iter().map(|inside| inside.power);
        let has_actuator = element.attribute("actuator").is_some();
        self.warn(
            element,
            if motor.is_some() { "this rotor and its motor are" } else { "this rotor is" },
            if has_actuator { ", so the actuator keeps its plain thrust" } else { "" },
        );
        let rotor = Rotor {
            name: String::new(),
            mount: RotorMount::Site(0),
            spin: match item.word("spin") {
                Some("ccw") => Spin::Counterclockwise,
                _ => Spin::Clockwise,
            },
            command: match item.word("command") {
                Some("speed") => RotorCommand::Speed,
                Some("throttle") => RotorCommand::Throttle,
                _ => RotorCommand::Thrust,
            },
            diameter: item.number("diameter").unwrap_or_default(),
            inertia: item.number("inertia"),
            thrust: self.coefficient(element, &item, "ct", THRUST_TABLE, thrusts),
            power: self.coefficient(element, &item, "cp", POWER_TABLE, powers),
            battery: None,
            motor,
        };
        let attribute = match (element.attribute("actuator"), element.attribute("site")) {
            (Some(_), None) => "actuator",
            (None, Some(_)) => "site",
            (actuator, _) => {
                let problem = if actuator.is_some() { ", not both" } else { "" };
                let text = format!("a rotor needs either an 'actuator' or a 'site'{problem}");
                self.context.report.error(element, text);
                return;
            }
        };
        for (index, affixes) in self.targets(element, &item, attribute) {
            if !self.context.count(element) {
                return;
            }
            let mount = if attribute == "site" {
                RotorMount::Site(index)
            } else {
                self.replace_actuator(index, element);
                RotorMount::Actuator(index)
            };
            let name = self.name("rotor", element, &affixes);
            let battery = self.battery_for(&item, &affixes);
            let rotor = Rotor { name, mount, battery, ..rotor.clone() };
            self.context.scene.aerial.rotors.push(rotor);
        }
    }

    fn replace_actuator(&mut self, actuator: usize, element: Element<'_>) {
        if let Some(first) = self.replaced.insert(actuator, element.place().clone()) {
            let text = format!("the rotor at {first} replaces this actuator already");
            self.context.report.error_at(element, "actuator", text);
        }
    }

    /// The elements inside a rotor or inside a default for rotors.
    fn inside(&mut self, rotor: Element<'a>) -> Inside<'a> {
        if let Some(known) = self.insides.get(&rotor.id()) {
            return *known;
        }
        let mut inside = Inside::default();
        for child in rotor.children() {
            let place = match (child.name(), child.value("name")) {
                ("motor", _) => &mut inside.motor,
                ("table", Some(THRUST_TABLE)) => &mut inside.thrust,
                ("table", Some(POWER_TABLE)) => &mut inside.power,
                _ => continue,
            };
            let first = place.replace(child).filter(|_| child.name() == "table");
            if let Some(first) = first {
                let text = format!("this rotor has the same table already at {}", first.place());
                self.context.report.error_at(child, "name", text);
            }
        }
        self.insides.insert(rotor.id(), inside);
        inside
    }

    fn motor(
        &mut self,
        rotor: Element<'a>,
        item: &Item<'a>,
        layers: Vec<Element<'a>>,
    ) -> Option<Motor> {
        let entry = item.entry.children.iter().find(|entry| entry.name == "motor")?;
        let motor = Item { entry, layers };
        let place = *motor.layers.last()?;
        // The rotor is what is incomplete if only its defaults have a motor.
        let is_own = place.holder().is_some_and(|holder| holder.id() == rotor.id());
        motor.check_needs(if is_own { place } else { rotor }, self.context.report);
        Some(Motor {
            speed_constant: motor.number("kv").unwrap_or_default(),
            resistance: motor.number("resistance").unwrap_or_default(),
            no_load_current: motor.number("no_load_current").unwrap_or_default(),
        })
    }

    /// A coefficient of a propeller. `tables` are those of each layer of the rotor.
    /// The strongest layer that has one of the two decides, and in the same layer
    /// the table, since it is the more exact description.
    fn coefficient(
        &mut self,
        element: Element<'_>,
        item: &Item<'a>,
        attribute: &str,
        table: &str,
        tables: impl DoubleEndedIterator<Item = Option<Element<'a>>> + ExactSizeIterator,
    ) -> Coefficient {
        let mut layers = item.layers.iter().zip(tables).rev();
        let strongest =
            layers.find(|(layer, table)| table.is_some() || layer.attribute(attribute).is_some());
        let Some((_, found)) = strongest else {
            let text = format!("a rotor needs the attribute '{attribute}' or a table {table}");
            self.context.report.error(element, text);
            return Coefficient::Constant(0.0);
        };
        let Some(found) = found else {
            return Coefficient::Constant(item.number(attribute).unwrap_or_default());
        };
        let file = found.value("file").unwrap_or_default().trim();
        if file.is_empty() {
            return Coefficient::Table(String::new());
        }
        let path = paths::join(paths::folder(&found.place().file), file);
        if self.context.files.exists(&path) {
            return Coefficient::Table(path);
        }
        let text = format!("there is no file '{path}'");
        self.context.report.error_at(found, "file", text);
        Coefficient::Table(String::new())
    }

    fn drag(&mut self, element: Element<'a>) {
        let Some(item) = self.item(element) else { return };
        self.warn(element, "this drag is", "");
        let area = item.numbers("area").and_then(|area| area.try_into().ok()).unwrap_or_default();
        let coefficient = item.number("cd").unwrap_or_default();
        for (body, affixes) in self.targets(element, &item, "body") {
            if !self.context.count(element) {
                return;
            }
            let name = self.name("drag", element, &affixes);
            self.context.scene.aerial.drags.push(Drag { name, body, area, coefficient });
        }
    }

    /// The compiled parts that an attribute means: one, or all copies of it.
    fn targets(
        &mut self,
        element: Element<'_>,
        item: &Item<'_>,
        attribute: &str,
    ) -> Vec<(usize, Rc<Affixes>)> {
        let Some(name) = element.value(attribute) else { return Vec::new() };
        let value = item.entry.field(attribute, false).map(|field| field.value);
        let Some(Value::Reference(kind)) = value else { return Vec::new() };
        let Context { names, report, .. } = &mut *self.context;
        let copies = names.copies(kind, self.source, name);
        // Full names, such as that of one copy, are valid too.
        let full = if copies.is_empty() { &[name.to_owned()] } else { copies };
        // Only a part of the other model may be attached. As with its actuators,
        // what belongs to the rest is left out.
        if copies.is_empty() && self.written.contains(&(kind, name)) {
            return Vec::new();
        }
        let find = |name: &String| names.find(kind, name, element, attribute, report);
        let found = full.iter().filter_map(find);
        found.map(|found| (found.index, Rc::clone(&found.affixes))).collect()
    }

    /// The battery of a rotor. Each copy of a vehicle has its own: the one whose
    /// name got the same additions, apart from those of copies inside the vehicle.
    fn battery_for(&mut self, item: &Item<'a>, rotor: &Affixes) -> Option<usize> {
        let (element, name) = item.given("battery")?;
        let Some(copies) = self.batteries.get(name) else {
            let names = self.batteries.keys().copied();
            let text = format!("there is no battery '{name}'");
            self.context.report.unknown(element, "battery", name, names, text);
            return None;
        };
        // A copy inside a vehicle adds to the front of the suffix.
        let Affixes { prefix, suffix, .. } = rotor;
        let ends = copies.suffixes.iter().rev().filter_map(|length| {
            let start = suffix.len().checked_sub(*length)?;
            Some((prefix.clone(), suffix.get(start..)?.to_owned()))
        });
        if let Some(index) = ends.into_iter().find_map(|key| copies.made.get(&key)) {
            return Some(*index);
        }
        if let Some((original, battery)) = copies.original.clone() {
            // The first rotor of another attached vehicle. Without a body, nothing
            // says that copies by `replicate` need one each, so they share it.
            let affixes = Affixes { prefix: prefix.clone(), ..Affixes::default() };
            let made = self.add_battery(original, &battery, &affixes)?;
            let index = made.1;
            self.batteries.get_mut(name)?.add(made);
            return Some(index);
        }
        let count = copies.made.len();
        if count == 1 {
            return copies.made.values().next().copied();
        }
        if count > 0 {
            let text =
                format!("the battery '{name}' has {count} copies, and none is on this vehicle");
            self.context.report.error_at(element, "battery", text);
        }
        None
    }

    /// The full name of a copy, which no other of its kind may have.
    fn name(&mut self, kind: &'static str, element: Element<'_>, affixes: &Affixes) -> String {
        let written = element.value("name").unwrap_or_default();
        let Context { names, report, .. } = &mut *self.context;
        if written.is_empty() || !names.has_room(affixes.letters() + written.len(), element, report)
        {
            return String::new();
        }
        let name = affixes.name(written);
        let key = (kind, name.clone());
        if let Some(first) = self.names.get(&key) {
            let text = format!("the name '{name}' is already that of the {kind} at {first}");
            self.context.report.error_at(element, "name", text);
            return String::new();
        }
        self.names.insert(key, element.place().clone());
        name
    }
}

/// All names in a model file that a block can mean.
fn names_in(document: &Document) -> HashSet<(Kind, &str)> {
    let kind = |element: Element<'_>| match element.name() {
        "body" => Some(Kind::Body),
        "site" => Some(Kind::Site),
        "joint" | "freejoint" => Some(Kind::Joint),
        _ if element.holder()?.name() == "actuator" => Some(Kind::Actuator),
        _ => None,
    };
    document
        .elements()
        .filter_map(|element| Some((kind(element)?, element.value("name")?)))
        .collect()
}

//! Reads aerial blocks: their rotors, batteries and drag areas. [`sensors`](super::sensors)
//! reads the rest.
//!
//! Elements refer to parts of the MuJoCo model by name. When `replicate` or
//! `attach` made several copies of such a part, the element is copied with it, as
//! MuJoCo does with actuators.

use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::rc::Rc;

use rustaerial_math::Vec3;
use rustaerial_model::{
    ActuatorSpec, BatterySpec, BodyHandle, CoefficientSpec, DragSpec, Dynamics, Motor, MountSpec,
    Range, RotorCommand, RotorDrive, RotorSpec, Spin,
};

use super::check;
use super::curves::Coefficient;
use super::table::{
    AERIAL, Entry, KV, Need, POWER_TABLE, RESISTANCE, SPEED, THRUST_TABLE, TIME_CONSTANT, Value,
};
use super::tables::Tables;
use crate::compile::{Context, Origin};
use crate::defaults::{ClassId, Classes};
use crate::document::{Document, Element, NodeId};
use crate::names::{Affixes, Kind};
use crate::report::{Place, Report};

/// The voltages of a lithium polymer cell without current: full, and when the charge
/// ends that its data sheet promises. The line between them stands for the real
/// curve, which is flatter in the middle.
const FULL_CELL: f64 = 4.2;
const EMPTY_CELL: f64 = 3.2;

/// How much the torque in the gear of a replaced motor may differ from that of the
/// rotor before there is a warning. Smaller differences come from rounded values.
const GEAR_TOLERANCE: f64 = 0.05;

/// Reads the blocks, each with the number of its source. They are checked
/// already, so wrong values are only skipped.
pub(super) fn read<'a>(context: &mut Context<'a, '_>, blocks: &[(usize, Element<'a>)]) {
    let mut shared = Shared { handles: context.body_handles(), ..Shared::default() };
    let mut classes: Vec<_> =
        blocks.iter().map(|(_, block)| Classes::inside(*block, context.report)).collect();
    for ((source, block), classes) in blocks.iter().zip(&mut classes) {
        let mut reader = Reader::new(context, *source, classes, &mut shared);
        for element in block.children_named("place") {
            reader.place(element);
        }
        // The place says where north is.
        reader.air(*block);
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
        for element in block.children_named("aerodynamics") {
            reader.aerodynamics(element);
        }
        for element in block.children_named("aircraft") {
            reader.aircraft(element);
        }
        for element in block.children_named("controller") {
            reader.controller(element);
        }
        reader.sensors(*block);
    }
    // The main file can name sensors of others, so all must be there.
    for ((source, block), classes) in blocks.iter().zip(&mut classes) {
        let mut reader = Reader::new(context, *source, classes, &mut shared);
        for element in block.children_named("sensor_errors") {
            reader.sensor_errors(element);
        }
    }
}

/// What the blocks of all files have together.
#[derive(Default)]
struct Shared {
    /// Which full names are taken, by the kind of element.
    names: HashMap<(&'static str, String), Place>,
    /// The rotors that replace actuators, by the number of the actuator.
    replaced: HashMap<usize, Place>,
    /// The elements that give errors to sensors, by the number of the sensor.
    with_errors: HashMap<usize, Place>,
    tables: Tables,
    /// Of all bodies, by their numbers.
    handles: Vec<BodyHandle>,
}

pub(super) struct Reader<'x, 'a, 'c> {
    pub(super) context: &'x mut Context<'a, 'c>,
    pub(super) source: usize,
    classes: &'x mut Classes<'a>,
    /// By the names in the block.
    batteries: HashMap<&'a str, Copies<'a>>,
    /// The copies of each rotor.
    rotors: HashMap<&'a str, Vec<(Rc<Affixes>, usize)>>,
    /// What is inside of rotors and their defaults that were read so far.
    insides: HashMap<NodeId, Inside<'a>>,
    /// The names in the file of an attached model, of which maybe only a part is
    /// attached.
    written: HashSet<(Kind, &'a str)>,
    /// Which full names are taken, by the kind of element.
    names: &'x mut HashMap<(&'static str, String), Place>,
    /// The rotors that replace actuators, by the number of the actuator.
    replaced: &'x mut HashMap<usize, Place>,
    /// The elements that give errors to sensors, by the number of the sensor.
    pub(super) with_errors: &'x mut HashMap<usize, Place>,
    tables: &'x mut Tables,
    /// Of all bodies, by their numbers.
    pub(super) handles: &'x [BodyHandle],
}

impl<'x, 'a, 'c> Reader<'x, 'a, 'c> {
    fn new(
        context: &'x mut Context<'a, 'c>,
        source: usize,
        classes: &'x mut Classes<'a>,
        shared: &'x mut Shared,
    ) -> Self {
        let document = context.sources[source].document;
        let Shared { names, replaced, with_errors, tables, handles } = shared;
        Self {
            context,
            source,
            classes,
            batteries: HashMap::new(),
            rotors: HashMap::new(),
            insides: HashMap::new(),
            written: names_in(document),
            names,
            replaced,
            with_errors,
            tables,
            handles,
        }
    }
}

/// The compiled copies of a battery.
#[derive(Default)]
struct Copies<'a> {
    /// What to add when a vehicle needs its own. Only for a battery without a body.
    original: Option<(Element<'a>, BatterySpec, Origin)>,
    /// By prefix and suffix. Sorted, so that sensors have the same order every time.
    made: BTreeMap<(String, String), usize>,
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
pub(super) struct Item<'a> {
    pub(super) entry: &'static Entry,
    /// The weakest default first, the element itself last.
    pub(super) layers: Vec<Element<'a>>,
    /// Whether a value is missing or wrong. That is reported once, but every
    /// element that uses the same default has the problem.
    pub(super) is_broken: Cell<bool>,
}

impl<'a> Item<'a> {
    pub(super) fn new(entry: &'static Entry, layers: Vec<Element<'a>>) -> Self {
        Self { entry, layers, is_broken: Cell::new(false) }
    }

    /// The strongest value of an attribute, with the element that has it.
    fn given(&self, name: &str) -> Option<(Element<'a>, &'a str)> {
        self.layers.iter().rev().find_map(|layer| Some((*layer, layer.value(name)?)))
    }

    pub(super) fn word(&self, name: &str) -> Option<&'a str> {
        self.given(name).map(|(_, value)| value)
    }

    pub(super) fn numbers(&self, name: &str) -> Option<Vec<f64>> {
        let found = check::numbers(self.entry.field(name, false)?, self.word(name)?);
        self.is_broken.set(self.is_broken.get() || found.is_err());
        found.ok()
    }

    pub(super) fn number(&self, name: &str) -> Option<f64> {
        self.numbers(name)?.first().copied()
    }

    fn whole(&self, name: &str) -> Option<u32> {
        let found = check::whole(self.entry.field(name, false)?, self.word(name)?);
        self.is_broken.set(self.is_broken.get() || found.is_err());
        found.ok()
    }

    /// Reports needed attributes that neither the element nor its defaults have.
    fn check_needs(&self, place: Element<'_>, report: &mut Report) {
        for field in self.entry.fields(false).filter(|field| field.need == Need::Somewhere) {
            if self.given(field.name).is_none() {
                self.is_broken.set(true);
                report.error(place, format!("attribute '{}' is missing", field.name));
            }
        }
    }
}

impl<'a> Reader<'_, 'a, '_> {
    /// An element of the block with its defaults.
    pub(super) fn item(&mut self, element: Element<'a>) -> Option<Item<'a>> {
        let entry = AERIAL.children.iter().find(|entry| entry.name == element.name())?;
        let layers = self.classes.layers(element, ClassId::MAIN, self.context.report);
        let layers = self.context.limited(layers, element);
        let item = Item::new(entry, layers.elements().to_vec());
        item.check_needs(element, self.context.report);
        Some(item)
    }

    /// Where a part of the builder comes from. `errors` is how many there were before
    /// it was read.
    pub(super) fn origin(&self, element: Element<'_>, errors: usize, item: &Item<'_>) -> Origin {
        let mut origin = Origin::new(element, errors, self.context.report);
        origin.has_errors |= item.is_broken.get();
        origin
    }

    fn battery(&mut self, element: Element<'a>) {
        let errors = self.context.report.errors();
        let Some(item) = self.item(element) else { return };
        let cells = f64::from(item.whole("cells").unwrap_or_default());
        let battery = BatterySpec {
            name: String::new(),
            full_voltage: FULL_CELL * cells,
            empty_voltage: EMPTY_CELL * cells,
            capacity: item.number("capacity").unwrap_or_default(),
            resistance: item.number("resistance").unwrap_or_default(),
        };
        let origin = self.origin(element, errors, &item);
        let mut copies = Copies::default();
        if item.word("body").is_some() {
            for (_, affixes) in self.targets(element, &item, "body") {
                if let Some(made) = self.add_battery(element, &battery, &origin, &affixes) {
                    copies.add(made);
                }
            }
        } else {
            // One for each copy of a vehicle: see `battery_for`.
            if self.source == 0 {
                let affixes = Affixes::default();
                if let Some(made) = self.add_battery(element, &battery, &origin, &affixes) {
                    copies.add(made);
                }
            }
            copies.original = Some((element, battery, origin));
        }
        if let Some(name) = element.value("name").filter(|name| !name.is_empty()) {
            self.batteries.entry(name).or_insert(copies);
        }
    }

    fn add_battery(
        &mut self,
        element: Element<'_>,
        battery: &BatterySpec,
        origin: &Origin,
        affixes: &Affixes,
    ) -> Option<((String, String), usize)> {
        // The affixes are kept beside the name.
        let Context { names, report, .. } = &mut *self.context;
        if !names.has_room(affixes.letters(), element, report) || !self.context.count(element) {
            return None;
        }
        let name = self.name("battery", element, affixes);
        self.context.origins.batteries.push(origin.clone());
        let index = self.context.builder.add_battery(BatterySpec { name, ..battery.clone() });
        Some(((affixes.prefix.clone(), affixes.suffix.clone()), index))
    }

    fn rotor(&mut self, element: Element<'a>) {
        let errors = self.context.report.errors();
        let Some(item) = self.item(element) else { return };
        let insides: Vec<_> = item.layers.iter().map(|layer| self.inside(*layer)).collect();
        let drive = self.drive(element, &item, &insides);
        let rotor = RotorSpec {
            name: String::new(),
            actuator: 0,
            place: None,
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
            inertia: item.number("inertia").unwrap_or_default(),
            thrust: self.coefficient(element, &item, Coefficient::Thrust, &insides),
            power: self.coefficient(element, &item, Coefficient::Power, &insides),
            drive,
        };
        if let (RotorDrive::Lag(_), Some((place, _))) = (rotor.drive, item.given("battery")) {
            let text = "the battery has no effect: only a motor with 'kv' and 'resistance' uses it";
            self.context.report.warn_at(place, "battery", text);
        }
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
        for (copy, (index, affixes)) in
            self.targets(element, &item, attribute).into_iter().enumerate()
        {
            if !self.context.count(element) {
                return;
            }
            // The points of the first were counted when the tables were read.
            if copy > 0 && !self.tables.count_copy(&rotor, element, self.context.report) {
                return;
            }
            let mut rotor =
                RotorSpec { name: self.name("rotor", element, &affixes), ..rotor.clone() };
            let battery = self.battery_for(&item, &affixes);
            if let RotorDrive::Motor { battery: place, .. } = &mut rotor.drive {
                *place = battery.unwrap_or_default();
            }
            if attribute == "site" {
                let Some(place) = self.context.mount(index, self.handles) else { continue };
                self.add_control(element, &mut rotor, place);
            } else {
                rotor.actuator = index;
                self.replace_actuator(element, &rotor);
            }
            let origin = self.origin(element, errors, &item);
            self.context.origins.rotors.push(origin);
            let number = self.context.builder.add_rotor(rotor);
            if let Some(name) = element.value("name").filter(|name| !name.is_empty()) {
                self.rotors.entry(name).or_default().push((affixes, number));
            }
        }
    }

    /// Puts a rotor at a site. It gets a control value of its own, behind those of
    /// all actuators and with the name of the rotor.
    fn add_control(&mut self, element: Element<'_>, rotor: &mut RotorSpec, place: MountSpec) {
        let Context { names, report, builder, origins, .. } = &mut *self.context;
        let mut name = rotor.name.clone();
        if let Some(first) = names.get(Kind::Actuator, &name) {
            let first = &first.place;
            let text = format!(
                "the control value of a rotor at a site has the name of the rotor, and '{name}' \
                 is already that of the actuator at {first}"
            );
            report.error_at(element, "name", text);
            name.clear();
        }
        origins.actuators.push(Origin::new(element, report.errors(), report));
        rotor.actuator = builder.add_actuator(ActuatorSpec { name, ..ActuatorSpec::default() });
        rotor.place = Some(place);
    }

    /// Notes that a rotor replaces its actuator, and says what of that is lost.
    fn replace_actuator(&mut self, element: Element<'_>, rotor: &RotorSpec) {
        let report = &mut *self.context.report;
        if let Some(first) = self.replaced.insert(rotor.actuator, element.place().clone()) {
            let text = format!("the rotor at {first} replaces this actuator already");
            report.error_at(element, "actuator", text);
        }
        let Some(actuator) = self.context.builder.actuators().get(rotor.actuator) else { return };
        if goes_below_zero(actuator) {
            let text = "the control range of this actuator goes below zero, but a rotor does not \
                        turn the other way: it stands still then";
            report.warn_at(element, "actuator", text);
        }
        if rotor.command == RotorCommand::Thrust
            && let Some((given, expected)) = other_torque(actuator, rotor)
        {
            let text = format!(
                "the gear of this actuator has a torque of {given:.4} for each unit of thrust, \
                 which is not used: 'ct', 'cp' and 'diameter' of the rotor give {expected:.4}"
            );
            report.warn_at(element, "actuator", text);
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

    /// What turns a rotor. Its battery is not known yet.
    ///
    /// A motor is described in one of two ways. The strongest layer that says
    /// something about either decides.
    fn drive(
        &mut self,
        rotor: Element<'a>,
        item: &Item<'a>,
        insides: &[Inside<'a>],
    ) -> RotorDrive<f64> {
        // The speed is always the commanded one.
        let ideal = RotorDrive::Lag(0.0);
        let layers: Vec<_> = insides.iter().filter_map(|inside| inside.motor).collect();
        let Some(&last) = layers.last() else { return ideal };
        let entry = item.entry.children.iter().find(|entry| entry.name == last.name());
        let Some(entry) = entry else { return ideal };
        let motor = Item::new(entry, layers);
        // The rotor is what is incomplete if only its defaults have a motor.
        let is_own = last.holder().is_some_and(|holder| holder.id() == rotor.id());
        let report = &mut *self.context.report;
        let place = if is_own { last } else { rotor };
        let is_electric = |layer: &Element<'_>| {
            [KV, RESISTANCE].iter().any(|name| layer.attribute(name).is_some())
        };
        let has_time = |layer: &Element<'_>| layer.attribute(TIME_CONSTANT).is_some();
        let strongest = motor.layers.iter().rposition(|at| is_electric(at) || has_time(at));
        let (_, stronger) = motor.layers.split_at(strongest.map_or(0, |index| index + 1));
        let drive = match strongest.map(|index| &motor.layers[index]) {
            None => {
                report.error(place, "a motor needs 'kv' and 'resistance', or 'time_constant'");
                ideal
            }
            Some(given) if has_time(given) => {
                if given.attributes().len() > 1 {
                    let text = "a motor has either 'time_constant', or the values of a data sheet";
                    report.error_at(*given, TIME_CONSTANT, text);
                }
                for (layer, name) in stronger.iter().flat_map(|layer| {
                    ["no_load_current", "current_limit"].map(|name| (*layer, name))
                }) {
                    if layer.attribute(name).is_some() {
                        let text = format!(
                            "'{name}' has no effect without 'kv' and 'resistance': the default at \
                             {} gives this motor a 'time_constant'",
                            given.place()
                        );
                        report.error_at(layer, name, text);
                    }
                }
                RotorDrive::Lag(motor.number(TIME_CONSTANT).unwrap_or_default())
            }
            Some(_) => {
                for name in [KV, RESISTANCE] {
                    if motor.given(name).is_none() {
                        let text = if is_own {
                            format!("attribute '{name}' is missing")
                        } else {
                            format!("its <motor> needs the attribute '{name}'")
                        };
                        report.error(place, text);
                    }
                }
                let motor = Motor {
                    speed_constant: motor.number(KV).unwrap_or_default(),
                    resistance: motor.number(RESISTANCE).unwrap_or_default(),
                    no_load_current: motor.number("no_load_current").unwrap_or_default(),
                    current_limit: motor.number("current_limit"),
                };
                for (name, why) in [
                    ("inertia", "how fast an electric motor turns a rotor depends on it"),
                    ("battery", "an electric motor needs one"),
                ] {
                    if item.given(name).is_none() {
                        report.error(rotor, format!("attribute '{name}' is missing: {why}"));
                    }
                }
                RotorDrive::Motor { motor, battery: 0 }
            }
        };
        if motor.is_broken.get() {
            item.is_broken.set(true);
        }
        drive
    }

    /// A coefficient of a propeller. The strongest layer that has the attribute or
    /// the table decides, and in the same layer the table, since it is the more exact
    /// description.
    fn coefficient(
        &mut self,
        element: Element<'_>,
        item: &Item<'a>,
        coefficient: Coefficient,
        insides: &[Inside<'a>],
    ) -> CoefficientSpec {
        let (attribute, name) = match coefficient {
            Coefficient::Thrust => ("ct", THRUST_TABLE),
            Coefficient::Power => ("cp", POWER_TABLE),
        };
        let tables = insides.iter().map(|inside| match coefficient {
            Coefficient::Thrust => inside.thrust,
            Coefficient::Power => inside.power,
        });
        let mut layers = item.layers.iter().zip(tables).rev();
        let strongest =
            layers.find(|(layer, table)| table.is_some() || layer.attribute(attribute).is_some());
        let report = &mut *self.context.report;
        let Some((_, found)) = strongest else {
            let text = format!("a rotor needs the attribute '{attribute}' or a table {name}");
            report.error(element, text);
            return CoefficientSpec::Constant(0.0);
        };
        let Some(found) = found else {
            return CoefficientSpec::Constant(item.number(attribute).unwrap_or_default());
        };
        let entry = item.entry.children.iter().find(|entry| entry.name == found.name());
        let speed = entry.and_then(|entry| {
            let table = Item::new(entry, vec![found]);
            let speed = table.number(SPEED);
            item.is_broken.set(item.is_broken.get() || table.is_broken.get());
            speed
        });
        if found.attribute(SPEED).is_some() && speed.is_none() {
            return CoefficientSpec::Constant(0.0);
        }
        let points = self.tables.points(found, coefficient, speed, self.context.files, report);
        item.is_broken.set(item.is_broken.get() || points.is_none());
        CoefficientSpec::Table(points.unwrap_or_default())
    }

    fn drag(&mut self, element: Element<'a>) {
        let errors = self.context.report.errors();
        let Some(item) = self.item(element) else { return };
        let area = item.numbers("area").and_then(|area| area.try_into().ok()).unwrap_or_default();
        let coefficient = item.number("cd").unwrap_or_default();
        for (body, affixes) in self.targets(element, &item, "body") {
            if !self.context.count(element) {
                return;
            }
            // The engine has no names for drag areas, but two may not have the same.
            self.name("drag", element, &affixes);
            let Some(&body) = self.handles.get(body) else { continue };
            let origin = self.origin(element, errors, &item);
            self.context.origins.drags.push(origin);
            self.context.builder.add_drag(DragSpec {
                body,
                area: Vec3::from_array(area),
                coefficient,
            });
        }
    }

    /// The compiled parts that an attribute means: one, or all copies of it.
    pub(super) fn targets(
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
        // what belongs to the rest is left out. Sensors can also be missing in the main
        // file, if there is a warning or if a flag turns them off.
        let can_be_missing = self.source > 0 || kind == Kind::Sensor;
        if copies.is_empty() && can_be_missing && self.written.contains(&(kind, name)) {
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
        if let Some((original, battery, origin)) = copies.original.clone() {
            // The first rotor of another attached vehicle. Without a body, nothing
            // says that copies by `replicate` need one each, so they share it.
            let affixes = Affixes { prefix: prefix.clone(), ..Affixes::default() };
            let made = self.add_battery(original, &battery, &origin, &affixes)?;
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

    /// The copies of the rotor that a sensor names.
    pub(super) fn rotor_copies(&mut self, element: Element<'a>) -> Vec<(Rc<Affixes>, usize)> {
        let name = element.value("rotor").unwrap_or_default();
        if let Some(copies) = self.rotors.get(name) {
            return copies.clone();
        }
        // It can belong to a part that is not attached, or have a mistake.
        if !self.written.contains(&(Kind::Rotor, name)) {
            let names = self.rotors.keys().copied();
            let text = format!("there is no rotor '{name}'");
            self.context.report.unknown(element, "rotor", name, names, text);
        }
        Vec::new()
    }

    /// The copies of the battery that a sensor names.
    pub(super) fn battery_copies(&mut self, element: Element<'a>) -> Vec<(Rc<Affixes>, usize)> {
        let name = element.value("battery").unwrap_or_default();
        let Some(copies) = self.batteries.get(name) else {
            let names = self.batteries.keys().copied();
            let text = format!("there is no battery '{name}'");
            self.context.report.unknown(element, "battery", name, names, text);
            return Vec::new();
        };
        if copies.made.is_empty() && copies.original.is_some() {
            let text = "no rotor uses this battery here, so there is nothing to measure";
            self.context.report.warn_at(element, "battery", text);
        }
        let affixes = |(prefix, suffix): &(String, String)| {
            let (prefix, suffix) = (prefix.clone(), suffix.clone());
            Rc::new(Affixes { prefix, suffix, ..Affixes::default() })
        };
        copies.made.iter().map(|(key, index)| (affixes(key), *index)).collect()
    }

    /// The full name of a copy, which no other of its kind may have.
    pub(super) fn name(
        &mut self,
        kind: &'static str,
        element: Element<'_>,
        affixes: &Affixes,
    ) -> String {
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

/// Whether an actuator can be told to push backwards.
fn goes_below_zero(actuator: &ActuatorSpec) -> bool {
    // An integrator is told how fast to change, not what to reach.
    let is_plain = actuator.bias == [0.0; 3] && actuator.dynamics != Dynamics::Integrator;
    let lowest =
        |range: Range<f64>| (range.lower * actuator.gain[0]).min(range.upper * actuator.gain[0]);
    is_plain && actuator.control_range.is_some_and(|range| lowest(range) < 0.0)
}

/// The torque that an actuator has for each unit of thrust, and that of the rotor in
/// its place, if they differ much. A gear without torque leaves it out on purpose.
fn other_torque(actuator: &ActuatorSpec, rotor: &RotorSpec) -> Option<(f64, f64)> {
    let [x, y, z, u, v, w] = actuator.gear;
    let (force, torque) = (Vec3::new(x, y, z), Vec3::new(u, v, w));
    let given = torque.norm() / force.norm();
    let expected = rotor.torque_per_thrust()?;
    let axis = force * (1.0 / force.norm());
    // The builder checks the sign. Here a part across the thrust counts too.
    let along = axis * torque.dot(axis);
    let across = (torque - along).norm() / force.norm();
    let difference = (along.norm() / force.norm() - expected).hypot(across);
    // With values that are not finite, or without a diameter, there is an error somewhere else.
    (given > 0.0 && expected > 0.0 && difference > GEAR_TOLERANCE * expected)
        .then_some((given, expected))
}

/// All names in a model file that a block can mean.
fn names_in(document: &Document) -> HashSet<(Kind, &str)> {
    let kind = |element: Element<'_>| match element.name() {
        "body" => Some(Kind::Body),
        "site" => Some(Kind::Site),
        "joint" | "freejoint" => Some(Kind::Joint),
        "rotor" => Some(Kind::Rotor),
        _ => match element.holder()?.name() {
            "actuator" => Some(Kind::Actuator),
            "sensor" => Some(Kind::Sensor),
            _ => super::sensors::is_sensor(element).then_some(Kind::Sensor),
        },
    };
    document
        .elements()
        .filter_map(|element| Some((kind(element)?, element.value("name")?)))
        .collect()
}

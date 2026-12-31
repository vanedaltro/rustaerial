//! What can be typed or chosen during an import: each setting as a field with text in it.
//!
//! The window shows whatever fields there are, and hands back what somebody typed. Lengths are
//! in mm and masses in g, as people know them from CAD programs and scales; the settings
//! have m and kg.

use rustaerial_cad::{
    AxesSettings, BatterySettings, Direction, JointKind, MotorSettings, PartSettings, Role,
    SensorKind, Settings, Spin, Unit,
};

use super::Thing;

/// Which setting a field is for. Those of parts and things are about the chosen one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[allow(missing_docs, reason = "the labels of the fields say it")]
pub enum Key {
    Unit,
    Up,
    Front,
    Origin(usize),
    Title,
    Weighed,
    Density,
    PartRole,
    PartMass,
    PartDensity,
    PartWall,
    PartHull,
    Name,
    Place(usize),
    Axis(usize),
    Toward,
    Spin,
    Diameter,
    Ct,
    Cp,
    MaxThrust,
    Inertia,
    JointKind,
    From,
    To,
    SensorKind,
    Cells,
    Capacity,
    BatteryResistance,
    Kv,
    MotorResistance,
    NoLoadCurrent,
}

/// A setting that somebody can change.
#[derive(Clone, Debug, PartialEq)]
pub struct Field {
    /// Which one.
    pub key: Key,
    /// What it is called, with its unit.
    pub label: String,
    /// What it is good for, or what an empty field means.
    pub help: &'static str,
    /// What is in it.
    pub content: Content,
}

/// What a field has.
#[derive(Clone, Debug, PartialEq)]
pub enum Content {
    /// Text or a number, which can be empty.
    Text(String),
    /// One of some words. None of them is chosen if somebody still has to decide.
    Choice(Vec<String>, Option<usize>),
    /// Yes or no.
    Flag(bool),
}

const ROLES: [(&str, Role); 5] = [
    ("Body", Role::Body),
    ("Propeller", Role::Propeller),
    ("Motor", Role::Motor),
    ("Battery", Role::Battery),
    ("Leave out", Role::Ignore),
];
const SPINS: [(&str, Spin); 2] = [("Clockwise", Spin::Cw), ("Against the clock", Spin::Ccw)];
const JOINTS: [(&str, JointKind); 2] = [("Hinge", JointKind::Hinge), ("Slide", JointKind::Slide)];
const SENSORS: [(&str, SensorKind); 6] = [
    ("Inertial unit", SensorKind::Imu),
    ("Magnetometer", SensorKind::Magnetometer),
    ("Barometer", SensorKind::Barometer),
    ("GPS", SensorKind::Gps),
    ("Rangefinder", SensorKind::Rangefinder),
    ("Camera", SensorKind::Camera),
];

/// The axes of the file by their letters.
const LETTERS: [&str; 3] = ["x", "y", "z"];

fn directions() -> [(&'static str, Direction); 6] {
    Direction::ALL.map(|own| (own.name(), own))
}

fn units() -> Vec<(String, Unit)> {
    Unit::ALL.into_iter().map(|unit| (unit.to_string(), unit)).collect()
}

/// A number as people write it: without the last digits, which the change of the unit makes.
fn shown(value: f64) -> String {
    let rounded: f64 = format!("{value:.11e}").parse().unwrap_or(value);
    // Without the sign of a zero.
    (rounded + 0.0).to_string()
}

fn number(key: Key, label: impl Into<String>, help: &'static str, value: Option<f64>) -> Field {
    let content = Content::Text(value.map_or_else(String::new, shown));
    Field { key, label: label.into(), help, content }
}

fn choice<T: PartialEq>(
    key: Key,
    label: &str,
    help: &'static str,
    all: &[(impl ToString, T)],
    chosen: Option<&T>,
) -> Field {
    let names = all.iter().map(|(name, _)| name.to_string()).collect();
    let place = chosen.and_then(|chosen| all.iter().position(|(_, own)| own == chosen));
    Field { key, label: label.into(), help, content: Content::Choice(names, place) }
}

/// The unit and the axes. `unit` is the one that is in use, unless the file has its own.
pub(super) fn of_size(settings: &Settings, unit: Option<Unit>) -> Vec<Field> {
    let AxesSettings { up, front, origin } = settings.axes.unwrap_or_default();
    let title = Content::Text(settings.name.clone());
    let help = "Right if the size above is that of the real vehicle.";
    let mut own_unit = choice(Key::Unit, "Unit of length", help, &units(), unit.as_ref());
    if let (Content::Choice(names, chosen @ None), None) = (&mut own_unit.content, unit) {
        names.insert(0, "As in the file".into());
        *chosen = Some(0);
    }
    let mut fields = vec![
        own_unit,
        choice(Key::Up, "Up in the file", "", &directions(), Some(&up)),
        choice(Key::Front, "Front in the file", "", &directions(), Some(&front)),
    ];
    let help = "The place in the file that becomes the origin of the vehicle.";
    fields.extend(three(Key::Origin, "Origin", help, origin));
    let help = "Empty takes the name of the file.";
    fields.push(Field { key: Key::Title, label: "Name of the model".into(), help, content: title });
    fields
}

fn three(
    key: impl Fn(usize) -> Key,
    what: &str,
    help: &'static str,
    place: [f64; 3],
) -> impl Iterator<Item = Field> {
    let fields = LETTERS.iter().zip(place).enumerate().map(|(index, (letter, value))| {
        let help = if index == 2 { help } else { "" };
        number(key(index), format!("{what} {letter} [mm]"), help, Some(value * 1e3))
    });
    fields.collect::<Vec<_>>().into_iter()
}

/// What is known about the mass of the whole vehicle.
pub(super) fn of_mass(settings: &Settings) -> Vec<Field> {
    vec![
        number(
            Key::Weighed,
            "Mass of the vehicle [g]",
            "As a scale shows it. The parts without a mass of their own share what is left.",
            settings.mass.weighed.map(|mass| mass * 1e3),
        ),
        number(
            Key::Density,
            "Usual density [kg/m3]",
            "Of parts without their own. Empty takes 1200, that of plastics.",
            settings.mass.density,
        ),
    ]
}

/// What is special about a part.
pub(super) fn of_part(own: &PartSettings) -> Vec<Field> {
    vec![
        choice(Key::PartRole, "It is", "", &ROLES, Some(&own.role.unwrap_or(Role::Body))),
        number(Key::PartMass, "Mass [g]", "With all parts in it.", own.mass.map(|own| own * 1e3)),
        number(
            Key::PartDensity,
            "Density [kg/m3]",
            "Aluminium 2700, steel 7850, carbon fibre 1600, printed plastic about 1000.",
            own.density,
        ),
        number(
            Key::PartWall,
            "Thickness of its walls [mm]",
            "For a hollow part of which the file has only the outside.",
            own.wall.map(|own| own * 1e3),
        ),
        Field {
            key: Key::PartHull,
            label: "Take its convex hull".into(),
            help: "For a surface with holes, which has no volume. Hollows then count as full.",
            content: Content::Flag(own.hull),
        },
    ]
}

/// A rotor, joint or sensor.
pub(super) fn of_thing(settings: &Settings, thing: Thing) -> Vec<Field> {
    let text = |key, label: &str, text: &str| Field {
        key,
        label: label.into(),
        help: "",
        content: Content::Text(text.into()),
    };
    let toward = |axis: [f64; 3]| {
        let all = directions();
        let is_it = |own: &&(&str, Direction)| own.1.vector().to_array() == axis;
        let chosen = all.iter().find(is_it).map(|own| own.1);
        choice(Key::Toward, "Along", "Or type any direction:", &all, chosen.as_ref())
    };
    let axis = |axis: [f64; 3]| {
        LETTERS.iter().zip(axis).enumerate().map(|(index, (letter, value))| {
            number(Key::Axis(index), format!("Axis {letter}"), "", Some(value))
        })
    };
    let place = |place| three(Key::Place, "Place", "In the axes of the file.", place);
    let mut fields = Vec::new();
    match thing {
        Thing::Rotor(index) => {
            let Some(own) = settings.rotors.get(index) else { return fields };
            fields.push(text(Key::Name, "Name", &own.name));
            let help = "As seen from where its thrust points to.";
            fields.push(choice(Key::Spin, "It turns", help, &SPINS, Some(&own.spin)));
            fields.push(number(Key::Diameter, "Diameter [mm]", "", Some(own.diameter * 1e3)));
            fields.extend(place(own.position));
            fields.push(toward(own.axis));
            fields.extend(axis(own.axis));
            fields.push(number(
                Key::MaxThrust,
                "Largest thrust [N]",
                "Empty lets all together lift twice the weight.",
                own.max_thrust,
            ));
            fields.push(number(Key::Ct, "Thrust coefficient", "Empty takes 0.11.", own.ct));
            fields.push(number(Key::Cp, "Power coefficient", "Empty takes 0.045.", own.cp));
            fields.push(number(
                Key::Inertia,
                "Inertia [kg mm2]",
                "Of all that turns. Empty takes that of the propeller, if there is a motor.",
                own.inertia.map(|own| own * 1e6),
            ));
        }
        Thing::Joint(index) => {
            let Some(own) = settings.joints.get(index) else { return fields };
            fields.push(text(Key::Name, "Name", &own.name));
            fields.push(choice(Key::JointKind, "It is a", "", &JOINTS, Some(&own.kind)));
            fields.extend(place(own.position));
            fields.push(toward(own.axis));
            fields.extend(axis(own.axis));
            let (unit, size) = range_unit(own.kind);
            let end = |index: usize| own.range.map(|range| range[index] / size);
            fields.push(number(Key::From, format!("From [{unit}]"), "", end(0)));
            let help = "Empty means without an end.";
            fields.push(number(Key::To, format!("To [{unit}]"), help, end(1)));
        }
        Thing::Sensor(index) => {
            let Some(own) = settings.sensors.get(index) else { return fields };
            fields.push(text(Key::Name, "Name", &own.name));
            fields.push(choice(Key::SensorKind, "It is a", "", &SENSORS, Some(&own.kind)));
            fields.extend(place(own.position));
            // The axes of the vehicle, whose z axis points up.
            let up = settings.axes.unwrap_or_default().up.vector().to_array();
            fields.push(toward(own.axis.unwrap_or(up)));
            fields.extend(axis(own.axis.unwrap_or(up)));
        }
    }
    fields
}

/// The unit in which the way of a joint is shown, and how much it is.
fn range_unit(kind: JointKind) -> (&'static str, f64) {
    match kind {
        JointKind::Hinge => ("degrees", 1.0_f64.to_radians()),
        JointKind::Slide => ("mm", 1e-3),
    }
}

/// The battery and the motors.
pub(super) fn of_drive(settings: &Settings) -> Vec<Field> {
    let (battery, motor) = (settings.battery, settings.motor);
    vec![
        number(
            Key::Cells,
            "Cells in a row",
            "4 for a battery with 4S on it. Empty for none.",
            battery.map(|own| f64::from(own.cells)),
        ),
        number(Key::Capacity, "Capacity [mAh]", "", battery.map(|own| own.capacity * 1e3)),
        number(
            Key::BatteryResistance,
            "Resistance of the battery [mOhm]",
            "Chargers show it. Empty means none.",
            battery.map(|own| own.resistance * 1e3),
        ),
        number(
            Key::Kv,
            "Speed constant KV [rpm/V]",
            "Written on most motors. Empty for motors that are not simulated.",
            motor.map(|own| own.kv),
        ),
        number(
            Key::MotorResistance,
            "Resistance of a motor [mOhm]",
            "In the data of the motor.",
            motor.map(|own| own.resistance * 1e3),
        ),
        number(
            Key::NoLoadCurrent,
            "Current without a load [A]",
            "In the data of the motor. Empty means none.",
            motor.map(|own| own.no_load_current),
        ),
    ]
}

/// Changes what a field of a part, thing or the whole is for.
///
/// Returns what is wrong with a text that is no number or no choice.
pub(super) fn set(
    settings: &mut Settings,
    key: Key,
    text: &str,
    thing: Option<Thing>,
    part: Option<&str>,
) -> Result<(), String> {
    let text = text.trim();
    let number = |size: f64| -> Result<Option<f64>, String> {
        if text.is_empty() {
            return Ok(None);
        }
        // Dividing by a whole number gives the same as typing the result.
        let value: f64 = text.parse().map_err(|_| format!("'{text}' is not a number"))?;
        Ok(Some(value / size))
    };
    let needed = |size: f64| number(size)?.ok_or_else(|| "a number is needed".to_owned());
    let part = |settings: &mut Settings, change: &dyn Fn(&mut PartSettings)| {
        let path = part.ok_or("no part is chosen")?;
        let known = settings.parts.iter().position(|own| own.path == path);
        let index = known.unwrap_or_else(|| {
            settings.parts.push(PartSettings { path: path.into(), ..PartSettings::default() });
            settings.parts.len() - 1
        });
        let own = &mut settings.parts[index];
        change(own);
        // Who changes something about it has decided.
        own.confirmed = true;
        Ok::<(), String>(())
    };
    match key {
        // Everything in the settings has another size then, see `Importing::set`.
        Key::Unit => {}
        Key::Up | Key::Front => {
            let way = pick(&directions(), text)?;
            let axes = settings.axes.get_or_insert_default();
            if key == Key::Up {
                axes.up = way;
            } else {
                axes.front = way;
            }
            // Something has to be in front.
            if axes.frame().is_err() {
                let (up, front) = (axes.up.vector(), axes.front.vector());
                let mut others = Direction::ALL.into_iter();
                let mut level = |fixed: rustaerial_math::Vec3<f64>| {
                    others.find(|own| own.vector().dot(fixed) == 0.0).unwrap_or(way)
                };
                if key == Key::Up { axes.front = level(up) } else { axes.up = level(front) }
            }
        }
        Key::Origin(index) => {
            settings.axes.get_or_insert_default().origin[index] = needed(1e3)?;
        }
        Key::Title => text.clone_into(&mut settings.name),
        Key::Weighed => settings.mass.weighed = number(1e3)?,
        Key::Density => settings.mass.density = number(1.0)?,
        Key::PartRole => {
            let role = Some(pick(&ROLES, text)?);
            part(settings, &|own| own.role = role)?;
        }
        Key::PartMass => {
            let mass = number(1e3)?;
            part(settings, &|own| own.mass = mass)?;
        }
        Key::PartDensity => {
            let density = number(1.0)?;
            part(settings, &|own| own.density = density)?;
        }
        Key::PartWall => {
            let wall = number(1e3)?;
            part(settings, &|own| (own.wall, own.hull) = (wall, own.hull && wall.is_none()))?;
        }
        Key::PartHull => {
            let hull = text == "true";
            part(settings, &|own| (own.hull, own.wall) = (hull, own.wall.filter(|_| !hull)))?;
        }
        Key::Cells | Key::Capacity | Key::BatteryResistance => {
            let empty = BatterySettings { cells: 0, capacity: 0.0, resistance: 0.0 };
            let mut own = settings.battery.unwrap_or(empty);
            match key {
                Key::Cells if text.is_empty() => own.cells = 0,
                Key::Cells => {
                    own.cells =
                        text.parse().map_err(|_| "a whole number of cells is needed".to_owned())?;
                }
                Key::Capacity => own.capacity = number(1e3)?.unwrap_or(0.0),
                _ => own.resistance = number(1e3)?.unwrap_or(0.0),
            }
            settings.battery = (own != empty).then_some(own);
        }
        Key::Kv | Key::MotorResistance | Key::NoLoadCurrent => {
            let empty = MotorSettings { kv: 0.0, resistance: 0.0, no_load_current: 0.0 };
            let mut own = settings.motor.unwrap_or(empty);
            match key {
                Key::Kv => own.kv = number(1.0)?.unwrap_or(0.0),
                Key::MotorResistance => own.resistance = number(1e3)?.unwrap_or(0.0),
                _ => own.no_load_current = number(1.0)?.unwrap_or(0.0),
            }
            settings.motor = (own != empty).then_some(own);
        }
        _ => return set_thing(settings, key, text, thing, &number, &needed),
    }
    Ok(())
}

fn set_thing(
    settings: &mut Settings,
    key: Key,
    text: &str,
    thing: Option<Thing>,
    number: &dyn Fn(f64) -> Result<Option<f64>, String>,
    needed: &dyn Fn(f64) -> Result<f64, String>,
) -> Result<(), String> {
    const NONE: &str = "nothing is chosen";
    // The z axis of the vehicle, for sensors that have no other.
    let up = settings.axes.unwrap_or_default().up.vector().to_array();
    let mut unused = up;
    let (name, place, axis, confirmed) = match thing.ok_or(NONE)? {
        Thing::Rotor(index) => {
            let own = settings.rotors.get_mut(index).ok_or(NONE)?;
            match key {
                Key::Spin => own.spin = pick(&SPINS, text)?,
                Key::Diameter => own.diameter = needed(1e3)?,
                Key::Ct => own.ct = number(1.0)?,
                Key::Cp => own.cp = number(1.0)?,
                Key::MaxThrust => own.max_thrust = number(1.0)?,
                Key::Inertia => own.inertia = number(1e6)?,
                _ => {}
            }
            (&mut own.name, &mut own.position, &mut own.axis, &mut own.confirmed)
        }
        Thing::Joint(index) => {
            let own = settings.joints.get_mut(index).ok_or(NONE)?;
            match key {
                Key::JointKind => {
                    let kind = pick(&JOINTS, text)?;
                    // Radians are no metres.
                    own.range = own.range.filter(|_| own.kind == kind);
                    own.kind = kind;
                }
                Key::From | Key::To => {
                    let own_end = usize::from(key == Key::To);
                    let (_, size) = range_unit(own.kind);
                    own.range = match number(1.0)?.map(|value| value * size) {
                        None => None,
                        Some(value) => {
                            // With one end, the other is at the drawn place, or a little on.
                            let mut range = own.range.unwrap_or([0.0; 2]);
                            range[own_end] = value;
                            if range[0] >= range[1] {
                                range[1 - own_end] = value + [size, -size][own_end];
                            }
                            Some(range)
                        }
                    };
                }
                _ => {}
            }
            (&mut own.name, &mut own.position, &mut own.axis, &mut own.confirmed)
        }
        Thing::Sensor(index) => {
            let own = settings.sensors.get_mut(index).ok_or(NONE)?;
            if key == Key::SensorKind {
                own.kind = pick(&SENSORS, text)?;
            }
            if matches!(key, Key::Axis(_) | Key::Toward) {
                own.axis.get_or_insert(up);
            }
            let axis = own.axis.as_mut().unwrap_or(&mut unused);
            (&mut own.name, &mut own.position, axis, &mut own.confirmed)
        }
    };
    match key {
        Key::Name if text.is_empty() => return Err("a name is needed".into()),
        Key::Name => text.clone_into(name),
        Key::Place(index) => place[index] = needed(1e3)?,
        Key::Axis(index) => axis[index] = needed(1.0)?,
        Key::Toward => *axis = pick(&directions(), text)?.vector().to_array(),
        _ => {}
    }
    // Who corrects something agrees with the rest of it.
    *confirmed = true;
    Ok(())
}

fn pick<T: Copy>(all: &[(&str, T)], text: &str) -> Result<T, String> {
    let known = all.iter().find(|(name, _)| *name == text).map(|(_, own)| *own);
    known.ok_or_else(|| format!("there is no choice '{text}'"))
}

/// The unit that a text names.
pub(super) fn unit(text: &str) -> Option<Unit> {
    units().into_iter().find(|(name, _)| name == text).map(|(_, unit)| unit)
}

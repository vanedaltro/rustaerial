use rustaerial_math::{Frame, Mat3, Vec3};
use serde::{Deserialize, Serialize};

use crate::{
    Assembly, CadError, CollisionSettings, Drag, Joint, Rotor, Sensor, Suggestion, UnitChoice,
};

/// Everything that a person decides about an import. It is a TOML file, so that the import
/// can be repeated when the CAD file changes.
///
/// Rotors, joints, roles and the unit can be guesses. They have no effect until `confirmed`
/// is true.
///
/// ```
/// use rustaerial_cad::Settings;
///
/// let settings = Settings::from_toml(r#"
/// name = "racer"
///
/// [mass]
/// weighed = 0.62      # kg, of the whole vehicle
/// density = 1600      # kg/m3, of parts that have none
///
/// [[part]]
/// path = "battery"
/// mass = 0.18
/// "#)?;
/// assert_eq!(settings.parts[0].mass, Some(0.18));
/// let error = Settings::from_toml("[mass]\nweighd = 0.6").unwrap_err();
/// assert!(error.to_string().contains("unknown field `weighd`"));
/// # Ok::<(), rustaerial_cad::CadError>(())
/// ```
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Settings {
    /// The CAD file, as seen from the folder of the settings. For people and for
    /// interfaces: nothing here opens it.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub file: String,
    /// What the model is called. Empty takes the name of the file.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub name: String,
    /// The unit of length. Needed for files that do not say it, and replaces a wrong one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unit: Option<UnitChoice>,
    /// How the vehicle lies in the axes of the file, if somebody decided it. Without it, x is
    /// the front and z points up.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axes: Option<AxesSettings>,
    /// What the vehicle weighs.
    pub mass: MassSettings,
    /// The shapes that touch other things.
    pub collision: CollisionSettings,
    /// The drag of the vehicle. Without it, it is estimated from the shape.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub drag: Option<Drag>,
    /// How much a file may take.
    pub limits: Limits,
    /// The battery of all rotors.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub battery: Option<BatterySettings>,
    /// The motor of all rotors.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub motor: Option<MotorSettings>,
    /// What is special about single parts.
    #[serde(rename = "part", skip_serializing_if = "Vec::is_empty")]
    pub parts: Vec<PartSettings>,
    /// The rotors.
    #[serde(rename = "rotor", skip_serializing_if = "Vec::is_empty")]
    pub rotors: Vec<Rotor>,
    /// The joints. Without any, the vehicle is one body.
    #[serde(rename = "joint", skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<Joint>,
    /// The sensors.
    #[serde(rename = "sensor", skip_serializing_if = "Vec::is_empty")]
    pub sensors: Vec<Sensor>,
}

/// An axis of the file, and one of its two directions.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[allow(missing_docs, reason = "the names say it")]
pub enum Direction {
    #[serde(rename = "+x")]
    PlusX,
    #[serde(rename = "-x")]
    MinusX,
    #[serde(rename = "+y")]
    PlusY,
    #[serde(rename = "-y")]
    MinusY,
    #[serde(rename = "+z")]
    PlusZ,
    #[serde(rename = "-z")]
    MinusZ,
}

impl Direction {
    /// All directions.
    pub const ALL: [Self; 6] =
        [Self::PlusX, Self::MinusX, Self::PlusY, Self::MinusY, Self::PlusZ, Self::MinusZ];

    /// What it is called in the settings.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::PlusX => "+x",
            Self::MinusX => "-x",
            Self::PlusY => "+y",
            Self::MinusY => "-y",
            Self::PlusZ => "+z",
            Self::MinusZ => "-z",
        }
    }

    /// It as a vector of length one.
    #[must_use]
    pub fn vector(self) -> Vec3<f64> {
        match self {
            Self::PlusX => Vec3::new(1.0, 0.0, 0.0),
            Self::MinusX => Vec3::new(-1.0, 0.0, 0.0),
            Self::PlusY => Vec3::new(0.0, 1.0, 0.0),
            Self::MinusY => Vec3::new(0.0, -1.0, 0.0),
            Self::PlusZ => Vec3::new(0.0, 0.0, 1.0),
            Self::MinusZ => Vec3::new(0.0, 0.0, -1.0),
        }
    }
}

/// How the vehicle lies in the axes of the file. In a model, x points forward, y to the
/// left and z up.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct AxesSettings {
    /// Where up is in the file.
    pub up: Direction,
    /// Where the front of the vehicle points to in the file.
    pub front: Direction,
    /// The point in the file that becomes the origin of the vehicle, in m.
    pub origin: [f64; 3],
}

impl Default for AxesSettings {
    fn default() -> Self {
        Self { up: Direction::PlusZ, front: Direction::PlusX, origin: [0.0; 3] }
    }
}

impl AxesSettings {
    /// The axes and the origin of the file, as the vehicle sees them.
    ///
    /// # Errors
    ///
    /// If up and front are on one line.
    pub fn frame(&self) -> Result<Frame<f64>, CadError> {
        let (front, up) = (self.front.vector(), self.up.vector());
        let left = up.cross(front);
        if left == Vec3::ZERO {
            return Err(CadError::new("", "'up' and 'front' in 'axes' are on the same line"));
        }
        let rotation = Mat3::from_rows(front, left, up);
        let origin = Vec3::from_array(self.origin);
        Ok(Frame { rotation, position: Vec3::ZERO - rotation * origin })
    }
}

/// What the vehicle weighs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct MassSettings {
    /// The mass of the whole vehicle in kg, as a scale shows it. The masses that come from
    /// a density are made to fit it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub weighed: Option<f64>,
    /// The density in kg/m³ of parts that have neither a mass nor a density. Without it,
    /// 1200 is taken, that of usual plastics.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub density: Option<f64>,
}

/// What a part is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Role {
    /// Anything that is fixed to the vehicle.
    Body,
    /// The blades of a rotor. They are shown and have a mass, but touch nothing.
    Propeller,
    /// A motor.
    Motor,
    /// The battery.
    Battery,
    /// Not a part of the vehicle, such as a stand or a sketch. It is left out.
    Ignore,
}

/// What is special about one part. Each of its settings also counts for all parts in it, except
/// for those that say something else about the same: their own `role`, their own `mass` or
/// `density`, or their own `wall` or `hull`. A mass is that of all these parts together.
///
/// The default is a guess that says nothing.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PartSettings {
    /// Which part.
    pub path: String,
    /// What it is for.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub role: Option<Role>,
    /// Its mass in kg. It stays the same if the whole vehicle was weighed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<f64>,
    /// Its density in kg/m³.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub density: Option<f64>,
    /// How thick its walls are, in m, if the file only has its outside or a surface
    /// without thickness. Its volume is then its surface times this, spread over the
    /// surface, which is right for walls that are thin.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall: Option<f64>,
    /// Takes the volume of the convex hull around each of its shapes. A way out for
    /// triangles with holes; hollows then count as full.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub hull: bool,
    /// Whether somebody agreed. Without that the entry has no effect.
    #[serde(default = "yes")]
    pub confirmed: bool,
    /// Why it was guessed.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub reason: String,
}

fn yes() -> bool {
    true
}

/// The battery, with the names and meanings of the model format.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BatterySettings {
    /// How many cells are in a row.
    pub cells: u32,
    /// Its capacity in Ah.
    pub capacity: f64,
    /// Its resistance in Ohm.
    #[serde(default)]
    pub resistance: f64,
}

/// A motor, with the names and meanings of the model format. It needs a battery.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotorSettings {
    /// Its speed constant in rpm/V.
    pub kv: f64,
    /// Its resistance in Ohm.
    pub resistance: f64,
    /// Its current in A when it turns freely.
    #[serde(default)]
    pub no_load_current: f64,
}

/// How much a file may take. One that needs more ends in an error.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Limits {
    /// The size of the file.
    pub bytes: u64,
    /// The number of parts, with every copy.
    pub parts: usize,
    /// The number of triangles of all different shapes together.
    pub triangles: usize,
    /// Computing steps for each result of a solid in a STEP file. It is no time, so all
    /// computers decide the same. An Apple M2 makes about 30 million in a second on
    /// one processor.
    pub work: u64,
}

impl Default for Limits {
    fn default() -> Self {
        Self { bytes: 200 << 20, parts: 5_000, triangles: 2_000_000, work: 200_000_000 }
    }
}

impl Settings {
    /// Reads them from TOML.
    ///
    /// # Errors
    ///
    /// Says in which line something is unknown or wrong.
    pub fn from_toml(text: &str) -> Result<Self, CadError> {
        let settings: Self = toml::from_str(text).map_err(|error| {
            CadError::new("", format!("the settings: {}", error.to_string().trim_end()))
        })?;
        settings.check()?;
        Ok(settings)
    }

    /// The settings as TOML, which [`from_toml`](Self::from_toml) reads again.
    ///
    /// # Errors
    ///
    /// If a number is too large for TOML.
    pub fn to_toml(&self) -> Result<String, CadError> {
        let text = toml::to_string(self)
            .map_err(|error| CadError::new("", format!("the settings: {error}")))?;
        Ok(format!(
            "# Settings of `rustaerial import`. Lengths are in m, masses in kg and densities in\n\
             # kg/m3. Positions and directions are those of the CAD file. What has\n\
             # `confirmed = false` is a guess and has no effect until that is true.\n\n{text}"
        ))
    }

    /// Checks all numbers, which also come from interfaces that write no TOML.
    ///
    /// # Errors
    ///
    /// Names the first setting that makes no sense.
    pub fn check(&self) -> Result<(), CadError> {
        let wrong = |what: String, rule: &str| {
            Err(CadError::new("", format!("the settings: {what} must be {rule}")))
        };
        let mut positive = vec![
            ("'weighed' in 'mass'".to_owned(), self.mass.weighed),
            ("'density' in 'mass'".to_owned(), self.mass.density),
        ];
        for part in &self.parts {
            positive.push((format!("'mass' of the part '{}'", part.path), part.mass));
            positive.push((format!("'density' of the part '{}'", part.path), part.density));
            positive.push((format!("'wall' of the part '{}'", part.path), part.wall));
            if part.hull && part.wall.is_some() {
                let what = format!("'hull' and 'wall' of the part '{}'", part.path);
                return wrong(what, "not both there, because each says what its volume is");
            }
        }
        let own = self.axes.unwrap_or_default();
        let mut places = vec![("'origin' in 'axes'".to_owned(), own.origin)];
        let mut axes = Vec::new();
        for Rotor { name, position, axis, diameter, ct, cp, max_thrust, inertia, .. } in
            &self.rotors
        {
            places.push((format!("'position' of the rotor '{name}'"), *position));
            axes.push((format!("'axis' of the rotor '{name}'"), *axis));
            let numbers = [
                ("diameter", Some(*diameter)),
                ("ct", *ct),
                ("cp", *cp),
                ("max_thrust", *max_thrust),
                ("inertia", *inertia),
            ];
            positive.extend(
                numbers.map(|(key, value)| (format!("'{key}' of the rotor '{name}'"), value)),
            );
        }
        for Joint { name, position, axis, range, .. } in &self.joints {
            places.push((format!("'position' of the joint '{name}'"), *position));
            axes.push((format!("'axis' of the joint '{name}'"), *axis));
            if range.is_some_and(|[from, to]| !(from.is_finite() && to.is_finite() && from < to)) {
                return wrong(format!("'range' of the joint '{name}'"), "two numbers that grow");
            }
        }
        for Sensor { name, position, axis, .. } in &self.sensors {
            places.push((format!("'position' of the sensor '{name}'"), *position));
            axes.extend(axis.map(|axis| (format!("'axis' of the sensor '{name}'"), axis)));
        }
        if let Some(BatterySettings { cells, capacity, resistance }) = self.battery {
            positive.push(("'cells' of the battery".into(), Some(f64::from(cells))));
            positive.push(("'capacity' of the battery".into(), Some(capacity)));
            if !(resistance >= 0.0 && resistance.is_finite()) {
                return wrong("'resistance' of the battery".into(), "zero or more");
            }
        }
        if let Some(MotorSettings { kv, resistance, no_load_current }) = self.motor {
            positive.push(("'kv' of the motor".into(), Some(kv)));
            positive.push(("'resistance' of the motor".into(), Some(resistance)));
            if !(no_load_current >= 0.0 && no_load_current.is_finite()) {
                return wrong("'no_load_current' of the motor".into(), "zero or more");
            }
        }
        if self.drag.as_ref().is_some_and(|drag| !drag.is_valid()) {
            return wrong(
                "'area' and 'cd' of the drag".into(),
                "three areas and a number above zero",
            );
        }
        for (what, value) in positive {
            if value.is_some_and(|value| !(value > 0.0 && value.is_finite())) {
                return wrong(what, "above zero");
            }
        }
        for (what, place) in places {
            if !Vec3::from_array(place).is_finite() {
                return wrong(what, "three finite numbers");
            }
        }
        for (what, axis) in axes {
            let length = Vec3::from_array(axis).norm();
            if !(length > 1e-9 && length < 1e9) {
                return wrong(what, "a direction");
            }
        }
        own.frame()?;
        self.collision.check()
    }

    /// Agrees with everything: what [`suggest()`](crate::suggest()) finds, and the guesses
    /// that are here already. Some can be wrong, so somebody should look at them first or
    /// at the model afterwards.
    pub fn accept(&mut self, assembly: &Assembly) {
        for suggestion in crate::suggest(assembly, self) {
            match suggestion {
                Suggestion::Axes(axes, _) => self.axes = Some(axes),
                other => _ = self.add(other),
            }
        }
        let guesses = (self.unit.iter_mut().map(|own| &mut own.confirmed))
            .chain(self.parts.iter_mut().map(|own| &mut own.confirmed))
            .chain(self.rotors.iter_mut().map(|own| &mut own.confirmed))
            .chain(self.joints.iter_mut().map(|own| &mut own.confirmed))
            .chain(self.sensors.iter_mut().map(|own| &mut own.confirmed));
        guesses.for_each(|confirmed| *confirmed = true);
    }

    /// Adds a guess, which has no effect until it is confirmed. Returns false, and changes
    /// nothing, if the settings already say something about the same thing.
    pub fn add(&mut self, suggestion: Suggestion) -> bool {
        match suggestion {
            Suggestion::Unit(unit) if self.unit.is_none() => self.unit = Some(unit),
            Suggestion::Part(part) if self.parts.iter().all(|own| own.path != part.path) => {
                self.parts.push(part);
            }
            Suggestion::Rotor(rotor) if self.rotors.iter().all(|own| own.name != rotor.name) => {
                self.rotors.push(rotor);
            }
            Suggestion::Joint(joint) if self.joints.iter().all(|own| own.name != joint.name) => {
                self.joints.push(joint);
            }
            Suggestion::Sensor(own) if self.sensors.iter().all(|old| old.name != own.name) => {
                self.sensors.push(own);
            }
            _ => return false,
        }
        true
    }
}

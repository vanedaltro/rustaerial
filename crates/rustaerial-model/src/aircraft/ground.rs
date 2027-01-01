//! Points of an aircraft that touch the ground.
//!
//! The ground is flat. What a point does follows `docs/notes/jsbsim-ground.md`.

use std::ops::Range;

use rustaerial_math::{Mat3, Real, Vec3};

use super::AircraftSpec;
use super::names::{DEG, FPS, FT, INCH, LBF, ONE, Unit};
use super::program::Program;
use super::property::{Listed, Properties};
use super::registers::Registers;
use super::view::{Register, Source, View};

/// A value that each point has, in SI units.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum GroundValue {
    /// How high it is above the ground while nothing presses on it.
    Height,
    /// 1 if it touches the ground.
    Contact,
    /// How far it is pressed in.
    Compression,
    /// How fast it is pressed in.
    CompressionRate,
    /// The force that pushes it away from the ground.
    NormalForce,
    /// The angle of the wheel, positive to the right.
    Steering,
    /// The angle between its motion and its rolling direction, positive to the right.
    SlipAngle,
    /// The speed along the forward axis of the strut.
    WheelSpeed,
    /// How much of the normal force can act across the rolling direction.
    SideFriction,
    /// The friction along the rolling direction.
    RollingForce,
    /// The friction across it, to the left.
    SideForce,
}

/// What a point is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ContactKind {
    /// A wheel on a strut, which only moves along the up axis of the strut.
    Wheel,
    /// A bare point, which gives way straight up.
    #[default]
    Point,
}

/// How a force grows with the speed of a strut.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Damping<T> {
    /// In N s/m, or in N s2/m2 if it is for the square of the speed.
    pub coefficient: T,
    /// Whether the square of the speed counts.
    pub is_square: bool,
}

/// The description of a point that touches the ground.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ContactSpec {
    /// Its name.
    pub name: String,
    /// What it is.
    pub kind: ContactKind,
    /// Where it is in the axes of the drawing. Each copy can change it.
    pub place: Vec3<f64>,
    /// Turns the axes of the strut into those of the body.
    pub strut_axes: Mat3<f64>,
    /// How stiff it is, in N/m.
    pub stiffness: f64,
    /// While it is pressed in.
    pub damping: Damping<f64>,
    /// While it comes out.
    pub rebound: Damping<f64>,
    /// A register with the force of the strut in N, instead of the spring.
    pub strut_force: Option<Register>,
    /// How much of the normal force can hold it. Each copy can change these three.
    pub static_friction: f64,
    /// The same for a bare point that slides.
    pub dynamic_friction: f64,
    /// The same for a wheel that rolls without a brake.
    pub rolling_friction: f64,
    /// A register with how much of the normal force can act across the wheel, instead of
    /// the usual formula.
    pub side_friction: Option<Register>,
    /// A register with the angle of the wheel in radians, positive to the right.
    pub steering: Option<Register>,
    /// Whether the wheel turns by itself into the direction of its motion. Each copy can
    /// change it.
    pub is_castered: bool,
    /// A register with how much of the brake is used, from 0 to 1.
    pub brake: Option<Register>,
    /// Whether it touches nothing while it is retracted.
    pub is_retractable: bool,
}

/// Where the numbers of a point are.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Added {
    /// Its first stored number, see [`Contact::stored`].
    stored: usize,
    /// See [`Contact::before`].
    before: [Register; BEFORE.len()],
}

/// What a step needs from the one before.
const BEFORE: [GroundValue; 5] = [
    GroundValue::Steering,
    GroundValue::SlipAngle,
    GroundValue::WheelSpeed,
    GroundValue::RollingForce,
    GroundValue::SideForce,
];

/// How the ground and the gear are. All are registers.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GroundState {
    /// Zero for water, in which wheels touch nothing.
    pub solid: Register,
    /// Multiplies the friction of brakes, of points and across wheels.
    pub static_factor: Register,
    /// Multiplies the friction of wheels that roll.
    pub rolling_factor: Register,
    /// How far the gear is out, from 0 to 1.
    pub gear_position: Register,
}

/// Everything that touches the ground.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GroundSpec {
    /// Computes what the points need, such as the force of a strut. It sees how the points
    /// touch the ground now.
    pub program: Program,
    /// The points. Use [`AircraftSpec::add_contact`] to add one.
    pub contacts: Vec<ContactSpec>,
    /// How the ground is. Filled with the first point.
    state: GroundState,
    /// Where the numbers of each point are.
    added: Vec<Added>,
}

/// The same, compiled.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Ground<T> {
    /// Computes what the points need.
    pub program: Program,
    /// The points.
    pub contacts: Vec<Contact<T>>,
    /// How the ground is.
    pub state: GroundState,
}

/// A compiled point. The values are those of [`ContactSpec`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Contact<T> {
    /// What it is.
    pub kind: ContactKind,
    /// Turns the axes of the strut into those of the body.
    pub strut_axes: Mat3<T>,
    /// In N/m.
    pub stiffness: T,
    /// While it is pressed in.
    pub damping: Damping<T>,
    /// While it comes out.
    pub rebound: Damping<T>,
    /// A force instead of the spring.
    pub strut_force: Option<Register>,
    /// A friction coefficient instead of the usual formula.
    pub side_friction: Option<Register>,
    /// The angle of the wheel.
    pub steering: Option<Register>,
    /// How much of the brake is used.
    pub brake: Option<Register>,
    /// Whether it can be retracted.
    pub is_retractable: bool,
    /// The place of its numbers among those that each copy keeps: three coordinates in the
    /// drawing, static, dynamic and rolling friction, how far it is out, and whether it is
    /// castered.
    pub stored: usize,
    /// Registers that have its steering angle, slip angle, wheel speed, rolling force and side
    /// force of the step before, until the ground is computed.
    pub before: [Register; 5],
}

impl<T> Contact<T> {
    /// How many numbers each copy keeps for it.
    pub const STORED: usize = 8;
}

/// What a point did in the last calculation.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactResult<T> {
    /// See [`GroundValue::Height`], and so on for the others.
    pub height: T,
    /// Whether it touches the ground.
    pub is_touching: bool,
    /// How far it is pressed in.
    pub compression: T,
    /// How fast.
    pub compression_rate: T,
    /// The force away from the ground.
    pub normal_force: T,
    /// The angle of the wheel.
    pub steering: T,
    /// The angle between motion and rolling direction.
    pub slip_angle: T,
    /// The speed along the forward axis of the strut.
    pub wheel_speed: T,
    /// The friction coefficient across it.
    pub side_friction: T,
    /// The point on the ground, in the body and from its centre of mass.
    pub point: Vec3<T>,
    /// The normal force for each newton of the strut.
    pub leverage: T,
    /// Friction along and across the rolling direction. A point that slides has only the
    /// first, along its motion.
    pub friction: [Friction<T>; 2],
}

/// Friction along one direction, with what it takes to find its size.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Friction<T> {
    /// The direction, in body axes.
    pub direction: Vec3<T>,
    /// Its least and its largest size.
    pub limits: [T; 2],
    /// Its size in N.
    pub force: T,
    /// The torque about the centre of mass for each newton.
    pub torque: Vec3<T>,
    /// The angular acceleration for each newton.
    pub spin: Vec3<T>,
    /// How many newtons the point needs for an acceleration of 1 m/s2 along the direction.
    pub resistance: T,
}

impl<T: Real> ContactResult<T> {
    /// One of its values.
    #[inline]
    #[must_use]
    pub fn get(&self, value: GroundValue) -> T {
        match value {
            GroundValue::Height => self.height,
            GroundValue::Contact => {
                if self.is_touching {
                    T::ONE
                } else {
                    T::ZERO
                }
            }
            GroundValue::Compression => self.compression,
            GroundValue::CompressionRate => self.compression_rate,
            GroundValue::NormalForce => self.normal_force,
            GroundValue::Steering => self.steering,
            GroundValue::SlipAngle => self.slip_angle,
            GroundValue::WheelSpeed => self.wheel_speed,
            GroundValue::SideFriction => self.side_friction,
            GroundValue::RollingForce => self.friction[0].force,
            GroundValue::SideForce => self.friction[1].force,
        }
    }
}

impl GroundSpec {
    /// The first thing that is wrong. `registers` is how many there are, and `stored` how
    /// many numbers a copy keeps.
    pub(crate) fn check<T: Real>(&self, registers: usize, stored: usize) -> Result<(), String> {
        let is_there = |register: Register| register.index() < registers;
        let missing = || "its landing gear uses a register that does not exist".to_owned();
        if !self.program.is_within(registers) {
            return Err(missing());
        }
        if self.contacts.len() != self.added.len() {
            return Err("its contacts must be added with 'add_contact'".into());
        }
        for (number, (contact, added)) in self.contacts.iter().zip(&self.added).enumerate() {
            let about = |problem| format!("contact {number} '{}' {problem}", contact.name);
            let own = [contact.strut_force, contact.side_friction, contact.steering, contact.brake];
            let own = own.into_iter().flatten().chain(added.before);
            if !own.chain(self.state.registers()).all(is_there)
                || added.stored + Contact::<T>::STORED > stored
            {
                return Err(missing());
            }
            let numbers =
                [contact.stiffness, contact.damping.coefficient, contact.rebound.coefficient];
            if !numbers.into_iter().all(|number| T::from_f64(number).is_finite())
                || ![contact.strut_axes.x, contact.strut_axes.y, contact.strut_axes.z]
                    .into_iter()
                    .all(|row| row.cast::<T>().is_finite())
            {
                return Err(about("has a number that is not finite"));
            }
        }
        Ok(())
    }

    pub(crate) fn compile<T: Real>(&self) -> Ground<T> {
        let contacts = self.contacts.iter().zip(&self.added).map(|(contact, added)| {
            let n = T::from_f64;
            let damping = |damping: Damping<f64>| Damping {
                coefficient: n(damping.coefficient),
                is_square: damping.is_square,
            };
            let Mat3 { x, y, z } = contact.strut_axes;
            Contact {
                kind: contact.kind,
                strut_axes: Mat3::from_rows(x.cast(), y.cast(), z.cast()),
                stiffness: n(contact.stiffness),
                damping: damping(contact.damping),
                rebound: damping(contact.rebound),
                strut_force: contact.strut_force,
                side_friction: contact.side_friction,
                steering: contact.steering,
                brake: contact.brake,
                is_retractable: contact.is_retractable,
                stored: added.stored,
                before: added.before,
            }
        });
        Ground { program: self.program.clone(), contacts: contacts.collect(), state: self.state }
    }
}

impl GroundState {
    fn registers(self) -> [Register; 4] {
        [self.solid, self.static_factor, self.rolling_factor, self.gear_position]
    }

    /// Finds the registers, and keeps the numbers behind them from now on.
    fn new(properties: &mut Properties, registers: &mut Registers) -> Self {
        let [solid, static_factor, rolling_factor, gear_position] = [
            "ground/solid",
            "ground/static-friction-factor",
            "ground/rolling_friction-factor",
            "gear/gear-pos-norm",
        ]
        .map(|name| {
            // All of them are in the list of names.
            let view = properties.find(name, &[]);
            registers.view(view.unwrap_or(View::plain(Source::Constant(1.0))))
        });
        Self { solid, static_factor, rolling_factor, gear_position }
    }
}

/// A name of a point in both systems. The one in SI units has no unit in it.
struct PointName {
    /// Empty if JSBSim has none.
    jsbsim: &'static str,
    /// Empty if it is the same number as that of the whole ground.
    si: &'static str,
    unit: Unit,
    si_unit: &'static str,
    description: &'static str,
    value: GroundValue,
}

const fn point_name(
    jsbsim: &'static str,
    si: &'static str,
    (unit, si_unit): (Unit, &'static str),
    value: GroundValue,
    description: &'static str,
) -> PointName {
    PointName { jsbsim, si, unit, si_unit, description, value }
}

/// What the calculation gives for all points, and then for wheels only.
const RESULTS: Range<usize> = 0..5;
#[rustfmt::skip]
const NAMES: [PointName; 11] = [
    point_name("AGL-ft", "height", (FT, "m"), GroundValue::Height,
        "Height above the ground while nothing presses on it"),
    point_name("WOW", "contact", (ONE, "1"), GroundValue::Contact, "1 if it touches the ground"),
    point_name("compression-ft", "compression", (FT, "m"), GroundValue::Compression,
        "How far it is pressed in"),
    point_name("compression-velocity-fps", "compression_rate", (FPS, "m/s"),
        GroundValue::CompressionRate, "How fast it is pressed in"),
    point_name("", "normal_force", (LBF, "N"), GroundValue::NormalForce,
        "The force that pushes it away from the ground"),
    point_name("slip-angle-deg", "slip_angle", (DEG, "rad"), GroundValue::SlipAngle,
        "Angle between its motion and its rolling direction, positive to the right"),
    point_name("wheel-speed-fps", "wheel_speed", (FPS, "m/s"), GroundValue::WheelSpeed,
        "Speed along the forward axis of the strut"),
    point_name("side_friction_coeff", "side_friction", (ONE, "1"), GroundValue::SideFriction,
        "How much of the normal force can act across it"),
    point_name("", "steering", (DEG, "rad"), GroundValue::Steering,
        "Angle of the wheel, positive to the right"),
    point_name("", "rolling_force", (LBF, "N"), GroundValue::RollingForce,
        "Friction along the rolling direction"),
    point_name("", "side_force", (LBF, "N"), GroundValue::SideForce,
        "Friction across the rolling direction, to the left"),
];

impl AircraftSpec {
    /// Adds a point that touches the ground, and gives its values names such as
    /// `gear/unit[2]/compression-ft`. Each copy keeps its place and its friction
    /// coefficients, and can change them.
    pub fn add_contact(&mut self, contact: ContactSpec) {
        let number = self.ground.contacts.len();
        let Self { properties, registers, ground, .. } = self;
        if number == 0 {
            ground.state = GroundState::new(properties, registers);
        }
        let is_wheel = contact.kind == ContactKind::Wheel;
        let folder = if is_wheel { "gear" } else { "contact" };
        // JSBSim leaves the number of the first out.
        let index = if number == 0 { String::new() } else { format!("[{number}]") };
        let path = format!("{folder}/unit{index}");

        let bit = |value: bool| f64::from(u8::from(value));
        let keeps = [
            ("place/x", "m", contact.place.x),
            ("place/y", "m", contact.place.y),
            ("place/z", "m", contact.place.z),
            ("static_friction", "1", contact.static_friction),
            ("dynamic_friction", "1", contact.dynamic_friction),
            ("rolling_friction", "1", contact.rolling_friction),
            ("position", "1", 1.0),
            ("castered", "1", bit(contact.is_castered)),
        ];
        // The path is new, so these get places one after the other.
        let places = keeps
            .map(|(name, unit, start)| properties.keep(&format!("{path}/{name}"), unit, start));
        let before = BEFORE.map(|value| registers.view(View::plain(Source::Ground(number, value))));
        ground.added.push(Added { stored: places[0], before });

        let stored = [
            ("x-position", INCH, 0, true),
            ("y-position", INCH, 1, true),
            ("z-position", INCH, 2, true),
            ("static_friction_coeff", ONE, 3, true),
            ("dynamic_friction_coeff", ONE, 4, true),
            ("rolling_friction_coeff", ONE, 5, is_wheel),
            ("pos-norm", ONE, 6, contact.is_retractable),
            ("castered", ONE, 7, contact.is_castered),
        ];
        for (name, unit, place, has_it) in stored {
            if has_it {
                let source = Source::Stored(places[place]);
                let text = "A number that stays until it is changed";
                properties.add_name(listed(format!("{path}/{name}"), unit, source, text, true));
            }
        }
        let names = if is_wheel { 0..NAMES.len() } else { RESULTS };
        for PointName { jsbsim, si, unit, si_unit, description, value } in &NAMES[names] {
            let source = Source::Ground(number, *value);
            if !jsbsim.is_empty() {
                let name = format!("{path}/{jsbsim}");
                properties.add_name(listed(name, *unit, source, description, false));
            }
            properties.add_name(Listed {
                name: format!("{path}/{si}").into(),
                unit: si_unit,
                description,
                view: View::plain(source),
                is_writable: false,
                is_si: true,
            });
        }
        let steering = Source::Ground(number, GroundValue::Steering);
        let text = "Angle of the wheel, positive to the right";
        if contact.is_castered {
            let name = format!("{path}/steering-angle-deg");
            properties.add_name(listed(name, DEG, steering, text, false));
        }
        if contact.is_castered || contact.steering.is_some() {
            let name = format!("fcs/steer-pos-deg{index}");
            properties.add_name(listed(name, DEG, steering, text, false));
        }
        for name in [
            "solid",
            "bumpiness",
            "maximum-force-lbs",
            "rolling_friction-factor",
            "static-friction-factor",
        ] {
            // The ground is the same for all points.
            if let Ok(view) = properties.find(&format!("ground/{name}"), &[]) {
                let unit = if name == "maximum-force-lbs" { LBF } else { ONE };
                let text = "The same for all points";
                let name = format!("{path}/{name}");
                properties
                    .add_name(Listed { view, ..listed(name, unit, view.source, text, false) });
            }
        }
        ground.contacts.push(contact);
    }
}

/// A name of JSBSim.
fn listed(
    name: String,
    unit: Unit,
    source: Source,
    description: &'static str,
    is_writable: bool,
) -> Listed<'static> {
    let Unit(unit, size) = unit;
    let view = View { factor: 1.0 / size, ..View::plain(source) };
    Listed { name: name.into(), unit, description, view, is_writable, is_si: false }
}

/// The names that do not belong to one point.
pub(super) fn names(contacts: &[ContactSpec]) -> impl Iterator<Item = Listed<'_>> {
    #[expect(clippy::cast_precision_loss, reason = "nobody has 2^53 wheels")]
    let count = contacts.len() as f64;
    std::iter::once(Listed {
        name: "gear/num-units".into(),
        unit: "1",
        description: "How many points touch the ground",
        view: View::plain(Source::Constant(count)),
        is_writable: false,
        is_si: false,
    })
}

/// What stands behind one of these names.
pub(super) fn find(name: &str, contacts: &[ContactSpec]) -> Option<View> {
    names(contacts).find(|listed| listed.name == name).map(|listed| listed.view)
}

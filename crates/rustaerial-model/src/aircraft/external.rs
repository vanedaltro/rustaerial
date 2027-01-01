//! Other forces on an aircraft from outside, such as a parachute.
//!
//! What they do follows `docs/notes/jsbsim-ground.md`.

use rustaerial_math::Vec3;

use super::names::{INCH, LBF, LBF_FT, ONE, Unit};
use super::program::Program;
use super::property::Listed;
use super::view::{Register, Source, View};
use super::{AircraftSpec, Properties};

/// The axes of the direction of a force.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ExternalFrame {
    /// Those of the body: forward, left and up.
    #[default]
    Body,
    /// North, west and up.
    Local,
    /// Along the path through the air, and across it to the left and up.
    Wind,
}

/// The description of a force or torque: a direction times a size.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ExternalForceSpec {
    /// Its name.
    pub name: String,
    /// The axes of its direction.
    pub frame: ExternalFrame,
    /// Its direction at the start. Each copy can change it.
    pub direction: Vec3<f64>,
    /// Where a force acts, in the axes of the drawing. Each copy can change it. `None` for
    /// a torque.
    pub place: Option<Vec3<f64>>,
    /// A register with its size in N or N m. Without one, each copy has a number for it,
    /// which is zero at the start.
    pub size: Option<Register>,
}

/// The description of all of them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ExternalSpec {
    /// Computes their sizes.
    pub program: Program,
    /// The forces. They are added with [`AircraftSpec::add_external`].
    forces: Vec<ExternalForce>,
}

/// The same, compiled.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct External {
    /// Computes their sizes.
    pub program: Program,
    /// The forces.
    pub forces: Vec<ExternalForce>,
}

/// A force or torque. All of its numbers belong to the copy.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExternalForce {
    /// The axes of its direction.
    pub frame: ExternalFrame,
    /// Where the three parts of its direction are among the stored numbers.
    pub direction: usize,
    /// The same for the place of a force in the drawing. `None` for a torque.
    pub place: Option<usize>,
    /// Where its size is.
    pub size: Register,
}

impl ExternalSpec {
    /// The first thing that is wrong. `registers` is how many there are, and `stored` how
    /// many numbers a copy keeps.
    pub(crate) fn check(&self, registers: usize, stored: usize) -> Result<(), String> {
        let is_there = self.forces.iter().all(|force| {
            let last = force.direction.max(force.place.unwrap_or(0)) + 3;
            force.size.index() < registers && last <= stored
        });
        if is_there && self.program.is_within(registers) {
            return Ok(());
        }
        Err("its external forces use a register that does not exist".into())
    }

    pub(crate) fn compile(&self) -> External {
        External { program: self.program.clone(), forces: self.forces.clone() }
    }
}

impl Properties {
    /// Gives names to the numbers of a force or torque, such as
    /// `external_reactions/<name>/x`. A file can use them before it says how large the force
    /// is, so this comes before [`add_external`](AircraftSpec::add_external) where that
    /// matters. `has_size` says whether its size is one of these numbers. Forces with one name
    /// share their numbers.
    pub fn name_external(&mut self, force: &ExternalForceSpec, has_size: bool) {
        numbers_of(force, has_size, self);
    }
}

impl AircraftSpec {
    /// Adds a force or torque.
    pub fn add_external(&mut self, force: &ExternalForceSpec) {
        let has_size = force.size.is_none();
        let Numbers { direction, place, size } = numbers_of(force, has_size, &mut self.properties);
        let own = || self.registers.view(View::plain(Source::Stored(size.unwrap_or_default())));
        let size = force.size.unwrap_or_else(own);
        self.external.forces.push(ExternalForce { frame: force.frame, direction, place, size });
    }
}

/// The places of the numbers of a force.
struct Numbers {
    direction: usize,
    place: Option<usize>,
    /// Only if no function gives it.
    size: Option<usize>,
}

fn numbers_of(force: &ExternalForceSpec, has_size: bool, properties: &mut Properties) -> Numbers {
    let path = format!("external_reactions/{}", force.name.trim());
    let mut keep = |si: &str, name: &str, unit: (Unit, &'static str), sign: f64, start: f64| {
        let (Unit(unit, size), si_unit) = unit;
        let place = properties.keep(&format!("{path}/{si}"), si_unit, start);
        properties.add_name(Listed {
            name: format!("{path}/{name}").into(),
            unit,
            description: "A number that stays until it is changed",
            view: View { factor: sign / size, ..View::plain(Source::Stored(place)) },
            is_writable: true,
            is_si: false,
        });
        place
    };
    let Vec3 { x, y, z } = force.direction;
    let is_torque = force.place.is_none();
    let share = (ONE, "1");
    let names = if is_torque { ["l", "m", "n"] } else { ["x", "y", "z"] };
    let folder = if is_torque { "axis" } else { "direction" };
    // The axes of JSBSim point right and down.
    let direction = [("x", x, 1.0), ("y", y, -1.0), ("z", z, -1.0)];
    let mut first = [0; 3];
    for (slot, ((si, start, sign), name)) in first.iter_mut().zip(direction.into_iter().zip(names))
    {
        *slot = keep(&format!("{folder}/{si}"), name, share, sign, start);
    }
    let place = force.place.map(|place| {
        let inches = (INCH, "m");
        let first = keep("place/x", "location-x-in", inches, 1.0, place.x);
        keep("place/y", "location-y-in", inches, 1.0, place.y);
        keep("place/z", "location-z-in", inches, 1.0, place.z);
        first
    });
    let size = has_size.then(|| {
        if is_torque {
            keep("torque", "magnitude-lbsft", (LBF_FT, "N*m"), 1.0, 0.0)
        } else {
            keep("force", "magnitude", (LBF, "N"), 1.0, 0.0)
        }
    });
    Numbers { direction: first[0], place, size }
}

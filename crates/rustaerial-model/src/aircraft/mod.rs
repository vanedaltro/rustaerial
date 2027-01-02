//! Aircraft whose forces come from functions and tables, as JSBSim describes them.
//!
//! An [`AircraftSpec`] gives a body named values and forces. All of its functions become
//! one list of operations on numbered [`Registers`]. Before the forces of a copy are
//! computed, its registers get their numbers:
//!
//! - constants, once,
//! - what the engine knows about the motion and the air, a [`Signal`],
//! - what the copy keeps, a [`Stored`] number,
//! - and what a later [`Part`] of the calculation gives. The program sees it as it was one
//!   step before, as in JSBSim, until that part is done.
//!
//! The numbers of a copy are in [`State::properties`](crate::State::properties). For each
//! aircraft there are first those of [`Aircraft::HEAD`], then the stored ones, and last what
//! is remembered from the step before. Those of a [control system](ControlSpec) come after them.

mod aerodynamics;
mod control;
mod engine;
mod external;
mod geometry;
mod ground;
mod names;
mod program;
mod property;
mod registers;
mod signal;
mod table;
mod view;

use std::borrow::Cow;
use std::ops::Range;

use rustaerial_math::{Real, SpatialForce};

pub use aerodynamics::{AeroAxis, AeroFrame, AeroTerm, Aerodynamics};
pub use control::{
    Age, Channel, Control, ControlSpec, Keeps, Logic, Seen, SeenAt, Slot, SlotAt, StepAt, Timed,
};
pub use engine::{Engine, EngineResult, EngineSpec, EngineValue, EnginesSpec};
pub use external::{External, ExternalForce, ExternalForceSpec, ExternalFrame, ExternalSpec};
pub use geometry::Geometry;
pub use ground::{
    Contact, ContactKind, ContactResult, ContactSpec, Damping, Friction, Ground, GroundSpec,
    GroundState, GroundValue,
};
pub(crate) use names::{FPS, FT, ONE, PSF, RAD_S, RANKINE, S, SLUG_FT3, Unit, air_name};
pub use names::{NAMES, Name};
pub use program::{Instruction, Operation, Program, run};
pub use property::{Listed, Missing, Properties, Stored, tidy};
pub use registers::{Content, Registers};
pub use signal::{Part, Signal};
pub use table::{Layer, TableSpecs, Tables};
pub use view::{Register, Source, View};

use crate::{BodyHandle, JointKind, Model};

/// The description of an aircraft: named values and forces for a body.
///
/// It can be any body, also one that hangs on others. The up axis of the world is up, and the
/// ground is flat at height zero.
#[derive(Clone, Debug, PartialEq)]
pub struct AircraftSpec {
    /// Empty, or a name that no other aircraft has.
    pub name: String,
    /// The body.
    pub body: BodyHandle,
    /// The names, with the size of the aircraft and the numbers that each copy keeps.
    pub properties: Properties,
    /// The registers of all programs.
    pub registers: Registers,
    /// The tables of all programs.
    pub tables: TableSpecs,
    /// What changes the stored numbers from step to step.
    pub control: ControlSpec,
    /// Electric motors with propellers.
    pub engines: EnginesSpec,
    /// The forces of the air.
    pub aerodynamics: Aerodynamics,
    /// Points that touch the ground.
    pub ground: GroundSpec,
    /// Other forces.
    pub external: ExternalSpec,
}

impl AircraftSpec {
    /// An aircraft without forces.
    #[must_use]
    pub fn new(name: &str, body: BodyHandle, geometry: Geometry<f64>) -> Self {
        Self {
            name: name.to_owned(),
            body,
            properties: Properties::new(geometry),
            registers: Registers::default(),
            tables: TableSpecs::default(),
            control: ControlSpec::default(),
            engines: EnginesSpec::default(),
            aerodynamics: Aerodynamics::default(),
            ground: GroundSpec::default(),
            external: ExternalSpec::default(),
        }
    }

    /// The same, with the delays of its control system counted for this timestep.
    pub(crate) fn fitting(&self, timestep: f64) -> Result<Cow<'_, Self>, String> {
        if !self.control.needs_recount(timestep) {
            return Ok(Cow::Borrowed(self));
        }
        let mut spec = self.clone();
        spec.control.recount(&mut spec.registers, timestep)?;
        Ok(Cow::Owned(spec))
    }

    /// The first thing that is wrong. The body is checked elsewhere.
    pub(crate) fn check<T: Real>(&self) -> Result<(), String> {
        let is_finite = |value: f64| T::from_f64(value).is_finite();
        if !self.properties.geometry().cast::<T>().is_finite() {
            return Err("its sizes must be finite".into());
        }
        let stored = self.properties.stored();
        if let Some(wrong) = stored.iter().find(|stored| !is_finite(stored.start)) {
            return Err(format!("'{}' must be finite at the start", wrong.name));
        }
        let is_known = |view: &View| match view.source {
            Source::Constant(value) => is_finite(value),
            Source::Stored(place) => place < stored.len(),
            Source::Ground(contact, _) => contact < self.ground.contacts.len(),
            Source::Engine(engine, _) => engine < self.engines.len(),
            Source::Signal(_) | Source::Air(_) | Source::Random { .. } => true,
            Source::Register(register) => register.index() < self.registers.contents().len(),
            // Only control systems have it.
            Source::Magnetic(_) => false,
        };
        let contents = self.registers.contents();
        let is_possible = contents.iter().all(|content| match content {
            Content::Constant(value) | Content::Timestep(value) | Content::Growth(value) => {
                is_finite(*value)
            }
            Content::View(view) | Content::Before(view) => is_known(view) && is_finite(view.factor),
            Content::Result => true,
        });
        if !is_possible {
            return Err("a number in its functions is not finite, or a value does not exist".into());
        }
        self.tables.check::<T>()?;
        let (contacts, engines) = (self.ground.contacts.len(), self.engines.len());
        self.control.check::<T>(contents.len(), stored.len(), contacts, engines)?;
        self.engines.check::<T>(self.tables.tables.len(), stored.len())?;
        self.aerodynamics.check(contents.len())?;
        self.ground.check::<T>(contents.len(), stored.len())?;
        self.external.check(contents.len(), stored.len())
    }
}

/// A register that gets a value before or during the calculation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Load {
    /// The register.
    pub register: Register,
    /// The value.
    pub view: View,
    /// For a value that a later part gives: where the state keeps it from the step before,
    /// in SI units.
    pub remembered: Option<usize>,
    /// Whether it is always the value of the step before.
    pub is_before: bool,
}

impl Load {
    fn part(&self) -> Part {
        // A value of the step before belongs to the last part, which no program follows. So
        // it stays as it is for the whole step.
        if self.is_before {
            return Part::Accelerations;
        }
        self.view.source.part().unwrap_or(Part::Accelerations)
    }
}

/// A register that gets a number of the state before the calculation, which is most of them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Kept<T> {
    /// The register.
    pub register: Register,
    /// The place in [`State::properties`](crate::State::properties).
    pub place: usize,
    /// As in a [`View`].
    pub factor: T,
    /// As in a [`View`].
    pub takes_size: bool,
}

/// A compiled aircraft.
#[derive(Clone, Debug, PartialEq)]
pub struct Aircraft<T> {
    /// Its body.
    pub body: usize,
    /// Whether the body has a free joint.
    pub is_free: bool,
    /// The first velocity of that joint.
    pub velocity: usize,
    /// The size. The wing area and the reference point of a copy are in its state.
    pub geometry: Geometry<T>,
    /// Its part of [`State::properties`](crate::State::properties).
    pub numbers: Range<usize>,
    /// The first stored number in the state.
    pub stored: usize,
    /// How many stored numbers there are. What comes after them has no name: it is remembered
    /// from the step before.
    pub stored_count: usize,
    /// The place of the angle of attack of the largest lift among the stored numbers, if
    /// something uses it.
    pub stall_angle: Option<usize>,
    /// How many registers it has.
    pub registers: usize,
    /// The registers that never change.
    pub constants: Vec<(Register, T)>,
    /// The others that begin with a value, in the order of the parts that give them.
    pub loads: Vec<Load>,
    /// Those that are numbers of the state at first.
    pub kept: Vec<Kept<T>>,
    /// How many of `loads` have to be computed first. They come at the beginning.
    pub computed: usize,
    /// Where those of each part begin, and the end.
    part_starts: [usize; 7],
    /// The tables.
    pub tables: Tables<T>,
    /// What changes the stored numbers from step to step.
    pub control: Control,
    /// Electric motors with propellers.
    pub engines: Vec<Engine<T>>,
    /// The forces of the air.
    pub aerodynamics: Aerodynamics,
    /// Points that touch the ground.
    pub ground: Ground<T>,
    /// Other forces.
    pub external: External,
}

impl<T: Real> Aircraft<T> {
    /// How many numbers come before the stored ones: whether a step was made, and from
    /// there how fast the three velocities in body axes changed, the lift, the square of its
    /// coefficient, and the hysteresis of the stall.
    pub const HEAD: usize = 7;

    /// Where in them the three changes of the velocity are.
    pub const RATES: usize = 1;

    /// The registers that a part gives.
    #[inline]
    #[must_use]
    pub fn loads_of(&self, part: Part) -> &[Load] {
        let number = part as usize;
        &self.loads[self.part_starts[number]..self.part_starts[number + 1]]
    }
}

/// What an aircraft has while the forces of one copy are computed, and the results.
#[derive(Clone, Debug, PartialEq)]
pub struct AircraftWork<T> {
    /// The registers.
    pub registers: Vec<T>,
    /// The force of the engines, in body axes and about the origin of the body.
    pub propulsion: SpatialForce<T>,
    /// The force of the air, in body axes and about the origin of the body.
    pub aerodynamics: SpatialForce<T>,
    /// That of the ground.
    pub ground: SpatialForce<T>,
    /// That of everything else from outside.
    pub external: SpatialForce<T>,
    /// What the points that touch the ground did.
    pub contacts: Vec<ContactResult<T>>,
    /// What the engines did.
    pub engines: Vec<EngineResult<T>>,
}

impl<T: Real> AircraftWork<T> {
    /// Memory for this aircraft, with its constants in place.
    #[must_use]
    pub fn new(aircraft: &Aircraft<T>) -> Self {
        let mut work = Self {
            registers: vec![T::ZERO; aircraft.registers],
            propulsion: SpatialForce::ZERO,
            aerodynamics: SpatialForce::ZERO,
            ground: SpatialForce::ZERO,
            external: SpatialForce::ZERO,
            contacts: vec![ContactResult::default(); aircraft.ground.contacts.len()],
            engines: vec![EngineResult::default(); aircraft.engines.len()],
        };
        work.start_over(aircraft);
        work
    }

    /// Takes away what other copies left in the registers.
    pub fn start_over(&mut self, aircraft: &Aircraft<T>) {
        self.registers.fill(T::ZERO);
        for (register, value) in &aircraft.constants {
            self.registers[register.index()] = *value;
        }
    }

    /// Takes the forces away. The registers keep what they have.
    pub(crate) fn reset(&mut self) {
        self.propulsion = SpatialForce::ZERO;
        self.aerodynamics = SpatialForce::ZERO;
        self.ground = SpatialForce::ZERO;
        self.external = SpatialForce::ZERO;
    }
}

/// Adds a compiled aircraft to the model. The description was checked.
pub(crate) fn add_aircraft<T: Real>(model: &mut Model<T>, spec: &AircraftSpec) {
    let body = model.numbers[spec.body.0];
    let joints = &model.joints[model.bodies[body].joints.clone()];
    let free = joints.iter().find(|joint| joint.kind == JointKind::Free);
    let velocity = free.map_or(0, |joint| joint.velocity);
    let first = model.property_start.len();
    let stored = first + Aircraft::<T>::HEAD;
    model.property_start.resize(stored, T::ZERO);
    let starts = spec.properties.stored().iter().map(|stored| T::from_f64(stored.start));
    model.property_start.extend(starts);
    let mut constants = Vec::new();
    let mut loads = Vec::new();
    for (number, content) in (0..).zip(spec.registers.contents()) {
        let register = Register(number);
        match content {
            Content::Constant(value) => constants.push((register, T::from_f64(*value))),
            Content::Timestep(count) | Content::Growth(count) => {
                constants.push((register, model.options.timestep * T::from_f64(*count)));
            }
            Content::View(view) | Content::Before(view) => loads.push(Load {
                register,
                view: *view,
                remembered: None,
                is_before: matches!(content, Content::Before(_)),
            }),
            Content::Result => {}
        }
    }
    let is_stored = |load: &Load| matches!(load.view.source, Source::Stored(_));
    loads.sort_by_key(|load| (load.part(), is_stored(load)));
    for load in &mut loads {
        if load.part() > Part::Motion {
            load.remembered = Some(model.property_start.len());
            model.property_start.push(T::ZERO);
        }
    }
    let computed = loads.partition_point(|load| load.part() == Part::Motion && !is_stored(load));
    let kept = loads[computed..].iter().map(|load| {
        let View { source, factor, takes_size } = load.view;
        let own = if let Source::Stored(place) = source { stored + place } else { 0 };
        let place = load.remembered.unwrap_or(own);
        Kept { register: load.register, place, factor: T::from_f64(factor), takes_size }
    });
    let kept = kept.collect();
    let start_of = |number: usize| loads.partition_point(|load| (load.part() as usize) < number);
    let part_starts = std::array::from_fn(start_of);
    let stored_count = spec.properties.stored().len();
    let control =
        spec.control.compile(stored, &mut model.property_start, spec.registers.contents());
    model.aircraft_names.push(spec.name.clone());
    model.aircraft.push(Aircraft {
        body,
        is_free: free.is_some(),
        velocity,
        geometry: spec.properties.geometry().cast(),
        numbers: first..model.property_start.len(),
        stored,
        stored_count,
        stall_angle: spec.properties.place_of(Properties::STALL_ANGLE),
        registers: spec.registers.contents().len(),
        constants,
        loads,
        kept,
        computed,
        part_starts,
        tables: spec.tables.compile(),
        control,
        engines: spec.engines.compile(),
        aerodynamics: spec.aerodynamics.compile(),
        ground: spec.ground.compile(),
        external: spec.external.compile(),
    });
}

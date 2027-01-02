//! The forces on aircraft that functions and tables describe.
//!
//! The parts come in the order in which JSBSim has them: first engines, then the air, the ground
//! and other forces. A function that needs what a later part gives gets the value of the
//! step before.

mod aerodynamics;
mod airspeed;
mod control;
mod engine;
mod external;
mod ground;
mod look;
mod magnetic;
mod motion;
mod program;

pub use airspeed::mach_of_calibrated;
use look::{Look, Results, Surface, viewed};
use magnetic::Magnetic;
use rustaerial_math::{Real, Vec3};
use rustaerial_model::aircraft::{AircraftWork, Part, Source, View};
use rustaerial_model::{ForceStage, Forces, Model, StageInput};

/// The forces on all aircraft of a model, for
/// [`StageKind::Aerodynamics`](rustaerial_model::StageKind::Aerodynamics).
///
/// The air is the standard atmosphere at the altitude of each aircraft, with the wind of the
/// model and of the copy. The ground is flat at height zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AircraftForces<T> {
    surface: Surface<T>,
    /// For the control systems that measure it.
    magnetic: Option<Magnetic<T>>,
}

impl<T: Real> AircraftForces<T> {
    /// `None` if the model has no aircraft.
    #[must_use]
    pub fn new(model: &Model<T>) -> Option<Self> {
        let surface = Surface::new(model.options().place);
        (!model.aircraft().is_empty()).then_some(Self { surface, magnetic: None })
    }

    /// Adds the magnetic field, if a control system measures it. Needed for steps, and not to
    /// [`read`](Self::read) values.
    #[must_use]
    pub fn with_magnetic_field(self, model: &Model<T>) -> Self {
        Self { magnetic: Magnetic::new(model), ..self }
    }

    /// The value of an aircraft under one of its names, in the unit of that name.
    ///
    /// `work` and `accelerations` are what the calculation of all forces left for `input`.
    /// `None` if there is no such aircraft or value.
    #[must_use]
    pub fn read(
        &self,
        input: &StageInput<'_, T>,
        aircraft: usize,
        view: &View,
        work: &[AircraftWork<T>],
        accelerations: &[T],
    ) -> Option<T> {
        let (number, aircraft) = (aircraft, input.model.aircraft().get(aircraft)?);
        let is_there = match view.source {
            Source::Constant(_) | Source::Signal(_) | Source::Air(_) | Source::Random { .. } => {
                true
            }
            Source::Stored(place) => aircraft.stored + place < aircraft.numbers.end,
            Source::Register(register) => register.index() < aircraft.registers,
            Source::Ground(contact, _) => contact < aircraft.ground.contacts.len(),
            Source::Engine(engine, _) => engine < aircraft.engines.len(),
            Source::Magnetic(_) => false,
        };
        let work = work.get(number).filter(|_| is_there)?;
        let look = Look::new(aircraft, *input, self.surface);
        Some(viewed(&look, view, Some(Results { work, accelerations })))
    }
}

/// Gives the registers that show results of a part what they are now.
fn publish<T: Real>(look: &Look<'_, T>, part: Part, work: &mut AircraftWork<T>) {
    for load in look.aircraft.loads_of(part) {
        let results = Results { work, accelerations: &[] };
        let value = viewed(look, &load.view, Some(results));
        work.registers[load.register.index()] = value;
    }
}

impl<T: Real> ForceStage<T> for AircraftForces<T> {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let (works, bodies) = forces.aircraft_mut();
        for (aircraft, work) in input.model.aircraft().iter().zip(works) {
            let look = Look::new(aircraft, *input, self.surface);
            if look.has_no_past() {
                work.start_over(aircraft);
            }
            for kept in &aircraft.kept {
                let value = input.state.properties[kept.place] * kept.factor;
                let value = if kept.takes_size { value.abs() } else { value };
                work.registers[kept.register.index()] = value;
            }
            for load in &aircraft.loads[..aircraft.computed] {
                work.registers[load.register.index()] = viewed(&look, &load.view, None);
            }
            if !aircraft.engines.is_empty() {
                engine::apply(&look, work);
                publish(&look, Part::Engines, work);
                bodies[aircraft.body].force += work.propulsion;
            }
            aerodynamics::apply(&look, work);
            publish(&look, Part::Aerodynamics, work);
            ground::apply(&look, work);
            publish(&look, Part::Ground, work);
            external::apply(&look, work);
            publish(&look, Part::External, work);
            // Friction answers to all other forces, so it comes last.
            let load = &mut bodies[aircraft.body].force;
            let others = *load + work.aerodynamics + work.ground + work.external;
            ground::hold(&look, others, work);
            *load += work.aerodynamics + work.ground + work.external;
        }
    }

    fn remember(
        &self,
        input: &StageInput<'_, T>,
        forces: &Forces<T>,
        accelerations: &[T],
        next: &mut [T],
    ) -> bool {
        let mut is_first = false;
        for (aircraft, work) in input.model.aircraft().iter().zip(forces.aircraft()) {
            let look = Look::new(aircraft, *input, self.surface);
            let start = aircraft.numbers.start;
            is_first |= next[start] == T::ZERO;
            next[start] = T::ONE;
            let Vec3 { x, y, z } = look.velocity_rates(accelerations);
            next[start + 1..start + 4].copy_from_slice(&[x, y, z]);
            aerodynamics::remember(&look, work, next);
            engine::remember(&look, work, next);
            for load in &aircraft.loads {
                if let Some(place) = load.remembered {
                    let results = Results { work, accelerations };
                    next[place] = within_range(look.read(load.view.source, Some(results)));
                }
            }
            control::remember(&look, Results { work, accelerations }, next);
        }
        is_first
    }

    fn settle(&self, input: &StageInput<'_, T>, next: &mut [T]) {
        for aircraft in
            input.model.aircraft().iter().filter(|aircraft| !aircraft.engines.is_empty())
        {
            engine::settle(&Look::new(aircraft, *input, self.surface), next);
        }
    }

    fn control(
        &self,
        input: &StageInput<'_, T>,
        works: &mut [AircraftWork<T>],
        elapsed: T,
        next: &mut [T],
    ) {
        for (aircraft, work) in input.model.aircraft().iter().zip(works) {
            if !aircraft.control.is_empty() {
                let look = Look::new(aircraft, *input, self.surface);
                control::apply(&look, self.magnetic.as_ref(), work, elapsed, next);
            }
        }
    }
}

/// A function can be infinite where nothing uses it, such as a quotient at rest. A state only has
/// finite numbers.
fn within_range<T: Real>(value: T) -> T {
    let most = T::from_f64(1e38);
    value.select_less(-most, -most, most.select_less(value, most, value))
}

//! Contacts in many copies: reports, crashes, saved states. Equal means to the last bit.

mod common;

use std::sync::Arc;

use common::{INTEGRATORS, drone_in_room, gusts, pile, scatter, stack};
use rustaerial_math::{Real, Vec3};
use rustaerial_model::{
    BatchState, BodyHandle, BodySpec, ConstraintRecord, ContactMode, Integrator, JointKind,
    JointSpec, MassProperties, Model, ModelBuilder, Quantity, ShapeSpec, Solid, State, StateError,
};
use rustaerial_sim::Simulation;

fn bits<T: Real>(states: &BatchState<T>) -> Vec<u64> {
    let numbers = Quantity::ALL.into_iter().flat_map(|quantity| states.array(quantity));
    numbers.map(|value| value.to_f64().to_bits()).chain(states.steps().iter().copied()).collect()
}

fn room<T: Real>(integrator: Integrator, copies: usize, threads: usize) -> Simulation<T> {
    let model = drone_in_room(integrator, ContactMode::Solve);
    let mut simulation = Simulation::new(Arc::clone(&model), copies)
        .unwrap()
        .with_threads(threads)
        .unwrap()
        .with_stages(gusts());
    scatter(&model, simulation.states_mut());
    simulation
}

fn threads_change_nothing<T: Real>() {
    for integrator in INTEGRATORS {
        let mut alone = room::<T>(integrator, 60, 1);
        alone.step(20).unwrap();
        assert_eq!(alone.failures().count(), 0);
        let records = || (0..60).map(|copy| alone.states().copy(copy).unwrap().record().unwrap());
        assert!(records().all(|record| record.first_touch.is_some()));
        assert!(records().any(|record| record.left_out > 0));
        for threads in [2, 8] {
            let mut together = room::<T>(integrator, 60, threads);
            together.step(13).unwrap();
            together.step(7).unwrap();
            assert!(bits(together.states()) == bits(alone.states()), "{integrator:?}, {threads}");
        }
    }
}

/// All forms, which use other parts of the memory of a thread than balls and planes.
fn heap<T: Real>(model: &Arc<Model<T>>, copies: usize, threads: usize) -> Simulation<T> {
    let simulation = Simulation::new(Arc::clone(model), copies).unwrap();
    let mut simulation = simulation.with_threads(threads).unwrap();
    stack(model, simulation.states_mut());
    simulation
}

fn threads_change_no_form<T: Real>() {
    let model = Arc::new(pile::<T>(ContactMode::Solve));
    let mut alone = heap(&model, 24, 1);
    // From the start on, all kinds of pairs touch in some copy.
    let mut is_touching = vec![false; model.shape_pairs().len()];
    for copy in 0..24 {
        for contact in alone.contacts(copy).unwrap() {
            is_touching[contact.pair] = true;
        }
    }
    let forms = |pair: usize| model.shape_pairs()[pair].shapes.map(|s| model.shapes()[s].form);
    for pair in 0..is_touching.len() {
        let is_seen = (0..is_touching.len()).any(|p| is_touching[p] && forms(p) == forms(pair));
        assert!(is_seen, "{:?}", forms(pair));
    }
    alone.step(20).unwrap();
    assert_eq!(alone.failures().count(), 0);
    for threads in [2, 3] {
        let mut together = heap(&model, 24, threads);
        together.step(20).unwrap();
        assert!(bits(together.states()) == bits(alone.states()), "{threads}");
    }
}

#[test]
fn threads_do_not_change_contacts_of_any_form() {
    threads_change_no_form::<f64>();
    threads_change_no_form::<f32>();
}

#[test]
fn a_restored_simulation_repeats_the_contacts_of_all_forms() {
    let model = Arc::new(pile::<f64>(ContactMode::Solve));
    let mut original = heap(&model, 9, 1);
    original.step(10).unwrap();
    let saved = original.save();
    original.step(10).unwrap();
    for threads in [1, 3] {
        let mut other = heap(&model, 1, threads);
        other.restore(&saved).unwrap();
        other.step(10).unwrap();
        assert!(bits(other.states()) == bits(original.states()), "{threads}");
    }
}

#[test]
fn threads_do_not_change_contacts() {
    threads_change_nothing::<f64>();
    threads_change_nothing::<f32>();
}

#[test]
fn a_restored_simulation_repeats_its_contacts() {
    for integrator in INTEGRATORS {
        let mut original = room::<f64>(integrator, 5, 1);
        original.step(10).unwrap();
        let saved = original.save();
        original.step(10).unwrap();
        let expected = bits(original.states());

        let mut other = room::<f64>(integrator, 1, 1);
        other.restore(&saved).unwrap();
        // To look at contacts changes nothing.
        assert_ne!(other.contacts(4).unwrap(), []);
        other.step(10).unwrap();
        assert_eq!(bits(other.states()), expected);
        let missing = StateError::NoSuchCopy { copy: 5, copies: 5 };
        assert_eq!(other.contacts(5), Err(missing));

        other.reset(2).unwrap();
        let mut state = State::new(other.model());
        other.states().load(2, &mut state).unwrap();
        assert_eq!(state.record, Some(ConstraintRecord::default()));
        assert!(state.warm_start.iter().all(|value| *value == 0.0));
    }
}

#[test]
fn a_start_of_the_solver_that_is_not_finite_stops_only_its_copy() {
    let mut simulation = room::<f64>(Integrator::Euler, 3, 1);
    let mut state = State::new(simulation.model());
    simulation.states().load(1, &mut state).unwrap();
    state.warm_start[2] = f64::NAN;
    simulation.states_mut().store(1, &state).unwrap();
    simulation.step(5).unwrap();
    let failures: Vec<_> = simulation.failures().map(|f| (f.copy, f.quantity)).collect();
    assert_eq!(failures, [(1, Quantity::WarmStart)]);
}

/// A ball that is thrown at a wall.
fn throw(contact: ContactMode) -> Arc<Model<f64>> {
    let mut builder = ModelBuilder::new();
    builder.options.gravity = Vec3::ZERO;
    builder.options.timestep = 0.01;
    builder.options.constraints.contact = contact;
    let mass =
        MassProperties { mass: 1.0, principal: Vec3::splat(0.01), ..MassProperties::default() };
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    let position = Vec3::new(0.0, 0.0, 1.0);
    let name = "guard".into();
    let body = BodySpec { name, position, mass, joints, ..BodySpec::default() };
    let body = builder.add_body(BodyHandle::WORLD, body);
    builder.add_shape(ShapeSpec { name: "wall".into(), ..ShapeSpec::default() });
    let solid = Solid::Sphere { radius: 0.1 };
    builder.add_shape(ShapeSpec { name: "tip".into(), body, solid, ..ShapeSpec::default() });
    Arc::new(builder.build().unwrap())
}

/// The ball needs 0.9 s at 1 m/s. The first step that begins with a touch notes it.
#[test]
fn a_crash_names_both_bodies_in_its_step() {
    for contact in [ContactMode::Detect, ContactMode::Solve] {
        let model = throw(contact);
        let mut simulation = Simulation::new(Arc::clone(&model), 2).unwrap();
        // Only the second flies.
        *simulation.states_mut().copy_mut(1).unwrap().velocities_mut().get_mut(2).unwrap() = -1.0;
        simulation.step(90).unwrap();
        let record = |simulation: &Simulation<f64>, copy| {
            simulation.states().copy(copy).unwrap().record().unwrap()
        };
        assert_eq!(record(&simulation, 1).first_touch, None);
        // Rounding decides whether it touches after 90 or 91 steps.
        let mut force = None;
        for _ in 0..2 {
            // The step that begins with a touch is the one that notes it.
            if let [contact] = simulation.contacts(1).unwrap() {
                assert_eq!(contact.normal(), Vec3::new(0.0, 0.0, 1.0));
                force = force.or(Some(contact.world_force().z));
            }
            simulation.step(1).unwrap();
            assert_eq!(record(&simulation, 1).first_touch.is_some(), force.is_some());
        }
        assert_eq!(force.unwrap() > 0.0, contact == ContactMode::Solve);
        assert_eq!(record(&simulation, 0).first_touch, None);
        let pair = model.shape_pairs()[record(&simulation, 1).first_touch.unwrap()];
        assert_eq!(pair.shapes.map(|shape| model.shape_name(shape)), ["wall", "tip"]);
        let bodies = pair.shapes.map(|shape| model.shapes()[shape].body);
        assert_eq!(bodies.map(|body| model.body_name(body)), ["world", "guard"]);

        assert_eq!(simulation.contacts(0).unwrap(), []);

        // It goes on through the wall, or comes back. The note stays until the reset.
        simulation.step(200).unwrap();
        let height = simulation.states().copy(1).unwrap().positions().get(2).unwrap();
        assert_eq!(height > 0.1, contact == ContactMode::Solve, "{height}");
        assert!(record(&simulation, 1).first_touch.is_some());
        simulation.reset(1).unwrap();
        assert_eq!(record(&simulation, 1), ConstraintRecord::default());
    }
}

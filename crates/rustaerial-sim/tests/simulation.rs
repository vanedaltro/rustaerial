//! Copies, threads, failures, and saved states. Equal means to the last bit.

mod common;

use std::sync::Arc;

use common::{INTEGRATORS, drone, gusts, scatter, start};
use rustaerial_math::{Real, Vec3};
use rustaerial_model::{
    BatchState, ForceStage, Forces, Integrator, Model, ModelBuilder, Quantity, StageInput,
    StageKind, Stages, State, StateError,
};
use rustaerial_sim::{Backend, Failure, Simulation, SimulationError, Snapshot};

/// All numbers of all copies. `==` would take 0 and -0 as equal.
fn bits<T: Real>(states: &BatchState<T>) -> Vec<u64> {
    let numbers = Quantity::ALL.into_iter().flat_map(|quantity| states.array(quantity));
    numbers.map(|value| value.to_f64().to_bits()).chain(states.steps().iter().copied()).collect()
}

fn state_of<T: Real>(states: &BatchState<T>, copy: usize) -> State<T> {
    let mut state = State::new(&ModelBuilder::new().build().unwrap());
    states.load(copy, &mut state).unwrap();
    state
}

fn windy<T: Real>(integrator: Integrator, copies: usize, threads: usize) -> Simulation<T> {
    let model = drone(integrator);
    let mut simulation = Simulation::new(Arc::clone(&model), copies)
        .unwrap()
        .with_threads(threads)
        .unwrap()
        .with_stages(gusts())
        .with_seed(42);
    scatter(&model, simulation.states_mut());
    simulation
}

fn threads_change_nothing<T: Real>() {
    for integrator in INTEGRATORS {
        let mut alone = windy::<T>(integrator, 1000, 1);
        let begin = bits(alone.states());
        alone.step(40).unwrap();
        assert_eq!(alone.failures().count(), 0);
        assert_ne!(bits(alone.states()), begin);
        for threads in [2, 3, 8] {
            let mut together = windy::<T>(integrator, 1000, threads);
            // Many short calls are the same as a long one.
            for _ in 0..4 {
                together.step(10).unwrap();
            }
            assert!(bits(together.states()) == bits(alone.states()), "{integrator:?}, {threads}");
        }
    }
}

#[test]
fn a_thousand_copies_do_not_depend_on_the_number_of_threads() {
    threads_change_nothing::<f64>();
}

#[test]
fn a_thousand_copies_do_not_depend_on_the_number_of_threads_in_32_bit() {
    threads_change_nothing::<f32>();
}

fn copies_equal_single_runs<T: Real>() {
    for integrator in INTEGRATORS {
        let model = drone::<T>(integrator);
        let mut many = Simulation::new(Arc::clone(&model), 1000).unwrap().with_threads(4).unwrap();
        scatter(&model, many.states_mut());
        many.step(20).unwrap();
        let mut one = Simulation::new(Arc::clone(&model), 1).unwrap();
        for copy in 0..1000 {
            one.states_mut().store(0, &start(&model, copy)).unwrap();
            one.step(20).unwrap();
            let (mut ours, mut theirs) =
                (BatchState::new(&model, 1).unwrap(), BatchState::new(&model, 1).unwrap());
            ours.store(0, &state_of(one.states(), 0)).unwrap();
            theirs.store(0, &state_of(many.states(), copy)).unwrap();
            assert!(bits(&ours) == bits(&theirs), "{integrator:?}, copy {copy}");
        }
    }
}

#[test]
fn a_thousand_copies_equal_a_thousand_single_runs() {
    copies_equal_single_runs::<f64>();
}

#[test]
fn a_thousand_copies_equal_a_thousand_single_runs_in_32_bit() {
    copies_equal_single_runs::<f32>();
}

#[test]
fn a_restored_simulation_repeats_the_original() {
    for integrator in INTEGRATORS {
        let mut original = windy::<f64>(integrator, 20, 2);
        // One copy has failed by then, which belongs to the state too.
        *original.states_mut().copy_mut(5).unwrap().velocities_mut().get_mut(0).unwrap() = f64::NAN;
        original.step(30).unwrap();
        let saved = original.save();
        original.step(40).unwrap();
        let expected = bits(original.states());

        original.restore(&saved).unwrap();
        assert_eq!(bits(original.states()), bits(&saved.states));
        original.step(40).unwrap();
        assert_eq!(bits(original.states()), expected);

        // Also in a new simulation with another seed and other threads.
        let mut other = Simulation::new(Arc::clone(original.model()), 3)
            .unwrap()
            .with_stages(gusts())
            .with_seed(1);
        other.restore(&saved).unwrap();
        assert_eq!(other.states().seed(), 42);
        other.step(40).unwrap();
        assert_eq!(bits(other.states()), expected);
        assert_eq!(other.failures().map(|failure| failure.copy).collect::<Vec<_>>(), [5]);
    }
}

#[test]
fn the_seed_and_the_copy_choose_the_random_numbers() {
    let model = drone::<f64>(Integrator::Euler);
    let run = |seed| {
        let simulation = Simulation::new(Arc::clone(&model), 2).unwrap();
        let mut simulation = simulation.with_stages(gusts()).with_seed(seed);
        simulation.step(5).unwrap();
        let velocity = |copy| simulation.states().copy(copy).unwrap().velocities().get(0).unwrap();
        [velocity(0), velocity(1)]
    };
    // Both copies start alike.
    assert_ne!(run(1)[0], run(1)[1]);
    assert_ne!(run(1)[0], run(2)[0]);
    assert_eq!(run(1), run(1));
}

/// Pushes one copy harder and harder, until 64 bit cannot hold the velocity.
struct Explosion;

impl ForceStage<f64> for Explosion {
    fn apply(&self, input: &StageInput<'_, f64>, forces: &mut Forces<f64>) {
        if input.state.key.copy == 13 && input.state.steps >= 20 {
            forces.bodies_mut()[1].add_force(Vec3::splat(f64::MAX), Vec3::ZERO);
        }
    }
}

#[test]
fn a_failed_copy_is_reported_and_the_others_continue() {
    for integrator in INTEGRATORS {
        for threads in [1, 8] {
            let mut healthy = windy::<f64>(integrator, 100, threads);
            let mut stages = gusts();
            stages.add(StageKind::Propulsion, Explosion);
            let mut simulation = windy::<f64>(integrator, 100, threads).with_stages(stages);
            let mut copy = simulation.states_mut().copy_mut(77).unwrap();
            *copy.joint_forces_mut().get_mut(6).unwrap() = f64::INFINITY;

            simulation.step(50).unwrap();
            let failures: Vec<_> = simulation.failures().copied().collect();
            let time = simulation.states().copy(13).unwrap().time();
            assert!((time - 0.04).abs() < 1e-15);
            let expected = [
                Failure { copy: 13, time, quantity: Quantity::Velocities },
                Failure { copy: 77, time: 0.0, quantity: Quantity::JointForces },
            ];
            assert_eq!(failures, expected);
            let text = failures[1].to_string();
            assert_eq!(text, "copy 77 stopped at 0 s: JointForces would not be finite");

            // It keeps its last valid state, however long the others go on.
            healthy.step(20).unwrap();
            let last = state_of(healthy.states(), 13);
            simulation.step(10).unwrap();
            assert_eq!(state_of(simulation.states(), 13), last);
            assert_eq!(simulation.failures().count(), 2);

            healthy.step(40).unwrap();
            for copy in (0..100).filter(|copy| ![13, 77].contains(copy)) {
                assert_eq!(state_of(simulation.states(), copy), state_of(healthy.states(), copy));
            }

            simulation.reset(13).unwrap();
            assert_eq!(simulation.failures().count(), 1);
            let copy = simulation.states().copy(13).unwrap();
            assert_eq!((copy.time(), copy.steps()), (0.0, 20));
            simulation.states_mut().steps_mut()[13] = 0;
            simulation.step(5).unwrap();
            assert_eq!(simulation.states().copy(13).unwrap().steps(), 5);
            let missing = StateError::NoSuchCopy { copy: 100, copies: 100 };
            assert_eq!(simulation.reset(100), Err(missing));
        }
    }
}

/// Air, drag and rotors of the model act without being asked for, and only once.
#[test]
fn the_stages_of_the_model_are_added() {
    let model = drone::<f64>(Integrator::Euler);
    let mut stages = Stages::new();
    stages.add(StageKind::Air, rustaerial_flight::SimpleFluid::new(&model).unwrap());
    stages.add(StageKind::Air, rustaerial_flight::AreaDrag::new(&model).unwrap());
    stages.add(StageKind::Propulsion, rustaerial_flight::Propulsion::new(&model).unwrap());
    let mut expected = start(&model, 0);
    let mut workspace = rustaerial_dynamics::Workspace::new(&model);
    for _ in 0..10 {
        rustaerial_dynamics::step(&model, &stages, &mut expected, &mut workspace).unwrap();
    }
    for replace in [false, true] {
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        if replace {
            simulation = simulation.with_stages(Stages::new()).with_stages(Stages::new());
        }
        simulation.states_mut().store(0, &start(&model, 0)).unwrap();
        simulation.step(10).unwrap();
        assert_eq!(state_of(simulation.states(), 0), expected);
    }
}

#[test]
fn states_can_be_replaced_if_they_fit() {
    let mut simulation = windy::<f64>(Integrator::Euler, 10, 2);
    let model = Arc::clone(simulation.model());
    // More copies, in other blocks.
    *simulation.states_mut() = BatchState::with_width(&model, 30, 7).unwrap();
    simulation.step(3).unwrap();
    assert_eq!(simulation.states().copy(29).unwrap().steps(), 3);
    *simulation.states_mut() = BatchState::new(&model, 0).unwrap();
    simulation.step(3).unwrap();

    let empty: Model<f64> = ModelBuilder::new().build().unwrap();
    let foreign = Simulation::new(Arc::new(empty), 2).unwrap();
    let error = simulation.restore(&foreign.save()).unwrap_err();
    assert!(matches!(error, StateError::WrongSize { quantity: Quantity::Positions, .. }));
    *simulation.states_mut() = foreign.states().clone();
    assert_eq!(simulation.step(1), Err(SimulationError::State(error)));

    let copies = usize::MAX;
    let error = Simulation::new(model, copies).unwrap_err();
    assert_eq!(error, SimulationError::State(StateError::TooManyCopies { copies }));
}

struct Panic;

impl ForceStage<f64> for Panic {
    fn apply(&self, input: &StageInput<'_, f64>, _: &mut Forces<f64>) {
        assert!(input.state.key.copy != 50 || input.state.steps != 7, "stage of copy 50");
    }
}

/// The threads must neither hide a panic nor hang, and must stay usable.
#[test]
fn a_panic_in_a_stage_reaches_the_caller() {
    for threads in [1, 4] {
        let mut stages = Stages::new();
        stages.add(StageKind::Control, Panic);
        let mut simulation = windy::<f64>(Integrator::Euler, 100, threads).with_stages(stages);
        let step = std::panic::AssertUnwindSafe(|| simulation.step(10));
        let panic = std::panic::catch_unwind(step).unwrap_err();
        assert_eq!(panic.downcast_ref::<&str>(), Some(&"stage of copy 50"));
        let mut simulation = simulation.with_stages(gusts());
        assert_eq!(simulation.states().copies(), 100);
        simulation.step(10).unwrap();
        assert!(simulation.states().copy(50).unwrap().steps() >= 10);
    }
}

/// A backend that only counts, as a stand-in for one with its own memory.
struct Counter;

impl Backend<f32> for Counter {
    fn step(&mut self, copies: &mut Snapshot<f32>, steps: usize) -> Result<(), SimulationError> {
        assert_eq!(copies.failures.len(), copies.states.copies());
        if steps > 100 {
            return Err(SimulationError::Backend("lost".into()));
        }
        for count in copies.states.steps_mut() {
            *count += u64::try_from(steps).unwrap();
        }
        Ok(())
    }
}

#[test]
fn another_backend_can_take_over() {
    let model = drone::<f32>(Integrator::Euler);
    let mut simulation = Simulation::with_backend(model, 3, Counter).unwrap();
    simulation.step(5).unwrap();
    assert_eq!(simulation.states().copy(2).unwrap().steps(), 5);
    assert_eq!(simulation.step(101).unwrap_err().to_string(), "lost");
}

#[test]
fn simulations_can_move_between_threads() {
    fn movable<T: Send + 'static>() {}
    movable::<Simulation<f32>>();
}

#[test]
fn the_number_of_threads_can_change_between_steps() {
    let model = drone::<f64>(Integrator::Euler);
    let run = |threads: [usize; 3]| {
        let mut simulation = Simulation::new(Arc::clone(&model), 40).unwrap();
        scatter(&model, simulation.states_mut());
        for threads in threads {
            simulation.set_threads(threads).unwrap();
            assert_eq!(simulation.threads(), threads);
            simulation.step(20).unwrap();
        }
        simulation.states().clone()
    };
    assert_eq!(run([1, 1, 1]), run([3, 1, 4]));
}

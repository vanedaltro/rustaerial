//! Bodies that are attached where they are, without a jump.

mod common;

use std::sync::Arc;

use common::{INTEGRATORS, carrier};
use rustaerial_dynamics::{Workspace, forward};
use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, EqualityKindSpec, Integrator, JointKind, JointPlace, JointSpec,
    MassProperties, Model, ModelBuilder, Quantity, Stages, State, StateError,
};
use rustaerial_sim::Simulation;

/// Two free bodies that turn and fly past each other, far from the places that the model has.
fn start<T: Real>(model: &Model<T>) -> State<T> {
    let mut state = State::new(model);
    let positions = [3.0, 1.0, 2.0, 0.9, 0.1, -0.3, 0.2, 3.2, 1.1, 1.4, 0.2, 0.7, 0.1, -0.5];
    state.positions = positions.map(T::from_f64).to_vec();
    let speeds = [1.0, 0.4, -0.3, 0.2, -0.1, 0.3, 0.5, 0.0, 0.1, 0.0, 0.5, 0.0];
    state.velocities = speeds.map(T::from_f64).to_vec();
    state
}

/// How the second body is placed in the axes of the first one.
fn apart<T: Real>(state: &State<T>) -> (Vec3<f64>, Quat<f64>) {
    let number = |at: usize| state.positions[at].to_f64();
    let place = |at| Vec3::new(number(at), number(at + 1), number(at + 2));
    let turn = |at| Quat::new(number(at), number(at + 1), number(at + 2), number(at + 3));
    let back = turn(3).normalized().conjugate();
    (back.rotate(place(7) - place(0)), back * turn(10).normalized())
}

/// The angle between two attitudes.
fn turn(from: Quat<f64>, to: Quat<f64>) -> f64 {
    (from.conjugate() * to).rotation_vector().norm()
}

/// The momentum of all bodies, and their angular momentum about the origin of the world.
fn momenta(model: &Model<f64>, state: &State<f64>) -> [Vec3<f64>; 2] {
    let mut workspace = Workspace::new(model);
    forward(model, &Stages::new(), state, &mut workspace).unwrap();
    let mut sums = [Vec3::ZERO; 2];
    for (body, motion) in model.bodies().iter().zip(workspace.bodies()).skip(1) {
        let (center, turning) = (body.mass.center, motion.velocity.angular);
        let speed = motion.velocity.linear + turning.cross(center);
        let push = motion.pose.rotation * speed * body.mass.mass;
        let spin = motion.pose.rotation * (body.mass.tensor() * turning);
        sums[0] += push;
        sums[1] += motion.pose.point_to_parent(center).cross(push) + spin;
    }
    sums
}

fn load<T: Real>(simulation: &Simulation<T>, copy: usize) -> State<T> {
    let mut state = State::new(simulation.model());
    simulation.states().load(copy, &mut state).unwrap();
    state
}

/// What the force of an equality changes in the momenta, relative to what they are.
fn change(model: &Model<f64>, before: &State<f64>, after: &State<f64>) -> [f64; 2] {
    let (before, after) = (momenta(model, before), momenta(model, after));
    std::array::from_fn(|at| (after[at] - before[at]).norm() / before[at].norm())
}

#[test]
fn momentum_stays_when_a_load_is_taken_and_dropped_where_it_is() {
    for integrator in INTEGRATORS {
        let model = carrier::<f64>(integrator);
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        simulation.states_mut().store(0, &start(&model)).unwrap();
        simulation.step(10).unwrap();
        for takes in [true, false, true] {
            let before = load(&simulation, 0);
            if takes {
                simulation.attach(0, 0).unwrap();
            } else {
                simulation.states_mut().copy_mut(0).unwrap().set_equality(0, false).unwrap();
            }
            // By itself this moves nothing, so the momenta are the same to the last bit.
            let after = load(&simulation, 0);
            assert_eq!(after.positions, before.positions);
            assert_eq!(after.velocities, before.velocities);
            assert_eq!(after.equalities, [takes]);
            for steps in [1, 499] {
                simulation.step(steps).unwrap();
                let [along, _] = change(&model, &before, &load(&simulation, 0));
                assert!(along < 1e-9, "{integrator:?} {takes}: {along:e}");
            }
        }
    }
}

/// The requirement: a load is released in cruise. Until then it is held, so the force between both
/// is not zero before. In the step that drops the load, both momenta stay to 1e-9. That along the way
/// also does later. The angular one does with Runge-Kutta 4. The other integrators change that of
/// any body that turns freely by about 1e-8 in a second, with a load or without one.
#[test]
fn both_momenta_stay_when_a_load_is_dropped_in_cruise() {
    for integrator in INTEGRATORS {
        let model = carrier::<f64>(integrator);
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        let mut state = start(&model);
        // 15 m/s ahead, both alike and without turning, as in level flight.
        for speed in state.velocities.chunks_mut(6) {
            speed.copy_from_slice(&[15.0, 0.5, 0.0, 0.0, 0.0, 0.0]);
        }
        simulation.states_mut().store(0, &state).unwrap();
        simulation.attach(0, 0).unwrap();
        // The load is carried through a turn for a while.
        let mut held = load(&simulation, 0);
        for (speed, more) in held.velocities.iter_mut().zip([0.0, 0.0, 0.0, 0.5, 0.3, 1.0]) {
            *speed += more;
        }
        simulation.states_mut().store(0, &held).unwrap();
        simulation.step(500).unwrap();
        let before = load(&simulation, 0);
        simulation.states_mut().copy_mut(0).unwrap().set_equality(0, false).unwrap();
        for steps in [1, 499] {
            simulation.step(steps).unwrap();
            let [along, around] = change(&model, &before, &load(&simulation, 0));
            println!("{integrator:?}, {steps} steps: {along:e} and {around:e}");
            assert!(along < 1e-9, "{integrator:?}: {along:e}");
            if steps == 1 || integrator == Integrator::RungeKutta4 {
                assert!(around < 1e-9, "{integrator:?}: {around:e}");
            }
        }
        // They really are apart.
        let now = (apart(&load(&simulation, 0)).0 - apart(&before).0).norm();
        assert!(now > 0.01, "{integrator:?}: {now}");
    }
}

/// The same with a drone whose centre of mass is not its origin, and which holds the load with a
/// hand on a hinge. Letting go has no effect of its own: the flight is to the last bit that of a
/// model without any equality. So its momenta change only by what the integrator does to bodies
/// that turn. That is nothing with Runge-Kutta 4. With the others it is up to 1.7e-7 in the
/// step and 2.7e-5 in a second, and MuJoCo 4.2.0 gives the same numbers for these bodies.
#[test]
fn letting_go_with_an_arm_changes_no_more_than_the_integrator() {
    for integrator in INTEGRATORS {
        let mut builder = common::carrier_builder(integrator);
        let drone = builder.bodies().next().unwrap().0;
        builder.body_mut(drone).unwrap().mass.center = Vec3::new(0.01, 0.0, -0.02);
        let hinge = JointSpec {
            kind: JointKind::Hinge,
            axis: Vec3::new(0.0, 1.0, 0.0),
            ..JointSpec::default()
        };
        let mass = MassProperties {
            mass: 0.1,
            center: Vec3::new(0.0, 0.0, -0.1),
            principal: Vec3::new(4e-4, 4e-4, 2e-5),
            ..MassProperties::default()
        };
        let arm = builder.add_body(
            drone,
            BodySpec {
                position: Vec3::new(0.0, 0.0, -0.05),
                mass,
                joints: vec![hinge],
                ..BodySpec::default()
            },
        );
        let EqualityKindSpec::Weld { places, .. } = &mut builder.equalities_mut()[0].kind else {
            panic!("the carrier holds its load with a weld");
        };
        (places[0].body, places[0].position) = (arm, Vec3::new(0.0, 0.0, -0.2));
        let model = Arc::new(builder.build::<f64>().unwrap());
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        let mut state = State::new(&model);
        for (at, speed) in [15.0, 0.5, 0.0, 0.5, 0.3, 1.0].into_iter().enumerate() {
            state.velocities[at] = speed;
        }
        // The load is at rest against the drone.
        let loads = model.bodies().last().unwrap().velocities.start;
        let way = Vec3::new(0.0, 0.0, -0.5);
        let speed = Vec3::new(15.0, 0.5, 0.0) + Vec3::new(0.5, 0.3, 1.0).cross(way);
        let all = [speed.x, speed.y, speed.z, 0.5, 0.3, 1.0];
        state.velocities[loads..].copy_from_slice(&all);
        simulation.states_mut().store(0, &state).unwrap();
        simulation.attach(0, 0).unwrap();
        simulation.step(500).unwrap();
        let before = load(&simulation, 0);
        simulation.states_mut().copy_mut(0).unwrap().set_equality(0, false).unwrap();

        // The same bodies without an equality.
        let mut bare = ModelBuilder::new();
        bare.options = builder.options;
        for (body, spec) in builder.bodies() {
            bare.add_body(if body == arm { drone } else { BodyHandle::WORLD }, spec.clone());
        }
        let mut free = Simulation::new(Arc::new(bare.build().unwrap()), 1).unwrap();
        let mut start = State::new(free.model());
        start.positions.clone_from(&before.positions);
        start.velocities.clone_from(&before.velocities);
        free.states_mut().store(0, &start).unwrap();
        for (steps, most) in [(1, 3e-7), (499, 5e-5)] {
            simulation.step(steps).unwrap();
            free.step(steps).unwrap();
            let (own, other) = (load(&simulation, 0), load(&free, 0));
            assert_eq!(own.positions, other.positions, "{integrator:?}, {steps} steps");
            assert_eq!(own.velocities, other.velocities, "{integrator:?}, {steps} steps");
            let changes = change(&model, &before, &own);
            println!("{integrator:?}, {steps} steps: {changes:?}");
            let most = if integrator == Integrator::RungeKutta4 { 1e-9 } else { most };
            assert!(changes.iter().all(|own| *own < most), "{integrator:?}: {changes:?}");
        }
    }
}

/// An equality is a stiff spring and not a rigid part, so while it stops a load, the two places
/// where its forces act are up to 0.1 mm apart. As in MuJoCo, that turns both bodies a little,
/// less so if the equality is harder. MuJoCo gives 8.8e-5 and 2.3e-5 for these numbers.
#[test]
fn angular_momentum_stays_as_well_as_the_equality_is_hard() {
    for integrator in INTEGRATORS {
        let error = |parts: u32| {
            let mut builder = common::carrier_builder(integrator);
            builder.options.timestep /= f64::from(parts);
            builder.equalities_mut()[0].softness.reference[0] /= f64::from(parts);
            let model = Arc::new(builder.build().unwrap());
            let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
            let before = start(&model);
            simulation.states_mut().store(0, &before).unwrap();
            simulation.attach(0, 0).unwrap();
            simulation.step(250 * parts as usize).unwrap();
            change(&model, &before, &load(&simulation, 0))[1]
        };
        let (soft, hard) = (error(1), error(4));
        assert!(soft < 1.5e-4, "{integrator:?}: {soft:e}");
        assert!(hard < 0.4 * soft, "{integrator:?}: {soft:e} {hard:e}");
    }
}

#[test]
fn a_load_that_is_taken_where_it_is_does_not_jump() {
    for integrator in INTEGRATORS {
        let model = carrier::<f64>(integrator);
        let step = model.options().timestep;
        let state = start(&model);
        let run = |takes_here: bool| {
            let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
            simulation.states_mut().store(0, &state).unwrap();
            if takes_here {
                simulation.attach(0, 0).unwrap();
            } else {
                simulation.states_mut().copy_mut(0).unwrap().set_equality(0, true).unwrap();
            }
            let mut last = apart(&state);
            let (mut most, mut most_turn) = (0.0_f64, 0.0_f64);
            for _ in 0..500 {
                simulation.step(1).unwrap();
                let now = apart(&load(&simulation, 0));
                most = most.max((now.0 - last.0).norm());
                most_turn = most_turn.max(turn(last.1, now.1));
                last = now;
            }
            let moved = ((last.0 - apart(&state).0).norm(), turn(apart(&state).1, last.1));
            (most / step, most_turn / step, moved)
        };
        // Against each other, they move 2 m/s and turn 1 rad/s at most at the start.
        let (speed, turning, (distance, angle)) = run(true);
        assert!(speed < 2.0 && turning < 1.0, "{integrator:?}: {speed} {turning}");
        assert!(distance < 2e-4 && angle < 1e-3, "{integrator:?}: {distance} {angle}");
        // The places of the model are somewhere else, so those pull the load through the room.
        let (speed, _, (distance, _)) = run(false);
        assert!(speed > 4.0 && distance > 0.1, "{integrator:?}: {speed} {distance}");
    }
}

/// Nothing pulls at a load that does not move against what takes it.
#[test]
fn a_load_at_rest_stays_where_it_is() {
    fn check<T: Real>(most: f64) {
        for integrator in INTEGRATORS {
            let model = carrier::<T>(integrator);
            let mut state = start(&model);
            let speeds = [1.0, 0.4, -0.3, 0.0, 0.0, 0.0].map(T::from_f64);
            state.velocities = [speeds, speeds].concat();
            let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
            simulation.states_mut().store(0, &state).unwrap();
            simulation.attach(0, 0).unwrap();
            simulation.step(500).unwrap();
            let (before, after) = (apart(&state), apart(&load(&simulation, 0)));
            let (distance, angle) = ((after.0 - before.0).norm(), turn(before.1, after.1));
            assert!(distance < most && angle < most, "{integrator:?}: {distance:e} {angle:e}");
        }
    }
    check::<f64>(1e-13);
    check::<f32>(1e-5);
}

/// A copy in a block takes its load at another place than its neighbours, or not at all.
#[test]
fn each_copy_has_its_own_places() {
    fn check<T: Real>() {
        let model = carrier::<T>(Integrator::ImplicitFast);
        let moved = |copy: usize| {
            let mut state = start(&model);
            state.positions[7] += T::from_f64(0.1 * f64::from(u32::try_from(copy).unwrap()));
            state
        };
        let run = |copies: &[usize]| {
            let mut simulation = Simulation::new(Arc::clone(&model), copies.len()).unwrap();
            for (place, &copy) in copies.iter().enumerate() {
                simulation.states_mut().store(place, &moved(copy)).unwrap();
                if copy % 3 != 2 {
                    simulation.attach(place, 0).unwrap();
                }
            }
            simulation.step(100).unwrap();
            let own = |place| {
                let state = load(&simulation, place);
                (state.positions, state.velocities, state.held_places, state.equalities)
            };
            (0..copies.len()).map(own).collect::<Vec<_>>()
        };
        let together = run(&(0..11).collect::<Vec<_>>());
        for (copy, own) in together.iter().enumerate() {
            assert_eq!(own, &run(&[copy])[0], "{copy}");
        }
        assert_ne!(together[0], together[1]);
    }
    check::<f64>();
    check::<f32>();
}

#[test]
fn what_cannot_be_attached_is_an_error_and_changes_nothing() {
    let mut builder = common::carrier_builder(Integrator::Euler);
    let body = builder.bodies().next().unwrap().0;
    let hinge = JointSpec { kind: JointKind::Hinge, ..JointSpec::default() };
    builder.body_mut(body).unwrap().joints = vec![hinge];
    let follower = JointPlace { body, joint: 0 };
    let mut other = builder.equalities()[0].clone();
    other.name = "still".into();
    other.kind = EqualityKindSpec::Joints { follower, leader: None, polynomial: [0.0; 5] };
    builder.add_equality(other);
    let model = Arc::new(builder.build::<f64>().unwrap());
    let mut simulation = Simulation::new(model, 1).unwrap();
    let before = load(&simulation, 0);
    let no_such = StateError::NoSuchEquality { equality: 2, equalities: 2 };
    assert_eq!(simulation.attach(0, 2), Err(no_such));
    assert_eq!(simulation.attach(0, 1), Err(StateError::HoldsNoPlaces { equality: 1 }));
    assert_eq!(simulation.attach(1, 0), Err(StateError::NoSuchCopy { copy: 1, copies: 1 }));
    assert_eq!(load(&simulation, 0), before);
    *simulation.states_mut().copy_mut(0).unwrap().positions_mut().get_mut(0).unwrap() = f64::NAN;
    let quantity = Quantity::Positions;
    assert_eq!(simulation.attach(0, 0), Err(StateError::NotFinite { quantity }));
    assert_eq!(load(&simulation, 0).equalities, before.equalities);
}

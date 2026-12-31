use std::collections::HashSet;

use rustaerial_math::{
    Frame, Mat3, Quat, Random, Real, SpatialForce, SpatialMatrix, SymMat3, Vec3,
};

use crate::*;

fn vec3(x: f64, y: f64, z: f64) -> Vec3<f64> {
    Vec3::new(x, y, z)
}

/// 1 kg with three moments of inertia of 1 kg m^2.
fn body(name: &str, position: Vec3<f64>, joints: Vec<JointSpec>) -> BodySpec {
    let mass = MassProperties { mass: 1.0, principal: Vec3::splat(1.0), ..Default::default() };
    BodySpec { name: name.into(), position, mass, joints, ..Default::default() }
}

fn joint(name: &str, kind: JointKind) -> JointSpec {
    JointSpec { name: name.into(), kind, ..Default::default() }
}

/// Every kind of joint, several in one body, a fixed body, and children added
/// after other bodies.
fn tree() -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    let a = builder.add_body(
        BodyHandle::WORLD,
        BodySpec {
            attitude: Quat::new(2.0, 0.0, 0.0, 2.0),
            ..body("a", vec3(0.0, 0.0, 1.0), vec![joint("fa", JointKind::Free)])
        },
    );
    let slide = JointSpec {
        axis: vec3(0.0, 0.0, 2.0),
        reference: 0.2,
        spring_reference: 0.1,
        ..joint("sb", JointKind::Slide)
    };
    let ball = JointSpec { anchor: vec3(0.0, 0.0, 0.1), ..joint("bb", JointKind::Ball) };
    let b = builder.add_body(BodyHandle::WORLD, body("b", vec3(1.0, 0.0, 0.0), vec![slide, ball]));
    let hinge = JointSpec {
        axis: vec3(3.0, 0.0, 4.0),
        reference: 0.5,
        spring_reference: 0.3,
        damping: 1.0,
        armature: 0.01,
        ..joint("hc", JointKind::Hinge)
    };
    let c = builder.add_body(a, body("c", vec3(0.0, 1.0, 0.0), vec![hinge]));
    builder.add_body(b, body("d", vec3(0.0, 1.0, 0.0), vec![]));
    let two = vec![joint("he", JointKind::Hinge), joint("se", JointKind::Slide)];
    builder.add_body(a, body("e", vec3(0.0, 2.0, 0.0), two));
    builder.add_body(c, body("f", vec3(0.0, 2.0, 0.0), vec![joint("hf", JointKind::Hinge)]));
    for (name, joint, dynamics) in [
        ("push", 0, Dynamics::None),
        ("turn", 1, Dynamics::Filter(0.1)),
        ("hold", 1, Dynamics::Integrator),
    ] {
        let target = TargetSpec::Joint { body: b, joint, in_parent: false };
        let name = name.into();
        builder.add_actuator(ActuatorSpec { name, target, dynamics, ..Default::default() });
    }
    builder
}

fn model<T: Real>() -> Model<T> {
    let mut builder = tree();
    crate::propulsion::tests::add_parts(&mut builder);
    crate::sensor::tests::add_sensors(&mut builder);
    builder.build().unwrap()
}

/// The expected numbers were printed by MuJoCo 4.2.0 for the same bodies, added
/// in the same order through `mjSpec`.
#[test]
fn order_and_offsets_are_those_of_mujoco() {
    let model = model::<f64>();
    let bodies = model.bodies();
    let names: Vec<_> = (0..bodies.len()).map(|body| model.body_name(body)).collect();
    assert_eq!(names, ["world", "a", "c", "f", "e", "b", "d"]);
    let names: Vec<_> = (0..model.joints().len()).map(|joint| model.joint_name(joint)).collect();
    assert_eq!(names, ["fa", "hc", "hf", "he", "se", "sb", "bb"]);
    assert_eq!((model.position_count(), model.velocity_count()), (16, 14));

    let parents: Vec<_> = bodies.iter().map(|body| body.parent).collect();
    assert_eq!(parents, [0, 0, 1, 2, 1, 0, 5]);
    let joints: Vec<_> = bodies.iter().map(|body| body.joints.clone()).collect();
    assert_eq!(joints, [0..0, 0..1, 1..2, 2..3, 3..5, 5..7, 7..7]);
    let velocities: Vec<_> = bodies.iter().map(|body| body.velocities.clone()).collect();
    assert_eq!(velocities, [0..0, 0..6, 6..7, 7..8, 8..10, 10..14, 14..14]);
    let positions: Vec<_> = bodies.iter().map(|body| body.positions.clone()).collect();
    assert_eq!(positions, [0..0, 0..7, 7..8, 8..9, 9..11, 11..16, 16..16]);

    let starts: Vec<_> = model.joints().iter().map(|j| (j.body, j.position, j.velocity)).collect();
    let expected =
        [(1, 0, 0), (2, 7, 6), (3, 8, 7), (4, 9, 8), (4, 10, 9), (5, 11, 10), (5, 12, 11)];
    assert_eq!(starts, expected);

    let half = 0.7071067811865475;
    let near = |ours: &[f64], expected: [f64; 16]| {
        // One division and one square root.
        let limit = 2.0 * f64::EPSILON;
        assert!(ours.iter().zip(expected).all(|(a, b)| (a - b).abs() <= limit), "{ours:?}");
    };
    let start = [0., 0., 1., half, 0., 0., half, 0.5, 0., 0., 0., 0.2, 1., 0., 0., 0.];
    let rest = [0., 0., 1., half, 0., 0., half, 0.3, 0., 0., 0., 0.1, 1., 0., 0., 0.];
    near(model.reference_positions(), start);
    near(model.spring_positions(), rest);
    let axis = model.joints()[1].axis - vec3(0.6, 0.0, 0.8);
    assert!(axis.norm() <= 2.0 * f64::EPSILON);
    assert_eq!(model.joints()[5].axis, vec3(0.0, 0.0, 1.0));
}

#[test]
fn bodies_are_found_by_name_and_handle() {
    let mut builder = tree();
    let last = builder.add_body(BodyHandle::WORLD, BodySpec::default());
    let model = builder.build::<f32>().unwrap();
    assert_eq!(model.body_named("b"), Some(5));
    assert_eq!(model.body_number(BodyHandle(2)), Some(5));
    assert_eq!(model.body_number(last), Some(7));
    assert_eq!(model.body_number(BodyHandle::WORLD), Some(0));
    assert_eq!(model.body_number(BodyHandle(99)), None);
    // An empty name is no name.
    assert_eq!((model.body_name(7), model.body_named("")), ("", None));
    assert_eq!((model.joint_named("bb"), model.joint_named("x")), (Some(6), None));
    assert_eq!((model.body_name(99), model.joint_name(99)), ("", ""));
}

#[test]
fn an_empty_model_is_valid() {
    let model = ModelBuilder::new().build::<f64>().unwrap();
    assert_eq!((model.bodies().len(), model.position_count()), (1, 0));
    let mut batch = BatchState::new(&model, 3).unwrap();
    assert_eq!(batch.blocks_mut().len(), 1);
    let mut state = State::new(&model);
    batch.load(2, &mut state).unwrap();
    batch.store(2, &state).unwrap();
    assert!(batch.copy(2).unwrap().positions().is_empty());
}

/// Builds one body with this change, and returns the error.
fn error(change: impl FnOnce(&mut BodySpec)) -> String {
    let mut spec = body("arm", Vec3::ZERO, vec![joint("elbow", JointKind::Hinge)]);
    change(&mut spec);
    let mut builder = ModelBuilder::new();
    builder.add_body(BodyHandle::WORLD, spec);
    builder.build::<f32>().unwrap_err().to_string()
}

#[test]
fn bad_bodies_are_named() {
    let nan = f64::NAN;
    // Finite in 64 bit, but not in 32.
    let large = 1e300;
    for (problem, text) in [
        (error(|b| b.position.y = nan), "position must be finite"),
        (error(|b| b.position.y = large), "position must be finite"),
        (error(|b| b.attitude = Quat::new(0.0, 0.0, 0.0, 0.0)), "attitude must be"),
        (error(|b| b.mass.mass = -1.0), "must not be negative"),
        (error(|b| b.mass.mass = large), "must be finite"),
        (error(|b| b.mass.principal.z = 3.0), "at most the sum"),
        (error(|b| b.mass.attitude = Quat::new(0.0, 0.0, 0.0, 0.0)), "principal axes"),
        (error(|b| b.mass = MassProperties::default()), "needs mass"),
        (error(|b| b.mass.principal = Vec3::ZERO), "needs mass"),
        (error(|b| b.ellipsoids = vec![EllipsoidSpec::default()]), "semi-axes"),
        (error(|b| b.name = "world".into()), "same name"),
    ] {
        assert!(problem.contains(text), "{problem}");
        assert!(problem.contains("arm") || problem.contains("world"), "{problem}");
    }
}

#[test]
fn bad_joints_are_named() {
    let free = || joint("elbow", JointKind::Free);
    let ball = || joint("elbow", JointKind::Ball);
    let hinge = || joint("", JointKind::Hinge);
    for (problem, text) in [
        (error(|b| b.joints[0].axis = Vec3::ZERO), "axis"),
        (error(|b| b.joints[0].axis.x = f64::INFINITY), "axis"),
        (error(|b| b.joints[0].anchor.x = f64::NAN), "anchor"),
        (error(|b| b.joints[0].stiffness = f64::NAN), "stiffness"),
        (error(|b| b.joints[0].damping = -1.0), "damping"),
        (error(|b| b.joints[0].armature = -1.0), "armature"),
        (error(|b| b.joints = vec![hinge(), free()]), "more than 6"),
        (error(|b| b.joints = vec![joint("", JointKind::Ball), ball()]), "follow a ball"),
        (error(|b| b.joints.push(joint("elbow", JointKind::Slide))), "same name"),
    ] {
        assert!(problem.contains("'elbow' of body 1") && problem.contains(text), "{problem}");
    }

    let mut builder = ModelBuilder::new();
    let base = builder.add_body(BodyHandle::WORLD, body("base", Vec3::ZERO, vec![]));
    builder.add_body(base, body("top", Vec3::ZERO, vec![joint("loose", JointKind::Free)]));
    let error = builder.build::<f64>().unwrap_err();
    assert_eq!(error.element(), Element::Joint { body: 2, joint: 0 });
    assert!(error.to_string().contains("'loose'") && error.problem().contains("world"), "{error}");
}

#[test]
fn all_problems_are_listed() {
    let mut builder = ModelBuilder::new();
    builder.options.timestep = 0.0;
    let mut first = body("a", Vec3::ZERO, vec![joint("j", JointKind::Hinge); 2]);
    first.position.x = f64::NAN;
    let first = builder.add_body(BodyHandle::WORLD, first);
    let hinge = vec![joint("k", JointKind::Hinge)];
    let massless = BodySpec { name: "b".into(), joints: hinge, ..Default::default() };
    builder.add_body(first, massless);
    builder.add_body(first, BodySpec { name: "a".into(), ..Default::default() });
    let elements: Vec<_> = builder.problems::<f64>().iter().map(BuildError::element).collect();
    let second_joint = Element::Joint { body: 1, joint: 1 };
    let bodies = [Element::Body(1), second_joint, Element::Body(3), Element::Body(2)];
    assert_eq!(elements, [&[Element::Options], &bodies[..]].concat());
}

/// The first joint of `b` in [`tree`] is a slide, the second one a ball.
#[test]
fn actuators_are_compiled_with_the_joints_they_act_on() {
    let mut builder = tree();
    let number = builder.actuators().len();
    let handle = builder.bodies().find(|(_, body)| body.name == "b").unwrap().0;
    let target = TargetSpec::Joint { body: handle, joint: 0, in_parent: true };
    builder.add_actuator(ActuatorSpec {
        target,
        gear: [3.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        damping: 0.5,
        armature: 0.1,
        ..Default::default()
    });
    let model = builder.build::<f64>().unwrap();
    assert_eq!((model.actuators().len(), model.activation_count()), (4, 2));
    let activations: Vec<_> = model.actuators().iter().map(|a| a.activation).collect();
    assert_eq!(activations, [None, Some(0), Some(1), None]);
    assert_eq!((model.actuator_name(1), model.actuator_named("hold")), ("turn", Some(2)));
    assert_eq!((model.actuator_name(number), model.actuator_named("")), ("", None));
    // Reflected through the gear, both count with its square.
    let joint = &model.joints()[model.joint_named("sb").unwrap()];
    assert!((joint.damping - 4.5).abs() < 1e-15 && (joint.armature - 0.9).abs() < 1e-15);
    // The state has a place for each.
    let state = State::new(&model);
    assert_eq!((state.controls.len(), state.activations.len()), (4, 2));
}

#[test]
fn bad_actuators_are_named() {
    type Change = Box<dyn Fn(&mut ActuatorSpec)>;
    let range = |lower, upper| Some(Range { lower, upper });
    let mount = MountSpec { body: BodyHandle(1), position: Vec3::ZERO, attitude: Quat::IDENTITY };
    let changes: [(&str, Change); 10] = [
        ("same name", Box::new(|a| a.name = "push".into())),
        (
            "no such joint",
            Box::new(|a| {
                a.target = TargetSpec::Joint { body: BodyHandle(1), joint: 7, in_parent: false };
            }),
        ),
        (
            "no such body",
            Box::new(move |a| {
                let site = MountSpec { body: BodyHandle(99), ..mount };
                a.target = TargetSpec::Site { site, reference: None };
            }),
        ),
        (
            "attitude not zero",
            Box::new(move |a| {
                let reference = MountSpec { attitude: Quat::new(0.0, 0.0, 0.0, 0.0), ..mount };
                a.target = TargetSpec::Site { site: mount, reference: Some(reference) };
            }),
        ),
        ("damping or armature", Box::new(|a| a.damping = 1.0)),
        ("must be finite", Box::new(|a| a.gear[5] = f64::NAN)),
        ("must be finite", Box::new(|a| a.gain[0] = f64::INFINITY)),
        ("time constant", Box::new(|a| a.dynamics = Dynamics::Filter(-1.0))),
        ("smaller to a larger", Box::new(move |a| a.control_range = range(1.0, 0.0))),
        ("smaller to a larger", Box::new(move |a| a.force_range = range(f64::NAN, 0.0))),
    ];
    for (text, change) in changes {
        let mut builder = tree();
        let mut spec = ActuatorSpec::default();
        change(&mut spec);
        let number = builder.add_actuator(spec);
        let error = builder.build::<f64>().unwrap_err();
        assert_eq!(error.element(), Element::Actuator(number), "{error}");
        assert!(error.to_string().contains(text), "{error}");
    }
}

#[test]
fn bad_options_and_parents_are_reported() {
    for change in [
        |o: &mut Options<f64>| o.timestep = 0.0,
        // Above zero in 64 bit, but not in 32.
        |o: &mut Options<f64>| o.timestep = 1e-60,
        |o: &mut Options<f64>| o.gravity.x = f64::NAN,
        |o: &mut Options<f64>| o.density = -1.0,
        |o: &mut Options<f64>| o.viscosity = f64::INFINITY,
    ] {
        let mut builder = ModelBuilder::new();
        change(&mut builder.options);
        assert_eq!(builder.build::<f32>().unwrap_err().element(), Element::Options);
    }

    // A handle from a larger builder.
    let mut builder = ModelBuilder::new();
    builder.add_body(BodyHandle(1), body("lost", Vec3::ZERO, vec![]));
    assert!(builder.build::<f64>().unwrap_err().to_string().contains("'lost': its parent"));
}

/// MuJoCo accepts a moving body without mass if one with mass is fixed to it.
#[test]
fn a_fixed_child_can_bring_the_mass() {
    let mut builder = ModelBuilder::new();
    let hinge = vec![joint("", JointKind::Hinge)];
    let empty = BodySpec { joints: hinge.clone(), ..Default::default() };
    let moving = builder.add_body(BodyHandle::WORLD, empty.clone());
    let fixed = builder.add_body(moving, BodySpec::default());
    builder.add_body(fixed, body("load", Vec3::ZERO, vec![]));
    assert!(builder.build::<f64>().is_ok());

    // With a joint between them it does not count.
    let mut builder = ModelBuilder::new();
    let moving = builder.add_body(BodyHandle::WORLD, empty);
    builder.add_body(moving, body("load", Vec3::ZERO, hinge));
    let error = builder.build::<f64>().unwrap_err();
    assert_eq!(error.element(), Element::Body(1));
}

#[test]
fn mass_from_a_tensor() {
    let tensor = SymMat3 { xx: 2.0, yy: 1.5, zz: 1.0, xy: 0.3, xz: -0.2, yz: 0.1 };
    let mass = MassProperties::from_tensor(3.0, vec3(0.1, 0.2, 0.3), tensor);
    mass.check().unwrap();
    let error = mass.tensor() - tensor;
    let largest = [error.xx, error.yy, error.zz, error.xy, error.xz, error.yz]
        .into_iter()
        .fold(0.0, |a: f64, b| a.max(b.abs()));
    // About 80 operations on numbers up to 2.
    assert!(largest <= 80.0 * f64::EPSILON, "{largest:e}");
}

/// Rounding must not make the zero moment of a thin rod negative, whatever its
/// direction.
fn thin_rods<T: Real>() {
    let mut numbers = Numbers::new(3);
    for _ in 0..200 {
        let along = numbers.vec3::<T>();
        let along = along * (T::ONE / along.norm());
        let tensor = SymMat3::diagonal(Vec3::splat(T::ONE)) - SymMat3::outer(along);
        for size in [1e-9, 0.1, 1e3] {
            let tensor = tensor * T::from_f64(size);
            let rod = MassProperties::from_tensor(T::ONE, Vec3::ZERO, tensor);
            assert_eq!(rod.check(), Ok(()), "{rod:?}");
        }
    }
    // What is not rounding is still an error.
    let wrong = SymMat3::diagonal(Vec3::new(T::ONE, T::ONE, T::from_f64(-1e-4)));
    let wrong = MassProperties::from_tensor(T::ONE, Vec3::ZERO, wrong);
    assert_eq!(wrong.check(), Err(MassError::Negative));
}

#[test]
fn thin_rods_in_any_direction_are_valid() {
    thin_rods::<f32>();
    thin_rods::<f64>();
}

/// Numbers without a pattern.
struct Numbers(Random);

impl Numbers {
    fn new(seed: u64) -> Self {
        Self(Random::new(seed, 0, 0, 0))
    }

    /// From -1/2 to 1/2.
    fn next<T: Real>(&mut self) -> T {
        self.0.uniform::<T>() - T::HALF
    }

    fn vec3<T: Real>(&mut self) -> Vec3<T> {
        Vec3::new(self.next(), self.next(), self.next())
    }

    fn state<T: Real>(&mut self, model: &Model<T>) -> State<T> {
        let mut state = State::new(model);
        state.time = self.next();
        state.time_carry = self.next();
        state.steps = u64::from(self.0.bits()) << 20;
        let State { positions, velocities, activations, controls, joint_forces, .. } = &mut state;
        let joints = positions.iter_mut().chain(velocities).chain(joint_forces);
        for value in joints.chain(activations).chain(controls) {
            *value = self.next();
        }
        for force in &mut state.body_forces {
            *force = SpatialForce::new(self.vec3(), self.vec3());
        }
        for mass in &mut state.masses {
            let v = self.vec3::<T>();
            *mass = MassProperties {
                mass: self.next::<T>().abs(),
                center: self.vec3(),
                // From 1 to 2, so that none is above the sum of the others.
                principal: self.vec3() + Vec3::splat(T::from_f64(1.5)),
                attitude: Quat::new(self.next(), v.x, v.y, v.z).normalized(),
            };
        }
        for rotor in &mut state.rotors {
            let Vec3 { x, y, z } = self.vec3();
            *rotor = RotorState { speed: x, effectiveness: y, steps_outside: z };
        }
        let State { sensor_values, sensor_memory, sensor_faults, .. } = &mut state;
        for value in sensor_values.iter_mut().chain(sensor_memory) {
            *value = self.next();
        }
        for fault in sensor_faults {
            *fault = SensorFault::Biased(self.vec3());
        }
        // Any numbers above zero.
        let size = state.variation.numbers().count();
        let factors: Vec<T> = (0..size).map(|_| self.next::<T>() + T::ONE).collect();
        let counts = [state.rotors.len(), state.batteries.len(), state.sensor_faults.len()];
        state.variation.read(factors.into_iter(), size, counts);
        for battery in &mut state.batteries {
            let Vec3 { x, y, z } = self.vec3();
            *battery =
                BatteryState { charge_used: x, charge_carry: y, voltage: z, current: self.next() };
        }
        state
    }
}

fn copies_equal_single_states<T: Real>() {
    let model = model::<T>();
    let mut numbers = Numbers::new(1);
    let states: Vec<_> = (0..1000).map(|_| numbers.state(&model)).collect();
    // 7 leaves the last block part empty.
    for width in [1, 7, BatchState::<T>::DEFAULT_WIDTH, 1000] {
        let mut batch = BatchState::with_width(&model, 1000, width).unwrap();
        assert_eq!((batch.copies(), batch.width()), (1000, width));
        let mut read = State::new(&model);
        batch.load(999, &mut read).unwrap();
        let key = |copy| RandomKey { seed: 0, copy };
        assert_eq!(read, State { key: key(999), ..State::new(&model) });

        // Backwards, so that a copy that writes into another is noticed.
        for (copy, state) in states.iter().enumerate().rev() {
            batch.store(copy, state).unwrap();
        }
        for (copy, state) in states.iter().enumerate() {
            batch.load(copy, &mut read).unwrap();
            let key = key(u32::try_from(copy).unwrap());
            assert_eq!(read, State { key, ..state.clone() });
            // That of another model takes the sizes of this one.
            let mut other = State::new(&ModelBuilder::new().build().unwrap());
            batch.load(copy, &mut other).unwrap();
            assert_eq!(other, read);

            let view = batch.copy(copy).unwrap();
            assert_eq!((view.time(), view.steps()), (state.time, state.steps));
            assert!(view.positions().iter().eq(state.positions.iter().copied()));
            assert!(view.velocities().iter().eq(state.velocities.iter().copied()));
            assert!(view.activations().iter().eq(state.activations.iter().copied()));
            assert!(view.controls().iter().eq(state.controls.iter().copied()));
            assert!(view.joint_forces().iter().eq(state.joint_forces.iter().copied()));
            for body in 0..model.bodies().len() {
                assert_eq!(view.body_force(body), Some(state.body_forces[body]));
                assert_eq!(view.mass(body), Some(state.masses[body]));
            }
            assert!((0..2).all(|rotor| view.rotor(rotor) == Some(state.rotors[rotor])));
            assert_eq!(view.battery(0), Some(state.batteries[0]));
            assert!(view.sensor_values().iter().eq(state.sensor_values.iter().copied()));
            assert!(
                (0..2).all(|sensor| view.sensor_fault(sensor) == Some(state.sensor_faults[sensor]))
            );

            // The documented formula, which a shader uses.
            for (e, value) in state.positions.iter().enumerate() {
                let size = batch.size(Quantity::Positions);
                let index = (copy / width * size + e) * width + copy % width;
                assert_eq!(batch.array(Quantity::Positions)[index], *value);
            }
        }
    }
}

#[test]
fn a_thousand_copies_equal_a_thousand_single_states() {
    copies_equal_single_states::<f32>();
    copies_equal_single_states::<f64>();
}

fn as_f64(number: usize) -> f64 {
    f64::from(u32::try_from(number).unwrap())
}

#[test]
fn threads_change_different_blocks() {
    let model = model::<f64>();
    let mut batch = BatchState::new(&model, 1001).unwrap();
    let mut blocks: Vec<_> = batch.blocks_mut().collect();
    assert_eq!(blocks.len(), 126);
    assert_eq!(blocks.iter().map(BlockMut::copies).sum::<usize>(), 1001);
    std::thread::scope(|scope| {
        for part in blocks.chunks_mut(40) {
            scope.spawn(|| {
                for block in part {
                    for lane in 0..block.copies() {
                        let number = block.first_copy() + lane;
                        let mut copy = block.copy_mut(lane).unwrap();
                        *copy.velocities_mut().get_mut(13).unwrap() = as_f64(number);
                    }
                    assert!(block.copy_mut(block.copies()).is_none());
                }
            });
        }
    });
    for copy in 0..1001 {
        assert_eq!(batch.copy(copy).unwrap().velocities().get(13), Some(as_f64(copy)));
    }
    assert!(batch.copy(1001).is_none());
}

#[test]
fn a_quantity_of_all_copies_becomes_a_table() {
    let model = model::<f64>();
    // The last block is not full.
    let mut batch = BatchState::new(&model, 21).unwrap();
    let size = batch.size(Quantity::SensorValues);
    assert!(size > 1);
    let mut state = State::new(&model);
    for copy in 0..21 {
        state.sensor_values = (0..size).map(|index| as_f64(100 * copy + index)).collect();
        batch.store(copy, &state).unwrap();
    }
    let mut table = vec![-1.0; 21 * size];
    batch.write_table(Quantity::SensorValues, &mut table).unwrap();
    for (copy, row) in table.chunks_exact(size).enumerate() {
        let expected: Vec<_> = (0..size).map(|index| as_f64(100 * copy + index)).collect();
        assert_eq!(row, expected);
    }
    let error = batch.write_table(Quantity::SensorValues, &mut table[1..]).unwrap_err();
    let (expected, found) = (21 * size, 21 * size - 1);
    assert_eq!(error, StateError::WrongSize { quantity: Quantity::SensorValues, expected, found });
    // A model without sensors has an empty table.
    let empty = BatchState::<f64>::new(&ModelBuilder::new().build().unwrap(), 3).unwrap();
    empty.write_table(Quantity::SensorValues, &mut []).unwrap();
}

#[test]
fn blocks_can_be_split() {
    let model = model::<f64>();
    let mut batch = BatchState::new(&model, 21).unwrap();
    batch.set_seed(9);
    for blocks in [0, 1, 2, 3, 4] {
        let (first, rest) = batch.blocks_mut().split_at(blocks);
        let copies = (8 * blocks).min(21);
        assert_eq!((first.copies(), rest.copies()), (copies, 21 - copies));
        assert_eq!((first.len(), rest.len()), (blocks.min(3), 3 - blocks.min(3)));
        let mut state = State::new(&model);
        let mut next = 0;
        for mut block in first.chain(rest) {
            assert_eq!(block.first_copy(), next);
            for lane in 0..block.copies() {
                let mut copy = block.copy_mut(lane).unwrap();
                *copy.velocities_mut().get_mut(0).unwrap() += 1.0;
                copy.as_ref().load(&mut state);
                let copy = u32::try_from(next).unwrap();
                assert_eq!(state.key, RandomKey { seed: 9, copy });
                next += 1;
            }
        }
        assert_eq!(next, 21);
    }
    for copy in 0..21 {
        assert_eq!(batch.copy(copy).unwrap().velocities().get(0), Some(5.0));
    }
    assert_eq!(BatchState::<f64>::default().blocks_mut().count(), 0);
}

#[test]
fn single_values_can_be_changed() {
    let model = model::<f64>();
    let mut batch = BatchState::new(&model, 10).unwrap();
    let untouched = batch.clone();
    let mut copy = batch.copy_mut(4).unwrap();
    let force = SpatialForce::new(vec3(1.0, 2.0, 3.0), vec3(4.0, 5.0, 6.0));
    copy.set_body_force(2, force).unwrap();
    let mut mass = model.bodies()[2].mass;
    mass.mass = 5.0;
    mass.attitude = Quat::new(0.0, 2.0, 0.0, 0.0);
    copy.set_mass(2, &mass).unwrap();

    mass.attitude = Quat::new(0.0, 1.0, 0.0, 0.0);
    assert_eq!(copy.as_ref().mass(2), Some(mass));
    assert_eq!(copy.as_ref().body_force(2), Some(force));
    for other in (0..10).filter(|&other| other != 4) {
        let mut states = [State::new(&model), State::new(&model)];
        batch.load(other, &mut states[0]).unwrap();
        untouched.load(other, &mut states[1]).unwrap();
        assert_eq!(states[0], states[1]);
    }

    let mut copy = batch.copy_mut(4).unwrap();
    let missing = StateError::NoSuchBody { body: 7, bodies: 7 };
    assert_eq!(copy.set_body_force(7, force), Err(missing));
    let missing = StateError::NoSuchBody { body: usize::MAX, bodies: 7 };
    assert_eq!(copy.set_mass(usize::MAX, &mass), Err(missing));
    mass.mass = -1.0;
    assert_eq!(copy.set_mass(2, &mass), Err(StateError::Mass(MassError::Negative)));
    assert_eq!(copy.as_ref().mass(2).unwrap().mass, 5.0);
    assert_eq!(copy.as_ref().positions().get(usize::MAX), None);
    assert_eq!(copy.as_ref().mass(usize::MAX), None);
}

/// Both ways to write a mass follow the same rules.
#[test]
fn stored_masses_are_checked() {
    let model = model::<f64>();
    let mut batch = BatchState::new(&model, 3).unwrap();
    let before = batch.clone();
    let good = model.bodies()[2].mass;
    let attitude = |w| Quat::new(w, 0.0, 0.0, 0.0);
    for (mass, error) in [
        (MassProperties { mass: -1.0, ..good }, MassError::Negative),
        (MassProperties { principal: vec3(1.0, 1.0, 5.0), ..good }, MassError::Triangle),
        (MassProperties { center: vec3(f64::NAN, 0.0, 0.0), ..good }, MassError::NotFinite),
        (MassProperties { attitude: attitude(0.0), ..good }, MassError::NoAttitude),
        // Finite, but its length is not.
        (MassProperties { attitude: attitude(1e200), ..good }, MassError::NotFinite),
    ] {
        let mut state = State::new(&model);
        state.time = 5.0;
        state.masses[2] = mass;
        assert_eq!(batch.store(1, &state), Err(StateError::Mass(error)));
        assert_eq!(batch.copy_mut(1).unwrap().set_mass(2, &mass), Err(StateError::Mass(error)));
        assert_eq!(batch, before);
    }

    let mut state = State::new(&model);
    state.masses[2].attitude = Quat::new(0.0, 0.0, 2.0, 0.0);
    batch.store(1, &state).unwrap();
    let stored = batch.copy(1).unwrap().mass(2).unwrap();
    assert_eq!(stored, MassProperties { attitude: Quat::new(0.0, 0.0, 1.0, 0.0), ..good });
}

#[test]
fn wrong_copies_and_states_are_refused() {
    let model = model::<f64>();
    let mut batch = BatchState::new(&model, 10).unwrap();
    let mut state = State::new(&model);
    let missing = Err(StateError::NoSuchCopy { copy: 10, copies: 10 });
    assert_eq!(batch.load(10, &mut state), missing);
    // Copies 10 to 15 have memory, but do not exist.
    assert_eq!(batch.store(10, &state), missing);

    let before = batch.clone();
    state.time = 5.0;
    state.velocities.pop();
    let error = batch.store(0, &state).unwrap_err();
    let quantity = Quantity::Velocities;
    assert_eq!(error, StateError::WrongSize { quantity, expected: 14, found: 13 });
    assert_eq!(batch, before);

    let copies = usize::MAX;
    assert_eq!(BatchState::new(&model, copies), Err(StateError::TooManyCopies { copies }));
    let none = BatchState::new(&model, 0).unwrap();
    assert!(none.copy(0).is_none());
}

/// All quantities fit into one buffer for a GPU, and come back.
#[test]
fn quantities_can_be_packed_into_one_buffer() {
    let model = model::<f32>();
    let mut numbers = Numbers::new(2);
    let mut batch = BatchState::with_width(&model, 100, 100).unwrap();
    for copy in 0..100 {
        batch.store(copy, &numbers.state(&model)).unwrap();
    }
    let buffer: Vec<f32> = Quantity::ALL.iter().flat_map(|&q| batch.array(q)).copied().collect();
    let numbers = Quantity::ALL.iter().map(|&q| batch.size(q)).sum::<usize>();
    assert_eq!(buffer.len(), numbers * 100);

    let mut back = BatchState::with_width(&model, 100, 100).unwrap();
    back.steps_mut().copy_from_slice(batch.steps());
    let mut rest = &buffer[..];
    for quantity in Quantity::ALL {
        let array = back.array_mut(quantity);
        let (part, others) = rest.split_at(array.len());
        array.copy_from_slice(part);
        rest = others;
    }
    assert_eq!(back, batch);
}

/// The order of `Quantity::ALL` is that of the numbers `quantity as usize`.
#[test]
fn quantities_are_listed_once_and_in_order() {
    assert!(Quantity::ALL.iter().enumerate().all(|(index, &q)| q as usize == index));
    assert_eq!(HashSet::from(Quantity::ALL).len(), Quantity::COUNT);
}

/// Three hours at 2 ms. A plain sum in 32 bit is off by many seconds.
#[test]
fn time_stays_accurate_in_32_bit() {
    let model = ModelBuilder::new().build::<f32>().unwrap();
    let step = model.options().timestep;
    let mut state = State::new(&model);
    let mut plain = 0.0_f32;
    let steps = 5_400_000_u32;
    for _ in 0..steps {
        state.advance(step);
        plain += step;
    }
    let exact = f64::from(steps) * f64::from(step);
    let error = |time: f32| (f64::from(time) - exact).abs();
    // The spacing of 32-bit numbers near 10,800 is 2^-10 s.
    assert!(error(state.time) <= f64::from(f32::EPSILON) * 8192.0, "{}", error(state.time));
    assert!(error(plain) > 1.0, "{}", error(plain));
    assert_eq!(state.steps, u64::from(steps));

    state.set_time(1.0);
    assert_eq!((state.time, state.steps), (1.0, u64::from(steps)));
    assert!(state.is_finite());
    state.time = f32::NAN;
    assert!(!state.is_finite());
}

/// A free body with its origin at (1, 2, 3), turned and with an offset centre
/// of mass.
fn turned_body() -> (Model<f64>, State<f64>, [BodyMotion<f64>; 2]) {
    let mut spec = body("", Vec3::ZERO, vec![joint("", JointKind::Free)]);
    spec.mass.center = vec3(0.1, -0.2, 0.3);
    let mut builder = ModelBuilder::new();
    builder.add_body(BodyHandle::WORLD, spec);
    let model = builder.build().unwrap();
    let state = State::new(&model);
    let attitude = Quat::new(0.9, 0.1, -0.3, 0.2).normalized();
    let pose = Frame::new(attitude, vec3(1.0, 2.0, 3.0));
    (model, state, [BodyMotion::default(), BodyMotion { pose, ..Default::default() }])
}

/// `expected` is torque, force.
#[track_caller]
fn close(ours: SpatialForce<f64>, expected: [f64; 6]) {
    let ours = [ours.angular.to_array(), ours.linear.to_array()].concat();
    for (ours, expected) in ours.into_iter().zip(expected) {
        // About 40 operations on numbers up to 2.
        assert!((ours - expected).abs() <= 40.0 * f64::EPSILON, "{ours} instead of {expected}");
    }
}

/// The expected torque is what MuJoCo 4.2.0 gives (`mj_applyFT`) for a free
/// joint, whose last three forces are the torque about the body origin in body
/// axes. It gives the force in world axes.
#[test]
fn forces_at_points_agree_with_mujoco() {
    let (model, mut state, bodies) = turned_body();
    let pose = &bodies[1].pose;
    let (force, torque) = (vec3(0.4, -0.5, 0.6), vec3(0.7, 0.1, -0.2));
    let in_world = |load: &BodyLoad<f64>| {
        let SpatialForce { angular, linear } = load.force;
        SpatialForce::new(angular, pose.rotation * linear)
    };

    let expected = [-0.5105263157894737, -0.363157894736842, 0.3605263157894737, 0.4, -0.5, 0.6];
    let point = vec3(1.5, 1.0, 2.0);
    let mut load = BodyLoad::default();
    load.add_world_force(pose, force, point);
    load.add_world_torque(pose, torque);
    close(in_world(&load), expected);
    // The same in body axes.
    let mut load = BodyLoad::default();
    load.add_force(pose.rotation.transpose_mul(force), pose.point_to_child(point));
    load.add_torque(pose.rotation.transpose_mul(torque));
    close(in_world(&load), expected);

    // From the state, at the centre of mass.
    state.body_forces[1] = SpatialForce::new(torque, force);
    state.joint_forces[2] = 7.0;
    let mut forces = Forces::new(&model);
    forces.reset(true);
    forces.add_applied(&StageInput {
        model: &model,
        state: &state,
        bodies: &bodies,
        rotor_accelerations: &[],
    });
    let at_center = [0.5095789473684211, -0.12505263157894747, -0.5167368421052633, 0.4, -0.5, 0.6];
    close(in_world(&forces.bodies()[1]), at_center);
    assert_eq!(forces.joints()[2], JointLoad { force: 7.0, damping: 0.0 });
    assert!(forces.wants_damping());
    forces.reset(false);
    assert_eq!(forces, Forces::new(&model));
}

/// Linear drag in a turned and shifted frame: force and damping must fit
/// together, `force = -damping * velocity`.
#[test]
fn damping_from_a_frame_fits_its_force() {
    let (_, _, [_, mut motion]) = turned_body();
    motion.velocity.linear = vec3(1.0, -2.0, 0.5);
    motion.velocity.angular = vec3(0.3, 0.2, -0.4);
    let frame = Frame::new(Quat::new(0.2, -0.7, 0.4, 0.5).normalized(), vec3(0.2, 0.4, -0.1));
    let drag = Mat3::diagonal(vec3(0.1, 0.2, 0.9));
    let damping = SpatialMatrix { linear_to_force: drag, ..SpatialMatrix::ZERO };
    let velocity = frame.motion_to_child(motion.velocity);
    let mut load = BodyLoad::default();
    load.add_from(&frame, -(damping * velocity), Some(&damping));
    let sum = load.force + load.damping * motion.velocity;
    close(sum, [0.0; 6]);
}

#[test]
fn a_body_that_drifts_with_the_wind_has_no_airspeed() {
    let (_, _, [_, mut motion]) = turned_body();
    let wind = vec3(3.0, -1.0, 0.5);
    motion.velocity.linear = motion.pose.rotation.transpose_mul(wind);
    assert_eq!(motion.air_velocity(vec3(0.1, 0.2, 0.3), wind), Vec3::ZERO);
    // Turning about z moves a point on x along y.
    motion.velocity.angular = vec3(0.0, 0.0, 2.0);
    let velocity = motion.air_velocity(vec3(0.5, 0.0, 0.0), wind);
    assert!((velocity - vec3(0.0, 1.0, 0.0)).norm() < 10.0 * f64::EPSILON);
}

/// Writes its digit behind those of the stages before it.
struct Digit(f64);

impl ForceStage<f64> for Digit {
    fn apply(&self, _: &StageInput<'_, f64>, forces: &mut Forces<f64>) {
        let load = &mut forces.joints_mut()[0];
        load.force = load.force * 10.0 + self.0;
    }
}

#[test]
fn stages_act_in_their_fixed_order() {
    let mut stages = Stages::new();
    assert!(stages.is_empty());
    stages.add(StageKind::Contact, Digit(6.0));
    stages.add(StageKind::Control, Digit(5.0));
    stages.add(StageKind::Air, Digit(1.0));
    stages.add(StageKind::Propulsion, Digit(3.0));
    stages.add(StageKind::Propulsion, Digit(4.0));
    stages.add(StageKind::Aerodynamics, Digit(2.0));
    let (model, state, bodies) = turned_body();
    let mut forces = Forces::new(&model);
    stages.apply(
        &StageInput { model: &model, state: &state, bodies: &bodies, rotor_accelerations: &[] },
        &mut forces,
    );
    assert_eq!(forces.joints()[0].force, 123_456.0);
}

#[test]
fn models_and_stages_can_be_shared_by_threads() {
    fn shared<T: Send + Sync + 'static>() {}
    shared::<Model<f32>>();
    shared::<Stages<f32>>();
    shared::<BatchState<f32>>();
}

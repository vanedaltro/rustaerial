//! Balance of momentum and energy. The expected values are laws of mechanics,
//! not results of another program.

use rustaerial_dynamics::{Workspace, forward, step};
use rustaerial_math::{Quat, SpatialForce, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, Integrator, JointKind, JointSpec, MassProperties, Model, ModelBuilder,
    Stages, State,
};

use crate::trees::{Tree, read};

/// The state after moving for `time` with these velocities and accelerations.
fn moved(
    model: &Model<f64>,
    state: &State<f64>,
    velocities: &[f64],
    accelerations: &[f64],
    time: f64,
) -> State<f64> {
    let mut next = state.clone();
    for (velocity, acceleration) in next.velocities.iter_mut().zip(accelerations) {
        *velocity += acceleration * time;
    }
    for joint in model.joints() {
        let (at, from) = (joint.position, joint.velocity);
        let straight = match joint.kind {
            JointKind::Free => 3,
            JointKind::Ball => 0,
            JointKind::Hinge | JointKind::Slide => 1,
        };
        for index in 0..straight {
            next.positions[at + index] += velocities[from + index] * time;
        }
        if matches!(joint.kind, JointKind::Free | JointKind::Ball) {
            let (at, from) = (at + straight, from + straight);
            let rate = Vec3::new(velocities[from], velocities[from + 1], velocities[from + 2]);
            let turned = attitude(&state.positions, at).integrated(rate, time);
            next.positions[at..at + 4].copy_from_slice(&turned.to_array());
        }
    }
    next
}

fn attitude(positions: &[f64], at: usize) -> Quat<f64> {
    Quat::from_array(positions[at..at + 4].try_into().unwrap()).normalized()
}

/// Momentum about the origin of the world, in world axes.
pub fn momentum(state: &State<f64>, workspace: &Workspace<f64>) -> SpatialForce<f64> {
    let bodies = workspace.bodies().iter().zip(&state.masses);
    bodies.fold(SpatialForce::ZERO, |sum, (body, mass)| {
        // From its definition for each centre of mass, not with spatial inertia.
        let turn = body.pose.rotation;
        let linear = turn * body.velocity.at_point(mass.center) * mass.mass;
        let spin = turn * (mass.tensor() * body.velocity.angular);
        let center = body.pose.point_to_parent(mass.center);
        sum + SpatialForce::new(spin + center.cross(linear), linear)
    })
}

/// Kinetic energy, and that of gravity and springs.
fn energy(model: &Model<f64>, state: &State<f64>, workspace: &Workspace<f64>) -> f64 {
    let mut sum = 0.0;
    for (body, mass) in workspace.bodies().iter().zip(&state.masses) {
        let velocity = body.velocity.at_point(mass.center);
        let rate = body.velocity.angular;
        sum += velocity.dot(velocity) * mass.mass / 2.0;
        sum += rate.dot(mass.tensor() * rate) / 2.0;
        let center = body.pose.point_to_parent(mass.center);
        sum -= model.options().gravity.dot(center) * mass.mass;
    }
    for joint in model.joints() {
        for velocity in &state.velocities[joint.velocity..][..joint.kind.velocities()] {
            sum += joint.armature * velocity * velocity / 2.0;
        }
        let (now, rest) = (&state.positions, model.spring_positions());
        let at = joint.position;
        let distance =
            |from: usize, count| (from..from + count).map(|i| (now[i] - rest[i]).powi(2)).sum();
        let angle = |at| {
            let turn = attitude(rest, at).conjugate() * attitude(now, at);
            // The angle of the shorter way around.
            (2.0 * turn.vector().norm().atan2(turn.w.abs())).powi(2)
        };
        let squared: f64 = match joint.kind {
            JointKind::Free => {
                let straight: f64 = distance(at, 3);
                straight + angle(at + 3)
            }
            JointKind::Ball => angle(at),
            JointKind::Hinge | JointKind::Slide => distance(at, 1),
        };
        sum += joint.stiffness * squared / 2.0;
    }
    sum
}

/// The rate of change of `quantity` while the state follows its accelerations,
/// and the error of that rate.
///
/// Central differences with two Richardson steps (W. H. Press et al., *Numerical
/// Recipes*, section 5.7). The error is the change by the last step, plus the
/// rounding error of the quantity divided by the smallest time.
fn rate(
    model: &Model<f64>,
    state: &State<f64>,
    accelerations: &[f64],
    quantity: impl Fn(&State<f64>, &Workspace<f64>) -> f64,
) -> (f64, f64) {
    let mut workspace = Workspace::new(model);
    let mut at = |time: f64| {
        let state = moved(model, state, &state.velocities, accelerations, time);
        forward(model, &Stages::new(), &state, &mut workspace).unwrap();
        quantity(&state, &workspace)
    };
    // Within this time the fastest body turns by less than 0.02 rad.
    let time = 2e-4;
    let size = at(0.0).abs().max(1.0);
    let mut slope = |time: f64| (at(time) - at(-time)) / (2.0 * time);
    let (a, b, c) = (slope(time), slope(time / 2.0), slope(time / 4.0));
    let (ab, bc) = (b + (b - a) / 3.0, c + (c - b) / 3.0);
    let best = bc + (bc - ab) / 15.0;
    // Positions add up over 20 bodies, with some operations for each.
    (best, (best - bc).abs() + 100.0 * f64::EPSILON * size / (time / 4.0))
}

/// The force and torque about the world origin that `tree` applies from outside.
fn outer_force(tree: &Tree, state: &State<f64>, workspace: &Workspace<f64>) -> SpatialForce<f64> {
    let mut sum = SpatialForce::ZERO;
    for ((body, mass), applied) in
        workspace.bodies().iter().zip(&state.masses).zip(&state.body_forces)
    {
        let center = body.pose.point_to_parent(mass.center);
        let force = applied.linear + tree.options.gravity * mass.mass;
        sum += SpatialForce::at_point(force, center);
        sum += SpatialForce::new(applied.angular, Vec3::ZERO);
    }
    let push = &tree.point_force;
    let pose = &workspace.bodies()[push.body].pose;
    let (force, point) = if push.in_world_axes {
        (push.force, push.point)
    } else {
        (pose.rotation * push.force, pose.point_to_parent(push.point))
    };
    sum + SpatialForce::at_point(force, point)
}

/// All bodies directly in the world become free, so that no joint holds them.
fn freed(mut tree: Tree) -> Tree {
    let old = (std::mem::take(&mut tree.velocities), std::mem::take(&mut tree.joint_forces));
    let old_positions = std::mem::take(&mut tree.positions);
    let (mut position, mut velocity) = (0, 0);
    for (parent, body) in &mut tree.bodies {
        let counts = |body: &BodySpec| {
            let kinds = body.joints.iter().map(|joint| joint.kind);
            kinds.fold((0, 0), |(p, v), kind| (p + kind.positions(), v + kind.velocities()))
        };
        let (positions, velocities) = counts(body);
        if *parent == 0 {
            // A state that the tree has somewhere serves for the new joint.
            let index = position % 5;
            let number = |i: usize| f64::from(u32::try_from((index + 3 * i) % 7).unwrap()) - 3.2;
            tree.positions.extend((0..7).map(number));
            tree.velocities.extend((1..7).map(number));
            // A force along a free joint would come from outside.
            tree.joint_forces.extend([0.0; 6]);
            body.joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
        } else {
            tree.positions.extend(&old_positions[position..][..positions]);
            tree.velocities.extend(&old.0[velocity..][..velocities]);
            tree.joint_forces.extend(&old.1[velocity..][..velocities]);
        }
        position += positions;
        velocity += velocities;
    }
    tree
}

/// Whatever springs, damping, armature and forces act between the bodies of a
/// free tree, only forces from outside change its momentum.
#[test]
fn momentum_of_free_trees_changes_by_outer_forces_only() {
    let mut largest: f64 = 0.0;
    for (number, tree) in read().into_iter().enumerate() {
        let tree = freed(tree);
        let model = tree.model();
        let state = tree.state(&model);
        let mut workspace = Workspace::new(&model);
        forward(&model, &tree.stages(), &state, &mut workspace).unwrap();
        let expected = outer_force(&tree, &state, &workspace);
        let accelerations = workspace.accelerations();
        for element in 0..6 {
            let pick = |f: SpatialForce<f64>| {
                let values = [f.angular.to_array(), f.linear.to_array()];
                values[element / 3][element % 3]
            };
            let (rate, error) =
                rate(&model, &state, accelerations, |state, ws| pick(momentum(state, ws)));
            // Momentum is a sum of parts that can be larger than itself.
            let parts: f64 = (workspace.bodies().iter().zip(&state.masses))
                .map(|(body, mass)| body.velocity.at_point(mass.center).norm() * mass.mass)
                .sum();
            let tolerance = error + 100.0 * f64::EPSILON * parts / 5e-5;
            let miss = (rate - pick(expected)).abs();
            assert!(miss <= tolerance, "tree {number}, {element}: {miss:e} > {tolerance:e}");
            largest = largest.max(tolerance / expected.linear.norm());
        }
    }
    println!("largest tolerance: {largest:.1e} of the force");
}

/// The energy of a tree changes by the power of applied forces, minus what the
/// dampers take. Without both it stays the same.
#[test]
fn energy_changes_by_the_power_of_forces_and_dampers() {
    for (number, mut tree) in read().into_iter().enumerate() {
        for is_closed in [false, true] {
            if is_closed {
                for joint in tree.bodies.iter_mut().flat_map(|(_, body)| &mut body.joints) {
                    joint.damping = 0.0;
                }
                tree.joint_forces.fill(0.0);
                tree.body_forces.clear();
                tree.point_force.force = Vec3::ZERO;
            }
            let model = tree.model();
            let state = tree.state(&model);
            let mut workspace = Workspace::new(&model);
            forward(&model, &tree.stages(), &state, &mut workspace).unwrap();

            let mut power = 0.0;
            for joint in model.joints() {
                for at in joint.velocity..joint.velocity + joint.kind.velocities() {
                    let velocity = state.velocities[at];
                    power += (state.joint_forces[at] - joint.damping * velocity) * velocity;
                }
            }
            for ((body, mass), applied) in
                workspace.bodies().iter().zip(&state.masses).zip(&state.body_forces)
            {
                let turn = body.pose.rotation;
                power += applied.linear.dot(turn * body.velocity.at_point(mass.center));
                power += applied.angular.dot(turn * body.velocity.angular);
            }
            let push = &tree.point_force;
            let body = &workspace.bodies()[push.body];
            power += if push.in_world_axes {
                let point = body.pose.point_to_child(push.point);
                push.force.dot(body.pose.rotation * body.velocity.at_point(point))
            } else {
                push.force.dot(body.velocity.at_point(push.point))
            };
            assert!(!is_closed || power == 0.0);

            let accelerations = workspace.accelerations();
            let (rate, error) =
                rate(&model, &state, accelerations, |state, ws| energy(&model, state, ws));
            let miss = (rate - power).abs();
            assert!(miss <= error, "tree {number}, closed {is_closed}: {miss:e} > {error:e}");
        }
    }
}

/// A drone without gravity, with an arm of three joints of different kinds.
pub fn drone_with_arm(damping: f64) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.options.gravity = Vec3::ZERO;
    let mut parent = BodyHandle::WORLD;
    let kinds = [JointKind::Free, JointKind::Hinge, JointKind::Ball, JointKind::Slide];
    for (kind, mass) in kinds.into_iter().zip([1.5, 0.4, 0.3, 0.2]) {
        let joint = JointSpec {
            kind,
            axis: Vec3::new(0.2, 1.0, 0.1),
            stiffness: if kind == JointKind::Free { 0.0 } else { 0.5 },
            armature: if kind == JointKind::Free { 0.0 } else { 0.001 },
            damping: if kind == JointKind::Free { 0.0 } else { damping },
            ..JointSpec::default()
        };
        parent = builder.add_body(
            parent,
            BodySpec {
                position: Vec3::new(0.05, 0.0, -0.2),
                mass: MassProperties {
                    mass,
                    center: Vec3::new(0.02, 0.01, -0.1),
                    principal: Vec3::new(0.004, 0.005, 0.003) * mass,
                    ..MassProperties::default()
                },
                joints: vec![joint],
                ..BodySpec::default()
            },
        );
    }
    builder
}

/// Lets everything move.
pub fn set_velocities(state: &mut State<f64>) {
    for (index, velocity) in state.velocities.iter_mut().enumerate() {
        *velocity = [0.4, -0.3, 0.5][index % 3];
    }
}

/// How much energy and momentum change in 1 s, by classical Runge-Kutta steps.
fn drift(steps: u32) -> [f64; 3] {
    let mut builder = drone_with_arm(0.0);
    builder.options.integrator = Integrator::RungeKutta4;
    builder.options.timestep = 1.0 / f64::from(steps);
    let model = builder.build().unwrap();
    let stages = Stages::new();
    let mut state = State::new(&model);
    set_velocities(&mut state);
    let mut workspace = Workspace::new(&model);
    forward(&model, &stages, &state, &mut workspace).unwrap();
    let start = (energy(&model, &state, &workspace), momentum(&state, &workspace));
    for _ in 0..steps {
        step(&model, &stages, &mut state, &mut workspace).unwrap();
    }
    forward(&model, &stages, &state, &mut workspace).unwrap();
    let change = momentum(&state, &workspace) - start.1;
    let energy = (energy(&model, &state, &workspace) - start.0).abs() / start.0;
    [energy, change.angular.norm(), change.linear.norm()]
}

/// The drift is the error of the integrator alone, so it vanishes with its order
/// when the steps get shorter, down to rounding.
#[test]
fn a_free_undamped_tree_keeps_energy_and_momentum() {
    let (coarse, fine) = (drift(100), drift(200));
    println!("drift with 100 steps {coarse:?}, with 200 steps {fine:?}");
    // 200 steps of some hundred operations each, whose errors mostly cancel.
    let rounding = 1e-13;
    for (coarse, fine) in coarse.into_iter().zip(fine) {
        // Fourth order divides the error by 16; 12 leaves room for higher terms.
        assert!(fine <= coarse / 12.0 + rounding, "{coarse:e} became {fine:e}");
        assert!(fine < 1e-6);
    }
}

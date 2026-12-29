//! Comparison with MuJoCo on random trees with all kinds of joints.

use std::f64::consts::PI;

use rustaerial_dynamics::{Workspace, forward, step_accelerations};
use rustaerial_math::{Mat3, Real, SpatialMatrix, Vec3};
use rustaerial_model::{ForceStage, Forces, Integrator, StageInput, StageKind, State};

use crate::trees::{Tree, cast, read};

/// The viscous part of MuJoCo's inertia-box fluid model, from the formulas in
/// "Fluid forces" of its documentation. It is linear in the velocity, so its
/// damping is easy to write down.
struct Viscosity(f64);

impl<T: Real> ForceStage<T> for Viscosity {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let wants_damping = forces.wants_damping();
        let n = T::from_f64;
        for (number, load) in forces.bodies_mut().iter_mut().enumerate() {
            let mass = &input.state.masses[number];
            if mass.mass == T::ZERO {
                continue;
            }
            let Vec3 { x, y, z } = mass.principal;
            let side = |one: T, two: T, own: T| ((one + two - own) * n(6.0) / mass.mass).sqrt();
            let diameter = (side(y, z, x) + side(x, z, y) + side(x, y, z)) / n(3.0);
            let drag = n(3.0 * PI * self.0) * diameter;
            let torque = n(PI * self.0) * diameter * diameter * diameter;
            let velocity = input.bodies[number].velocity;
            load.add_force(-(velocity.at_point(mass.center) * drag), mass.center);
            load.add_torque(-(velocity.angular * torque));
            if wants_damping {
                let arm = Mat3::skew(mass.center);
                let diagonal = |value: T| Mat3::IDENTITY * value;
                load.damping += SpatialMatrix {
                    angular_to_torque: diagonal(torque) + arm * arm.transpose() * drag,
                    linear_to_torque: arm * drag,
                    angular_to_force: arm.transpose() * drag,
                    linear_to_force: diagonal(drag),
                };
            }
        }
    }
}

/// Collects the largest error, as a share of the tolerance.
#[derive(Default)]
struct Worst {
    share: f64,
    place: String,
}

impl Worst {
    fn add(&mut self, error: f64, tolerance: f64, place: impl Fn() -> String) {
        let share = error / tolerance;
        // NaN is the worst, and nothing replaces it.
        if share.is_nan() || share > self.share {
            *self = Self { share, place: place() };
        }
    }

    fn check(&self, what: &str) {
        println!("{what}: {:.1e} of the tolerance, {}", self.share, self.place);
        assert!(self.share <= 1.0, "{what}: {} times the tolerance, {}", self.share, self.place);
    }
}

/// Half a unit in the last of the 15 digits of the file, for a value that starts
/// with 1.
const FILE_ROUNDING: f64 = 5e-15;

/// The tolerance for an acceleration: `n u s`, the error bound for solving
/// `M a = f` with `n` unknowns by elimination, with the relative error `u` of one
/// operation. The sensitivity `s` is computed for every tree from MuJoCo's own
/// mass matrix and forces: `sensitivity` in `data/trees.py` has the formula and
/// its source. A single body still has the 3 equations of a rotation and the 3
/// of a translation, hence at least 6 unknowns.
fn tolerance<T: Real>(sensitivity: &[f64], at: usize) -> f64 {
    let unknowns = f64::from(u32::try_from(sensitivity.len().max(6)).unwrap());
    unknowns * T::EPSILON.to_f64() * sensitivity[at]
}

fn motions_agree<T: Real>(digits: f64) {
    let mut worst = Worst::default();
    for (number, tree) in read().iter().enumerate() {
        let model = tree.model::<T>();
        let mut workspace = Workspace::new(&model);
        forward(&model, &tree.stages(), &tree.state(&model), &mut workspace).unwrap();
        assert_eq!(workspace.bodies().len(), tree.motions.len() + 1);
        // Lengths and speeds add up along the tree.
        let largest = tree.motions.iter().flatten().fold(1.0, |most: f64, v| most.max(v.abs()));
        for (index, (body, expected)) in
            workspace.bodies()[1..].iter().zip(&tree.motions).enumerate()
        {
            let ours = [body.pose.position, body.velocity.angular, body.velocity.linear];
            let ours = ours.into_iter().flat_map(Vec3::to_array);
            for (element, (ours, expected)) in ours.zip(expected).enumerate() {
                worst.add((ours.to_f64() - expected).abs(), digits * largest, || {
                    format!("tree {number}, body {}, element {element}", index + 1)
                });
            }
        }
    }
    worst.check("motions");
}

#[test]
fn motions_agree_with_mujoco() {
    // The file has 10 digits.
    motions_agree::<f64>(1e-9);
    // About 10 roundings for each of up to 20 bodies in a row.
    motions_agree::<f32>(200.0 * f64::from(f32::EPSILON));
}

fn accelerations_agree<T: Real>() {
    let trees = read();
    assert!(trees.len() >= 50 && trees.iter().any(|tree| tree.bodies.len() == 20));
    let (mut before, mut after) = (Worst::default(), Worst::default());
    // One workspace for all models also shows that nothing is left behind.
    let mut workspace = Workspace::new(&trees[0].model());
    for (number, tree) in trees.iter().enumerate() {
        let model = tree.model::<T>();
        let mut state = tree.state(&model);
        let mut compare =
            |worst: &mut Worst, state: &State<T>, expected: &[f64], sensitivity: &[f64]| {
                forward(&model, &tree.stages(), state, &mut workspace).unwrap();
                assert_eq!(workspace.accelerations().len(), expected.len());
                for (at, expected) in expected.iter().enumerate() {
                    let error = (workspace.accelerations()[at].to_f64() - expected).abs();
                    let tolerance =
                        tolerance::<T>(sensitivity, at) + FILE_ROUNDING * expected.abs();
                    worst.add(error, tolerance, || format!("tree {number}, velocity {at}"));
                }
            };
        compare(&mut before, &state, &tree.accelerations, &tree.sensitivity);
        let (body, mass) = &tree.new_mass;
        state.masses[*body] = mass.cast();
        compare(&mut after, &state, &tree.new_accelerations, &tree.new_sensitivity);
    }
    before.check("accelerations");
    after.check("accelerations after a change of mass");
}

#[test]
fn accelerations_agree_with_mujoco_in_64_bit() {
    accelerations_agree::<f64>();
}

#[test]
fn accelerations_agree_with_mujoco_in_32_bit() {
    accelerations_agree::<f32>();
}

/// The velocities after a step follow from the implicit accelerations.
fn steps_agree(integrator: Integrator, expected: impl Fn(&Tree) -> &[f64]) {
    let mut worst = Worst::default();
    let mut effect: f64 = 0.0;
    for (number, tree) in read().iter_mut().enumerate() {
        tree.options.integrator = integrator;
        let model = tree.model::<f64>();
        let state = tree.state(&model);
        let mut stages = tree.stages();
        if integrator == Integrator::ImplicitFast {
            stages.add(StageKind::Air, Viscosity(tree.viscosity));
        }
        let mut workspace = Workspace::new(&model);
        forward(&model, &stages, &state, &mut workspace).unwrap();
        let explicit = workspace.accelerations().to_vec();
        step_accelerations(&model, &stages, &state, &mut workspace).unwrap();
        let time = model.options().timestep;
        for (at, expected) in expected(tree).iter().enumerate() {
            let implicit = workspace.accelerations()[at];
            let ours = state.velocities[at] + time * implicit;
            let tolerance =
                time * tolerance::<f64>(&tree.sensitivity, at) + FILE_ROUNDING * expected.abs();
            worst.add((ours - expected).abs(), tolerance, || {
                format!("tree {number}, velocity {at}")
            });
            effect = effect.max(time * (implicit - explicit[at]).abs() / tolerance);
        }
    }
    worst.check(&format!("{integrator:?}"));
    // Without the implicit part this test would fail clearly.
    assert!(effect > 1e6, "{effect}");
}

#[test]
fn implicit_joint_damping_agrees_with_mujoco() {
    steps_agree(Integrator::Euler, |tree| &tree.euler);
}

#[test]
fn implicit_body_damping_agrees_with_mujoco() {
    steps_agree(Integrator::ImplicitFast, |tree| &tree.implicitfast);
}

#[test]
fn a_runge_kutta_stage_is_explicit() {
    for tree in &mut read() {
        tree.options.integrator = Integrator::RungeKutta4;
        let model = tree.model::<f64>();
        let state = tree.state(&model);
        let (mut one, mut other) = (Workspace::new(&model), Workspace::new(&model));
        forward(&model, &tree.stages(), &state, &mut one).unwrap();
        step_accelerations(&model, &tree.stages(), &state, &mut other).unwrap();
        assert_eq!(one.accelerations(), other.accelerations());
        assert_eq!(cast::<f64>(&tree.velocities), state.velocities);
    }
}

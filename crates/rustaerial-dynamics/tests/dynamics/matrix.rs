//! The mass matrix, built without the articulated-body algorithm.
//!
//! The Jacobian of a body has its velocities for a unit velocity of each joint
//! as columns; `mujoco.rs` checks these velocities. With it the mass matrix is
//! `M = sum(J^T I J) + armature`, and damping `C` of the bodies becomes
//! `sum(J^T C J)` (RBDA chapter 6 calls this the direct way).

use rustaerial_dynamics::{Workspace, forward, step_accelerations};
use rustaerial_math::{SpatialForce, SpatialInertia, SpatialMotion, Vec3};
use rustaerial_model::{
    ForceStage, Forces, Integrator, JointKind, Model, StageInput, StageKind, Stages, State,
};

use crate::trees::{Tree, read};

/// Damping that couples all directions, on bodies and joints. It gives no force,
/// only the derivative, so that its effect stands alone.
struct Damping(Vec<(SpatialInertia<f64>, f64)>);

impl ForceStage<f64> for Damping {
    fn apply(&self, _: &StageInput<'_, f64>, forces: &mut Forces<f64>) {
        assert!(forces.wants_damping());
        for (load, (body, _)) in forces.bodies_mut().iter_mut().zip(&self.0) {
            load.damping += (*body).into();
        }
        for (load, (_, joint)) in forces.joints_mut().iter_mut().zip(&self.0) {
            load.damping += *joint;
        }
    }
}

/// The columns of the Jacobian of every body: `[velocity][body]`.
fn jacobians(model: &Model<f64>, state: &State<f64>) -> Vec<Vec<SpatialMotion<f64>>> {
    let mut workspace = Workspace::new(model);
    let mut state = state.clone();
    let mut columns = Vec::new();
    for velocity in 0..model.velocity_count() {
        state.velocities.fill(0.0);
        state.velocities[velocity] = 1.0;
        forward(model, &Stages::new(), &state, &mut workspace).unwrap();
        columns.push(workspace.bodies().iter().map(|body| body.velocity).collect());
    }
    columns
}

/// `sum(J^T A J) + diagonal`, for a matrix `A` of each body.
fn projected(
    jacobians: &[Vec<SpatialMotion<f64>>],
    matrix: impl Fn(usize) -> SpatialInertia<f64>,
    diagonal: impl Fn(usize) -> f64,
) -> Vec<Vec<f64>> {
    let entry = |row: usize, column: usize| {
        let bodies = jacobians[row].iter().zip(&jacobians[column]).enumerate();
        let sum: f64 = bodies.map(|(body, (a, b))| a.dot(matrix(body) * *b)).sum();
        sum + if row == column { diagonal(row) } else { 0.0 }
    };
    let all = 0..jacobians.len();
    all.clone().map(|row| all.clone().map(|column| entry(row, column)).collect()).collect()
}

/// Checks `left * x = right * y + b` in every row. The tolerance is `n u` times
/// the size of the terms: a row takes about `n` operations.
/// The rows are scaled by the diagonal, which makes metres and radians
/// comparable, because elimination spreads errors over the rows.
fn assert_equation(
    left: &[Vec<f64>],
    x: &[f64],
    right: &[Vec<f64>],
    y: &[f64],
    b: &[f64],
    place: &str,
) {
    let scale: Vec<f64> = (0..x.len()).map(|row| 1.0 / right[row][row].sqrt()).collect();
    let (mut error, mut size) = (0.0_f64, 0.0_f64);
    for row in 0..x.len() {
        let terms = (left[row].iter().zip(x).map(|(m, x)| m * x))
            .chain(right[row].iter().zip(y).map(|(m, y)| -m * y))
            .chain([-b[row]]);
        let (sum, sizes) = terms.fold((0.0, 0.0), |(s, a), term| (s + term, a + term.abs()));
        error = error.max((sum * scale[row]).abs());
        size = size.max(sizes * scale[row]);
    }
    let unknowns = f64::from(u32::try_from(x.len().max(6)).unwrap());
    let tolerance = unknowns * f64::EPSILON * size;
    assert!(error <= tolerance, "{place}: {error:e} is above {tolerance:e}");
}

fn mass_matrix(model: &Model<f64>, state: &State<f64>) -> (Jacobians, Vec<Vec<f64>>) {
    let jacobians = jacobians(model, state);
    let armature = |velocity: usize| {
        let mut joints = model.joints().iter().rev();
        joints.find(|joint| joint.velocity <= velocity).unwrap().armature
    };
    let matrix = projected(&jacobians, |body| state.masses[body].rigid_inertia().into(), armature);
    (jacobians, matrix)
}

type Jacobians = Vec<Vec<SpatialMotion<f64>>>;

/// More force gives more acceleration, by the mass matrix.
#[test]
fn accelerations_follow_the_mass_matrix() {
    for (number, tree) in read().iter().enumerate() {
        let model = tree.model();
        let mut state = tree.state(&model);
        let (_, matrix) = mass_matrix(&model, &state);
        let mut workspace = Workspace::new(&model);
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        let before = workspace.accelerations().to_vec();
        // The new force is large enough not to drown in the old ones.
        let force: Vec<f64> = tree.velocities.iter().map(|value| 100.0 * value).collect();
        for (old, new) in state.joint_forces.iter_mut().zip(&force) {
            *old += new;
        }
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        let after = workspace.accelerations();
        assert_equation(&matrix, after, &matrix, &before, &force, &format!("tree {number}"));
    }
}

/// `(M + h D) a = M a0`, where `a0` is the explicit acceleration.
#[test]
fn implicit_damping_follows_the_definition() {
    let mut tested = 0;
    for (number, mut tree) in read().into_iter().enumerate() {
        if has_standalone_free_body(&tree) {
            // These also have implicit gyroscopic forces. `mujoco.rs` tests them.
            continue;
        }
        tested += 1;
        tree.options.integrator = Integrator::ImplicitFast;
        let model = tree.model();
        let state = tree.state(&model);
        let (jacobians, mass) = mass_matrix(&model, &state);
        // Any symmetric positive matrices will do.
        let damping: Vec<_> = (0..model.bodies().len().max(model.velocity_count()))
            .map(|index| {
                let value = |step: usize| {
                    f64::from(u32::try_from((index * 7 + step * 3) % 11).unwrap()) - 5.0
                };
                let vector = |step| Vec3::new(value(step), value(step + 1), value(step + 2));
                let matrix = (0..6).fold(SpatialInertia::ZERO, |sum, step| {
                    sum + SpatialInertia::outer(SpatialForce::new(vector(step), vector(step + 9)))
                });
                (matrix, 5.0 + value(1))
            })
            .collect();
        let time = model.options().timestep;
        let joint_damping = |velocity: usize| {
            let mut joints = model.joints().iter().rev();
            joints.find(|joint| joint.velocity <= velocity).unwrap().damping
        };
        let added = projected(
            &jacobians,
            |body| damping[body].0 * time,
            |velocity| (damping[velocity].1 + joint_damping(velocity)) * time,
        );
        let whole: Vec<Vec<f64>> = mass
            .iter()
            .zip(&added)
            .map(|(mass, added)| mass.iter().zip(added).map(|(m, d)| m + d).collect())
            .collect();

        let mut workspace = Workspace::new(&model);
        forward(&model, &tree.stages(), &state, &mut workspace).unwrap();
        let explicit = workspace.accelerations().to_vec();
        let mut stages = tree.stages();
        stages.add(StageKind::Air, Damping(damping));
        step_accelerations(&model, &stages, &state, &mut workspace).unwrap();
        let zero = vec![0.0; explicit.len()];
        let implicit = workspace.accelerations();
        assert_equation(&whole, implicit, &mass, &explicit, &zero, &format!("tree {number}"));
    }
    assert!(tested >= 20, "only {tested} trees");
}

fn has_standalone_free_body(tree: &Tree) -> bool {
    (1..=tree.bodies.len()).any(|root| {
        let is_free = |body: usize| {
            matches!(tree.bodies[body - 1].1.joints[..], [ref j] if j.kind == JointKind::Free)
        };
        let hangs_on_root = |mut body: usize| {
            while body > root {
                body = tree.bodies[body - 1].0;
            }
            body == root
        };
        is_free(root)
            && (root + 1..=tree.bodies.len())
                .filter(|body| hangs_on_root(*body))
                .all(|body| tree.bodies[body - 1].1.joints.is_empty())
    })
}

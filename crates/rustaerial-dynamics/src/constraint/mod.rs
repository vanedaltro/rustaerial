//! The forces of contacts, equalities, joint limits and friction loss.
//!
//! The method is MuJoCo's ("Constraint model" in the chapter "Computation" of its
//! documentation). The accelerations `a` are those that make this smallest:
//!
//! ```text
//! (a - a0)' M (a - a0) / 2 + s(J a - r)
//! ```
//!
//! `a0` are the accelerations without constraints and `M` is the mass matrix. `J` turns
//! accelerations of the joints into those of the constraints, `r` are the accelerations
//! that the constraints want, and `s` is the cost of others. The forces of the
//! constraints are minus the derivative of `s`.
//!
//! [`prepare`] collects what is active and gives `r` and `s`,
//! [`solve()`] finds `a`. The caller works in this order, as MuJoCo does:
//!
//! 1. find the contacts, and [`prepare`]; if nothing is active,
//!    leave out the rest;
//! 2. compute `a0` with damping that is not implicit, also for the integrators that have
//!    implicit damping;
//! 3. [`solve`](solve());
//! 4. with implicit damping, solve the equations of motion again, with
//!    [`Constraints::forces`] among the forces. Otherwise `a` is the result.

mod cost;
mod equality;
mod jacobian;
mod lines;
mod matrix;
mod newton;
mod softness;
mod tendon;
mod weights;

use rustaerial_math::Real;
use rustaerial_model::{Model, State};

use crate::Workspace;
pub(crate) use cost::relative_velocity;
use cost::{Block, End, Row};
use lines::Lines;
use weights::Weights;

/// How the search for the forces of contacts, joint limits and friction loss ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SolverReport {
    /// How many iterations it needed. Zero if nothing acted.
    pub iterations: usize,
    /// Whether the result is as exact as the tolerance of the model asks, or as the
    /// rounding of its numbers allows. If not, the search ran out of iterations, or the
    /// numbers were too large, and the result is the last that it found. Its contacts
    /// still only push and never pull.
    pub has_converged: bool,
}

impl SolverReport {
    const IDLE: Self = Self { iterations: 0, has_converged: true };
}

impl<T: Real> Workspace<T> {
    /// How the solver came to the constraint forces of the last calculation.
    #[must_use]
    pub fn solver(&self) -> SolverReport {
        self.constraints.report
    }
}

/// What an end of the range of a joint does.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LimitMotion<T> {
    /// How far the joint is from it, minus the margin.
    pub position: T,
    /// How fast this changes.
    pub velocity: T,
    pub force: T,
}

/// Memory for the constraints of one copy, and their result. Empty if the model has none.
#[derive(Clone, Debug)]
pub(crate) struct Constraints<T: Real> {
    /// The force of all constraints along each velocity, from the last call of
    /// [`solve()`]. MuJoCo's `qfrc_constraint`.
    pub forces: Vec<T>,
    /// The accelerations from that call. The next step starts its search there.
    pub accelerations: Vec<T>,
    weights: Weights<T>,
    /// Joint limits and friction loss that are active.
    rows: Vec<Row<T>>,
    /// The contacts that are active.
    blocks: Vec<Block<T>>,
    /// Equalities, and what tendons need.
    lines: Lines<T>,
    memory: newton::Memory<T>,
    report: SolverReport,
}

impl<T: Real> Constraints<T> {
    pub fn new(model: &Model<T>) -> Self {
        if !model.has_constraints() {
            return Self::none();
        }
        let velocities = model.velocity_count();
        // Both ends of the range of a joint can be near at once.
        let held: usize =
            model.friction_losses().iter().map(|l| model.joints()[l.joint].kind.velocities()).sum();
        let rows = 2 * model.limits().len() + held;
        let memory = newton::Memory::new(model, rows);
        Self {
            forces: vec![T::ZERO; velocities],
            accelerations: vec![T::ZERO; velocities],
            weights: Weights::new(model),
            rows: Vec::with_capacity(rows),
            blocks: Vec::with_capacity(model.contact_capacity()),
            lines: Lines::new(memory.line_size()),
            memory,
            report: SolverReport::IDLE,
        }
    }

    /// About how many bytes that takes.
    pub fn bytes_for(model: &Model<T>) -> usize {
        if !model.has_constraints() {
            return 0;
        }
        let block = size_of::<Block<T>>();
        newton::Memory::bytes_for(model)
            .saturating_add(model.contact_capacity().saturating_mul(block))
    }

    /// For calculations without constraints.
    pub fn none() -> Self {
        Self {
            forces: Vec::new(),
            accelerations: Vec::new(),
            weights: Weights::none(),
            rows: Vec::new(),
            blocks: Vec::new(),
            lines: Lines::default(),
            memory: newton::Memory::none(),
            report: SolverReport::IDLE,
        }
    }

    /// What the first end of the range of this joint does that acts now, if one does.
    pub fn limit(
        &self,
        model: &Model<T>,
        state: &State<T>,
        number: usize,
    ) -> Option<LimitMotion<T>> {
        let limited = model.limits().iter().find(|limited| limited.joint == number)?;
        let joint = &model.joints()[number];
        let ends = cost::ends(joint, &limited.limit, state);
        let end = ends.into_iter().flatten().find(End::is_active)?;
        let is_own = |row: &&Row<T>| row.velocity == joint.velocity && row.most.is_none();
        let force = self.rows.iter().find(is_own).map_or(T::ZERO, |row| {
            let accelerations = &self.accelerations[row.velocity..][..row.count];
            let along = accelerations.iter().zip(row.along);
            let error = along.fold(row.offset, |sum, (&a, along)| sum + a * along);
            row.respond(error).force
        });
        Some(LimitMotion { position: end.error, velocity: end.speed(joint, state), force })
    }

    /// Whether any constraint acted in the last calculation.
    #[inline]
    pub fn is_active(&self) -> bool {
        !(self.rows.is_empty() && self.blocks.is_empty() && self.lines.list.is_empty())
    }

    /// Whether the model has constraints.
    #[inline]
    pub fn is_on(&self) -> bool {
        !self.forces.is_empty()
    }
}

/// Collects the constraints that are active in this state. Needs the motion of the bodies
/// and the contacts, but no forces. Returns whether there are any.
pub(crate) fn prepare<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
) -> bool {
    let Workspace { bodies, links, axes, tendons, contacts, constraints, .. } = workspace;
    let Constraints { weights, rows, blocks, lines, memory, report, .. } = constraints;
    *report = SolverReport::IDLE;
    memory.columns.clear();
    rows.clear();
    blocks.clear();
    if model.has_equalities() {
        lines.clear();
        let scene = equality::Scene { model, state, bodies, links, axes, tendons, weights };
        equality::add_equalities(&scene, lines);
    }
    if !model.tendons().is_empty() {
        if !model.has_equalities() {
            lines.clear();
        }
        tendon::add_lines(model, tendons, weights, lines);
    }
    cost::add_friction_losses(model, state, weights, rows);
    cost::add_limits(model, state, weights, rows);
    cost::add_contacts(model, bodies, axes, &contacts.found, weights, blocks, &mut memory.columns);
    constraints.is_active()
}

/// Finds the accelerations and forces that the constraints cause.
///
/// The workspace must hold the result of [`prepare`], and the accelerations `a0` from
/// [`tree::solve`](crate::tree::solve) without implicit damping. Fills in
/// [`Constraints::forces`], [`Constraints::accelerations`] and the force of each contact.
pub(crate) fn solve<T: Real>(model: &Model<T>, state: &State<T>, workspace: &mut Workspace<T>) {
    newton::solve(model, state, workspace);
}

#[cfg(test)]
mod tests;

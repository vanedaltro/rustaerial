//! Newton's method for the accelerations with constraints.
//!
//! The cost is convex, and between the places where a constraint begins or ends to act it
//! is almost a parabola. So a few iterations are enough. Each one goes along
//! `-H^-1 g`, where `g` is the derivative of the cost and `H = M + J' C J` the second
//! one, as far as the cost falls.
//!
//! The method, and when it stops, follow `mj_solNewton` in `engine_solver.c` of MuJoCo
//! 4.2.0, see THIRD-PARTY.md. There are two differences:
//!
//! - MuJoCo compares the improvement with the mean inertia of the model. Here each
//!   velocity counts relative to its own inertia. Otherwise the search would end before
//!   the motion of a light part is right that hangs on a heavy one.
//! - The search also ends when the derivative is as small as its rounding error. So a
//!   tolerance of zero is possible, and 32 bit do not need another tolerance. With zero,
//!   a few searches go on for hundreds of iterations with steps that change only the last
//!   digits. If they reach the limit, they count as not finished.

use rustaerial_math::{Real, SpatialInertia};
use rustaerial_model::{Model, State};

use super::cost::{Block, Row};
use super::jacobian::{Column, Couplings, add_armature, couple, fill_mass_matrix};
use super::lines::{Line, Lines, Size, Term};
use super::matrix::{Layout, dot};
use super::softness::max;
use super::{Constraints, SolverReport};
use crate::Workspace;
use crate::collision::Contacts;

/// How many times the rounding error of a single operation the result of many can have.
/// In 32 bit, half of this leaves more searches without an end, and twice as much gives
/// larger errors.
const ROUNDING: f64 = 32.0;

/// After how many iterations the search ends that promise nothing that the cost can show,
/// and no less than earlier ones. A single one is not enough: the energy of a light part
/// can be lost in the rounding of that of a heavy one, and still find its place.
const IDLE_ITERATIONS: usize = 4;

/// There are never more iterations than this, whatever the options say. Problems that need
/// more than a few hundred have extreme sizes or masses, and some come nearer to their end so
/// slowly that a step would take hours.
const MOST_ITERATIONS: usize = 10_000;

#[derive(Clone, Debug)]
pub(super) struct Memory<T: Real> {
    couplings: Couplings,
    pub layout: Layout,
    /// The columns of all contacts, see [`Block::columns`].
    pub columns: Vec<Column<T>>,
    /// The inertia of each body with what hangs on it.
    whole: Vec<SpatialInertia<T>>,
    /// The mass matrix `M`.
    pub mass: Vec<T>,
    /// `H`, and then its factor.
    curvature: Vec<T>,
    /// The last velocity that each is coupled with in `H`.
    last: Vec<usize>,
    /// `a - a0`, and `M` times it.
    change: Vec<T>,
    momentum: Vec<T>,
    /// The direction of the search, and `M` times it.
    direction: Vec<T>,
    moved: Vec<T>,
    /// The derivative of the cost, and how large its rounding error can be.
    pub gradient: Vec<T>,
    pub noise: Vec<T>,
    /// How large the numbers are that were added up to get the momentum, and `moved`.
    sizes: Vec<T>,
    moved_sizes: Vec<T>,
    /// The errors of all rows and contacts, `J a - r`, and how the direction changes them.
    pub rows: Vec<[T; 2]>,
    pub blocks: Vec<[[T; 6]; 2]>,
    lines: Vec<[T; 2]>,
    /// The second derivative of the cost of each row and contact.
    row_curvatures: Vec<T>,
    block_curvatures: Vec<[[T; 6]; 6]>,
    line_curvatures: Vec<T>,
}

impl<T: Real> Memory<T> {
    /// `rows` is the most that can act at once.
    pub fn new(model: &Model<T>, rows: usize) -> Self {
        let couplings = Couplings::new(model);
        let layout = Layout::new(&couplings.widest);
        let zeros = vec![T::ZERO; model.velocity_count()];
        // Without columns, contacts never act.
        let contacts = if couplings.columns == 0 { 0 } else { model.contact_capacity() };
        Self {
            columns: Vec::with_capacity(contacts * couplings.columns),
            whole: vec![SpatialInertia::ZERO; model.bodies().len()],
            mass: vec![T::ZERO; layout.size()],
            curvature: vec![T::ZERO; layout.size()],
            last: couplings.by_mass.clone(),
            change: zeros.clone(),
            momentum: zeros.clone(),
            direction: zeros.clone(),
            moved: zeros.clone(),
            gradient: zeros.clone(),
            noise: zeros.clone(),
            sizes: zeros.clone(),
            moved_sizes: zeros,
            rows: vec![[T::ZERO; 2]; rows],
            blocks: vec![[[T::ZERO; 6]; 2]; contacts],
            lines: vec![[T::ZERO; 2]; couplings.lines.lines],
            row_curvatures: vec![T::ZERO; rows],
            block_curvatures: vec![[[T::ZERO; 6]; 6]; contacts],
            line_curvatures: vec![T::ZERO; couplings.lines.lines],
            couplings,
            layout,
        }
    }

    /// About how many bytes the lists of [`new`](Self::new) take that can be large.
    pub fn bytes_for(model: &Model<T>) -> usize {
        let couplings = Couplings::new(model);
        let contacts = if couplings.columns == 0 { 0 } else { model.contact_capacity() };
        let columns = couplings.columns.saturating_mul(size_of::<Column<T>>());
        let contact = columns.saturating_add(48 * size_of::<T>());
        let matrices = 2 * size_of::<T>() * Layout::new(&couplings.widest).size();
        contacts
            .saturating_mul(contact)
            .saturating_add(matrices)
            .saturating_add(couplings.lines.bytes::<T>())
    }

    /// How many lines can act at once.
    pub fn line_size(&self) -> Size {
        self.couplings.lines
    }

    pub fn none() -> Self {
        Self {
            couplings: Couplings::default(),
            layout: Layout::default(),
            columns: Vec::new(),
            whole: Vec::new(),
            mass: Vec::new(),
            curvature: Vec::new(),
            last: Vec::new(),
            change: Vec::new(),
            momentum: Vec::new(),
            direction: Vec::new(),
            moved: Vec::new(),
            gradient: Vec::new(),
            noise: Vec::new(),
            sizes: Vec::new(),
            moved_sizes: Vec::new(),
            rows: Vec::new(),
            blocks: Vec::new(),
            lines: Vec::new(),
            row_curvatures: Vec::new(),
            block_curvatures: Vec::new(),
            line_curvatures: Vec::new(),
        }
    }

    /// `result = M vector`, with the sizes of what is added up.
    #[cfg(test)]
    pub fn multiply_by_mass(&self, vector: &[T], result: &mut [T], sizes: &mut [T]) {
        self.layout.multiply(&self.mass, &self.couplings.by_mass, vector, result, sizes);
    }
}

pub(super) fn solve<T: Real>(model: &Model<T>, state: &State<T>, workspace: &mut Workspace<T>) {
    let Workspace { bodies, links, axes, added, tendons, accelerations: free, constraints, .. } =
        workspace;
    let Contacts { found: contacts, .. } = &mut workspace.contacts;
    let Constraints { forces, accelerations, rows, blocks, lines, memory, report, .. } =
        constraints;
    let options = &model.options().constraints;
    let Memory { whole, layout, mass, .. } = memory;
    fill_mass_matrix(model, state, bodies, links, axes, added, whole, layout, mass);
    if !model.tendons().is_empty() {
        add_armature(model, tendons, layout, mass);
    }
    let mut search = Search { rows, blocks, lines, free, accelerations, forces, memory };
    search.couple();

    // Either from the accelerations of the last step, or from those without constraints
    // if they cost less.
    let (mut starts_warm, mut cost) = (false, T::ZERO);
    if options.warm_start {
        search.start_from(None);
        let cold = search.evaluate();
        search.start_from(Some(&state.warm_start));
        cost = search.evaluate();
        starts_warm = cost < cold;
    }
    if !starts_warm {
        search.start_from(None);
        cost = search.evaluate();
    }

    let most = options.iterations.min(MOST_ITERATIONS);
    *report = SolverReport { iterations: 0, has_converged: false };
    // The search ends when a direction promises almost nothing and the forces fit. If the
    // second one in a row promises nothing, the rest is rounding: constraints that are much
    // harder than the bodies are heavy have forces that cannot be found more exactly.
    let (mut is_last, mut was_last) = (false, false);
    let (mut least, mut idle) = (None, 0);
    loop {
        let fits = is_last && (was_last || search.left_over() < options.tolerance);
        if fits || search.is_at_the_minimum() {
            report.has_converged = true;
            break;
        }
        if report.iterations == most {
            break;
        }
        report.iterations += 1;
        was_last = is_last;
        is_last = search.find_direction() <= max(options.tolerance, search.rounding());
        // See `IDLE_ITERATIONS`.
        let fall = -dot(&search.memory.gradient, &search.memory.direction);
        if least.is_none_or(|least| fall < least) {
            (least, idle) = (Some(fall), 0);
        } else if fall <= cost * T::EPSILON {
            idle += 1;
            if idle == IDLE_ITERATIONS {
                report.has_converged = true;
                break;
            }
        }
        let step = search.step_length(options.line_iterations, options.line_tolerance);
        // This is also the end if a value is not a number.
        let goes_on = step > T::ZERO;
        if !goes_on {
            // With a tolerance near zero, the search can come here with nothing but
            // rounding left. Then the result is as exact as it can be.
            let is_idle = fall.abs() <= cost * T::EPSILON;
            report.has_converged = is_idle && (is_last || search.is_direction_lost());
            break;
        }
        search.advance(step);
        cost = search.evaluate();
    }

    for (block, [error, _]) in blocks.iter().zip(&memory.blocks) {
        contacts[block.contact].force = block.respond(error).force;
    }
    for (line, [error, _]) in lines.list.iter_mut().zip(&memory.lines) {
        line.force = line.respond(*error).force;
    }
}

struct Search<'a, T: Real> {
    rows: &'a [Row<T>],
    blocks: &'a [Block<T>],
    lines: &'a Lines<T>,
    /// The accelerations without constraints, `a0`.
    free: &'a [T],
    /// The present ones, `a`.
    accelerations: &'a mut [T],
    /// The forces of all constraints along the velocities.
    forces: &'a mut [T],
    memory: &'a mut Memory<T>,
}

impl<T: Real> Search<'_, T> {
    /// Finds out which velocities the constraints of this moment couple. The rows act on
    /// single joints, whose velocities the masses couple already.
    fn couple(&mut self) {
        let Memory { last, couplings, columns, .. } = &mut *self.memory;
        last.copy_from_slice(&couplings.by_mass);
        for block in self.blocks {
            let mut end = None;
            for Column { velocity, .. } in &columns[block.columns.clone()] {
                couple(last, *velocity..velocity + 1, &mut end);
            }
        }
        for line in &self.lines.list {
            let mut end = None;
            for Term { velocity, .. } in &self.lines.terms[line.terms.clone()] {
                couple(last, *velocity..velocity + 1, &mut end);
            }
        }
    }

    /// Goes to these accelerations, or to those without constraints.
    fn start_from(&mut self, accelerations: Option<&[T]>) {
        self.accelerations.copy_from_slice(accelerations.unwrap_or(self.free));
        let Memory { layout, mass, couplings, change, momentum, sizes, .. } = &mut *self.memory;
        for ((change, own), free) in change.iter_mut().zip(&*self.accelerations).zip(self.free) {
            *change = *own - *free;
        }
        layout.multiply(mass, &couplings.by_mass, change, momentum, sizes);
        let Memory { columns, rows, blocks, .. } = &mut *self.memory;
        look_at((self.rows, self.blocks), self.accelerations, columns, (rows, blocks), 0);
        for (row, own) in self.rows.iter().zip(rows) {
            own[0] += row.offset;
        }
        look_at_lines(self.lines, self.accelerations, &mut self.memory.lines, 0);
        for (line, own) in self.lines.list.iter().zip(&mut self.memory.lines) {
            own[0] += line.offset;
        }
        for (block, own) in self.blocks.iter().zip(&mut self.memory.blocks) {
            for (own, offset) in own[0].iter_mut().zip(block.offset) {
                *own += offset;
            }
        }
    }

    /// Computes the forces, the derivative of the cost and the cost, all at the present
    /// place.
    fn evaluate(&mut self) -> T {
        let Memory {
            columns,
            change,
            momentum,
            sizes,
            gradient,
            noise,
            rows,
            blocks,
            lines,
            row_curvatures,
            block_curvatures,
            line_curvatures,
            ..
        } = &mut *self.memory;
        let mut cost = T::HALF * dot(change, momentum);
        self.forces.fill(T::ZERO);
        // The sizes of all that is added up, without the signs, become the rounding error.
        noise.copy_from_slice(sizes);
        for ((row, [error, _]), curvature) in self.rows.iter().zip(rows).zip(row_curvatures) {
            let response = row.respond(*error);
            *curvature = response.curvature;
            cost += response.cost;
            for (velocity, along) in (row.velocity..).zip(&row.along[..row.count]) {
                let force = *along * response.force;
                self.forces[velocity] += force;
                noise[velocity] += force.abs();
            }
        }
        for ((block, [error, _]), curvature) in self.blocks.iter().zip(blocks).zip(block_curvatures)
        {
            let response = block.respond(error);
            *curvature = response.curvature;
            cost += response.cost;
            if response.force[0] == T::ZERO {
                continue;
            }
            for Column { velocity, motion } in &columns[block.columns.clone()] {
                for axis in 0..block.dimensions {
                    let force = motion[axis] * response.force[axis];
                    self.forces[*velocity] += force;
                    noise[*velocity] += force.abs();
                }
            }
        }
        for ((line, [error, _]), curvature) in
            self.lines.list.iter().zip(lines).zip(line_curvatures)
        {
            let response = line.respond(*error);
            *curvature = response.curvature;
            cost += response.cost;
            for Term { velocity, along } in &self.lines.terms[line.terms.clone()] {
                let force = *along * response.force;
                self.forces[*velocity] += force;
                noise[*velocity] += force.abs();
            }
        }
        for ((own, momentum), force) in gradient.iter_mut().zip(&*momentum).zip(&*self.forces) {
            *own = *momentum - *force;
        }
        cost
    }

    /// Whether the derivative is zero, except for rounding.
    fn is_at_the_minimum(&self) -> bool {
        let unit = T::EPSILON * T::from_f64(ROUNDING);
        let Memory { gradient, noise, .. } = &*self.memory;
        let is_zero = |(own, noise): (&T, &T)| own.is_finite() && own.abs() <= *noise * unit;
        gradient.iter().zip(noise).all(is_zero)
    }

    /// Whether the rounding error of the derivative can make up all that the cost would
    /// fall along the direction. False if a number is not finite, or if rounding made
    /// masses look like less than none.
    fn is_direction_lost(&self) -> bool {
        let Memory { gradient, noise, direction, moved, .. } = &*self.memory;
        let unit = T::EPSILON * T::from_f64(ROUNDING);
        let size = noise.iter().zip(direction).fold(T::ZERO, |sum, (a, b)| sum + *a * b.abs());
        let fall = dot(gradient, direction).abs();
        size.is_finite() && fall <= size * unit && dot(direction, moved) > T::ZERO
    }

    /// Fills in the second derivative of the cost.
    fn fill_curvature(&mut self) {
        let Memory {
            layout,
            mass,
            curvature,
            last,
            couplings,
            columns,
            row_curvatures,
            block_curvatures,
            line_curvatures,
            ..
        } = &mut *self.memory;
        for (row, (&last, &heavy)) in last.iter().zip(&couplings.by_mass).enumerate() {
            let start = layout.at(row, row);
            let own = &mut curvature[start..=start + last - row];
            let (with_mass, rest) = own.split_at_mut(heavy + 1 - row);
            with_mass.copy_from_slice(layout.row(mass, row, heavy));
            rest.fill(T::ZERO);
        }
        for (row, stiffness) in self.rows.iter().zip(&*row_curvatures) {
            for (i, along) in row.along[..row.count].iter().enumerate() {
                for (j, other) in row.along[..row.count].iter().enumerate().skip(i) {
                    let at = layout.at(row.velocity + i, row.velocity + j);
                    curvature[at] += *along * *other * *stiffness;
                }
            }
        }
        for (block, stiffness) in self.blocks.iter().zip(&*block_curvatures) {
            if stiffness[0][0] == T::ZERO {
                continue;
            }
            let columns = &columns[block.columns.clone()];
            for (i, Column { velocity, motion }) in columns.iter().enumerate() {
                // The force that a unit acceleration takes away.
                let mut force = [T::ZERO; 6];
                for (force, stiffness) in force.iter_mut().zip(stiffness).take(block.dimensions) {
                    for axis in 0..block.dimensions {
                        *force += stiffness[axis] * motion[axis];
                    }
                }
                // Those of smaller velocities come later.
                for other in &columns[i..] {
                    let mut sum = T::ZERO;
                    for axis in 0..block.dimensions {
                        sum += force[axis] * other.motion[axis];
                    }
                    curvature[layout.at(other.velocity, *velocity)] += sum;
                }
            }
        }
        for (line, &stiffness) in self.lines.list.iter().zip(&*line_curvatures) {
            if stiffness == T::ZERO {
                continue;
            }
            let terms = &self.lines.terms[line.terms.clone()];
            for (i, Term { velocity, along }) in terms.iter().enumerate() {
                let force = stiffness * *along;
                // Those of smaller velocities come later.
                for other in &terms[i..] {
                    curvature[layout.at(other.velocity, *velocity)] += force * other.along;
                }
            }
        }
    }

    /// Finds the direction to go. Returns how much the cost is expected to fall, in terms
    /// of accelerations: about the square of the error that is left.
    fn find_direction(&mut self) -> T {
        self.fill_curvature();
        let Memory {
            layout,
            mass,
            curvature,
            last,
            couplings,
            direction,
            moved,
            gradient,
            columns,
            moved_sizes,
            rows,
            blocks,
            lines,
            ..
        } = &mut *self.memory;
        layout.factor(curvature, last);
        for (own, gradient) in direction.iter_mut().zip(&*gradient) {
            *own = -*gradient;
        }
        layout.solve(curvature, last, direction);
        layout.multiply(mass, &couplings.by_mass, direction, moved, moved_sizes);

        look_at((self.rows, self.blocks), direction, columns, (rows, blocks), 1);
        look_at_lines(self.lines, direction, lines, 1);
        let Memory { gradient, direction, .. } = &*self.memory;
        self.in_accelerations(gradient.iter().zip(direction).map(|(own, way)| *own * *way))
    }

    /// How much the forces do not fit the accelerations, in the same terms: half the square
    /// of the acceleration that is missing. Hard constraints can have forces that are still
    /// wrong when nothing moves any more.
    fn left_over(&self) -> T {
        let Memory { gradient, mass, layout, .. } = &*self.memory;
        let squares =
            gradient.iter().enumerate().map(|(row, own)| *own * *own / mass[layout.at(row, row)]);
        self.in_accelerations(squares)
    }

    /// The square of the error that rounding leaves, in the terms of
    /// [`find_direction`](Self::find_direction).
    fn rounding(&self) -> T {
        let Memory { change, .. } = &*self.memory;
        let (mut sum, mut count) = (T::ZERO, T::ZERO);
        for (own, change) in self.accelerations.iter().zip(change) {
            sum += *own * *own + *change * *change;
            count += T::ONE;
        }
        let unit = T::EPSILON * T::from_f64(ROUNDING);
        T::HALF * sum / count * unit * unit
    }

    /// Half the mean of these energies, each divided by the inertia of its velocity.
    fn in_accelerations(&self, energies: impl Iterator<Item = T>) -> T {
        let Memory { mass, layout, .. } = &*self.memory;
        let (mut sum, mut count) = (T::ZERO, T::ZERO);
        for (row, energy) in energies.enumerate() {
            sum += energy.abs() / mass[layout.at(row, row)];
            count += T::ONE;
        }
        T::HALF * sum / count
    }

    /// How far to go along the direction: to where the cost no longer falls, which is
    /// where its slope is zero. The slope only grows, so one place below zero and one
    /// above enclose that. Zero if the cost does not fall.
    fn step_length(&self, iterations: usize, tolerance: T) -> T {
        let Memory { direction, momentum, moved, .. } = &*self.memory;
        let (start, bend) = (dot(direction, momentum), dot(direction, moved));
        let first = dot(direction, &self.memory.gradient);
        // Rounding can make masses that are too different look like less than none. Then
        // the cost would fall without end.
        let falls = first < T::ZERO && bend > T::ZERO;
        if !falls {
            return T::ZERO;
        }
        let enough = -first * tolerance;
        let unit = T::EPSILON * T::from_f64(ROUNDING);
        let (mut low, mut high, mut step) = (T::ZERO, None, T::ONE);
        for count in 0..iterations {
            let mut slope = start + step * bend;
            let mut curvature = bend;
            let mut size = start.abs() + step * bend;
            for (row, [now, change]) in self.rows.iter().zip(&self.memory.rows) {
                let response = row.respond(*now + *change * step);
                slope -= response.force * *change;
                size += (response.force * *change).abs();
                curvature += response.curvature * *change * *change;
            }
            for (line, [now, change]) in self.lines.list.iter().zip(&self.memory.lines) {
                let response = line.respond(*now + *change * step);
                slope -= response.force * *change;
                size += (response.force * *change).abs();
                curvature += response.curvature * *change * *change;
            }
            for (block, [now, change]) in self.blocks.iter().zip(&self.memory.blocks) {
                let at = std::array::from_fn(|axis| now[axis] + change[axis] * step);
                let response = block.respond(&at);
                if response.force[0] == T::ZERO {
                    continue;
                }
                for axis in 0..block.dimensions {
                    let part = response.force[axis] * change[axis];
                    slope -= part;
                    size += part.abs();
                    let along = dot(&response.curvature[axis], change);
                    curvature += along * change[axis];
                }
            }
            if slope.abs() <= enough + size * unit {
                return step;
            }
            if slope < T::ZERO {
                low = step;
            } else {
                high = Some(step);
            }
            // Newton's method again. If it leaves the interval or comes forward too
            // slowly, take the middle.
            let next = step - slope / curvature;
            step = match high {
                Some(high) if !(next > low && next < high) || count % 3 == 2 => {
                    T::HALF * (low + high)
                }
                _ => next,
            };
            // No number is left in the interval, so more iterations find nothing better.
            if step <= low || high.is_some_and(|high| step >= high) {
                break;
            }
        }
        // The cost falls up to `low` for certain. A step that is lost in rounding changes
        // nothing, so the search is over.
        if low > T::ZERO || step < T::EPSILON { low } else { step }
    }

    /// Goes on by a step. The errors and momenta change by what the step adds, instead of
    /// following from the accelerations again. So their rounding becomes smaller with the
    /// steps, and the forces of hard constraints are exact.
    fn advance(&mut self, step: T) {
        let Memory { change, momentum, sizes, direction, moved, moved_sizes, rows, .. } =
            &mut *self.memory;
        for (index, change) in change.iter_mut().enumerate() {
            *change += direction[index] * step;
            momentum[index] += moved[index] * step;
            sizes[index] += moved_sizes[index] * step;
            self.accelerations[index] = self.free[index] + *change;
        }
        for [error, change] in &mut rows[..self.rows.len()] {
            *error += *change * step;
        }
        for [error, change] in &mut self.memory.lines[..self.lines.list.len()] {
            *error += *change * step;
        }
        for [error, change] in &mut self.memory.blocks[..self.blocks.len()] {
            for (error, change) in error.iter_mut().zip(change) {
                *error += *change * step;
            }
        }
    }
}

/// The accelerations of all rows and contacts for these of the joints. The parameter
/// `place` says where they go: 0 for the errors, 1 for the change by the direction.
fn look_at<T: Real>(
    (rows, blocks): (&[Row<T>], &[Block<T>]),
    velocities: &[T],
    columns: &[Column<T>],
    (row_numbers, block_numbers): (&mut [[T; 2]], &mut [[[T; 6]; 2]]),
    place: usize,
) {
    for (row, own) in rows.iter().zip(row_numbers) {
        own[place] = dot(&velocities[row.velocity..][..row.count], &row.along[..row.count]);
    }
    for (block, own) in blocks.iter().zip(block_numbers) {
        own[place] = [T::ZERO; 6];
        for Column { velocity, motion } in &columns[block.columns.clone()] {
            for axis in 0..block.dimensions {
                own[place][axis] += motion[axis] * velocities[*velocity];
            }
        }
    }
}

/// [`look_at`] for lines.
fn look_at_lines<T: Real>(
    lines: &Lines<T>,
    velocities: &[T],
    numbers: &mut [[T; 2]],
    place: usize,
) {
    for (Line { terms, .. }, own) in lines.list.iter().zip(numbers) {
        let terms = &lines.terms[terms.clone()];
        own[place] =
            terms.iter().fold(T::ZERO, |sum, term| sum + term.along * velocities[term.velocity]);
    }
}

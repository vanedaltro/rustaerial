//! Tendons: how long they are, how each velocity changes that, and what their springs, damping
//! and inertia do.
//!
//! The force of everything along a tendon acts through the same numbers: how much a unit of each
//! velocity changes its length. Here they are [`Tendons::terms`]. Which velocities these are
//! follows from the model alone, so their places in one flat list stay the same.
//!
//! The lengths and forces are those of MuJoCo 4.2.0. `mj_tendon`, `mj_tendonDot` and
//! `mj_tendonBias` in `engine_core_smooth.c`, `mj_tendonSpringDamper` and `mj_tendonCable` in
//! `engine_core_util.c` and what `engine_setconst.c` computes for tendons were the source, see
//! THIRD-PARTY.md.
//!
//! # Inertia
//!
//! Armature, and damping if it is implicit, add `s p p'` to the inertia matrix, with the terms
//! `p` of the tendon. [`tree::solve`] cannot use that, so [`Tendons::correct`] changes its result
//! afterwards, tendon by tendon, as `actuation::solve_chains` does for actuators. MuJoCo leaves
//! out of this matrix what couples two branches of a tree, and warns about it. Here it is there.

mod chain;
mod wrap;

use std::cmp::Reverse;
use std::ops::Range;

use rustaerial_math::{MINIMUM, Mat3, Real, SpatialForce, Vec3};
use rustaerial_model::{BodyMotion, Forces, JointKind, Model, Mount, State, Tendon, TendonPart};

use crate::tree::{self, Axis, Link, Response};
use crate::{Workspace, kinematics};
use chain::{Chain, Circle};

/// How much a velocity changes a number, such as a length.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Term<T> {
    pub velocity: usize,
    pub along: T,
}

/// A tendon at one moment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TendonMotion<T> {
    /// How long it is, MuJoCo's `ten_length`.
    pub length: T,
    /// How fast the length changes, MuJoCo's `ten_velocity`.
    pub velocity: T,
    /// The force of its spring and damping. Below zero it pulls its ends together.
    pub force: T,
}

/// What stays the same about a tendon.
#[derive(Clone, Debug)]
struct Fixed<T> {
    /// Its part of [`Tendons::terms`].
    terms: Range<usize>,
    /// Whether its velocities all move one body. Only then its damping can be implicit, as in
    /// MuJoCo.
    is_chain: bool,
    /// The lengths between which the spring does nothing.
    rest: [T; 2],
    /// The length in the reference pose.
    reference: T,
}

/// What else a tendon does at one moment.
#[derive(Clone, Debug, Default)]
struct Moment<T> {
    /// Its part of [`Tendons::pieces`].
    pieces: Range<usize>,
    /// How much more it pulls for each unit of velocity.
    damping: T,
    /// The acceleration of the length if no velocity changes. Only for those with armature.
    drift: T,
}

/// A straight part of a tendon, between two points of two bodies.
#[derive(Clone, Copy, Debug)]
struct Piece<T> {
    bodies: [usize; 2],
    /// Both points in the world.
    points: [Vec3<T>; 2],
    /// From the first to the second.
    direction: Vec3<T>,
    /// How much of the length and the force of the tendon is here: less than one behind a pulley.
    share: T,
}

/// What a tendon adds to the inertia at one moment.
#[derive(Clone, Copy, Debug)]
struct Added<T> {
    tendon: usize,
    strength: T,
    /// How easily its length changes without this, but with the tendons before it.
    mobility: T,
}

impl<T: Real> Added<T> {
    fn factor(&self) -> T {
        self.strength / (T::ONE + self.strength * self.mobility)
    }
}

/// All tendons at one moment. The memory is enough for any state.
#[derive(Clone, Debug)]
pub(crate) struct Tendons<T: Real> {
    pub motions: Vec<TendonMotion<T>>,
    fixed: Vec<Fixed<T>>,
    moments: Vec<Moment<T>>,
    /// Those of each tendon begin with the largest velocity, and have none twice.
    terms: Vec<Term<T>>,
    /// The straight parts of spatial tendons.
    pieces: Vec<Piece<T>>,
    /// Memory for cylinders that follow each other. Empty if the model has none.
    chain: Chain<T>,
    /// Those that add inertia now.
    added: Vec<Added<T>>,
    /// For each of them the accelerations that a unit force along it causes, times
    /// [`Added::factor`].
    responses: Vec<T>,
    efforts: Vec<T>,
    response: Response<T>,
}

/// How much memory the tendons of a model need.
#[derive(Clone, Copy, Debug, Default)]
struct Sizes {
    terms: usize,
    pieces: usize,
    /// The most cylinders that follow each other.
    chain: usize,
    /// How many tendons can add inertia.
    added: usize,
}

impl Sizes {
    fn of<T: Real>(model: &Model<T>, carriers: &mut Carriers) -> Self {
        let mut sizes = Self::default();
        for tendon in model.tendons() {
            let parts = &model.tendon_parts()[tendon.parts.clone()];
            if tendon.is_spatial {
                let bodies = carriers.of(model, parts).iter();
                let count: usize = bodies.map(|&own| model.bodies()[own].velocities.len()).sum();
                sizes.terms = sizes.terms.saturating_add(count);
                // Each part ends at most one.
                sizes.pieces += parts.len();
                let longest = parts.split(|part| !is_round(part)).map(<[_]>::len).max();
                sizes.chain = sizes.chain.max(longest.filter(|most| *most > 1).unwrap_or(0));
            } else {
                sizes.terms += parts.len();
            }
            let can_add = tendon.armature != T::ZERO || tendon.damping != T::ZERO;
            sizes.added += usize::from(can_add);
        }
        sizes
    }
}

fn is_round<T>(part: &TendonPart<T>) -> bool {
    matches!(part, TendonPart::Around { .. })
}

/// Finds the bodies and velocities that change the lengths of tendons.
pub(crate) struct Carriers {
    /// How many parts of the present tendon each body carries.
    counts: Vec<usize>,
    is_found: Vec<bool>,
    found: Vec<usize>,
}

impl Carriers {
    pub fn new<T: Real>(model: &Model<T>) -> Self {
        let bodies = if model.tendons().is_empty() { 0 } else { model.bodies().len() };
        Self { counts: vec![0; bodies], is_found: vec![false; bodies], found: Vec::new() }
    }

    /// Adds the velocities that change the length of a tendon, the largest first.
    pub fn add_velocities<T: Real>(
        &mut self,
        model: &Model<T>,
        tendon: usize,
        velocities: &mut Vec<usize>,
    ) {
        let tendon = &model.tendons()[tendon];
        let parts = &model.tendon_parts()[tendon.parts.clone()];
        let first = velocities.len();
        if tendon.is_spatial {
            for &body in self.of(model, parts) {
                velocities.extend(model.bodies()[body].velocities.clone().rev());
            }
        } else {
            velocities.extend(parts.iter().filter_map(|part| match part {
                TendonPart::Joint { joint, .. } => Some(model.joints()[*joint].velocity),
                _ => None,
            }));
            velocities[first..].sort_unstable_by_key(|velocity| Reverse(*velocity));
        }
    }

    /// The bodies with joints that carry some of the parts but not all, those with larger numbers
    /// first. One that carries all does not change the length.
    fn of<T: Real>(&mut self, model: &Model<T>, parts: &[TendonPart<T>]) -> &[usize] {
        let Self { counts, is_found, found } = self;
        found.clear();
        let mut all = 0;
        for part in parts {
            let (TendonPart::Site(place) | TendonPart::Around { place, .. }) = part else {
                continue;
            };
            all += 1;
            counts[place.body] += 1;
            let mut body = place.body;
            while !is_found[body] {
                is_found[body] = true;
                found.push(body);
                body = model.bodies()[body].parent;
            }
        }
        found.sort_unstable_by_key(|body| Reverse(*body));
        for &body in found.iter().filter(|body| **body != 0) {
            counts[model.bodies()[body].parent] += counts[body];
        }
        found.retain(|&body| {
            let count = std::mem::take(&mut counts[body]);
            is_found[body] = false;
            count < all && !model.bodies()[body].velocities.is_empty()
        });
        found
    }
}

/// Whether each of these bodies, those with larger numbers first, carries the ones before it.
fn are_in_line<T: Real>(model: &Model<T>, bodies: &[usize]) -> bool {
    bodies.windows(2).all(|pair| {
        let mut body = pair[0];
        while body > pair[1] {
            body = model.bodies()[body].parent;
        }
        body == pair[1]
    })
}

impl<T: Real> Tendons<T> {
    /// Memory for the tendons of this model. They have no lengths yet, see
    /// [`find_lengths`].
    pub fn new(model: &Model<T>) -> Self {
        let mut carriers = Carriers::new(model);
        let sizes = Sizes::of(model, &mut carriers);
        let count = model.tendons().len();
        let mut terms = Vec::with_capacity(sizes.terms);
        let mut fixed = Vec::with_capacity(count);
        for tendon in model.tendons() {
            let parts = &model.tendon_parts()[tendon.parts.clone()];
            let first = terms.len();
            let is_chain = if tendon.is_spatial {
                let bodies = carriers.of(model, parts);
                for &body in bodies {
                    let velocities = model.bodies()[body].velocities.clone().rev();
                    terms.extend(velocities.map(|velocity| Term { velocity, along: T::ZERO }));
                }
                are_in_line(model, bodies)
            } else {
                let joints = parts.iter().filter_map(|part| match *part {
                    TendonPart::Joint { joint, coefficient } => {
                        Some((&model.joints()[joint], coefficient))
                    }
                    _ => None,
                });
                terms.extend(
                    joints.clone().map(|(own, along)| Term { velocity: own.velocity, along }),
                );
                terms[first..].sort_unstable_by_key(|term| Reverse(term.velocity));
                let mut bodies: Vec<_> = joints.map(|(joint, _)| joint.body).collect();
                bodies.sort_unstable_by_key(|body| Reverse(*body));
                are_in_line(model, &bodies)
            };
            let rest = tendon.rest.map_or([T::ZERO; 2], |rest| [rest.lower, rest.upper]);
            let terms = first..terms.len();
            fixed.push(Fixed { terms, is_chain, rest, reference: T::ZERO });
        }
        let some = |number: usize| if sizes.added == 0 { 0 } else { number };
        let velocities = model.velocity_count();
        Self {
            motions: vec![TendonMotion::default(); count],
            fixed,
            moments: vec![Moment::default(); count],
            terms,
            pieces: Vec::with_capacity(sizes.pieces),
            chain: Chain::new(sizes.chain),
            added: Vec::with_capacity(sizes.added),
            responses: vec![T::ZERO; sizes.added * velocities],
            efforts: vec![T::ZERO; some(velocities)],
            response: Response::new(some(model.bodies().len())),
        }
    }

    /// Whether there is nothing in it. It is made for one model, and not only for its size.
    pub fn is_empty(&self) -> bool {
        self.fixed.is_empty()
    }

    /// About how many bytes [`new`](Self::new) takes.
    pub fn bytes_for(model: &Model<T>) -> usize {
        let sizes = Sizes::of(model, &mut Carriers::new(model));
        let one = size_of::<TendonMotion<T>>() + size_of::<Fixed<T>>() + size_of::<Moment<T>>();
        let each = |count: usize, size: usize| count.saturating_mul(size);
        [
            each(model.tendons().len(), one),
            each(sizes.terms, size_of::<Term<T>>()),
            each(sizes.pieces, size_of::<Piece<T>>()),
            Chain::<T>::bytes_for(sizes.chain),
            each(each(sizes.added, model.velocity_count()), size_of::<T>()),
        ]
        .into_iter()
        .fold(0, usize::saturating_add)
    }

    /// Looks at the tendons in this state, for which the motion of the bodies is known.
    #[inline(never)]
    pub fn update(
        &mut self,
        model: &Model<T>,
        state: &State<T>,
        bodies: &[BodyMotion<T>],
        links: &[Link<T>],
        axes: &[Axis<T>],
    ) {
        let Self { motions, fixed, moments, terms, pieces, chain, .. } = self;
        pieces.clear();
        let all = motions.iter_mut().zip(fixed).zip(moments).zip(model.tendons());
        for (((motion, fixed), moment), tendon) in all {
            let parts = &model.tendon_parts()[tendon.parts.clone()];
            let own = &mut terms[fixed.terms.clone()];
            let length = if tendon.is_spatial {
                let first = pieces.len();
                let length = walk(parts, bodies, chain, |piece| pieces.push(piece));
                moment.pieces = first..pieces.len();
                for term in own.iter_mut() {
                    term.along = T::ZERO;
                }
                for piece in &pieces[first..] {
                    piece.add_to(model, bodies, links, axes, own);
                }
                length
            } else {
                parts.iter().fold(T::ZERO, |length, part| match *part {
                    TendonPart::Joint { joint, coefficient } => {
                        length + coefficient * state.positions[model.joints()[joint].position]
                    }
                    _ => length,
                })
            };
            let velocity = along(own, &state.velocities);
            *motion = TendonMotion { length, velocity, force: T::ZERO };
        }
    }

    /// Calls `visit` with the number of each spatial tendon and both ends of each of its straight
    /// parts.
    pub fn visit_ways(
        &mut self,
        model: &Model<T>,
        bodies: &[BodyMotion<T>],
        mut visit: impl FnMut(usize, [Vec3<T>; 2]),
    ) {
        for (number, tendon) in model.tendons().iter().enumerate() {
            if tendon.is_spatial {
                let parts = &model.tendon_parts()[tendon.parts.clone()];
                walk(parts, bodies, &mut self.chain, |piece| visit(number, piece.points));
            }
        }
    }

    /// Adds the forces of springs and damping, and what armature needs because the directions
    /// change. Needs the result of [`update`](Self::update).
    #[inline(never)]
    pub fn add_forces(
        &mut self,
        model: &Model<T>,
        bodies: &[BodyMotion<T>],
        links: &[Link<T>],
        forces: &mut Forces<T>,
    ) {
        for (number, tendon) in model.tendons().iter().enumerate() {
            let fixed = &self.fixed[number];
            let (force, damping) = fixed.spring_and_damping(tendon, &self.motions[number]);
            let drift = if tendon.armature != T::ZERO && tendon.is_spatial {
                let pieces = &self.pieces[self.moments[number].pieces.clone()];
                pieces.iter().fold(T::ZERO, |sum, piece| sum + piece.drift(bodies, links))
            } else {
                T::ZERO
            };
            self.motions[number].force = force;
            let moment = &mut self.moments[number];
            (moment.damping, moment.drift) = (damping, drift);
            let all = force - tendon.armature * drift;
            if all != T::ZERO {
                self.push(number, all, forces);
            }
        }
    }

    /// How each velocity changes the length of a tendon.
    #[inline]
    pub fn terms(&self, tendon: usize) -> &[Term<T>] {
        &self.terms[self.fixed[tendon].terms.clone()]
    }

    /// How much longer a tendon is than in the reference pose.
    pub fn stretch(&self, tendon: usize) -> T {
        self.motions[tendon].length - self.fixed[tendon].reference
    }

    /// The energy in the spring of a tendon.
    pub fn energy(&self, tendon: usize, stiffness: T) -> T {
        let beyond = self.fixed[tendon].beyond_rest(self.motions[tendon].length);
        T::HALF * stiffness * beyond * beyond
    }

    /// Adds a force along a tendon, which is positive if it makes the tendon longer.
    // Most models have none, and then this should not be in the way of the rest.
    #[inline(never)]
    pub fn push(&self, tendon: usize, force: T, forces: &mut Forces<T>) {
        for term in self.terms(tendon) {
            forces.joints_mut()[term.velocity].force += term.along * force;
        }
    }

    /// The force that the armature of a tendon takes for these accelerations.
    pub fn inertial_force(&self, tendon: usize, armature: T, accelerations: &[T]) -> T {
        -armature * (along(self.terms(tendon), accelerations) + self.moments[tendon].drift)
    }

    /// Calls `visit` for each body that a force along a spatial tendon pushes, with the point and
    /// the force on the body there, both in world axes.
    pub fn visit_pushes(
        &self,
        tendon: usize,
        force: T,
        mut visit: impl FnMut(usize, Vec3<T>, Vec3<T>),
    ) {
        for piece in &self.pieces[self.moments[tendon].pieces.clone()] {
            let push = piece.direction * (piece.share * force);
            visit(piece.bodies[0], piece.points[0], -push);
            visit(piece.bodies[1], piece.points[1], push);
        }
    }

    /// Turns the three velocities of a ball joint from `velocity` on into the axes that are the
    /// columns of `turn`, as [`actuation::turn_balls`](crate::actuation::turn_balls) does with
    /// everything else. The transposed matrix turns them back.
    pub fn turn(&mut self, velocity: usize, turn: Mat3<T>) {
        for fixed in &self.fixed {
            let own = &mut self.terms[fixed.terms.clone()];
            let last = own.binary_search_by_key(&Reverse(velocity + 2), |t| Reverse(t.velocity));
            if let Ok(at) = last
                && let Some([z, y, x]) = own.get_mut(at..at + 3)
            {
                let turned = turn.transpose_mul(Vec3::new(x.along, y.along, z.along));
                [x.along, y.along, z.along] = turned.to_array();
            }
        }
    }

    /// Takes the inertia that tendons add into account in accelerations that are right without
    /// it.
    pub fn correct(&self, accelerations: &mut [T]) {
        correct(self, &self.added, &self.responses, accelerations);
    }

    /// How much less easily something moves because of the inertia that tendons add.
    /// `moved` gives how fast it moves for the velocities in a list.
    pub fn less_mobility(&self, moved: impl Fn(&[T]) -> T) -> T {
        self.less_mobility_from(0, moved)
    }

    fn less_mobility_from(&self, first: usize, moved: impl Fn(&[T]) -> T) -> T {
        let size = self.efforts.len();
        let all = self.added.iter().enumerate().skip(first);
        all.fold(T::ZERO, |sum, (at, added)| {
            let moved = moved(&self.responses[at * size..][..size]);
            sum + moved * moved / added.factor()
        })
    }

    /// How easily the length of a tendon changes, if it is `alone` without the inertia that
    /// tendons add.
    pub fn mobility(&self, tendon: usize, alone: T) -> T {
        let terms = self.terms(tendon);
        let moved = |velocities: &[T]| along(terms, velocities);
        match self.added.iter().position(|added| added.tendon == tendon) {
            // The difference of two large numbers would be less exact.
            Some(at) => {
                let Added { strength, mobility, .. } = self.added[at];
                let own = mobility / (T::ONE + strength * mobility);
                own - self.less_mobility_from(at + 1, moved)
            }
            None => alone - self.less_mobility(moved),
        }
    }
}

/// What [`Tendons::correct`] does, for the first tendons in `added`.
fn correct<T: Real>(
    tendons: &Tendons<T>,
    added: &[Added<T>],
    responses: &[T],
    accelerations: &mut [T],
) {
    let size = accelerations.len();
    for (at, added) in added.iter().enumerate() {
        let change = along(tendons.terms(added.tendon), accelerations);
        for (own, response) in accelerations.iter_mut().zip(&responses[at * size..]) {
            *own -= *response * change;
        }
    }
}

/// How fast a number changes for these velocities.
fn along<T: Real>(terms: &[Term<T>], velocities: &[T]) -> T {
    terms.iter().fold(T::ZERO, |sum, term| sum + term.along * velocities[term.velocity])
}

/// Corrects the accelerations in the workspace for the armature of tendons, and for their
/// damping over `time` if that is implicit. They must come from [`tree::solve`] with the same
/// time. [`Tendons::correct`] then does the same with others.
///
/// The formula is that of Sherman and Morrison, see
/// [`actuation::solve_chains`](crate::actuation::solve_chains).
#[inline(never)]
pub(crate) fn solve_added<T: Real>(model: &Model<T>, workspace: &mut Workspace<T>, time: T) {
    let Workspace { bodies, links, axes, added, accelerations, tendons, .. } = workspace;
    tendons.added.clear();
    for (number, tendon) in model.tendons().iter().enumerate() {
        let mut strength = tendon.armature;
        if tendons.fixed[number].is_chain {
            strength += time * tendons.moments[number].damping;
        }
        // Not a number if this simulation has just failed. Then even a tendon without damping gets
        // here, for which there is no memory.
        let adds_inertia = strength > T::ZERO;
        if !adds_inertia || tendons.terms(number).is_empty() {
            continue;
        }
        // They leave the struct for a moment, so that the rest can be read meanwhile.
        let mut efforts = std::mem::take(&mut tendons.efforts);
        let mut responses = std::mem::take(&mut tendons.responses);
        let (before, rest) = responses.split_at_mut(tendons.added.len() * efforts.len());
        let own = &mut rest[..efforts.len()];
        for term in tendons.terms(number) {
            efforts[term.velocity] = term.along;
        }
        tendons.response.solve(model, bodies, links, axes, added, time, &efforts, own);
        efforts.fill(T::ZERO);
        correct(tendons, &tendons.added, before, own);
        let mobility = along(tendons.terms(number), own);
        let new = Added { tendon: number, strength, mobility };
        let change = along(tendons.terms(number), accelerations);
        for (response, acceleration) in own.iter_mut().zip(accelerations.iter_mut()) {
            *response *= new.factor();
            *acceleration -= *response * change;
        }
        (tendons.efforts, tendons.responses) = (efforts, responses);
        tendons.added.push(new);
    }
}

/// Finds the lengths of all tendons in the reference pose, and those at which their springs rest.
/// Only for new memory, which it uses.
pub(crate) fn find_lengths<T: Real>(model: &Model<T>, workspace: &mut Workspace<T>) {
    if model.tendons().is_empty() {
        return;
    }
    let mut state = State::new(model);
    let mut lengths_at = |positions: &[T]| {
        state.positions.copy_from_slice(positions);
        kinematics::tree(model, &state, workspace);
        let Workspace { bodies, links, axes, tendons, .. } = &mut *workspace;
        tendons.update(model, &state, bodies, links, axes);
        tendons.motions.iter().map(|motion| motion.length).collect::<Vec<_>>()
    };
    let reference = lengths_at(model.reference_positions());
    let rest = lengths_at(model.spring_positions());
    let lengths = reference.into_iter().zip(rest);
    for ((own, tendon), (reference, rest)) in
        workspace.tendons.fixed.iter_mut().zip(model.tendons()).zip(lengths)
    {
        own.reference = reference;
        if tendon.rest.is_none() {
            own.rest = [rest; 2];
        }
    }
}

impl<T: Real> Fixed<T> {
    /// How much the spring is stretched, or how much it is pushed together below zero.
    fn beyond_rest(&self, length: T) -> T {
        let [lower, upper] = self.rest;
        if length > upper {
            length - upper
        } else if length < lower {
            length - lower
        } else {
            T::ZERO
        }
    }

    /// The force of the spring and the damping, and how much more it pulls for each unit of
    /// velocity.
    fn spring_and_damping(&self, tendon: &Tendon<T>, motion: &TendonMotion<T>) -> (T, T) {
        let beyond = self.beyond_rest(motion.length);
        let (spring, damper) = (tendon.stiffness * beyond, tendon.damping * motion.velocity);
        let is_cable = tendon.is_spatial && self.rest[0] == T::ZERO && self.rest[1] > T::ZERO;
        if !is_cable {
            return (-(spring + damper), tendon.damping);
        }
        // A cable only pulls. A strong damper changes what the spring does by at most as much if
        // the cable gets shorter, and by twice as much if it gets longer.
        let is_tight = beyond > T::ZERO && spring > T::ZERO;
        if !is_tight {
            return (T::ZERO, T::ZERO);
        }
        let most = if damper > T::ZERO { T::TWO } else { T::ONE };
        let ratio = damper / spring / most;
        // There the limit is reached, and the square can still be a number in 32 bit.
        if ratio.abs() >= T::from_f64(1e8) {
            let pull = if damper > T::ZERO { spring * (T::ONE + T::TWO) } else { T::ZERO };
            return (-pull, T::ZERO);
        }
        let square = T::ONE / (T::ONE + ratio * ratio);
        let root = square.sqrt();
        let share = ratio * root;
        let pull = if damper > T::ZERO {
            spring * (T::ONE + T::TWO * share)
        } else {
            // This is 1 + share without the difference of two numbers that are almost the same.
            spring * (square / (T::ONE - share))
        };
        (-pull, square * root * tendon.damping)
    }
}

impl<T: Real> Piece<T> {
    fn new([first, second]: [(usize, Vec3<T>); 2], direction: Vec3<T>, share: T) -> Self {
        Self { bodies: [first.0, second.0], points: [first.1, second.1], direction, share }
    }

    /// Adds how each velocity changes its length, times its share. `terms` must have all
    /// velocities that do.
    fn add_to(
        &self,
        model: &Model<T>,
        bodies: &[BodyMotion<T>],
        links: &[Link<T>],
        axes: &[Axis<T>],
        terms: &mut [Term<T>],
    ) {
        let [mut first, mut second] = [0, 1].map(|end| {
            let (body, share) = (self.bodies[end], if end == 0 { -self.share } else { self.share });
            let pose = &bodies[body].pose;
            let force = pose.rotation.transpose_mul(self.direction * share);
            (body, SpatialForce::at_point(force, pose.point_to_child(self.points[end])))
        });
        let mut terms = terms.iter_mut();
        let mut add = |velocity: usize, along: T| {
            if let Some(term) = terms.find(|term| term.velocity == velocity) {
                term.along += along;
            }
        };
        // What carries both ends does not change the length.
        while first.0 != second.0 {
            let end = if first.0 > second.0 { &mut first } else { &mut second };
            let (number, force) = *end;
            let body = &model.bodies()[number];
            let free = matches!(
                model.joints()[body.joints.clone()].first(),
                Some(joint) if joint.kind == JointKind::Free
            );
            if free {
                let efforts = tree::free_efforts(force, bodies[number].pose.rotation);
                for (velocity, effort) in body.velocities.clone().zip(efforts).rev() {
                    add(velocity, effort);
                }
            } else {
                for velocity in body.velocities.clone().rev() {
                    add(velocity, axes[velocity].motion.dot(force));
                }
            }
            *end = (body.parent, links[number].frame.force_to_parent(force));
        }
    }

    /// The acceleration of its length if no velocity changes, times its share. Both bodies have
    /// the acceleration of gravity besides, which falls out.
    fn drift(&self, bodies: &[BodyMotion<T>], links: &[Link<T>]) -> T {
        let motion = [0, 1].map(|end| {
            let BodyMotion { pose, velocity } = &bodies[self.bodies[end]];
            let point = pose.point_to_child(self.points[end]);
            let speed = velocity.at_point(point);
            let rest = links[self.bodies[end]].rest.at_point(point);
            (pose.rotation * speed, pose.rotation * (rest + velocity.angular.cross(speed)))
        });
        let [(first, first_drift), (second, second_drift)] = motion;
        let length = (self.points[1] - self.points[0]).norm();
        let speed = second - first;
        let across = speed - self.direction * speed.dot(self.direction);
        let turning =
            if length > T::from_f64(MINIMUM) { across.dot(across) / length } else { T::ZERO };
        (self.direction.dot(second_drift - first_drift) + turning) * self.share
    }
}

/// Goes along a spatial tendon and calls `visit` for each straight piece. Returns the length.
fn walk<T: Real>(
    parts: &[TendonPart<T>],
    bodies: &[BodyMotion<T>],
    chain: &mut Chain<T>,
    mut visit: impl FnMut(Piece<T>),
) -> T {
    let point = |place: &Mount<T>| {
        (place.body, bodies[place.body].pose.point_to_parent(place.frame.position))
    };
    let (mut length, mut share) = (T::ZERO, T::ONE);
    // The place before, or nothing at the start of a branch.
    let mut last = None;
    let mut left = parts;
    while let [part, after @ ..] = left {
        left = after;
        match part {
            TendonPart::Joint { .. } => {}
            TendonPart::Pulley { divisor } => (share, last) = (T::ONE / *divisor, None),
            TendonPart::Site(place) => {
                let to = point(place);
                if let Some(from) = last {
                    length += straight([from, to], share, &mut visit);
                }
                last = Some(to);
            }
            TendonPart::Around { place, radius, drum, side } => {
                let others = after.iter().take_while(|part| is_round(part)).count();
                let (run, [TendonPart::Site(end), after @ ..]) =
                    (&parts[parts.len() - left.len() - 1..][..=others], &after[others..])
                else {
                    // The builder makes sure that a place comes after it.
                    return length;
                };
                left = after;
                let to = point(end);
                let Some(from) = last.replace(to) else { continue };
                if others > 0 {
                    length += around_all(run, [from, to], share, bodies, chain, &mut visit);
                    continue;
                }
                let drum_pose = bodies[place.body].pose * place.frame;
                let side = side.as_ref().map(|side| point(side).1);
                let ends = [from.1, to.1];
                let Some(wrap) = wrap::around(ends, &drum_pose, *radius, *drum, side) else {
                    length += straight([from, to], share, &mut visit);
                    continue;
                };
                let [start, stop] = wrap.points.map(|point| (place.body, point));
                length += straight([from, start], share, &mut visit)
                    + wrap.length * share
                    + straight([stop, to], share, &mut visit);
            }
        }
    }
    length
}

/// Visits the piece from one point to another one, and returns its length times its share.
fn straight<T: Real>(ends: [(usize, Vec3<T>); 2], share: T, visit: &mut impl FnMut(Piece<T>)) -> T {
    let way = ends[1].1 - ends[0].1;
    let length = way.norm();
    let direction = if length < T::from_f64(MINIMUM) {
        // There is none, but without one a limit could never push both points apart. MuJoCo also
        // takes this one.
        Vec3::new(T::ONE, T::ZERO, T::ZERO)
    } else {
        way * (T::ONE / length)
    };
    visit(Piece::new(ends, direction, share));
    length * share
}

/// The way around several cylinders in a row. Adapted from `tendonChain` in
/// `engine_core_smooth.c`.
fn around_all<T: Real>(
    run: &[TendonPart<T>],
    [from, to]: [(usize, Vec3<T>); 2],
    share: T,
    bodies: &[BodyMotion<T>],
    chain: &mut Chain<T>,
    visit: &mut impl FnMut(Piece<T>),
) -> T {
    let in_world = |place: &Mount<T>| bodies[place.body].pose * place.frame;
    let round = |part: &TendonPart<T>| match *part {
        TendonPart::Around { place, radius, side, .. } => Some((place, radius, side)),
        _ => None,
    };
    let Some((first, ..)) = run.first().and_then(round) else { return T::ZERO };
    // All circles are in the plane across the first cylinder.
    let plane = in_world(&first);
    let flat = |point: Vec3<T>| {
        let Vec3 { x, y, .. } = plane.point_to_child(point);
        [x, y]
    };
    chain.circles.clear();
    chain.circles.extend(run.iter().filter_map(round).map(|(place, radius, side)| {
        let center = flat(in_world(&place).position);
        // The builder asks for a side.
        let side = side.map_or(center, |side| flat(in_world(&side).position));
        Circle::new(center, radius, side)
    }));
    chain.pull_tight([flat(from.1), flat(to.1)]);

    // Along the axes it goes on evenly.
    let straight = chain.legs.iter().fold(T::ZERO, |sum, leg| sum + leg.length());
    let length = chain.arcs.iter().fold(straight, |sum, arc| sum + arc.length);
    let [start, end] = [from, to].map(|(_, point)| plane.point_to_child(point).z);
    let slope = if length > T::from_f64(MINIMUM) { (end - start) / length } else { T::ZERO };
    let steep = (T::ONE + slope * slope).sqrt();
    let (mut passed, mut body) = (T::ZERO, from.0);
    for (at, leg) in chain.legs.iter().enumerate() {
        let arc = chain.arcs.get(at);
        let next = arc.map_or(Some(to.0), |arc| round(&run[arc.circle]).map(|(own, ..)| own.body));
        let next = next.unwrap_or(0);
        let [x, y] = leg.direction();
        let direction = plane.rotation * Vec3::new(x, y, slope) * (T::ONE / steep);
        let mut lift = |[x, y]: [T; 2], more: T| {
            passed += more;
            plane.point_to_parent(Vec3::new(x, y, start + slope * passed))
        };
        let points = [lift(leg.points[0], T::ZERO), lift(leg.points[1], leg.length())];
        visit(Piece::new([(body, points[0]), (next, points[1])], direction, share));
        passed += arc.map_or(T::ZERO, |arc| arc.length);
        body = next;
    }
    length * steep * share
}

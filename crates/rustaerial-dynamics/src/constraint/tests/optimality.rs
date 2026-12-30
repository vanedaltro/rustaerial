//! The solver against the conditions that tell the right result from all others, on
//! random problems. The contacts are made up, so nothing here depends on how they are
//! found: any two bodies touch anywhere and in any direction.
//!
//! With the error `e = J a - r` and the regularisation `R`, forces `f` belong to the
//! accelerations `a` if and only if
//!
//! - `M (a - a0) = J' f`,
//! - `f` is in the cone of forces that are allowed,
//! - `e + R f` is in the opposite cone: it makes a right angle or less with all of them,
//! - and one with `f` itself.
//!
//! ("Constraint model" in the chapter "Computation" of MuJoCo's documentation.)

use rustaerial_math::{Quat, Random, Real, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, Cone, ContactParameters, Dimensions, FrictionLoss, JointKind, JointSpec,
    Limit, MassProperties, Model, ModelBuilder, PairSpec, Range, ShapeSpec, Softness, Solid,
    Stages, State,
};

use crate::collision::Contact;
use crate::constraint::cost::relative_velocity;
use crate::constraint::{prepare, solve};
use crate::forward::Implicit;
use crate::{Workspace, forward, kinematics, tree};

/// How wild the numbers of a problem are.
#[derive(Clone, Copy, Debug)]
struct Kind {
    /// The masses differ by up to ten to this power.
    masses: f64,
    /// Whether some contacts are there twice, and more contacts than velocities.
    is_redundant: bool,
    /// Whether some directions have no friction.
    is_slippery: bool,
    /// The largest impedance. The closer to one, the harder is a constraint.
    impedance: f64,
}

/// The numbers of common models.
const TAME: Kind = Kind { masses: 1.0, is_redundant: false, is_slippery: false, impedance: 0.95 };
/// The worst of everything that MuJoCo allows.
const WILD: Kind = Kind { masses: 6.0, is_redundant: true, is_slippery: true, impedance: 0.9999 };
const CONES: [Cone; 2] = [Cone::Pyramidal, Cone::Elliptic];

struct Dice(Random);

impl Dice {
    fn new(case: u32) -> Self {
        Self(Random::new(5, case, 0, 0))
    }

    fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.0.uniform::<f64>()
    }

    /// Ten to a power between these.
    fn power(&mut self, low: f64, high: f64) -> f64 {
        10_f64.powf(self.between(low, high))
    }

    fn pick(&mut self, count: usize) -> usize {
        self.0.bits() as usize % count
    }

    fn vector(&mut self, size: f64) -> Vec3<f64> {
        Vec3::from_array([0; 3].map(|_| self.between(-size, size)))
    }

    fn attitude(&mut self) -> Quat<f64> {
        Quat::from_rotation_vector(self.vector(1.7))
    }

    fn softness(&mut self, kind: Kind) -> Softness<f64> {
        let end = self.between(0.5, kind.impedance);
        Softness {
            reference: if self.pick(3) == 0 {
                [-self.power(1.0, 4.0), -self.power(0.0, 2.0)]
            } else {
                [self.power(-2.3, -1.0), self.between(0.3, 1.5)]
            },
            impedance: [self.between(0.3, end), end, 0.01, self.between(0.2, 0.8), 2.0],
        }
    }
}

/// A few trees of bodies with all kinds of joints, of which many pairs can touch.
fn random_model(case: u32, kind: Kind, cone: Cone) -> ModelBuilder {
    let mut dice = Dice::new(case);
    let mut builder = ModelBuilder::new();
    let options = &mut builder.options.constraints;
    options.cone = cone;
    options.friction_ratio = dice.power(-1.0, 1.0);
    options.contact_capacity = Some(64);
    let mut handles = vec![BodyHandle::WORLD];
    for number in 0..2 + dice.pick(5) {
        let mass = dice.power(-kind.masses / 2.0, kind.masses / 2.0);
        let size = 0.1 * mass.cbrt();
        let parent = handles[dice.pick(handles.len())];
        let joint_kind = match dice.pick(4) {
            0 => JointKind::Hinge,
            1 => JointKind::Slide,
            2 => JointKind::Ball,
            _ if parent == BodyHandle::WORLD => JointKind::Free,
            _ => JointKind::Hinge,
        };
        let is_free = joint_kind == JointKind::Free;
        // Each velocity feels the inertia of its body, so this holds it now and then.
        let force =
            if dice.pick(2) == 0 { dice.power(-1.0, 1.0) * mass * size * size } else { 0.0 };
        let limit = Limit {
            softness: dice.softness(kind),
            ..Limit::new(Range { lower: -dice.between(0.0, 0.5), upper: dice.between(0.1, 0.5) })
        };
        let joint = JointSpec {
            kind: joint_kind,
            axis: dice.vector(1.0),
            anchor: if is_free { Vec3::ZERO } else { dice.vector(size) },
            damping: if dice.pick(2) == 0 { dice.power(-3.0, -1.0) * mass * size } else { 0.0 },
            armature: if dice.pick(4) == 0 { 0.1 * mass * size * size } else { 0.0 },
            limit: (!is_free && dice.pick(2) == 0).then_some(limit),
            friction_loss: FrictionLoss { force, softness: dice.softness(kind) },
            ..JointSpec::default()
        };
        let body = builder.add_body(
            parent,
            BodySpec {
                position: dice.vector(0.3),
                mass: MassProperties {
                    mass,
                    center: dice.vector(0.3 * size),
                    principal: Vec3::new(1.0, 1.3, 1.7) * (0.4 * mass * size * size),
                    attitude: dice.attitude(),
                },
                joints: vec![joint],
                ..BodySpec::default()
            },
        );
        assert_eq!(handles.len(), number + 1);
        handles.push(body);
    }
    // They only stand for their bodies, and touch what the test wants. Two boxes can have
    // several contacts.
    let solid = Solid::Box { half_lengths: Vec3::splat(1e-3) };
    let shapes: Vec<_> = handles
        .iter()
        .map(|&body| {
            let shape = ShapeSpec { body, solid, collision_type: 0, ..ShapeSpec::default() };
            builder.add_shape(ShapeSpec { collision_affinity: 0, ..shape })
        })
        .collect();
    let all =
        [Dimensions::Frictionless, Dimensions::Sliding, Dimensions::Spinning, Dimensions::Rolling];
    for (index, &first) in shapes.iter().enumerate() {
        for &second in &shapes[index + 1..] {
            let mut friction = [0.0; 5];
            for (axis, own) in friction.iter_mut().enumerate() {
                if !kind.is_slippery || dice.pick(5) > 0 {
                    *own = dice.power(-2.0, 0.3) * if axis < 2 { 1.0 } else { 0.02 };
                }
            }
            let parameters = ContactParameters {
                dimensions: all[dice.pick(4)],
                friction,
                softness: dice.softness(kind),
                margin: 0.002,
                ..PairSpec::default().parameters
            };
            builder.add_pair(PairSpec { name: String::new(), shapes: [first, second], parameters });
        }
    }
    builder
}

/// Everything up to the result of the solver, with contacts that are made up.
fn solve_random<T: Real>(model: &Model<T>, case: u32, kind: Kind) -> (State<T>, Workspace<T>) {
    let mut dice = Dice::new(case + 1_000_000);
    let mut state = State::new(model);
    let mut workspace = Workspace::new(model);
    for joint in model.joints() {
        let numbers = &mut state.positions[joint.position..];
        match joint.kind {
            JointKind::Hinge | JointKind::Slide => {
                numbers[0] = T::from_f64(dice.between(-0.6, 0.6));
            }
            JointKind::Ball => write(numbers, &dice.attitude().to_array()),
            JointKind::Free => {
                write(numbers, &dice.vector(0.3).to_array());
                write(&mut numbers[3..], &dice.attitude().to_array());
            }
        }
    }
    for velocity in &mut state.velocities {
        *velocity = T::from_f64(dice.between(-1.0, 1.0));
    }
    // This gives the forces that do not come from constraints. The boxes are too small to
    // touch.
    forward(model, &Stages::new(), &state, &mut workspace).unwrap();
    kinematics::tree(model, &state, &mut workspace);
    let mut contacts: Vec<Contact<T>> = Vec::new();
    for _ in 0..if kind.is_redundant { 4 + dice.pick(20) } else { 1 + dice.pick(4) } {
        if kind.is_redundant && !contacts.is_empty() && dice.pick(4) == 0 {
            contacts.push(contacts[0]);
            continue;
        }
        let pair = dice.pick(model.shape_pairs().len());
        let shapes = model.shape_pairs()[pair].shapes;
        contacts.push(Contact {
            pair,
            shapes,
            bodies: shapes.map(|shape| model.shapes()[shape].body),
            distance: T::from_f64(dice.between(-0.01, 0.003)),
            position: dice.vector(0.3).cast(),
            frame: dice.attitude().cast().to_matrix(),
            force: [T::ZERO; 6],
        });
    }
    contacts.truncate(model.contact_capacity());
    workspace.contacts.found = contacts;
    prepare(model, &state, &mut workspace);
    tree::solve(model, &state, &mut workspace, Implicit::NONE);
    solve(model, &state, &mut workspace);
    (state, workspace)
}

fn write<T: Real>(to: &mut [T], from: &[f64]) {
    for (to, from) in to.iter_mut().zip(from) {
        *to = T::from_f64(*from);
    }
}

/// The largest violation of each condition, in the order of the text above. Each is
/// relative to the numbers that it is made of.
fn violations(workspace: &Workspace<f64>, cone: Cone) -> [f64; 4] {
    let constraints = &workspace.constraints;
    let mut worst = [0.0_f64; 4];
    let mut note = |which: usize, value: f64, size: f64| {
        assert!(value.is_finite() && size.is_finite());
        worst[which] = worst[which].max(value / size.max(1e-300));
    };
    let memory = &constraints.memory;
    for (index, (gradient, noise)) in memory.gradient.iter().zip(&memory.noise).enumerate() {
        let mass = memory.mass[memory.layout.at(index, index)];
        let motion = workspace.accelerations[index].abs() + constraints.accelerations[index].abs();
        note(0, gradient.abs(), noise + mass * motion);
    }
    for (row, [error, _]) in constraints.rows.iter().zip(&memory.rows) {
        let force = row.respond(*error).force;
        let (error, soft) = (*error, force / row.stiffness);
        let left = error + soft;
        let size = error.abs() + soft.abs();
        if let Some(most) = row.most {
            note(1, force.abs() - most, most);
            // What is left works against the largest force, or there is nothing left.
            note(3, left.abs() * most + left * force, size * most);
        } else {
            note(1, -force, force.abs());
            note(2, -left, size);
            note(3, (left * force).abs(), size * force.abs());
        }
    }
    for (block, [error, _]) in constraints.blocks.iter().zip(&memory.blocks) {
        let force = block.respond(error).force;
        let axes = block.dimensions;
        let friction = &block.friction[..axes - 1];
        let size = error[..axes].iter().map(|own| own.abs()).sum::<f64>();
        if cone == Cone::Elliptic || axes == 1 {
            let left: Vec<_> =
                (0..axes).map(|axis| error[axis] + force[axis] / block.stiffness[axis]).collect();
            let used = friction.iter().zip(&force[1..]).map(|(mu, f)| (f / mu).powi(2));
            note(1, used.sum::<f64>().sqrt() - force[0], force[0]);
            // The opposite cone has the inverse friction.
            let across = friction.iter().zip(&left[1..]).map(|(mu, own)| (mu * own).powi(2));
            note(2, across.sum::<f64>().sqrt() - left[0], size);
            let work: f64 = left.iter().zip(&force).map(|(own, force)| own * force).sum();
            note(3, work.abs(), size * force[0]);
        } else {
            // The forces along the edges follow from the errors there. Together they must
            // be the force of the contact.
            let mut sum = vec![0.0; axes];
            for axis in 1..axes {
                for mu in [friction[axis - 1], -friction[axis - 1]] {
                    let along = error[0] + mu * error[axis];
                    let push = (-block.stiffness[0] * along).max(0.0);
                    sum[0] += push;
                    sum[axis] += mu * push;
                }
            }
            let used = friction.iter().zip(&force[1..]).map(|(mu, f)| (f / mu).abs());
            note(1, used.sum::<f64>() - force[0], force[0]);
            for (sum, own) in sum.iter().zip(&force) {
                note(3, (sum - own).abs(), force[0]);
            }
        }
    }
    worst
}

#[test]
fn random_problems_fulfil_the_conditions_of_the_optimum() {
    for (kind, cone) in [TAME, WILD].into_iter().flat_map(|kind| CONES.map(|cone| (kind, cone))) {
        let (mut iterations, mut acting) = (0, 0);
        for case in 0..1000 {
            let model = random_model(case, kind, cone).build::<f64>().unwrap();
            let (_, workspace) = solve_random(&model, case, kind);
            let report = workspace.solver();
            assert!(report.has_converged, "{kind:?} {cone:?} {case}: {report:?}");
            iterations += report.iterations;
            acting += workspace.constraints.rows.len() + workspace.constraints.blocks.len();
            // The first one says how exact the accelerations are. The search ends when the
            // error is below 1e-8, and its last step makes it much smaller. But friction
            // of 1e-5 makes the edges of a pyramid 1e10 times harder than the contact, and
            // with masses that differ by 1e6 the equations of a step lose all digits but
            // a few. The others hold for all forces that the cost gives, up to rounding.
            let is_too_hard = kind.is_slippery && cone == Cone::Pyramidal;
            let most = if is_too_hard { 1e-3 } else { 1e-8 };
            let [motion, others @ ..] = violations(&workspace, cone);
            let title = format!("{kind:?} {cone:?} {case}: {motion:e} {others:?}");
            assert!(motion < most && others.iter().all(|own| *own < 1e-14), "{title}");
        }
        assert!(acting > 5000 && iterations < 9000, "{kind:?} {cone:?}: {acting} {iterations}");
    }
}

/// The error of the accelerations in 32 bit, relative to the largest, and whether the
/// search came to its end.
fn errors_in_32_bit(kind: Kind, cone: Cone) -> Vec<(f64, bool)> {
    let compare = |case| {
        let builder = random_model(case, kind, cone);
        let (_, exact) = solve_random(&builder.build::<f64>().unwrap(), case, kind);
        let (_, rounded) = solve_random(&builder.build::<f32>().unwrap(), case, kind);
        let exact = &exact.constraints.accelerations;
        let numbers = exact.iter().zip(&rounded.constraints.accelerations);
        let size = exact.iter().fold(1.0, |most: f64, own| most.max(own.abs()));
        let error = numbers.map(|(a, b)| (a - f64::from(*b)).abs() / size).fold(0.0, f64::max);
        assert!(error.is_finite(), "{kind:?} {cone:?} {case}");
        for force in
            rounded.constraints.blocks.iter().map(|b| rounded.contacts.found[b.contact].force)
        {
            assert!(force[0] >= 0.0 && force.iter().all(|own| own.is_finite()), "{force:?}");
        }
        (error, rounded.solver().has_converged)
    };
    let mut errors: Vec<_> = (0..1000).map(compare).collect();
    errors.sort_by(|a, b| a.0.total_cmp(&b.0));
    errors
}

/// How many of these problems the solver may leave open is as important as the errors: it
/// must not claim more than it found. A cone that is a pyramid makes a contact with little
/// friction so hard that 32 bit cannot fulfil the equations as well as the solver wants.
/// Then it says that it did not succeed, although most of these results are still good.
#[test]
fn random_problems_in_32_bit() {
    let open = |errors: &[(f64, bool)]| errors.iter().filter(|own| !own.1).count();
    for (cone, most_open) in [(Cone::Elliptic, 0), (Cone::Pyramidal, 3)] {
        let errors = errors_in_32_bit(TAME, cone);
        assert!(errors[500].0 < 1e-6 && errors[990].0 < 1e-4 && errors[999].0 < 1e-3, "{cone:?}");
        assert!(open(&errors) <= most_open, "{cone:?} {}", open(&errors));
    }
    // Masses that differ by a million, and almost rigid contacts that work against each
    // other: here 32 bit are not enough for every problem. But none ends in numbers that
    // are not finite, and most are still right.
    for (cone, middle, most, most_open) in
        [(Cone::Elliptic, 1e-6, 1e-5, 10), (Cone::Pyramidal, 1e-5, 1e-2, 40)]
    {
        let errors = errors_in_32_bit(WILD, cone);
        assert!(errors[500].0 < middle && errors[850].0 < most, "{cone:?}");
        assert!(open(&errors) <= most_open, "{cone:?} {}", open(&errors));
    }
}

/// The search ends whatever the numbers are, and says when it did not succeed.
#[test]
fn a_search_that_cannot_succeed_ends_and_says_so() {
    for cone in CONES {
        let mut builder = random_model(7, WILD, cone);
        builder.options.constraints.iterations = 1;
        let model = builder.build::<f64>().unwrap();
        let open = (0..100).filter(|&case| {
            let (_, workspace) = solve_random(&model, case, WILD);
            let report = workspace.solver();
            assert!(report.iterations <= 1);
            // Whatever is found, no contact pulls.
            assert!(workspace.contacts.found.iter().all(|contact| contact.force[0] >= 0.0));
            !report.has_converged
        });
        assert!(open.count() > 20);

        // Too large for 32 bit, or no number at all.
        let model = random_model(7, WILD, cone).build::<f32>().unwrap();
        for speed in [1e15, 1e30, f32::INFINITY, f32::NAN] {
            let (mut state, mut workspace) = solve_random(&model, 0, WILD);
            state.velocities.fill(speed);
            let contacts = workspace.contacts.found.clone();
            forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
            workspace.contacts.found = contacts;
            kinematics::tree(&model, &state, &mut workspace);
            prepare(&model, &state, &mut workspace);
            tree::solve(&model, &state, &mut workspace, Implicit::NONE);
            solve(&model, &state, &mut workspace);
            let accelerations = &workspace.constraints.accelerations;
            let is_finite = accelerations.iter().all(|own| own.is_finite());
            assert!(is_finite || !workspace.solver().has_converged, "{speed}");
        }
    }
}

/// The columns of a contact, times the velocities, give how fast its shapes move against
/// each other. The motion of the bodies gives that too.
#[test]
fn the_jacobian_gives_the_velocity_of_a_contact() {
    for case in 0..200 {
        let model = random_model(case, TAME, Cone::Elliptic).build::<f64>().unwrap();
        let (state, workspace) = solve_random(&model, case, TAME);
        for block in &workspace.constraints.blocks {
            let contact = &workspace.contacts.found[block.contact];
            let expected = relative_velocity(contact, workspace.bodies());
            let mut sum = [0.0; 6];
            for column in &workspace.constraints.memory.columns[block.columns.clone()] {
                for (sum, motion) in sum.iter_mut().zip(column.motion) {
                    *sum += motion * state.velocities[column.velocity];
                }
            }
            for (own, expected) in sum.iter().zip(expected) {
                assert!((own - expected).abs() < 1e-13, "{case}: {own} {expected}");
            }
        }
    }
}

/// The articulated-body algorithm finds accelerations without a mass matrix. This matrix
/// must turn them back into the forces.
#[test]
fn the_mass_matrix_fits_the_accelerations() {
    for case in 0..200 {
        let model = random_model(case, TAME, Cone::Elliptic).build::<f64>().unwrap();
        let (mut state, mut workspace) = solve_random(&model, case, TAME);
        let memory = workspace.constraints.memory.clone();
        let count = model.velocity_count();
        let before = workspace.accelerations.clone();
        for pushed in 0..count {
            state.joint_forces[pushed] = 1.0;
            forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
            kinematics::tree(&model, &state, &mut workspace);
            tree::solve(&model, &state, &mut workspace, Implicit::NONE);
            state.joint_forces[pushed] = 0.0;
            let numbers = workspace.accelerations.iter().zip(&before);
            let caused: Vec<_> = numbers.map(|(after, before)| after - before).collect();
            let (mut forces, mut sizes) = (vec![0.0; count], vec![0.0; count]);
            memory.multiply_by_mass(&caused, &mut forces, &mut sizes);
            for (index, force) in forces.iter().enumerate() {
                let expected = if index == pushed { 1.0 } else { 0.0 };
                let rounding = 1e-10 * (1.0 + sizes[index]);
                assert!((force - expected).abs() < rounding, "{case}: {force} {expected}");
            }
        }
    }
}

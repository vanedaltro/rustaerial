//! Turns a compiled model of a free body with a tree of hinges into a kernel.
//!
//! Nothing in the shaders belongs to one model: the bodies, their parents, hinges and actuators
//! come as numbers in the uniform buffer, and their counts and the order of the passes as text
//! that is generated here.

use std::fmt::Write;
use std::path::Path;

use rustaerial::load_file;
use rustaerial::math::{SpatialForce, Vec3};
use rustaerial::model::{
    Actuator, BodyHandle, BodySpec, Dynamics, Integrator, JointKind, JointSpec, MassProperties,
    Model, ModelBuilder, Target,
};

use crate::Fault;
use crate::batch::{Kernel, Tuning};

/// What the shader stands for "no limit".
const HUGE: f32 = 3e38;

/// The private memory of an invocation that every implementation of WGSL supports, in bytes
/// (section 2.4 of the specification). More may work, but nothing says so beforehand.
pub const PRIVATE_LIMIT: usize = 8192;

/// How the accelerations are found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Solver {
    /// The articulated-body algorithm, as on the CPU. Its work grows with the number of bodies.
    Articulated,
    /// Composite inertias and a factorised mass matrix, as in MuJoCo. Simpler steps, but a matrix
    /// whose size grows with the square of the number of bodies.
    Composite,
}

/// How a kernel is made. The results differ only by rounding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Way {
    pub solver: Solver,
    /// Whether the text has one call for each body instead of a loop over them. The compiler then
    /// knows the place of every number.
    pub is_unrolled: bool,
}

impl Way {
    /// The usual one: the method of the CPU, so that differences are only rounding. The other
    /// solver is about as fast for ten bodies and faster for more. Unrolled is slower for both
    /// (`tree-settings`).
    pub const USUAL: Self = Self { solver: Solver::Articulated, is_unrolled: false };
    pub const ALL: [Self; 4] = [
        Self { solver: Solver::Articulated, is_unrolled: false },
        Self { solver: Solver::Articulated, is_unrolled: true },
        Self { solver: Solver::Composite, is_unrolled: false },
        Self { solver: Solver::Composite, is_unrolled: true },
    ];
}

/// The usual kernel for this model.
///
/// # Errors
///
/// Lists everything in the model that the kernel does not simulate, instead of leaving it out.
pub fn kernel(model: &Model<f32>, tuning: Tuning) -> Result<Kernel, String> {
    kernel_in(model, tuning, Way::USUAL)
}

/// The kernel for this model, made in this way.
///
/// # Errors
///
/// As [`kernel`].
pub fn kernel_in(model: &Model<f32>, tuning: Tuning, way: Way) -> Result<Kernel, String> {
    let problems = problems(model);
    if !problems.is_empty() {
        return Err(format!("the kernel cannot simulate: {}", problems.join(", ")));
    }
    // Without the world.
    let bodies = model.bodies().len() - 1;
    let needed = private_bytes(bodies, model.actuators().len(), way.solver);
    if needed > PRIVATE_LIMIT {
        return Err(format!(
            "{bodies} bodies need {needed} bytes of private memory, and only {PRIVATE_LIMIT} are \
             sure to be there"
        ));
    }
    let is_implicit = model.options().integrator == Integrator::ImplicitFast;
    let mut text = format!(
        "const BODIES = {bodies}u;\nconst ACTUATORS = {}u;\nconst IMPLICIT = {is_implicit};\n",
        model.actuators().len(),
    );
    let (solver, passes): (&str, &[(bool, &str)]) = match way.solver {
        Solver::Articulated => (
            include_str!("../shaders/tree_articulated.wgsl"),
            &[(true, "carry"), (false, "release"), (true, "accelerate")],
        ),
        Solver::Composite => (
            include_str!("../shaders/tree_composite.wgsl"),
            &[(true, "carry"), (false, "gather"), (false, "eliminate"), (true, "insert")],
        ),
    };
    for &(is_outward, name) in passes {
        text.push_str(&pass(is_outward, name, bodies, way.is_unrolled));
    }
    let parts = [include_str!("../shaders/tree.wgsl"), solver];
    Ok(Kernel::new(model, tuning, &text, &parts, uniform(model)))
}

/// A function that calls another for every body but the free one. A parent has a smaller number
/// than its children, so counting up goes from the free body outward.
fn pass(is_outward: bool, name: &str, bodies: usize, is_unrolled: bool) -> String {
    let direction = if is_outward { "outward" } else { "inward" };
    let mut text = format!("fn for_all_{direction}_{name}() {{\n");
    if is_unrolled {
        for at in 1..bodies {
            let body = if is_outward { at } else { bodies - at };
            // Writing to a String cannot fail.
            let _ = writeln!(text, "    {name}({body}u);");
        }
    } else {
        let body = if is_outward { "at" } else { "BODIES - at" };
        let _ = writeln!(text, "    for (var at = 1u; at < BODIES; at++) {{ {name}({body}); }}");
    }
    text + "}\n"
}

/// The bytes of all private variables of the kernel. A test compares this with the shader.
#[must_use]
pub fn private_bytes(bodies: usize, actuators: usize, solver: Solver) -> usize {
    // A vector in an array takes the room of four numbers.
    let (matrix, spatial, vector, number) = (48, 32, 16, 4);
    let mass = 3 * vector;
    // Pose, velocities and forces of the free body: 19 numbers, and `is_command_finite`.
    let base = 20 * number;
    // Masses, forces of the user, two attitudes and a place, three spatial vectors, and angles,
    // rates, forces of hinges, efforts, added, changes.
    let common = mass + spatial + 3 * vector + 3 * spatial + 6 * number;
    let (own, more) = match solver {
        Solver::Articulated => (4 * vector + matrix + spatial + number, 0),
        Solver::Composite => (mass + number * bodies + spatial, 3 * matrix + spatial),
    };
    base + bodies * (common + own) + more + number * actuators.max(1)
}

fn problems(model: &Model<f32>) -> Vec<&'static str> {
    let options = model.options();
    let (bodies, joints) = (model.bodies(), model.joints());
    let is_base = |body: &rustaerial::model::Body<f32>| {
        matches!(&joints[body.joints.clone()], [joint] if joint.kind == JointKind::Free
            && joint.damping == 0.0 && joint.stiffness == 0.0 && joint.armature == 0.0)
    };
    let is_part = |body: &rustaerial::model::Body<f32>| {
        let is_plain = match &joints[body.joints.clone()] {
            [] => true,
            [joint] => joint.kind == JointKind::Hinge && joint.actuator_force_range.is_none(),
            _ => false,
        };
        body.parent != 0 && is_plain
    };
    // Without a hinge, the free body would have implicit gyroscopic forces.
    let is_tree = bodies.len() > 2
        && is_base(&bodies[1])
        && bodies[2..].iter().all(is_part)
        && joints.len() > 1;
    let is_plain = |actuator: &Actuator<f32>| {
        let is_linear = actuator.dynamics == Dynamics::None && actuator.gain[1..] == [0.0; 2];
        let is_known = match actuator.target {
            Target::Joint { joint, .. } => joints[joint].kind == JointKind::Hinge,
            Target::Site(_) => actuator.bias[1..] == [0.0; 2],
            _ => false,
        };
        is_linear && is_known && actuator.is_enabled && !actuator.commands_rotor
    };
    let checks = [
        (!is_tree, "anything but one free body with others on single hinges"),
        (options.integrator == Integrator::RungeKutta4, "Runge-Kutta 4"),
        (!model.sensors().is_empty(), "sensors"),
        (!model.shape_pairs().is_empty() || model.has_constraints(), "contact and constraints"),
        (options.density != 0.0 || options.viscosity != 0.0, "simple fluid forces"),
        (!model.drags().is_empty() || !model.rotors().is_empty(), "drag areas and rotors"),
        (!options.actuation, "actuators that are switched off"),
        (!model.actuators().iter().all(is_plain), "actuators beyond motors and position servos"),
    ];
    checks.into_iter().filter(|(is_missing, _)| *is_missing).map(|(_, name)| name).collect()
}

/// The struct `Model` of `tree.wgsl`, word by word.
fn uniform(model: &Model<f32>) -> Vec<u32> {
    let mut words = Vec::new();
    let mut row = |vector: Vec3<f32>, last: u32| {
        words.extend(vector.to_array().map(f32::to_bits));
        words.push(last);
    };
    let options = model.options();
    row(options.gravity, options.timestep.to_bits());
    let is_implicit = match options.integrator {
        Integrator::Euler => options.implicit_damping,
        _ => true,
    };
    let time = if is_implicit { options.timestep } else { 0.0 };
    // A number that fits: `kernel_in` allows only a few bodies.
    let small = |number: usize| number as u32;
    for body in &model.bodies()[1..] {
        row(body.attitude.vector(), body.attitude.w.to_bits());
        let hinge = match &model.joints()[body.joints.clone()] {
            [joint] if joint.kind == JointKind::Hinge => Some(joint),
            _ => None,
        };
        // For the free body the parent is itself, and nobody asks.
        row(body.position, small(body.parent.saturating_sub(1)));
        let Some(hinge) = hinge else {
            for _ in 0..4 {
                row(Vec3::ZERO, 0);
            }
            row(Vec3::ZERO, 0);
            continue;
        };
        let mut above = body.parent;
        while above > 1 && model.bodies()[above].joints.is_empty() {
            above = model.bodies()[above].parent;
        }
        row(hinge.axis, 1);
        // The free body has the first 7 positions and 6 velocities, each hinge one of both.
        row(hinge.subspace().linear, small(hinge.velocity - 6));
        row(hinge.anchor, model.reference_positions()[hinge.position].to_bits());
        let rest = model.spring_positions()[hinge.position];
        let armature = hinge.armature + time * hinge.damping;
        row(Vec3::new(rest, hinge.stiffness, hinge.damping), armature.to_bits());
        row(Vec3::new(f32::from_bits(small(above - 1)), 0.0, 0.0), 0);
    }
    for actuator in model.actuators() {
        let [a, b, c, d, e, f] = actuator.gear;
        let (push, body, gear) = match actuator.target {
            Target::Site(site) => {
                let push = SpatialForce::new(Vec3::new(d, e, f), Vec3::new(a, b, c));
                (site.frame.force_to_parent(push), site.body, 0.0)
            }
            Target::Joint { joint, .. } => (SpatialForce::ZERO, model.joints()[joint].body, a),
            // `problems` refuses the others.
            _ => (SpatialForce::ZERO, 1, 0.0),
        };
        row(push.angular, small(body - 1));
        row(push.linear, gear.to_bits());
        let range = |range: Option<rustaerial::model::Range<f32>>| {
            range.map_or([-HUGE, HUGE], |range| [range.lower, range.upper])
        };
        let ([lower, upper], [least, most]) =
            (range(actuator.control_range), range(actuator.force_range));
        row(Vec3::new(lower, upper, least), most.to_bits());
        let [constant, by_length, by_velocity] = actuator.bias;
        row(Vec3::new(actuator.gain[0], constant, by_length), by_velocity.to_bits());
    }
    if model.actuators().is_empty() {
        for _ in 0..4 {
            row(Vec3::ZERO, 0);
        }
    }
    words
}

/// A drone with two arms and a camera: ten bodies, nine hinges, 15 velocities.
pub fn drone_with_arms(integrator: Integrator) -> Result<ModelBuilder, Fault> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("models/drone_with_arms.xml");
    let mut builder = load_file(path)?.builder;
    builder.options.integrator = integrator;
    Ok(builder)
}

/// The tree of ten in `docs/benchmarks.md`: a free body with chains of three hinges each, which
/// all turn about the same axis.
#[must_use]
pub fn chains(integrator: Integrator, chains: u8, length: u8) -> ModelBuilder {
    let body = |kind, position| {
        let is_free = kind == JointKind::Free;
        let principal =
            if is_free { Vec3::new(0.01, 0.012, 0.02) } else { Vec3::new(1e-4, 1e-4, 1e-4) };
        let joint = JointSpec {
            kind,
            axis: Vec3::new(0.0, 1.0, 0.0),
            damping: if is_free { 0.0 } else { 0.01 },
            ..JointSpec::default()
        };
        BodySpec {
            position,
            mass: MassProperties {
                mass: if is_free { 1.2 } else { 0.1 },
                center: Vec3::new(0.01, 0.0, 0.02),
                principal,
                ..MassProperties::default()
            },
            joints: vec![joint],
            ..BodySpec::default()
        }
    };
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    let base = builder.add_body(BodyHandle::WORLD, body(JointKind::Free, Vec3::ZERO));
    for chain in 0..chains {
        let start = Vec3::new(0.2 * f64::from(chain) - 0.2, 0.0, -0.05);
        let mut parent = builder.add_body(base, body(JointKind::Hinge, start));
        for _ in 1..length {
            parent = builder.add_body(parent, body(JointKind::Hinge, Vec3::new(0.0, 0.0, -0.1)));
        }
    }
    builder
}

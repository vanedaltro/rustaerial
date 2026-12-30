//! Reads `data/trees.txt`, which explains its lines at the top.

use rustaerial_math::{Quat, Real, SpatialForce, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, ForceStage, Forces, JointKind, JointSpec, MassProperties, Model,
    ModelBuilder, Options, StageInput, StageKind, Stages, State,
};

/// A random tree of bodies and what MuJoCo computed for it.
#[derive(Default)]
pub struct Tree {
    pub options: Options<f64>,
    pub bodies: Vec<(usize, BodySpec)>,
    pub viscosity: f64,
    pub positions: Vec<f64>,
    pub velocities: Vec<f64>,
    pub joint_forces: Vec<f64>,
    pub body_forces: Vec<(usize, SpatialForce<f64>)>,
    pub point_force: PointForce,
    pub new_mass: (usize, MassProperties<f64>),
    pub motions: Vec<[f64; 9]>,
    pub accelerations: Vec<f64>,
    pub new_accelerations: Vec<f64>,
    pub euler: Vec<f64>,
    pub implicitfast: Vec<f64>,
    pub sensitivity: Vec<f64>,
    pub new_sensitivity: Vec<f64>,
}

/// A force stage: one force at one point.
#[derive(Clone, Copy, Default)]
pub struct PointForce {
    pub body: usize,
    pub in_world_axes: bool,
    pub force: Vec3<f64>,
    pub point: Vec3<f64>,
}

impl<T: Real> ForceStage<T> for PointForce {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let (force, point) = (self.force.cast(), self.point.cast());
        let load = &mut forces.bodies_mut()[self.body];
        if self.in_world_axes {
            load.add_world_force(&input.bodies[self.body].pose, force, point);
        } else {
            load.add_force(force, point);
        }
    }
}

impl Tree {
    /// The model. Bodies have the same numbers as in the file.
    pub fn model<T: Real>(&self) -> Model<T> {
        let mut builder = ModelBuilder::new();
        builder.options = self.options;
        let mut handles = vec![BodyHandle::WORLD];
        for (parent, body) in &self.bodies {
            handles.push(builder.add_body(handles[*parent], body.clone()));
        }
        let model = builder.build().unwrap();
        for (number, handle) in handles.into_iter().enumerate() {
            assert_eq!(model.body_number(handle), Some(number));
        }
        model
    }

    pub fn state<T: Real>(&self, model: &Model<T>) -> State<T> {
        let mut state = State::new(model);
        state.positions = cast(&self.positions);
        state.velocities = cast(&self.velocities);
        state.joint_forces = cast(&self.joint_forces);
        for (body, force) in &self.body_forces {
            state.body_forces[*body] = SpatialForce::new(force.angular.cast(), force.linear.cast());
        }
        state
    }

    pub fn stages<T: Real>(&self) -> Stages<T> {
        let mut stages = Stages::new();
        stages.add(StageKind::Propulsion, self.point_force);
        stages
    }
}

pub fn cast<T: Real>(values: &[f64]) -> Vec<T> {
    values.iter().map(|value| T::from_f64(*value)).collect()
}

pub fn read() -> Vec<Tree> {
    let mut trees: Vec<Tree> = Vec::new();
    for line in include_str!("../data/trees.txt").lines() {
        if line.starts_with('#') {
            continue;
        }
        let (name, rest) = line.split_once(' ').unwrap();
        if name == "tree" {
            trees.push(Tree::default());
        } else {
            add_line(trees.last_mut().unwrap(), name, rest);
        }
    }
    trees
}

fn add_line(tree: &mut Tree, name: &str, rest: &str) {
    let words: Vec<&str> = rest.split(' ').collect();
    // Words that are not numbers are read below. Here they become NaN, which no
    // comparison would accept.
    let numbers: Vec<f64> = words.iter().map(|word| word.parse().unwrap_or(f64::NAN)).collect();
    let vector = |at: usize| Vec3::new(numbers[at], numbers[at + 1], numbers[at + 2]);
    let attitude =
        |at: usize| Quat::new(numbers[at], numbers[at + 1], numbers[at + 2], numbers[at + 3]);
    let index = |at: usize| words[at].parse::<usize>().unwrap();
    let mass = |at: usize| MassProperties {
        mass: numbers[at],
        center: vector(at + 1),
        principal: vector(at + 4),
        attitude: attitude(at + 7),
    };
    match name {
        "gravity" => tree.options.gravity = vector(0),
        "timestep" => tree.options.timestep = numbers[0],
        "viscosity" => tree.viscosity = numbers[0],
        "body" => tree.bodies.push((
            index(0),
            BodySpec {
                position: vector(1),
                attitude: attitude(4),
                mass: mass(8),
                ..BodySpec::default()
            },
        )),
        "joint" => tree.bodies.last_mut().unwrap().1.joints.push(JointSpec {
            name: String::new(),
            kind: match words[0] {
                "free" => JointKind::Free,
                "ball" => JointKind::Ball,
                "hinge" => JointKind::Hinge,
                "slide" => JointKind::Slide,
                other => panic!("unknown joint {other}"),
            },
            axis: vector(1),
            anchor: vector(4),
            damping: numbers[7],
            stiffness: numbers[8],
            spring_reference: numbers[9],
            reference: numbers[10],
            armature: numbers[11],
            ..JointSpec::default()
        }),
        "body_force" => {
            tree.body_forces.push((index(0), SpatialForce::new(vector(4), vector(1))));
        }
        "point_force" => {
            tree.point_force = PointForce {
                body: index(0),
                in_world_axes: words[1] == "world",
                force: vector(2),
                point: vector(5),
            }
        }
        "new_mass" => {
            let mass = mass(1);
            let attitude = mass.attitude.normalized();
            tree.new_mass = (index(0), MassProperties { attitude, ..mass });
        }
        "motion" => tree.motions.push(numbers.try_into().unwrap()),
        "positions" => tree.positions = numbers,
        "velocities" => tree.velocities = numbers,
        "joint_forces" => tree.joint_forces = numbers,
        "accelerations" => tree.accelerations = numbers,
        "new_accelerations" => tree.new_accelerations = numbers,
        "euler" => tree.euler = numbers,
        "implicitfast" => tree.implicitfast = numbers,
        "sensitivity" => tree.sensitivity = numbers,
        "new_sensitivity" => tree.new_sensitivity = numbers,
        other => panic!("unknown line {other}"),
    }
}

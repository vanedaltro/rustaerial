//! What acts on the bodies at a moment, for programs that show it.

use rustaerial::flight::{air_at, rotor_loads};
use rustaerial::math::{Frame, Vec3};
use rustaerial::model::{MassProperties, Model, StageInput, Stages};
use rustaerial::sim::with_model_stages;

use crate::{Moment, Reader, SessionError};

/// What acts at one moment. All vectors are in the world, in m, m/s, N and N m.
///
/// The weight is not here, because it is always the same. For each body, weight, rotors,
/// others and contacts together are all that acts on it from outside. What joints pass on
/// between bodies is not here either.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Loads {
    /// The velocity of the air with all wind, at the centre of each of the
    /// [`vehicles`](Reader::vehicles).
    pub winds: Vec<Vec3<f64>>,
    /// Whether the wind can differ between the rotors of a vehicle.
    pub has_local_wind: bool,
    /// Every rotor, in the order of the model.
    pub rotors: Vec<RotorAction>,
    /// Every body that something else acts on: drag, actuators without a rotor, and the
    /// forces that a user gives.
    pub others: Vec<BodyAction>,
    /// Every place where shapes touch.
    pub contacts: Vec<ContactAction>,
}

/// What a rotor does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotorAction {
    /// The body that carries it.
    pub body: usize,
    /// Its centre.
    pub position: Vec3<f64>,
    /// The direction of its thrust if that is above zero. Length one.
    pub axis: Vec3<f64>,
    /// The direction of its body's x axis, or y axis if x is close to `axis`, to begin angles
    /// from. Upright to `axis`, with length one.
    pub side: Vec3<f64>,
    /// Its diameter.
    pub diameter: f64,
    /// The velocity of the air with all wind, at its centre.
    pub wind: Vec3<f64>,
    /// How fast it turns in rad/s. Above zero, it turns about `axis` by the right-hand rule.
    pub speed: f64,
    /// Its thrust.
    pub force: Vec3<f64>,
    /// What its drag, its speeding up and its turning momentum do to the body.
    pub torque: Vec3<f64>,
}

/// What acts on a body besides weight, rotors and contacts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyAction {
    /// The body.
    pub body: usize,
    /// Its centre of mass.
    pub position: Vec3<f64>,
    /// The sum of the forces.
    pub force: Vec3<f64>,
    /// The torque of them all about the centre of mass.
    pub torque: Vec3<f64>,
}

/// A place where two shapes touch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactAction {
    /// The two bodies. The world is 0.
    pub bodies: [usize; 2],
    /// The middle between the two surfaces.
    pub position: Vec3<f64>,
    /// The force on the second body. The first gets the opposite.
    pub force: Vec3<f64>,
}

/// A body that moves in the world, with everything that hangs on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vehicle {
    /// The body.
    pub body: usize,
    /// The centre of mass of all of it.
    pub center: Vec3<f64>,
    /// Its mass in kg.
    pub mass: f64,
}

/// Below this share of the forces of the rotors, what is left of a sum is rounding.
const ROUNDING: f64 = 1e-12;

impl Reader {
    /// What acts at this moment. This calculates the forces once more, so it takes about as
    /// long as a step.
    ///
    /// # Errors
    ///
    /// For a moment of a recording, which does not have all that forces depend on, and when
    /// there is no memory.
    pub fn loads(&mut self, moment: &Moment) -> Result<Loads, SessionError> {
        if moment.is_recorded() {
            let problem = "a recording does not have all that forces follow from";
            return Err(SessionError::Request(problem.into()));
        }
        self.load(moment)?;
        let model = moment.model();
        let stages = self.stages.get_or_insert_with(|| with_model_stages(model, Stages::new()));
        let Some(copy) = self.states.copy(0) else { return Ok(Loads::default()) };
        let acted = self.motions.act(model, stages, &copy);
        let (state, workspace) = acted.map_err(|error| SessionError::Engine(error.to_string()))?;
        self.moved = moment.id();

        let bodies = workspace.bodies();
        let rotor_accelerations = workspace.rotor_accelerations();
        let input = StageInput { model, state, bodies, rotor_accelerations };
        // The sums without the rotors, in the axes of each body and about its origin.
        let mut others: Vec<_> = workspace.body_loads().iter().map(|load| load.force).collect();
        let mut sizes = vec![[0.0; 2]; others.len()];
        for (force, size) in others.iter().zip(&mut sizes) {
            *size = [force.linear.norm(), force.angular.norm()];
        }
        let mut rotors = Vec::with_capacity(model.rotors().len());
        for ((rotor, now), load) in
            model.rotors().iter().zip(&state.rotors).zip(rotor_loads(&input))
        {
            let force = rotor.axis * load.thrust;
            let torque = load.reaction + load.gyroscopic;
            let other = &mut others[rotor.body];
            let turn = rotor.position.cross(force) + torque;
            other.linear -= force;
            other.angular -= turn;
            let size = &mut sizes[rotor.body];
            *size = [size[0] + force.norm(), size[1] + turn.norm()];
            let pose = bodies[rotor.body].pose;
            let position = pose.point_to_parent(rotor.position);
            rotors.push(RotorAction {
                body: rotor.body,
                position,
                wind: air_at(&input, rotor.body, position).velocity,
                axis: pose.rotation * rotor.axis,
                side: pose.rotation * side(rotor.axis),
                diameter: rotor.diameter,
                speed: rotor.spin * now.speed,
                force: pose.rotation * force,
                torque: pose.rotation * torque,
            });
        }
        let others = others.into_iter().zip(sizes).enumerate().skip(1);
        let others = others.filter_map(|(body, (sum, size))| {
            let clean = |vector: Vec3<f64>, size: f64| {
                if vector.norm() <= size * ROUNDING { Vec3::ZERO } else { vector }
            };
            let (pose, center) = (bodies[body].pose, state.masses[body].center);
            let force = clean(sum.linear, size[0]);
            let torque = clean(sum.angular, size[1]) - center.cross(force);
            (force != Vec3::ZERO || torque != Vec3::ZERO).then(|| BodyAction {
                body,
                position: pose.point_to_parent(center),
                force: pose.rotation * force,
                torque: pose.rotation * torque,
            })
        });
        let contacts = workspace.contacts().iter().filter(|contact| contact.is_touching(model));
        let winds = roots(model).into_iter().filter_map(|body| {
            let pose = |part: usize| bodies.get(part).map(|motion| motion.pose);
            let (_, center) = mass_and_center(model, &state.masses, body, pose)?;
            Some(air_at(&input, body, center).velocity)
        });
        let air = model.air();
        Ok(Loads {
            winds: winds.collect(),
            has_local_wind: !air.is_level() || air.turbulence.is_some(),
            rotors,
            others: others.collect(),
            contacts: contacts
                .map(|contact| ContactAction {
                    bodies: contact.bodies,
                    position: contact.position,
                    force: contact.world_force(),
                })
                .collect(),
        })
    }

    /// All that moves in the world on its own: free bodies, and arms on a fixed base. Works
    /// for recordings too.
    ///
    /// # Errors
    ///
    /// When there is no memory for a state.
    pub fn vehicles(&mut self, moment: &Moment) -> Result<Vec<Vehicle>, SessionError> {
        self.look_at(moment)?;
        let model = moment.model();
        let mut vehicles = Vec::new();
        for body in roots(model) {
            let (motions, masses) = (&self.motions, &self.motions.state().masses);
            let found = mass_and_center(model, masses, body, |part| motions.pose(part));
            let Some((mass, center)) = found else { continue };
            vehicles.push(Vehicle { body, center, mass });
        }
        Ok(vehicles)
    }
}

/// The mass of a body with all that hangs on it, and its centre in the world.
fn mass_and_center(
    model: &Model<f64>,
    masses: &[MassProperties<f64>],
    body: usize,
    pose: impl Fn(usize) -> Option<Frame<f64>>,
) -> Option<(f64, Vec3<f64>)> {
    // From the body, so that small distances stay exact far away.
    let origin = pose(body)?.position;
    let (mut mass, mut sum) = (0.0, Vec3::ZERO);
    for part in members(model, body) {
        let (Some(pose), Some(own)) = (pose(part), masses.get(part)) else { continue };
        mass += own.mass;
        sum += (pose.point_to_parent(own.center) - origin) * own.mass;
    }
    Some((mass, if mass > 0.0 { origin + sum * (1.0 / mass) } else { origin }))
}

/// The bodies with joints that hang on nothing with joints.
fn roots(model: &Model<f64>) -> Vec<usize> {
    let bodies = model.bodies();
    let mut roots = Vec::new();
    let mut body = 1;
    while body < bodies.len() {
        if bodies[body].joints.is_empty() {
            body += 1;
        } else {
            roots.push(body);
            body = members(model, body).end;
        }
    }
    roots
}

/// A body, and those that hang on it. They come right after it.
fn members(model: &Model<f64>, body: usize) -> std::ops::Range<usize> {
    let others = model.bodies()[body + 1..].iter();
    body..body + 1 + others.take_while(|other| other.parent >= body).count()
}

/// A direction upright to an axis, close to x or else to y.
fn side(axis: Vec3<f64>) -> Vec3<f64> {
    let near = if axis.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let side = near - axis * near.dot(axis);
    side * (1.0 / side.norm())
}

use std::ops::Range;

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{Actuator, Body, JointKind, Model, State, Target, TendonPart};

/// Something that flies by itself: a body with a free joint, and all that hangs on it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Vehicle {
    /// The name of the body. In a learning environment it is also that of the agent.
    pub name: String,
    /// The number of the body, and of those that hang on it.
    pub bodies: Range<usize>,
    /// Where its 7 positions begin: 3 for the place in the world, 4 for the attitude.
    pub positions: usize,
    /// Where its 6 velocities begin: 3 in world axes, 3 of turning in body axes.
    pub velocities: usize,
    /// The numbers of its actuators.
    pub actuators: Vec<usize>,
    /// The place of the control value of each of these.
    pub controls: Vec<usize>,
    /// The numbers of its rotors.
    pub rotors: Vec<usize>,
}

impl Vehicle {
    /// The vehicle of this body, which has a free joint. `owners` comes from
    /// [`actuated_bodies`].
    ///
    /// # Errors
    ///
    /// When an actuator has several control values.
    pub fn new<T: Real>(
        model: &Model<T>,
        body: usize,
        owners: &[Option<usize>],
    ) -> Result<Self, String> {
        let name = model.body_name(body);
        let own = &model.bodies()[body];
        // Those that hang on it come right after it, each after its parent.
        let hanging = model.bodies()[body + 1..].iter().take_while(|other| other.parent >= body);
        let bodies = body..body + 1 + hanging.count();
        let is_own = |owner: &Option<usize>| owner.is_some_and(|owner| bodies.contains(&owner));
        let actuators: Vec<usize> =
            (0..owners.len()).filter(|&index| is_own(&owners[index])).collect();
        let mut controls = Vec::with_capacity(actuators.len());
        for &actuator in &actuators {
            let own = &model.actuators()[actuator].controls;
            if own.len() != 1 {
                return Err(format!(
                    "the actuator '{}' of '{name}' has {} control values; controllers need \
                     actuators with one",
                    model.actuator_name(actuator),
                    own.len(),
                ));
            }
            controls.push(own.start);
        }
        let rotors = 0..model.rotors().len();
        let rotors = rotors.filter(|&rotor| bodies.contains(&model.rotors()[rotor].body));
        Ok(Self {
            name: name.to_owned(),
            positions: own.positions.start,
            velocities: own.velocities.start,
            rotors: rotors.collect(),
            bodies,
            actuators,
            controls,
        })
    }
}

/// How it moves in a state.
impl Vehicle {
    /// Where it is in the world.
    #[must_use]
    pub fn position<T: Real>(&self, state: &State<T>) -> Vec3<T> {
        vector(&state.positions, self.positions)
    }

    /// Its attitude, which turns body axes into world axes.
    #[must_use]
    pub fn attitude<T: Real>(&self, state: &State<T>) -> Quat<T> {
        let start = self.positions + 3;
        let q = &state.positions[start..start + 4];
        Quat::new(q[0], q[1], q[2], q[3])
    }

    /// Its velocity, in world axes.
    #[must_use]
    pub fn velocity<T: Real>(&self, state: &State<T>) -> Vec3<T> {
        vector(&state.velocities, self.velocities)
    }

    /// How fast it turns, in body axes.
    #[must_use]
    pub fn turn_rate<T: Real>(&self, state: &State<T>) -> Vec3<T> {
        vector(&state.velocities, self.velocities + 3)
    }
}

/// Three numbers from this place on.
fn vector<T: Real>(numbers: &[T], start: usize) -> Vec3<T> {
    Vec3::new(numbers[start], numbers[start + 1], numbers[start + 2])
}

/// Whether a body moves freely, so that it can be a [`Vehicle`].
#[must_use]
pub fn is_free<T: Real>(model: &Model<T>, body: &Body<T>) -> bool {
    let joint = model.joints().get(body.joints.start).filter(|_| !body.joints.is_empty());
    joint.is_some_and(|joint| joint.kind == JointKind::Free)
}

/// The body on which each actuator acts, or whose rotor it commands.
#[must_use]
pub fn actuated_bodies<T: Real>(model: &Model<T>) -> Vec<Option<usize>> {
    let actuators = model.actuators().iter().enumerate();
    let body = |(index, actuator): (usize, &Actuator<T>)| {
        let rotor = model.rotors().iter().find(|rotor| rotor.actuator == index);
        rotor.map(|rotor| rotor.body).or(match actuator.target {
            Target::Nothing => None,
            Target::Body(body) => Some(body),
            // That of the first part that is in a body.
            Target::Tendon(tendon) => {
                let parts = &model.tendon_parts()[model.tendons()[tendon].parts.clone()];
                parts.iter().find_map(|part| match part {
                    TendonPart::Joint { joint, .. } => Some(model.joints()[*joint].body),
                    TendonPart::Site(place) => Some(place.body),
                    TendonPart::Around { .. } | TendonPart::Pulley { .. } => None,
                })
            }
            Target::Joint { joint, .. } => Some(model.joints()[joint].body),
            Target::Site(site) | Target::SiteAgainst { site, .. } => Some(site.body),
        })
    };
    actuators.map(body).collect()
}

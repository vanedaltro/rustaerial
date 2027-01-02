//! What ties a vehicle to bodies that are not part of it: ropes and equalities.

use std::ops::Range;

use rustaerial_math::Vec3;
use rustaerial_model::{EqualityKind, Model, State, TendonPart};

use crate::Evaluator;

/// How much slower or faster than the vehicle something may be that it carries, in m/s and rad/s.
const SPEED: f64 = 1e-3;
/// The same for its acceleration, in m/s² and rad/s².
const ACCELERATION: f64 = 1e-3;
/// On a slack rope only what falls counts, and not what settles on the ground.
const FALL: f64 = 1.0;
/// A rope counts as tight this little before its end, as a share of its length.
const TIGHT: f64 = 1e-3;

/// How a vehicle is tied to something.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Tie {
    /// Something that cannot move holds it.
    Fixed,
    /// This body moves in another way than the vehicle, and pulls at it now or soon.
    Moving(usize),
}

/// Looks for a tie in the state for which the evaluator computed the accelerations last. `own` are
/// the bodies of the vehicle, the first of which has its free joint.
pub(crate) fn find(
    evaluator: &Evaluator<f64>,
    state: &State<f64>,
    own: &Range<usize>,
) -> Option<Tie> {
    let model = &**evaluator.model();
    let mut found = None;
    let mut look = |bodies: &[usize], pulls: bool| {
        if !bodies.iter().any(|body| own.contains(body)) {
            return;
        }
        for body in bodies.iter().filter(|body| !own.contains(body)) {
            if !is_movable(model, *body) {
                if pulls && found.is_none() {
                    found = Some(Tie::Fixed);
                }
            } else if moves_otherwise(evaluator, state, own.start, *body, pulls) {
                found = Some(Tie::Moving(*body));
            }
        }
    };
    for (number, tendon) in model.tendons().iter().enumerate() {
        let Some(motion) = evaluator.workspace().tendon(number) else { continue };
        let is_tight = tendon.limit.is_some_and(|limit| {
            let near = TIGHT * motion.length.abs();
            motion.length >= limit.range.upper - near || motion.length <= limit.range.lower
        });
        look(&bodies_of_tendon(model, number), is_tight || motion.force != 0.0);
    }
    for (equality, _) in
        model.equalities().iter().zip(&state.equalities).filter(|(_, is_on)| **is_on)
    {
        let bodies = match equality.kind {
            EqualityKind::Connect(places) | EqualityKind::Weld { places, .. } => {
                places.map(|place| place.body).to_vec()
            }
            EqualityKind::Joints { follower, leader, .. } => [Some(follower), leader]
                .into_iter()
                .flatten()
                .map(|at| model.joints()[at].body)
                .collect(),
            EqualityKind::Tendons { follower, leader, .. } => [Some(follower), leader]
                .into_iter()
                .flatten()
                .flat_map(|tendon| bodies_of_tendon(model, tendon))
                .collect(),
        };
        look(&bodies, true);
    }
    found
}

fn bodies_of_tendon(model: &Model<f64>, tendon: usize) -> Vec<usize> {
    let parts = &model.tendon_parts()[model.tendons()[tendon].parts.clone()];
    let body = |part: &TendonPart<f64>| match part {
        TendonPart::Joint { joint, .. } => Some(model.joints()[*joint].body),
        TendonPart::Site(place) | TendonPart::Around { place, .. } => Some(place.body),
        TendonPart::Pulley { .. } => None,
    };
    parts.iter().filter_map(body).collect()
}

/// A body and all that carry it.
fn carriers(model: &Model<f64>, body: usize) -> impl Iterator<Item = usize> + '_ {
    std::iter::successors(Some(body), |body| Some(model.bodies()[*body].parent))
        .take_while(|body| *body != 0)
}

fn is_movable(model: &Model<f64>, body: usize) -> bool {
    carriers(model, body).any(|body| !model.bodies()[body].joints.is_empty())
}

/// Whether a body does not go along with the vehicle as if both were one.
fn moves_otherwise(
    evaluator: &Evaluator<f64>,
    state: &State<f64>,
    vehicle: usize,
    body: usize,
    pulls: bool,
) -> bool {
    let (model, workspace) = (evaluator.model(), evaluator.workspace());
    let world = |body: usize| {
        let motion = &workspace.bodies()[body];
        let turning = motion.pose.rotation * motion.velocity.angular;
        (motion.pose.position, motion.pose.rotation * motion.velocity.linear, turning)
    };
    let ((place, speed, turning), (other, other_speed, other_turning)) =
        (world(vehicle), world(body));
    let along = speed + turning.cross(other - place);
    let apart = (other_speed - along).norm().max((other_turning - turning).norm());
    if apart > SPEED {
        // What lies still below a vehicle that flies over it holds it back as soon as the rope ends.
        return true;
    }
    let [linear, angular] = evaluator.root_acceleration(vehicle);
    let angular = workspace.bodies()[vehicle].pose.rotation * angular;
    let most = if pulls { ACCELERATION } else { FALL };
    carriers(model, body).any(|body| {
        let places = model.bodies()[body].velocities.clone();
        if places.len() != 6 {
            return workspace.accelerations()[places].iter().any(|own| own.abs() > most);
        }
        let way = Vec3::from_array([0, 1, 2].map(|axis| {
            state.positions[model.joints()[model.bodies()[body].joints.start].position + axis]
        })) - place;
        let along = linear + angular.cross(way) + turning.cross(turning.cross(way));
        let [own, _] = evaluator.root_acceleration(body);
        (own - along).norm() > most
    })
}

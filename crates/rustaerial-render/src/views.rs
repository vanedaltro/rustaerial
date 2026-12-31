//! Cameras and lights that move with bodies.
//!
//! The rules are those of `mj_camlight` in `engine_core_smooth.c` of MuJoCo 4.2.0, which
//! this follows, see THIRD-PARTY.md.

use rustaerial_math::{Quat, Vec3};
use rustaerial_model::BodyMotion;
use rustaerial_model::scene::Aim;

use crate::camera::attitude_towards;

/// Where all bodies are.
#[derive(Clone, Copy)]
pub(crate) struct Bodies<'b> {
    pub motions: &'b [BodyMotion<f64>],
    /// The mass of each body with all bodies on it, and their centre in the world.
    pub centers: &'b [(f64, Vec3<f64>)],
}

/// A place in a body.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Place {
    pub body: usize,
    pub position: Vec3<f64>,
    pub attitude: Quat<f64>,
}

/// A pose with a quaternion, as cameras have it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pose {
    pub position: Vec3<f64>,
    pub attitude: Quat<f64>,
}

/// Something that looks along its own -z axis from a body.
#[derive(Clone, Copy, Debug)]
pub(crate) struct View {
    place: Place,
    aim: Aim,
    /// For those that keep their distance: from what they follow, and their attitude, both
    /// in the world and in the reference pose.
    kept: Pose,
}

impl Bodies<'_> {
    /// Cameras are checked before, so there is such a body.
    fn at(&self, place: &Place) -> Pose {
        let pose = &self.motions[place.body].pose;
        Pose {
            position: pose.point_to_parent(place.position),
            attitude: Quat::from_matrix(pose.rotation * place.attitude.to_matrix()),
        }
    }

    fn origin(&self, body: usize) -> Vec3<f64> {
        self.motions.get(body).map_or(Vec3::ZERO, |motion| motion.pose.position)
    }

    fn center(&self, body: usize) -> Vec3<f64> {
        self.centers.get(body).map_or(Vec3::ZERO, |(_, center)| *center)
    }
}

impl View {
    /// `at_start` has the bodies in the reference pose.
    pub fn new(at_start: &Bodies<'_>, place: &Place, aim: Aim) -> Self {
        let mut kept = at_start.at(place);
        let followed = match aim {
            Aim::Track => at_start.origin(place.body),
            Aim::TrackCenter => at_start.center(place.body),
            Aim::Fixed | Aim::Body(_) | Aim::BodyCenter(_) => Vec3::ZERO,
        };
        kept.position -= followed;
        Self { place: *place, aim, kept }
    }

    pub fn needs_centers(&self) -> bool {
        matches!(self.aim, Aim::TrackCenter | Aim::BodyCenter(_))
    }

    /// Where it is now.
    pub fn pose(&self, bodies: &Bodies<'_>) -> Pose {
        let following =
            |center: Vec3<f64>| Pose { position: center + self.kept.position, ..self.kept };
        let looking = |target: Vec3<f64>| {
            let Pose { position, .. } = bodies.at(&self.place);
            Pose { position, attitude: attitude_towards(position, target) }
        };
        match self.aim {
            Aim::Fixed => bodies.at(&self.place),
            Aim::Track => following(bodies.origin(self.place.body)),
            Aim::TrackCenter => following(bodies.center(self.place.body)),
            Aim::Body(body) => looking(bodies.origin(body)),
            Aim::BodyCenter(body) => looking(bodies.center(body)),
        }
    }
}

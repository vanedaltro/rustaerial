//! A camera that a person moves around something.

use std::f64::consts::{FRAC_PI_2, TAU};

use rustaerial_math::Vec3;
use rustaerial_render::Camera;

/// Looks at a point from some distance. Up in the world is always up in the picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Orbit {
    /// The point that it looks at. In the world, or relative to the body that it follows.
    pub target: Vec3<f64>,
    /// The direction from the target to the camera around z of the world, in radians. At
    /// zero, the camera is at larger x.
    pub around: f64,
    /// How far the camera is above the target, in radians. Never quite straight above.
    pub above: f64,
    /// The distance in metres.
    pub distance: f64,
    /// The body that it moves with, but not turns with.
    pub follows: Option<usize>,
}

/// Nearer to straight above or below, left and right would change places.
const STEEPEST: f64 = FRAC_PI_2 - 0.01;
/// In metres. At the nearest, only parts of a body are seen; at the farthest, a town is small.
const DISTANCES: [f64; 2] = [0.02, 50_000.0];
/// How far a drag over the height of the picture turns, in radians.
const TURN: f64 = 4.0;

impl Orbit {
    /// Looks from the front left at a sphere, with some room around it.
    #[must_use]
    pub fn around(center: Vec3<f64>, radius: f64) -> Self {
        let distance = radius / (Camera::FIELD_OF_VIEW / 2.0).sin() * 2.0;
        let distance = distance.clamp(DISTANCES[0], DISTANCES[1]);
        Self { target: center, around: 0.6, above: 0.42, distance, follows: None }
    }

    /// The camera, if the body that it follows is here.
    #[must_use]
    pub fn camera(&self, followed: Option<Vec3<f64>>) -> Camera {
        let target = self.target + followed.unwrap_or(Vec3::ZERO);
        Camera::look_at(target + self.out() * self.distance, target)
    }

    /// From the target to the camera. Length one.
    fn out(&self) -> Vec3<f64> {
        let (sin, cos) = self.around.sin_cos();
        let (up, level) = self.above.sin_cos();
        Vec3::new(level * cos, level * sin, up)
    }

    /// Turns by a drag, which is given as shares of the height of the picture, to the right
    /// and down. What is grabbed follows the hand.
    pub fn turn(&mut self, right: f64, down: f64) {
        self.around = (self.around - right * TURN).rem_euclid(TAU);
        self.above = (self.above + down * TURN).clamp(-STEEPEST, STEEPEST);
    }

    /// Moves sideways by a drag, so that the target stays under the hand.
    pub fn pan(&mut self, right: f64, down: f64) {
        let (sin, cos) = self.around.sin_cos();
        let to_right = Vec3::new(-sin, cos, 0.0);
        let up = self.out().cross(to_right);
        let height = 2.0 * self.distance * (Camera::FIELD_OF_VIEW / 2.0).tan();
        self.target += (up * down - to_right * right) * height;
    }

    /// Goes nearer or away: with a factor of 0.5, to half the distance.
    pub fn zoom(&mut self, factor: f64) {
        if factor.is_finite() && factor > 0.0 {
            self.distance = (self.distance * factor).clamp(DISTANCES[0], DISTANCES[1]);
        }
    }

    /// Follows a body that is here now, or stops, without a jump of the picture.
    /// `followed` is where the one is that it followed so far.
    pub fn follow(&mut self, followed: Option<Vec3<f64>>, next: Option<(usize, Vec3<f64>)>) {
        let target = self.target + followed.unwrap_or(Vec3::ZERO);
        self.follows = next.map(|(body, _)| body);
        self.target = target - next.map_or(Vec3::ZERO, |(_, position)| position);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZE: [u32; 2] = [800, 600];

    fn orbit() -> Orbit {
        Orbit::around(Vec3::new(1.0, 2.0, 3.0), 0.5)
    }

    fn near(a: Vec3<f64>, b: Vec3<f64>) -> bool {
        (a - b).norm() < 1e-9
    }

    #[test]
    fn the_target_is_in_the_middle_and_fits() {
        let camera = orbit().camera(None);
        let seen = camera.project(Vec3::new(1.0, 2.0, 3.0), SIZE).unwrap();
        assert!((seen.x - 400.0).abs() < 1e-6 && (seen.y - 300.0).abs() < 1e-6);
        assert!((seen.distance - orbit().distance).abs() < 1e-9);
        let top = camera.project(Vec3::new(1.0, 2.0, 3.5), SIZE).unwrap();
        assert!(top.y > 0.0 && top.y < 300.0);
    }

    #[test]
    fn a_pan_keeps_the_target_under_the_hand() {
        let mut orbit = orbit();
        orbit.turn(0.2, 0.05);
        let grabbed = orbit.target;
        // A quarter of the height to the right, a tenth down.
        orbit.pan(0.25, 0.1);
        let seen = orbit.camera(None).project(grabbed, SIZE).unwrap();
        assert!((seen.x - 550.0).abs() < 1e-6 && (seen.y - 360.0).abs() < 1e-6, "{seen:?}");
    }

    #[test]
    fn a_turn_moves_the_front_with_the_hand_and_never_goes_over_the_top() {
        let mut orbit = orbit();
        // Something between the target and the camera.
        let front = orbit.target + orbit.out() * 0.1;
        orbit.turn(0.05, 0.05);
        let seen = orbit.camera(None).project(front, SIZE).unwrap();
        assert!(seen.x > 400.0 && seen.y > 300.0, "{seen:?}");
        orbit.turn(0.0, 100.0);
        assert!(orbit.above < FRAC_PI_2);
        assert!(orbit.camera(None).direction().z < -0.99);
        orbit.turn(1e6, -1e6);
        assert!(orbit.camera(None).direction().z > 0.99);
    }

    #[test]
    fn following_begins_and_ends_without_a_jump() {
        let mut orbit = orbit();
        let before = orbit.camera(None);
        let body = Vec3::new(5.0, 0.0, 1.0);
        orbit.follow(None, Some((2, body)));
        assert!(near(orbit.camera(Some(body)).position, before.position));
        // The body moves, and the camera with it.
        let moved = body + Vec3::new(1.0, 1.0, 0.0);
        let after = orbit.camera(Some(moved));
        assert!(near(after.position - before.position, Vec3::new(1.0, 1.0, 0.0)));
        orbit.follow(Some(moved), None);
        assert!(near(orbit.camera(None).position, after.position));
        assert_eq!(orbit.follows, None);
    }

    #[test]
    fn the_distance_has_limits() {
        let mut orbit = orbit();
        let distance = orbit.distance;
        orbit.zoom(0.5);
        assert_eq!(orbit.distance, distance / 2.0);
        for _ in 0..200 {
            orbit.zoom(0.5);
        }
        assert_eq!(orbit.distance, 0.02);
        for factor in [f64::NAN, 0.0, -1.0, f64::INFINITY] {
            orbit.zoom(factor);
        }
        assert_eq!(orbit.distance, 0.02);
    }
}

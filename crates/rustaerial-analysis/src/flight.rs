//! What flight is asked for.

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use rustaerial_math::{Quat, Vec3};
use rustaerial_model::{Model, Range, State};
use serde::{Deserialize, Serialize};

use crate::solve::Unknown;
use crate::{Evaluator, Measure, TrimError};

/// Below this speed in m/s the direction of a path says nothing.
const AT_REST: f64 = 1e-3;

/// A number of a [`Trim`](crate::Trim): given, or to be found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Number {
    /// It has this value.
    Given(f64),
    /// It stays as it is in the state from which the search begins. Only the height, the heading,
    /// joints and controls are known there. For other numbers of a [`Flight`] this is zero.
    Kept,
    /// The solver finds it.
    Free(Unknown),
}

impl Number {
    /// One to be found within limits, which can be infinite. The search begins at `start`.
    #[must_use]
    pub fn free(start: f64, lower: f64, upper: f64) -> Self {
        let width = upper - lower;
        let scale =
            if width.is_finite() && width > 0.0 { width / 4.0 } else { start.abs().max(1.0) };
        Self::Free(Unknown { start, range: Range { lower, upper }, scale })
    }

    /// Lets the search begin somewhere else, if the number is free.
    pub fn begin_at(&mut self, start: f64) {
        if let Self::Free(unknown) = self {
            unknown.start = start;
        }
    }
}

/// What the speed of a [`Flight`] is measured against.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum SpeedOf {
    /// The air around the centre of mass: the true airspeed.
    #[default]
    Air,
    /// The air too, but as an ideal instrument shows it: the calibrated airspeed.
    CalibratedAir,
    /// The ground. A hover in wind has the speed zero against it.
    Ground,
}

/// How a vehicle moves, in SI units and radians. All of it is about the centre of mass of the
/// vehicle with everything that hangs on it.
///
/// The path is the direction of the speed against what [`speed_of`](Self::speed_of) says. The
/// vehicle has the angles of attack and sideslip to it. At rest, there is no such direction, but
/// the angles still count from the path that is asked for. So with level path, angle of attack and
/// bank are pitch and bank of the vehicle then, and a tail-sitter has an angle of attack of 90
/// degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flight {
    /// The height of the centre of mass above zero.
    pub height: Number,
    /// The speed, never negative.
    pub speed: Number,
    /// What the speed is measured against.
    pub speed_of: SpeedOf,
    /// The angle of the path above the horizon.
    pub climb: Number,
    /// The direction of the path: the angle about the vertical axis from x to y, so to the left.
    pub track: Number,
    /// How much the nose is above the path, in the plane of symmetry of the vehicle.
    pub angle_of_attack: Number,
    /// The angle from that plane to the path: positive if the air comes from the right.
    pub sideslip: Number,
    /// The turn about the path: positive to the right.
    pub bank: Number,
    /// How fast the path turns about the vertical axis, in rad/s: positive to the left, as all
    /// angles about z.
    pub turn_rate: Number,
    /// How fast the path bends towards the top of the vehicle, in rad/s.
    pub pull_up: Number,
}

impl Flight {
    /// How many numbers there are.
    pub const COUNT: usize = 9;
    /// Their names, in the order of `numbers`.
    pub const NAMES: [&str; Self::COUNT] = [
        "height",
        "speed",
        "climb angle",
        "track",
        "angle of attack",
        "sideslip",
        "bank",
        "turn rate",
        "pull-up rate",
    ];

    pub(crate) fn numbers(&self) -> [Number; Self::COUNT] {
        [
            self.height,
            self.speed,
            self.climb,
            self.track,
            self.angle_of_attack,
            self.sideslip,
            self.bank,
            self.turn_rate,
            self.pull_up,
        ]
    }

    pub(crate) fn numbers_mut(&mut self) -> [&mut Number; Self::COUNT] {
        [
            &mut self.height,
            &mut self.speed,
            &mut self.climb,
            &mut self.track,
            &mut self.angle_of_attack,
            &mut self.sideslip,
            &mut self.bank,
            &mut self.turn_rate,
            &mut self.pull_up,
        ]
    }

    /// The flight that the vehicle `body` has in this state, with all numbers given. Its speed is
    /// that through the air. Nothing of it turns: turn rate and pull-up are zero.
    ///
    /// # Errors
    ///
    /// When the state is of another model, or when it has no such body.
    pub fn of(model: &Arc<Model<f64>>, state: &State<f64>, body: usize) -> Result<Self, TrimError> {
        Self::seen_by(&mut Evaluator::new(Arc::clone(model)), state, body)
    }

    /// The same with an evaluator, which then has the accelerations of the state.
    pub(crate) fn seen_by(
        evaluator: &mut Evaluator<f64>,
        state: &State<f64>,
        body: usize,
    ) -> Result<Self, TrimError> {
        evaluator.accelerations(state)?;
        let Some(motion) = evaluator.workspace().bodies().get(body).filter(|_| body > 0) else {
            return Err(TrimError::new(format!("the model has no vehicle with the body {body}")));
        };
        let attitude = motion.pose.rotation;
        let [height, speed, attack, sideslip] =
            [Measure::Height, Measure::Airspeed, Measure::AngleOfAttack, Measure::Sideslip]
                .map(|measure| evaluator.measure(state, body, &measure));
        let [climb, track, attack, sideslip, bank] = if speed < AT_REST {
            // The path is level, and the nose turns up from it about the axis to the left.
            let [nose, left] = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
            let (nose, left) = (attitude * nose, attitude * left);
            let bank = left.z.clamp(-1.0, 1.0).asin();
            let track = (-left.x).atan2(left.y);
            let level = Vec3::new(track.cos(), track.sin(), 0.0);
            let up = level.cross(left);
            [0.0, track, nose.dot(up).atan2(nose.dot(level)), 0.0, bank]
        } else {
            // What `place` does, backwards.
            let back = Quat::from_axis_angle(Vec3::new(0.0, 1.0, 0.0), attack)
                * Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), -sideslip);
            let along = attitude * back.rotate(Vec3::new(1.0, 0.0, 0.0));
            let left = attitude * back.rotate(Vec3::new(0.0, 1.0, 0.0));
            let track = along.y.atan2(along.x);
            let level = Vec3::new(-track.sin(), track.cos(), 0.0);
            let bank = left.dot(along.cross(level)).atan2(left.dot(level));
            [along.z.clamp(-1.0, 1.0).asin(), track, attack, sideslip, bank]
        };
        Ok(Self {
            height: Number::Given(height),
            speed: Number::Given(if speed < AT_REST { 0.0 } else { speed }),
            speed_of: SpeedOf::Air,
            climb: Number::Given(climb),
            track: Number::Given(track),
            angle_of_attack: Number::Given(attack),
            sideslip: Number::Given(sideslip),
            bank: Number::Given(bank),
            turn_rate: Number::Given(0.0),
            pull_up: Number::Given(0.0),
        })
    }

    /// At rest above the ground, also in wind. Pitch and bank are free, height and heading stay.
    #[must_use]
    pub fn hover() -> Self {
        Self {
            height: Number::Kept,
            speed: Number::Given(0.0),
            speed_of: SpeedOf::Ground,
            climb: Number::Given(0.0),
            track: Number::Kept,
            angle_of_attack: Number::free(0.0, -FRAC_PI_2, FRAC_PI_2),
            sideslip: Number::Given(0.0),
            bank: Number::free(0.0, -FRAC_PI_2, FRAC_PI_2),
            turn_rate: Number::Given(0.0),
            pull_up: Number::Given(0.0),
        }
    }

    /// Straight and level with this speed through the air. The angle of attack is free, and the
    /// bank too, without sideslip.
    #[must_use]
    pub fn level(speed: f64) -> Self {
        Self {
            speed: Number::Given(speed),
            speed_of: SpeedOf::Air,
            angle_of_attack: Number::free(0.05, -FRAC_PI_2, FRAC_PI_2),
            ..Self::hover()
        }
    }

    /// Straight along a path with this angle above the horizon, or below it if that is negative.
    #[must_use]
    pub fn climb(speed: f64, angle: f64) -> Self {
        Self { climb: Number::Given(angle), ..Self::level(speed) }
    }

    /// Straight along the path that the vehicle takes by itself, as without an engine.
    #[must_use]
    pub fn glide(speed: f64) -> Self {
        Self { climb: Number::free(-0.1, -FRAC_PI_2, FRAC_PI_2), ..Self::level(speed) }
    }

    /// A level turn without sideslip with this rate in rad/s, positive to the left. The bank
    /// follows from it.
    #[must_use]
    pub fn turn(speed: f64, rate: f64) -> Self {
        Self { turn_rate: Number::Given(rate), ..Self::level(speed) }
    }

    /// The same with this bank, positive to the right. The rate follows from it.
    #[must_use]
    pub fn banked_turn(speed: f64, bank: f64) -> Self {
        Self {
            bank: Number::Given(bank),
            turn_rate: Self::rate_for(speed, bank),
            ..Self::level(speed)
        }
    }

    /// The rate of a turn with this bank, to be found.
    pub(crate) fn rate_for(speed: f64, bank: f64) -> Number {
        // A coordinated turn has about this rate.
        let start = -9.81 * bank.tan() / speed.max(1.0);
        Number::free(start.clamp(-PI, PI), -PI, PI)
    }

    /// The lowest point of a pull-up, where the path bends upwards with this rate in rad/s.
    #[must_use]
    pub fn pull_up(speed: f64, rate: f64) -> Self {
        Self { pull_up: Number::Given(rate), ..Self::level(speed) }
    }

    /// At rest on the ground. Height, pitch and bank are free. The height begins near this
    /// one, where the ground carries the vehicle.
    #[must_use]
    pub fn on_ground(height: f64) -> Self {
        Self {
            height: Number::Free(Unknown {
                start: height,
                range: Range { lower: -f64::INFINITY, upper: f64::INFINITY },
                scale: 0.05,
            }),
            angle_of_attack: Number::free(0.0, -0.7, 0.7),
            bank: Number::free(0.0, -0.7, 0.7),
            ..Self::hover()
        }
    }
}

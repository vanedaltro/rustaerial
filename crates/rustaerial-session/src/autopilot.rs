//! An autopilot: it holds a vehicle still in the air by itself, or moves it at a steady speed.
//!
//! It is the action level `velocity`, with what a person without sticks needs around it. The
//! speeds are seen from the vehicle, and one that lies on the ground takes off first.

use rustaerial::env::{Pilot, Value};
use rustaerial::math::{Quat, Vec3};
use rustaerial::model::State;
use serde::{Deserialize, Serialize};

use crate::fly::Hands;
use crate::{FlyRequest, Session, SessionError};

/// How the vehicle should move, seen from itself. All at zero is to stand still in the air.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Course {
    /// The speed to where it looks, in m/s. Below zero it flies back.
    pub ahead: f64,
    /// The speed to its left, in m/s.
    pub left: f64,
    /// The speed up, in m/s.
    pub up: f64,
    /// How fast it turns to the left, in rad/s.
    pub turn: f64,
}

impl Course {
    /// The most of each number. More is cut to it.
    pub const MOST: Self = Self { ahead: 3.0, left: 3.0, up: 2.0, turn: 2.0 };
}

/// What the autopilot does now.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Autopilot {
    /// What it was told.
    pub course: Course,
    /// Whether it still climbs from the ground. Only then it moves up by itself.
    pub is_taking_off: bool,
}

/// So far it climbs from the ground, in m, and so fast, in m/s.
const RISE: f64 = 1.0;
const CLIMB: f64 = 0.5;
/// It has caught the vehicle when it was slower than this, in m/s, for this time in s. At the
/// start and at the top of a bounce a vehicle is slow only for a moment.
const CALM_SPEED: f64 = 0.1;
const CALM_TIME: f64 = 0.5;
/// The least height of the unit vector along its rotors with which a vehicle on the ground
/// can take off. It is 60 degrees.
const LEAST_UPRIGHT: f64 = 0.5;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// It may still fall onto the ground. Has how long it was calm.
    Catching(f64),
    /// It climbs from the ground to this height.
    TakingOff(f64),
    Flying,
}

/// What an autopilot remembers.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Captain {
    course: Course,
    phase: Phase,
}

impl Captain {
    fn new() -> Self {
        Self { course: Course::default(), phase: Phase::Catching(0.0) }
    }

    pub fn told(&self) -> Autopilot {
        let is_taking_off = matches!(self.phase, Phase::TakingOff(_));
        Autopilot { course: self.course, is_taking_off }
    }

    /// The vehicle is at the start again. What the autopilot was told stays.
    pub fn restart(&mut self) {
        self.phase = Phase::Catching(0.0);
    }

    /// Whether it wants to know what the vehicle touches. That costs too much for every step.
    pub fn is_looking(&self) -> bool {
        matches!(self.phase, Phase::Catching(_)) && self.course.up == 0.0
    }

    /// The action of the level `velocity` for the next step.
    pub fn action(
        &mut self,
        pilot: &Pilot<f64>,
        state: &State<f64>,
        is_touching: bool,
        timestep: f64,
    ) -> [f64; 4] {
        let vehicle = pilot.vehicle();
        let height = state.positions[vehicle.positions + 2];
        let [x, y, z] = [0, 1, 2].map(|axis| state.velocities[vehicle.velocities + axis]);
        self.phase = match self.phase {
            // Whoever says up or down knows where it shall be.
            _ if self.course.up != 0.0 => Phase::Flying,
            Phase::Catching(_) if is_touching => Phase::TakingOff(height + RISE),
            Phase::Catching(calm) if Vec3::new(x, y, z).norm() < CALM_SPEED => {
                let calm = calm + timestep;
                if calm < CALM_TIME { Phase::Catching(calm) } else { Phase::Flying }
            }
            Phase::Catching(_) => Phase::Catching(0.0),
            Phase::TakingOff(to) if height >= to => Phase::Flying,
            other => other,
        };
        let Course { ahead, left, mut up, turn } = self.course;
        if matches!(self.phase, Phase::TakingOff(_)) {
            up = CLIMB;
        }
        // The engine wants speeds in the axes of the world.
        let forward = attitude(pilot, state).rotate(Vec3::new(1.0, 0.0, 0.0));
        let (sin, cos) = forward.y.atan2(forward.x).sin_cos();
        let most = Course::MOST;
        [
            (ahead * cos - left * sin) / most.ahead,
            (ahead * sin + left * cos) / most.left,
            up / most.up,
            turn / most.turn,
        ]
    }
}

fn attitude(pilot: &Pilot<f64>, state: &State<f64>) -> Quat<f64> {
    let [w, x, y, z] = [3, 4, 5, 6].map(|slot| state.positions[pilot.vehicle().positions + slot]);
    Quat { w, x, y, z }
}

/// What 1 means for the level `velocity`: the numbers of [`Course::MOST`], which are also those
/// that the level has by itself.
pub(crate) fn settings() -> [(&'static str, Value); 2] {
    let list = |numbers: [f64; 3]| Value::List(numbers.map(Value::Number).into());
    let Course { ahead, left, up, turn } = Course::MOST;
    [("most_speed", list([ahead, left, up])), ("most_rate", list([5.0, 5.0, turn]))]
}

impl Session {
    /// From now on an autopilot flies copy 0: it gives the control values of the vehicle before
    /// every step, and holds it still in the air until [`set_course`](Self::set_course) says
    /// something else. It catches a vehicle that falls, and one that lies on the ground climbs
    /// by a metre first. Without the name of a body with a free joint it flies the first one.
    ///
    /// [`stop_flying`](Self::stop_flying) lets go. A reset does not end it.
    ///
    /// # Errors
    ///
    /// When there is no such vehicle, it cannot be flown, or it lies on its side.
    pub fn hover(&mut self, vehicle: Option<&str>) -> Result<(), SessionError> {
        let hands = self.autopilot(vehicle)?;
        let refused =
            |error: rustaerial::model::StateError| SessionError::Engine(error.to_string());
        let mut state = State::new(self.simulation.model());
        self.simulation.states().load(0, &mut state).map_err(refused)?;
        let up = attitude(&hands.pilot, &state).rotate(Vec3::new(0.0, 0.0, 1.0));
        if up.z < LEAST_UPRIGHT && self.is_touching(&hands.pilot) {
            let problem = "it cannot take off, because it lies on its side or its back. Reset it";
            return Err(SessionError::Request(problem.into()));
        }
        self.hands = Some(hands);
        Ok(())
    }

    /// Whether [`hover`](Self::hover) can fly the first vehicle of this model, when it is
    /// upright.
    #[must_use]
    pub fn can_hover(&self) -> bool {
        self.autopilot(None).is_ok()
    }

    fn autopilot(&self, vehicle: Option<&str>) -> Result<Hands, SessionError> {
        self.check_is_ours()?;
        let vehicle = vehicle.map(str::to_owned);
        let request = FlyRequest { level: "velocity".into(), vehicle };
        let mut hands = Hands::new(self.simulation.model(), &request)?;
        hands.captain = Some(Captain::new());
        Ok(hands)
    }

    /// Tells the autopilot how the vehicle should move from now on.
    ///
    /// # Errors
    ///
    /// When there is no autopilot, or a number is not finite.
    pub fn set_course(&mut self, course: Course) -> Result<(), SessionError> {
        let captain = self.hands.as_mut().and_then(|hands| hands.captain.as_mut());
        let Some(captain) = captain else {
            return Err(SessionError::Request("no autopilot flies the vehicle".into()));
        };
        let Course { ahead, left, up, turn } = course;
        if ![ahead, left, up, turn].iter().all(|number| number.is_finite()) {
            return Err(SessionError::Request("a course has finite numbers".into()));
        }
        let within = |number: f64, most: f64| number.clamp(-most, most);
        captain.course = Course {
            ahead: within(ahead, Course::MOST.ahead),
            left: within(left, Course::MOST.left),
            up: within(up, Course::MOST.up),
            turn: within(turn, Course::MOST.turn),
        };
        Ok(())
    }

    /// Whether the vehicle touches anything but itself. This calculates all contacts again.
    pub(crate) fn is_touching(&mut self, pilot: &Pilot<f64>) -> bool {
        let model = std::sync::Arc::clone(self.simulation.model());
        let own = &pilot.vehicle().bodies;
        self.simulation.contacts(0).is_ok_and(|contacts| {
            contacts.iter().any(|contact| {
                let [first, second] = contact.bodies.map(|body| own.contains(&body));
                first != second && contact.is_touching(&model)
            })
        })
    }
}

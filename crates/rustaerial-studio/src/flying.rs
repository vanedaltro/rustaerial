//! From sticks and keys to what a vehicle should do.
//!
//! Both sticks do what most people who fly drones are used to ("mode 2"): the left one climbs
//! and turns, the right one goes forward and sideways.

use std::time::Duration;

/// How a person flies. These are the action levels of `rustaerial-env` that make sense with
/// two sticks. The controllers behind them are the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    /// The sticks give speeds. It stops when they are let go.
    Velocity,
    /// The sticks give tilt and thrust. It is level when they are let go, but drifts.
    Attitude,
    /// The sticks give turn rates and thrust. It stays tilted when they are let go.
    Rates,
}

impl Level {
    /// All levels, the easiest first.
    pub const ALL: [Self; 3] = [Self::Velocity, Self::Attitude, Self::Rates];

    /// Its name in the engine.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Velocity => "velocity",
            Self::Attitude => "attitude",
            Self::Rates => "rates",
        }
    }

    /// Its name for people.
    #[must_use]
    pub fn title(self) -> &'static str {
        match self {
            Self::Velocity => "Speed",
            Self::Attitude => "Tilt",
            Self::Rates => "Turn rates",
        }
    }

    /// What it feels like.
    #[must_use]
    pub fn description(self) -> &'static str {
        match self {
            Self::Velocity => "The sticks give speeds. It stops when you let go.",
            Self::Attitude => {
                "The sticks give tilt and thrust. Let go, and it is level but drifts."
            }
            Self::Rates => {
                "The sticks give turn rates and thrust. It stays tilted when you let go."
            }
        }
    }

    /// The next one, and after the last the first.
    #[must_use]
    pub fn next(self) -> Self {
        match self {
            Self::Velocity => Self::Attitude,
            Self::Attitude => Self::Rates,
            Self::Rates => Self::Velocity,
        }
    }

    /// The action of the engine, in its axes: x forward, y left and z up. `heading` is where
    /// the vehicle looks, in radians around z from the x axis of the world. Speeds need it,
    /// because the engine wants them in the axes of the world.
    #[must_use]
    pub fn action(self, sticks: Sticks, heading: f64) -> [f64; 4] {
        // To turn right is to turn backwards around z, which goes up.
        let Sticks { right, forward, turn, climb } = sticks;
        match self {
            Self::Rates | Self::Attitude => [climb, right, forward, -turn],
            Self::Velocity => {
                let (sin, cos) = heading.sin_cos();
                let east = forward * cos + right * sin;
                [east, forward * sin - right * cos, climb, -turn]
            }
        }
    }
}

/// What a person wants, each from -1 to 1. All at zero is to hover.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sticks {
    /// To the right. The right stick sideways.
    pub right: f64,
    /// Forward. The right stick up.
    pub forward: f64,
    /// Turn to the right. The left stick sideways.
    pub turn: f64,
    /// Climb, or more thrust. The left stick up.
    pub climb: f64,
}

impl Sticks {
    /// From the positions of the left and the right stick of a gamepad, to the right and up.
    #[must_use]
    pub fn from_pad(left: [f64; 2], right: [f64; 2]) -> Self {
        let ([turn, climb], [right, forward]) = (settle(left), settle(right));
        Self { right, forward, turn, climb }
    }

    /// Keys and sticks together.
    fn plus(self, other: Self) -> Self {
        let sum = |a: f64, b: f64| (a + b).clamp(-1.0, 1.0);
        Self {
            right: sum(self.right, other.right),
            forward: sum(self.forward, other.forward),
            turn: sum(self.turn, other.turn),
            climb: sum(self.climb, other.climb),
        }
    }
}

/// So far a stick can be from its middle and still count as let go. Cheap and worn ones do
/// not come back to it.
pub const DEAD_ZONE: f64 = 0.12;

/// Takes the dead zone away and makes small movements finer. Behind the dead zone it begins
/// at zero, so nothing jumps, and the edge is still the full range. The zone is round:
/// otherwise a stick would stick to its axes.
fn settle([x, y]: [f64; 2]) -> [f64; 2] {
    let length = x.hypot(y);
    if !length.is_finite() || length <= DEAD_ZONE {
        return [0.0; 2];
    }
    let part = ((length - DEAD_ZONE) / (1.0 - DEAD_ZONE)).min(1.0);
    let scale = part * (0.4 + 0.6 * part * part) / length;
    [x * scale, y * scale]
}

/// A key that flies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs, reason = "they say it")]
pub enum FlightKey {
    Climb,
    Sink,
    TurnLeft,
    TurnRight,
    Forward,
    Back,
    Left,
    Right,
}

impl FlightKey {
    /// All of them, with the name that GPUI has for the key, and what it does.
    pub const ALL: [(Self, &'static str, &'static str); 8] = [
        (Self::Climb, "w", "Climb"),
        (Self::Sink, "s", "Sink"),
        (Self::TurnLeft, "a", "Turn left"),
        (Self::TurnRight, "d", "Turn right"),
        (Self::Forward, "up", "Forward"),
        (Self::Back, "down", "Back"),
        (Self::Left, "left", "Left"),
        (Self::Right, "right", "Right"),
    ];

    /// The flight key with this name, if it is one.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|(_, key, _)| *key == name).map(|(key, ..)| key)
    }
}

/// How far a key goes. It has no way between, so it stays away from the limits.
const KEY_REACH: f64 = 0.6;
/// How long a key needs for all of that, and to come back.
const KEY_TIME: Duration = Duration::from_millis(200);

/// The hands on the keyboard and the gamepad.
#[derive(Clone, Debug, Default)]
pub struct Hands {
    held: Vec<FlightKey>,
    /// What the keys give now. It moves towards what is held.
    keys: Sticks,
}

impl Hands {
    /// A key goes down. Systems repeat this while it is held, which does not matter.
    pub fn press(&mut self, key: FlightKey) {
        if !self.held.contains(&key) {
            self.held.push(key);
        }
    }

    /// A key goes up.
    pub fn release(&mut self, key: FlightKey) {
        self.held.retain(|held| *held != key);
    }

    /// Lets go of all keys at once, for when another window gets the keyboard and nobody
    /// hears any more that they go up.
    pub fn release_all(&mut self) {
        *self = Self::default();
    }

    /// Goes on by some time, and says what is wanted, together with a gamepad.
    pub fn go_on(&mut self, time: Duration, pad: Option<Sticks>) -> Sticks {
        let most = KEY_REACH * time.as_secs_f64() / KEY_TIME.as_secs_f64();
        let reach = |plus, minus| {
            let is_held = |key| f64::from(u8::from(self.held.contains(&key)));
            KEY_REACH * (is_held(plus) - is_held(minus))
        };
        let move_to = |from: f64, to: f64| from + (to - from).clamp(-most, most);
        self.keys = Sticks {
            right: move_to(self.keys.right, reach(FlightKey::Right, FlightKey::Left)),
            forward: move_to(self.keys.forward, reach(FlightKey::Forward, FlightKey::Back)),
            turn: move_to(self.keys.turn, reach(FlightKey::TurnRight, FlightKey::TurnLeft)),
            climb: move_to(self.keys.climb, reach(FlightKey::Climb, FlightKey::Sink)),
        };
        self.keys.plus(pad.unwrap_or_default())
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use rustaerial_session::{Change, Data, FlyRequest, LoadRequest, Session};

    use super::*;

    #[test]
    fn a_stick_that_is_let_go_does_nothing_and_a_full_one_everything() {
        for rest in [[0.0, 0.0], [0.1, -0.05], [-0.08, 0.08], [f64::NAN, 0.0]] {
            assert_eq!(Sticks::from_pad(rest, rest), Sticks::default());
        }
        let full = Sticks::from_pad([1.0, 0.0], [0.0, -1.0]);
        let expected = Sticks { turn: 1.0, forward: -1.0, ..Sticks::default() };
        assert!((full.turn - 1.0).abs() < 1e-12 && (full.forward + 1.0).abs() < 1e-12);
        assert_eq!((full.climb, full.right), (expected.climb, expected.right));
        // A corner is beyond the edge of a round zone, and still not more than everything.
        let corner = settle([1.0, 1.0]);
        assert!(corner[0].hypot(corner[1]) <= 1.0 + 1e-12);
        // It rises all the way, from nothing.
        let mut last = 0.0;
        for step in 1..=100 {
            let [now, _] = settle([DEAD_ZONE + (1.0 - DEAD_ZONE) * f64::from(step) / 100.0, 0.0]);
            assert!(now > last && now - last < 0.03, "{last} {now}");
            last = now;
        }
    }

    #[test]
    fn keys_rise_and_fall_smoothly() {
        let mut hands = Hands::default();
        hands.press(FlightKey::Climb);
        hands.press(FlightKey::Climb);
        let tick = KEY_TIME / 10;
        let first = hands.go_on(tick, None).climb;
        assert!((first - KEY_REACH / 10.0).abs() < 1e-12);
        for _ in 0..20 {
            hands.go_on(tick, None);
        }
        assert_eq!(hands.go_on(tick, None).climb, KEY_REACH);
        // Both together are nothing.
        hands.press(FlightKey::Sink);
        assert_eq!(hands.go_on(KEY_TIME, None).climb, 0.0);
        hands.release(FlightKey::Climb);
        assert_eq!(hands.go_on(KEY_TIME, None).climb, -KEY_REACH);
        hands.release_all();
        assert_eq!(hands.go_on(tick, None), Sticks::default());
        // A gamepad adds to it, up to the limit.
        hands.press(FlightKey::Right);
        let pad = Sticks { right: 0.8, turn: -0.3, ..Sticks::default() };
        let both = hands.go_on(KEY_TIME, Some(pad));
        assert_eq!((both.right, both.turn), (1.0, -0.3));
        assert_eq!(FlightKey::from_name("w"), Some(FlightKey::Climb));
        assert_eq!(FlightKey::from_name("x"), None);
    }

    /// Flies half a second with these sticks, and returns the position, the velocity and how
    /// fast it turns. The vehicle looks along y of the world.
    fn fly(level: Level, sticks: Sticks) -> [Vec<f64>; 3] {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let turned = Data::Vector(vec![half, 0.0, 0.0, half]);
        let to = |path: &str, to| Change { path: path.into(), to, copy: None };
        // With rotors that carry it from the start. Otherwise it falls until they turn.
        let hover = Session::load(&LoadRequest::file(path)).unwrap().hover_control().unwrap();
        let changes = vec![
            Change::new("actuator/*/control", hover.unwrap()),
            to("body/chassis/attitude", turned),
            to("body/chassis/position", Data::Vector(vec![0.0, 0.0, 50.0])),
        ];
        let request = LoadRequest { changes, settle_rotors: true, ..LoadRequest::file(path) };
        let mut session = Session::load(&request).unwrap();
        session.fly(&FlyRequest::new(level.name())).unwrap();
        session.steer(&level.action(sticks, FRAC_PI_2)).unwrap();
        session.step(250).unwrap();
        ["position", "velocity", "angular_velocity"]
            .map(|name| format!("body/chassis/{name}"))
            .map(|path| session.read(&path, 0).unwrap().numbers().unwrap())
    }

    /// The scenario of the specification: the sticks fly the vehicle, and in the direction in
    /// which they are pushed.
    #[test]
    fn every_stick_does_what_it_should_at_every_level() {
        let part = Sticks::default();
        for level in Level::ALL {
            // It looks along y, so its right is x.
            let [at, speed, _] = fly(level, Sticks { right: 0.3, ..part });
            assert!(at[0] > 0.05 && speed[0] > 0.2 && at[1].abs() < 0.03, "{level:?} {at:?}");
            let [at, speed, _] = fly(level, Sticks { forward: 0.3, ..part });
            assert!(at[1] > 0.05 && speed[1] > 0.2 && at[0].abs() < 0.03, "{level:?} {at:?}");
            let [at, _, rates] = fly(level, Sticks { turn: 0.5, ..part });
            assert!(rates[2] < -0.3 && at[0].hypot(at[1]) < 0.05, "{level:?} {rates:?}");
            let [at, speed, _] = fly(level, Sticks { climb: 0.3, ..part });
            assert!(at[2] > 50.05 && speed[2] > 0.2, "{level:?} {at:?}");
            let [at, ..] = fly(level, part);
            assert!((at[2] - 50.0).abs() < 0.01, "{level:?} {at:?}");
        }
    }
}

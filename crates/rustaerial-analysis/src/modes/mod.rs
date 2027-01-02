//! Ready settings for usual trims: the modes that JSBSim has.
//!
//! A [`Mode`] says which accelerations vanish and what is moved for that, as pairs. JSBSim solves
//! one pair after the other, so each acceleration there has a partner. Our solver takes all of them
//! together, and only the two lists matter, not who belongs to whom. Everything that a mode does
//! not move stays as it is in the state from which the trim begins: speed, path, height and
//! sideslip, and all other commands.
//!
//! ```no_run
//! # use std::sync::Arc;
//! use rustaerial_analysis::{Trimmer, modes::Mode};
//! # use rustaerial_model::State;
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let loaded = rustaerial_format::load_file("examples/aircraft/sailplane/sailplane.xml")?;
//! # let model = Arc::new(loaded.model);
//! # let start = State::new(&model);
//! let trim = Mode::Longitudinal.trim(&model, 0, &loaded.builder.aircraft()[0], &start)?;
//! let found = Trimmer::new(model, &trim)?.find(&start)?;
//! # Ok(())
//! # }
//! ```
//!
//! What is different from JSBSim, and why, is in `docs/notes/jsbsim-trim.md`.

use std::sync::Arc;

use rustaerial_model::aircraft::AircraftSpec;
use rustaerial_model::{Model, Range, State};

use crate::solve::Search;
use crate::{
    Axes, Condition, Control, Evaluator, Flight, JointRule, Measure, Number, Preference, Trim,
    TrimError,
};

/// Something that has to come to a value. Accelerations are those in the axes of the body, where a
/// steady turn has none.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Vanish {
    /// The acceleration forward: `udot`.
    Forward,
    /// The one to the side: `vdot`.
    Side,
    /// The one upwards: `wdot`.
    Up,
    /// The angular one in roll: `pdot`.
    Roll,
    /// The one in pitch: `qdot`.
    Pitch,
    /// The one in yaw: `rdot`.
    Yaw,
    /// The angle between the nose and the path through the air, seen from above: `hmgt`.
    HeadingToPath,
    /// The difference of `forces/load-factor`, which is the lift in multiples of the weight, from
    /// this value: `nlf`.
    LoadFactor(f64),
}

/// Something that a [`Mode`] moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Move {
    /// The command of all throttles together. An aircraft without an engine that is simulated
    /// [glides](Self::PathAngle) instead.
    Throttle,
    /// The sideslip, up to 30 degrees.
    Sideslip,
    /// The angle of attack, within the limits that the aircraft gives for it, or else from -5 to
    /// 20 degrees.
    AngleOfAttack,
    /// `fcs/elevator-cmd-norm`.
    Elevator,
    /// `fcs/aileron-cmd-norm`.
    Aileron,
    /// `fcs/rudder-cmd-norm`.
    Rudder,
    /// `fcs/pitch-trim-cmd-norm`.
    PitchTrim,
    /// `fcs/roll-trim-cmd-norm`.
    RollTrim,
    /// `fcs/yaw-trim-cmd-norm`.
    YawTrim,
    /// The height, with the ground in reach.
    Height,
    /// How much the nose is above the horizon. In flight the angle of attack stays, so the path
    /// turns with it.
    PitchAngle,
    /// The bank, up to 30 degrees to both sides of what it is.
    Bank,
    /// The angle of the path above the horizon, up to 80 degrees.
    PathAngle,
    /// The direction of the path, up to 30 degrees to both sides of what it is.
    Heading,
}

/// A way to trim an aircraft with the elements of JSBSim, by the name that JSBSim has for it.
#[derive(Clone, Debug, PartialEq)]
pub enum Mode {
    /// Straight flight, seen in the plane of symmetry: angle of attack, throttle and pitch trim.
    Longitudinal,
    /// Straight flight with the sideslip that there is: also bank, aileron and rudder.
    Full,
    /// At rest on the ground: height, pitch and bank.
    Ground,
    /// The lowest point of a pull-up with this load factor: as [`Full`](Self::Full), with the
    /// nose in the direction of the path.
    PullUp(f64),
    /// A turn with the bank that there is, and the rate that belongs to it without sideslip: angle
    /// of attack, throttle, pitch trim, sideslip, aileron and rudder.
    Turn,
    /// Any pairs.
    Custom(Vec<(Vanish, Move)>),
}

impl Mode {
    /// What vanishes, and what is moved for it.
    #[must_use]
    pub fn pairs(&self) -> Vec<(Vanish, Move)> {
        let flight = [
            (Vanish::Up, Move::AngleOfAttack),
            (Vanish::Forward, Move::Throttle),
            (Vanish::Pitch, Move::PitchTrim),
        ];
        let surfaces = [(Vanish::Roll, Move::Aileron), (Vanish::Yaw, Move::Rudder)];
        let side = |by| [(Vanish::Side, by)];
        match self {
            Self::Longitudinal => flight.to_vec(),
            Self::Full => [&flight[..], &side(Move::Bank), &surfaces].concat(),
            Self::Ground => vec![
                (Vanish::Up, Move::Height),
                (Vanish::Pitch, Move::PitchAngle),
                (Vanish::Roll, Move::Bank),
            ],
            // JSBSim takes the load factor in the place of the upward acceleration. It is that of
            // the lift alone, and without the part of the thrust the flight would not be steady.
            Self::PullUp(_) => {
                let nose = [(Vanish::HeadingToPath, Move::Sideslip)];
                [&flight[..], &nose, &side(Move::Bank), &surfaces].concat()
            }
            Self::Turn => [&flight[..], &side(Move::Sideslip), &surfaces].concat(),
            Self::Custom(pairs) => pairs.clone(),
        }
    }

    /// The trim for an aircraft. `aircraft` is its number in the model, `spec` what it was built
    /// from, and `start` the state from which the search will begin.
    ///
    /// # Errors
    ///
    /// - When there is no such aircraft, or when it has none of the commands that the mode moves.
    /// - When something vanishes or moves twice.
    /// - When a turn or a pull-up begins without speed.
    pub fn trim(
        &self,
        model: &Arc<Model<f64>>,
        aircraft: usize,
        spec: &AircraftSpec,
        start: &State<f64>,
    ) -> Result<Trim, TrimError> {
        let Some(body) = model.aircraft().get(aircraft).map(|aircraft| aircraft.body) else {
            return Err(TrimError::new(format!("there is no aircraft with the number {aircraft}")));
        };
        let mut evaluator = Evaluator::new(Arc::clone(model));
        let now = Flight::seen_by(&mut evaluator, start, body)?;
        let mut settings = Settings {
            model,
            aircraft,
            spec,
            attack: limits_of_attack(&evaluator, start, body, aircraft, spec),
            now,
            moved: Vec::new(),
            trim: Trim {
                body,
                flight: now,
                controls: Vec::new(),
                joints: Vec::<(usize, JointRule)>::new(),
                axes: Axes::NONE,
                conditions: Vec::new(),
                preference: Preference::Nearest,
                may_touch: false,
                search: Search::default(),
            },
        };
        if *self == Self::Ground {
            settings.now = Flight { height: now.height, ..Flight::on_ground(0.0) };
            settings.trim.flight = Flight {
                angle_of_attack: Number::Given(0.0),
                bank: Number::Given(0.0),
                ..settings.now
            };
        }
        for (vanish, by) in self.pairs() {
            settings.demand(vanish)?;
            settings.free(by)?;
        }
        settings.bend(self, evaluator.measure(start, body, &Measure::Roll))?;
        Ok(settings.trim)
    }
}

/// A trim while a mode is read.
struct Settings<'a> {
    model: &'a Arc<Model<f64>>,
    aircraft: usize,
    spec: &'a AircraftSpec,
    /// The limits of the angle of attack.
    attack: Range<f64>,
    /// The flight at the start.
    now: Flight,
    moved: Vec<Move>,
    trim: Trim,
}

impl Settings<'_> {
    fn demand(&mut self, vanish: Vanish) -> Result<(), TrimError> {
        let axes = &mut self.trim.axes;
        let axis = match vanish {
            Vanish::Forward => &mut axes.forward,
            Vanish::Side => &mut axes.left,
            Vanish::Up => &mut axes.up,
            Vanish::Roll => &mut axes.roll,
            Vanish::Pitch => &mut axes.pitch,
            Vanish::Yaw => &mut axes.yaw,
            Vanish::HeadingToPath => {
                return self.ask(Measure::Heading, value_of(self.now.track));
            }
            Vanish::LoadFactor(value) => {
                let found = Measure::property(self.aircraft, self.spec, "forces/load-factor");
                let missing = || TrimError::new("the aircraft has no load factor");
                return self.ask(found.ok_or_else(missing)?, value);
            }
        };
        if std::mem::replace(axis, true) {
            return Err(TrimError::new(format!("{vanish:?} is asked for twice in the mode")));
        }
        Ok(())
    }

    fn ask(&mut self, measure: Measure, value: f64) -> Result<(), TrimError> {
        if self.trim.conditions.iter().any(|other| other.measure == measure) {
            return Err(TrimError::new("a mode can ask only once for each value"));
        }
        self.trim.conditions.push(Condition { measure, value, scale: 1.0 });
        Ok(())
    }

    fn free(&mut self, by: Move) -> Result<(), TrimError> {
        let by = match by {
            Move::Throttle if self.spec.engines.is_empty() => Move::PathAngle,
            other => other,
        };
        let is_at_rest = self.now.speed == Number::Given(0.0);
        let now = &self.now;
        let flight = &mut self.trim.flight;
        let around = |number: Number, by: f64| {
            let start = value_of(number);
            Number::free(start, start - by, start + by)
        };
        let within = |number: Number, lower: f64, upper: f64| {
            Number::free(value_of(number).clamp(lower, upper), lower, upper)
        };
        let most = |degrees: f64| degrees.to_radians();
        // At rest the angle of attack is the one of the nose above the horizon.
        let place = match by {
            Move::PitchAngle if is_at_rest => Move::AngleOfAttack,
            Move::PitchAngle => Move::PathAngle,
            other => other,
        };
        if self.moved.contains(&place) {
            return Err(TrimError::new(format!(
                "{by:?} is moved twice in the mode, as also happens to the path if the throttle \
                 of an aircraft without an engine is moved"
            )));
        }
        self.moved.push(place);
        let name = match by {
            Move::Sideslip => {
                flight.sideslip = within(now.sideslip, -most(30.0), most(30.0));
                return Ok(());
            }
            Move::AngleOfAttack => {
                let Range { lower, upper } = self.attack;
                flight.angle_of_attack = within(now.angle_of_attack, lower, upper);
                return Ok(());
            }
            Move::PitchAngle if is_at_rest => {
                flight.angle_of_attack = within(now.angle_of_attack, -0.7, 0.7);
                return Ok(());
            }
            Move::PitchAngle => {
                flight.climb = around(now.climb, 0.7);
                return Ok(());
            }
            Move::PathAngle => {
                flight.climb = within(now.climb, -most(80.0), most(80.0));
                return Ok(());
            }
            Move::Bank => {
                flight.bank = around(now.bank, most(30.0));
                return Ok(());
            }
            Move::Heading => {
                flight.track = around(now.track, most(30.0));
                return Ok(());
            }
            Move::Height => {
                flight.height = Flight::on_ground(value_of(now.height)).height;
                self.trim.may_touch = true;
                return Ok(());
            }
            Move::Throttle => return self.free_throttles(),
            Move::Elevator => "fcs/elevator-cmd-norm",
            Move::Aileron => "fcs/aileron-cmd-norm",
            Move::Rudder => "fcs/rudder-cmd-norm",
            Move::PitchTrim => "fcs/pitch-trim-cmd-norm",
            Move::RollTrim => "fcs/roll-trim-cmd-norm",
            Move::YawTrim => "fcs/yaw-trim-cmd-norm",
        };
        let control = Control::property(self.model, self.aircraft, self.spec, name)?;
        self.trim.controls.push(control);
        Ok(())
    }

    fn free_throttles(&mut self) -> Result<(), TrimError> {
        self.trim.controls.push(Control::throttles(self.model, self.aircraft, self.spec)?);
        Ok(())
    }

    /// Bends the path of a pull-up and of a turn.
    fn bend(&mut self, mode: &Mode, roll: f64) -> Result<(), TrimError> {
        let load = match mode {
            Mode::PullUp(load) => Some(*load),
            Mode::Turn => None,
            _ => return Ok(()),
        };
        let (speed, gravity) = (value_of(self.now.speed), self.model.options().gravity.norm());
        if speed == 0.0 {
            return Err(TrimError::new(
                "a turn or pull-up needs a speed: begin with a state that flies",
            ));
        }
        let flight = &mut self.trim.flight;
        if let Some(load) = load {
            flight.pull_up =
                Number::Given(gravity * (load - value_of(self.now.climb).cos()) / speed);
            return Ok(());
        }
        // To the right, and so against the angle about the vertical axis.
        flight.turn_rate = Number::Given(-gravity * roll.tan() / speed);
        // It is the bank about the nose that stays, and that about the path follows.
        let around = value_of(self.now.bank);
        flight.bank = Number::free(around, around - 0.5, around + 0.5);
        self.ask(Measure::Roll, roll)
    }
}

/// The value of a number of the flight at the start, which are all given.
fn value_of(number: Number) -> f64 {
    match number {
        Number::Given(value) => value,
        Number::Free(unknown) => unknown.start,
        Number::Kept => 0.0,
    }
}

/// From the angle of attack with the least lift to that with the most, if the aircraft has them.
fn limits_of_attack(
    evaluator: &Evaluator<f64>,
    start: &State<f64>,
    body: usize,
    aircraft: usize,
    spec: &AircraftSpec,
) -> Range<f64> {
    let [lower, upper] = ["aero/alpha-min-rad", "aero/alpha-max-rad"].map(|name| {
        Measure::property(aircraft, spec, name)
            .map_or(0.0, |measure| evaluator.measure(start, body, &measure))
    });
    if lower < upper {
        Range { lower, upper }
    } else {
        Range { lower: -5.0_f64.to_radians(), upper: 20.0_f64.to_radians() }
    }
}

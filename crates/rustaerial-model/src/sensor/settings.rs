//! The description of sensors and their errors.

use rustaerial_math::Vec3;

use crate::{BodyHandle, MountSpec, Range, SensorKind, Solid};

/// The description of a sensor.
///
/// Every sensor is a true value, followed by the same chain:
///
/// 1. scale and misalignment,
/// 2. bias, with its instability and drift, and noise,
/// 3. range,
/// 4. resolution,
/// 5. delay.
///
/// Without settings it shows the true value of every step.
///
/// # The time of a reading
///
/// As in MuJoCo, the true value is taken at the start of a step, with every integrator,
/// and position, velocity and acceleration belong to the same moment. So after a step
/// that ends at time `t` a sensor without delay shows what was true at `t - timestep`.
/// With [`Integrator::RungeKutta4`](crate::Integrator::RungeKutta4) only its first stage
/// counts, and accelerations never include the implicit damping of the other two.
/// [`SensorStatus::age`](crate::SensorStatus::age) tells how old a reading is.
///
/// Before the first step a sensor shows zeros.
#[derive(Clone, Debug, PartialEq)]
pub struct SensorSpec {
    /// Empty, or a name that no other sensor has.
    pub name: String,
    /// What it measures.
    pub kind: SensorKind,
    /// What it is attached to. [`SensorKind::info`] says what each kind needs.
    pub target: SensorTargetSpec,
    /// How its readings differ from the truth.
    pub errors: SensorErrors,
    /// When it measures, and when its readings arrive.
    pub timing: SensorTiming,
}

/// What a described sensor is attached to.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum SensorTargetSpec {
    /// Nothing: it measures the whole model.
    #[default]
    Model,
    /// A place in a body, whose axes are those of the sensor.
    Site {
        /// The place.
        site: MountSpec,
        /// The place from which it is seen, for those kinds that can have one. The world
        /// otherwise.
        reference: Option<MountSpec>,
    },
    /// A body.
    Body(BodyHandle),
    /// A joint.
    Joint {
        /// The body that has the joint.
        body: BodyHandle,
        /// The joint among those of the body.
        joint: usize,
    },
    /// The number of an actuator.
    Actuator(usize),
    /// The number of a tendon.
    Tendon(usize),
    /// The number of a rotor.
    Rotor(usize),
    /// The number of a battery.
    Battery(usize),
    /// A zone.
    Zone(ZoneSpec),
    /// A place that can be in a zone.
    SiteInZone {
        /// The place.
        site: MountSpec,
        /// The zone.
        zone: ZoneSpec,
    },
    /// Two things that can touch, for [`SensorKind::Contact`]. A contact counts if one of
    /// its bodies or shapes belongs to the first thing and the other to the second.
    Contact {
        /// The first thing. If it is a zone, contacts count whose place is inside.
        first: SensorObjectSpec,
        /// The second thing, which cannot be a zone.
        second: SensorObjectSpec,
    },
    /// Two different things, for the distance from one to the other.
    Between {
        /// The first thing. Not [`SensorObjectSpec::Anything`].
        first: SensorObjectSpec,
        /// The second thing. Not [`SensorObjectSpec::Anything`].
        second: SensorObjectSpec,
        /// The distance in metres up to which the engine looks. What is farther away
        /// shows this. MuJoCo's `cutoff`. Zero shows only how far things overlap.
        reach: f64,
    },
}

/// A volume that moves with a body and touches nothing. MuJoCo's sites have such a volume.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ZoneSpec {
    /// Its middle and axes.
    pub place: MountSpec,
    /// What it is. All but a height field.
    pub solid: Solid,
}

/// One or more shapes that a sensor watches.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum SensorObjectSpec {
    /// Every shape.
    #[default]
    Anything,
    /// The number of a shape.
    Shape(usize),
    /// The shapes of a body.
    Body(BodyHandle),
    /// The shapes of a body and of all that hangs on it.
    Subtree(BodyHandle),
    /// A zone.
    Zone(ZoneSpec),
}

/// How the readings of a sensor differ from the truth.
///
/// Each vector has a number for x, y and z of the sensor. A sensor without axes, such as a
/// barometer, uses only x. Attitudes and directions are turned a little instead: their
/// errors are rotation vectors in radians.
///
/// Units are those of the sensor, written `u` here. All random numbers depend only on the
/// seed, the copy, the place of the number in the output, and the step in which it was
/// measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorErrors {
    /// The factor for each axis. Must be one for attitudes and directions.
    pub scale: Vec3<f64>,
    /// How the sensor is turned against its place: a rotation vector in radians. Only for
    /// sensors with axes.
    pub misalignment: Vec3<f64>,
    /// What is always added.
    pub bias: Vec3<f64>,
    /// The standard deviation of what is added besides, chosen anew for each copy at
    /// every start and reset. Data sheets call it turn-on bias or zero-rate offset.
    pub bias_deviation: Vec3<f64>,
    /// White noise: the standard deviation of every reading, whatever the rate.
    pub noise: Vec3<f64>,
    /// More white noise, given by its coefficient `N` in `u/sqrt(Hz)`. A sensor that measures
    /// every `T` seconds gets the standard deviation `N / sqrt(T)`. So the Allan deviation is
    /// `N / sqrt(t)`, and `N` itself at 1 s: IEEE Std 952 calls it the angle random walk of a
    /// gyroscope. With both kinds the variances add up.
    ///
    /// Data sheets of small sensors state another density `S`: the noise in a bandwidth `W`
    /// has the standard deviation `S sqrt(W)`. A sensor that measures every `T` seconds has
    /// the bandwidth `1 / (2 T)`, so `N = S / sqrt(2)`.
    pub noise_density: Vec3<f64>,
    /// The bias instability `B` of a noise whose power is proportional to 1/f: IEEE Std
    /// 952-1997, annex C. The flat part of its Allan deviation is `sqrt(2 ln 2 / pi) B =
    /// 0.664 B`. Many data sheets state that lowest point of the curve itself; divide it by
    /// 0.664 then.
    ///
    /// It is the sum of four processes that forget with time constants of 1, 10, 100 and
    /// 1000 s. The Allan deviation of the sum is within 6 % of 0.664 B from 3 s to 600 s,
    /// and falls off outside. The noise is as large at the start as later: 1.7 B is the
    /// standard deviation of the whole.
    pub instability: Vec3<f64>,
    /// The drift of the bias as a random walk, in `u/sqrt(s)`: after `t` seconds its
    /// standard deviation is this times `sqrt(t)`. IEEE Std 952 calls it rate random walk
    /// `K`, and its Allan deviation is `K sqrt(t / 3)`.
    pub drift: Vec3<f64>,
    /// The limits of each number, which it reaches but does not pass.
    pub range: Option<Range<f64>>,
    /// The distance between two readings that the sensor can tell apart. Each number is
    /// rounded to the nearest multiple. Zero means as fine as the number type.
    pub resolution: f64,
}

impl Default for SensorErrors {
    /// None.
    fn default() -> Self {
        Self {
            scale: Vec3::splat(1.0),
            misalignment: Vec3::ZERO,
            bias: Vec3::ZERO,
            bias_deviation: Vec3::ZERO,
            noise: Vec3::ZERO,
            noise_density: Vec3::ZERO,
            instability: Vec3::ZERO,
            drift: Vec3::ZERO,
            range: None,
            resolution: 0.0,
        }
    }
}

/// When a sensor measures, and when its readings arrive.
///
/// Both follow MuJoCo's attributes of the same names. Times that are no whole number of
/// steps never change the length of a step:
///
/// - A measurement is made by the first step that begins at or after it is due. The times
///   at which they are due stay exact multiples of the period. With a period of 2.5 steps
///   the steps 0, 3, 5, 8, 10, 13 ... measure.
/// - A reading arrives with the first step that begins at least `delay` after the
///   measurement. So a delay is never shorter than asked, and less than a step longer.
///
/// A due time that is less than a thousandth of a step after the start of a step counts as
/// reached, so that rounding decides nothing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SensorTiming {
    /// The time from one measurement to the next in seconds, one divided by the sampling
    /// rate. Up to one timestep, zero included, every step measures from the first due time
    /// on.
    pub period: f64,
    /// When the last measurement before the start was due. Above `-period` and at most
    /// zero. Zero, as in MuJoCo, means that the first step measures.
    pub phase: f64,
    /// How long after the measurement a reading arrives, in seconds.
    pub delay: f64,
    /// What is shown if the delay ends between two measurements.
    pub interpolation: Interpolation,
    /// The most measurements that wait for their arrival, MuJoCo's `nsample`. Fewer than
    /// the delay needs make it shorter: the oldest is shown then. `None` means enough.
    pub history: Option<usize>,
}

/// What a sensor shows if its delay ends between two measurements.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Interpolation {
    /// The earlier one, as real sensors do. MuJoCo's `zoh`.
    #[default]
    Hold,
    /// A value on the straight line between them. MuJoCo's `linear`.
    Linear,
    /// A value on a smooth curve through them. MuJoCo's `cubic`.
    Cubic,
}

//! Sensors as the engine uses them.

use std::ops::Range as Span;

use rustaerial_math::{Mat3, Quat, Real, Vec3};

use crate::{
    ConvexMesh, Interpolation, Model, Mount, MountSpec, Range, SensorErrors, SensorForm,
    SensorKind, SensorObjectSpec, SensorSpec, SensorTargetSpec, SensorTiming, ShapeSpec, ZoneSpec,
    contact,
};

/// A compiled sensor. [`SensorSpec`] explains what it does.
#[derive(Clone, Debug, PartialEq)]
pub struct Sensor<T> {
    /// What it measures.
    pub kind: SensorKind,
    /// What it is attached to.
    pub target: SensorTarget<T>,
    /// Its place in [`Quantity::SensorValues`](crate::Quantity::SensorValues). Sensors
    /// stand there one after the other, in the order in which they were added, as in
    /// MuJoCo's `sensordata`.
    pub values: Span<usize>,
    /// Its place in [`Quantity::SensorMemory`](crate::Quantity::SensorMemory).
    pub memory: Span<usize>,
    /// How a reading follows from the truth.
    pub chain: SensorChain<T>,
}

/// What a compiled sensor is attached to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SensorTarget<T> {
    /// Nothing: it measures the whole model.
    Model,
    /// A place in a body.
    Site {
        /// The place.
        site: Mount<T>,
        /// The place from which it is seen.
        reference: Option<Mount<T>>,
    },
    /// The number of a body.
    Body(usize),
    /// The number of a joint in [`Model::joints`].
    Joint(usize),
    /// The number of an actuator.
    Actuator(usize),
    /// The number of a tendon.
    Tendon(usize),
    /// The number of a rotor.
    Rotor(usize),
    /// The number of a battery.
    Battery(usize),
    /// The number of a zone in [`Model::zones`].
    Zone(usize),
    /// A place that can be in a zone.
    SiteInZone {
        /// The place.
        site: Mount<T>,
        /// The number of the zone in [`Model::zones`].
        zone: usize,
    },
    /// Two things that can touch.
    Contact([SensorObject; 2]),
    /// Two things that have a distance.
    Between {
        /// The things.
        objects: [SensorObject; 2],
        /// The distance up to which the engine looks.
        reach: T,
    },
}

/// One or more shapes that a sensor watches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorObject {
    /// Every shape.
    Anything,
    /// The number of a shape.
    Shape(usize),
    /// The shapes of all bodies from the first of these numbers up to, and without, the
    /// second.
    Bodies(usize, usize),
    /// The number of a zone in [`Model::zones`].
    Zone(usize),
}

/// How a reading follows from the truth, for one step length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorChain<T> {
    /// Scale and misalignment.
    pub mapping: Mapping<T>,
    /// The standard deviation of the bias that is chosen at the start.
    pub bias_deviation: Vec3<T>,
    /// The standard deviation of the white noise of each measurement.
    pub noise: Vec3<T>,
    /// The bias instability.
    pub slow: Option<SlowNoise<T>>,
    /// The standard deviation of the change of the bias from one measurement to the next.
    pub drift: Vec3<T>,
    /// The limits of each number.
    pub range: Option<Range<T>>,
    /// The distance between two readings, or zero.
    pub resolution: T,
    /// The time from one measurement to the next.
    pub period: SensorPeriod<T>,
    /// The steps from the measurement to the arrival. Not always whole. Zero is at once.
    pub delay: T,
    /// What is shown if the delay ends between two measurements.
    pub interpolation: Interpolation,
    /// How many measurements it keeps. Zero without a delay.
    pub slots: usize,
}

/// The steps from one measurement to the next, at least one: `whole + part / parts`.
///
/// All three are whole numbers that 32 bit holds exactly. So the times at which
/// measurements are due add up without any rounding, however long a copy runs. A sum of
/// numbers such as 1.3333334 would be a thousandth of a step off after some seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorPeriod<T> {
    /// The whole steps.
    pub whole: T,
    /// How many parts of a step there are besides.
    pub part: T,
    /// Into how many parts a step is divided. At least one.
    pub parts: T,
}

impl<T: Real> SensorPeriod<T> {
    /// The most parts of a step. The sum of two numbers of parts is still exact in 32 bit.
    const MOST_PARTS: f64 = (1 << 23) as f64;

    /// The fraction with the smallest numbers that is `steps` except for rounding. A rate
    /// and a timestep that a person wrote down always have one. Otherwise it is the nearest
    /// that a continued fraction finds, less than 1.2e-7 steps away.
    fn new(steps: f64) -> Self {
        let whole = steps.floor();
        let value = steps - whole;
        // Three roundings: of the rate, of the timestep, and of their quotient.
        let rounding = 4.0 * f64::EPSILON * steps;
        let (mut before, mut fraction) = ([1.0, 0.0], [0.0, 1.0]);
        let mut rest = value;
        while (fraction[0] / fraction[1] - value).abs() > rounding {
            let inverse = 1.0 / rest;
            let times = inverse.floor();
            let next = [0, 1].map(|i| times * fraction[i] + before[i]);
            if next[1] > Self::MOST_PARTS {
                break;
            }
            (before, fraction, rest) = (fraction, next, inverse - times);
        }
        let [part, parts] = fraction.map(T::from_f64);
        Self { whole: T::from_f64(whole), part, parts }
    }
}

/// What scale and misalignment do to the truth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mapping<T> {
    /// Each number times this.
    Scale(T),
    /// This times each vector.
    Axes(Mat3<T>),
    /// A direction is turned by this.
    Direction(Quat<T>),
    /// An attitude is seen in axes that are turned by this.
    Attitude(Quat<T>),
}

/// How many processes [`SlowNoise`] has for each number of a sensor.
pub const SLOW_PROCESSES: usize = 4;
/// Their time constants in seconds, each [`RATIO`] times the one before.
const TIMES: [f64; SLOW_PROCESSES] = [1.0, 10.0, 100.0, 1000.0];
const RATIO: f64 = 10.0;

/// The bias instability: a sum of processes `x` of standard deviation one that forget at
/// different speeds. Each measurement does `x += kick n - decay x` with a random number
/// `n`, which is exact for any period.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlowNoise<T> {
    /// The standard deviation of each process, for x, y and z.
    pub size: Vec3<T>,
    /// The part that each process forgets.
    pub decay: [T; SLOW_PROCESSES],
    /// The size of what replaces it.
    pub kick: [T; SLOW_PROCESSES],
}

impl<T: Real> SlowNoise<T> {
    fn new(instability: Vec3<f64>, period: f64) -> Self {
        // A process with variance s^2 and time constant T has the power spectral density
        // 2 s^2 T / (1 + (2 pi f T)^2). Those with time constants a factor r apart add up
        // to s^2 / (2 f ln r), which has to be B^2 / (2 pi f).
        let size = (RATIO.ln() / std::f64::consts::PI).sqrt();
        let decay = TIMES.map(|time| -(-period / time).exp_m1());
        Self {
            size: (instability * size).cast(),
            decay: decay.map(T::from_f64),
            // 1 - (1 - decay)^2, so that the variance stays one.
            kick: decay.map(|decay| T::from_f64((decay * (2.0 - decay)).sqrt())),
        }
    }
}

/// The order of the numbers of one sensor in
/// [`Quantity::SensorMemory`](crate::Quantity::SensorMemory):
///
/// 1. seven numbers at the places below;
/// 2. the bias of each number, which the user may change between steps;
/// 3. the processes of the [`SlowNoise`] of each number, if there is one;
/// 4. with a delay, for each slot of the ring the step of its measurement;
/// 5. and for each slot its values.
#[derive(Clone, Copy, Debug)]
pub struct SensorMemory;

impl SensorMemory {
    /// The whole number of steps until the one that measures next. The step measures if it
    /// is zero or less.
    pub const WAIT: usize = 0;
    /// Zero at first, one after the first step, and two after the first measurement.
    pub const STARTED: usize = 1;
    /// The number of readings that arrived.
    pub const SAMPLES: usize = 2;
    /// The step in which the present reading was measured, counted up to
    /// [`SENSOR_CLOCK`](crate::SENSOR_CLOCK).
    pub const STAMP: usize = 3;
    /// The slot of the newest measurement.
    pub const NEWEST: usize = 4;
    /// How many measurements are on their way.
    pub const PENDING: usize = 5;
    /// How long before the start of the step that measures next the measurement is due, in
    /// [`SensorPeriod::parts`] of a step: a whole number below that.
    pub const EARLY: usize = 6;
    /// How many numbers these are.
    pub const HEAD: usize = 7;
}

impl<T: Real> Sensor<T> {
    /// For how many numbers it has errors of their own: all, but three for an attitude.
    #[inline]
    #[must_use]
    pub fn error_count(&self) -> usize {
        match self.chain.mapping {
            Mapping::Attitude(_) => 3,
            _ => self.values.len(),
        }
    }

    /// Where its bias is in [`Quantity::SensorMemory`](crate::Quantity::SensorMemory), to
    /// read it or to give each copy its own. At first it is
    /// [`SensorErrors::bias`]. The first step adds the random part, and each measurement
    /// the drift.
    #[must_use]
    pub fn bias(&self) -> Span<usize> {
        let start = self.memory.start + SensorMemory::HEAD;
        start..start + self.error_count()
    }

    /// The number of a setting that counts for number `index`.
    #[inline]
    #[must_use]
    pub fn setting(&self, setting: Vec3<T>, index: usize) -> T {
        match (self.chain.mapping, index % 3) {
            (Mapping::Scale(_), _) | (_, 0) => setting.x,
            (_, 1) => setting.y,
            _ => setting.z,
        }
    }
}

/// How many numbers a described sensor needs, for errors, in all, and as slots.
pub(crate) struct Sizes {
    pub errors: usize,
    pub memory: usize,
    pub slots: usize,
}

pub(crate) fn sizes(spec: &SensorSpec, timestep: f64) -> Sizes {
    let info = spec.kind.info();
    let errors = if info.form == SensorForm::Attitude { 3 } else { info.size };
    let slow = if spec.errors.instability == Vec3::ZERO { 0 } else { SLOW_PROCESSES };
    let slots = slots(&spec.timing, timestep);
    let memory = SensorMemory::HEAD + errors * (1 + slow) + slots * (1 + info.size);
    Sizes { errors, memory, slots }
}

/// A time in steps. If rounding explains the difference to a whole number, it is that
/// number, because then every later calculation is exact.
pub(crate) fn in_steps(time: f64, timestep: f64) -> f64 {
    let steps = time / timestep;
    let whole = steps.round();
    if (steps - whole).abs() <= 1e-6 * whole.abs().max(1.0) { whole } else { steps }
}

/// The steps from one measurement to the next.
fn period(timing: &SensorTiming, timestep: f64) -> f64 {
    in_steps(timing.period, timestep).max(1.0)
}

/// A measurement that is due this part of a step after the start of a step counts as due.
const TOLERANCE: f64 = 1e-3;

/// The first [`SensorMemory::WAIT`] and [`SensorMemory::EARLY`].
fn first_wait(timing: &SensorTiming, timestep: f64, parts: f64) -> [f64; 2] {
    // Also if it then measures in every step, because its period is shorter than one.
    let due =
        if timing.phase < 0.0 { in_steps(timing.phase + timing.period, timestep) } else { 0.0 };
    // All later times are whole numbers of parts away from this one. So rounding it up to
    // one changes no step that measures.
    let due = ((due - TOLERANCE) * parts).ceil();
    let wait = (due / parts).ceil();
    [wait, wait * parts - due]
}

/// How many measurements must be kept so that the one that arrives is always among them.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "checked before")]
fn slots(timing: &SensorTiming, timestep: f64) -> usize {
    let delay = in_steps(timing.delay, timestep);
    if delay <= 0.0 {
        return 0;
    }
    // Those on their way are 1, 1 + period, ... steps old, and less than the delay.
    let on_the_way = ((delay.ceil() - 2.0) / period(timing, timestep).floor()).floor() + 1.0;
    // Besides, the one that has arrived, and for a smooth curve the one before.
    let more = if timing.interpolation == Interpolation::Cubic { 2 } else { 1 };
    let enough = on_the_way.max(0.0) as usize + more;
    timing.history.map_or(enough, |most| most.clamp(1, enough))
}

/// Adds a zone and gives its number.
fn add_zone<T: Real>(model: &mut Model<T>, meshes: &[ConvexMesh], zone: &ZoneSpec) -> usize {
    let MountSpec { body, position, attitude } = zone.place;
    let shape = ShapeSpec { body, position, attitude, solid: zone.solid, ..ShapeSpec::default() };
    model.zones.push(contact::compile_shape(&shape, model.numbers[body.0], meshes, &[]));
    model.zones.len() - 1
}

fn object<T: Real>(
    model: &mut Model<T>,
    meshes: &[ConvexMesh],
    spec: &SensorObjectSpec,
) -> SensorObject {
    match spec {
        SensorObjectSpec::Anything => SensorObject::Anything,
        SensorObjectSpec::Shape(shape) => SensorObject::Shape(*shape),
        SensorObjectSpec::Body(body) => {
            let body = model.numbers[body.0];
            SensorObject::Bodies(body, body + 1)
        }
        SensorObjectSpec::Subtree(body) => {
            let body = model.numbers[body.0];
            SensorObject::Bodies(body, model.end_of_subtree(body))
        }
        SensorObjectSpec::Zone(zone) => SensorObject::Zone(add_zone(model, meshes, zone)),
    }
}

fn target<T: Real>(
    model: &mut Model<T>,
    meshes: &[ConvexMesh],
    spec: &SensorTargetSpec,
) -> SensorTarget<T> {
    let mount = |mount| Mount::compiled(model, mount);
    match spec {
        SensorTargetSpec::Model => SensorTarget::Model,
        SensorTargetSpec::Site { site, reference } => {
            SensorTarget::Site { site: mount(site), reference: reference.as_ref().map(mount) }
        }
        SensorTargetSpec::Body(body) => SensorTarget::Body(model.numbers[body.0]),
        SensorTargetSpec::Joint { body, joint } => {
            SensorTarget::Joint(model.bodies[model.numbers[body.0]].joints.start + joint)
        }
        SensorTargetSpec::Actuator(actuator) => SensorTarget::Actuator(*actuator),
        SensorTargetSpec::Tendon(tendon) => SensorTarget::Tendon(*tendon),
        SensorTargetSpec::Rotor(rotor) => SensorTarget::Rotor(*rotor),
        SensorTargetSpec::Battery(battery) => SensorTarget::Battery(*battery),
        SensorTargetSpec::Zone(zone) => SensorTarget::Zone(add_zone(model, meshes, zone)),
        SensorTargetSpec::SiteInZone { site, zone } => {
            let site = mount(site);
            SensorTarget::SiteInZone { site, zone: add_zone(model, meshes, zone) }
        }
        SensorTargetSpec::Contact { first, second } => {
            SensorTarget::Contact([object(model, meshes, first), object(model, meshes, second)])
        }
        SensorTargetSpec::Between { first, second, reach } => SensorTarget::Between {
            objects: [object(model, meshes, first), object(model, meshes, second)],
            reach: T::from_f64(*reach),
        },
    }
}

/// Adds a described sensor that passed all checks to a model that has everything else.
pub(crate) fn add_sensor<T: Real>(
    model: &mut Model<T>,
    meshes: &[ConvexMesh],
    spec: &SensorSpec,
    timestep: f64,
) {
    let target = target(model, meshes, &spec.target);
    let Sizes { errors, memory, slots } = sizes(spec, timestep);
    let (value, start) = (model.sensor_value_count, model.sensor_memory.len());
    let sensor = Sensor {
        kind: spec.kind,
        target,
        values: value..value + spec.kind.info().size,
        memory: start..start + memory,
        chain: chain(spec, slots, timestep),
    };
    let [wait, early] = first_wait(&spec.timing, timestep, sensor.chain.period.parts.to_f64());
    model.sensor_value_count = sensor.values.end;
    model.sensor_memory.resize(sensor.memory.end, T::ZERO);
    model.sensor_memory[start + SensorMemory::WAIT] = T::from_f64(wait);
    model.sensor_memory[start + SensorMemory::EARLY] = T::from_f64(early);
    for index in 0..errors {
        let bias = sensor.setting(spec.errors.bias.cast(), index);
        model.sensor_memory[start + SensorMemory::HEAD + index] = bias;
    }
    model.sensor_names.push(spec.name.clone());
    model.sensors.push(sensor);
}

pub(crate) fn chain<T: Real>(spec: &SensorSpec, slots: usize, timestep: f64) -> SensorChain<T> {
    let (errors, timing) = (&spec.errors, &spec.timing);
    let steps = period(timing, timestep);
    let seconds = steps * timestep;
    let (plain, dense) = (errors.noise, errors.noise_density * (1.0 / seconds.sqrt()));
    let noise = Vec3::new(plain.x.hypot(dense.x), plain.y.hypot(dense.y), plain.z.hypot(dense.z));
    let has_slow = errors.instability != Vec3::ZERO;
    SensorChain {
        mapping: mapping(spec.kind.info().form, errors),
        bias_deviation: errors.bias_deviation.cast(),
        noise: noise.cast(),
        slow: has_slow.then(|| SlowNoise::new(errors.instability, seconds)),
        drift: (errors.drift * seconds.sqrt()).cast(),
        range: errors.range.map(Range::cast),
        resolution: T::from_f64(errors.resolution),
        period: SensorPeriod::new(steps),
        delay: T::from_f64(in_steps(timing.delay, timestep)),
        interpolation: timing.interpolation,
        slots,
    }
}

fn mapping<T: Real>(form: SensorForm, errors: &SensorErrors) -> Mapping<T> {
    let turn = Quat::from_rotation_vector(errors.misalignment);
    match form {
        SensorForm::Numbers | SensorForm::Distances => Mapping::Scale(T::from_f64(errors.scale.x)),
        SensorForm::Vectors => {
            // The parts of a vector along axes that are turned, each with its own scale.
            let Mat3 { x, y, z } = turn.to_matrix().transpose();
            let Vec3 { x: a, y: b, z: c } = errors.scale;
            Mapping::Axes(Mat3::from_rows((x * a).cast(), (y * b).cast(), (z * c).cast()))
        }
        SensorForm::Direction => Mapping::Direction(turn.cast()),
        SensorForm::Attitude => Mapping::Attitude(turn.cast()),
    }
}

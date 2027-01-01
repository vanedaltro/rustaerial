//! Strength, spectrum and hovering.
//!
//! The filters are tested without random numbers in `filter.rs`. Here are long records with
//! fixed seeds. How much chance can change a result follows from the spectrum, so each limit
//! is some standard errors wide, and the comments say how many.

use std::f64::consts::{FRAC_PI_2, PI};

use rustaerial_math::{Frame, Quat, SpatialMotion};
use rustaerial_model::air::{AirSpec, TurbulenceSpec};
use rustaerial_model::{
    BodyHandle, BodyMotion, BodySpec, JointKind, JointSpec, MassProperties, Model, ModelBuilder,
    RandomKey, State,
};

use super::*;
use crate::air_at;

const WIND: f64 = 10.0;
const SPEED: f64 = 30.0;

fn model<T: Real>(spec: TurbulenceSpec) -> Model<T> {
    fleet(spec, 1)
}

/// So many vehicles that are the same.
fn fleet<T: Real>(spec: TurbulenceSpec, count: usize) -> Model<T> {
    let mut builder = ModelBuilder::new();
    let mass =
        MassProperties { mass: 1.0, principal: Vec3::splat(0.01), ..MassProperties::default() };
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    let body = BodySpec { mass, joints, ..BodySpec::default() };
    for _ in 0..count {
        builder.add_body(BodyHandle::WORLD, body.clone());
    }
    builder.air = AirSpec { turbulence: Some(spec), ..AirSpec::default() };
    builder.build().unwrap()
}

fn spec(kind: TurbulenceKind, span: f64) -> TurbulenceSpec {
    TurbulenceSpec { kind, wind_speed: WIND, span: Some(span), ..TurbulenceSpec::default() }
}

/// A vehicle that flies on as if nothing could change its way.
struct Flyer<T: Real> {
    model: Model<T>,
    state: State<T>,
    bodies: [BodyMotion<T>; 2],
    step: f64,
}

impl<T: Real> Flyer<T> {
    fn new(model: &Model<T>, (copy, height, velocity): (u32, f64, Vec3<f64>), step: f64) -> Self {
        let mut state = State::new(model);
        state.key = RandomKey { seed: 11, copy };
        // It looks to the side, and that must not matter.
        let attitude = Quat::new(0.8, 0.0, 0.0, 0.6);
        let pose: Frame<f64> = Frame::new(attitude, Vec3::new(0.0, 0.0, height));
        let velocity = pose.rotation.transpose_mul(velocity);
        let moving = BodyMotion {
            pose: Frame::new(attitude.cast(), pose.position.cast()),
            velocity: SpatialMotion::new(Vec3::ZERO, velocity.cast()),
        };
        Self { model: model.clone(), state, bodies: [BodyMotion::default(), moving], step }
    }

    fn input(&self) -> StageInput<'_, T> {
        let Self { model, state, bodies, .. } = self;
        StageInput { model, state, bodies, rotor_accelerations: &[] }
    }

    /// The velocity and the turning of the air after the next step, in world axes.
    fn next(&mut self) -> [f64; 6] {
        let mut next = self.state.air.clone();
        super::super::advance(&self.input(), T::from_f64(self.step), &mut next);
        self.state.air = next;
        self.state.steps += 1;
        self.state.time += T::from_f64(self.step);
        let turbulence = self.model.air().turbulence.as_ref().unwrap();
        let numbers = &self.state.air[turbulence.vehicle(0)];
        std::array::from_fn(|place| numbers[Memory::VELOCITY + place].to_f64())
    }
}

/// Sums of squares of the six numbers over records of 1,000 s, and how many there are.
fn squares<T: Real>(
    model: &Model<T>,
    copies: std::ops::Range<u32>,
    height: f64,
    step: f64,
) -> ([f64; 6], f64) {
    let (mut sums, mut count) = ([0.0; 6], 0.0);
    for copy in copies {
        let way = (copy, height, Vec3::new(SPEED, 0.0, 0.0));
        let mut flyer = Flyer::new(model, way, step);
        let mut time = 0.0;
        while time < 1000.0 {
            for (sum, number) in sums.iter_mut().zip(flyer.next()) {
                *sum += number * number;
            }
            count += 1.0;
            time += step;
        }
    }
    (sums, count)
}

/// The scenario of the specification: the strength of 1,000 s at a constant airspeed. At this
/// height, one record has only 150 lengths of the turbulence, and chance alone changes its
/// strength by 6 %. So this takes 64 records.
///
/// The variance of a measured variance is twice the integral of the squared correlation over the
/// whole record. That is 2 L / (V t) for the gusts along the path, and less for the others. So the
/// standard error of the strength is 0.8 %, and the 5 % that are allowed are six of them.
fn strength<T: Real>(kind: TurbulenceKind) {
    let height = 50.0;
    let model = model::<T>(spec(kind, 10.0));
    let expected = Strength::new(kind, height, WIND, 3.0);
    let records = 64;
    let lengths = f64::from(records) * 1000.0 * SPEED / expected.level_length;
    let error = (2.0 / lengths).sqrt() / 2.0;
    assert!(6.0 * error < 0.05, "{error}");
    let (sums, count) = squares(&model, 0..records, height, 0.05);
    let found = sums.map(|sum| (sum / count).sqrt());
    for (place, expected) in
        [expected.level, expected.level, expected.vertical].into_iter().enumerate()
    {
        let ratio = found[place] / expected;
        assert!((ratio - 1.0).abs() < 0.05, "{kind:?}, axis {place}: {ratio}");
    }
}

#[test]
fn dryden_has_the_strength_of_the_specification() {
    strength::<f64>(TurbulenceKind::Dryden);
}

#[test]
fn von_karman_has_the_strength_of_the_specification() {
    strength::<f64>(TurbulenceKind::VonKarman);
}

#[test]
fn the_strength_is_the_same_with_32_bits() {
    strength::<f32>(TurbulenceKind::Dryden);
}

/// The spectra at `x`, which is the wave number times the length: along and across the path, for
/// a strength and a length of one.
fn specified(kind: TurbulenceKind, x: f64) -> [f64; 2] {
    if kind == TurbulenceKind::Dryden {
        return [2.0 / PI / (1.0 + x * x), (1.0 + 3.0 * x * x) / (1.0 + x * x).powi(2) / PI];
    }
    let y = (1.339 * x).powi(2);
    let across = (1.0 + 8.0 / 3.0 * y) / (1.0 + y).powf(11.0 / 6.0) / PI;
    [2.0 / PI / (1.0 + y).powf(5.0 / 6.0), across]
}

/// The mean power of a record at a frequency in radians for each sample. It is cut into pieces
/// of eight waves, which fade in and out. Returns also how many pieces there were.
fn power(record: &[f64], frequency: f64) -> (f64, f64) {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it is small")]
    let size = (8.0 * 2.0 * PI / frequency).round() as usize;
    let (sin, cos) = frequency.sin_cos();
    #[allow(clippy::cast_precision_loss, reason = "it is small")]
    let (fade_sin, fade_cos) = (2.0 * PI / size as f64).sin_cos();
    let (mut total, mut pieces) = (0.0, 0.0);
    for piece in record.chunks_exact(size) {
        let (mut wave, mut fade) = ([1.0, 0.0], [1.0, 0.0]);
        let (mut real, mut imaginary, mut weight) = (0.0, 0.0, 0.0);
        for number in piece {
            let window = 0.5 - 0.5 * fade[0];
            real += window * number * wave[0];
            imaginary += window * number * wave[1];
            weight += window * window;
            wave = [wave[0] * cos - wave[1] * sin, wave[0] * sin + wave[1] * cos];
            fade =
                [fade[0] * fade_cos - fade[1] * fade_sin, fade[0] * fade_sin + fade[1] * fade_cos];
        }
        total += (real * real + imaginary * imaginary) / weight;
        pieces += 1.0;
    }
    (total, pieces)
}

/// The scenario of the specification: the spectrum over two decades. The power in one
/// piece of a record has an exponential distribution, so the mean of n pieces has a standard
/// error of one through the root of n. Five of them are allowed, which happens by chance once
/// in two million times. Beside that, 7 % are for the width of the window and, for von Kármán, the
/// filters, which are up to 6.2 % away.
fn spectrum(kind: TurbulenceKind) {
    // Near the ground the gusts are short, and a record has many of them. But the shortest waves
    // must be much longer than the way of a step, or those that are still shorter look like them.
    spectrum_of(kind, 3.1, 40, &[0, 1]);
    spectrum_of(kind, 10.0, 15, &[2]);
}

fn spectrum_of(kind: TurbulenceKind, height: f64, records: u32, chosen: &[usize]) {
    let step = 0.01;
    let model = model::<f64>(spec(kind, 0.0));
    let strength = Strength::new(kind, height, WIND, 3.0);
    let axes: Vec<_> = [
        (0, strength.level, strength.level_length, 0),
        (1, strength.level, strength.level_length, 1),
        (2, strength.vertical, strength.vertical_length, 1),
    ]
    .into_iter()
    .filter(|(axis, ..)| chosen.contains(axis))
    .collect();
    let waves: Vec<f64> = (-4..=4).map(|step| 10.0_f64.powf(f64::from(step) / 4.0)).collect();
    let mut sums = vec![[(0.0, 0.0); 3]; waves.len()];
    for copy in 0..records {
        let mut flyer = Flyer::new(&model, (copy, height, Vec3::new(SPEED, 0.0, 0.0)), step);
        let rows: Vec<_> = (0..100_000).map(|_| flyer.next()).collect();
        for (axis, _, length, _) in &axes {
            let record: Vec<f64> = rows.iter().map(|row| row[*axis]).collect();
            for (sums, wave) in sums.iter_mut().zip(&waves) {
                let (total, pieces) = power(&record, wave / length * SPEED * step);
                sums[*axis].0 += total;
                sums[*axis].1 += pieces;
            }
        }
    }
    for (sums, wave) in sums.iter().zip(&waves) {
        for (axis, strength, length, place) in &axes {
            let (total, pieces) = sums[*axis];
            // The spectrum has the variance as its integral over all wave numbers above zero.
            let found = total / pieces * SPEED * step / PI;
            let expected = strength * strength * length * specified(kind, *wave)[*place];
            let allowed = 0.07 + 5.0 / pieces.sqrt();
            // Only the longest waves are so rare.
            assert!(allowed < if *wave < 0.5 { 0.65 } else { 0.3 }, "{wave} {allowed}");
            let ratio = found / expected;
            assert!((ratio - 1.0).abs() < allowed, "{kind:?} {axis} {wave}: {ratio} {allowed}");
        }
    }
}

#[test]
fn dryden_has_the_spectrum_of_the_specification() {
    spectrum(TurbulenceKind::Dryden);
}

#[test]
fn von_karman_has_the_spectrum_of_the_specification() {
    spectrum(TurbulenceKind::VonKarman);
}

/// Roll, pitch and yaw of the air have their own spectra in the specification. This adds up the
/// formulas to the frequency that the steps can show.
#[test]
fn the_air_turns_as_strongly_as_the_specification_says() {
    let (height, span, step) = (50.0, 10.0, 0.01);
    let strength = Strength::new(TurbulenceKind::Dryden, height, WIND, 3.0);
    let length = strength.vertical_length;
    let integral = |spectrum: &dyn Fn(f64) -> f64| -> f64 {
        let most = PI / (SPEED * step);
        let width = most / 1e6;
        (0..1_000_000).map(|place| spectrum((f64::from(place) + 0.5) * width) * width).sum()
    };
    let quarter = 4.0 * span / PI;
    let third = 3.0 * span / PI;
    let gusts = |length: f64, sigma: f64, number: f64| {
        sigma * sigma * length * specified(TurbulenceKind::Dryden, length * number)[1]
    };
    let roll = integral(&|number| {
        let factor = 0.8 * (length / quarter).powf(1.0 / 3.0);
        strength.vertical.powi(2) / length * factor / (1.0 + (quarter * number).powi(2))
    });
    let pitch = integral(&|number| {
        number * number / (1.0 + (quarter * number).powi(2))
            * gusts(length, strength.vertical, number)
    });
    let yaw = integral(&|number| {
        number * number / (1.0 + (third * number).powi(2))
            * gusts(strength.level_length, strength.level, number)
    });
    let model = model::<f64>(spec(TurbulenceKind::Dryden, span));
    let (sums, count) = squares(&model, 0..8, height, step);
    // These change within the span and not within the length, so the 8 records have 18,000 of
    // them, and the standard error is 0.6 %.
    for (place, expected) in [(3, roll), (4, pitch), (5, yaw)] {
        let ratio = (sums[place] / count / expected).sqrt();
        assert!((ratio - 1.0).abs() < 0.05, "axis {place}: {ratio}");
    }
}

/// The scenario of the specification: a drone that goes with the wind, so that it has no airspeed.
#[test]
fn turbulence_goes_on_without_airspeed() {
    for (kind, wind_speed, height) in [
        (TurbulenceKind::Dryden, 5.0, 2.0),
        (TurbulenceKind::VonKarman, 5.0, 20.0),
        // Without wind at the ground, there is only the turbulence high up.
        (TurbulenceKind::Dryden, 0.0, 2000.0),
    ] {
        let spec = TurbulenceSpec { wind_speed, ..spec(kind, 0.5) };
        let model = model::<f64>(spec);
        let mut flyer = Flyer::new(&model, (0, height, Vec3::ZERO), 0.01);
        let first = flyer.next();
        let strength = Strength::new(kind, height, wind_speed, 3.0);
        // So long that the slowest of these has changed completely.
        let (mut least, mut most) = (first, first);
        for _ in 0..100_000 {
            let now = flyer.next();
            assert!(now.iter().all(|number| number.is_finite()));
            for axis in 0..6 {
                least[axis] = least[axis].min(now[axis]);
                most[axis] = most[axis].max(now[axis]);
            }
        }
        for axis in 0..3 {
            assert!(most[axis] - least[axis] > strength.vertical, "{kind:?} {height} {axis}");
            assert!(most[axis].max(-least[axis]) < 7.0 * strength.level);
        }
        // Nothing says which way the pattern passes, so the air does not turn.
        assert_eq!((&least[3..], &most[3..]), (&[0.0; 3][..], &[0.0; 3][..]));
    }
}

/// Two that fly side by side have nothing in common, and the first has what it has alone.
#[test]
fn each_vehicle_has_its_own_turbulence() {
    for kind in [TurbulenceKind::Dryden, TurbulenceKind::VonKarman, TurbulenceKind::Culp] {
        let way = (0, 50.0, Vec3::new(SPEED, 0.0, 0.0));
        let mut alone = Flyer::new(&model::<f64>(spec(kind, 2.0)), way, 0.01);
        let model = fleet::<f64>(spec(kind, 2.0), 2);
        let mut state = State::new(&model);
        state.key = alone.state.key;
        let bodies = [alone.bodies[0], alone.bodies[1], alone.bodies[1]];
        let turbulence = model.air().turbulence.as_ref().unwrap();
        let mut differ = 0;
        for _ in 0..200 {
            let expected = alone.next();
            let input = StageInput {
                model: &model,
                state: &state,
                bodies: &bodies,
                rotor_accelerations: &[],
            };
            let mut next = state.air.clone();
            super::super::advance(&input, 0.01, &mut next);
            state.air = next;
            state.steps += 1;
            state.time += 0.01;
            let of = |vehicle: usize| {
                let numbers = &state.air[turbulence.vehicle(vehicle)][Memory::VELOCITY..];
                std::array::from_fn::<f64, 6, _>(|place| numbers[place])
            };
            assert_eq!(of(0), expected);
            differ += i32::from(of(0)[2] != of(1)[2]);
        }
        // Culp's spikes begin after a while.
        assert!(differ > if kind == TurbulenceKind::Culp { 50 } else { 199 }, "{kind:?} {differ}");
    }
}

/// A gust belongs to the place, so it stays what it is when the vehicle turns around.
#[test]
fn nothing_jumps_when_a_vehicle_turns_around() {
    let model = model::<f64>(spec(TurbulenceKind::Dryden, 0.5));
    let mut flyer = Flyer::new(&model, (3, 20.0, Vec3::ZERO), 0.002);
    let strength = Strength::new(TurbulenceKind::Dryden, 20.0, WIND, 3.0);
    let mut last = flyer.next();
    for step in 0..20_000 {
        // Back and forth, and around.
        let angle = f64::from(step) * 0.01;
        let velocity = Vec3::new(angle.sin(), 0.3 * (3.0 * angle).cos(), 0.0);
        let rotation = flyer.bodies[1].pose.rotation;
        flyer.bodies[1].velocity.linear = rotation.transpose_mul(velocity);
        let now = flyer.next();
        // One step is a 1/1000 of the length of these gusts. Six standard errors for three axes.
        let usual = (2.0 * 2.0 * WIND * 0.002 / strength.vertical_length).sqrt() * strength.level;
        for axis in 0..3 {
            assert!((now[axis] - last[axis]).abs() < 6.0 * usual, "{step}: {now:?} {last:?}");
        }
        last = now;
    }
}

/// A gust that grows along the path is stronger at the front than in the middle, and one that
/// turns is the slope of the pattern behind the vehicle. So the front goes on as it was so far.
#[test]
fn the_front_goes_on_with_the_pattern_behind() {
    let model = model::<f64>(spec(TurbulenceKind::Dryden, 1.0));
    let mut flyer = Flyer::new(&model, (1, 30.0, Vec3::new(SPEED, 0.0, 0.0)), 0.001);
    // The way of ten steps.
    let arm = 0.3;
    let at = |flyer: &Flyer<f64>, ahead: f64| {
        air_at(&flyer.input(), 1, Vec3::new(ahead, 0.0, 30.0)).velocity
    };
    flyer.next();
    let mut before = at(&flyer, 0.0);
    let (mut across, mut vertical) = ([0.0; 2], [0.0; 2]);
    for _ in 0..50_000 {
        for _ in 0..10 {
            flyer.next();
        }
        let (here, front) = (at(&flyer, 0.0), at(&flyer, arm));
        let (ahead, behind) = (front - here, here - before);
        for (sums, a, b) in [(&mut across, ahead.y, behind.y), (&mut vertical, ahead.z, behind.z)] {
            sums[0] += a * b;
            sums[1] += b * b;
        }
        before = here;
    }
    // It would be 1 for a slope without the filter that the specification has for the span.
    // That one takes away what is much shorter than a span, and 0.3 m are.
    for [product, square] in [across, vertical] {
        let share = product / square;
        assert!((0.1..1.0).contains(&share), "{share}");
    }
}

/// Everything about Culp's model that does not depend on chance.
#[test]
fn culp_has_a_rhythm_and_spikes() {
    let usual = TurbulenceSpec { kind: TurbulenceKind::Culp, ..spec(TurbulenceKind::Culp, 0.0) };
    let most = 40.0 * FOOT;
    let record = |spec: TurbulenceSpec, height, step| {
        let model = model::<f64>(spec);
        let mut flyer = Flyer::new(&model, (0, height, Vec3::ZERO), step);
        (0..100_000).map(|_| flyer.next()).collect::<Vec<_>>()
    };
    // Only the rhythm.
    let rhythm = record(TurbulenceSpec { rhythm: 1.0, rate: 2.0, ..usual }, 50.0, 0.001);
    for (number, row) in (1..).zip(&rhythm[..20_000]) {
        let expected = -most * (4.0 * PI * f64::from(number) * 0.001).sin();
        assert!((row[2] - expected).abs() < 1e-9, "{number}: {} {expected}", row[2]);
        assert_eq!(row[3..], [0.0; 3]);
    }
    // Only the spikes: up and down, never stronger than the largest speed.
    for step in [0.001, 0.005] {
        let spikes = record(TurbulenceSpec { rhythm: 0.0, ..usual }, 50.0, step);
        assert!(spikes.iter().all(|row| row[2].abs() <= most));
        let strongest = |sign: f64| spikes.iter().map(|row| sign * row[2]).fold(0.0, f64::max);
        assert!(strongest(1.0) > 0.8 * most && strongest(-1.0) > 0.8 * most);
        // They decay in the same time for every step.
        let decay = 0.9_f64.powf(120.0 * step);
        let is_new = |pair: &&[[f64; 6]]| (pair[1][2] - pair[0][2] * decay).abs() > 1e-9;
        let count = spikes.windows(2).filter(is_new).count();
        let seconds = 100_000.0 * step;
        #[allow(clippy::cast_precision_loss, reason = "there are few")]
        let pause = seconds / count as f64;
        // From 0.21 s to 1.21 s. The mean of so many, at least 140, has a standard error of up to
        // 0.025 s, and a pause ends with a whole step.
        assert!((pause - 0.71).abs() < 0.13, "{step}: {pause}");
        // The side wind has the size that the model gives it.
        let level = spikes.iter().map(|row| row[0].hypot(row[1]));
        assert!(level.into_iter().all(|speed| (speed - FOOT).abs() < 1e-12));
    }
    // Near the ground it is weaker, and with a gain of zero there is nothing.
    let low = TurbulenceSpec { rhythm: 1.0, span: Some(2.0), ..usual };
    let (low, high) = (record(low, 3.0, 0.001), record(low, 6.0, 0.001));
    assert!(low.iter().zip(&high).all(|(low, high)| (low[2] * 2.0 - high[2]).abs() < 1e-12));
    let none = record(TurbulenceSpec { gain: 0.0, ..usual }, 50.0, 0.001);
    assert!(none.iter().flatten().all(|number| *number == 0.0));
}

/// A copy can have another model, and what the last one remembered does no harm.
#[test]
fn a_copy_can_change_the_model() {
    let model = model::<f64>(spec(TurbulenceKind::Dryden, 0.5));
    let turbulence = model.air().turbulence.clone().unwrap();
    let mut flyer = Flyer::new(&model, (0, 30.0, Vec3::new(SPEED, 0.0, 0.0)), 0.01);
    let mut last = flyer.next();
    for (number, is_calm) in [
        (0.0, true),
        (4.0, false),
        (5.0, false),
        (2.0, false),
        (3.0, false),
        (1.0, true),
        (7.0, true),
    ] {
        flyer.state.air[turbulence.settings_place()] = number;
        for _ in 0..500 {
            last = flyer.next();
            assert!(last.iter().all(|value| value.is_finite() && value.abs() < 20.0), "{number}");
        }
        assert_eq!(last == [0.0; 6], is_calm, "{number}");
    }
    flyer.state.air[turbulence.settings_place()] = 3.0;
    assert_ne!(flyer.next(), last);
    // No severity means none at all, as in JSBSim.
    flyer.state.air[turbulence.settings_place() + 2] = 0.0;
    assert_eq!(flyer.next(), [0.0; 6]);
}

/// The names of JSBSim have its axes: the values belong together and to what the wind is.
#[test]
fn the_named_values_are_the_turbulence() {
    let model = model::<f64>(spec(TurbulenceKind::Dryden, 0.5));
    let mut flyer = Flyer::new(&model, (0, 30.0, Vec3::new(SPEED, 0.0, 0.0)), 0.01);
    for _ in 0..10 {
        flyer.next();
    }
    let input = flyer.input();
    let air = air_at(&input, 1, Vec3::new(0.0, 0.0, 30.0));
    let read = |wanted| value(&input, 1, wanted);
    // Without a place, x points to the east.
    assert!((read(TurbulenceValue::East) - air.velocity.x).abs() < 1e-14);
    assert!((read(TurbulenceValue::North) - air.velocity.y).abs() < 1e-14);
    assert_eq!(read(TurbulenceValue::Up), air.velocity.z);
    assert_eq!(read(TurbulenceValue::TurningZ), air.turning.z);
    assert_eq!((read(TurbulenceValue::Kind), read(TurbulenceValue::WindSpeed)), (3.0, WIND));
    // The world has none, and nor has anything that belongs to no vehicle.
    assert_eq!(air_at(&input, 0, Vec3::new(0.0, 0.0, 30.0)).velocity, Vec3::ZERO);
    assert!(read(TurbulenceValue::TurningX).abs() < FRAC_PI_2);
}

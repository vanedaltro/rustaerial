use rustaerial_math::{Mat3, Real, Vec3};
use rustaerial_model::{
    ForceStage, Forces, Model, Place, Sensor, SensorKind, SensorTarget, StageInput,
};

use crate::EarthField;
use crate::air::{self, Flow};

/// What sensors measure of the air and of the Earth: the pressure for barometers, the airspeed
/// where the wind is not the same everywhere, and the magnetic field if the model has a
/// [`Place`] with a year. It also lets turbulence and gusts go on from step to step. It adds no
/// force, so its [`StageKind`](rustaerial_model::StageKind) does not matter.
///
/// Without this stage a barometer shows zero, a magnetometer the constant field of the options,
/// an airspeed sensor knows only the steady wind, and turbulence stays as it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surroundings<T> {
    magnetic: Option<MagneticField<T>>,
    is_uniform: bool,
}

/// The magnetic field around the origin of the world, in world axes.
///
/// It changes so slowly that a straight line is enough: 10 km from the origin the error is
/// about 1 nT, and 100 km from it about 100 nT, where the model itself is wrong by about
/// 150 nT. So a step costs nothing, and also a GPU can do it with 32 bits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MagneticField<T> {
    pub(crate) at_origin: Vec3<T>,
    /// The change for each metre.
    pub(crate) slope: Mat3<T>,
}

impl MagneticField<f64> {
    pub(crate) fn new(place: &Place, year: f64) -> Self {
        /// Small next to the Earth, and large enough for the difference to have many digits.
        const STEP: f64 = 1000.0;
        let field = EarthField::new(year);
        let origin = place.origin();
        // The axes of the world as seen from the Earth. Its flat space goes on straight.
        let (sin, cos) = origin.latitude.sin_cos();
        let (sin_east, cos_east) = origin.longitude.sin_cos();
        let north = Vec3::new(-sin * cos_east, -sin * sin_east, cos);
        let east = Vec3::new(-sin_east, cos_east, 0.0);
        let down = Vec3::new(-cos * cos_east, -cos * sin_east, -sin);
        let to_local = Mat3::from_rows(north, east, down);
        let at = |position: Vec3<f64>| {
            let offset = to_local.transpose_mul(place.from_world(position));
            let value = field.at_earth_position(origin.earth_position() + offset);
            place.to_world(to_local * value)
        };
        let change = |axis: Vec3<f64>| (at(axis * STEP) - at(axis * -STEP)) * (0.5 / STEP);
        let columns = Mat3::<f64>::IDENTITY;
        let slope =
            Mat3::from_rows(change(columns.x), change(columns.y), change(columns.z)).transpose();
        Self { at_origin: at(Vec3::ZERO), slope }
    }
}

impl<T: Real> Surroundings<T> {
    /// `None` if the model has no sensor and no wind that needs it.
    #[must_use]
    pub fn new(model: &Model<T>) -> Option<Self> {
        let has = |kind| model.sensors().iter().any(|sensor| sensor.kind == kind);
        let place = model.options().place;
        let magnetic = place
            .filter(|_| has(SensorKind::Magnetometer))
            .and_then(|place| Some(MagneticField::new(&place, place.year?)))
            .map(|MagneticField { at_origin, slope }| MagneticField {
                at_origin: at_origin.cast(),
                slope: Mat3::from_rows(slope.x.cast(), slope.y.cast(), slope.z.cast()),
            });
        let is_uniform = model.air().is_uniform();
        if magnetic.is_none() && is_uniform && !has(SensorKind::Barometer) {
            return None;
        }
        Some(Self { magnetic, is_uniform })
    }
}

impl<T: Real> ForceStage<T> for Surroundings<T> {
    fn apply(&self, _: &StageInput<'_, T>, _: &mut Forces<T>) {}

    fn advance_air(&self, input: &StageInput<'_, T>, step: T, next: &mut [T]) {
        air::advance(input, step, next);
    }

    fn measure(&self, input: &StageInput<'_, T>, sensor: &Sensor<T>, values: &mut [T]) -> bool {
        let SensorTarget::Site { site, .. } = &sensor.target else { return false };
        let pose = input.bodies[site.body].pose * site.frame;
        match (sensor.kind, &self.magnetic) {
            (SensorKind::Barometer, _) => {
                values[0] = air::atmosphere::air(input, pose.position).pressure;
                true
            }
            (SensorKind::Airspeed, _) if !self.is_uniform => {
                let point = site.frame.position;
                let wind = Flow::new(input).velocity(site.body, point);
                let through_air = input.bodies[site.body].air_velocity(point, wind);
                values[0] = site.frame.rotation.transpose_mul(through_air).x;
                true
            }
            (SensorKind::Magnetometer, Some(field)) => {
                let here = field.at_origin + field.slope * pose.position;
                values.copy_from_slice(&pose.rotation.transpose_mul(here).to_array());
                true
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use rustaerial_math::Quat;
    use rustaerial_model::{
        BodyHandle, BodyMotion, ModelBuilder, MountSpec, SensorErrors, SensorSpec,
        SensorTargetSpec, SensorTiming, State,
    };

    use super::*;

    /// What a sensor at this place of the world shows.
    fn shown<T: Real>(
        kind: SensorKind,
        place: Option<Place>,
        position: Vec3<f64>,
        attitude: Quat<f64>,
    ) -> Option<Vec<f64>> {
        let mut builder = ModelBuilder::new();
        builder.options.place = place;
        let site = MountSpec { body: BodyHandle::WORLD, position, attitude };
        builder.add_sensor(SensorSpec {
            name: String::new(),
            kind,
            target: SensorTargetSpec::Site { site, reference: None },
            errors: SensorErrors::default(),
            timing: SensorTiming::default(),
        });
        let model = builder.build::<T>().unwrap();
        let state = State::new(&model);
        let bodies = [BodyMotion::default()];
        let input =
            StageInput { model: &model, state: &state, bodies: &bodies, rotor_accelerations: &[] };
        let sensor = &model.sensors()[0];
        let mut values = vec![T::ZERO; sensor.values.len()];
        Surroundings::new(&model)?
            .measure(&input, sensor, &mut values)
            .then(|| values.iter().map(|value| value.to_f64()).collect())
    }

    /// Row 1500 m of table I of the U.S. Standard Atmosphere 1976, in mbar, and that of
    /// 0 m.
    #[test]
    fn a_barometer_shows_the_printed_pressure() {
        let kind = SensorKind::Barometer;
        let at = |place, z| shown::<f64>(kind, place, Vec3::new(1.0, 2.0, z), Quat::IDENTITY);
        assert!((at(None, 0.0).unwrap()[0] - 101_325.0).abs() < 0.5);
        assert!((at(None, 1500.0).unwrap()[0] - 84_560.0).abs() < 5.0);
        let place = Some(Place { altitude: 1000.0, ..Place::default() });
        assert!((at(place, 500.0).unwrap()[0] - 84_560.0).abs() < 5.0);
        // The altitude in 32 bits is exact to 0.1 mm here, and the power to a few 1e-7.
        let single = shown::<f32>(kind, place, Vec3::new(0.0, 0.0, 500.0), Quat::IDENTITY);
        assert!((single.unwrap()[0] - 84_560.0).abs() < 5.0);
    }

    /// Row 4 of NOAA's test values: 43 degrees north, 93 degrees east, 65 km high.
    #[test]
    fn a_magnetometer_shows_the_field_of_the_earth() {
        let year = Some(2025.0);
        let place = Place {
            latitude: 43_f64.to_radians(),
            longitude: 93_f64.to_radians(),
            altitude: 65_000.0,
            year,
            ..Place::default()
        };
        let (north, east, down) = (24_299.852_822, 210.517_066, 50_037.923_998);
        let field = |place, attitude| {
            let kind = SensorKind::Magnetometer;
            let values = shown::<f64>(kind, Some(place), Vec3::ZERO, attitude).unwrap();
            Vec3::new(values[0], values[1], values[2]) * 1e9
        };
        let close = |found: Vec3<f64>, x, y, z| {
            // The test of the field explains the size.
            assert!((found - Vec3::new(x, y, z)).norm() < 1e-3, "{found:?}");
        };
        close(field(place, Quat::IDENTITY), east, north, -down);
        close(field(Place { heading: 0.0, ..place }, Quat::IDENTITY), north, -east, -down);
        // Turned by a quarter to the left, the sensor has its x axis in the north.
        let turned = Quat::from_rotation_vector(Vec3::new(0.0, 0.0, std::f64::consts::FRAC_PI_2));
        close(field(place, turned), north, -east, -down);

        // Without a year the field of the options counts, which the dynamics know.
        let place = Place { year: None, ..place };
        let kind = SensorKind::Magnetometer;
        assert_eq!(shown::<f64>(kind, Some(place), Vec3::ZERO, Quat::IDENTITY), None);
    }

    /// Against the whole sum at the same point.
    #[test]
    fn the_field_changes_with_the_place() {
        for latitude in [-1.4, -0.3, 0.9] {
            let place = Place {
                latitude,
                longitude: 2.0,
                altitude: 300.0,
                year: Some(2026.99),
                ..Place::default()
            };
            let local = MagneticField::new(&place, 2026.99);
            let field = EarthField::new(2026.99);
            for (distance, limit) in [(100.0, 1e-3), (10_000.0, 1.5), (100_000.0, 150.0)] {
                // Straight up, where a flat world has no error of its own.
                let up = Vec3::new(0.0, 0.0, distance);
                let expected = place.to_world(field.at(&place.location(up)));
                let error = (local.at_origin + local.slope * up - expected).norm() * 1e9;
                assert!(error < limit, "{latitude}, {distance}: {error} nT");
                // To the side the vertical turns too, by the distance over the radius.
                let side = Vec3::new(0.6, 0.8, 0.0) * distance;
                let expected = place.to_world(field.at(&place.location(side)));
                let error = (local.at_origin + local.slope * side - expected).norm() * 1e9;
                let turn = distance / 6.35e6 * expected.norm() * 1e9 * (1.0 + latitude.tan().abs());
                assert!(error < limit + 1.05 * turn, "{latitude}, {distance}: {error} nT");
            }
        }
    }
}

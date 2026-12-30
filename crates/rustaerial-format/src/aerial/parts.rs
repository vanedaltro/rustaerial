//! Errors of inertial sensors from their data sheets, for `part` in `sensor_errors`.
//!
//! All values stand in the column "Typ" of a table: about what most parts show, and
//! neither the largest error nor what the maker promises. They were read in the documents
//! named below. What a sheet does not give is zero here, and that is much:
//!
//! - None gives the bias instability, a drift or its random walk. For flights of more
//!   than a minute without GPS, take them from an Allan deviation of the real part.
//! - The typical offset is taken as the standard deviation of the bias at the start.
//!   That is our reading of "typical": the sheets do not say what it is. Offsets after
//!   soldering or over the life of the part can be larger.
//! - Errors of scale and alignment are different for each part and have no typical sign,
//!   so they are left out. A sheet gives, for example, 0.5 % and 0.5 degrees.
//!
//! The range is the widest that can be chosen, because propellers shake a drone, and the
//! resolution is that of this range. Real programs often choose a smaller one. The sheets
//! give the noise for smaller ranges, as noted, and call it a density in the flat part
//! of the spectrum. The rate depends on the program, so `rate` is left to the file.
//!
//! Conversions: 1 g is 9.80665 m/s^2 and 1 degree/s is pi/180 rad/s. A sensitivity of
//! `S` steps for each unit is a resolution of `1/S`. The noise density `S` of a sheet gives
//! a standard deviation of `S sqrt(W)` in a bandwidth `W`: the ICM-42688-P states 0.0028
//! degrees/s/sqrt(Hz) and also 0.028 degrees/s in 100 Hz. `noise_density` is the
//! coefficient `N` of the Allan deviation, which is `S / sqrt(2)`.

use std::f64::consts::FRAC_1_SQRT_2;

use rustaerial_math::Vec3;
use rustaerial_model::{Range, SensorErrors, SensorKind};

use super::units::{DEGREE, GRAVITY};

/// The names of all parts.
pub(super) const NAMES: [&str; 3] = [PARTS[0].name, PARTS[1].name, PARTS[2].name];

/// An inertial sensor, in the units of its data sheet.
struct Part {
    name: &'static str,
    /// In g.
    acceleration: Values,
    /// In degrees/s.
    turn: Values,
}

struct Values {
    /// It measures from minus this to this.
    range: f64,
    /// Steps for each unit.
    sensitivity: f64,
    offset: f64,
    /// For each root of a hertz.
    density: [f64; 3],
}

const PARTS: [Part; 3] = [
    // Bosch Sensortec, BMI088 data sheet, document BST-BMI088-DS000-19, revision 1.9,
    // January 2024.
    Part {
        name: "bmi088",
        // Table 4: sensitivity at 24 g; zero-g offset 20 mg, stated for 6 g; output noise
        // density 160 ug/sqrt(Hz) for x and y and 190 for z, stated for 3 g.
        acceleration: Values {
            range: 24.0,
            sensitivity: 1365.0,
            offset: 20e-3,
            density: [160e-6, 160e-6, 190e-6],
        },
        // Table 5: sensitivity at 2000 degrees/s; zero-rate offset 1 degree/s; noise 0.014
        // degrees/s/sqrt(Hz), stated for a bandwidth of 47 Hz.
        turn: Values { range: 2000.0, sensitivity: 16.384, offset: 1.0, density: [0.014; 3] },
    },
    // Bosch Sensortec, BMI270 data sheet, document BST-BMI270-DS000-08, revision 1.6,
    // March 2026.
    Part {
        name: "bmi270",
        // Table 2: sensitivity at 16 g; zero-g offset over life 20 mg; output noise density
        // 0.16 mg/sqrt(Hz), stated for 8 g.
        acceleration: Values {
            range: 16.0,
            sensitivity: 2048.0,
            offset: 20e-3,
            density: [0.16e-3; 3],
        },
        // Table 3: sensitivity at 2000 degrees/s; zero-rate offset over life 0.5 degrees/s;
        // noise density 0.007 degrees/s/sqrt(Hz) in performance mode. Normal mode has 0.010.
        turn: Values { range: 2000.0, sensitivity: 16.384, offset: 0.5, density: [0.007; 3] },
    },
    // TDK InvenSense, ICM-42688-P data sheet, document DS-000347, revision 1.6,
    // 20 June 2021. There is a later revision that was not read.
    Part {
        name: "icm42688p",
        // Table 2: sensitivity at 16 g; initial tolerance of the zero-g output 20 mg; noise
        // density at 10 Hz 65 ug/sqrt(Hz) for x and y and 70 for z.
        acceleration: Values {
            range: 16.0,
            sensitivity: 2048.0,
            offset: 20e-3,
            density: [65e-6, 65e-6, 70e-6],
        },
        // Table 1: sensitivity at 2000 degrees/s; initial tolerance of the zero-rate output
        // 0.5 degrees/s; noise density at 10 Hz 0.0028 degrees/s/sqrt(Hz).
        turn: Values { range: 2000.0, sensitivity: 16.4, offset: 0.5, density: [0.0028; 3] },
    },
];

/// The errors of the part with this name in SI units. `None` for what it does not
/// measure.
pub(super) fn errors(name: &str, kind: SensorKind) -> Option<SensorErrors> {
    let part = PARTS.iter().find(|part| part.name == name)?;
    let (Values { range, sensitivity, offset, density }, unit) = match kind {
        SensorKind::Accelerometer => (&part.acceleration, GRAVITY),
        SensorKind::Gyroscope => (&part.turn, DEGREE),
        _ => return None,
    };
    Some(SensorErrors {
        bias_deviation: Vec3::splat(offset * unit),
        noise_density: Vec3::from_array(*density) * (unit * FRAC_1_SQRT_2),
        range: Some(Range { lower: -range * unit, upper: range * unit }),
        resolution: unit / sensitivity,
        ..SensorErrors::default()
    })
}

#[cfg(test)]
mod tests {
    use rustaerial_math::Quat;
    use rustaerial_model::{
        BodyHandle, ModelBuilder, MountSpec, SensorSpec, SensorTargetSpec, SensorTiming,
    };

    use super::*;

    /// The SI values were computed by hand from the sheets, with six digits. Densities are
    /// those of the sheets divided by the root of 2.
    #[test]
    fn values_of_the_sheets_become_si() {
        for (name, kind, [offset, density, last, range, step]) in [
            (
                "bmi088",
                SensorKind::Accelerometer,
                [0.196133, 1.109496e-3, 1.317526e-3, 235.3596, 7.184359e-3],
            ),
            (
                "bmi088",
                SensorKind::Gyroscope,
                [1.745329e-2, 1.727788e-4, 1.727788e-4, 34.90659, 1.065264e-3],
            ),
            (
                "bmi270",
                SensorKind::Accelerometer,
                [0.196133, 1.109496e-3, 1.109496e-3, 156.9064, 4.788403e-3],
            ),
            (
                "bmi270",
                SensorKind::Gyroscope,
                [8.726646e-3, 8.638939e-5, 8.638939e-5, 34.90659, 1.065264e-3],
            ),
            (
                "icm42688p",
                SensorKind::Accelerometer,
                [0.196133, 4.507327e-4, 4.854044e-4, 156.9064, 4.788403e-3],
            ),
            (
                "icm42688p",
                SensorKind::Gyroscope,
                [8.726646e-3, 3.455576e-5, 3.455576e-5, 34.90659, 1.064225e-3],
            ),
        ] {
            let errors = errors(name, kind).unwrap();
            let noise = errors.noise_density;
            let found = [
                errors.bias_deviation.x,
                noise.x,
                noise.z,
                errors.range.unwrap().upper,
                errors.resolution,
            ];
            for (found, expected) in found.into_iter().zip([offset, density, last, range, step]) {
                assert!((found / expected - 1.0).abs() < 1e-6, "{name}: {found} {expected}");
            }
        }
        assert!(errors("bmi088", SensorKind::Barometer).is_none());
        assert!(errors("bmi", SensorKind::Gyroscope).is_none());
    }

    /// Tables 1 and 2 of the ICM-42688-P also give the noise in a bandwidth of 100 Hz:
    /// 0.028 degrees/s and 0.65 mg for x. That is all the noise of 200 readings per second.
    #[test]
    fn readings_are_as_noisy_as_the_sheet_says() {
        for (kind, expected) in [
            (SensorKind::Gyroscope, 0.028 * DEGREE),
            (SensorKind::Accelerometer, 0.65e-3 * GRAVITY),
        ] {
            let site = MountSpec {
                body: BodyHandle::WORLD,
                position: Vec3::ZERO,
                attitude: Quat::IDENTITY,
            };
            let mut builder = ModelBuilder::new();
            builder.add_sensor(SensorSpec {
                name: String::new(),
                kind,
                target: SensorTargetSpec::Site { site, reference: None },
                errors: errors("icm42688p", kind).unwrap(),
                timing: SensorTiming { period: 1.0 / 200.0, ..SensorTiming::default() },
            });
            let found = builder.build::<f64>().unwrap().sensors()[0].chain.noise.x;
            assert!((found / expected - 1.0).abs() < 1e-3, "{found} instead of {expected}");
        }
    }
}

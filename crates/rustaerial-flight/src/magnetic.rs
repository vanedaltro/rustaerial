//! The magnetic field of the Earth by the World Magnetic Model 2025.
//!
//! The model is a sum of spherical harmonics up to degree 12, whose coefficients change
//! evenly with time: A. Chulliat et al., *The US/UK World Magnetic Model for 2025-2030:
//! Technical Report*, NOAA, 2025, doi 10.25923/prbc-s316. `data/WMM2025.COF` has the
//! coefficients as NOAA published them, see THIRD-PARTY.md. They hold from 2025.0 to
//! 2030.0. A later model has a file of the same form.

use rustaerial_math::Vec3;
use rustaerial_model::Location;

const COEFFICIENTS: &str = include_str!("data/WMM2025.COF");

/// The highest degree of the sum.
const DEGREE: usize = 12;
/// The radius in m to which the coefficients belong.
const RADIUS: f64 = 6_371_200.0;

type Table = [[f64; DEGREE + 2]; DEGREE + 2];

/// The magnetic field of the Earth at one time.
///
/// It is that of the core and mantle. What rocks, buildings and the sun add is not in it:
/// 90 % of measurements at sea level are within about 1 degree of its direction.
#[derive(Clone, Debug, PartialEq)]
pub struct EarthField {
    /// The factors of the terms with cosine and sine, by degree and order, in T.
    cosine: Table,
    sine: Table,
}

impl EarthField {
    /// The field in a year with a fraction, such as 2026.5. The model holds only for
    /// [`MAGNETIC_YEARS`](rustaerial_model::MAGNETIC_YEARS), and gets worse outside.
    #[must_use]
    pub fn new(year: f64) -> Self {
        let mut lines = COEFFICIENTS.lines();
        // The first line has the year in which the coefficients begin.
        let epoch = lines.next().and_then(|line| line.split_whitespace().next()?.parse().ok());
        let time = year - epoch.unwrap_or(year);
        let mut field =
            Self { cosine: [[0.0; DEGREE + 2]; DEGREE + 2], sine: [[0.0; DEGREE + 2]; DEGREE + 2] };
        for line in lines {
            let mut words = line.split_whitespace();
            let mut place = || words.next()?.parse::<usize>().ok().filter(|n| *n <= DEGREE);
            // The last lines have no numbers of this size.
            let (Some(degree), Some(order)) = (place(), place()) else { break };
            let mut number = || words.next().and_then(|word| word.parse().ok()).unwrap_or(0.0);
            let [g, h, g_rate, h_rate] = [number(), number(), number(), number()];
            // From nT, and from the normalisation of A. Schmidt to none.
            let scale = 1e-9 * schmidt(degree, order);
            field.cosine[degree][order] = (g + g_rate * time) * scale;
            field.sine[degree][order] = (h + h_rate * time) * scale;
        }
        field
    }

    /// The field in tesla at a place whose altitude counts from the ellipsoid of WGS 84,
    /// with the axes north, east and down.
    #[must_use]
    pub fn at(&self, location: &Location) -> Vec3<f64> {
        to_north_east_down(location, self.at_earth_position(location.earth_position()))
    }

    /// The field in tesla at a point outside the core of the Earth, both in the axes of
    /// [`Location::earth_position`].
    ///
    /// The harmonics are those of a gravity field, whose gradient has a form without
    /// angles and so without special cases at the poles: O. Montenbruck, E. Gill,
    /// *Satellite Orbits*, Springer 2000, equations 3.29 to 3.33.
    #[must_use]
    pub fn at_earth_position(&self, position: Vec3<f64>) -> Vec3<f64> {
        let square = position.dot(position);
        let ratio = RADIUS * RADIUS / square;
        let Vec3 { x, y, z } = position * (RADIUS / square);
        // One more degree and order than the coefficients have.
        let (mut v, mut w) = (Table::default(), Table::default());
        v[0][0] = RADIUS / square.sqrt();
        for order in 0..=DEGREE + 1 {
            if order > 0 {
                let factor = number(2 * order - 1);
                let (a, b) = (v[order - 1][order - 1], w[order - 1][order - 1]);
                v[order][order] = factor * (x * a - y * b);
                w[order][order] = factor * (x * b + y * a);
            }
            for degree in order + 1..=DEGREE + 1 {
                let first = number(2 * degree - 1) / number(degree - order) * z;
                let second = number(degree + order - 1) / number(degree - order) * ratio;
                for table in [&mut v, &mut w] {
                    let before = if degree > order + 1 { table[degree - 2][order] } else { 0.0 };
                    table[degree][order] = first * table[degree - 1][order] - second * before;
                }
            }
        }
        let mut field = Vec3::ZERO;
        for degree in 1..=DEGREE {
            let (v, w) = (&v[degree + 1], &w[degree + 1]);
            for order in 0..=degree {
                let (c, s) = (self.cosine[degree][order], self.sine[degree][order]);
                let up = Vec3::new(
                    c * v[order + 1] + s * w[order + 1],
                    c * w[order + 1] - s * v[order + 1],
                    2.0 * number(degree - order + 1) * (c * v[order] + s * w[order]),
                );
                if order == 0 {
                    field += Vec3::new(up.x, up.y, up.z * 0.5);
                } else {
                    let factor = number((degree - order + 2) * (degree - order + 1));
                    let (a, b) = (v[order - 1], w[order - 1]);
                    let down = Vec3::new(-(c * a + s * b), c * b - s * a, 0.0) * factor;
                    field += (up + down) * 0.5;
                }
            }
        }
        field
    }
}

/// Turns a vector from the axes of the Earth into north, east and down at a place.
fn to_north_east_down(location: &Location, v: Vec3<f64>) -> Vec3<f64> {
    let (sin, cos) = location.latitude.sin_cos();
    let (sin_east, cos_east) = location.longitude.sin_cos();
    let outward = v.x * cos_east + v.y * sin_east;
    let east = v.y * cos_east - v.x * sin_east;
    Vec3::new(v.z * cos - outward * sin, east, -(outward * cos + v.z * sin))
}

/// The factor between a function in the normalisation of Schmidt and one without any:
/// `sqrt(2 (n - m)! / (n + m)!)`, or 1 for m = 0.
fn schmidt(degree: usize, order: usize) -> f64 {
    if order == 0 {
        return 1.0;
    }
    let product: f64 = (degree - order + 1..=degree + order).map(number).product();
    (2.0 / product).sqrt()
}

#[allow(clippy::cast_precision_loss, reason = "they are small")]
fn number(value: usize) -> f64 {
    value as f64
}

#[cfg(test)]
mod tests {
    use rustaerial_model::MAGNETIC_YEARS;

    use super::*;

    /// NOAA publishes these values with the coefficients, so that programs can be tested.
    #[test]
    fn the_field_has_the_published_values() {
        let text = include_str!("../tests/data/wmm2025-test-values.txt");
        let mut count = 0;
        for line in text.lines().filter(|line| !line.starts_with('#')) {
            let row: Vec<f64> = line.split_whitespace().map(|n| n.parse().unwrap()).collect();
            let [year, altitude, latitude, longitude, declination, inclination, _, x, y, z, ..] =
                row[..]
            else {
                panic!("{line}")
            };
            let place = Location {
                latitude: latitude.to_radians(),
                longitude: longitude.to_radians(),
                altitude: altitude * 1000.0,
            };
            let found = EarthField::new(year).at(&place) * 1e9;
            // They have six digits after the point. But the north part of the published ones
            // is up to 7.2e-4 nT away from the sum that the report defines, where 40 digits
            // give the same as this code. The other two are as exact as their digits.
            let error = found - Vec3::new(x, y, z);
            assert!(error.x.abs() < 1e-3, "{line}: {error:?}");
            assert!(error.y.abs() < 2e-6 && error.z.abs() < 4e-6, "{line}: {error:?}");
            let flat = found.x.hypot(found.y);
            assert!((found.y.atan2(found.x).to_degrees() - declination).abs() < 0.00501, "{line}");
            assert!((found.z.atan2(flat).to_degrees() - inclination).abs() < 0.00501, "{line}");
            count += 1;
        }
        assert_eq!(count, 100);
    }

    #[test]
    fn the_file_is_whole_and_its_years_are_known() {
        let first: f64 = COEFFICIENTS.split_whitespace().next().unwrap().parse().unwrap();
        assert_eq!(MAGNETIC_YEARS, [first, first + 5.0]);
        assert_eq!(COEFFICIENTS.lines().filter(|line| !line.starts_with("999")).count(), 1 + 90);
        let field = EarthField::new(2025.0);
        assert!((field.cosine[1][0] + 29351.8e-9).abs() < 1e-18);
        assert!((field.sine[12][12] - 0.2e-9 * schmidt(12, 12)).abs() < 1e-24);
    }

    #[test]
    fn poles_are_nothing_special() {
        let field = EarthField::new(2027.0);
        for sign in [-1.0, 1.0] {
            let pole = Location {
                latitude: sign * std::f64::consts::FRAC_PI_2,
                longitude: 0.3,
                altitude: 0.0,
            };
            let near = Location { latitude: pole.latitude - sign * 1e-9, ..pole };
            // A few millimetres away.
            assert!((field.at(&pole) - field.at(&near)).norm() < 1e-12);
        }
    }
}

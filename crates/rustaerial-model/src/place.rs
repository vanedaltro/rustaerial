//! A place on Earth, and a date.

use rustaerial_math::Vec3;

/// The years for which the magnetic field of the Earth is known: those of the World
/// Magnetic Model in `rustaerial-flight`.
pub const MAGNETIC_YEARS: [f64; 2] = [2025.0, 2030.0];

/// The larger half axis of the Earth in m, and how much it is flattened: *World Geodetic
/// System 1984*, NGA.STND.0036.
const RADIUS: f64 = 6_378_137.0;
const FLATTENING: f64 = 1.0 / 298.257_223_563;

/// Where on Earth the origin of the world is, and when.
///
/// The world stays flat: it is the plane that touches the Earth there. The numbers are
/// always of 64 bits, because 32 bits are a metre on the scale of the Earth.
///
/// A sensor for the pressure of the air uses the altitude, and one for the magnetic field
/// all of it. [`location`](Self::location) gives the place of any point of the world, for
/// example of what a satellite receiver shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    /// The geodetic latitude in radians, above zero in the north.
    pub latitude: f64,
    /// The longitude in radians, above zero in the east.
    pub longitude: f64,
    /// The altitude of the origin in m. For the pressure it counts from sea level, and for
    /// everything else from the ellipsoid of WGS 84. Both are at most 110 m apart, which
    /// changes the magnetic field by less than a ten thousandth.
    pub altitude: f64,
    /// Where the x axis of the world points to on a compass that knows true north, in
    /// radians: zero is north, and a quarter turn is east.
    pub heading: f64,
    /// The date as a year with a fraction, such as 2026.5 for the middle of 2026. With it,
    /// the magnetic field is that of the Earth. It must be in [`MAGNETIC_YEARS`], and does
    /// not move on while the model does.
    pub year: Option<f64>,
}

impl Default for Place {
    /// At sea level where the equator meets the meridian of Greenwich, with x to the east
    /// and y to the north, and no date.
    fn default() -> Self {
        Self {
            latitude: 0.0,
            longitude: 0.0,
            altitude: 0.0,
            heading: std::f64::consts::FRAC_PI_2,
            year: None,
        }
    }
}

/// A point near the Earth.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Location {
    /// The geodetic latitude in radians.
    pub latitude: f64,
    /// The longitude in radians, from -pi to pi.
    pub longitude: f64,
    /// The altitude in m, counted as that of the [`Place`].
    pub altitude: f64,
}

impl Location {
    /// The point in axes that turn with the Earth: x through the meridian of Greenwich at
    /// the equator, z through the north pole.
    #[must_use]
    pub fn earth_position(&self) -> Vec3<f64> {
        let (sin, cos) = self.latitude.sin_cos();
        let (sin_east, cos_east) = self.longitude.sin_cos();
        let square = FLATTENING * (2.0 - FLATTENING);
        // The way along the vertical down to the axis of the Earth.
        let normal = RADIUS / (1.0 - square * sin * sin).sqrt();
        let across = (normal + self.altitude) * cos;
        let up = (normal * (1.0 - square) + self.altitude) * sin;
        Vec3::new(across * cos_east, across * sin_east, up)
    }
}

impl Place {
    /// The origin of the world.
    #[must_use]
    pub fn origin(&self) -> Location {
        let Self { latitude, longitude, altitude, .. } = *self;
        Location { latitude, longitude, altitude }
    }

    /// Where a point of the world is on Earth.
    ///
    /// Distances along the plane of the world are taken as distances along the surface, as
    /// usual for a flat world. Next to the real Earth a point `d` metres from the origin is
    /// `d^2 / 2R` too low: 8 cm after 1 km and 8 m after 10 km. Near a pole the longitude
    /// says little.
    #[must_use]
    pub fn location(&self, position: Vec3<f64>) -> Location {
        use std::f64::consts::{FRAC_PI_2, PI, TAU};
        let [north, east, down] = self.from_world(position).to_array();
        let (sin, cos) = self.latitude.sin_cos();
        let square = FLATTENING * (2.0 - FLATTENING);
        let bend = 1.0 - square * sin * sin;
        // The radii of the surface towards the east and towards the north.
        let normal = RADIUS / bend.sqrt();
        let meridian = normal * (1.0 - square) / bend;
        let latitude = self.latitude + north / (meridian + self.altitude);
        // At a pole there is no east.
        let longitude = self.longitude + east / ((normal + self.altitude) * cos.max(1e-9));
        Location {
            latitude: latitude.clamp(-FRAC_PI_2, FRAC_PI_2),
            longitude: longitude - TAU * ((longitude + PI) / TAU).floor(),
            altitude: self.altitude - down,
        }
    }

    /// Turns a vector with the axes north, east and down into world axes.
    #[must_use]
    pub fn to_world(&self, vector: Vec3<f64>) -> Vec3<f64> {
        let Vec3 { x: north, y: east, z: down } = vector;
        let (sin, cos) = self.heading.sin_cos();
        Vec3::new(north * cos + east * sin, north * sin - east * cos, -down)
    }

    /// Turns a vector in world axes into the axes north, east and down.
    #[must_use]
    pub fn from_world(&self, vector: Vec3<f64>) -> Vec3<f64> {
        // The same turn over is its own opposite.
        self.to_world(vector)
    }

    pub(crate) fn check(&self) -> Result<(), &'static str> {
        use std::f64::consts::{FRAC_PI_2, TAU};
        let Self { latitude, longitude, altitude, heading, year } = *self;
        let is_within = |value: f64, most: f64| value.abs() <= most;
        if !is_within(latitude, FRAC_PI_2) || !is_within(longitude, TAU) {
            return Err("the latitude must be from -90 to 90 degrees, and the longitude from \
                        -360 to 360");
        }
        if !is_within(heading, TAU) {
            return Err("the heading must be from -360 to 360 degrees");
        }
        if !(-10_000.0..=1e6).contains(&altitude) {
            return Err("the altitude of the place must be from -10 to 1000 km");
        }
        let [first, last] = MAGNETIC_YEARS;
        if year.is_some_and(|year| !(first..=last).contains(&year)) {
            return Err("the magnetic field of the Earth is only known from 2025 to 2030");
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_place_knows_its_directions() {
        // By default x is east and y is north.
        let place = Place::default();
        let near = |a: Vec3<f64>, b: [f64; 3]| assert!((a - Vec3::from_array(b)).norm() < 1e-15);
        near(place.to_world(Vec3::new(1.0, 0.0, 0.0)), [0.0, 1.0, 0.0]);
        near(place.to_world(Vec3::new(0.0, 1.0, 0.0)), [1.0, 0.0, 0.0]);
        near(place.to_world(Vec3::new(0.0, 0.0, 1.0)), [0.0, 0.0, -1.0]);
        // Then x is north and y is west.
        let place = Place { heading: 0.0, ..place };
        near(place.to_world(Vec3::new(1.0, 2.0, 0.0)), [1.0, -2.0, 0.0]);
        let place = Place { heading: 0.7, ..place };
        let vector = Vec3::new(0.3, -2.0, 5.0);
        near(place.to_world(place.from_world(vector)), vector.to_array());
    }

    /// Against the exact way through the axes of the Earth.
    #[test]
    fn a_location_is_where_the_plane_says() {
        for latitude in [-1.2_f64, 0.0, 0.8] {
            let place =
                Place { latitude, longitude: 3.1, altitude: 500.0, heading: 0.4, year: None };
            let (sin, cos) = latitude.sin_cos();
            let (sin_east, cos_east) = place.longitude.sin_cos();
            let north = Vec3::new(-sin * cos_east, -sin * sin_east, cos);
            let east = Vec3::new(-sin_east, cos_east, 0.0);
            let up = Vec3::new(cos * cos_east, cos * sin_east, sin);
            for point in [[100.0, -50.0, 20.0], [-70.0, 90.0, -5.0]] {
                let point = Vec3::from_array(point);
                let local = place.from_world(point);
                let expected = place.origin().earth_position() + north * local.x + east * local.y
                    - up * local.z;
                let found = place.location(point).earth_position();
                // The plane leaves the surface by d^2 / 2R = 1 mm, and the parallels are
                // bent by as much times the tangent of the latitude.
                assert!((found - expected).norm() < 4e-3, "{latitude}");
            }
        }
        // Beyond the date line it goes on from the other side.
        let east = Place { longitude: std::f64::consts::PI - 1e-4, ..Place::default() };
        assert!(east.location(Vec3::new(1000.0, 0.0, 0.0)).longitude < -3.1);
        let pole = Place { latitude: std::f64::consts::FRAC_PI_2, ..Place::default() };
        let over = pole.location(Vec3::new(1.0, 1.0, 1.0));
        assert_eq!(over.latitude, pole.latitude);
        assert!(over.longitude.is_finite());
    }
}

//! The shortest way between two places on the ellipsoid of the earth.
//!
//! This solves the equations in C. F. F. Karney, "Algorithms for geodesics", Journal of Geodesy
//! 87, 2013. Its integrals are computed with a quadrature here, so no tables of series are
//! needed. Everything is in 64 bit, because 32 would give places that are metres off.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// The ellipsoid of JSBSim, which has its half axes in feet: WGS 84, but for 0.06 mm.
const EQUATOR: f64 = 20_925_646.325_46 * 0.3048;
const POLE: f64 = 20_855_486.595_1 * 0.3048;
const FLATTENING: f64 = (EQUATOR - POLE) / EQUATOR;
/// The squares of its first and second eccentricity.
const ECCENTRICITY: f64 = FLATTENING * (2.0 - FLATTENING);
const SECOND: f64 = ECCENTRICITY / (1.0 - ECCENTRICITY);

/// Gauss's quadrature with ten points: where each pair is, and how much it counts. What is
/// integrated bends so little that the error is below 1e-13 even halfway round the earth.
const POINTS: [(f64, f64); 5] = [
    (0.148_874_338_981_631_2, 0.295_524_224_714_752_9),
    (0.433_395_394_129_247_2, 0.269_266_719_309_996_3),
    (0.679_409_568_299_024_4, 0.219_086_362_515_982),
    (0.865_063_366_688_984_5, 0.149_451_349_150_580_6),
    (0.973_906_528_517_171_7, 0.066_671_344_308_688_1),
];

/// The cosine of the latitude of a pole. It is not zero, because a pole would have no longitude.
const AT_POLE: f64 = 1e-150;

/// More than any pair of places needs.
const ROUNDS: usize = 120;

/// The way from one place to another.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Way {
    /// Its length in metres.
    pub distance: f64,
    /// The direction in which it begins, in radians from north to the east, from -pi to pi.
    pub heading: f64,
}

/// The shortest way from one place to another one, each with its geodetic latitude and its
/// longitude in radians. NaN for latitudes beyond a pole.
#[inline(never)]
pub(super) fn way(from: [f64; 2], to: [f64; 2]) -> Way {
    let [from_latitude, to_latitude] = [from[0], to[0]];
    let turn = to[1] - from[1];
    let is_possible =
        turn.is_finite() && from_latitude.abs() <= FRAC_PI_2 && to_latitude.abs() <= FRAC_PI_2;
    if !is_possible {
        return Way { distance: f64::NAN, heading: f64::NAN };
    }
    let turn = turn - TAU * (turn / TAU).round();
    // By symmetry, all ways are like one that begins in the south, at least as far from the
    // equator as it ends, and that goes east.
    let is_swapped = from_latitude.abs() < to_latitude.abs();
    let (mut first, mut second) = (from_latitude, to_latitude);
    if is_swapped {
        (first, second) = (second, first);
    }
    let north = if first < 0.0 { 1.0 } else { -1.0 };
    let line = solve(Latitude::new(first * north), Latitude::new(second * north), turn.abs());
    // Backwards, the way begins where the other one ends, in the opposite direction. East stays
    // east, since the places are swapped too.
    let (sin, cos) = if is_swapped { line.end } else { line.start };
    let north = if is_swapped { -north } else { north };
    let heading = sin.atan2(cos * north);
    let heading = if turn < 0.0 { -heading } else { heading };
    // South has two numbers. JSBSim gives this one.
    Way { distance: line.length, heading: if heading <= -PI { PI } else { heading } }
}

/// The sine and cosine of a reduced latitude: that of the same place on the sphere around the
/// ellipsoid.
#[derive(Clone, Copy)]
struct Latitude {
    sin: f64,
    cos: f64,
}

impl Latitude {
    fn new(geodetic: f64) -> Self {
        let (sin, cos) = geodetic.sin_cos();
        let cos = if geodetic.abs() < FRAC_PI_2 { cos } else { AT_POLE };
        let sin = sin * (1.0 - FLATTENING);
        let size = sin.hypot(cos);
        Self { sin: sin / size, cos: cos / size }
    }
}

/// A geodesic between two latitudes.
struct Line {
    /// How much further east it ends.
    turn: f64,
    /// How fast that grows with the angle from north at which the line starts.
    slope: f64,
    length: f64,
    /// Sine and cosine of the angle from north, at both ends.
    start: (f64, f64),
    end: (f64, f64),
}

/// Finds the line that ends this much further east, from 0 to pi.
fn solve(first: Latitude, second: Latitude, turn: f64) -> Line {
    // Along a meridian. To the other side of the earth, it goes over the nearer pole.
    if turn <= 0.0 || turn >= PI {
        let cos = if turn <= 0.0 { 1.0 } else { -1.0 };
        return line(first, second, (0.0, cos));
    }
    // All lines from a pole are meridians, and the direction says which one.
    if first.cos < 2.0 * AT_POLE {
        let (sin, cos) = turn.sin_cos();
        return Line { end: (0.0, 1.0), ..line(first, second, (sin, cos)) };
    }
    let mut first = first;
    if first.sin == 0.0 {
        if turn <= (1.0 - FLATTENING) * PI {
            let east = (1.0, 0.0);
            return Line { turn, slope: 0.0, length: EQUATOR * turn, start: east, end: east };
        }
        // Further than this, leaving the equator is shorter. The side no longer matters, and it
        // is the same as that of a place just south of it.
        first.sin = -1e-150;
    }
    // The unknown is the angle from east to north, since many lines start nearly to the east, and
    // a number near zero is more exact. It begins with that on a sphere, with as much turn as a
    // line on the ellipsoid has there.
    let middle = f64::midpoint(first.cos, second.cos);
    let (sin, cos) = (turn / (1.0 - ECCENTRICITY * middle * middle).sqrt()).min(PI).sin_cos();
    let north = first.cos * second.sin - first.sin * second.cos * cos;
    let mut angle = north.atan2(second.cos * sin);
    // A line that starts further to the south turns more.
    let (mut least, mut most) = (-FRAC_PI_2, FRAC_PI_2);
    let mut found = line(first, second, (angle.cos(), angle.sin()));
    for _ in 0..ROUNDS {
        let off = found.turn - turn;
        // That is 3 nm, which is about as exact as the sum of the parts.
        if off.abs() <= 2.0 * f64::EPSILON {
            break;
        }
        if off > 0.0 {
            least = angle;
        } else {
            most = angle;
        }
        let change = off / found.slope;
        let mut next = angle + change;
        if !(next > least && next < most) {
            next = f64::midpoint(least, most);
        }
        if (next - angle).abs() <= f64::EPSILON * angle.abs() {
            break;
        }
        angle = next;
        found = line(first, second, (angle.cos(), angle.sin()));
    }
    found
}

/// The line that starts at the first latitude in this direction, up to the second one.
fn line(first: Latitude, second: Latitude, start: (f64, f64)) -> Line {
    let (sin, cos) = start;
    // On the sphere, lines are great circles. This one crosses the equator in this direction.
    let east = sin * first.cos;
    let north = cos.hypot(sin * first.sin);
    // How far north the line goes at both ends, times the cosine of the latitude there.
    let first_north = cos * first.cos;
    let nearer = if first.cos < -first.sin {
        (second.cos - first.cos) * (second.cos + first.cos)
    } else {
        (first.sin - second.sin) * (first.sin + second.sin)
    };
    let second_north = (first_north * first_north + nearer.max(0.0)).sqrt();
    // Angles from that crossing, along the circle and in longitude.
    let from = f64::atan2(first.sin, first_north);
    let arc = between([first.sin, first_north], [second.sin, second_north]);
    let sphere = between([east * first.sin, first_north], [east * second.sin, second_north]);

    let bend = SECOND * north * north;
    let integrals = integrals(bend, from, arc);
    let turn = sphere - FLATTENING * east * integrals.turn;
    // How far apart two lines are at the end that start in slightly different directions.
    let ((sin_1, cos_1), (sin_2, cos_2)) = (from.sin_cos(), (from + arc).sin_cos());
    let apart = (1.0 + bend * sin_2 * sin_2).sqrt() * cos_1 * sin_2
        - (1.0 + bend * sin_1 * sin_1).sqrt() * sin_1 * cos_2
        - cos_1 * cos_2 * integrals.apart;
    Line {
        turn,
        slope: (1.0 - FLATTENING) * apart / second_north,
        length: POLE * integrals.length,
        start,
        end: (east, second_north),
    }
}

/// The angle from one direction to the other, from 0 to pi, exact also if it is small.
fn between([y1, x1]: [f64; 2], [y2, x2]: [f64; 2]) -> f64 {
    (y2 * x1 - y1 * x2).max(0.0).atan2(x1 * x2 + y1 * y2)
}

struct Integrals {
    length: f64,
    turn: f64,
    apart: f64,
}

/// What differs between the ellipsoid and the sphere, added up along an arc.
fn integrals(bend: f64, from: f64, arc: f64) -> Integrals {
    let mut sum = Integrals { length: 0.0, turn: 0.0, apart: 0.0 };
    let half = 0.5 * arc;
    for (place, share) in POINTS {
        for place in [-place, place] {
            let sin = (from + half * (1.0 + place)).sin();
            let bent = bend * sin * sin;
            let root = (1.0 + bent).sqrt();
            sum.length += share * root;
            sum.turn += share * (2.0 - FLATTENING) / (1.0 + (1.0 - FLATTENING) * root);
            sum.apart += share * bent / root;
        }
    }
    Integrals { length: half * sum.length, turn: half * sum.turn, apart: half * sum.apart }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn degrees(from: [f64; 2], to: [f64; 2]) -> (f64, f64) {
        let Way { distance, heading } = way(from.map(f64::to_radians), to.map(f64::to_radians));
        (distance, heading.to_degrees())
    }

    /// The published ellipsoid has the same numbers up to 0.06 mm.
    #[test]
    fn known_ways_are_found() {
        // The examples in tables 3 to 5 of the article: a short way, and nearly halfway round.
        for (from, to, distance, heading) in [
            ([-30.123_45, 0.0], [-30.123_44, 0.000_05], 4.944_208, 77.043_533_54),
            ([-30.0, 0.0], [29.9, 179.8], 19_989_832.827_610, 161.890_524_736),
            // A quarter of a meridian, and a degree of the equator.
            ([0.0, 7.0], [90.0, 50.0], 10_001_965.729_3, 0.0),
            ([0.0, 179.5], [0.0, -179.5], 111_319.490_8, 90.0),
            ([10.0, 20.0], [10.0, 20.0], 0.0, 180.0),
        ] {
            let found = degrees(from, to);
            assert!((found.0 - distance).abs() < 3e-4, "{from:?} {to:?}: {found:?}");
            assert!((found.1 - heading).abs() < 1e-5, "{from:?} {to:?}: {found:?}");
        }
    }

    /// From everywhere to everywhere: each way is as long as the way back and as its mirror
    /// images, and is not much longer or shorter than on a sphere.
    #[test]
    fn every_way_is_found() {
        let latitudes = [-90.0, -89.999_999, -45.0, -1e-9, 0.0, 1e-5, 0.3, 45.0, 60.0, 90.0];
        let turns = [0.0, 1e-9, 1e-4, 1.0, 90.0, 179.0, 179.39, 179.4, 179.5, 179.999_9, 180.0];
        for (from, to) in latitudes.iter().flat_map(|a| latitudes.map(|b| (*a, b))) {
            for turn in turns {
                let (there, heading) = degrees([from, 30.0], [to, 30.0 + turn]);
                let (back, _) = degrees([to, 30.0 + turn], [from, 30.0]);
                let (mirrored, other) = degrees([-from, 30.0], [-to, 30.0 - turn]);
                let text = format!("from {from} to {to}, {turn} further");
                assert!((there - back).abs() < 1e-5 && (there - mirrored).abs() < 1e-5, "{text}");
                // One goes east and the other west, or both along a meridian.
                let east = [heading, other].map(|angle| angle.to_radians().sin());
                assert!(east[0] > -1e-9 && east[1] < 1e-9, "{text}: {heading} and {other}");
                let middle = (from.to_radians().cos() * to.to_radians().cos()).max(0.0);
                let half = ((to - from).to_radians() / 2.0).sin().powi(2)
                    + middle * (turn.to_radians() / 2.0).sin().powi(2);
                let sphere = 2.0 * EQUATOR * half.sqrt().min(1.0).asin();
                assert!((there - sphere).abs() <= 0.007 * sphere + 1e-6, "{text}: {there}");
            }
        }
    }

    #[test]
    fn what_is_no_place_has_no_way() {
        for (from, to) in [([1.6, 0.0], [0.0, 0.0]), ([0.0, 0.0], [-1.6, 0.0])] {
            assert!(way(from, to).distance.is_nan() && way(from, to).heading.is_nan());
        }
        assert!(way([0.0, f64::INFINITY], [0.0, 1.0]).distance.is_nan());
        assert!(way([0.0, 0.0], [f64::NAN, 1.0]).heading.is_nan());
    }
}

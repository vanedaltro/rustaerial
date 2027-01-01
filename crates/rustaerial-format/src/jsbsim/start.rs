//! Where on Earth a flight begins, and with what motion, as `docs/notes/jsbsim-start.md`
//! describes it.
//!
//! Vectors have the axes of JSBSim here: those of the body point forward, right and down,
//! level ones to the north, the east and down.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use rustaerial_flight::{mach_of_calibrated, standard_atmosphere};
use rustaerial_math::{Mat3, Quat, Vec3};
use rustaerial_model::scene::Keyframe;
use rustaerial_model::{Integrator, Location, Options, Place};

use super::ground::attitude;
use super::read::{first, measure, measure_or, number, unit};
use super::units::{KNOT, Quantity};
use crate::document::{Document, Element};
use crate::report::{Message, Report};

const FOOT: f64 = 0.3048;
const DEGREE: f64 = PI / 180.0;
/// How fast the Earth turns, in rad/s. WGS 84.
const EARTH_RATE: f64 = 7.292_115e-5;
/// The molecular weight of air in JSBSim as a share of that of the U.S. Standard Atmosphere,
/// 1976, which has 28.9644 kg/kmol.
const AIR: f64 = 28.9645 / 28.9644;
/// The pressure of that atmosphere at sea level.
const SEA_LEVEL: f64 = 101_325.0;
/// Below this speed a velocity has no direction.
const STILL: f64 = 1e-6;

/// The world at the start of a flight.
pub(super) struct Start {
    pub options: Options<f64>,
    /// The start, if the user asks for one.
    pub keyframe: Option<Keyframe>,
}

/// The world of an aircraft without initial conditions: on the equator at sea level, with
/// the x axis to the north.
pub(super) fn world() -> Start {
    Start { options: options(Location::default(), 0.0), keyframe: None }
}

/// The world with its origin on the ground below a place.
fn options(location: Location, ground: f64) -> Options<f64> {
    let Location { latitude, longitude, altitude } = location;
    let gravity = normal_gravity(latitude, altitude);
    Options {
        // As JSBSim does without other orders.
        timestep: 1.0 / 120.0,
        // After a glide of a minute, the c172x is 0.4 ft and 0.06 degrees from JSBSim. With
        // Euler's method it would be 1.7 ft and 0.3 degrees: glide_with_jsbsim.py.
        integrator: Integrator::RungeKutta4,
        gravity: Vec3::new(0.0, 0.0, -gravity),
        place: Some(Place { latitude, longitude, altitude: ground, heading: 0.0, year: None }),
        ..Options::default()
    }
}

/// The acceleration of gravity with the pull outward of the turning Earth. On the ellipsoid of
/// WGS 84 it is that of the formula of Somigliana. Above, it gets weaker like that of an Earth
/// whose only other shape is its flattening. NIMA TR8350.2, *Department of Defense World
/// Geodetic System 1984*, third edition 2000, equation 4-1 and tables 3.1, 3.3 and 3.4.
fn normal_gravity(latitude: f64, altitude: f64) -> f64 {
    let square = latitude.sin().powi(2);
    let surface = 9.780_325_335_9 * (1.0 + 0.001_931_852_652_41 * square)
        / (1.0 - 0.006_694_379_990_14 * square).sqrt();
    if altitude == 0.0 {
        return surface;
    }
    let pull = |altitude| {
        const MASS: f64 = 3.986_004_418e14;
        const FLATNESS: f64 = 1.5 * 1.082_629_8e-3 * 6_378_137.0 * 6_378_137.0;
        let point = Location { latitude, longitude: 0.0, altitude }.earth_position();
        let radius = point.norm();
        let (share, flat) = ((point.z / radius).powi(2), FLATNESS / (radius * radius));
        let pull = MASS / radius.powi(3);
        let across = point.x * (pull * (1.0 + flat * (1.0 - 5.0 * share)) - EARTH_RATE.powi(2));
        across.hypot(point.z * pull * (1.0 + flat * (3.0 - 5.0 * share)))
    };
    surface * pull(altitude) / pull(0.0)
}

/// A start in axes of the ground.
struct Motion {
    location: Location,
    /// The height of the ground above sea level.
    ground: f64,
    /// Turns body axes into level ones.
    rotation: Mat3<f64>,
    /// Over ground.
    velocity: Vec3<f64>,
    /// Of the body, in its own axes.
    angular: Vec3<f64>,
    /// The velocity of the air.
    wind: Vec3<f64>,
}

/// Reads initial conditions. `name` is what the user called them.
pub(super) fn read(name: &str, document: &Document, report: &mut Report) -> Start {
    let root = document.root();
    let version = root.value("version").map_or(Ok(1.0), |text| text.trim().parse::<f64>());
    let motion = match version {
        Ok(version) if (1.0..2.0).contains(&version) => Some(version_1(root, report)),
        Ok(version) if (2.0..3.0).contains(&version) => version_2(root, report),
        _ => {
            report.error_at(root, "version", "only the versions 1 and 2 are known");
            None
        }
    };
    let Some(motion) = motion else { return world() };
    let Motion { location, ground, rotation, velocity, angular, wind } = motion;
    let mut options = options(location, ground);
    let place = options.place.unwrap_or_default();
    options.wind = place.to_world(wind);
    let velocity = place.to_world(velocity);
    let turn = Quat::from_matrix(flipped(rotation));
    let mut keyframe = Keyframe { name: name.to_owned(), ..Keyframe::default() };
    keyframe.positions = vec![0.0, 0.0, location.altitude - ground];
    keyframe.positions.extend(settled(turn.to_array()));
    keyframe.velocities = velocity.to_array().to_vec();
    keyframe.velocities.extend([angular.x, -angular.y, -angular.z]);
    // Farther than the Moon and faster than light. Comparisons also refuse what is not a number.
    let mut numbers = keyframe.positions.iter().chain(&keyframe.velocities);
    let is_possible = numbers.all(|number| number.abs() < 1e9)
        && options.wind.is_finite()
        && options.gravity.is_finite()
        && (-10_000.0..=1e6).contains(&ground);
    if !is_possible {
        let text = "these initial conditions are not possible: a number is much too large";
        report.add(Message::error(root.place().clone(), text).about(root.name()));
        return world();
    }
    Start { options, keyframe: Some(keyframe) }
}

/// Changes the last digits of an attitude until its length is exactly one. Then a converted file,
/// whose attitudes are divided by their length, begins with the same numbers.
fn settled(mut attitude: [f64; 4]) -> [f64; 4] {
    // The largest element has digits as fine as those of the length.
    let largest = (0..4).max_by(|a, b| attitude[*a].abs().total_cmp(&attitude[*b].abs()));
    let largest = largest.unwrap_or_default();
    // It takes four rounds at most. More would only mean that it is no attitude.
    for _ in 0..8 {
        let length = attitude.iter().map(|value| value * value).sum::<f64>().sqrt();
        let value = attitude[largest];
        let size = if length < 1.0 {
            value.abs().next_up()
        } else if length > 1.0 {
            value.abs().next_down()
        } else {
            break;
        };
        attitude[largest] = size.copysign(value);
    }
    attitude
}

/// The same turn between axes that point left and up instead of right and down, or back.
fn flipped(rotation: Mat3<f64>) -> Mat3<f64> {
    let flip = Mat3::diagonal(Vec3::new(1.0, -1.0, -1.0));
    flip * rotation * flip
}

/// Turns body axes into those for which roll, pitch and heading are given.
fn rotation(angles: Vec3<f64>) -> Mat3<f64> {
    flipped(attitude(angles))
}

/// A latitude as files give it.
#[derive(Clone, Copy)]
enum Latitude {
    /// That of the vertical.
    Geodetic(f64),
    /// As seen from the centre of the Earth.
    Geocentric(f64),
}

/// A height as files give it.
#[derive(Clone, Copy)]
enum Height {
    /// Along the vertical from sea level.
    Altitude(f64),
    /// From the centre of the Earth.
    Radius(f64),
    /// The same without the distance of the sea level below.
    AboveSea(f64),
}

/// How far sea level at the equator is from the centre of the Earth.
const EQUATOR: f64 = 6_378_137.0;

/// The same at a latitude that is seen from there.
fn sea_level(latitude: f64) -> f64 {
    const SHORT: f64 = EQUATOR * (1.0 - 1.0 / 298.257_223_563);
    let (sin, cos) = latitude.sin_cos();
    EQUATOR * SHORT / (EQUATOR * sin).hypot(SHORT * cos)
}

/// Latitude and distance as seen from the centre of the Earth.
fn from_center(point: Vec3<f64>) -> (f64, f64) {
    (point.z.atan2(point.x.hypot(point.y)), point.norm())
}

/// The location for a latitude and a height of any kind.
fn locate(latitude: Latitude, height: Height, longitude: f64) -> Location {
    let (Latitude::Geodetic(first) | Latitude::Geocentric(first)) = latitude;
    let mut location = Location { latitude: first, longitude, altitude: 0.0 };
    if let Height::Altitude(altitude) = height {
        location.altitude = altitude;
    }
    // The two kinds of latitude and of height differ little, and the difference changes even
    // less. So each round adds two digits.
    for _ in 0..12 {
        let (seen, radius) = from_center(location.earth_position());
        match latitude {
            Latitude::Geodetic(_) => {}
            Latitude::Geocentric(wanted) => location.latitude += wanted - seen,
        }
        match height {
            Height::Altitude(_) => {}
            Height::Radius(wanted) => location.altitude += wanted - radius,
            Height::AboveSea(wanted) => location.altitude += wanted - (radius - sea_level(seen)),
        }
    }
    location
}

/// Reads the latitude of an element. Without one it is zero.
fn latitude(parts: &[Element<'_>], report: &mut Report) -> Latitude {
    let Some(element) = first(parts, "latitude") else { return Latitude::Geocentric(0.0) };
    let mut angle = measure(element, Quantity::Angle, report).unwrap_or_default();
    if angle.abs() > FRAC_PI_2 * (1.0 + 1e-12) {
        report.error(element, "a latitude must be from -90 to 90 degrees");
        angle = 0.0;
    }
    match element.value("type").map(str::trim) {
        Some("geod" | "geodetic") => Latitude::Geodetic(angle),
        _ => Latitude::Geocentric(angle),
    }
}

/// Reads the height of an element, where these names can have it. The first counts.
fn height(
    parts: &[Element<'_>],
    names: &[&str],
    ground: f64,
    report: &mut Report,
) -> Option<Height> {
    let element = names.iter().find_map(|name| first(parts, name))?;
    let size = measure(element, Quantity::Length, report)?;
    Some(match element.name() {
        "altitudeMSL" => Height::AboveSea(size),
        "radius" if size < 1e6 => {
            report.error(element, "the distance from the centre of the Earth is too small");
            return None;
        }
        // JSBSim takes the radius before the latitude, and then keeps the height.
        "radius" => Height::AboveSea(size - EQUATOR),
        _ => Height::Altitude(ground + size),
    })
}

fn longitude(parts: &[Element<'_>], report: &mut Report) -> f64 {
    let angle = first(parts, "longitude").and_then(|e| measure(e, Quantity::Angle, report));
    angle.unwrap_or_default() % TAU
}

fn ground(parts: &[Element<'_>], report: &mut Report) -> f64 {
    let height = first(parts, "elevation").and_then(|e| measure(e, Quantity::Length, report));
    height.unwrap_or_default()
}

/// What version 1 changes step by step.
struct Flight {
    /// Roll, pitch and heading.
    angles: Vec3<f64>,
    /// Over ground.
    velocity: Vec3<f64>,
}

impl Flight {
    fn rotation(&self) -> Mat3<f64> {
        rotation(self.angles)
    }

    /// Angle of attack and sideslip.
    fn flow(&self) -> [f64; 2] {
        let Vec3 { x, y, z } = self.rotation().transpose_mul(self.velocity);
        if self.velocity.norm() < STILL {
            return [0.0; 2];
        }
        [z.atan2(x), y.atan2(x.hypot(z))]
    }

    /// Changes the speed. Without one so far, it is along the nose.
    fn set_speed(&mut self, speed: f64) {
        let now = self.velocity.norm();
        self.velocity = if now < STILL {
            self.rotation() * Vec3::new(speed, 0.0, 0.0)
        } else {
            self.velocity * (speed / now)
        };
    }

    /// Climbs so fast with the same speed, heading, roll and angle of attack.
    fn set_climb(&mut self, climb: f64) -> bool {
        let [attack, _] = self.flow();
        let (speed, level) = (self.velocity.norm(), self.velocity.x.hypot(self.velocity.y));
        if climb.abs() > speed {
            return false;
        }
        let wanted = (speed * speed - climb * climb).max(0.0).sqrt();
        let (sin, cos) = self.angles.z.sin_cos();
        let (north, east) = if level < STILL {
            (wanted * cos, wanted * sin)
        } else {
            (self.velocity.x * wanted / level, self.velocity.y * wanted / level)
        };
        let before = self.velocity;
        self.velocity = Vec3::new(north, east, -climb);
        let is_possible = self.set_attack(attack);
        if !is_possible {
            self.velocity = before;
        }
        is_possible
    }

    /// Pitches to this angle of attack. Whether that is possible.
    fn set_attack(&mut self, attack: f64) -> bool {
        // The velocity in axes along the heading, to the right and down.
        let Vec3 { x: a, y: b, z: c } =
            rotation(Vec3::new(0.0, 0.0, self.angles.z)).transpose_mul(self.velocity);
        let along = a.hypot(c);
        if along < STILL {
            // Any pitch will do.
            self.angles.y = 0.0;
            return true;
        }
        let (sin_roll, cos_roll) = self.angles.x.sin_cos();
        let (sin, cos) = attack.sin_cos();
        // first * sin(x) - sin(attack) * cos(x) = right
        let (first, right) = (cos_roll * cos, b * sin_roll * cos / along);
        let share = right / first.hypot(sin);
        if share.is_nan() || share.abs() > 1.0 {
            return false;
        }
        self.angles.y = half_turn(sin.atan2(first) + share.asin() - c.atan2(a));
        true
    }

    /// Turns to this sideslip, with the same angle of attack. Whether that is possible.
    fn set_sideslip(&mut self, sideslip: f64) -> bool {
        let [attack, _] = self.flow();
        let speed = self.velocity.norm();
        if speed < STILL {
            self.angles.z = 0.0;
            return true;
        }
        let ((sin_a, cos_a), (sin_b, cos_b)) = (attack.sin_cos(), sideslip.sin_cos());
        let flow = Vec3::new(cos_a * cos_b, sin_b, sin_a * cos_b) * speed;
        // In axes that pitch and turn, but do not roll.
        let flow = rotation(Vec3::new(self.angles.x, 0.0, 0.0)) * flow;
        let Vec3 { x: north, y: east, z: down } = self.velocity;
        let square = north * north + east * east - flow.y * flow.y;
        if square < 0.0 {
            return false;
        }
        let along = square.sqrt();
        self.angles.z = east.atan2(north) - flow.y.atan2(along);
        self.angles.y = half_turn(flow.z.atan2(flow.x) - down.atan2(along));
        true
    }
}

/// The same angle from minus to plus half a turn.
fn half_turn(angle: f64) -> f64 {
    angle - TAU * ((angle + PI) / TAU).floor()
}

/// The elements of version 1, besides those without an effect.
const VERSION_1: &[&str] = &[
    "latitude",
    "longitude",
    "altitude",
    "altitudeAGL",
    "altitudeMSL",
    "elevation",
    "phi",
    "theta",
    "psi",
    "ubody",
    "vbody",
    "wbody",
    "vnorth",
    "veast",
    "vdown",
    "vc",
    "vt",
    "mach",
    "gamma",
    "roc",
    "vground",
    "alpha",
    "beta",
    "vwind",
    "winddir",
    "hwind",
    "xwind",
];
const VERSION_2: &[&str] = &[
    "position",
    "orientation",
    "velocity",
    "attitude_rate",
    "elevation",
    "planet_rotation_rate",
    "planet_position_angle",
    "earth_position_angle",
];

/// Says which elements have no effect.
fn look_at_all(root: Element<'_>, known: &[&'static str], report: &mut Report) {
    for element in root.children() {
        let text = match element.name() {
            name if known.contains(&name) => continue,
            "documentation" | "description" => continue,
            "running" => "engines are not simulated yet; add-engine-library brings them",
            "trim" | "targetNlf" => {
                "the search for a steady state is not there yet; add-trim-and-linearization \
                 brings it"
            }
            name => {
                let suggestion = report.suggest(name, known.iter().copied());
                let text = "initial conditions of this version do not have this, so it has no \
                            effect";
                let message = Message::error(element.place().clone(), text).about(name);
                report.add(message.suggesting(suggestion).as_warning());
                continue;
            }
        };
        report.warn(element, text);
    }
}

fn version_1(root: Element<'_>, report: &mut Report) -> Motion {
    look_at_all(root, VERSION_1, report);
    let parts: Vec<_> = root.children().collect();
    let ground = ground(&parts, report);
    let longitude = longitude(&parts, report);
    let height = height(&parts, &["altitude", "altitudeAGL", "altitudeMSL"], ground, report);
    let latitude = latitude(&parts, report);
    let location = locate(latitude, height.unwrap_or(Height::AboveSea(0.0)), longitude);
    // JSBSim takes the height from the centre of the Earth for its air.
    let (seen, radius) = from_center(location.earth_position());
    let air = standard_atmosphere(radius - sea_level(seen));
    // The speeds of a file are meant with JSBSim's air, which is a little heavier than ours. So
    // its pressure falls faster, and its sound is slower.
    let heavier = AIR.sqrt();
    let sound = air.speed_of_sound / heavier;
    let pressure = SEA_LEVEL * (air.pressure / SEA_LEVEL).powf(AIR);

    let angle = |name, unit, report: &mut Report| {
        first(&parts, name).and_then(|e| measure_or(e, Quantity::Angle, unit, report))
    };
    let speed = |name, unit, report: &mut Report| {
        first(&parts, name).and_then(|e| measure_or(e, Quantity::Speed, unit, report))
    };
    let angles = ["phi", "theta", "psi"].map(|name| angle(name, 1.0, report).unwrap_or_default());
    let mut flight = Flight { angles: Vec3::from_array(angles), velocity: Vec3::ZERO };
    let body = ["ubody", "vbody", "wbody"].map(|name| speed(name, FOOT, report));
    let rotation = flight.rotation();
    flight.velocity = rotation * Vec3::from_array(body.map(Option::unwrap_or_default));
    let level = ["vnorth", "veast", "vdown"].map(|name| speed(name, FOOT, report));
    let mut velocity = flight.velocity.to_array();
    for (part, wanted) in velocity.iter_mut().zip(level) {
        *part = wanted.unwrap_or(*part);
    }
    flight.velocity = Vec3::from_array(velocity);

    if let Some(speed) = speed("vc", KNOT, report) {
        flight.set_speed(mach_of_calibrated(speed * heavier, pressure) * sound);
    }
    if let Some(speed) = speed("vt", KNOT, report) {
        flight.set_speed(speed);
    }
    if let Some(mach) = first(&parts, "mach").and_then(|e| number(e, report)) {
        flight.set_speed(mach * sound);
    }
    if let Some(path) = angle("gamma", DEGREE, report) {
        let climb = flight.velocity.norm() * path.sin();
        possible(flight.set_climb(climb), "gamma", &parts, report);
    }
    if let Some(climb) = speed("roc", FOOT, report) {
        possible(flight.set_climb(climb), "roc", &parts, report);
    }
    if let Some(speed) = speed("vground", KNOT, report) {
        let (sin, cos) = flight.angles.z.sin_cos();
        flight.velocity = Vec3::new(speed * cos, speed * sin, 0.0);
    }
    if let Some(attack) = angle("alpha", DEGREE, report) {
        possible(flight.set_attack(attack), "alpha", &parts, report);
    }
    if let Some(sideslip) = angle("beta", DEGREE, report) {
        possible(flight.set_sideslip(sideslip), "beta", &parts, report);
    }

    let mut wind = Vec3::ZERO;
    if let Some(speed) = speed("vwind", KNOT, report) {
        wind = Vec3::new(speed, 0.0, 0.0);
    }
    if let Some(direction) = angle("winddir", DEGREE, report) {
        let (sin, cos) = direction.sin_cos();
        wind = Vec3::new(cos, sin, 0.0) * wind.norm();
    }
    let (sin, cos) = flight.angles.z.sin_cos();
    let (ahead, right) = (Vec3::new(cos, sin, 0.0), Vec3::new(-sin, cos, 0.0));
    if let Some(speed) = speed("hwind", KNOT, report) {
        wind = right * wind.dot(right) - ahead * speed;
    }
    if let Some(speed) = speed("xwind", KNOT, report) {
        wind = ahead * wind.dot(ahead) + right * speed;
    }
    let (rotation, velocity) = (flight.rotation(), flight.velocity);
    Motion { location, ground, rotation, velocity, angular: Vec3::ZERO, wind }
}

/// Reports an element that asks for something that no attitude gives.
fn possible(is_possible: bool, name: &str, parts: &[Element<'_>], report: &mut Report) {
    if let (false, Some(element)) = (is_possible, first(parts, name)) {
        let text = "this is not possible with what the other elements say, so it has no effect";
        report.warn(element, text);
    }
}

/// The three numbers of an element in SI units. What is missing is zero.
fn triplet(element: Element<'_>, quantity: Quantity, report: &mut Report) -> Vec3<f64> {
    let size = unit(element, quantity, report);
    let mut numbers = Vec3::ZERO;
    for child in element.children() {
        let part = match child.name() {
            "x" | "roll" => &mut numbers.x,
            "y" | "pitch" => &mut numbers.y,
            "z" | "yaw" => &mut numbers.z,
            _ => {
                report.warn(child, "this is not one of its three numbers, so it has no effect");
                continue;
            }
        };
        *part = number(child, report).unwrap_or_default() * size;
    }
    numbers
}

/// The name of the axes of an element, in small letters.
fn frame(element: Element<'_>) -> String {
    element.value("frame").unwrap_or_default().trim().to_ascii_lowercase()
}

fn wrong_frame(element: Element<'_>, allowed: &str, report: &mut Report) {
    report.error_at(element, "frame", format!("its frame must be {allowed}"));
}

fn version_2(root: Element<'_>, report: &mut Report) -> Option<Motion> {
    look_at_all(root, VERSION_2, report);
    let parts: Vec<_> = root.children().collect();
    let part = |name| first(&parts, name);
    // The name without a planet is that of older files.
    let turned = part("planet_position_angle").or_else(|| part("earth_position_angle"));
    let turned = turned.and_then(|e| measure(e, Quantity::Angle, report)).unwrap_or_default();
    // Turns axes that stand still into those that turn with the Earth.
    let to_earth = {
        let (sin, cos) = turned.sin_cos();
        Mat3::from_rows(
            Vec3::new(cos, sin, 0.0),
            Vec3::new(-sin, cos, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        )
    };
    let rate = part("planet_rotation_rate").and_then(|element| {
        let text = "the turning of the Earth is only used to understand the other numbers, and not \
                    simulated yet; add-planet-model brings it";
        report.warn(element, text);
        // JSBSim names the unit of an angle here. One with a time has the same size.
        if Quantity::AngularSpeed.size_of(element.value("unit").unwrap_or_default()).is_some() {
            measure(element, Quantity::AngularSpeed, report)
        } else {
            measure(element, Quantity::Angle, report)
        }
    });
    let earth = Vec3::new(0.0, 0.0, rate.unwrap_or(EARTH_RATE));
    let ground = ground(&parts, report);

    let Some(position) = part("position") else {
        report.error(root, "the <position> is missing");
        return None;
    };
    let location = position_2(position, to_earth, ground, report)?;
    let point = location.earth_position();
    // Turns level axes into those of the Earth.
    let (sin, cos) = location.latitude.sin_cos();
    let (sin_east, cos_east) = location.longitude.sin_cos();
    let from_level = Mat3::from_rows(
        Vec3::new(-sin * cos_east, -sin_east, -cos * cos_east),
        Vec3::new(-sin * sin_east, cos_east, -cos * sin_east),
        Vec3::new(cos, 0.0, -sin),
    );
    let to_level = from_level.transpose();

    let mut rotation = Mat3::IDENTITY;
    if let Some(element) = part("orientation") {
        let own = self::rotation(triplet(element, Quantity::Angle, report));
        rotation = match &*frame(element) {
            "eci" => to_level * to_earth * own,
            "ecef" => to_level * own,
            "local" => own,
            _ => {
                wrong_frame(element, "ECI, ECEF or LOCAL", report);
                own
            }
        };
    }
    let mut velocity = Vec3::ZERO;
    if let Some(element) = part("velocity") {
        let own = triplet(element, Quantity::Speed, report);
        velocity = match &*frame(element) {
            "eci" => to_level * (to_earth * own - earth.cross(point)),
            "ecef" => to_level * own,
            "local" => own,
            "body" => rotation * own,
            _ => {
                wrong_frame(element, "ECI, ECEF, LOCAL or BODY", report);
                own
            }
        };
    }
    let mut angular = Vec3::ZERO;
    if let Some(element) = part("attitude_rate") {
        let own = triplet(element, Quantity::AngularSpeed, report);
        angular = match &*frame(element) {
            "eci" => rotation.transpose_mul(to_level * (to_earth * own - earth)),
            "ecef" => rotation.transpose_mul(to_level * own),
            "local" => {
                // How level axes turn along the path, for a round Earth.
                let (seen, radius) = from_center(point);
                let Vec3 { x: north, y: east, .. } = velocity * (1.0 / radius);
                let level = Vec3::new(east, -north, -east * seen.tan());
                rotation.transpose_mul(own + level)
            }
            "body" => own,
            "" => {
                let text = "without a frame this has no effect; use ECI, ECEF, LOCAL or BODY";
                report.warn(element, text);
                Vec3::ZERO
            }
            _ => {
                wrong_frame(element, "ECI, ECEF, LOCAL or BODY", report);
                own
            }
        };
    }
    Some(Motion { location, ground, rotation, velocity, angular, wind: Vec3::ZERO })
}

/// The `position` of version 2.
fn position_2(
    element: Element<'_>,
    to_earth: Mat3<f64>,
    ground: f64,
    report: &mut Report,
) -> Option<Location> {
    let parts: Vec<_> = element.children().collect();
    let frame = frame(element);
    if !["eci", "ecef"].contains(&&*frame) {
        wrong_frame(element, "ECI or ECEF", report);
        return None;
    }
    let has_point = ["x", "y", "z"].iter().any(|name| first(&parts, name).is_some());
    if frame == "ecef" && !has_point {
        let names = ["radius", "altitudeAGL", "altitudeMSL"];
        if names.iter().all(|name| first(&parts, name).is_none()) {
            report.error(element, "it needs an 'altitudeAGL', an 'altitudeMSL' or a 'radius'");
            return None;
        }
        let height = height(&parts, &names, ground, report)?;
        return Some(locate(latitude(&parts, report), height, longitude(&parts, report)));
    }
    let point = triplet(element, Quantity::Length, report);
    let point = if frame == "eci" { to_earth * point } else { point };
    let (latitude, radius) = from_center(point);
    if radius.is_nan() || radius < 1e6 {
        report.error(element, "this is too near to the centre of the Earth");
        return None;
    }
    let longitude = point.y.atan2(point.x);
    Some(locate(Latitude::Geocentric(latitude), Height::Radius(radius), longitude))
}

//! What an aircraft knows about its motion and its surroundings at one moment.

use std::cell::OnceCell;

use rustaerial_math::{Mat3, Real, SpatialMotion, Vec3};
use rustaerial_model::aircraft::{Aircraft, AircraftWork, Part, Properties, Signal, Source, View};
use rustaerial_model::{Location, StageInput};

use super::{aerodynamics, airspeed, motion};
use crate::Air;
use crate::air::{self, Flow};

/// The stream of the random numbers in functions, see [`State::random`]. The environments of
/// `rustaerial-env` have the one after it, and sensors the last.
///
/// [`State::random`]: rustaerial_model::State::random
const AIRCRAFT_STREAM: u8 = 253;

/// Where the world of a model is, in the number type of the model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Surface<T> {
    /// The height of the ground, which is flat at the height zero of the world.
    altitude: T,
    /// Turns world axes into north, east and down.
    to_local: Mat3<T>,
}

impl<T: Real> Surface<T> {
    pub fn new(place: Option<rustaerial_model::Place>) -> Self {
        let place = place.unwrap_or_default();
        let axes = Mat3::<f64>::IDENTITY;
        let columns = [axes.x, axes.y, axes.z].map(|axis| place.from_world(axis).cast());
        let [x, y, z] = columns;
        Self {
            altitude: T::from_f64(place.altitude),
            to_local: Mat3::from_rows(x, y, z).transpose(),
        }
    }
}

/// Where the forces of the air act, in the body.
#[inline]
fn reference_point<T: Real>(aircraft: &Aircraft<T>, input: &StageInput<'_, T>) -> Vec3<T> {
    let point = &input.state.properties[aircraft.stored + Properties::REFERENCE_POINT..][..3];
    aircraft.geometry.to_body(Vec3::new(point[0], point[1], point[2]))
}

/// An aircraft at one moment. Its values are computed when they are asked for.
///
/// Vectors have the axes of the body, x forward, y left and z up.
pub(super) struct Look<'a, T> {
    pub aircraft: &'a Aircraft<T>,
    pub input: StageInput<'a, T>,
    surface: Surface<T>,
    /// Turns body axes into world axes.
    pub rotation: Mat3<T>,
    /// The centre of mass in the body.
    pub center: Vec3<T>,
    /// The velocity of the centre of mass over ground.
    pub velocity: Vec3<T>,
    /// Its velocity through the air.
    pub air_velocity: Vec3<T>,
    pub angular: Vec3<T>,
    /// The same relative to the air. Turbulence can turn it, and wind that differs along the wing.
    air_angular: Vec3<T>,
    air: OnceCell<Air<T>>,
}

impl<'a, T: Real> Look<'a, T> {
    pub fn new(aircraft: &'a Aircraft<T>, input: StageInput<'a, T>, surface: Surface<T>) -> Self {
        let motion = &input.bodies[aircraft.body];
        let center = input.state.masses[aircraft.body].center;
        let flow = Flow::new(&input);
        let wind = flow.velocity(aircraft.body, center);
        let span = aircraft.geometry.span;
        let wing = || reference_point(aircraft, &input);
        let turning = flow.turning_along(aircraft.body, wing, span);
        Self {
            aircraft,
            input,
            surface,
            rotation: motion.pose.rotation,
            center,
            velocity: motion.velocity.at_point(center),
            air_velocity: motion.air_velocity(center, wind),
            angular: motion.velocity.angular,
            air_angular: motion.velocity.angular - turning,
            air: OnceCell::new(),
        }
    }

    /// The numbers of all aircraft that the copy keeps.
    pub fn numbers(&self) -> &'a [T] {
        &self.input.state.properties
    }

    /// A number that the copy keeps for this aircraft.
    pub fn stored(&self, place: usize) -> T {
        self.numbers()[self.aircraft.stored + place]
    }

    fn wing_area(&self) -> T {
        self.stored(Properties::WING_AREA)
    }

    /// Where the forces of the air act, in the body.
    pub fn reference_point(&self) -> Vec3<T> {
        reference_point(self.aircraft, &self.input)
    }

    fn position(&self) -> Vec3<T> {
        self.input.bodies[self.aircraft.body].pose.point_to_parent(self.center)
    }

    fn altitude(&self) -> T {
        self.surface.altitude + self.position().z
    }

    pub fn air(&self) -> &Air<T> {
        self.air.get_or_init(|| air::atmosphere::air(&self.input, self.position()))
    }

    fn location(&self) -> Location {
        let place = self.input.model.options().place.unwrap_or_default();
        place.location(self.position().cast())
    }

    /// A vector of the world in the axes north, east and down.
    fn local(&self, vector: Vec3<T>) -> Vec3<T> {
        self.surface.to_local * vector
    }

    /// A vector with the axes north, east and down in those of the body.
    pub fn in_body(&self, vector: Vec3<T>) -> Vec3<T> {
        self.rotation.transpose_mul(self.surface.to_local.transpose_mul(vector))
    }

    fn air_speed(&self) -> T {
        self.air_velocity.norm()
    }

    fn dynamic_pressure(&self, velocity: Vec3<T>) -> T {
        self.air().density * T::HALF * velocity.dot(velocity)
    }

    /// Sine and cosine of the angle of attack and of the sideslip.
    ///
    /// Without a flow both angles are zero. The limits are those of JSBSim, 0.001 ft/s.
    pub fn flow(&self) -> [(T, T); 2] {
        let still = (T::ZERO, T::ONE);
        let limit = T::from_f64(0.001 * 0.3048);
        let Vec3 { x, y, z } = self.air_velocity;
        let (speed, plane) = (self.air_speed(), (x * x + z * z).sqrt());
        if speed <= limit {
            return [still, still];
        }
        let attack = if plane >= limit { (-z / plane, x / plane) } else { still };
        [attack, (-y / speed, plane / speed)]
    }

    /// Turns the axes along the path through the air into body axes.
    pub fn wind_axes(&self) -> Mat3<T> {
        let [(sin_a, cos_a), (sin_b, cos_b)] = self.flow();
        let zero = T::ZERO;
        // First the turn by the sideslip about the up axis, then by the angle of attack.
        let sideslip = Mat3::from_rows(
            Vec3::new(cos_b, sin_b, zero),
            Vec3::new(-sin_b, cos_b, zero),
            Vec3::new(zero, zero, T::ONE),
        );
        Self::turned_by((sin_a, cos_a)) * sideslip
    }

    /// Turns the axes that differ from those of the body by the angle of attack into body
    /// axes.
    pub fn stability_axes(&self) -> Mat3<T> {
        Self::turned_by(self.flow()[0])
    }

    fn turned_by((sin, cos): (T, T)) -> Mat3<T> {
        Mat3::from_rows(
            Vec3::new(cos, T::ZERO, sin),
            Vec3::new(T::ZERO, T::ONE, T::ZERO),
            Vec3::new(-sin, T::ZERO, cos),
        )
    }

    /// How fast the angle of attack and the sideslip change, with these rates of the
    /// velocity, which are normally those of one step before.
    fn flow_rates(&self, [forward, left, up]: [T; 3]) -> [T; 2] {
        let limit = T::from_f64(0.001 * 0.3048);
        let (u, v, w) = (self.air_velocity.x, -self.air_velocity.y, -self.air_velocity.z);
        let (du, dv, dw) = (forward, -left, -up);
        let square = u * u + w * w;
        let plane = square.sqrt();
        let speed = self.air_speed();
        if speed <= limit || plane < limit {
            return [T::ZERO; 2];
        }
        let attack = (u * dw - w * du) / square;
        let sideslip = (square * dv - v * (u * du + w * dw)) / (plane * speed * speed);
        [attack, sideslip]
    }

    /// The angles of the body: roll, pitch and heading.
    fn attitude(&self) -> [T; 3] {
        let nose = self.local(self.rotation * Vec3::new(T::ONE, T::ZERO, T::ZERO));
        // The height of the left and the upward axis.
        let (left, up) = (self.rotation.z.y, self.rotation.z.z);
        let level = (left * left + up * up).sqrt();
        [left.atan2(up), (-nose.z).atan2(level), full_turn(nose.y.atan2(nose.x))]
    }

    /// How fast these angles change. Those of roll and heading have no limit when the nose
    /// points straight up or down.
    fn attitude_rates(&self) -> [T; 3] {
        let (left, up) = (self.rotation.z.y, self.rotation.z.z);
        let (sin, square) = (self.rotation.z.x, left * left + up * up);
        let level = square.sqrt();
        let (p, q, r) = (self.angular.x, -self.angular.y, -self.angular.z);
        if level == T::ZERO {
            return [T::ZERO; 3];
        }
        let heading = (q * left + r * up) / square;
        [p + heading * sin, (q * up - r * left) / level, heading]
    }

    fn weight(&self) -> Vec3<T> {
        let mass = self.input.state.masses[self.aircraft.body].mass;
        self.gravity() * mass
    }

    /// Gravity in body axes.
    pub fn gravity(&self) -> Vec3<T> {
        self.rotation.transpose_mul(self.input.model.options().gravity)
    }

    /// The acceleration of the centre of mass and the angular acceleration.
    fn accelerations(&self, accelerations: &[T]) -> SpatialMotion<T> {
        if !self.aircraft.is_free {
            let rates = motion::rates(&self.input, self.aircraft.body, accelerations);
            let linear = rates.at_point(self.center) + self.angular.cross(self.velocity);
            return SpatialMotion::new(rates.angular, linear);
        }
        let at = |first: usize| {
            let first = self.aircraft.velocity + first;
            let number = |i: usize| accelerations.get(first + i).copied().unwrap_or_default();
            Vec3::new(number(0), number(1), number(2))
        };
        let (origin, angular) = (self.rotation.transpose_mul(at(0)), at(3));
        SpatialMotion::new(angular, origin + self.turning(angular, self.center))
    }

    /// How much more a point accelerates than the origin, because the body turns.
    fn turning(&self, acceleration: Vec3<T>, arm: Vec3<T>) -> Vec3<T> {
        acceleration.cross(arm) + self.angular.cross(self.angular.cross(arm))
    }

    /// How fast the three velocities in body axes change.
    pub fn velocity_rates(&self, accelerations: &[T]) -> Vec3<T> {
        self.accelerations(accelerations).linear - self.angular.cross(self.velocity)
    }

    /// The rates of the velocity that the last step left.
    fn remembered_rates(&self) -> [T; 3] {
        let first = self.aircraft.numbers.start + 1;
        [0, 1, 2].map(|axis| self.numbers()[first + axis])
    }

    /// Before the first step there is nothing to remember, so the rates of this moment
    /// count. In a step, that is why the first one is computed twice.
    pub fn has_no_past(&self) -> bool {
        self.numbers()[self.aircraft.numbers.start] == T::ZERO
    }

    /// A value in SI units. One of the results is what `results` have, or else zero.
    pub fn read(&self, source: Source, results: Option<Results<'_, T>>) -> T {
        match (source, results) {
            (Source::Constant(value), _) => T::from_f64(value),
            (Source::Stored(place), _) => self.stored(place),
            (Source::Signal(signal @ (Signal::AlphaRate | Signal::BetaRate)), Some(results))
                if self.has_no_past() && !results.accelerations.is_empty() =>
            {
                let rates = self.flow_rates(self.velocity_rates(results.accelerations).to_array());
                rates[usize::from(signal == Signal::BetaRate)]
            }
            (Source::Signal(Signal::LiftCoefficientSquared), Some(results)) => {
                aerodynamics::signal(self, Signal::LiftCoefficientSquared, Some(results.work))
            }
            (Source::Signal(signal), _) if signal.part() == Part::Motion => self.signal(signal),
            (Source::Random { number, is_normal }, _) => {
                let mut random = self.input.state.random(AIRCRAFT_STREAM).at_block(number);
                if is_normal { random.normals()[0] } else { random.uniform() }
            }
            (Source::Air(value), _) => air::value(&self.input, self.aircraft.body, value),
            // `control` has it.
            (_, None) | (Source::Magnetic(_), _) => T::ZERO,
            (Source::Signal(signal), Some(results)) => self.result(signal, results),
            (Source::Register(register), Some(results)) => results.work.registers[register.index()],
            (Source::Engine(engine, value), Some(results)) => {
                results.work.engines.get(engine).map_or(T::ZERO, |engine| engine.get(value))
            }
            (Source::Ground(contact, value), Some(results)) => {
                results.work.contacts.get(contact).map_or(T::ZERO, |contact| contact.get(value))
            }
        }
    }

    /// What follows from the motion.
    #[expect(clippy::too_many_lines, reason = "it is a list")]
    pub fn signal(&self, signal: Signal) -> T {
        use Signal as S;
        let geometry = &self.aircraft.geometry;
        let (velocity, air) = (self.velocity, self.air_velocity);
        let local = || self.local(self.rotation * velocity);
        let wind = || self.local(self.input.state.wind(self.input.model));
        let local_wind = || self.local(self.rotation * (velocity - air));
        let level = |v: Vec3<T>| (v.x * v.x + v.y * v.y).sqrt();
        let position = || self.local(self.position());
        let over = |value: T, whole: T| if whole > T::ZERO { value / whole } else { T::ZERO };
        let per_speed = |length: T| over(length, T::TWO * self.air_speed());
        let mass = || &self.input.state.masses[self.aircraft.body];
        // The inertia of the principal axes, turned into those of the body.
        let inertia = || mass().tensor();
        let center = || geometry.to_drawing(self.center);
        match signal {
            S::Altitude => self.altitude(),
            S::Height => self.position().z,
            S::TerrainElevation => self.surface.altitude,
            S::Latitude => T::from_f64(self.location().latitude),
            S::GeocentricLatitude => {
                let point = self.location().earth_position();
                let level = (point.x * point.x + point.y * point.y).sqrt();
                T::from_f64(point.z.atan2(level))
            }
            S::Longitude => T::from_f64(self.location().longitude),
            S::North => position().x,
            S::East => position().y,
            S::Distance => level(position()),
            S::Roll => self.attitude()[0],
            S::Pitch => self.attitude()[1],
            S::Heading => self.attitude()[2],
            S::RollAngleRate => self.attitude_rates()[0],
            S::PitchAngleRate => self.attitude_rates()[1],
            S::HeadingRate => self.attitude_rates()[2],
            S::FlightPathAngle => {
                let v = local();
                (-v.z).atan2(level(v))
            }
            S::GroundTrack => {
                let v = local();
                full_turn(v.y.atan2(v.x))
            }
            S::VelocityX => velocity.x,
            S::VelocityY => velocity.y,
            S::VelocityZ => velocity.z,
            S::AirVelocityX => air.x,
            S::AirVelocityY => air.y,
            S::AirVelocityZ => air.z,
            S::AngularVelocityX => self.angular.x,
            S::AngularVelocityY => self.angular.y,
            S::AngularVelocityZ => self.angular.z,
            S::AirAngularVelocityX => self.air_angular.x,
            S::AirAngularVelocityY => self.air_angular.y,
            S::AirAngularVelocityZ => self.air_angular.z,
            S::VelocityNorth => local().x,
            S::VelocityEast => local().y,
            S::ClimbRate => -local().z,
            S::GroundSpeed => level(local()),
            S::Speed => velocity.norm(),
            S::TrueAirspeed => self.air_speed(),
            S::EquivalentAirspeed => airspeed::equivalent(self.dynamic_pressure(air)),
            S::CalibratedAirspeed => airspeed::calibrated(
                self.air_speed() / self.air().speed_of_sound,
                self.air().pressure,
            ),
            S::Alpha => {
                let (sin, cos) = self.flow()[0];
                sin.atan2(cos)
            }
            S::WingAlpha => self.signal(S::Alpha) + geometry.incidence,
            S::AlphaRate => self.flow_rates(self.remembered_rates())[0],
            S::Beta => {
                let (sin, cos) = self.flow()[1];
                sin.atan2(cos)
            }
            S::BetaRate => self.flow_rates(self.remembered_rates())[1],
            S::Mach => self.air_speed() / self.air().speed_of_sound,
            S::MachForward => air.x / self.air().speed_of_sound,
            S::Reynolds => {
                self.air_speed() * geometry.chord * self.air().density / self.air().viscosity
            }
            S::DynamicPressure => self.dynamic_pressure(air),
            S::DynamicPressureUw => self.dynamic_pressure(Vec3::new(air.x, T::ZERO, air.z)),
            S::DynamicPressureUv => self.dynamic_pressure(Vec3::new(air.x, air.y, T::ZERO)),
            S::DynamicForce => self.dynamic_pressure(air) * self.wing_area(),
            S::SpanTime => per_speed(geometry.span),
            S::ChordTime => per_speed(geometry.chord),
            S::HeightInSpans => over(self.position().z, geometry.span),
            S::ReferenceHeightInSpans => {
                let point = self.rotation * (self.reference_point() - self.center);
                over(self.position().z + point.z, geometry.span)
            }
            S::Time => self.input.state.time,
            S::Temperature => self.air().temperature,
            S::Pressure => self.air().pressure,
            S::Density => self.air().density,
            S::SoundSpeed => self.air().speed_of_sound,
            S::WindNorth => wind().x,
            S::WindEast => wind().y,
            S::WindUp => -wind().z,
            S::WindSpeed => wind().norm(),
            S::WindDirection => {
                let wind = wind();
                full_turn(wind.y.atan2(wind.x))
            }
            S::LocalWindNorth => local_wind().x,
            S::LocalWindEast => local_wind().y,
            S::LocalWindUp => -local_wind().z,
            S::Mass => mass().mass,
            S::Weight => self.weight().norm(),
            S::Gravity => self.input.model.options().gravity.norm(),
            S::WeightX => self.weight().x,
            S::WeightY => self.weight().y,
            S::WeightZ => self.weight().z,
            S::InertiaXx => inertia().xx,
            S::InertiaYy => inertia().yy,
            S::InertiaZz => inertia().zz,
            S::InertiaXy => inertia().xy,
            S::InertiaXz => inertia().xz,
            S::InertiaYz => inertia().yz,
            S::CenterX => center().x,
            S::CenterY => center().y,
            S::CenterZ => center().z,
            S::LiftCoefficientSquared | S::StallHysteresis | S::StallWarning => {
                aerodynamics::signal(self, signal, None)
            }
            // The others are results.
            _ => T::ZERO,
        }
    }

    /// The force of the air up from the path through it.
    pub fn lift(&self, work: &AircraftWork<T>) -> T {
        self.wind_axes().transpose_mul(work.aerodynamics.linear).z
    }

    /// What follows from the forces.
    fn result(&self, signal: Signal, Results { work, accelerations }: Results<'_, T>) -> T {
        use Signal as S;
        // Torques count about the centre of mass.
        let about_center = |force: &rustaerial_math::SpatialForce<T>| {
            force.angular - self.center.cross(force.linear)
        };
        let over = |value: T, whole: T| if whole == T::ZERO { T::ZERO } else { value / whole };
        let (aero, ground, external) = (&work.aerodynamics, &work.ground, &work.external);
        let engines = &work.propulsion;
        let wind = || self.wind_axes().transpose_mul(aero.linear);
        let wind_torque = || self.wind_axes().transpose_mul(about_center(aero));
        let stability = || self.stability_axes().transpose_mul(aero.linear);
        let stability_torque = || self.stability_axes().transpose_mul(about_center(aero));
        let total = || aero.linear + ground.linear + external.linear + engines.linear;
        let total_torque = || {
            let outside = about_center(aero) + about_center(ground) + about_center(external);
            outside + about_center(engines)
        };
        let motion = || self.accelerations(accelerations);
        let rates = || self.velocity_rates(accelerations);
        let felt = || motion().linear - self.gravity();
        let pilot = || {
            let eye = self.aircraft.geometry.to_body(self.aircraft.geometry.eye_point);
            felt() + self.turning(motion().angular, eye - self.center)
        };
        match signal {
            S::EngineForceX => engines.linear.x,
            S::EngineForceY => engines.linear.y,
            S::EngineForceZ => engines.linear.z,
            S::EngineTorqueX => about_center(engines).x,
            S::EngineTorqueY => about_center(engines).y,
            S::EngineTorqueZ => about_center(engines).z,
            S::AeroForceX => aero.linear.x,
            S::AeroForceY => aero.linear.y,
            S::AeroForceZ => aero.linear.z,
            S::AeroTorqueX => about_center(aero).x,
            S::AeroTorqueY => about_center(aero).y,
            S::AeroTorqueZ => about_center(aero).z,
            S::Drag => -wind().x,
            S::SideForce => -wind().y,
            S::Lift => wind().z,
            S::LiftToDrag => over(wind().z, -wind().x).abs(),
            // The weight is that on a scale, and not what gravity here pulls with.
            S::LiftPerWeight => {
                let mass = self.input.state.masses[self.aircraft.body].mass;
                over(wind().z, mass * T::from_f64(9.806_65))
            }
            S::StabilityForceX => stability().x,
            S::StabilityForceZ => stability().z,
            S::StabilityTorqueX => stability_torque().x,
            S::StabilityTorqueZ => stability_torque().z,
            S::WindTorqueX => wind_torque().x,
            S::WindTorqueY => wind_torque().y,
            S::WindTorqueZ => wind_torque().z,
            S::GroundForceX => ground.linear.x,
            S::GroundForceY => ground.linear.y,
            S::GroundForceZ => ground.linear.z,
            S::GroundTorqueX => about_center(ground).x,
            S::GroundTorqueY => about_center(ground).y,
            S::GroundTorqueZ => about_center(ground).z,
            S::ExternalForceX => external.linear.x,
            S::ExternalForceY => external.linear.y,
            S::ExternalForceZ => external.linear.z,
            S::ExternalTorqueX => about_center(external).x,
            S::ExternalTorqueY => about_center(external).y,
            S::ExternalTorqueZ => about_center(external).z,
            S::TotalForceX => total().x,
            S::TotalForceY => total().y,
            S::TotalForceZ => total().z,
            S::TotalTorqueX => total_torque().x,
            S::TotalTorqueY => total_torque().y,
            S::TotalTorqueZ => total_torque().z,
            S::VelocityRateX => rates().x,
            S::VelocityRateY => rates().y,
            S::VelocityRateZ => rates().z,
            S::AccelerationX => motion().linear.x,
            S::AccelerationY => motion().linear.y,
            S::AccelerationZ => motion().linear.z,
            S::AngularAccelerationX => motion().angular.x,
            S::AngularAccelerationY => motion().angular.y,
            S::AngularAccelerationZ => motion().angular.z,
            S::SpecificForceX => felt().x,
            S::SpecificForceY => felt().y,
            S::SpecificForceZ => felt().z,
            S::PilotForceX => pilot().x,
            S::PilotForceY => pilot().y,
            S::PilotForceZ => pilot().z,
            S::WeightOnWheels => super::ground::result(self, signal, work),
            // The others follow from the motion.
            _ => T::ZERO,
        }
    }
}

/// What the calculation of the forces left.
#[derive(Clone, Copy)]
pub(super) struct Results<'a, T> {
    pub work: &'a AircraftWork<T>,
    /// One for each velocity of the model. Empty while they are not known.
    pub accelerations: &'a [T],
}

/// An angle from 0 to a full turn.
fn full_turn<T: Real>(angle: T) -> T {
    angle.select_less(T::ZERO, angle + T::TWO * T::PI, angle)
}

/// The value under one of its names.
pub(super) fn viewed<T: Real>(
    look: &Look<'_, T>,
    view: &View,
    results: Option<Results<'_, T>>,
) -> T {
    view.of(look.read(view.source, results))
}

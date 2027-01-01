//! What is true at one moment.
//!
//! The meaning of each value is that of `engine_sensor.c` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md, for the sensors that it has.

use rustaerial_math::{Frame, Quat, Real, SpatialMotion, Vec3};
use rustaerial_model::{
    BodyMotion, JointKind, Model, Mount, RayFields, Sensor, SensorKind, SensorTarget, State, Target,
};

use super::ray::{self, Hit, Ray};
use super::{distance, load, subtree, touch};
use crate::Workspace;
use crate::forward::is_free_body;
use crate::kinematics::{attitude, vector};

/// Writes the true values of one sensor into its place in the workspace, which must hold
/// what the kind of the sensor needs.
#[allow(clippy::too_many_lines, reason = "it is a list of all kinds")]
pub(super) fn measure<T: Real>(
    model: &Model<T>,
    state: &State<T>,
    workspace: &mut Workspace<T>,
    sensor: &Sensor<T>,
) {
    let Workspace { bodies, tendons, contacts, constraints, actuation, sensors, .. } = workspace;
    let super::Sensors { values, bodies: felt, efforts, loads, tensions, distances, .. } = sensors;
    let values = &mut values[sensor.values.clone()];
    let bodies = &bodies[..];
    match (sensor.kind, &sensor.target) {
        (SensorKind::Clock, _) => values[0] = state.time,
        (SensorKind::PotentialEnergy, _) => {
            values[0] = subtree::potential(model, state, bodies, tendons);
        }
        (SensorKind::KineticEnergy, _) => {
            values[0] = subtree::kinetic(model, state, bodies, tendons);
        }
        (kind, SensorTarget::Site { site, reference }) => {
            let place = Place::new(bodies, site);
            let seen = Seen { model, state, bodies, felt, place, site, reference };
            match kind {
                SensorKind::RangeFinder => {
                    values[0] = seen.ray().map_or(-T::ONE, |hit| hit.distance);
                }
                SensorKind::RangeFinderData(fields) => seen.ray_data(fields, values),
                SensorKind::OpticalFlow => seen.flow(values),
                SensorKind::Airspeed => values[0] = seen.airspeed(),
                // Only a stage knows the air.
                SensorKind::Barometer => values[0] = T::ZERO,
                SensorKind::FrameAttitude => values.copy_from_slice(&seen.attitude().to_array()),
                SensorKind::Force | SensorKind::Torque => {
                    let pushes = load::Pushes {
                        contacts: &contacts.found,
                        constraints,
                        loads: loads.as_ref(),
                        tendons,
                        tensions,
                    };
                    let load = load::from_parent(model, state, bodies, felt, &pushes, site);
                    let is_force = kind == SensorKind::Force;
                    write(if is_force { load.linear } else { load.angular }, values);
                }
                _ => write(seen.vector(kind), values),
            }
        }
        (kind, &SensorTarget::Body(body)) => {
            let body = subtree::Subtree::new(model, state, bodies, body);
            write(
                match kind {
                    SensorKind::SubtreeCenter => body.center,
                    SensorKind::SubtreeVelocity => body.velocity,
                    _ => body.angular_momentum(state, bodies),
                },
                values,
            );
        }
        (kind, &SensorTarget::Joint(number)) => {
            let joint = &model.joints()[number];
            let limit = || constraints.limit(model, state, number);
            values[0] = match kind {
                SensorKind::JointPosition => state.positions[joint.position],
                SensorKind::JointVelocity => state.velocities[joint.velocity],
                // Without an actuator there is no memory for them.
                SensorKind::JointActuatorForce => {
                    efforts.get(joint.velocity).copied().unwrap_or(T::ZERO)
                }
                SensorKind::JointLimitPosition => limit().map_or(T::ZERO, |end| end.position),
                SensorKind::JointLimitVelocity => limit().map_or(T::ZERO, |end| end.velocity),
                SensorKind::JointLimitForce => limit().map_or(T::ZERO, |end| end.force),
                SensorKind::BallAttitude => {
                    let attitude = attitude(&state.positions, joint.position);
                    values.copy_from_slice(&attitude.to_array());
                    return;
                }
                _ => {
                    write(vector(&state.velocities, joint.velocity), values);
                    return;
                }
            };
        }
        (kind, &SensorTarget::Actuator(number)) => {
            let drive = &actuation.drives[number];
            values[0] = match kind {
                SensorKind::ActuatorLength => drive.length,
                SensorKind::ActuatorVelocity => drive.velocity,
                _ => drive.force,
            };
        }
        (kind, &SensorTarget::Tendon(number)) => {
            let limit = || constraints.tendon_limit(model, tendons, number);
            values[0] = match kind {
                SensorKind::TendonLength => tendons.motions[number].length,
                SensorKind::TendonVelocity => tendons.motions[number].velocity,
                SensorKind::TendonLimitPosition => limit().map_or(T::ZERO, |end| end.position),
                SensorKind::TendonLimitVelocity => limit().map_or(T::ZERO, |end| end.velocity),
                SensorKind::TendonLimitForce => limit().map_or(T::ZERO, |end| end.force),
                _ => {
                    let all = model.actuators().iter().zip(&actuation.drives);
                    let own = all.filter(|(actuator, _)| {
                        actuator.target == Target::Tendon(number) && !actuator.commands_rotor
                    });
                    own.fold(T::ZERO, |sum, (_, drive)| sum + drive.force)
                }
            };
        }
        (_, &SensorTarget::Rotor(rotor)) => values[0] = state.rotors[rotor].speed,
        (kind, &SensorTarget::Battery(battery)) => {
            let battery = &state.batteries[battery];
            values[0] = match kind {
                SensorKind::BatteryVoltage => battery.voltage,
                SensorKind::BatteryCurrent => battery.current,
                _ => battery.charge_used,
            };
        }
        (_, &SensorTarget::Zone(zone)) => {
            values[0] = touch::force_in_zone(model, bodies, &contacts.found, zone);
        }
        (_, SensorTarget::SiteInZone { site, zone }) => {
            let zone = &model.zones()[*zone];
            let pose = bodies[zone.body].pose * zone.frame;
            let point = Place::new(bodies, site).pose.position;
            let is_inside = ray::is_inside(model, zone, &pose, point);
            values[0] = if is_inside { T::ONE } else { T::ZERO };
        }
        (SensorKind::Contact(reading), &SensorTarget::Contact(objects)) => {
            touch::contacts(model, bodies, &contacts.found, objects, reading, values);
        }
        (kind, &SensorTarget::Between { objects, reach }) => {
            // The memory is there whenever there is such a sensor.
            let gap = distances
                .as_mut()
                .and_then(|memory| distance::nearest(model, bodies, objects, reach, memory));
            match (kind, gap) {
                (SensorKind::Distance, gap) => values[0] = gap.map_or(reach, |gap| gap.distance),
                (_, None) => values.fill(T::ZERO),
                (SensorKind::DistanceDirection, Some(gap)) => {
                    // From the first point to the second, which is backwards in an overlap.
                    let is_apart = gap.distance >= T::ZERO;
                    write(if is_apart { gap.direction } else { -gap.direction }, values);
                }
                (_, Some(gap)) => {
                    write(gap.points[0], &mut values[..3]);
                    write(gap.points[1], &mut values[3..]);
                }
            }
        }
        // The builder lets no other combination through. Those of the air need a stage.
        _ => values.fill(T::ZERO),
    }
}

pub(super) fn write<T: Real>(vector: Vec3<T>, values: &mut [T]) {
    values.copy_from_slice(&vector.to_array());
}

/// A place in the world, with the motion of the body there. All in world axes.
struct Place<T> {
    pose: Frame<T>,
    velocity: Vec3<T>,
    rate: Vec3<T>,
}

impl<T: Real> Place<T> {
    fn new(bodies: &[BodyMotion<T>], mount: &Mount<T>) -> Self {
        let BodyMotion { pose, velocity } = &bodies[mount.body];
        Self {
            pose: *pose * mount.frame,
            velocity: pose.rotation * velocity.at_point(mount.frame.position),
            rate: pose.rotation * velocity.angular,
        }
    }
}

/// All that a sensor at a place can look at.
struct Seen<'a, T> {
    model: &'a Model<T>,
    state: &'a State<T>,
    bodies: &'a [BodyMotion<T>],
    /// The results of [`accelerate_bodies`], only for sensors that need them.
    felt: &'a [SpatialMotion<T>],
    place: Place<T>,
    site: &'a Mount<T>,
    reference: &'a Option<Mount<T>>,
}

impl<T: Real> Seen<'_, T> {
    /// Those kinds that give one vector.
    fn vector(&self, kind: SensorKind) -> Vec3<T> {
        let Place { pose, velocity, rate } = &self.place;
        let axes = pose.rotation;
        let reference = self.reference.as_ref().map(|mount| Place::new(self.bodies, mount));
        // World axes, or those of the reference.
        let seen = |v: Vec3<T>| match &reference {
            Some(reference) => reference.pose.rotation.transpose_mul(v),
            None => v,
        };
        match kind {
            SensorKind::Accelerometer => self.site.frame.rotation.transpose_mul(self.felt()),
            SensorKind::Gyroscope => {
                let rate = self.bodies[self.site.body].velocity.angular;
                self.site.frame.rotation.transpose_mul(rate)
            }
            SensorKind::Velocimeter => {
                let velocity = self.bodies[self.site.body].velocity;
                let own = velocity.at_point(self.site.frame.position);
                self.site.frame.rotation.transpose_mul(own)
            }
            SensorKind::Magnetometer => axes.transpose_mul(self.model.options().magnetic_field),
            SensorKind::GpsPosition => pose.position,
            SensorKind::GpsVelocity => *velocity,
            SensorKind::FramePosition => match &reference {
                Some(reference) => reference.pose.point_to_child(pose.position),
                None => pose.position,
            },
            SensorKind::FrameXAxis => seen(axes.transpose().x),
            SensorKind::FrameYAxis => seen(axes.transpose().y),
            SensorKind::FrameZAxis => seen(axes.transpose().z),
            SensorKind::FrameVelocity => match &reference {
                // In axes that turn, everything else turns the other way.
                Some(other) => {
                    let apart = pose.position - other.pose.position;
                    seen(*velocity - other.velocity + apart.cross(other.rate))
                }
                None => *velocity,
            },
            SensorKind::FrameAngularVelocity => match &reference {
                Some(other) => seen(*rate - other.rate),
                None => *rate,
            },
            SensorKind::FrameAcceleration => self.body_rotation() * self.felt(),
            SensorKind::FrameAngularAcceleration => {
                self.body_rotation() * self.felt[self.site.body].angular
            }
            // Only a stage knows them.
            _ => Vec3::ZERO,
        }
    }

    fn body_rotation(&self) -> rustaerial_math::Mat3<T> {
        self.bodies[self.site.body].pose.rotation
    }

    /// The acceleration that is felt at the place, in the axes of its body.
    fn felt(&self) -> Vec3<T> {
        let point = self.site.frame.position;
        let velocity = self.bodies[self.site.body].velocity;
        // The second part is because the axes of the body turn meanwhile.
        self.felt[self.site.body].at_point(point) + velocity.angular.cross(velocity.at_point(point))
    }

    fn airspeed(&self) -> T {
        let point = self.site.frame.position;
        let wind = self.state.wind(self.model);
        let through_air = self.bodies[self.site.body].air_velocity(point, wind);
        self.site.frame.rotation.transpose_mul(through_air).x
    }

    /// The attitude as a product of those of the joints. The rotation matrices do not tell
    /// which of two quaternions it is, and a jump from one to the other would spoil a
    /// reading between two measurements.
    fn attitude(&self) -> Quat<T> {
        let of = |mount: &Mount<T>| self.body_attitude(mount.body) * mount.attitude;
        let own = of(self.site);
        let seen = self.reference.as_ref().map_or(own, |other| of(other).conjugate() * own);
        seen.normalized()
    }

    fn body_attitude(&self, mut body: usize) -> Quat<T> {
        let Self { model, state, .. } = self;
        let mut all = Quat::IDENTITY;
        while body != 0 {
            let description = &model.bodies()[body];
            let mut own = description.attitude;
            for joint in &model.joints()[description.joints.clone()] {
                let at = joint.position;
                own = match joint.kind {
                    // It is also the whole pose of the body.
                    JointKind::Free => attitude(&state.positions, at + 3),
                    JointKind::Ball => own * attitude(&state.positions, at),
                    JointKind::Hinge => {
                        let angle = state.positions[at] - model.reference_positions()[at];
                        own * Quat::from_axis_angle(joint.axis, angle)
                    }
                    JointKind::Slide => own,
                };
            }
            all = own * all;
            body = description.parent;
        }
        all
    }

    fn line_of_sight(&self) -> Ray<T> {
        Ray { origin: self.place.pose.position, direction: self.place.pose.axis_z() }
    }

    fn ray(&self) -> Option<Hit<T>> {
        ray::cast(self.model, self.bodies, &self.line_of_sight(), self.site.body)
    }

    fn ray_data(&self, fields: RayFields, values: &mut [T]) {
        let Ray { origin, direction } = self.line_of_sight();
        let hit = self.ray();
        let distance = hit.map_or(-T::ONE, |hit| hit.distance);
        let if_hit = |v: Vec3<T>| if hit.is_some() { v } else { Vec3::ZERO };
        let mut left = values;
        let mut put = |is_wanted: bool, numbers: &[T]| {
            if is_wanted {
                let (own, rest) = std::mem::take(&mut left).split_at_mut(numbers.len());
                own.copy_from_slice(numbers);
                left = rest;
            }
        };
        put(fields.distance, &[distance]);
        put(fields.direction, &if_hit(direction).to_array());
        put(fields.origin, &origin.to_array());
        put(fields.point, &if_hit(origin + direction * distance).to_array());
        put(fields.normal, &hit.map_or(Vec3::ZERO, |hit| hit.normal).to_array());
        put(fields.depth, &[distance]);
    }

    fn flow(&self, values: &mut [T]) {
        values.fill(T::ZERO);
        let Some(hit) = self.ray() else { return };
        if hit.distance < T::from_f64(1e-3) {
            return;
        }
        let Place { pose, velocity, rate } = &self.place;
        let way = pose.axis_z() * hit.distance;
        let surface = &self.bodies[hit.body];
        let point = surface.pose.point_to_child(pose.position + way);
        let moving = surface.pose.rotation * surface.velocity.at_point(point);
        let passing = pose.rotation.transpose_mul(moving - *velocity - rate.cross(way));
        values[0] = passing.x / hit.distance;
        values[1] = passing.y / hit.distance;
    }
}

/// Computes the acceleration that every body feels, without that of gravity, from the
/// accelerations of the joints in the workspace.
///
/// They are spatial accelerations: the linear part is how fast the velocity of the material
/// at the origin of the body changes, minus the angular velocity times that velocity.
pub(super) fn accelerate_bodies<T: Real>(model: &Model<T>, workspace: &mut Workspace<T>) {
    let Workspace { bodies, links, axes, accelerations, sensors, .. } = workspace;
    let felt = &mut sensors.bodies;
    let gravity = model.options().gravity;
    if is_free_body(model) {
        let motion = &bodies[1];
        let free = free_acceleration(motion, accelerations);
        let turning = SpatialMotion::new(motion.velocity.angular, Vec3::ZERO);
        let gravity = SpatialMotion::new(Vec3::ZERO, motion.pose.rotation.transpose_mul(gravity));
        felt[0] = SpatialMotion::new(Vec3::ZERO, -model.options().gravity);
        felt[1] = free - gravity + motion.velocity.cross(turning);
        return;
    }
    // First only what the joints cause.
    felt[0] = SpatialMotion::ZERO;
    for (number, body) in model.bodies().iter().enumerate().skip(1) {
        let joints = &model.joints()[body.joints.clone()];
        felt[number] = if joints.iter().any(|joint| joint.kind == JointKind::Free) {
            free_acceleration(&bodies[number], &accelerations[body.velocities.clone()])
        } else {
            let mut motion = links[number].frame.motion_to_child(felt[body.parent]);
            for velocity in body.velocities.clone() {
                motion += axes[velocity].motion * accelerations[velocity];
            }
            motion
        };
    }
    for (felt, link) in felt.iter_mut().zip(links) {
        *felt += link.rest;
    }
}

/// The acceleration of a free joint in body axes.
fn free_acceleration<T: Real>(motion: &BodyMotion<T>, accelerations: &[T]) -> SpatialMotion<T> {
    let linear = motion.pose.rotation.transpose_mul(vector(accelerations, 0));
    SpatialMotion::new(vector(accelerations, 3), linear)
}

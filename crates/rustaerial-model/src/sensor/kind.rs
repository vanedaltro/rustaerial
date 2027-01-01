//! What sensors can measure.

/// What a sensor measures.
///
/// [`info`](Self::info) says for each kind where it is, how many numbers it gives and in
/// which unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SensorKind {
    /// The acceleration that is felt at a place: without gravity's own, so that a sensor
    /// at rest shows 9.81 m/s^2 upwards. MuJoCo's `accelerometer`.
    Accelerometer,
    /// How fast a place turns. MuJoCo's `gyro`.
    Gyroscope,
    /// The velocity of a place, in its own axes. MuJoCo's `velocimeter`.
    Velocimeter,
    /// The magnetic field at a place. That of the Earth in tesla if the model has a
    /// [`Place`](crate::Place) with a year, and otherwise
    /// [`Options::magnetic_field`](crate::Options::magnetic_field) in its own unit. MuJoCo's
    /// `magnetometer`.
    Magnetometer,
    /// How far it is along z of a place to the next shape, or -1 if there is none. Errors
    /// and range leave the -1 alone. MuJoCo's `rangefinder`.
    ///
    /// The ray passes through the shapes of its own body, and through those that are
    /// [`Hidden`](crate::Visibility::Hidden). It hits only what the dynamics know as
    /// shapes: a mesh is as convex as it is for contacts.
    RangeFinder,
    /// More about the point that such a ray hits. MuJoCo's `rangefinder` with `data`.
    /// Errors change all numbers alike, also those that mean that nothing was hit.
    RangeFinderData(RayFields),
    /// How fast the surface that the ray along z of a place hits moves past, in rad/s: its
    /// velocity along x and y of the place, as seen from there and in its axes, divided by
    /// the distance. So a camera that looks along z would see the middle of its picture
    /// move, whether it moves, turns, or what it looks at does. Zero if the ray hits
    /// nothing, or something nearer than a millimetre.
    OpticalFlow,
    /// The pressure of the still air at a place, by the standard atmosphere. The origin of
    /// the world is at sea level, unless the model has a [`Place`](crate::Place).
    Barometer,
    /// The speed of the air towards a place, against its x axis. Below zero if it comes
    /// from behind.
    Airspeed,
    /// Where a satellite receiver is, in world axes.
    /// [`Place::location`](crate::Place::location) turns that into latitude, longitude and
    /// altitude.
    GpsPosition,
    /// How fast a satellite receiver moves, in world axes.
    GpsVelocity,
    /// The position of a place. MuJoCo's `framepos`.
    FramePosition,
    /// The attitude of a place. MuJoCo's `framequat`.
    FrameAttitude,
    /// The direction of the x axis of a place. MuJoCo's `framexaxis`.
    FrameXAxis,
    /// The direction of the y axis of a place. MuJoCo's `frameyaxis`.
    FrameYAxis,
    /// The direction of the z axis of a place. MuJoCo's `framezaxis`.
    FrameZAxis,
    /// The velocity of a place, in world axes. MuJoCo's `framelinvel`.
    FrameVelocity,
    /// How fast a place turns, in world axes. MuJoCo's `frameangvel`.
    FrameAngularVelocity,
    /// The acceleration that is felt at a place, in world axes. MuJoCo's `framelinacc`.
    FrameAcceleration,
    /// The angular acceleration of a place, in world axes. MuJoCo's `frameangacc`.
    FrameAngularAcceleration,
    /// The centre of mass of a body and all that hangs on it. MuJoCo's `subtreecom`.
    SubtreeCenter,
    /// The velocity of that centre. MuJoCo's `subtreelinvel`.
    SubtreeVelocity,
    /// The angular momentum about that centre. MuJoCo's `subtreeangmom`.
    SubtreeAngularMomentum,
    /// The position of a hinge or slide joint. MuJoCo's `jointpos`.
    JointPosition,
    /// The velocity of a hinge or slide joint. MuJoCo's `jointvel`.
    JointVelocity,
    /// The force of all actuators on a hinge or slide joint. MuJoCo's
    /// `jointactuatorfrc`.
    JointActuatorForce,
    /// The attitude of a ball joint. MuJoCo's `ballquat`.
    BallAttitude,
    /// How fast a ball joint turns. MuJoCo's `ballangvel`.
    BallAngularVelocity,
    /// The length of an actuator. MuJoCo's `actuatorpos`.
    ActuatorLength,
    /// How fast that length changes. MuJoCo's `actuatorvel`.
    ActuatorVelocity,
    /// The force of an actuator, before its gear. MuJoCo's `actuatorfrc`.
    ActuatorForce,
    /// How far a hinge, slide or ball joint is from the end of its range, minus the margin
    /// of that end. Below zero while the end pushes, and otherwise zero. If both ends push,
    /// the lower one counts. MuJoCo's `jointlimitpos`.
    JointLimitPosition,
    /// How fast that distance changes, while the end pushes. MuJoCo's `jointlimitvel`.
    JointLimitVelocity,
    /// How hard the end pushes. MuJoCo's `jointlimitfrc`.
    JointLimitForce,
    /// How long a tendon is. MuJoCo's `tendonpos`.
    TendonLength,
    /// How fast that changes. MuJoCo's `tendonvel`.
    TendonVelocity,
    /// The sum of the forces of all actuators on a tendon, before their gears. MuJoCo's
    /// `tendonactuatorfrc`.
    TendonActuatorForce,
    /// How far a tendon is from the end of its range that pushes, minus the margin. Zero if none
    /// does. MuJoCo's `tendonlimitpos`.
    TendonLimitPosition,
    /// How fast this changes. MuJoCo's `tendonlimitvel`.
    TendonLimitVelocity,
    /// How hard the end pushes. MuJoCo's `tendonlimitfrc`.
    TendonLimitForce,
    /// The force from the parent of a body on the body, without what the axes of the joints
    /// carry, in the axes of a place. MuJoCo's `force`.
    ///
    /// It is what a load cell between both bodies would show: the force that all bodies
    /// from here on need for their motion, minus what acts on them from outside, such as
    /// contacts, applied forces, propellers and drag areas. As in MuJoCo, forces of
    /// actuators on places and of the simple fluid models are not taken off.
    Force,
    /// The torque that belongs to [`Force`](Self::Force), about the place. MuJoCo's
    /// `torque`.
    Torque,
    /// The sum of the normal forces of all contacts of a body in a zone. MuJoCo's `touch`.
    /// A contact counts if its force on the body points out of the zone, or it lies in it.
    Touch,
    /// One if a place is inside a zone, and zero otherwise. MuJoCo's `insidesite`.
    InsideZone,
    /// What the contacts between two things do. MuJoCo's `contact`.
    Contact(ContactReading),
    /// The distance between two things, below zero if they overlap. At most the reach of
    /// the sensor. MuJoCo's `distance`.
    Distance,
    /// The direction from the first of the [`DistancePoints`](Self::DistancePoints) to the
    /// second: from the first thing to the second, or back if they overlap. Zero if they
    /// are not in reach. MuJoCo's `normal`.
    DistanceDirection,
    /// The nearest points of both, in world axes. Zero if they are not in reach. MuJoCo's
    /// `fromto`.
    DistancePoints,
    /// How fast a rotor turns.
    RotorSpeed,
    /// The voltage of a battery.
    BatteryVoltage,
    /// The current out of a battery.
    BatteryCurrent,
    /// The charge that was taken from a battery.
    BatteryCharge,
    /// The time. MuJoCo's `clock`.
    Clock,
    /// The potential energy of the model. MuJoCo's `e_potential`.
    PotentialEnergy,
    /// The kinetic energy of the model. MuJoCo's `e_kinetic`.
    KineticEnergy,
}

/// What a [`SensorKind::RangeFinderData`] tells. The numbers stand in the order of this
/// list. Vectors are in world axes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[allow(clippy::struct_excessive_bools, reason = "a set of independent parts")]
pub struct RayFields {
    /// The distance, or -1. MuJoCo's `dist`.
    pub distance: bool,
    /// The direction of the ray, or zero. MuJoCo's `dir`.
    pub direction: bool,
    /// Where the ray begins. MuJoCo's `origin`.
    pub origin: bool,
    /// The point that it hits, or zero. MuJoCo's `point`.
    pub point: bool,
    /// The normal of the surface there, or zero. MuJoCo's `normal`.
    pub normal: bool,
    /// The distance along the axis of a camera, or -1. For a single ray it is the same as
    /// `distance`. MuJoCo's `depth`.
    pub depth: bool,
}

impl RayFields {
    /// How many numbers these are.
    #[must_use]
    pub const fn size(self) -> usize {
        let Self { distance, direction, origin, point, normal, depth } = self;
        let vectors = direction as usize + origin as usize + point as usize + normal as usize;
        distance as usize + 3 * vectors + depth as usize
    }
}

/// What a [`SensorKind::Contact`] tells.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ContactReading {
    /// What it tells about each contact.
    pub fields: ContactFields,
    /// For how many contacts there are places, at least one. Places without a contact are
    /// zero. With [`ContactReduction::Total`] only the first is used. MuJoCo's `num`.
    pub count: u16,
    /// Which contacts these are.
    pub reduction: ContactReduction,
}

/// The parts of a [`ContactReading`]. The numbers stand in the order of this list.
///
/// Forces and velocities are those of the second thing against the first, in the axes of
/// the contact: x is `normal`, y is `tangent`, and z is at right angles to both. As in
/// MuJoCo, these axes are turned round if the engine found the contact the other way.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[allow(clippy::struct_excessive_bools, reason = "a set of independent parts")]
pub struct ContactFields {
    /// How many contacts there are between both things, also if there is no place for
    /// them, and also those that do not push yet. MuJoCo's `found`.
    pub found: bool,
    /// MuJoCo's `force`.
    pub force: bool,
    /// MuJoCo's `torque`.
    pub torque: bool,
    /// The distance between the surfaces, below zero if they overlap. MuJoCo's `dist`.
    pub distance: bool,
    /// The place in world axes. MuJoCo's `pos`.
    pub position: bool,
    /// The direction from the first thing to the second in world axes. MuJoCo's `normal`.
    pub normal: bool,
    /// The first direction of friction in world axes. MuJoCo's `tangent`.
    pub tangent: bool,
    /// MuJoCo's `linvel`.
    pub velocity: bool,
    /// MuJoCo's `angvel`.
    pub angular_velocity: bool,
}

impl ContactFields {
    /// How many numbers these are for one contact.
    #[must_use]
    pub const fn size(self) -> usize {
        let Self {
            found,
            force,
            torque,
            distance,
            position,
            normal,
            tangent,
            velocity,
            angular_velocity,
        } = self;
        let vectors = force as usize
            + torque as usize
            + position as usize
            + normal as usize
            + tangent as usize
            + velocity as usize
            + angular_velocity as usize;
        found as usize + distance as usize + 3 * vectors
    }
}

/// Which contacts a [`ContactReading`] shows, if there are more than it has places for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ContactReduction {
    /// The first ones that the engine found. MuJoCo's `none`.
    #[default]
    First,
    /// Those with the least distance, in this order. MuJoCo's `mindist`.
    Nearest,
    /// Those with the largest force and torque, in this order. MuJoCo's `maxforce`.
    Strongest,
    /// The sum of all, about the mean of their places weighted by their forces. The axes
    /// are those of the world then: `normal` is x and `tangent` is y. `distance` is zero.
    /// MuJoCo's `netforce`.
    Total,
}

/// Those of joints and actuators depend on whether they turn or slide.
const LENGTH: &str = "rad or m";
const SPEED: &str = "rad/s or m/s";
const FORCE: &str = "N*m or N";

/// What a [`SensorKind`] needs and gives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SensorInfo {
    /// What it is called in messages.
    pub name: &'static str,
    /// What it is attached to.
    pub target: SensorTargetKind,
    /// How many numbers it gives.
    pub size: usize,
    /// What these numbers are together.
    pub form: SensorForm,
    /// The unit of each of them. Empty if they have none.
    pub unit: &'static str,
}

/// What a sensor is attached to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorTargetKind {
    /// Nothing: it measures the whole model.
    Model,
    /// A place in a body.
    Site,
    /// A place in a body, and maybe another place from which it is seen.
    Frame,
    /// A body.
    Body,
    /// A hinge or slide joint.
    SingleJoint,
    /// A ball joint.
    BallJoint,
    /// A joint with limits.
    LimitedJoint,
    /// A tendon.
    Tendon,
    /// A tendon with limits.
    LimitedTendon,
    /// An actuator.
    Actuator,
    /// A rotor.
    Rotor,
    /// A battery.
    Battery,
    /// A zone in a body.
    Zone,
    /// A place in a body, and a zone.
    SiteInZone,
    /// Two things whose contacts count.
    Contact,
    /// Two things that have a distance.
    Between,
}

impl SensorTargetKind {
    /// What it is called in messages.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Model => "the whole model",
            Self::Site | Self::Frame => "a place in a body",
            Self::Body => "a body",
            Self::SingleJoint => "a hinge or slide joint",
            Self::BallJoint => "a ball joint",
            Self::Actuator => "an actuator",
            Self::Rotor => "a rotor",
            Self::Battery => "a battery",
            Self::LimitedJoint => "a joint with limits",
            Self::Tendon => "a tendon",
            Self::LimitedTendon => "a tendon with limits",
            Self::Zone => "a zone in a body",
            Self::SiteInZone => "a place in a body and a zone",
            Self::Contact => "two things that can touch",
            Self::Between => "two things and a reach",
        }
    }
}

/// What the numbers of a sensor are together. It decides what errors do to them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorForm {
    /// Numbers of any sign without axes. All use the first number of each setting of the
    /// errors. MuJoCo's `REAL`.
    Numbers,
    /// The same, but none is below zero except for a special meaning. MuJoCo's
    /// `POSITIVE`, whose `cutoff` is only an upper limit. MuJoCo itself counts range
    /// finders as `REAL`, so that a `cutoff` below 1 changes its -1.
    Distances,
    /// Vectors of x, y and z, each with its own number of a setting. MuJoCo's `REAL`.
    Vectors,
    /// A vector of length one. Its errors are small turns in radians. MuJoCo's `AXIS`.
    Direction,
    /// A quaternion with the scalar first. Its errors are small turns in radians, about
    /// its own axes. MuJoCo's `QUATERNION`.
    Attitude,
}

impl SensorKind {
    /// What it needs and gives.
    #[must_use]
    pub const fn info(self) -> SensorInfo {
        use SensorForm::{Attitude, Direction, Distances, Numbers, Vectors};
        use SensorTargetKind::{
            Actuator, BallJoint, Battery, Between, Body, Contact, Frame, LimitedJoint,
            LimitedTendon, Model, Rotor, SingleJoint, Site, SiteInZone, Tendon, Zone,
        };
        let (name, target, size, form, unit) = match self {
            Self::Accelerometer => ("accelerometer", Site, 3, Vectors, "m/s^2"),
            Self::Gyroscope => ("gyroscope", Site, 3, Vectors, "rad/s"),
            Self::Velocimeter => ("velocimeter", Site, 3, Vectors, "m/s"),
            Self::Magnetometer => ("magnetometer", Site, 3, Vectors, "T"),
            Self::RangeFinder => ("range finder", Site, 1, Distances, "m"),
            Self::RangeFinderData(fields) => {
                ("range finder data", Site, fields.size(), Numbers, "")
            }
            Self::OpticalFlow => ("optical flow", Site, 2, Numbers, "rad/s"),
            Self::Barometer => ("barometer", Site, 1, Numbers, "Pa"),
            Self::Airspeed => ("airspeed", Site, 1, Numbers, "m/s"),
            Self::GpsPosition => ("GPS position", Site, 3, Vectors, "m"),
            Self::GpsVelocity => ("GPS velocity", Site, 3, Vectors, "m/s"),
            Self::FramePosition => ("frame position", Frame, 3, Vectors, "m"),
            Self::FrameAttitude => ("frame attitude", Frame, 4, Attitude, ""),
            Self::FrameXAxis => ("frame x axis", Frame, 3, Direction, ""),
            Self::FrameYAxis => ("frame y axis", Frame, 3, Direction, ""),
            Self::FrameZAxis => ("frame z axis", Frame, 3, Direction, ""),
            Self::FrameVelocity => ("frame velocity", Frame, 3, Vectors, "m/s"),
            Self::FrameAngularVelocity => ("frame angular velocity", Frame, 3, Vectors, "rad/s"),
            Self::FrameAcceleration => ("frame acceleration", Site, 3, Vectors, "m/s^2"),
            Self::FrameAngularAcceleration => {
                ("frame angular acceleration", Site, 3, Vectors, "rad/s^2")
            }
            Self::SubtreeCenter => ("centre of mass", Body, 3, Vectors, "m"),
            Self::SubtreeVelocity => ("velocity of the centre", Body, 3, Vectors, "m/s"),
            Self::SubtreeAngularMomentum => ("angular momentum", Body, 3, Vectors, "kg*m^2/s"),
            Self::JointPosition => ("joint position", SingleJoint, 1, Numbers, LENGTH),
            Self::JointVelocity => ("joint velocity", SingleJoint, 1, Numbers, SPEED),
            Self::JointActuatorForce => {
                ("actuator force on a joint", SingleJoint, 1, Numbers, FORCE)
            }
            Self::BallAttitude => ("ball attitude", BallJoint, 4, Attitude, ""),
            Self::BallAngularVelocity => ("ball angular velocity", BallJoint, 3, Vectors, "rad/s"),
            Self::ActuatorLength => ("actuator length", Actuator, 1, Numbers, LENGTH),
            Self::ActuatorVelocity => ("actuator velocity", Actuator, 1, Numbers, SPEED),
            Self::ActuatorForce => ("actuator force", Actuator, 1, Numbers, FORCE),
            Self::JointLimitPosition => {
                ("distance to a joint limit", LimitedJoint, 1, Numbers, LENGTH)
            }
            Self::JointLimitVelocity => {
                ("velocity to a joint limit", LimitedJoint, 1, Numbers, SPEED)
            }
            Self::JointLimitForce => ("force of a joint limit", LimitedJoint, 1, Numbers, FORCE),
            Self::TendonLength => ("tendon length", Tendon, 1, Numbers, LENGTH),
            Self::TendonVelocity => ("tendon velocity", Tendon, 1, Numbers, SPEED),
            Self::TendonActuatorForce => ("actuator force on a tendon", Tendon, 1, Numbers, FORCE),
            Self::TendonLimitPosition => {
                ("distance to a tendon limit", LimitedTendon, 1, Numbers, LENGTH)
            }
            Self::TendonLimitVelocity => {
                ("velocity to a tendon limit", LimitedTendon, 1, Numbers, SPEED)
            }
            Self::TendonLimitForce => ("force of a tendon limit", LimitedTendon, 1, Numbers, FORCE),
            Self::Force => ("force", Site, 3, Vectors, "N"),
            Self::Torque => ("torque", Site, 3, Vectors, "N*m"),
            Self::Touch => ("touch", Zone, 1, Distances, "N"),
            Self::InsideZone => ("inside a zone", SiteInZone, 1, Distances, ""),
            Self::Contact(ContactReading { fields, count, .. }) => {
                ("contact", Contact, fields.size() * count as usize, Numbers, "")
            }
            Self::Distance => ("distance", Between, 1, Numbers, "m"),
            Self::DistanceDirection => ("direction of a distance", Between, 3, Direction, ""),
            Self::DistancePoints => ("points of a distance", Between, 6, Vectors, "m"),
            Self::RotorSpeed => ("rotor speed", Rotor, 1, Numbers, "rad/s"),
            Self::BatteryVoltage => ("battery voltage", Battery, 1, Numbers, "V"),
            Self::BatteryCurrent => ("battery current", Battery, 1, Numbers, "A"),
            Self::BatteryCharge => ("battery charge", Battery, 1, Numbers, "C"),
            Self::Clock => ("clock", Model, 1, Numbers, "s"),
            Self::PotentialEnergy => ("potential energy", Model, 1, Numbers, "J"),
            Self::KineticEnergy => ("kinetic energy", Model, 1, Numbers, "J"),
        };
        SensorInfo { name, target, size, form, unit }
    }
}

//! The values that the engine computes for an aircraft.

/// Declares the signals, so that number, name, unit and meaning stay together.
macro_rules! signals {
    ($($(#[$group:meta])* $signal:ident $name:literal $unit:literal $meaning:literal;)*) => {
        /// A value that follows from the motion of an aircraft, the air and the forces, in SI
        /// units.
        ///
        /// Vectors have the axes of the body, x forward, y left and z up, unless the name
        /// says otherwise. Angles are those of aviation: the nose up, the right wing down
        /// and a turn to the right count as positive.
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub enum Signal {
            $(#[doc = $meaning] $signal,)*
        }

        impl Signal {
            /// All of them.
            pub const ALL: &'static [Self] = &[$(Self::$signal,)*];

            /// Its name in SI units, such as `true_airspeed`.
            #[must_use]
            pub const fn name(self) -> &'static str {
                match self { $(Self::$signal => $name,)* }
            }

            /// Its unit, `1` for a ratio.
            #[must_use]
            pub const fn unit(self) -> &'static str {
                match self { $(Self::$signal => $unit,)* }
            }

            /// What it means.
            #[must_use]
            pub const fn description(self) -> &'static str {
                match self { $(Self::$signal => $meaning,)* }
            }
        }
    };
}

signals! {
    Altitude "altitude" "m" "Height of the centre of mass above sea level";
    Height "height" "m" "Height of the centre of mass above the ground";
    TerrainElevation "terrain_elevation" "m" "Height of the ground above sea level";
    Latitude "latitude" "rad" "Geodetic latitude, positive in the north";
    GeocentricLatitude "geocentric_latitude" "rad" "Latitude as seen from the centre of the Earth";
    Longitude "longitude" "rad" "Longitude, positive in the east";
    North "north" "m" "How far north of the origin of the world it is";
    East "east" "m" "How far east of the origin of the world it is";
    Distance "distance" "m" "Its distance over ground from the origin of the world";

    Roll "roll" "rad" "Roll angle, positive with the right wing down";
    Pitch "pitch" "rad" "Pitch angle, positive with the nose up";
    Heading "heading" "rad" "Direction of the nose, clockwise from north, from 0 to a full turn";
    RollAngleRate "roll_angle_rate" "rad/s" "How fast the roll angle changes";
    PitchAngleRate "pitch_angle_rate" "rad/s" "How fast the pitch angle changes";
    HeadingRate "heading_rate" "rad/s" "How fast the heading changes";
    FlightPathAngle "flight_path_angle" "rad" "Angle of the path over ground, positive in a climb";
    GroundTrack "ground_track" "rad" "Direction of the path over ground, clockwise from north";

    VelocityX "velocity/x" "m/s" "Velocity over ground, forward";
    VelocityY "velocity/y" "m/s" "Velocity over ground, to the left";
    VelocityZ "velocity/z" "m/s" "Velocity over ground, up through the roof";
    AirVelocityX "air_velocity/x" "m/s" "Velocity through the air, forward";
    AirVelocityY "air_velocity/y" "m/s" "Velocity through the air, to the left";
    AirVelocityZ "air_velocity/z" "m/s" "Velocity through the air, up through the roof";
    AngularVelocityX "angular_velocity/x" "rad/s" "Angular velocity about the forward axis";
    AngularVelocityY "angular_velocity/y" "rad/s" "Angular velocity about the left axis";
    AngularVelocityZ "angular_velocity/z" "rad/s" "Angular velocity about the upward axis";
    AirAngularVelocityX "air_angular_velocity/x" "rad/s"
        "Angular velocity relative to the turning air about the forward axis";
    AirAngularVelocityY "air_angular_velocity/y" "rad/s"
        "Angular velocity relative to the turning air about the left axis";
    AirAngularVelocityZ "air_angular_velocity/z" "rad/s"
        "Angular velocity relative to the turning air about the upward axis";
    VelocityNorth "velocity_north" "m/s" "Velocity over ground to the north";
    VelocityEast "velocity_east" "m/s" "Velocity over ground to the east";
    ClimbRate "climb_rate" "m/s" "Vertical velocity, positive upward";
    GroundSpeed "ground_speed" "m/s" "Horizontal speed over ground";
    Speed "speed" "m/s" "Speed over ground with its vertical part";
    TrueAirspeed "true_airspeed" "m/s" "Speed through the air";
    EquivalentAirspeed "equivalent_airspeed" "m/s"
        "Speed that gives the same dynamic pressure at sea level";
    CalibratedAirspeed "calibrated_airspeed" "m/s"
        "Speed that an ideal airspeed indicator shows";

    Alpha "angle_of_attack" "rad" "Angle of attack, positive with air from below";
    AlphaRate "angle_of_attack_rate" "rad/s"
        "How fast the angle of attack changes, from the acceleration one step before";
    WingAlpha "wing_angle_of_attack" "rad" "Angle of attack of the wing with its incidence";
    Beta "sideslip" "rad" "Sideslip angle, positive with air from the right";
    BetaRate "sideslip_rate" "rad/s"
        "How fast the sideslip changes, from the acceleration one step before";
    Mach "mach" "1" "True airspeed as a share of the speed of sound";
    MachForward "mach_forward" "1" "Forward airspeed as a share of the speed of sound";
    Reynolds "reynolds" "1" "Reynolds number with the mean chord";
    DynamicPressure "dynamic_pressure" "Pa" "Dynamic pressure";
    DynamicPressureUw "dynamic_pressure_xz" "Pa" "Dynamic pressure without the sideways part";
    DynamicPressureUv "dynamic_pressure_xy" "Pa" "Dynamic pressure without the vertical part";
    DynamicForce "dynamic_force" "N" "Dynamic pressure times wing area";
    SpanTime "span_time" "s" "Wing span divided by twice the true airspeed";
    ChordTime "chord_time" "s" "Mean chord divided by twice the true airspeed";
    HeightInSpans "height_in_spans" "1" "Height above the ground as a share of the wing span";
    ReferenceHeightInSpans "reference_height_in_spans" "1"
        "Height of the aerodynamic reference point as a share of the wing span";

    Temperature "temperature" "K" "Temperature of the air";
    Pressure "pressure" "Pa" "Pressure of the air";
    Density "density" "kg/m3" "Density of the air";
    SoundSpeed "sound_speed" "m/s" "Speed of sound";
    WindNorth "wind_north" "m/s" "Velocity of the steady wind to the north";
    WindEast "wind_east" "m/s" "Velocity of the steady wind to the east";
    WindUp "wind_up" "m/s" "Velocity of the steady wind upward";
    WindSpeed "wind_speed" "m/s" "Speed of the steady wind over ground";
    WindDirection "wind_direction" "rad" "Where the steady wind goes to, clockwise from north";
    LocalWindNorth "local_wind_north" "m/s"
        "Velocity of all wind at the centre of mass to the north";
    LocalWindEast "local_wind_east" "m/s"
        "Velocity of all wind at the centre of mass to the east";
    LocalWindUp "local_wind_up" "m/s" "Velocity of all wind at the centre of mass upward";

    Time "time" "s" "Time since the start of the flight";

    Mass "mass" "kg" "Mass";
    Weight "weight" "N" "Weight";
    Gravity "gravity" "m/s2" "Acceleration of gravity";
    WeightX "weight_force/x" "N" "Weight, forward";
    WeightY "weight_force/y" "N" "Weight, to the left";
    WeightZ "weight_force/z" "N" "Weight, up through the roof";
    InertiaXx "inertia/xx" "kg*m2" "Moment of inertia about the forward axis";
    InertiaYy "inertia/yy" "kg*m2" "Moment of inertia about the left axis";
    InertiaZz "inertia/zz" "kg*m2" "Moment of inertia about the upward axis";
    InertiaXy "inertia/xy" "kg*m2" "Element xy of the inertia matrix";
    InertiaXz "inertia/xz" "kg*m2" "Element xz of the inertia matrix";
    InertiaYz "inertia/yz" "kg*m2" "Element yz of the inertia matrix";
    CenterX "structural_center/x" "m" "Centre of mass in the axes of the drawing, aft";
    CenterY "structural_center/y" "m" "Centre of mass in the axes of the drawing, to the right";
    CenterZ "structural_center/z" "m" "Centre of mass in the axes of the drawing, up";

    LiftCoefficientSquared "lift_coefficient_squared" "1"
        "Square of the lift coefficient, with the lift of the step before";
    StallHysteresis "stall_hysteresis" "1" "1 from a stall until the flow is attached again";
    StallWarning "stall_warning" "1"
        "How near the angle of attack is to a stall: 0 at 85 % of the largest one, then rising";

    // From here on they are results, see `Signal::part`.
    EngineForceX "engine_force/x" "N" "Force of the engines, forward";
    EngineForceY "engine_force/y" "N" "Force of the engines, to the left";
    EngineForceZ "engine_force/z" "N" "Force of the engines, up through the roof";
    EngineTorqueX "engine_torque/x" "N*m" "Torque of the engines about the forward axis";
    EngineTorqueY "engine_torque/y" "N*m" "Torque of the engines about the left axis";
    EngineTorqueZ "engine_torque/z" "N*m" "Torque of the engines about the upward axis";

    AeroForceX "aero_force/x" "N" "Force of the air, forward";
    AeroForceY "aero_force/y" "N" "Force of the air, to the left";
    AeroForceZ "aero_force/z" "N" "Force of the air, up through the roof";
    AeroTorqueX "aero_torque/x" "N*m" "Torque of the air about the forward axis";
    AeroTorqueY "aero_torque/y" "N*m" "Torque of the air about the left axis";
    AeroTorqueZ "aero_torque/z" "N*m" "Torque of the air about the upward axis";
    Drag "drag" "N" "Force of the air against the motion through it";
    SideForce "side_force" "N" "Force of the air to the right of the path through it";
    Lift "lift" "N" "Force of the air up from the path through it";
    LiftToDrag "lift_to_drag" "1" "Lift divided by drag";
    LiftPerWeight "lift_per_weight" "1" "Lift divided by weight";
    StabilityForceX "stability_force/x" "N"
        "Force of the air along the forward axis turned down by the angle of attack";
    StabilityForceZ "stability_force/z" "N"
        "Force of the air along the upward axis turned forward by the angle of attack";
    StabilityTorqueX "stability_torque/x" "N*m" "Torque of the air about the first of these axes";
    StabilityTorqueZ "stability_torque/z" "N*m" "Torque of the air about the last of these axes";
    WindTorqueX "wind_torque/x" "N*m" "Torque of the air about the path through it";
    WindTorqueY "wind_torque/y" "N*m" "Torque of the air about the axis to the left of the path";
    WindTorqueZ "wind_torque/z" "N*m" "Torque of the air about the axis up from the path";

    GroundForceX "ground_force/x" "N" "Force of the ground, forward";
    GroundForceY "ground_force/y" "N" "Force of the ground, to the left";
    GroundForceZ "ground_force/z" "N" "Force of the ground, up through the roof";
    GroundTorqueX "ground_torque/x" "N*m" "Torque of the ground about the forward axis";
    GroundTorqueY "ground_torque/y" "N*m" "Torque of the ground about the left axis";
    GroundTorqueZ "ground_torque/z" "N*m" "Torque of the ground about the upward axis";
    WeightOnWheels "weight_on_wheels" "1" "1 if a wheel touches the ground";

    ExternalForceX "external_force/x" "N" "Other forces from outside, forward";
    ExternalForceY "external_force/y" "N" "Other forces from outside, to the left";
    ExternalForceZ "external_force/z" "N" "Other forces from outside, up through the roof";
    ExternalTorqueX "external_torque/x" "N*m" "Other torques from outside about the forward axis";
    ExternalTorqueY "external_torque/y" "N*m" "Other torques from outside about the left axis";
    ExternalTorqueZ "external_torque/z" "N*m" "Other torques from outside about the upward axis";

    TotalForceX "total_force/x" "N" "All of these forces, forward";
    TotalForceY "total_force/y" "N" "All of these forces, to the left";
    TotalForceZ "total_force/z" "N" "All of these forces, up through the roof";
    TotalTorqueX "total_torque/x" "N*m" "All of these torques about the forward axis";
    TotalTorqueY "total_torque/y" "N*m" "All of these torques about the left axis";
    TotalTorqueZ "total_torque/z" "N*m" "All of these torques about the upward axis";
    VelocityRateX "velocity_rate/x" "m/s2" "How fast the forward velocity changes";
    VelocityRateY "velocity_rate/y" "m/s2" "How fast the velocity to the left changes";
    VelocityRateZ "velocity_rate/z" "m/s2" "How fast the velocity through the roof changes";
    AccelerationX "acceleration/x" "m/s2" "Acceleration in the world, forward";
    AccelerationY "acceleration/y" "m/s2" "Acceleration in the world, to the left";
    AccelerationZ "acceleration/z" "m/s2" "Acceleration in the world, up through the roof";
    AngularAccelerationX "angular_acceleration/x" "rad/s2" "Change of the first angular velocity";
    AngularAccelerationY "angular_acceleration/y" "rad/s2" "Change of the second one";
    AngularAccelerationZ "angular_acceleration/z" "rad/s2" "Change of the third one";
    SpecificForceX "specific_force/x" "m/s2" "What an accelerometer in the centre shows, forward";
    SpecificForceY "specific_force/y" "m/s2" "The same, to the left";
    SpecificForceZ "specific_force/z" "m/s2" "The same, up through the roof";
    PilotForceX "pilot_force/x" "m/s2" "What an accelerometer at the pilot's eye shows, forward";
    PilotForceY "pilot_force/y" "m/s2" "The same, to the left";
    PilotForceZ "pilot_force/z" "m/s2" "The same, up through the roof";
}

/// The part of the calculation that gives a value, in the order of calculation. A part
/// that needs a value of itself or of a later one gets that of the step before.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Part {
    /// Known before all forces.
    Motion,
    /// Propellers, see [`Engine`](super::Engine).
    Engines,
    /// The forces of the air.
    Aerodynamics,
    /// Landing gear and other points that touch the ground.
    Ground,
    /// Other forces from outside.
    External,
    /// What follows from all forces.
    Accelerations,
}

impl Signal {
    /// The part of the calculation that gives it.
    #[must_use]
    pub fn part(self) -> Part {
        // The list above has this order.
        match self {
            _ if self < Self::EngineForceX => Part::Motion,
            _ if self < Self::AeroForceX => Part::Engines,
            _ if self < Self::GroundForceX => Part::Aerodynamics,
            _ if self < Self::ExternalForceX => Part::Ground,
            _ if self < Self::TotalForceX => Part::External,
            _ => Part::Accelerations,
        }
    }
}

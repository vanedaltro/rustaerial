//! The names of JSBSim, as a view on values in SI units.
//!
//! The list was made by asking the running program for its catalogue, and each unit was
//! found by comparing numbers, see `conformance/references/with_jsbsim.py`.

use std::f64::consts::PI;

use super::geometry::Geometry;
use super::signal::Signal::{self, self as V};
use super::view::{Source, View};
use crate::air::{self, AirValue};

const FOOT: f64 = 0.3048;
const POUND: f64 = 0.453_592_37;
/// Newtons in a pound of force.
const POUND_FORCE: f64 = POUND * 9.806_65;
const SLUG: f64 = POUND_FORCE / FOOT;
const KNOT: f64 = 1852.0 / 3600.0;

/// A unit of JSBSim: its name, and how much one of it is in SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Unit(pub &'static str, pub f64);

pub(crate) const ONE: Unit = Unit("1", 1.0);
pub(crate) const S: Unit = Unit("s", 1.0);
const M: Unit = Unit("m", 1.0);
const KM: Unit = Unit("km", 1000.0);
pub(crate) const FT: Unit = Unit("ft", FOOT);
pub(super) const INCH: Unit = Unit("in", FOOT / 12.0);
pub(crate) const FPS: Unit = Unit("ft/s", FOOT);
const KT: Unit = Unit("kt", KNOT);
const RAD: Unit = Unit("rad", 1.0);
pub(super) const DEG: Unit = Unit("deg", PI / 180.0);
pub(crate) const RAD_S: Unit = Unit("rad/s", 1.0);
const DEG_S: Unit = Unit("deg/s", PI / 180.0);
const RAD_S2: Unit = Unit("rad/s2", 1.0);
const FPS2: Unit = Unit("ft/s2", FOOT);
const GEE: Unit = Unit("g", 9.806_65);
const SQFT: Unit = Unit("ft2", FOOT * FOOT);
pub(crate) const PSF: Unit = Unit("lbf/ft2", POUND_FORCE / (FOOT * FOOT));
pub(crate) const RANKINE: Unit = Unit("degR", 5.0 / 9.0);
pub(crate) const SLUG_FT3: Unit = Unit("slug/ft3", SLUG / (FOOT * FOOT * FOOT));
const SLUGS: Unit = Unit("slug", SLUG);
const SLUG_FT2: Unit = Unit("slug*ft2", SLUG * FOOT * FOOT);
pub(super) const LBF: Unit = Unit("lbf", POUND_FORCE);
pub(super) const LBF_FT: Unit = Unit("lbf*ft", POUND_FORCE * FOOT);

/// What stands behind a name.
#[derive(Clone, Copy, Debug)]
pub(super) enum Behind {
    Signal(Signal),
    /// A number that each copy keeps. Names with the same one are views on it. The number
    /// is what it is at the start, in SI units, unless the file says otherwise.
    Stored(&'static str, &'static str, f64),
    /// It follows from the size of the aircraft, in SI units.
    Geometry(fn(&Geometry<f64>) -> f64),
    /// It belongs to the air.
    Air(AirValue),
}

/// A name of JSBSim.
#[derive(Clone, Copy, Debug)]
pub struct Name {
    /// The name.
    pub name: &'static str,
    /// Its unit.
    pub unit: &'static str,
    pub(super) factor: f64,
    pub(super) takes_size: bool,
    pub(super) is_writable: bool,
    pub(super) behind: Behind,
}

const fn signal(name: &'static str, unit: Unit, signal: Signal) -> Name {
    let Unit(unit, size) = unit;
    let behind = Behind::Signal(signal);
    Name { name, unit, factor: 1.0 / size, takes_size: false, is_writable: false, behind }
}

const fn stored(name: &'static str, unit: Unit, key: &'static str, si: &'static str) -> Name {
    let behind = Behind::Stored(key, si, 0.0);
    Name { is_writable: true, behind, ..signal(name, unit, Signal::Altitude) }
}

/// A share, whose name is the same in both systems.
const fn share(name: &'static str) -> Name {
    stored(name, ONE, name, "1")
}

const fn metric(name: &'static str, unit: Unit, value: fn(&Geometry<f64>) -> f64) -> Name {
    Name { behind: Behind::Geometry(value), ..signal(name, unit, Signal::Altitude) }
}

/// A name of a value of the air. [`crate::air`] has the lists of them.
pub(crate) const fn air_name(name: &'static str, unit: Unit, value: AirValue) -> Name {
    Name { behind: Behind::Air(value), ..signal(name, unit, Signal::Altitude) }
}

/// All names: [`NAMES`] and those of the air.
pub(super) fn all() -> impl Iterator<Item = &'static Name> {
    NAMES.iter().chain(air::names())
}

/// What stands behind a name of this engine.
pub(super) fn known(name: &str) -> Option<&'static Name> {
    all().find(|known| known.name == name)
}

impl Name {
    /// It counts in the other direction, because JSBSim's axes point right and down.
    pub(crate) const fn against(self) -> Self {
        Self { factor: -self.factor, ..self }
    }

    /// It is the size without the sign.
    const fn size(self) -> Self {
        Self { takes_size: true, ..self }
    }

    pub(crate) const fn writable(self) -> Self {
        Self { is_writable: true, ..self }
    }

    /// Whether JSBSim and this engine let it be changed.
    #[must_use]
    pub fn is_writable(&self) -> bool {
        self.is_writable
    }

    /// The value of the air behind it, if there is one.
    #[cfg(test)]
    pub(crate) fn air_value(&self) -> Option<AirValue> {
        match self.behind {
            Behind::Air(value) => Some(value),
            _ => None,
        }
    }

    pub(super) fn view(&self, source: Source) -> View {
        View { source, factor: self.factor, takes_size: self.takes_size }
    }
}

/// Every name that this engine answers to, besides those that belong to a part of an
/// aircraft, such as `gear/unit[2]/compression-ft`, and those of turbulence, gusts and
/// weather.
pub static NAMES: &[Name] = &[
    signal("position/h-sl-ft", FT, V::Altitude).writable(),
    signal("position/h-sl-meters", M, V::Altitude).writable(),
    signal("position/geod-alt-ft", FT, V::Altitude),
    signal("position/geod-alt-km", KM, V::Altitude),
    signal("position/from-start-neu-u-ft", FT, V::Altitude),
    signal("position/h-agl-ft", FT, V::Height).writable(),
    signal("position/h-agl-km", KM, V::Height).writable(),
    signal("position/terrain-elevation-asl-ft", FT, V::TerrainElevation),
    signal("position/lat-geod-rad", RAD, V::Latitude),
    signal("position/lat-geod-deg", DEG, V::Latitude),
    signal("position/lat-gc-rad", RAD, V::GeocentricLatitude),
    signal("position/lat-gc-deg", DEG, V::GeocentricLatitude),
    signal("position/long-gc-rad", RAD, V::Longitude),
    signal("position/long-gc-deg", DEG, V::Longitude),
    signal("position/from-start-neu-n-ft", FT, V::North),
    signal("position/from-start-neu-e-ft", FT, V::East),
    signal("position/distance-from-start-lat-mt", M, V::North).size(),
    signal("position/distance-from-start-lon-mt", M, V::East).size(),
    signal("position/distance-from-start-mag-mt", M, V::Distance),
    signal("attitude/phi-rad", RAD, V::Roll),
    signal("attitude/roll-rad", RAD, V::Roll),
    signal("attitude/phi-deg", DEG, V::Roll),
    signal("attitude/theta-rad", RAD, V::Pitch),
    signal("attitude/pitch-rad", RAD, V::Pitch),
    signal("attitude/theta-deg", DEG, V::Pitch),
    signal("attitude/psi-rad", RAD, V::Heading),
    signal("attitude/heading-true-rad", RAD, V::Heading),
    signal("attitude/psi-deg", DEG, V::Heading),
    signal("velocities/phidot-rad_sec", RAD_S, V::RollAngleRate),
    signal("velocities/thetadot-rad_sec", RAD_S, V::PitchAngleRate),
    signal("velocities/psidot-rad_sec", RAD_S, V::HeadingRate),
    signal("flight-path/gamma-rad", RAD, V::FlightPathAngle),
    signal("flight-path/gamma-deg", DEG, V::FlightPathAngle),
    signal("flight-path/psi-gt-rad", RAD, V::GroundTrack),
    signal("velocities/u-fps", FPS, V::VelocityX),
    signal("velocities/v-fps", FPS, V::VelocityY).against(),
    signal("velocities/w-fps", FPS, V::VelocityZ).against(),
    signal("velocities/u-aero-fps", FPS, V::AirVelocityX),
    signal("velocities/v-aero-fps", FPS, V::AirVelocityY).against(),
    signal("velocities/w-aero-fps", FPS, V::AirVelocityZ).against(),
    signal("velocities/p-rad_sec", RAD_S, V::AngularVelocityX),
    signal("velocities/q-rad_sec", RAD_S, V::AngularVelocityY).against(),
    signal("velocities/r-rad_sec", RAD_S, V::AngularVelocityZ).against(),
    // The air does not turn, and the Earth neither.
    signal("velocities/p-aero-rad_sec", RAD_S, V::AirAngularVelocityX),
    signal("velocities/q-aero-rad_sec", RAD_S, V::AirAngularVelocityY).against(),
    signal("velocities/r-aero-rad_sec", RAD_S, V::AirAngularVelocityZ).against(),
    signal("velocities/pi-rad_sec", RAD_S, V::AngularVelocityX),
    signal("velocities/qi-rad_sec", RAD_S, V::AngularVelocityY).against(),
    signal("velocities/ri-rad_sec", RAD_S, V::AngularVelocityZ).against(),
    signal("velocities/v-north-fps", FPS, V::VelocityNorth),
    signal("velocities/v-east-fps", FPS, V::VelocityEast),
    signal("velocities/v-down-fps", FPS, V::ClimbRate).against(),
    signal("velocities/h-dot-fps", FPS, V::ClimbRate),
    signal("velocities/vg-fps", FPS, V::GroundSpeed),
    signal("velocities/ned-velocity-mag-fps", FPS, V::Speed),
    signal("velocities/vt-fps", FPS, V::TrueAirspeed),
    signal("velocities/vtrue-fps", FPS, V::TrueAirspeed),
    signal("velocities/vtrue-kts", KT, V::TrueAirspeed),
    signal("velocities/ve-fps", FPS, V::EquivalentAirspeed),
    signal("velocities/ve-kts", KT, V::EquivalentAirspeed),
    signal("velocities/vc-fps", FPS, V::CalibratedAirspeed),
    signal("velocities/vc-kts", KT, V::CalibratedAirspeed),
    signal("velocities/mach", ONE, V::Mach),
    signal("velocities/machU", ONE, V::MachForward),
    signal("aero/alpha-rad", RAD, V::Alpha),
    signal("aero/alpha-deg", DEG, V::Alpha),
    signal("aero/alpha-wing-rad", RAD, V::WingAlpha),
    signal("aero/alphadot-rad_sec", RAD_S, V::AlphaRate),
    signal("aero/alphadot-deg_sec", DEG_S, V::AlphaRate),
    signal("aero/beta-rad", RAD, V::Beta),
    signal("aero/beta-deg", DEG, V::Beta),
    signal("aero/mag-beta-rad", RAD, V::Beta).size(),
    signal("aero/mag-beta-deg", DEG, V::Beta).size(),
    signal("aero/betadot-rad_sec", RAD_S, V::BetaRate),
    signal("aero/betadot-deg_sec", DEG_S, V::BetaRate),
    signal("aero/Re", ONE, V::Reynolds),
    signal("aero/qbar-psf", PSF, V::DynamicPressure),
    signal("aero/qbarUW-psf", PSF, V::DynamicPressureUw),
    signal("aero/qbarUV-psf", PSF, V::DynamicPressureUv),
    signal("aero/qbar-area", LBF, V::DynamicForce),
    signal("aero/bi2vel", S, V::SpanTime),
    signal("aero/ci2vel", S, V::ChordTime),
    signal("aero/h_b-cg-ft", ONE, V::HeightInSpans),
    signal("aero/h_b-mac-ft", ONE, V::ReferenceHeightInSpans),
    signal("aero/cl-squared", ONE, V::LiftCoefficientSquared),
    signal("aero/stall-hyst-norm", ONE, V::StallHysteresis),
    signal("systems/stall-warn-norm", ONE, V::StallWarning),
    stored("aero/alpha-max-rad", RAD, "aero/alpha-max", "rad"),
    stored("aero/alpha-min-rad", RAD, "aero/alpha-min", "rad"),
    signal("simulation/sim-time-sec", S, V::Time),
    signal("atmosphere/T-R", RANKINE, V::Temperature),
    signal("atmosphere/P-psf", PSF, V::Pressure),
    signal("atmosphere/rho-slugs_ft3", SLUG_FT3, V::Density),
    signal("atmosphere/a-fps", FPS, V::SoundSpeed),
    signal("atmosphere/wind-north-fps", FPS, V::WindNorth).writable(),
    signal("atmosphere/wind-east-fps", FPS, V::WindEast).writable(),
    signal("atmosphere/wind-down-fps", FPS, V::WindUp).against().writable(),
    signal("atmosphere/total-wind-north-fps", FPS, V::LocalWindNorth),
    signal("atmosphere/total-wind-east-fps", FPS, V::LocalWindEast),
    signal("atmosphere/total-wind-down-fps", FPS, V::LocalWindUp).against(),
    signal("atmosphere/wind-mag-fps", FPS, V::WindSpeed),
    signal("atmosphere/psiw-rad", RAD, V::WindDirection),
    // Nothing in JSBSim 1.3.3 uses it.
    share("atmosphere/updownburst/number-of-cells"),
    signal("inertia/mass-slugs", SLUGS, V::Mass),
    // The weight on Earth of this mass, whatever gravity is here.
    signal("inertia/weight-lbs", Unit("lbf", POUND), V::Mass),
    signal("inertia/ixx-slugs_ft2", SLUG_FT2, V::InertiaXx),
    signal("inertia/iyy-slugs_ft2", SLUG_FT2, V::InertiaYy),
    signal("inertia/izz-slugs_ft2", SLUG_FT2, V::InertiaZz),
    signal("inertia/ixy-slugs_ft2", SLUG_FT2, V::InertiaXy),
    signal("inertia/ixz-slugs_ft2", SLUG_FT2, V::InertiaXz).against(),
    signal("inertia/iyz-slugs_ft2", SLUG_FT2, V::InertiaYz).against(),
    signal("inertia/cg-x-in", INCH, V::CenterX),
    signal("inertia/cg-y-in", INCH, V::CenterY),
    signal("inertia/cg-z-in", INCH, V::CenterZ),
    signal("accelerations/gravity-ft_sec2", FPS2, V::Gravity),
    signal("accelerations/udot-ft_sec2", FPS2, V::VelocityRateX),
    signal("accelerations/vdot-ft_sec2", FPS2, V::VelocityRateY).against(),
    signal("accelerations/wdot-ft_sec2", FPS2, V::VelocityRateZ).against(),
    signal("accelerations/pdot-rad_sec2", RAD_S2, V::AngularAccelerationX),
    signal("accelerations/qdot-rad_sec2", RAD_S2, V::AngularAccelerationY).against(),
    signal("accelerations/rdot-rad_sec2", RAD_S2, V::AngularAccelerationZ).against(),
    signal("accelerations/pidot-rad_sec2", RAD_S2, V::AngularAccelerationX),
    signal("accelerations/qidot-rad_sec2", RAD_S2, V::AngularAccelerationY).against(),
    signal("accelerations/ridot-rad_sec2", RAD_S2, V::AngularAccelerationZ).against(),
    signal("accelerations/Nx", GEE, V::SpecificForceX),
    signal("accelerations/Ny", GEE, V::SpecificForceY).against(),
    signal("accelerations/Nz", GEE, V::SpecificForceZ),
    signal("accelerations/a-pilot-x-ft_sec2", FPS2, V::PilotForceX),
    signal("accelerations/a-pilot-y-ft_sec2", FPS2, V::PilotForceY).against(),
    signal("accelerations/a-pilot-z-ft_sec2", FPS2, V::PilotForceZ).against(),
    signal("accelerations/n-pilot-x-norm", GEE, V::PilotForceX),
    signal("accelerations/n-pilot-y-norm", GEE, V::PilotForceY).against(),
    signal("accelerations/n-pilot-z-norm", GEE, V::PilotForceZ).against(),
    signal("forces/fbx-prop-lbs", LBF, V::EngineForceX),
    signal("forces/fby-prop-lbs", LBF, V::EngineForceY).against(),
    signal("forces/fbz-prop-lbs", LBF, V::EngineForceZ).against(),
    signal("moments/l-prop-lbsft", LBF_FT, V::EngineTorqueX),
    signal("moments/m-prop-lbsft", LBF_FT, V::EngineTorqueY).against(),
    signal("moments/n-prop-lbsft", LBF_FT, V::EngineTorqueZ).against(),
    signal("forces/fbx-aero-lbs", LBF, V::AeroForceX),
    signal("forces/fby-aero-lbs", LBF, V::AeroForceY).against(),
    signal("forces/fbz-aero-lbs", LBF, V::AeroForceZ).against(),
    signal("moments/l-aero-lbsft", LBF_FT, V::AeroTorqueX),
    signal("moments/m-aero-lbsft", LBF_FT, V::AeroTorqueY).against(),
    signal("moments/n-aero-lbsft", LBF_FT, V::AeroTorqueZ).against(),
    signal("forces/fwx-aero-lbs", LBF, V::Drag),
    signal("forces/fwy-aero-lbs", LBF, V::SideForce),
    signal("forces/fwz-aero-lbs", LBF, V::Lift),
    signal("forces/fsx-aero-lbs", LBF, V::StabilityForceX).against(),
    signal("forces/fsy-aero-lbs", LBF, V::AeroForceY).against(),
    signal("forces/fsz-aero-lbs", LBF, V::StabilityForceZ),
    signal("moments/roll-stab-aero-lbsft", LBF_FT, V::StabilityTorqueX),
    signal("moments/pitch-stab-aero-lbsft", LBF_FT, V::AeroTorqueY).against(),
    signal("moments/yaw-stab-aero-lbsft", LBF_FT, V::StabilityTorqueZ).against(),
    signal("moments/roll-wind-aero-lbsft", LBF_FT, V::WindTorqueX),
    signal("moments/pitch-wind-aero-lbsft", LBF_FT, V::WindTorqueY).against(),
    signal("moments/yaw-wind-aero-lbsft", LBF_FT, V::WindTorqueZ).against(),
    signal("forces/lod-norm", ONE, V::LiftToDrag),
    signal("forces/load-factor", ONE, V::LiftPerWeight),
    signal("forces/fbx-gear-lbs", LBF, V::GroundForceX),
    signal("forces/fby-gear-lbs", LBF, V::GroundForceY).against(),
    signal("forces/fbz-gear-lbs", LBF, V::GroundForceZ).against(),
    signal("moments/l-gear-lbsft", LBF_FT, V::GroundTorqueX),
    signal("moments/m-gear-lbsft", LBF_FT, V::GroundTorqueY).against(),
    signal("moments/n-gear-lbsft", LBF_FT, V::GroundTorqueZ).against(),
    signal("gear/wow", ONE, V::WeightOnWheels),
    signal("forces/fbx-external-lbs", LBF, V::ExternalForceX),
    signal("forces/fby-external-lbs", LBF, V::ExternalForceY).against(),
    signal("forces/fbz-external-lbs", LBF, V::ExternalForceZ).against(),
    signal("moments/l-external-lbsft", LBF_FT, V::ExternalTorqueX),
    signal("moments/m-external-lbsft", LBF_FT, V::ExternalTorqueY).against(),
    signal("moments/n-external-lbsft", LBF_FT, V::ExternalTorqueZ).against(),
    signal("forces/fbx-weight-lbs", LBF, V::WeightX),
    signal("forces/fby-weight-lbs", LBF, V::WeightY).against(),
    signal("forces/fbz-weight-lbs", LBF, V::WeightZ).against(),
    signal("forces/fbx-total-lbs", LBF, V::TotalForceX),
    signal("forces/fby-total-lbs", LBF, V::TotalForceY).against(),
    signal("forces/fbz-total-lbs", LBF, V::TotalForceZ).against(),
    signal("moments/l-total-lbsft", LBF_FT, V::TotalTorqueX),
    signal("moments/m-total-lbsft", LBF_FT, V::TotalTorqueY).against(),
    signal("moments/n-total-lbsft", LBF_FT, V::TotalTorqueZ).against(),
    stored("metrics/Sw-sqft", SQFT, "metrics/wing-area", "m2"),
    stored("metrics/aero-rp-x-in", INCH, "metrics/aero-reference-x", "m"),
    stored("metrics/aero-rp-y-in", INCH, "metrics/aero-reference-y", "m"),
    stored("metrics/aero-rp-z-in", INCH, "metrics/aero-reference-z", "m"),
    metric("metrics/iw-rad", RAD, |g| g.incidence),
    metric("metrics/iw-deg", DEG, |g| g.incidence),
    metric("metrics/bw-ft", FT, |g| g.span),
    metric("metrics/cbarw-ft", FT, |g| g.chord),
    metric("metrics/Sh-sqft", SQFT, |g| g.tail_area),
    metric("metrics/lh-ft", FT, |g| g.tail_arm),
    metric("metrics/lh-norm", ONE, |g| share_of(g.tail_arm, g.chord)),
    metric("metrics/vbarh-norm", ONE, |g| {
        share_of(g.tail_arm * g.tail_area, g.chord * g.wing_area)
    }),
    metric("metrics/Sv-sqft", SQFT, |g| g.fin_area),
    metric("metrics/lv-ft", FT, |g| g.fin_arm),
    metric("metrics/lv-norm", ONE, |g| share_of(g.fin_arm, g.chord)),
    metric("metrics/vbarv-norm", ONE, |g| share_of(g.fin_arm * g.fin_area, g.span * g.wing_area)),
    metric("metrics/eyepoint-x-in", INCH, |g| g.eye_point.x),
    metric("metrics/eyepoint-y-in", INCH, |g| g.eye_point.y),
    metric("metrics/eyepoint-z-in", INCH, |g| g.eye_point.z),
    metric("metrics/visualrefpoint-x-in", INCH, |g| g.visual_point.x),
    metric("metrics/visualrefpoint-y-in", INCH, |g| g.visual_point.y),
    metric("metrics/visualrefpoint-z-in", INCH, |g| g.visual_point.z),
    share("fcs/aileron-cmd-norm"),
    share("fcs/elevator-cmd-norm"),
    share("fcs/rudder-cmd-norm"),
    share("fcs/flap-cmd-norm"),
    share("fcs/speedbrake-cmd-norm"),
    share("fcs/spoiler-cmd-norm"),
    share("fcs/pitch-trim-cmd-norm"),
    share("fcs/roll-trim-cmd-norm"),
    share("fcs/yaw-trim-cmd-norm"),
    share("fcs/steer-cmd-norm"),
    share("fcs/left-brake-cmd-norm"),
    share("fcs/right-brake-cmd-norm"),
    share("fcs/center-brake-cmd-norm"),
    share("fcs/wing-fold-pos-norm"),
    stored("fcs/left-aileron-pos-rad", RAD, "fcs/left-aileron-angle", "rad"),
    stored("fcs/left-aileron-pos-deg", DEG, "fcs/left-aileron-angle", "rad"),
    stored("fcs/mag-left-aileron-pos-rad", RAD, "fcs/left-aileron-angle", "rad").magnitude(),
    share("fcs/left-aileron-pos-norm"),
    stored("fcs/right-aileron-pos-rad", RAD, "fcs/right-aileron-angle", "rad"),
    stored("fcs/right-aileron-pos-deg", DEG, "fcs/right-aileron-angle", "rad"),
    stored("fcs/mag-right-aileron-pos-rad", RAD, "fcs/right-aileron-angle", "rad").magnitude(),
    share("fcs/right-aileron-pos-norm"),
    stored("fcs/elevator-pos-rad", RAD, "fcs/elevator-angle", "rad"),
    stored("fcs/elevator-pos-deg", DEG, "fcs/elevator-angle", "rad"),
    stored("fcs/mag-elevator-pos-rad", RAD, "fcs/elevator-angle", "rad").magnitude(),
    share("fcs/elevator-pos-norm"),
    stored("fcs/rudder-pos-rad", RAD, "fcs/rudder-angle", "rad"),
    stored("fcs/rudder-pos-deg", DEG, "fcs/rudder-angle", "rad"),
    stored("fcs/mag-rudder-pos-rad", RAD, "fcs/rudder-angle", "rad").magnitude(),
    share("fcs/rudder-pos-norm"),
    stored("fcs/flap-pos-rad", RAD, "fcs/flap-angle", "rad"),
    stored("fcs/flap-pos-deg", DEG, "fcs/flap-angle", "rad"),
    share("fcs/flap-pos-norm"),
    stored("fcs/speedbrake-pos-rad", RAD, "fcs/speedbrake-angle", "rad"),
    stored("fcs/speedbrake-pos-deg", DEG, "fcs/speedbrake-angle", "rad"),
    stored("fcs/mag-speedbrake-pos-rad", RAD, "fcs/speedbrake-angle", "rad").magnitude(),
    share("fcs/speedbrake-pos-norm"),
    stored("fcs/spoiler-pos-rad", RAD, "fcs/spoiler-angle", "rad"),
    stored("fcs/spoiler-pos-deg", DEG, "fcs/spoiler-angle", "rad"),
    stored("fcs/mag-spoiler-pos-rad", RAD, "fcs/spoiler-angle", "rad").magnitude(),
    share("fcs/spoiler-pos-norm"),
    share("gear/gear-cmd-norm").starting_at(1.0),
    share("gear/gear-pos-norm").starting_at(1.0),
    share("gear/tailhook-pos-norm"),
    share("ground/solid").starting_at(1.0),
    share("ground/bumpiness"),
    share("ground/rolling_friction-factor").starting_at(1.0),
    share("ground/static-friction-factor").starting_at(1.0),
    // JSBSim starts with the largest number there is, which f32 does not have.
    stored("ground/maximum-force-lbs", LBF, "ground/greatest_force", "N").starting_at(1e30),
];

impl Name {
    /// Only the size of a stored number, which can only be read.
    const fn magnitude(self) -> Self {
        Self { is_writable: false, ..self.size() }
    }

    const fn starting_at(self, start: f64) -> Self {
        match self.behind {
            Behind::Stored(key, unit, _) => {
                Self { behind: Behind::Stored(key, unit, start), ..self }
            }
            _ => self,
        }
    }
}

/// Zero if there is nothing to divide by.
fn share_of(value: f64, whole: f64) -> f64 {
    if whole == 0.0 { 0.0 } else { value / whole }
}

/// Names that JSBSim has and that this engine does not answer to yet: how they begin, and
/// the change that brings them. The first that fits counts.
const LATER: &[(&str, &str)] = &[
    ("position/", "add-planet-model"),
    ("velocities/", "add-planet-model"),
    ("orbital/", "add-planet-model"),
    ("inertial/", "add-planet-model"),
    ("metrics/terrain-radius", "add-planet-model"),
    // These have the axes of the stars.
    ("accelerations/uidot-", "add-planet-model"),
    ("accelerations/vidot-", "add-planet-model"),
    ("accelerations/widot-", "add-planet-model"),
    // The seed of the turbulence there. Here a run has one seed for everything.
    ("atmosphere/randomseed", "add-scripts-and-outputs"),
    ("fcs/throttle-", "add-engine-library"),
    ("fcs/mixture-", "add-engine-library"),
    ("fcs/advance-", "add-engine-library"),
    ("fcs/feather-", "add-engine-library"),
    ("propulsion/", "add-engine-library"),
    ("forces/fbx-buoyancy-lbs", "add-lighter-than-air"),
    ("forces/fby-buoyancy-lbs", "add-lighter-than-air"),
    ("forces/fbz-buoyancy-lbs", "add-lighter-than-air"),
    ("moments/l-buoyancy-lbsft", "add-lighter-than-air"),
    ("moments/m-buoyancy-lbsft", "add-lighter-than-air"),
    ("moments/n-buoyancy-lbsft", "add-lighter-than-air"),
    ("buoyant_forces/", "add-lighter-than-air"),
    ("inertia/", "add-engine-library"),
    ("forces/hold-down", "add-scripts-and-outputs"),
    ("simulation/", "add-scripts-and-outputs"),
    ("ic/", "add-scripts-and-outputs"),
];

/// The change that brings a name of JSBSim, if it is one that is known to be missing.
pub(super) fn later(name: &str) -> Option<&'static str> {
    LATER.iter().find(|(start, _)| name.starts_with(start)).map(|(_, change)| *change)
}

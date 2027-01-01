//! Electric motors with propellers, as `docs/notes/jsbsim-electric.md` describes them. Other
//! engines are not simulated yet.

use rustaerial_math::Vec3;
use rustaerial_model::aircraft::EngineSpec;

use super::read::{contents, first, location, measure, number};
use super::units::Quantity;
use super::{Compiler, ground, table};
use crate::document::Element;
use crate::report::Report;

/// What brings the other engines, and what burns in them.
const CHANGE: &str = "add-engine-library";

/// The smallest inertia of a propeller, 1e-6 slug ft2. JSBSim takes this for smaller ones.
const LEAST_INERTIA: f64 = 1e-6 * super::POUND_FORCE * super::FOOT;

/// Parts of engines and propellers that only say something, or that matter to other kinds.
const QUIET: [&str; 7] =
    ["documentation", "description", "numblades", "constspeed", "feed", "minpitch", "maxpitch"];

/// Reads the engines, and gives names to their values. This comes before all functions, because
/// they can use them.
pub(super) fn read(section: Element<'_>, compiler: &mut Compiler<'_>) {
    let parts = contents(section);
    if parts.is_empty() && section.value("file").is_none() {
        return;
    }
    let engines: Vec<_> = parts.iter().filter(|part| part.name() == "engine").copied().collect();
    if !engines.iter().any(|engine| motor_of(*engine).is_some()) {
        compiler.report.warn(section, format!("this is not simulated yet; {CHANGE} brings it"));
        return;
    }
    for (number, element) in engines.into_iter().enumerate() {
        let Some(motor) = motor_of(element) else {
            let text = format!("this engine is not simulated yet; {CHANGE} brings it");
            compiler.report.warn(element, text);
            continue;
        };
        if let Some(engine) = engine(number, element, motor, compiler) {
            compiler.aircraft.add_engine(engine);
        }
    }
    for part in parts {
        match part.name() {
            "engine" | "property" | "documentation" | "description" => {}
            "tank" => {
                let text = format!("its contents never get less so far; {CHANGE} changes that");
                compiler.report.warn(part, text);
            }
            _ => {
                let text = format!("this is not simulated yet; {CHANGE} brings it");
                compiler.report.warn(part, text);
            }
        }
    }
}

/// The motor of an engine, if it is one that is simulated.
fn motor_of(engine: Element<'_>) -> Option<Element<'_>> {
    first(&contents(engine), "brushless_dc_motor")
}

/// Reads an engine. `None` if it is wrong or not simulated, which is reported.
fn engine(
    number: usize,
    element: Element<'_>,
    motor: Element<'_>,
    compiler: &mut Compiler<'_>,
) -> Option<EngineSpec> {
    let report = &mut *compiler.report;
    let parts: Vec<_> = motor.children().collect();
    let mut of_motor = |name: &str, is_above_zero: bool| {
        let Some(part) = first(&parts, name) else {
            report.error(motor, format!("the motor needs a <{name}>"));
            return None;
        };
        let value = self::number(part, report)?;
        if value < 0.0 || is_above_zero && value == 0.0 {
            let limit = if is_above_zero { "above 0" } else { "at least 0" };
            report.error(part, format!("it must be {limit}, not {value}"));
            return None;
        }
        Some(value)
    };
    let speed_constant = of_motor("velocityconstant", true);
    let resistance = of_motor("coilresistance", true);
    let no_load_current = of_motor("noloadcurrent", false);
    let voltage = of_motor("maxvolts", false);
    let known = ["velocityconstant", "coilresistance", "noloadcurrent", "maxvolts"];
    for part in parts.iter().filter(|part| !known.contains(&part.name())) {
        unknown(*part, "motor", report);
    }

    let Some(thruster) = first(&contents(element), "thruster") else {
        report.error(element, "the engine needs a <thruster>");
        return None;
    };
    let in_thruster = contents(thruster);
    let Some(propeller) = first(&in_thruster, "propeller") else {
        // A file that is missing got a warning before.
        let text = format!(
            "only a <propeller> can be on this motor so far, so the engine has no effect; \
             {CHANGE} brings others"
        );
        report.warn(thruster, text);
        return None;
    };
    let place = first(&in_thruster, "location");
    if place.is_none() {
        report.warn(thruster, "without a <location>, it is at the origin of the drawing");
    }
    let place = place.map_or_default(|part| location(part, report));
    let turned = first(&in_thruster, "orient").map_or_default(|part| ground::angles(part, report));
    let shaft = ground::attitude(turned) * Vec3::new(1.0, 0.0, 0.0);
    let sense = first(&in_thruster, "sense").map_or(Some(1.0), |part| self::number(part, report));
    if let Some(part) = first(&in_thruster, "p_factor")
        && self::number(part, report)? != 0.0
    {
        later(part, report);
    }
    let known = ["propeller", "location", "orient", "sense", "p_factor", "pointing"];
    for part in in_thruster.iter().filter(|part| !known.contains(&part.name())) {
        unknown(*part, "thruster", report);
    }

    let Propeller { diameter, inertia, gear, factors, tables, is_gyro_reversed } =
        read_propeller(propeller, compiler)?;
    Some(EngineSpec {
        number,
        place,
        shaft,
        voltage: voltage?,
        // From revolutions in a minute.
        speed_constant: speed_constant? * std::f64::consts::PI / 30.0,
        resistance: resistance?,
        no_load_current: no_load_current?,
        gear,
        diameter,
        inertia,
        is_clockwise: sense? >= 0.0,
        is_gyro_reversed,
        tables,
        factors,
    })
}

/// What belongs to the propeller in an [`EngineSpec`].
struct Propeller {
    diameter: f64,
    inertia: f64,
    gear: f64,
    factors: [f64; 2],
    tables: [u32; 2],
    is_gyro_reversed: bool,
}

fn read_propeller(element: Element<'_>, compiler: &mut Compiler<'_>) -> Option<Propeller> {
    let report = &mut *compiler.report;
    let parts: Vec<_> = element.children().collect();
    let value = |name: &str, otherwise: f64, report: &mut Report| {
        first(&parts, name).map_or(Some(otherwise), |part| number(part, report))
    };
    let pitch = [value("minpitch", 0.0, report)?, value("maxpitch", 0.0, report)?];
    if pitch[0] != pitch[1] {
        let text = format!(
            "blades that turn in the hub are not simulated yet, so the engine has no effect; \
             {CHANGE} brings them"
        );
        report.warn(element, text);
        return None;
    }
    let mut size = |name: &str, quantity| {
        let Some(part) = first(&parts, name) else {
            report.error(element, format!("the propeller needs <{name}>"));
            return None;
        };
        let size = measure(part, quantity, report)?;
        if size <= 0.0 {
            report.error(part, format!("it must be above 0, not {size}"));
            return None;
        }
        Some(size)
    };
    let (diameter, inertia) = (size("diameter", Quantity::Length), size("ixx", Quantity::Inertia));
    let gear = value("gearratio", 1.0, report)?;
    if gear <= 0.0 {
        report.error(element, format!("its <gearratio> must be above 0, not {gear}"));
        return None;
    }
    let factors = [value("ct_factor", 1.0, report)?, value("cp_factor", 1.0, report)?];

    let mut found = [None, None];
    for part in &parts {
        let name = part.value("name").map_or("", str::trim);
        match (part.name(), name) {
            ("table", "C_THRUST" | "C_POWER") => {
                let data: Vec<_> = part.children_named("tableData").collect();
                let [data] = *data else {
                    report.error(*part, "the table needs one <tableData>");
                    return None;
                };
                let layer = table::layer(data, report)?;
                if !layer.columns.is_empty() {
                    let text = "fixed blades need a table with two numbers in each line: the \
                                advance ratio and the coefficient";
                    report.error(data, text);
                    return None;
                }
                let table = compiler.aircraft.tables.add(vec![layer]);
                found[usize::from(name == "C_POWER")] = Some(table);
            }
            ("table", "CT_MACH" | "CP_MACH" | "CT_RPM_FACTOR" | "CP_RPM_FACTOR") => {
                later(*part, report);
            }
            ("ixx" | "diameter" | "gearratio" | "ct_factor" | "cp_factor", _) => {}
            _ => unknown(*part, "propeller", report),
        }
    }
    let [Some(thrust), Some(power)] = found else {
        report.error(element, "the propeller needs the tables C_THRUST and C_POWER");
        return None;
    };
    let version = element.value("version").and_then(|version| version.trim().parse::<f64>().ok());
    Some(Propeller {
        diameter: diameter?,
        inertia: inertia?.max(LEAST_INERTIA),
        gear,
        factors,
        tables: [thrust, power],
        is_gyro_reversed: version.is_none_or(|version| version <= 1.0),
    })
}

fn later(element: Element<'_>, report: &mut Report) {
    report.warn(element, format!("this has no effect yet; {CHANGE} brings it"));
}

fn unknown(element: Element<'_>, around: &str, report: &mut Report) {
    if !QUIET.contains(&element.name()) {
        report.warn(element, format!("a {around} does not have this, so it has no effect"));
    }
}

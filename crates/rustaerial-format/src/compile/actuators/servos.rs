//! `pid`, `orientation`, `dcmotor` and `adhesion`, and the `general` actuators of these types.
//!
//! What each way to write them decides is that of `mjs_setToPID`, `mjs_setToOrientation`,
//! `mjs_setToDCMotor` and `mjs_setToAdhesion` in MuJoCo 4.2.0, and the checks are those of
//! `mjCActuator::Compile`, see THIRD-PARTY.md.

use rustaerial_model::{
    ActuatorSpec, Bristles, DcMotor, Heat, Inputs, Law, Orientation, Pid, Range, TargetSpec,
};

use super::{Control, Flow, Limits, Shape, check_input, first};
use crate::document::Element;
use crate::report::Report;
use crate::value::Layers;

/// Reads some numbers of a list, and gives how many there were.
fn part_of<const N: usize>(
    layers: &Layers<'_>,
    name: &str,
    otherwise: [f64; N],
    report: &mut Report,
) -> ([f64; N], usize) {
    let given: [f64; N] = layers.some_numbers(name, [f64::NAN; N], report);
    let count = given.iter().take_while(|number| !number.is_nan()).count();
    (std::array::from_fn(|at| if at < count { given[at] } else { otherwise[at] }), count)
}

impl<'a> Control<'a> {
    /// Takes over the controller of a class. What an element does not give comes from there.
    pub(super) fn set_servo(
        &mut self,
        tag: &str,
        source: &Self,
        element: Element<'a>,
        report: &mut Report,
    ) {
        let layers = Layers::only(element);
        self.input = source.input;
        if let Some(input) = element.value("input") {
            self.input = if check_input(input, element, report) { input } else { "" };
        }
        match tag {
            "pid" => self.set_pid(source, element, &layers, report),
            "orientation" => {
                let gain = layers.number("kp", report).unwrap_or(source.gain[0]);
                self.gain = first(gain);
                self.gain_shape = Shape::Orientation;
                self.bias_shape = Shape::Orientation;
                (self.bias[1], self.bias[2]) = (-gain, source.bias[2]);
                self.set_damping(element, &layers, report);
            }
            "dcmotor" => {
                if let Err(problem) = self.set_motor(source, &layers, report) {
                    report.error(element, problem);
                }
            }
            _ => {
                let gain = layers.number("gain", report).unwrap_or(source.gain[0]);
                self.gain = first(gain);
                self.input = "";
                self.inputs.limited = Some(true);
                if gain < 0.0 {
                    report.error_at(element, "gain", "'gain' must not be negative");
                }
                if self.inputs.values.iter().any(|&value| value < 0.0) {
                    let text = "the control value of adhesion must not be negative";
                    report.error_at(element, "ctrlrange", text);
                }
            }
        }
    }

    /// `kv` or `dampratio`, which is positive then.
    fn set_damping(&mut self, element: Element<'_>, layers: &Layers<'_>, report: &mut Report) {
        let damping = layers.number("kv", report);
        let ratio = layers.number("dampratio", report);
        if damping.is_some() && ratio.is_some() {
            let text = "only one of 'kv' and 'dampratio' can give the damping";
            report.error_at(element, "dampratio", text);
        }
        for (name, value) in [("kv", damping), ("dampratio", ratio)] {
            if value.is_some_and(|value| value < 0.0) {
                report.error_at(element, name, format!("'{name}' must not be negative"));
            }
        }
        if let Some(value) = damping.map(|damping| -damping).or(ratio) {
            self.bias[2] = value;
        }
    }

    fn set_pid(
        &mut self,
        source: &Self,
        element: Element<'_>,
        layers: &Layers<'_>,
        report: &mut Report,
    ) {
        let mut number = |name: &str, otherwise: f64| {
            let given = layers.number(name, report);
            (given.unwrap_or(otherwise), given.is_some())
        };
        let (gain, _) = number("kp", -source.bias[1]);
        let (integral, _) = number("ki", source.gain[0]);
        let (most, _) = number("imax", source.time[0]);
        let (slew, _) = number("slewmax", source.time[1]);
        let (part, has_part) = number("inheritrange", source.inherited_range);
        let given = layers.numbers("posrange", report);
        self.inputs.values = given.unwrap_or(self.inputs.values);

        self.gain_shape = Shape::Pid;
        self.bias_shape = Shape::Affine;
        self.gain = first(integral);
        self.time = first(if integral == 0.0 { 0.0 } else { most });
        self.time[1] = slew;
        (self.bias[1], self.bias[2]) = (-gain, source.bias[2]);
        if integral != 0.0 || slew != 0.0 {
            self.flow = Flow::Pid;
        }
        self.set_damping(element, layers, report);

        self.inherited_range = part;
        let has_range = given.is_some() || element.attribute("ctrlrange").is_some();
        if has_range && !has_part {
            self.inherited_range = 0.0;
        } else if has_part && part > 0.0 && !has_range {
            self.inputs.values = [0.0; 2];
        }
        if self.inherited_range > 0.0 && self.inputs.values != [0.0; 2] {
            let text = "only one of 'posrange' and 'inheritrange' can give the range";
            report.error_at(element, "inheritrange", text);
        }
    }

    /// The constants of a motor, some of which follow from others.
    fn set_motor(
        &mut self,
        source: &Self,
        layers: &Layers<'_>,
        report: &mut Report,
    ) -> Result<(), &'static str> {
        let (g, b, d) = (source.gain, source.bias, source.time);
        let ([torque, voltage], _) = part_of(layers, "motorconst", [g[1], 0.0], report);
        let mut resistance = layers.number("resistance", report).unwrap_or(g[0]);
        let (nominal, _) = part_of(layers, "nominal", [0.0; 3], report);
        let [lower, upper] = source.force.values;
        let is_same = source.force.limited == Some(true) && upper > 0.0 && lower == -upper;
        let most = if is_same { upper } else { 0.0 };
        let (saturation, count) = part_of(layers, "saturation", [most, 0.0, d[1]], report);
        if count > 0 {
            self.force = Limits::default();
        }
        let ([inductance, mut time], count) = part_of(layers, "inductance", [0.0, d[0]], report);
        if count == 1 {
            time = 0.0;
        }
        let (cogging, _) = part_of(layers, "cogging", [b[0], b[1], b[2]], report);
        let standard = [g[4], g[5], g[6], d[7], d[8], g[7]];
        let (controller, _) = part_of(layers, "controller", standard, report);
        let standard = [d[2], d[3], 0.0, g[2], g[3], d[4]];
        let (thermal, _) = part_of(layers, "thermal", standard, report);
        let (friction, _) = part_of(layers, "lugre", [d[5], d[6], b[3], b[4], b[5]], report);

        self.gain_shape = Shape::DcMotor;
        self.bias_shape = Shape::DcMotor;
        self.flow = Flow::DcMotor;
        self.acts_early = true;
        self.activation = Limits { limited: Some(false), ..self.activation };
        (self.gain, self.time) = ([0.0; 10], [0.0; 10]);

        if torque < 0.0 || voltage < 0.0 {
            return Err("the numbers of 'motorconst' must not be negative");
        }
        let back = back_voltage(voltage, resistance, nominal, self.damping);
        let constant = match (torque > 0.0, back > 0.0) {
            (true, true) => (torque * back).sqrt(),
            (true, false) => torque,
            _ => back,
        };
        let [volt, stall, _] = nominal;
        if resistance == 0.0 && volt > 0.0 && stall > 0.0 && constant > 0.0 {
            resistance = constant * volt / stall;
        }
        if constant <= 0.0 && self.input != "none" {
            return Err("it needs 'motorconst' or 'nominal', unless 'input' is 'none'");
        }
        if resistance <= 0.0 {
            return Err("it needs a 'resistance' above zero, or 'nominal'");
        }
        let [torque, current, rate] = saturation;
        if torque > 0.0 || current > 0.0 {
            if torque == 0.0 && constant <= 0.0 {
                return Err("a limit of the current needs 'motorconst' or 'nominal'");
            }
            let most = if torque == 0.0 { constant * current } else { torque };
            self.force = Limits { values: [-most, most], limited: Some(true) };
        }
        if inductance < 0.0 || time < 0.0 {
            return Err("the numbers of 'inductance' must not be negative");
        }
        let time = if inductance > 0.0 { inductance / resistance } else { time };

        let [gain, integral, damping, slew, integral_limit, voltage_limit] = controller;
        let [mut cooling, mut capacity, cooling_time, coefficient, reference, ambient] = thermal;
        let is_warm = cooling > 0.0 || capacity > 0.0 || cooling_time > 0.0;
        if is_warm {
            // Two of them give the third one.
            if cooling_time > 0.0 && cooling > 0.0 {
                capacity = cooling_time / cooling;
            } else if cooling_time > 0.0 && capacity > 0.0 && cooling == 0.0 {
                cooling = cooling_time / capacity;
            }
            if cooling <= 0.0 || capacity <= 0.0 {
                return Err("'thermal' needs two of its first three numbers above zero");
            }
            self.time[2..5].copy_from_slice(&[cooling, capacity, ambient]);
            self.gain[2..4].copy_from_slice(&[coefficient, reference]);
        }
        let voltage_limit = voltage_limit.max(0.0);
        (self.gain[0], self.gain[1]) = (resistance, constant);
        self.gain[4..8].copy_from_slice(&[gain, integral, damping, voltage_limit]);
        (self.time[0], self.time[1]) = (time, rate.max(0.0));
        self.time[7..9].copy_from_slice(&[slew, integral_limit]);
        self.bias[..3].copy_from_slice(&cogging);
        let [stiffness, bristles, sliding, holding, speed] = friction;
        if stiffness > 0.0 {
            self.time[5..7].copy_from_slice(&[stiffness, bristles]);
            self.bias[3..6].copy_from_slice(&[sliding, holding, speed]);
        }
        Ok(())
    }

    /// The controller or motor that these values make, or what is wrong with them.
    pub(super) fn law(&self, spec: &ActuatorSpec) -> Result<Law<f64>, &'static str> {
        let has_input =
            |names: &[&str]| self.input.split_ascii_whitespace().all(|part| names.contains(&part));
        match (self.gain_shape, self.bias_shape, self.flow) {
            (Shape::Orientation, Shape::Orientation, flow) => {
                self.check_orientation(spec, flow)?;
                Ok(Law::Orientation(Orientation {
                    takes_quaternion: self.input == "quat",
                    is_integrated: flow == Flow::Integrator,
                }))
            }
            (Shape::Orientation, ..) | (_, Shape::Orientation, _) => {
                Err("'gaintype' and 'biastype' must both be 'so3', or none of them")
            }
            (Shape::Pid, _, _) => {
                if !has_input(&["pos", "vel", "ff"]) {
                    return Err(
                        "the 'input' of a controller must be some of 'pos', 'vel' and 'ff'",
                    );
                }
                self.pid(spec, inputs(self.input, "pos vel")).map(Law::Pid)
            }
            (_, _, Flow::Pid) => Err("'dyntype' can only be 'pid' together with 'gaintype'"),
            (Shape::DcMotor, Shape::DcMotor, Flow::DcMotor) => {
                if self.input != "none" && !has_input(&["pos", "vel", "ff", "voltage"]) {
                    return Err("the 'input' of a motor must be 'none' or some of 'pos', 'vel', \
                                'ff' and 'voltage'");
                }
                let motor = self.motor(inputs(self.input, "voltage"))?;
                Ok(Law::DcMotor(motor))
            }
            (Shape::DcMotor, ..) | (_, Shape::DcMotor, _) | (.., Flow::DcMotor) => {
                Err("'gaintype', 'biastype' and 'dyntype' must all be 'dcmotor', or none of them")
            }
            _ => Ok(Law::Affine),
        }
    }

    fn check_orientation(&self, spec: &ActuatorSpec, flow: Flow) -> Result<(), &'static str> {
        if !matches!(flow, Flow::Direct | Flow::Integrator) {
            return Err("with 'so3', 'dyntype' must be 'none' or 'integrator'");
        }
        if self.gain[0] != -self.bias[1] {
            return Err(
                "with 'so3', the first number of 'gainprm' must be minus the second one of \
                        'biasprm'",
            );
        }
        if !matches!(self.input, "" | "expmap" | "quat") {
            return Err("the 'input' of an attitude must be 'expmap' or 'quat'");
        }
        if self.input == "quat" && flow != Flow::Direct {
            return Err("with the input 'quat', 'dyntype' must be 'none'");
        }
        if flow == Flow::Integrator && self.activations > 0 && self.activations != 3 {
            return Err("with 'so3' and an integrator, 'actdim' must be 3");
        }
        if spec.force_range.is_some_and(|range| range.lower != 0.0) {
            return Err(
                "the first number of 'forcerange' must be 0, because it limits the length \
                        of the torque",
            );
        }
        Ok(())
    }

    fn pid(&self, spec: &ActuatorSpec, inputs: Inputs) -> Result<Pid<f64>, &'static str> {
        if self.bias_shape != Shape::Affine {
            return Err("with 'gaintype' 'pid', 'biastype' must be 'affine'");
        }
        if matches!(spec.target, TargetSpec::Body(_)) {
            return Err("a controller cannot act on 'body'");
        }
        let range = |[lower, upper]: [f64; 2]| (lower < upper).then_some(Range { lower, upper });
        let pid = Pid {
            inputs,
            velocity_range: range(self.velocities),
            input_force_range: range(self.input_forces),
            ..Pid::default()
        };
        let [integral, ..] = self.gain;
        match self.flow {
            Flow::Direct if integral != 0.0 => {
                Err("an integral needs 'dyntype' 'pid', because it is an activation")
            }
            Flow::Direct => Ok(pid),
            Flow::Pid => {
                let [most, slew, ..] = self.time;
                if most < 0.0 || slew < 0.0 {
                    return Err("the limits of the integral and of the slew rate must not be \
                                negative");
                }
                let states = i32::from(slew > 0.0) + i32::from(integral > 0.0);
                if states == 0 {
                    return Err("'ki' or 'slewmax' must be above zero, or both zero");
                }
                if self.activations > 0 && self.activations != states {
                    return Err("'actdim' must be the number of states of the controller");
                }
                if !inputs.position {
                    return Err("an integral and a slew rate need 'pos' in 'input'");
                }
                let (integral_gain, integral_limit, slew_rate) = (integral, most, slew);
                Ok(Pid { integral_gain, integral_limit, slew_rate, ..pid })
            }
            _ => Err("with 'gaintype' 'pid', 'dyntype' must be 'none' or 'pid'"),
        }
    }

    fn motor(&self, inputs: Inputs) -> Result<DcMotor<f64>, &'static str> {
        let (g, b, d) = (self.gain, self.bias, self.time);
        let has_controller = inputs.position || inputs.velocity || inputs.force;
        if has_controller && g[1] <= 0.0 {
            return Err("the controller of a motor needs a motor constant above zero");
        }
        if !has_controller && (g[4..7] != [0.0; 3] || d[7] > 0.0) {
            return Err("the controller of a motor needs 'pos', 'vel' or 'ff' in 'input'");
        }
        if g[5] > 0.0 && !inputs.position {
            return Err("the integral of a motor needs 'pos' in 'input'");
        }
        if !self.acts_early {
            return Err("with 'dcmotor', 'actearly' must be true");
        }
        let motor = DcMotor {
            inputs,
            resistance: g[0],
            constant: g[1],
            controller: [g[4], g[5], g[6]],
            voltage_limit: g[7],
            slew_rate: d[7],
            integral_limit: d[8],
            electrical_time: d[0],
            current_rate: d[1],
            heat: Heat {
                resistance: d[2],
                capacity: d[3],
                coefficient: g[2],
                reference: g[3],
                ambient: d[4],
            },
            cogging: [b[0], b[1], b[2]],
            friction: Bristles {
                stiffness: d[5],
                damping: d[6],
                sliding: b[3],
                static_friction: b[4],
                speed: b[5],
            },
        };
        let states = Law::DcMotor(motor).activation_count();
        if self.activations >= 0 && usize::try_from(self.activations) != Ok(states) {
            return Err("'actdim' must be the number of states of the motor");
        }
        Ok(motor)
    }
}

/// The voltage for each rad/s, from the motor constant that was given or else from how the
/// motor runs without a load: `speed = volt * constant / (constant^2 + resistance * damping)`.
fn back_voltage(given: f64, resistance: f64, nominal: [f64; 3], damping: f64) -> f64 {
    let [volt, stall, speed] = nominal;
    if volt <= 0.0 || given > 0.0 || speed <= 0.0 {
        return given;
    }
    let without_damping = volt / speed;
    if damping > 0.0 && resistance > 0.0 {
        let root = volt * volt - 4.0 * resistance * damping * speed * speed;
        if root > 0.0 { (volt + root.sqrt()) / (2.0 * speed) } else { without_damping }
    } else if damping > 0.0 && stall > 0.0 {
        let exact = without_damping - volt * damping / stall;
        if exact > 0.0 { exact } else { without_damping }
    } else {
        without_damping
    }
}

/// Which inputs these words mean, or these others if there are none.
fn inputs(input: &str, otherwise: &str) -> Inputs {
    let words = if input.is_empty() { otherwise } else { input };
    let has = |word: &str| words.split_ascii_whitespace().any(|other| other == word);
    Inputs { position: has("pos"), velocity: has("vel"), force: has("ff"), voltage: has("voltage") }
}

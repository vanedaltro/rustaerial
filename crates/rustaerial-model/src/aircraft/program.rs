//! Functions as a flat list of operations on registers.

use std::collections::HashMap;

use rustaerial_math::{Real, Vec3};

use super::control::{Logic, Timed};
use super::registers::Registers;
use super::table::Tables;
use super::view::Register;

/// What an instruction does with its inputs. Those that it does not need are ignored.
///
/// What is true is 1 and what is false 0. A condition that is neither gives NaN.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
// Without a byte of its own, the kind would hide in that of `Logic`, and finding it again in each
// operation costs a tenth of the time of a control system.
#[repr(u8)]
pub enum Operation {
    /// The first plus the second.
    Add,
    /// The first minus the second.
    Subtract,
    /// The first times the second.
    Multiply,
    /// The first divided by the second, infinite if that is zero.
    Divide,
    /// The first to the power of the second.
    Power,
    /// What is left of the first after whole multiples of the second, infinite if that is
    /// zero.
    Remainder,
    /// The same of their whole parts, NaN if that of the second is zero.
    WholeRemainder,
    /// The smaller one, or the one that is a number.
    Minimum,
    /// The larger one, or the one that is a number.
    Maximum,
    /// The size without the sign.
    Absolute,
    /// -1 below zero, or else 1.
    Sign,
    /// The largest whole number that is not above it.
    Floor,
    /// The smallest whole number that is not below it.
    Ceiling,
    /// The nearest whole number. Halves go away from zero.
    Round,
    /// The part before the point.
    Whole,
    /// The part after the point, with the sign of the whole.
    Fraction,
    /// The square root, minus infinity below zero.
    SquareRoot,
    /// e to this power.
    Exponential,
    /// The natural logarithm, minus infinity at zero and below.
    Logarithm,
    /// Of an angle in radians, as are the others.
    Sine,
    /// The cosine.
    Cosine,
    /// The tangent.
    Tangent,
    /// The angle with this sine.
    ArcSine,
    /// The angle with this cosine.
    ArcCosine,
    /// The angle of the point (second, first) from the x axis.
    ArcTangent,
    /// Whether the first is less than the second.
    Less,
    /// Whether the first is less than the second or equal.
    LessOrEqual,
    /// Whether they are equal.
    Equal,
    /// Whether both are true. The second does not matter if the first is false.
    And,
    /// Whether one is true. The second does not matter if the first is true.
    Or,
    /// Whether it is false.
    Not,
    /// The second if the first is true, or else the third.
    Choose,
    /// The first as it is.
    Copy,
    /// Takes one of this many registers in a row, which begin with the second input. The
    /// first says which, from 0, and is rounded. NaN if there is no such one.
    Pick(u32),
    /// Looks the first up in this many pairs of numbers in a row, which begin with the
    /// second input. The ends are held.
    Interpolate(u32),
    /// The angle of attack in degrees of a body that is turned against another one. Its six
    /// registers in a row begin with the first input: the angles of attack, sideslip and roll
    /// of the flow in the other body, and roll, pitch and heading of this one.
    LocalAttack,
    /// Its sideslip.
    LocalSideslip,
    /// Its roll about the flow.
    LocalRoll,
    /// One coordinate of a vector in the axes of the flow. Its seven registers in a row begin
    /// with the first input: the vector in the axes of a body, x forward, y right, z down, the
    /// angles of attack, sideslip and roll in degrees, and which coordinate, from 1.
    ToFlow,
    /// The same from the axes of the flow to those of the body.
    FromFlow,
    /// Looks up the row, column and layer in the table with this number.
    Table(u32),
    /// One of control systems.
    Logic(Logic),
    /// One of control systems that also changes the slots that it names.
    Timed(Timed),
}

/// One operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Instruction {
    /// What it does.
    pub operation: Operation,
    /// Where it reads.
    pub inputs: [Register; 3],
    /// Where it writes.
    pub output: Register,
}

/// The operations of a part of an aircraft, one after the other. There are no jumps.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Program {
    /// In the order in which they run.
    pub instructions: Vec<Instruction>,
    /// Where the result of each is that [`compute`](Self::compute) added.
    known: HashMap<(Operation, [Register; 3]), Register>,
    /// Whether registers can change while it runs, so that nothing is known for long.
    is_changing: bool,
}

impl Operation {
    /// The registers in a row that it reads: the number of the input that names the first
    /// one, and how many.
    fn row(self) -> Option<(usize, usize)> {
        match self {
            Self::Pick(count) => Some((1, count as usize)),
            Self::Interpolate(pairs) => Some((1, 2 * pairs as usize)),
            Self::LocalAttack | Self::LocalSideslip | Self::LocalRoll => Some((0, 6)),
            Self::ToFlow | Self::FromFlow => Some((0, 7)),
            Self::Logic(operation) => operation.row(),
            Self::Timed(operation) => Some(operation.row()),
            _ => None,
        }
    }

    /// The result of an operation that reads nothing besides its inputs. NaN for the others.
    #[inline]
    fn of<T: Real>(self, [a, b, c]: [T; 3]) -> T {
        let (zero, one) = (T::ZERO, T::ONE);
        let infinite = T::from_f64(f64::INFINITY);
        let truth = |is_true: bool| if is_true { one } else { zero };
        match self {
            Self::Add => a + b,
            Self::Subtract => a - b,
            Self::Multiply => a * b,
            Self::Divide | Self::Remainder if b == zero => infinite,
            Self::Divide => a / b,
            Self::Power => a.powf(b),
            Self::Remainder => remainder(a, b),
            // A whole number has no negative zero.
            Self::WholeRemainder => remainder(whole(a), whole(b)) + zero,
            Self::Minimum if b < a || is_nan(a) => b,
            Self::Maximum if a < b || is_nan(a) => b,
            Self::Absolute => a.abs(),
            Self::Sign => a.select_less(zero, -one, one),
            Self::Floor => a.floor(),
            Self::Ceiling => -(-a).floor(),
            Self::Round => {
                let (size, low) = (a.abs(), a.abs().floor());
                // Adding a half first would round up what is just below it.
                let near = if size - low >= T::HALF { low + one } else { low };
                a.select_less(zero, -near, near)
            }
            Self::Whole => whole(a),
            // An infinite number has no part after the point.
            Self::Fraction if a.abs() == infinite => zero,
            Self::Fraction => a - whole(a),
            Self::SquareRoot => a.select_less(zero, -infinite, a.sqrt()),
            Self::Exponential => a.exp(),
            Self::Logarithm if a <= zero => -infinite,
            Self::Logarithm => a.ln(),
            Self::Sine => a.sin_cos().0,
            Self::Cosine => a.sin_cos().1,
            Self::Tangent => {
                let (sin, cos) = a.sin_cos();
                sin / cos
            }
            Self::ArcSine => a.atan2(((one - a) * (one + a)).sqrt()),
            Self::ArcCosine => ((one - a) * (one + a)).sqrt().atan2(a),
            Self::ArcTangent => a.atan2(b),
            Self::Less => truth(a < b),
            Self::LessOrEqual => truth(a <= b),
            Self::Equal => truth(a == b),
            Self::And => match condition(a) {
                Some(true) => condition(b).map_or(nan(), truth),
                Some(false) => zero,
                None => nan(),
            },
            Self::Or => match condition(a) {
                Some(true) => one,
                Some(false) => condition(b).map_or(nan(), truth),
                None => nan(),
            },
            Self::Not => condition(a).map_or(nan(), |is_true| truth(!is_true)),
            Self::Choose => condition(a).map_or(nan(), |is_true| if is_true { b } else { c }),
            Self::Copy | Self::Minimum | Self::Maximum => a,
            _ => nan(),
        }
    }
}

impl Program {
    /// A program in which the same operation can give another result later, because registers
    /// change on the way. So [`compute`](Self::compute) adds it again each time.
    #[must_use]
    pub fn changing() -> Self {
        Self { is_changing: true, ..Self::default() }
    }

    /// Adds an operation that writes to `output`.
    pub fn push(&mut self, operation: Operation, inputs: [Register; 3], output: Register) {
        self.instructions.push(Instruction { operation, inputs, output });
    }

    /// The register with the result of an operation.
    ///
    /// What this program computes already is not computed again, and what never changes is
    /// computed now. Inputs that are left out are not needed. An operation that reads
    /// [registers in a row](Registers::row) needs the first of them.
    pub fn compute(
        &mut self,
        registers: &mut Registers,
        operation: Operation,
        inputs: &[Register],
    ) -> Register {
        let input = |number: usize| inputs.get(number).or(inputs.first()).copied();
        let mut inputs = [0, 1, 2].map(|number| input(number).unwrap_or_default());
        if matches!(operation, Operation::Add | Operation::Multiply) {
            inputs[..2].sort_unstable();
            inputs[2] = inputs[0];
        }
        let needs_more =
            matches!(operation, Operation::Table(_) | Operation::Logic(_) | Operation::Timed(_));
        let can_be_known = operation.row().is_none() && !needs_more;
        if can_be_known && let [Some(a), Some(b), Some(c)] = inputs.map(|r| registers.fixed(r)) {
            // What is not finite stays in the program, where it can do no harm if nothing
            // uses it.
            let value = operation.of([a, b, c]);
            if value.is_finite() {
                return registers.constant(value);
            }
        }
        if let Some(known) = self.known.get(&(operation, inputs)) {
            return *known;
        }
        let output = registers.result();
        self.push(operation, inputs, output);
        if !self.is_changing {
            self.known.insert((operation, inputs), output);
        }
        output
    }

    /// From here on, results that follow from a changed register are computed again.
    pub fn forget(&mut self, has_changed: impl Fn(Register) -> bool) {
        let mut stale = std::collections::HashSet::new();
        for Instruction { inputs, output, .. } in &self.instructions {
            // A row is never used twice, so its other registers do not matter.
            if inputs.iter().any(|input| stale.contains(input) || has_changed(*input)) {
                stale.insert(*output);
            }
        }
        self.known.retain(|_, output| !stale.contains(output));
    }

    /// The same without what only building it needs.
    pub(crate) fn finished(&self) -> Self {
        Self { instructions: self.instructions.clone(), ..Self::default() }
    }

    /// Whether it only uses registers below `count`.
    pub(crate) fn is_within(&self, count: usize) -> bool {
        self.instructions.iter().all(|instruction| {
            let [a, b, c] = instruction.inputs;
            let is_row_within = instruction.operation.row().is_none_or(|(input, length)| {
                instruction.inputs[input].index().saturating_add(length) <= count
            });
            is_row_within
                && [a, b, c, instruction.output].into_iter().all(|one| one.index() < count)
        })
    }

    /// Runs all operations. The model made sure that every register exists.
    #[inline]
    pub fn run<T: Real>(&self, tables: &Tables<T>, registers: &mut [T]) {
        run(&self.instructions, tables, registers);
    }
}

/// Runs a part of a program.
pub fn run<T: Real>(instructions: &[Instruction], tables: &Tables<T>, registers: &mut [T]) {
    for Instruction { operation, inputs, output } in instructions {
        let values = inputs.map(|register| registers[register.index()]);
        let row = |input: usize| &registers[inputs[input].index()..];
        let result = match *operation {
            Operation::Table(number) => tables.look_up(number, values),
            Operation::Pick(count) => pick(values[0], &row(1)[..count as usize]),
            Operation::Interpolate(pairs) => interpolate(values[0], &row(1)[..2 * pairs as usize]),
            Operation::LocalAttack | Operation::LocalSideslip | Operation::LocalRoll => {
                local_angle(*operation, row(0))
            }
            Operation::ToFlow | Operation::FromFlow => turned(*operation, row(0)),
            Operation::Logic(operation) => operation.run(values, *inputs, registers),
            Operation::Timed(operation) => operation.run(values, *inputs, registers),
            _ => operation.of(values),
        };
        registers[output.index()] = result;
    }
}

fn nan<T: Real>() -> T {
    T::from_f64(f64::NAN)
}

fn is_nan<T: Real>(value: T) -> bool {
    value.partial_cmp(&value).is_none()
}

/// 1 is true and 0 is false, both with either sign.
fn condition<T: Real>(value: T) -> Option<bool> {
    let (size, near) = (value.abs(), T::from_f64(1e-9));
    if size < near {
        return Some(false);
    }
    (size - T::ONE < near).then_some(true)
}

fn whole<T: Real>(value: T) -> T {
    let size = value.abs().floor();
    value.select_less(T::ZERO, -size, size)
}

/// Exact for both number types.
fn remainder<T: Real>(a: T, b: T) -> T {
    T::from_f64(a.to_f64() % b.to_f64())
}

fn pick<T: Real>(index: T, values: &[T]) -> T {
    if index < T::ZERO {
        return nan();
    }
    // A float becomes the nearest whole number that there is, and NaN zero.
    #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "as intended")]
    let place = (index + T::HALF).to_f64() as usize;
    let value = values.get(place).copied();
    value.filter(|_| index >= T::ZERO).unwrap_or_else(nan)
}

/// Halving goes the same way as in JSBSim, which matters for pairs that do not rise.
fn interpolate<T: Real>(x: T, pairs: &[T]) -> T {
    let pair = |number: usize| (pairs[2 * number], pairs[2 * number + 1]);
    let (mut low, mut high) = (0, (pairs.len() / 2).saturating_sub(1));
    if pairs.len() < 2 {
        return nan();
    }
    if x <= pair(low).0 {
        return pair(low).1;
    }
    if x >= pair(high).0 {
        return pair(high).1;
    }
    while high - low > 1 {
        let middle = low.midpoint(high);
        let (at, value) = pair(middle);
        if x < at {
            high = middle;
        } else if x > at {
            low = middle;
        } else {
            return value;
        }
    }
    let ((x0, y0), (x1, y1)) = (pair(low), pair(high));
    y0 + (x - x0) * (y1 - y0) / (x1 - x0)
}

fn radians<T: Real>(degrees: T) -> T {
    degrees * T::from_f64(std::f64::consts::PI / 180.0)
}

/// The axes of a flow in a body whose axes are x forward, y right and z down.
fn flow_axes<T: Real>(angles: [T; 3]) -> [Vec3<T>; 3] {
    let [(sin_a, cos_a), (sin_b, cos_b), (sin_g, cos_g)] =
        angles.map(|angle| radians(angle).sin_cos());
    let x = Vec3::new(cos_a * cos_b, sin_b, sin_a * cos_b);
    let y = Vec3::new(
        -sin_a * sin_g - cos_a * sin_b * cos_g,
        cos_b * cos_g,
        cos_a * sin_g - sin_a * sin_b * cos_g,
    );
    [x, y, x.cross(y)]
}

/// The angles of a flow in a body that is turned by roll, pitch and heading.
fn local_angle<T: Real>(angle: Operation, row: &[T]) -> T {
    let [alpha, beta, gamma, roll, pitch, heading] = std::array::from_fn(|number| row[number]);
    let [(sin_r, cos_r), (sin_p, cos_p), (sin_h, cos_h)] =
        [roll, pitch, heading].map(|angle| radians(angle).sin_cos());
    // First the heading about z, then the pitch about the new y, then the roll about x.
    let into = |v: Vec3<T>| {
        let (x, y) = (cos_h * v.x + sin_h * v.y, cos_h * v.y - sin_h * v.x);
        let (x, z) = (cos_p * x - sin_p * v.z, cos_p * v.z + sin_p * x);
        Vec3::new(x, cos_r * y + sin_r * z, cos_r * z - sin_r * y)
    };
    let [x, y, _] = flow_axes([alpha, beta, gamma]).map(into);
    // The flow comes from the side, so the angle of attack can be anything.
    let is_from_side = (x.y.abs() - T::ONE).abs() < T::from_f64(1e-9);
    let attack = if is_from_side { T::ZERO } else { x.z.atan2(x.x) };
    let level = (x.x * x.x + x.z * x.z).sqrt();
    let result = match angle {
        Operation::LocalAttack => attack,
        Operation::LocalSideslip => x.y.atan2(level),
        _ => {
            let (sin, cos) = attack.sin_cos();
            (cos * y.z - sin * y.x).atan2(level * y.y - x.y * (cos * y.x + sin * y.z))
        }
    };
    result * T::from_f64(180.0 / std::f64::consts::PI)
}

/// A coordinate of a vector in the axes of a flow, or back.
fn turned<T: Real>(way: Operation, row: &[T]) -> T {
    let [x, y, z, alpha, beta, gamma, which] = std::array::from_fn(|number| row[number]);
    // JSBSim counts the roll the other way here than for the local angles.
    let axes = flow_axes([alpha, beta, -gamma]);
    let result = if way == Operation::ToFlow {
        axes.map(|axis| axis.dot(Vec3::new(x, y, z)))
    } else {
        (axes[0] * x + axes[1] * y + axes[2] * z).to_array()
    };
    let number = whole(which);
    let found = [T::ONE, T::TWO, T::ONE + T::TWO].into_iter().zip(result);
    found.into_iter().find(|(at, _)| *at == number).map_or(nan(), |(_, value)| value)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn constants(registers: &mut Registers, values: &[f64]) -> Vec<Register> {
        values.iter().map(|value| registers.constant(*value)).collect()
    }

    #[test]
    fn what_never_changes_is_computed_while_building() {
        let (mut program, mut registers) = (Program::default(), Registers::default());
        let inputs = constants(&mut registers, &[2.0, 3.0]);
        let result = program.compute(&mut registers, Operation::Power, &inputs);
        assert_eq!(registers.fixed(result), Some(8.0));
        assert_eq!(program.instructions, []);
        // This one has no finite result, so it stays.
        let inputs = constants(&mut registers, &[2.0, 0.0]);
        let result = program.compute(&mut registers, Operation::Divide, &inputs);
        assert_eq!((registers.fixed(result), program.instructions.len()), (None, 1));
    }

    #[test]
    fn the_same_is_computed_once_until_it_changes() {
        let (mut program, mut registers) = (Program::default(), Registers::default());
        let [a, b, c] = [0; 3].map(|_| registers.result());
        let mut compute = |program: &mut Program, one, other| {
            program.compute(&mut registers, Operation::Multiply, &[one, other])
        };
        let first = compute(&mut program, a, b);
        assert_eq!(compute(&mut program, b, a), first);
        let next = compute(&mut program, first, c);
        let other = compute(&mut program, b, c);
        assert_eq!(program.instructions.len(), 3);
        program.forget(|register| register == a);
        assert_eq!(compute(&mut program, b, c), other);
        let again = compute(&mut program, a, b);
        assert!(again != first && compute(&mut program, again, c) != next);
        assert_eq!(program.instructions.len(), 5);
    }

    #[test]
    fn a_row_that_ends_too_late_is_found() {
        let mut program = Program::default();
        program.push(Operation::Pick(3), [Register(0), Register(1), Register(0)], Register(0));
        assert!(program.is_within(4) && !program.is_within(3));
    }

    #[test]
    fn what_is_not_a_number_is_neither_smallest_nor_largest() {
        for operation in [Operation::Minimum, Operation::Maximum] {
            assert_eq!(operation.of([f64::NAN, 3.0, 0.0]), 3.0);
            assert_eq!(operation.of([3.0, f64::NAN, 0.0]), 3.0);
            assert!(operation.of([f64::NAN; 3]).is_nan());
        }
    }

    /// Single precision has its own rounding, which the comparison with JSBSim does not see.
    #[test]
    fn rounding_is_right_near_a_half() {
        fn check<T: Real>() {
            let below = T::HALF - T::EPSILON * T::from_f64(0.25);
            let one = |operation: Operation, value: T| operation.of([value; 3]).to_f64();
            assert_eq!(one(Operation::Round, below), 0.0);
            assert_eq!(one(Operation::Round, T::HALF), 1.0);
            assert_eq!(one(Operation::Round, T::from_f64(-2.5)), -3.0);
            assert_eq!(one(Operation::Fraction, T::from_f64(-2.25)), -0.25);
            assert_eq!(one(Operation::Ceiling, T::from_f64(-2.25)), -2.0);
        }
        check::<f32>();
        check::<f64>();
    }
}

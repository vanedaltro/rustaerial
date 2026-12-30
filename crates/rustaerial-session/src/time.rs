//! Exact times. Adding up steps of 0.002 s gives 0.07 only nearly, and people see
//! 0.07000000000000005 in their files.

/// Tells the time after any number of steps, without adding.
///
/// The start and the length of a step are fractions of whole numbers if possible. Then
/// the time is a single division, which gives the number that is nearest to the true one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Clock {
    /// A start that is no such fraction, or 0.
    offset: f64,
    /// The start and the length of a step, both times the denominator.
    start: f64,
    step: f64,
    denominator: f64,
}

impl Clock {
    pub fn new(start: f64, timestep: f64) -> Self {
        // Decimals up to nanoseconds, and whole numbers of steps per second.
        let decimals = (0..=9).map(|digits| 10_f64.powi(digits));
        let denominators = decimals.chain([(1.0 / timestep).round()]);
        // The fraction must give just this number again, not one near to it.
        let units = |number: f64, denominator: f64| {
            let units = (number * denominator).round();
            (units / denominator == number).then_some(units)
        };
        let clock = |start: f64, offset: f64| {
            denominators.clone().find_map(|denominator| {
                let step = units(timestep, denominator).filter(|step| *step > 0.0)?;
                Some(Self { offset, start: units(start, denominator)?, step, denominator })
            })
        };
        clock(start, 0.0).or_else(|| clock(0.0, start)).unwrap_or(Self {
            offset: start,
            start: 0.0,
            step: timestep,
            denominator: 1.0,
        })
    }

    /// The time after so many steps from the start.
    #[allow(clippy::cast_precision_loss, reason = "2^53 steps take centuries")]
    pub fn time(&self, steps: u64) -> f64 {
        self.offset + (self.start + steps as f64 * self.step) / self.denominator
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times_are_the_nearest_numbers_to_the_true_ones() {
        // Decimal text is read as the nearest number, so it says what is right.
        for (timestep, digits, per_step) in [(0.002, 3, 2), (0.0025, 4, 25), (0.003, 3, 3)] {
            let clock = Clock::new(0.0, timestep);
            for steps in (0..2_000_000_u64).step_by(7) {
                let units = steps * per_step;
                let scale = 10_u64.pow(digits);
                let width = digits as usize;
                let text = format!("{}.{:0width$}", units / scale, units % scale);
                assert_eq!(clock.time(steps), text.parse::<f64>().unwrap());
            }
        }
        // From another start than 0, also one with more digits than the step.
        for (start, digits, units, per_step) in [(0.1, 3, 100, 2), (0.12345, 5, 12345, 200)] {
            let clock = Clock::new(start, 0.002);
            for steps in 0..20_000_u64 {
                let text = format!("{}e-{digits}", units + steps * per_step);
                assert_eq!(clock.time(steps), text.parse::<f64>().unwrap());
            }
        }
        // 240 steps are exactly one second.
        let clock = Clock::new(0.0, 1.0 / 240.0);
        assert_eq!((clock.time(240), clock.time(24)), (1.0, 0.1));
        // No fraction of whole numbers.
        let step = std::f64::consts::PI / 1000.0;
        assert_eq!(Clock::new(1.0, step).time(1000), 1.0 + 1000.0 * step);
    }
}

use rustaerial_math::{Random, Real};

/// The stream of random numbers that belongs to episodes. Force stages must not use it.
pub const EPISODE_STREAM: u8 = 254;

/// The most terms of one kind that draw random numbers.
pub(crate) const MOST_TERMS: usize = 32;
/// The most vehicles of an environment.
pub(crate) const MOST_VEHICLES: usize = 256;

/// What random numbers are for.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Purpose {
    /// The term with this number among those that vary episodes.
    Random(usize),
    /// The term with this number among the commands.
    Command(usize),
}

/// The random numbers of one term in one episode of one environment.
///
/// They depend on nothing but the seed, the environment, the episode, the term, the vehicle
/// and the action. So the same numbers come again whenever a term asks again, and a term
/// has to remember nothing that it has drawn. There are 2048 uniform numbers for each
/// vehicle and action.
#[derive(Clone, Debug)]
pub struct Draw {
    seed: u64,
    env: u32,
    /// The episode in the upper half, the number of the action in the lower.
    moment: u64,
    /// The first block of four 32-bit numbers. From above: 1 bit for the kind of the term,
    /// 5 for its number, 8 for the vehicle, 10 for the numbers.
    block: u32,
    random: Random,
}

impl Draw {
    pub(crate) fn new(seed: u64, env: u32, episode: u64, purpose: Purpose) -> Self {
        let (kind, term) = match purpose {
            Purpose::Random(term) => (0, term),
            Purpose::Command(term) => (1, term),
        };
        let block = kind << 23 | small(term) << 18;
        Self::at(seed, env, first_step(episode), block)
    }

    fn at(seed: u64, env: u32, moment: u64, block: u32) -> Self {
        let random = Random::new(seed, env, moment, EPISODE_STREAM).at_block(block);
        Self { seed, env, moment, block, random }
    }

    /// The numbers for one vehicle, from their beginning. Vehicle 0 has those of the
    /// environment.
    #[must_use]
    pub fn for_vehicle(&self, agent: usize) -> Self {
        let block = self.block & !(0xff << 10) | small(agent) << 10;
        Self::at(self.seed, self.env, self.moment, block)
    }

    /// The numbers for one action of the episode, from their beginning. Action 0 has those
    /// of the start.
    #[must_use]
    pub fn for_action(&self, action: u32) -> Self {
        let moment = self.moment >> 32 << 32 | u64::from(action);
        Self::at(self.seed, self.env, moment, self.block)
    }

    /// The next number between two others, all equally likely.
    pub fn uniform<T: Real>(&mut self, [low, high]: [T; 2]) -> T {
        low + (high - low) * self.random.uniform::<T>()
    }

    /// The next number with a normal distribution of mean 0 and standard deviation 1.
    pub fn normal<T: Real>(&mut self) -> T {
        self.random.normals()[0]
    }
}

/// The number of engine steps with which an episode begins. The engine's own random numbers,
/// such as the noise of sensors, depend on that number. So they do not depend on how long
/// the episodes before were, and an episode can be repeated alone.
pub(crate) fn first_step(episode: u64) -> u64 {
    episode << 32
}

/// The plan has made sure that there are so few.
#[allow(clippy::cast_possible_truncation, reason = "at most 256")]
fn small(number: usize) -> u32 {
    number as u32
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;

    #[test]
    fn everything_that_differs_gives_other_numbers() {
        let start = Draw::new(1, 0, 0, Purpose::Random(0));
        let last = MOST_VEHICLES - 1;
        let mut draws = vec![
            start.for_vehicle(1),
            start.for_vehicle(last),
            start.for_action(1),
            start.for_vehicle(1).for_action(1),
            Draw::new(1, 0, 0, Purpose::Random(MOST_TERMS - 1)).for_vehicle(last),
            Draw::new(1, 0, 0, Purpose::Command(0)),
            Draw::new(1, 0, 1, Purpose::Random(0)),
            Draw::new(1, 1, 0, Purpose::Random(0)),
            Draw::new(2, 0, 0, Purpose::Random(0)),
            start.clone(),
        ];
        let mut seen = HashSet::new();
        for draw in &mut draws {
            for _ in 0..2048 {
                assert!(seen.insert(draw.uniform([0.0_f64, 1.0]).to_bits()));
            }
        }
        let mut again = start.for_vehicle(3).for_action(9).for_vehicle(0).for_action(0);
        assert!(!seen.insert(again.uniform([0.0_f64, 1.0]).to_bits()));
    }
}

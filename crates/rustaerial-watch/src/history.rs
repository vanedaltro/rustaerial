//! How a training went, in few enough points for any length.

use crate::format::{MOST_POINTS, Point, Points};

/// What happened since the last look.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Counts {
    pub steps: u64,
    pub episodes: u64,
    /// The sum of the returns of all episodes, each the mean of its agents.
    pub returns: f64,
    /// The sum of their numbers of actions.
    pub actions: u64,
    /// How many were over for each reason.
    pub reasons: Vec<u64>,
}

impl Counts {
    pub fn add(&mut self, other: &Self) {
        self.steps += other.steps;
        self.episodes += other.episodes;
        self.returns += other.returns;
        self.actions += other.actions;
        if self.reasons.len() < other.reasons.len() {
            self.reasons.resize(other.reasons.len(), 0);
        }
        for (sum, count) in self.reasons.iter_mut().zip(&other.reasons) {
            *sum += count;
        }
    }
}

/// A part of the training.
#[derive(Clone, Debug, Default)]
struct Part {
    from: f64,
    to: f64,
    counts: Counts,
}

/// The parts of a training, one after the other. At first each lasts about a second. When there
/// are too many, two become one, and from then on they last twice as long.
#[derive(Debug)]
pub struct History {
    parts: Vec<Part>,
    /// What is not a part yet.
    open: Part,
    least: f64,
    /// Another number whenever two parts became one.
    pub edition: u32,
}

impl History {
    pub fn new() -> Self {
        Self { parts: Vec::new(), open: Part::default(), least: 1.0, edition: 0 }
    }

    /// Adds what happened until this time.
    pub fn add(&mut self, counts: &Counts, time: f64) {
        self.open.counts.add(counts);
        if time - self.open.from < self.least {
            return;
        }
        self.open.to = time;
        let next = Part { from: time, ..Part::default() };
        self.parts.push(std::mem::replace(&mut self.open, next));
        if self.parts.len() > MOST_POINTS {
            let pairs = self.parts.chunks(2).map(|pair| {
                let mut both = pair[0].clone();
                for later in &pair[1..] {
                    both.to = later.to;
                    both.counts.add(&later.counts);
                }
                both
            });
            self.parts = pairs.collect();
            self.least *= 2.0;
            self.edition += 1;
        }
    }

    pub fn len(&self) -> usize {
        self.parts.len()
    }

    /// The points from this place on.
    pub fn points(&self, first: usize) -> Points {
        let parts = self.parts.get(first..).unwrap_or_default();
        Points { first, list: parts.iter().map(Part::point).collect() }
    }
}

impl Part {
    fn point(&self) -> Point {
        let Counts { steps, episodes, returns, actions, .. } = self.counts;
        #[allow(clippy::cast_precision_loss, reason = "nobody needs so many digits")]
        let mean = |sum: f64| Some(sum / episodes as f64).filter(|mean| mean.is_finite());
        #[allow(clippy::cast_precision_loss, reason = "nobody needs so many digits")]
        let actions = actions as f64;
        Point {
            from: self.from,
            to: self.to,
            steps,
            episodes,
            mean_return: mean(returns),
            mean_length: mean(actions),
            reasons: self.counts.reasons.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn counts(steps: u64, returns: &[f64]) -> Counts {
        let episodes = returns.len() as u64;
        let reasons = vec![0, episodes];
        Counts { steps, episodes, returns: returns.iter().sum(), actions: 10 * episodes, reasons }
    }

    #[test]
    fn a_point_is_about_all_that_happened_in_it() {
        let mut history = History::new();
        history.add(&counts(100, &[1.0]), 0.4);
        assert_eq!(history.len(), 0);
        history.add(&counts(100, &[2.0, 6.0]), 1.25);
        history.add(&counts(0, &[]), 2.5);
        let points = history.points(0).list;
        assert_eq!((points[0].from, points[0].to, points[0].speed()), (0.0, 1.25, 160.0));
        assert_eq!((points[0].mean_return, points[0].mean_length), (Some(3.0), Some(10.0)));
        assert_eq!((points[0].episodes, &points[0].reasons[..]), (3, &[0, 3][..]));
        assert_eq!((points[1].mean_return, points[1].speed()), (None, 0.0));
        assert_eq!(history.points(1).list.len(), 1);
        assert_eq!(history.points(5).list, []);
    }

    #[test]
    fn a_long_training_has_no_more_points_and_loses_no_episode() {
        let mut history = History::new();
        for second in 1..=6000 {
            history.add(&counts(7, &[1.0]), f64::from(second));
            assert!(history.len() <= MOST_POINTS);
        }
        let points = history.points(0).list;
        assert!(history.edition > 0 && points.len() > MOST_POINTS / 2);
        assert!(points.windows(2).all(|pair| pair[0].to == pair[1].from));
        let end = points.last().unwrap().to;
        assert_eq!(points.iter().map(|point| point.to - point.from).sum::<f64>(), end);
        assert!(points.iter().all(|point| point.episodes == point.reasons[1]));
        assert!(points.iter().all(|point| point.speed() == 7.0));
    }

    #[test]
    fn what_is_not_finite_has_no_mean() {
        let mut history = History::new();
        history.add(&counts(1, &[f64::INFINITY]), 1.0);
        assert_eq!(history.points(0).list[0].mean_return, None);
    }
}

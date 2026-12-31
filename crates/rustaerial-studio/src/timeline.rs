//! Which moment of a run or a recording is shown.

use std::sync::Arc;

use rustaerial_session::{History, Moment};

/// The moments of a [`History`] for one reader, and the one that is looked at.
#[derive(Debug)]
pub struct Timeline {
    history: History,
    /// Its own list, so that reading holds up nobody.
    moments: Vec<Arc<Moment>>,
    edition: u64,
    /// The present of a run, which the history has only every now and then.
    now: Arc<Moment>,
    /// The time that is looked at. Without one, the present.
    at: Option<f64>,
}

impl Timeline {
    /// Shows the present, which has to be given because a history can be empty.
    #[must_use]
    pub fn new(history: History, now: Arc<Moment>) -> Self {
        let mut timeline = Self { history, moments: Vec::new(), edition: 0, now, at: None };
        timeline.update(None);
        timeline
    }

    /// Takes over what is new. Call it before every picture.
    pub fn update(&mut self, now: Option<Arc<Moment>>) {
        self.history.update(&mut self.moments, &mut self.edition);
        if let Some(now) = now {
            self.now = now;
        } else if let Some(last) = self.moments.last().filter(|last| last.is_recorded()) {
            self.now = Arc::clone(last);
        }
        // After a reset, the time that was looked at is not there any more.
        let end = self.end();
        self.at = self.at.filter(|at| *at < end);
    }

    /// All moments, in order.
    #[must_use]
    pub fn moments(&self) -> &[Arc<Moment>] {
        &self.moments
    }

    /// Another number whenever moments were taken away or replaced.
    #[must_use]
    pub fn edition(&self) -> u64 {
        self.edition
    }

    /// The first time that can be shown, in seconds.
    #[must_use]
    pub fn start(&self) -> f64 {
        self.moments.first().map_or(self.now.time(), |first| first.time())
    }

    /// The present, or the end of a recording.
    #[must_use]
    pub fn end(&self) -> f64 {
        self.now.time()
    }

    /// The time that is looked at, if it is not the present.
    #[must_use]
    pub fn earlier(&self) -> Option<f64> {
        self.at
    }

    /// Whether the present is shown.
    #[must_use]
    pub fn is_live(&self) -> bool {
        self.at.is_none()
    }

    /// The moment that everything shows.
    #[must_use]
    pub fn shown(&self) -> &Arc<Moment> {
        self.at.map_or(&self.now, |at| self.at(at))
    }

    /// The moment that is nearest to a time. From the end on, it is the present.
    #[must_use]
    pub fn at(&self, time: f64) -> &Arc<Moment> {
        let index = self.nearest(time).filter(|_| time < self.end());
        index.map_or(&self.now, |index| &self.moments[index])
    }

    /// The place of the moment that is nearest to a time.
    fn nearest(&self, time: f64) -> Option<usize> {
        let after = self.moments.partition_point(|moment| moment.time() < time);
        let distance = |index: usize| (self.moments[index].time() - time).abs();
        [after.checked_sub(1), Some(after).filter(|after| *after < self.moments.len())]
            .into_iter()
            .flatten()
            .min_by(|a, b| distance(*a).total_cmp(&distance(*b)))
    }

    /// Looks at the time that is this share of the whole, from 0 to 1. At the end it is the
    /// present.
    pub fn look_at_share(&mut self, share: f64) {
        let (start, end) = (self.start(), self.end());
        self.look_at(if share >= 1.0 { end } else { start + (end - start) * share.max(0.0) });
    }

    /// Where the shown moment is between start and end, from 0 to 1.
    #[must_use]
    pub fn share(&self) -> f64 {
        let (start, end) = (self.start(), self.end());
        let length = end - start;
        let time = self.at.unwrap_or(end);
        if length > 0.0 { ((time - start) / length).clamp(0.0, 1.0) } else { 1.0 }
    }

    /// Looks at a time. From the present on, it is the present.
    pub fn look_at(&mut self, time: f64) {
        self.at = (time < self.end()).then_some(time.max(self.start()));
    }

    /// Looks at the present.
    pub fn go_live(&mut self) {
        self.at = None;
    }

    /// Goes some moments back or forward from the one that is shown.
    pub fn go(&mut self, by: isize) {
        let from = match self.at {
            Some(at) => self.nearest(at),
            // The present comes after the last, unless it is the last.
            None => Some(self.moments.partition_point(|moment| moment.time() < self.end())),
        };
        let to = from.unwrap_or(0).saturating_add_signed(by);
        match self.moments.get(to) {
            Some(moment) => self.look_at(moment.time()),
            None => self.go_live(),
        }
    }
}

#[cfg(test)]
mod tests {
    use rustaerial_session::{Length, LoadRequest, Session, Speed};

    use super::*;

    const MODEL: &str = "<mujoco><worldbody><body><freejoint/><geom size='.1'/></body>\
                         </worldbody></mujoco>";

    /// One second, which has 100 moments after the start, and 3 steps more.
    fn run() -> (Session, Timeline) {
        let mut session = Session::load(&LoadRequest::text(MODEL)).unwrap();
        let history = session.keep_history(1 << 24);
        session.run(Length::Seconds(1.0), Speed::Fast).unwrap();
        session.step(3).unwrap();
        let timeline = Timeline::new(history, Arc::new(session.moment()));
        (session, timeline)
    }

    #[test]
    fn it_shows_the_present_until_somebody_looks_back() {
        let (mut session, mut timeline) = run();
        assert!(timeline.is_live() && timeline.share() == 1.0);
        assert_eq!(timeline.shown().time(), 1.006);
        timeline.look_at_share(0.5);
        assert_eq!(timeline.shown().time(), 0.5);
        assert!((timeline.share() - 0.5).abs() < 1e-12);
        // The run goes on, and the moment stays.
        session.step(100).unwrap();
        timeline.update(Some(Arc::new(session.moment())));
        assert_eq!(timeline.shown().time(), 0.5);
        assert!((timeline.end() - 1.206).abs() < 1e-12);
        timeline.go_live();
        assert_eq!(timeline.shown().time(), session.time());
        for (time, shown) in [(-1.0, 0.0), (0.123, 0.12), (0.128, 0.13), (9.0, session.time())] {
            timeline.look_at(time);
            assert_eq!(timeline.shown().time(), shown);
        }
    }

    #[test]
    fn single_moments_back_and_forward() {
        let (_, mut timeline) = run();
        timeline.go(-1);
        assert_eq!(timeline.shown().time(), 1.0);
        timeline.go(-2);
        assert_eq!(timeline.shown().time(), 0.98);
        timeline.go(1);
        assert_eq!(timeline.shown().time(), 0.99);
        timeline.go(2);
        assert!(timeline.is_live());
        timeline.go(-1000);
        assert_eq!(timeline.shown().time(), 0.0);
    }

    #[test]
    fn a_reset_shows_the_new_present() {
        let (mut session, mut timeline) = run();
        timeline.look_at(0.5);
        session.reset().unwrap();
        timeline.update(Some(Arc::new(session.moment())));
        assert!(timeline.is_live());
        assert_eq!((timeline.moments().len(), timeline.shown().time()), (1, 0.0));
        // Nothing to go through.
        timeline.look_at_share(0.3);
        assert_eq!(timeline.share(), 1.0);
    }
}

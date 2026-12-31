//! Curves of values over time, without how they are painted.

use rustaerial_session::{Moment, Reader, ValueInfo};

use crate::Timeline;
use crate::kept::Kept;

/// More curves in one plot cannot be told apart by their colours.
pub const MOST_CURVES: usize = 8;

/// How many seconds a program lets a person choose for the plots, or all.
pub const SPANS: [Option<f64>; 5] = [Some(2.0), Some(10.0), Some(30.0), Some(120.0), None];

/// The numbers of one path, one for each moment.
#[derive(Clone, Debug)]
pub struct Curve {
    /// The path of the number, such as `rotor/front_left/speed`.
    pub path: String,
    /// Which colour it has. It stays the same while the curve is there.
    pub color: usize,
    /// The time, and what the value was. It is no number where the value was none.
    points: Kept<[f64; 2]>,
}

impl Curve {
    fn new(path: String, color: usize) -> Self {
        Self { path, color, points: Kept::default() }
    }

    /// Reads at most `most` moments that it does not have yet, and returns how many.
    fn update(&mut self, timeline: &Timeline, reader: &mut Reader, most: usize) -> usize {
        let path = &self.path;
        self.points.update(timeline, most, |moment| {
            [moment.time(), reader.number(moment, path).unwrap_or(f64::NAN)]
        })
    }

    /// The points within some times, and one more on each side.
    fn within(&self, times: [f64; 2]) -> &[(u64, [f64; 2])] {
        let points = self.points.list();
        let first = points.partition_point(|(_, [time, _])| *time < times[0]);
        let last = points.partition_point(|(_, [time, _])| *time <= times[1]);
        &points[first.saturating_sub(1)..(last + 1).min(points.len())]
    }

    /// The line to paint in a plot with so many columns: pieces without a gap, with times and
    /// values. A long curve is reduced to its smallest and largest value in each column, so
    /// nothing that would be seen is lost.
    #[must_use]
    pub fn line(&self, times: [f64; 2], columns: usize) -> Vec<Vec<[f64; 2]>> {
        let points = self.within(times);
        let mut pieces = Vec::new();
        for piece in points.split(|(_, [_, value])| !value.is_finite()) {
            if piece.is_empty() {
                continue;
            }
            if piece.len() <= 2 * columns.max(1) {
                pieces.push(piece.iter().map(|(_, point)| *point).collect());
                continue;
            }
            #[allow(clippy::cast_precision_loss, reason = "a screen is not that wide")]
            let width = (times[1] - times[0]) / columns.max(1) as f64;
            let column = |point: &(u64, [f64; 2])| ((point.1[0] - times[0]) / width).floor();
            let mut line = Vec::with_capacity(2 * columns + 4);
            for same in piece.chunk_by(|a, b| column(a) == column(b)) {
                let value = |place: &usize| same[*place].1[1];
                let by_value = |a: &usize, b: &usize| value(a).total_cmp(&value(b));
                let low = (0..same.len()).min_by(by_value).unwrap_or(0);
                let high = (0..same.len()).max_by(by_value).unwrap_or(0);
                line.push(same[low.min(high)].1);
                if low != high {
                    line.push(same[low.max(high)].1);
                }
            }
            pieces.push(line);
        }
        pieces
    }
}

/// Some curves with the same unit, so that one axis fits all.
#[derive(Clone, Debug)]
pub struct Plot {
    /// The unit of its values.
    pub unit: &'static str,
    /// Its curves, in the order in which they came.
    pub curves: Vec<Curve>,
}

impl Plot {
    /// The least and greatest value that is shown, with a little room. Never an empty range.
    #[must_use]
    pub fn values(&self, times: [f64; 2]) -> [f64; 2] {
        let points = self.curves.iter().flat_map(|curve| curve.within(times));
        let values = points.map(|(_, [_, value])| *value).filter(|value| value.is_finite());
        let start = [f64::INFINITY, f64::NEG_INFINITY];
        let [low, high] =
            values.fold(start, |[low, high], value| [low.min(value), high.max(value)]);
        if low > high {
            return [0.0, 1.0];
        }
        // What does not change is a straight line in the middle, not noise of rounding.
        let least = (low.abs().max(high.abs()) * 1e-3).max(1e-6);
        let room = ((high - low) * 0.06).max((least - (high - low)) / 2.0).max(f64::MIN_POSITIVE);
        [(low - room).max(f64::MIN), (high + room).min(f64::MAX)]
    }
}

/// All plots, one above the other, with the same times.
#[derive(Clone, Debug)]
pub struct Plots {
    /// The plots.
    pub list: Vec<Plot>,
    /// How many seconds they show, or all.
    pub span: Option<f64>,
}

impl Default for Plots {
    fn default() -> Self {
        Self { list: Vec::new(), span: Some(10.0) }
    }
}

impl Plots {
    /// Whether this path, or all numbers of this value, have a curve.
    #[must_use]
    pub fn has(&self, info: &ValueInfo) -> bool {
        paths(info).iter().all(|path| self.has_path(path))
    }

    fn has_path(&self, path: &str) -> bool {
        self.list.iter().any(|plot| plot.curves.iter().any(|curve| curve.path == path))
    }

    /// Adds a value, with a curve for each of its numbers, to a plot with its unit and enough
    /// room, or to a new one.
    pub fn add(&mut self, info: &ValueInfo) {
        self.add_paths(info.unit, paths(info));
    }

    /// Adds a single number, such as `body/chassis/position/z`, which has this unit.
    pub fn add_path(&mut self, unit: &'static str, path: String) {
        self.add_paths(unit, vec![path]);
    }

    fn add_paths(&mut self, unit: &'static str, mut paths: Vec<String>) {
        paths.retain(|path| !self.has_path(path));
        if paths.is_empty() {
            return;
        }
        let fits =
            |plot: &Plot| plot.unit == unit && plot.curves.len() + paths.len() <= MOST_CURVES;
        let place = self.list.iter().position(fits);
        let place = place.unwrap_or(self.list.len());
        if place == self.list.len() {
            self.list.push(Plot { unit, curves: Vec::new() });
        }
        let plot = &mut self.list[place];
        for path in paths {
            let is_free = |color: &usize| plot.curves.iter().all(|curve| curve.color != *color);
            let color = (0..MOST_CURVES).find(is_free).unwrap_or(0);
            plot.curves.push(Curve::new(path, color));
        }
    }

    /// Takes a value away.
    pub fn remove(&mut self, info: &ValueInfo) {
        let paths = paths(info);
        self.remove_where(|path| paths.iter().any(|other| other == path));
    }

    /// Takes a single curve away.
    pub fn remove_path(&mut self, path: &str) {
        self.remove_where(|other| other == path);
    }

    fn remove_where(&mut self, is_meant: impl Fn(&str) -> bool) {
        for plot in &mut self.list {
            plot.curves.retain(|curve| !is_meant(&curve.path));
        }
        self.list.retain(|plot| !plot.curves.is_empty());
    }

    /// Forgets what was read, for another run or recording. The curves stay.
    pub fn read_again(&mut self) {
        for curve in self.list.iter_mut().flat_map(|plot| &mut plot.curves) {
            curve.points.clear();
        }
    }

    /// Reads what is missing, but only a certain number of moments, so that a long run does
    /// not hold up the program. Returns whether nothing is missing any more.
    pub fn update(&mut self, timeline: &Timeline, reader: &mut Reader, most: usize) -> bool {
        let mut left = most;
        for curve in self.list.iter_mut().flat_map(|plot| &mut plot.curves) {
            left -= curve.update(timeline, reader, left);
        }
        left > 0
    }

    /// The times that the plots show. The present is at the right end. An earlier moment is
    /// always among them, near the left end if it is long ago.
    #[must_use]
    pub fn times(&self, timeline: &Timeline) -> [f64; 2] {
        let (start, end) = (timeline.start(), timeline.end());
        let Some(span) = self.span else { return [start, end.max(start + 1e-3)] };
        let mut first = (end - span).max(start);
        if let Some(at) = timeline.earlier() {
            first = first.min((at - 0.1 * span).max(start));
        }
        [first, first + span]
    }
}

/// The paths of the numbers of a value.
fn paths(info: &ValueInfo) -> Vec<String> {
    match info.components {
        [] => vec![info.path.clone()],
        components => components.iter().map(|part| format!("{}/{part}", info.path)).collect(),
    }
}

/// Whether a value is made of numbers at this moment, so that it can have a curve.
#[must_use]
pub fn has_curve(reader: &mut Reader, moment: &Moment, info: &ValueInfo) -> bool {
    paths(info).iter().any(|path| reader.number(moment, path).is_some())
}

/// The distance between two round numbers on an axis.
fn tick_step([low, high]: [f64; 2], wanted: usize) -> Option<f64> {
    let range = high - low;
    if range.is_nan() || range <= 0.0 || !range.is_finite() || wanted == 0 {
        return None;
    }
    #[allow(clippy::cast_precision_loss, reason = "nobody wants that many")]
    let rough = range / wanted as f64;
    let power = 10.0_f64.powf(rough.log10().floor());
    let steps = [1.0, 2.0, 5.0, 10.0].map(|factor| factor * power);
    // Rounding must not decide between two of them, or it could be another one elsewhere.
    let is_enough = |step: &f64| *step * (1.0 + 1e-9) >= rough;
    Some(steps.into_iter().find(is_enough).unwrap_or(steps[3]))
}

/// The same range, made larger until it begins and ends at round numbers. An axis that has
/// it stays as it is while its curves move a little.
#[must_use]
pub fn rounded_out([low, high]: [f64; 2], wanted: usize) -> [f64; 2] {
    let Some(step) = tick_step([low, high], wanted) else { return [low, high] };
    // What is a round number but for rounding stays there.
    let first = (low / step + 1e-9).floor() * step;
    let last = (high / step - 1e-9).ceil() * step;
    if first.is_finite() && last.is_finite() { [first + 0.0, last + 0.0] } else { [low, high] }
}

/// A number of an axis, exactly as long as it needs to be.
#[must_use]
pub fn tick_text(value: f64, decimals: usize) -> String {
    if value.abs() >= 1e6 || (decimals > 6 && value != 0.0) {
        format!("{value:.2e}")
    } else {
        format!("{value:.decimals$}")
    }
}

/// Round numbers for the lines of an axis, about as many as wanted, and how many decimals
/// they need.
#[must_use]
pub fn ticks([low, high]: [f64; 2], wanted: usize) -> (Vec<f64>, usize) {
    let Some(step) = tick_step([low, high], wanted) else { return (Vec::new(), 0) };
    let first = (low / step).ceil();
    let count = ((high / step).floor() - first).max(-1.0) + 1.0;
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "there are only about as many as wanted"
    )]
    let (numbers, decimals) =
        (0..count.min(100.0) as u32, (-(step * 1.001).log10().floor()).clamp(0.0, 12.0) as usize);
    // Adding zero turns -0 into 0.
    (numbers.map(|index| (first + f64::from(index)) * step + 0.0).collect(), decimals)
}

/// The place of a time in a plot from 0 to 1, and back.
#[must_use]
pub fn share([low, high]: [f64; 2], value: f64) -> f64 {
    (value - low) / (high - low)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use rustaerial_session::{Length, LoadRequest, Session, Speed};

    use super::*;

    fn session() -> Session {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
        let request = LoadRequest { settle_rotors: true, ..LoadRequest::file(path) };
        Session::load(&request).unwrap()
    }

    fn info(session: &Session, path: &str) -> ValueInfo {
        session.values().find(|info| info.path == path).unwrap().clone()
    }

    /// The scenario of the specification, also when the past is thinned out meanwhile.
    #[test]
    fn a_curve_follows_the_simulation() {
        let mut session = session();
        let history = session.keep_history(600_000);
        let mut timeline = Timeline::new(history.clone(), Arc::new(session.moment()));
        let mut reader = Reader::new(timeline.shown()).unwrap();
        let mut plots = Plots { span: None, ..Plots::default() };
        plots.add(&info(&session, "rotor/front_left/speed"));
        for _ in 0..100 {
            session.run(Length::Seconds(0.1), Speed::Fast).unwrap();
            timeline.update(Some(Arc::new(session.moment())));
            assert!(plots.update(&timeline, &mut reader, 100_000));
            let points = plots.list[0].curves[0].points.list();
            assert_eq!(points.len(), timeline.moments().len());
        }
        assert!(history.thinned() > 0);
        let curve = &plots.list[0].curves[0];
        for (point, moment) in curve.points.list().iter().zip(timeline.moments()) {
            let speed = reader.number(moment, "rotor/front_left/speed").unwrap();
            assert_eq!(point.1, [moment.time(), speed]);
        }
        // A curve that comes later has the whole past, a part at a time.
        plots.add(&info(&session, "body/chassis/position"));
        assert_eq!((plots.list.len(), plots.list[1].curves.len()), (2, 3));
        assert!(!plots.update(&timeline, &mut reader, 10));
        assert_eq!(plots.list[1].curves[0].points.list().len(), 10);
        assert!(plots.update(&timeline, &mut reader, 100_000));
        assert_eq!(plots.list[1].curves[2].points.list().len(), timeline.moments().len());
        session.reset().unwrap();
        timeline.update(Some(Arc::new(session.moment())));
        plots.update(&timeline, &mut reader, 100_000);
        assert_eq!(plots.list[1].curves[2].points.list().len(), 1);
    }

    #[test]
    fn curves_share_a_plot_only_with_the_same_unit_and_keep_their_colours() {
        let session = session();
        let mut plots = Plots::default();
        for path in ["rotor/front_left/speed", "rotor/rear_left/speed", "body/chassis/position"] {
            plots.add(&info(&session, path));
            plots.add(&info(&session, path));
        }
        let colors = |plots: &Plots| -> Vec<Vec<usize>> {
            let colors = |plot: &Plot| plot.curves.iter().map(|curve| curve.color).collect();
            plots.list.iter().map(colors).collect()
        };
        assert_eq!(colors(&plots), [vec![0, 1], vec![0, 1, 2]]);
        plots.remove(&info(&session, "rotor/front_left/speed"));
        assert_eq!(colors(&plots), [vec![1], vec![0, 1, 2]]);
        plots.add(&info(&session, "rotor/rear_right/speed"));
        assert_eq!(colors(&plots), [vec![1, 0], vec![0, 1, 2]]);
        assert!(plots.has(&info(&session, "body/chassis/position")));
        plots.remove_path("body/chassis/position/y");
        assert!(!plots.has(&info(&session, "body/chassis/position")));
        plots.remove(&info(&session, "body/chassis/position"));
        assert_eq!(plots.list.len(), 1);
    }

    #[test]
    fn a_single_number_and_its_value_go_together() {
        let session = session();
        let position = info(&session, "body/chassis/position");
        let mut plots = Plots::default();
        plots.add_path("m", "body/chassis/position/z".into());
        plots.add_path("m", "body/chassis/position/z".into());
        assert_eq!((plots.list[0].curves.len(), plots.has(&position)), (1, false));
        // In whatever order its numbers came.
        plots.add(&position);
        assert_eq!((plots.list[0].curves.len(), plots.has(&position)), (3, true));
    }

    #[test]
    fn a_long_curve_keeps_its_peaks_and_gaps() {
        let mut curve = Curve::new("a".into(), 0);
        let points = (0..100_000_u32).map(|index| {
            let value = match index {
                70_001 => 50.0,
                30_000..40_000 => f64::NAN,
                _ => 1.0,
            };
            (u64::from(index), [f64::from(index), value])
        });
        curve.points = Kept::of(points.collect());
        let line = curve.line([0.0, 1e5], 200);
        assert_eq!(line.len(), 2);
        assert!(line.iter().map(Vec::len).sum::<usize>() <= 404);
        assert!(line[1].contains(&[70_001.0, 50.0]));
        // Near, it is every point, and one more on each side to reach the edges.
        assert_eq!(curve.line([10.5, 13.5], 200)[0].len(), 5);
        assert_eq!(curve.line([30_500.0, 30_600.0], 200).len(), 0);
    }

    #[test]
    fn the_range_of_values_is_never_empty() {
        let mut curve = Curve::new("a".into(), 0);
        let mut plot = Plot { unit: "m", curves: vec![curve.clone()] };
        assert_eq!(plot.values([0.0, 1.0]), [0.0, 1.0]);
        for value in [0.0, 5.0, -1e-300, 1e300, f64::MAX, f64::NAN] {
            curve.points = Kept::of(vec![(0, [0.0, value]), (1, [1.0, value])]);
            plot.curves = vec![curve.clone()];
            let [low, high] = plot.values([0.0, 1.0]);
            assert!(low < high && low.is_finite() && high.is_finite(), "{value}: {low} {high}");
        }
    }

    #[test]
    fn an_earlier_moment_is_always_in_the_plot() {
        let mut session = session();
        let history = session.keep_history(1 << 26);
        session.run(Length::Seconds(5.0), Speed::Fast).unwrap();
        let mut timeline = Timeline::new(history, Arc::new(session.moment()));
        let mut plots = Plots { span: Some(2.0), ..Plots::default() };
        assert_eq!(plots.times(&timeline), [3.0, 5.0]);
        for share in 0..=100 {
            timeline.look_at_share(f64::from(share) / 100.0);
            let [first, last] = plots.times(&timeline);
            let time = timeline.shown().time();
            assert!(first <= time && time <= last, "{first} {time} {last}");
        }
        plots.span = None;
        assert_eq!(plots.times(&timeline), [0.0, 5.0]);
        // At the start there is nothing yet, but the axis is there.
        plots.span = Some(20.0);
        assert_eq!(plots.times(&timeline), [0.0, 20.0]);
    }

    #[test]
    fn an_axis_begins_and_ends_at_round_numbers() {
        assert_eq!(rounded_out([0.13, 9.2], 5), [0.0, 10.0]);
        assert_eq!(rounded_out([0.0, 10.0], 5), [0.0, 10.0]);
        assert_eq!(rounded_out([-0.3, 0.1 + 0.2], 3), [-0.4, 0.4]);
        assert_eq!(rounded_out([1.0, 1.0], 5), [1.0, 1.0]);
        let [low, high] = rounded_out([f64::MIN, f64::MAX / 2.0], 3);
        assert!(low.is_finite() && high.is_finite());
        assert_eq!([tick_text(0.25, 2), tick_text(2e7, 0)], ["0.25", "2.00e7"]);
    }

    #[test]
    fn ticks_are_round_numbers() {
        assert_eq!(ticks([0.0, 10.0], 5), (vec![0.0, 2.0, 4.0, 6.0, 8.0, 10.0], 0));
        assert_eq!(ticks([-0.13, 0.12], 5), (vec![-0.1, -0.05, 0.0, 0.05, 0.1], 2));
        assert_eq!(ticks([990.0, 1010.0], 2), (vec![990.0, 1000.0, 1010.0], 0));
        assert_eq!(ticks([0.0, 0.0], 5).0.len(), 0);
        assert_eq!(ticks([f64::NAN, 1.0], 5).0.len(), 0);
        assert!(ticks([1e300, 1.1e300], 5).0.len() < 10);
    }
}

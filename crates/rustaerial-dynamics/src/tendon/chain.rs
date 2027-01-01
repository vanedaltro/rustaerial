//! The way of a tendon around several parallel cylinders, one after the other.
//!
//! Seen along the axes, they are circles in a plane. Each has a place on its side. The way is the
//! shortest one that can be pulled tight from the line through these places. Such a way is made of
//! straight pieces that touch two circles, and of arcs between them. A circle that it does not
//! need stays untouched.
//!
//! Adapted from `mju_wrapChain` and what it calls in `engine_util_misc.c` of MuJoCo 4.2.0, without
//! what it has for drums that wind the tendon up, see THIRD-PARTY.md:
//!
//! 1. Pull the line tight as a funnel does for a way through a row of doors, and check it.
//! 2. If that fails, look at all straight pieces between two circles, and find the shortest
//!    way through them.
//! 3. If there is none, the circles overlap too much. Then it touches all.

use rustaerial_math::{MINIMUM, Real};

use super::wrap::{Point, angle, arc_sine, direction, minus, norm, square_distance};

/// A cylinder as seen along its axis.
#[derive(Clone, Copy, Debug)]
pub(super) struct Circle<T> {
    pub center: Point<T>,
    pub radius: T,
    /// The place on its side. Later only its direction from the centre counts.
    pub side: Point<T>,
    /// 1 if the line turns left at its place, and -1 if it turns right.
    turn: T,
    /// Whether the way can touch it.
    is_used: bool,
}

impl<T: Real> Circle<T> {
    pub fn new(center: Point<T>, radius: T, side: Point<T>) -> Self {
        Self { center, radius, side, turn: T::ONE, is_used: true }
    }
}

/// A stop on the way: 0 is the start, then come the circles from 1 on, and then the end.
/// `turn` is how the way goes around it, and zero for the two ends.
#[derive(Clone, Copy, Debug)]
struct Stop<T> {
    number: usize,
    turn: T,
}

/// A straight piece of the way.
#[derive(Clone, Copy, Debug)]
pub(super) struct Leg<T> {
    pub points: [Point<T>; 2],
    /// The direction of the line that touches both circles, also if the piece has no length.
    pub along: Point<T>,
}

/// An arc on a circle, between two pieces.
#[derive(Clone, Copy, Debug)]
pub(super) struct Arc<T> {
    /// Which circle it is, from 0 on.
    pub circle: usize,
    pub length: T,
}

/// A piece that the shortest way can have.
#[derive(Clone, Copy, Debug)]
struct Candidate<T> {
    leg: Leg<T>,
    /// Whether nothing is in its way.
    is_free: bool,
    /// The length of the shortest way that ends with it, and the stop before it.
    shortest: Option<T>,
    before: usize,
}

/// Memory for one chain, and the result. It is enough for the longest one of a model.
#[derive(Clone, Debug, Default)]
pub(super) struct Chain<T> {
    /// The circles, which the caller fills in.
    pub circles: Vec<Circle<T>>,
    ends: [Point<T>; 2],
    /// For each circle and each stop, how far the line from the start to that stop turns about
    /// the centre.
    windings: Vec<T>,
    /// The two sides of the funnel.
    left: Vec<usize>,
    right: Vec<usize>,
    stops: Vec<Stop<T>>,
    nodes: Vec<Stop<T>>,
    candidates: Vec<Candidate<T>>,
    /// The result: one more piece than arcs.
    pub legs: Vec<Leg<T>>,
    pub arcs: Vec<Arc<T>>,
}

/// How much a circle can turn the wrong way: only as much as the rounding.
fn slack<T: Real>() -> T {
    T::from_f64(16.0) * T::EPSILON
}

impl<T: Real> Chain<T> {
    /// `most` is the largest number of circles.
    pub fn new(most: usize) -> Self {
        if most == 0 {
            return Self::default();
        }
        let (stops, nodes) = (most + 2, 2 * most + 2);
        Self {
            circles: Vec::with_capacity(most),
            ends: [[T::ZERO; 2]; 2],
            windings: Vec::with_capacity(most * stops),
            left: Vec::with_capacity(stops),
            right: Vec::with_capacity(stops),
            stops: Vec::with_capacity(stops),
            nodes: Vec::with_capacity(nodes),
            candidates: Vec::with_capacity(nodes * nodes),
            legs: Vec::with_capacity(stops),
            arcs: Vec::with_capacity(most),
        }
    }

    /// About how many bytes that takes.
    pub fn bytes_for(most: usize) -> usize {
        let nodes = 2 * most + 2;
        nodes * nodes * size_of::<Candidate<T>>() + most * (most + 2) * size_of::<T>()
    }

    /// Finds the way between two points around the circles.
    pub fn pull_tight(&mut self, ends: [Point<T>; 2]) {
        self.ends = ends;
        self.look_at_line();
        self.leave_out_useless();

        self.pull_funnel();
        if self.follow_stops() {
            return;
        }
        // Either no circle may be in the way of a piece, or only none that it passes.
        if self.find_shortest(true) || self.find_shortest(false) {
            self.follow_stops();
            return;
        }
        self.stops.clear();
        for number in 0..=self.circles.len() + 1 {
            if self.is_used(number) {
                self.stops.push(self.stop(number));
            }
        }
        self.follow_stops();
    }

    /// The centre and radius of a stop.
    fn round(&self, number: usize) -> (Point<T>, T) {
        match number {
            0 => (self.ends[0], T::ZERO),
            _ => match self.circles.get(number - 1) {
                Some(circle) => (circle.center, circle.radius),
                None => (self.ends[1], T::ZERO),
            },
        }
    }

    /// The point of the line that belongs to a stop.
    fn corner(&self, number: usize) -> Point<T> {
        match number {
            0 => self.ends[0],
            _ => self.circles.get(number - 1).map_or(self.ends[1], |circle| circle.side),
        }
    }

    /// A stop with the turn that the line has there.
    fn stop(&self, number: usize) -> Stop<T> {
        let circle = number.checked_sub(1).and_then(|at| self.circles.get(at));
        Stop { number, turn: circle.map_or(T::ZERO, |circle| circle.turn) }
    }

    fn is_used(&self, number: usize) -> bool {
        let circle = number.checked_sub(1).and_then(|at| self.circles.get(at));
        circle.is_none_or(|circle| circle.is_used)
    }

    /// Puts the places on the circles, and finds out how the line through them turns.
    fn look_at_line(&mut self) {
        for circle in &mut self.circles {
            let [x, y] = direction(minus(circle.side, circle.center));
            let ([a, b], radius) = (circle.center, circle.radius);
            circle.side = [a + radius * x, b + radius * y];
        }
        self.windings.clear();
        for at in 0..self.circles.len() {
            let center = self.circles[at].center;
            let mut all = T::ZERO;
            self.windings.push(all);
            for stop in 0..=self.circles.len() {
                all += sweep(center, self.corner(stop), self.corner(stop + 1));
                self.windings.push(all);
            }
            let turned = self.winding(at, [at, at + 2]);
            self.circles[at].turn = if turned > T::ZERO { T::ONE } else { -T::ONE };
        }
    }

    /// How far the line turns about the centre of a circle between two stops.
    fn winding(&self, circle: usize, [from, to]: [usize; 2]) -> T {
        let own = &self.windings[circle * (self.circles.len() + 2)..];
        own[to] - own[from]
    }

    /// Leaves out circles without a size, with an end inside, or inside another circle.
    fn leave_out_useless(&mut self) {
        for at in 0..self.circles.len() {
            let Circle { center, radius, .. } = self.circles[at];
            let is_outside = |point: Point<T>| norm(minus(point, center)) >= radius;
            let is_hidden = |(number, other): (usize, &Circle<T>)| {
                number != at
                    && norm(minus(center, other.center)) + radius <= other.radius
                    && (radius < other.radius || number < at)
            };
            self.circles[at].is_used = radius >= T::from_f64(MINIMUM)
                && self.ends.into_iter().all(is_outside)
                && !self.circles.iter().enumerate().any(is_hidden);
        }
    }

    /// The line that leaves one stop and arrives at another one, and touches both.
    fn touching(&self, from: Stop<T>, to: Stop<T>) -> Leg<T> {
        let [(a, own), (b, other)] = [from, to].map(|stop| self.round(stop.number));
        let way = minus(b, a);
        let distance = norm(way);
        let shift = from.turn * own - to.turn * other;
        let sine = if distance > T::from_f64(MINIMUM) {
            shift / distance
        } else if shift < T::ZERO {
            -T::TWO
        } else {
            T::TWO
        };
        let within = sine.select_less(-T::ONE, -T::ONE, T::ONE.select_less(sine, T::ONE, sine));
        let (y, x) = (way[1].atan2(way[0]) + arc_sine(within)).sin_cos();
        let point = |[a, b]: Point<T>, out: T| [a + out * y, b - out * x];
        let mut points = [point(a, from.turn * own), point(b, to.turn * other)];
        if sine.abs() >= T::ONE && from.turn * to.turn < T::ZERO && own > T::ZERO && other > T::ZERO
        {
            // They overlap, and the way would have to go between them. It is pinched there.
            let all = own + other;
            let between = |i: usize| (other * a[i] + own * b[i]) / all;
            points = [[between(0), between(1)]; 2];
        }
        Leg { points, along: [x, y] }
    }

    /// Whether a piece between two stops passes a circle on the same side as the line.
    fn passes(&self, circle: usize, stops: [usize; 2], points: [Point<T>; 2]) -> bool {
        let Circle { center, radius, .. } = self.circles[circle];
        if square_distance(center, points) < radius * radius {
            return false;
        }
        let turned = sweep(center, self.corner(stops[0]), points[0])
            + sweep(center, points[0], points[1])
            + sweep(center, points[1], self.corner(stops[1]));
        (turned - self.winding(circle, stops)).abs() < T::PI
    }

    /// The same for all circles but the two stops. Without `all`, only for those between them.
    fn passes_all(&self, stops: [usize; 2], points: [Point<T>; 2], all: bool) -> bool {
        (1..=self.circles.len()).all(|number| {
            !self.is_used(number)
                || stops.contains(&number)
                || (!all && !(stops[0]..=stops[1]).contains(&number))
                || self.passes(number - 1, stops, points)
        })
    }

    /// How far the way turns on a circle between two pieces: what the line turns about its
    /// centre, without what the rest of the way turns.
    fn arc(&self, [from, at, to]: [usize; 3], before: &Leg<T>, after: &Leg<T>) -> T {
        let center = self.circles[at - 1].center;
        let rest = sweep(center, self.corner(from), before.points[0])
            + sweep(center, before.points[0], before.points[1])
            + sweep(center, after.points[0], after.points[1])
            + sweep(center, after.points[1], self.corner(to));
        self.winding(at - 1, [from, to]) - rest
    }

    /// Whether the way between two stops passes the circle without touching it.
    fn lifts_off(&self, circle: usize, stops: [usize; 2]) -> bool {
        let leg = self.touching(self.stop(stops[0]), self.stop(stops[1]));
        self.passes(circle - 1, stops, leg.points)
    }

    /// Pulls the line tight if every circle that it touches keeps its turn. The circles on each
    /// side are a list that begins where the two sides part.
    fn pull_funnel(&mut self) {
        // The lists leave this struct for a moment, so that the rest can be read meanwhile.
        let mut sides = [std::mem::take(&mut self.right), std::mem::take(&mut self.left)];
        let mut stops = std::mem::take(&mut self.stops);
        sides.iter_mut().for_each(Vec::clear);
        stops.clear();
        stops.push(self.stop(0));
        let mut heads = [0; 2];
        let mut apex = 0;
        for number in (1..=self.circles.len() + 1).filter(|number| self.is_used(*number)) {
            let own = usize::from(self.stop(number).turn >= T::ZERO);
            let other = 1 - own;
            while let Some(&last) = sides[own][heads[own]..].last() {
                let count = sides[own].len();
                let before = if count - heads[own] > 1 { sides[own][count - 2] } else { apex };
                if !self.lifts_off(last, [before, number]) {
                    break;
                }
                sides[own].pop();
            }
            if sides[own].len() == heads[own] {
                while let Some(&next) = sides[other].get(heads[other])
                    && !self.lifts_off(next, [apex, number])
                {
                    apex = next;
                    stops.push(self.stop(next));
                    heads[other] += 1;
                }
            }
            sides[own].push(number);
        }
        // The end is on the left side.
        stops.extend(sides[1][heads[1]..].iter().map(|&number| self.stop(number)));
        [self.right, self.left] = sides;
        self.stops = stops;
    }

    /// Finds the shortest way through all pieces that are free, with any turn on each circle.
    fn find_shortest(&mut self, all: bool) -> bool {
        let mut nodes = std::mem::take(&mut self.nodes);
        let mut candidates = std::mem::take(&mut self.candidates);
        nodes.clear();
        candidates.clear();
        nodes.push(self.stop(0));
        for number in (1..=self.circles.len()).filter(|number| self.is_used(*number)) {
            nodes.extend([T::ONE, -T::ONE].map(|turn| Stop { number, turn }));
        }
        nodes.push(self.stop(self.circles.len() + 1));
        let count = nodes.len();
        for &from in &nodes {
            for &to in &nodes {
                let leg = if from.number < to.number {
                    self.touching(from, to)
                } else {
                    Leg { points: [[T::ZERO; 2]; 2], along: [T::ZERO; 2] }
                };
                let is_free = from.number < to.number
                    && self.passes_all([from.number, to.number], leg.points, all);
                candidates.push(Candidate { leg, is_free, shortest: None, before: 0 });
            }
        }
        for own in &mut candidates[1..count] {
            own.shortest = own.is_free.then(|| own.leg.length());
        }
        for at in 1..count - 1 {
            let radius = self.circles[nodes[at].number - 1].radius;
            for to in at + 1..count {
                let Candidate { leg, is_free, .. } = candidates[at * count + to];
                if !is_free {
                    continue;
                }
                let (mut shortest, mut best) = (None, 0);
                for before in 0..at {
                    let Candidate { leg: arriving, shortest: Some(way), .. } =
                        candidates[before * count + at]
                    else {
                        continue;
                    };
                    let stops = [before, at, to].map(|node| nodes[node].number);
                    let arc = self.arc(stops, &arriving, &leg);
                    if nodes[at].turn * arc < -slack::<T>() {
                        continue;
                    }
                    let way = way + radius * arc.abs() + leg.length();
                    if shortest.is_none_or(|shortest| way < shortest) {
                        (shortest, best) = (Some(way), before);
                    }
                }
                let own = &mut candidates[at * count + to];
                (own.shortest, own.before) = (shortest, best);
            }
        }

        // The last piece of the shortest way, and then back to the start.
        let mut last = None;
        for at in 0..count - 1 {
            if let Some(way) = candidates[at * count + count - 1].shortest
                && last.is_none_or(|(shortest, _)| way < shortest)
            {
                last = Some((way, at));
            }
        }
        if let Some((_, mut at)) = last {
            self.stops.clear();
            self.stops.push(nodes[count - 1]);
            let mut to = count - 1;
            while at != 0 {
                self.stops.push(nodes[at]);
                (at, to) = (candidates[at * count + to].before, at);
            }
            self.stops.push(nodes[0]);
            self.stops.reverse();
        }
        (self.nodes, self.candidates) = (nodes, candidates);
        last.is_some()
    }

    /// Fills in the pieces and arcs of the way through all stops. Returns whether each arc turns
    /// the right way and nothing is in the way.
    fn follow_stops(&mut self) -> bool {
        self.legs.clear();
        self.arcs.clear();
        let mut is_right = true;
        for at in 1..self.stops.len() {
            let [from, to] = [self.stops[at - 1], self.stops[at]];
            let leg = self.touching(from, to);
            is_right = is_right && self.passes_all([from.number, to.number], leg.points, true);
            if let Some(before) = self.legs.last() {
                let stops = [self.stops[at - 2].number, from.number, to.number];
                let arc = self.arc(stops, before, &leg);
                is_right = is_right && from.turn * arc >= -slack::<T>();
                let circle = from.number - 1;
                let length = self.circles[circle].radius * arc.abs();
                self.arcs.push(Arc { circle, length });
            }
            self.legs.push(leg);
        }
        is_right
    }
}

impl<T: Real> Leg<T> {
    pub fn length(&self) -> T {
        norm(minus(self.points[1], self.points[0]))
    }

    /// The direction from the first point to the second. If they are at one point except for
    /// rounding, it is that of the line.
    pub fn direction(&self) -> Point<T> {
        let [from, to] = self.points;
        let length = self.length();
        if length > slack::<T>() * (norm(from) + norm(to)) {
            let [x, y] = minus(to, from);
            return [x / length, y / length];
        }
        self.along
    }
}

/// The angle that a straight piece turns about a point, from -pi to pi.
fn sweep<T: Real>(center: Point<T>, from: Point<T>, to: Point<T>) -> T {
    angle(minus(from, center), minus(to, center))
}

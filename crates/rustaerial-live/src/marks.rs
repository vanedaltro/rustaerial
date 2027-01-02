//! What can be shown on top of the 3D view: forces, torques, wind and so on.
//!
//! Everything is calculated from the moment that the picture shows. Lengths are true: twice the
//! force is twice the arrow, by the [`Scales`], which stay the same while a model is open and
//! which [`Scales::legend`] tells people.

use std::f64::consts::TAU;
use std::sync::Arc;

use rustaerial_math::{Frame, Vec3};
use rustaerial_render::{Arrow, Axes, Highlight, Overlay, Point, Rgba, Trail, World};
use rustaerial_session::{Loads, Moment, Reader, RotorAction, Session, SessionError};

use crate::Timeline;
use crate::kept::Kept;

/// A kind of thing to show.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mark {
    /// Arrows for the thrust of rotors, drag, and other forces.
    Forces,
    /// Arrows for torques, along the axis about which they turn.
    Torques,
    /// Arcs for how fast rotors turn, and which way.
    RotorSpeeds,
    /// An arrow for the wind at each vehicle, and at each rotor where it can differ.
    Wind,
    /// Points where shapes touch, with arrows for the forces there.
    Contacts,
    /// The centre of mass of each vehicle.
    Centers,
    /// The axes of the world and of all bodies.
    Frames,
    /// The way that each vehicle took.
    Trails,
}

impl Mark {
    /// All of them, in the order in which people see them. The key of each is its number,
    /// from 1.
    pub const ALL: [Self; 8] = [
        Self::Forces,
        Self::Torques,
        Self::RotorSpeeds,
        Self::Wind,
        Self::Contacts,
        Self::Centers,
        Self::Frames,
        Self::Trails,
    ];

    /// Its name for people.
    #[must_use]
    pub fn title(self) -> &'static str {
        match self {
            Self::Forces => "Forces",
            Self::Torques => "Torques",
            Self::RotorSpeeds => "Rotor speeds",
            Self::Wind => "Wind",
            Self::Contacts => "Contacts",
            Self::Centers => "Centres of mass",
            Self::Frames => "Frames",
            Self::Trails => "Trails",
        }
    }

    /// Whether it follows from the whole state, which a recording does not have.
    #[must_use]
    pub fn needs_state(self) -> bool {
        !matches!(self, Self::Centers | Self::Frames | Self::Trails)
    }
}

/// Which of them are shown.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Marks([bool; Mark::ALL.len()]);

impl Marks {
    /// Whether this one is shown.
    #[must_use]
    pub fn has(self, mark: Mark) -> bool {
        self.0[mark as usize]
    }

    /// Shows it, or not any more.
    pub fn toggle(&mut self, mark: Mark) {
        self.0[mark as usize] ^= true;
    }

    /// The same, but only what can be shown for a recording.
    #[must_use]
    pub fn of_recording(mut self) -> Self {
        for mark in Mark::ALL.into_iter().filter(|mark| mark.needs_state()) {
            self.0[mark as usize] = false;
        }
        self
    }
}

/// How large things are drawn. All are round numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scales {
    /// Metres for each newton.
    pub force: f64,
    /// Metres for each newton metre.
    pub torque: f64,
    /// Metres for each m/s of wind.
    pub wind: f64,
    /// An arc shows how far a rotor turns in this many seconds.
    pub turning: f64,
    /// About how large a vehicle is: the radius of a sphere around all that moves, in metres.
    pub radius: f64,
}

impl Scales {
    /// Scales that fit the vehicles of a model: all rotors of a hovering drone together have
    /// arrows of about three times its radius.
    ///
    /// # Errors
    ///
    /// When there is no memory for a state.
    pub fn new(moment: &Moment, radius: f64) -> Result<Self, SessionError> {
        let vehicles = Reader::new(moment)?.vehicles(moment)?;
        let mass = vehicles.iter().map(|vehicle| vehicle.mass).fold(0.0, f64::max);
        // Of a fixed scene, nothing has a weight.
        let weight = if mass > 0.0 { mass * 9.81 } else { 1.0 };
        let diameters = moment.model().rotors().iter().map(|rotor| rotor.diameter);
        let smallest = diameters.fold(f64::INFINITY, f64::min);
        let force = round(3.0 * radius / weight);
        Ok(Self {
            force,
            // The drag of a rotor is about 1.5 % of its thrust times its diameter.
            torque: round(10.0 * force / radius),
            wind: round(radius / 5.0),
            // The tips of propellers are about equally fast, whatever their size, so small
            // ones turn faster.
            turning: round(0.015 * if smallest.is_finite() { smallest } else { 1.0 }),
            radius,
        })
    }

    /// What the lengths mean, for the marks that are shown.
    #[must_use]
    pub fn legend(&self, marks: Marks) -> Vec<String> {
        let mut words = Vec::new();
        if marks.has(Mark::Forces) || marks.has(Mark::Contacts) {
            words.push(length(self.force, "N"));
        }
        if marks.has(Mark::Torques) {
            words.push(length(self.torque, "N m"));
        }
        if marks.has(Mark::RotorSpeeds) {
            words.push(format!("Arc = turn in {} ms", short(self.turning * 1e3)));
        }
        if marks.has(Mark::Wind) {
            words.push(length(self.wind, "m/s"));
        }
        words
    }
}

/// The nearest of the numbers 1, 2, 5, 10, 20 and so on.
fn round(number: f64) -> f64 {
    let power = 10.0_f64.powf(number.log10().floor());
    let distance = |step: &f64| (step * power / number).ln().abs();
    let steps = [1.0, 2.0, 5.0, 10.0];
    let step = steps.into_iter().min_by(|a, b| distance(a).total_cmp(&distance(b)));
    step.unwrap_or(1.0) * power
}

/// A number without the digits that rounding adds.
fn short(number: f64) -> f64 {
    (number * 1e6).round() / 1e6
}

/// An amount that has a length which one can imagine: from 1 cm to 1 m.
fn length(scale: f64, unit: &str) -> String {
    let mut amount = 1.0;
    // A scale can be any number above zero, but not one that takes more tries.
    for _ in 0..30 {
        if amount * scale < 0.0099 {
            amount *= 10.0;
        } else if amount * scale > 0.99 {
            amount /= 10.0;
        }
    }
    format!("{} {unit} = {} cm", short(amount), short(amount * scale * 100.0))
}

const FORCE: Rgba = [0.92, 0.26, 0.10, 1.0];
/// What is not from a rotor or a contact.
const OTHER_FORCE: Rgba = [0.93, 0.62, 0.08, 1.0];
const TORQUE: Rgba = [0.56, 0.24, 0.86, 1.0];
const SPEED: Rgba = [0.02, 0.58, 0.64, 1.0];
const WIND: Rgba = [0.22, 0.50, 0.95, 1.0];
const CONTACT: Rgba = [0.10, 0.64, 0.24, 1.0];
const CENTER: Rgba = [0.98, 0.82, 0.10, 1.0];
const TRAIL: [Rgba; 2] = [[0.88, 0.80, 0.86, 1.0], [0.85, 0.10, 0.45, 1.0]];
/// What is chosen, with how strong the colour is.
const CHOSEN: Rgba = [0.15, 0.55, 1.0, 0.45];
/// An arc that goes around more often than this cannot be read.
const MOST_TURNS: f64 = 4.0;

/// What to show at a moment.
#[derive(Clone, Copy, Debug)]
pub struct Show<'s> {
    /// The kinds of things.
    pub marks: Marks,
    /// The body that stands out.
    pub chosen: Option<usize>,
    /// Where the vehicles were before. Later moments are left out.
    pub trail: &'s [Place],
}

impl Show<'_> {
    /// Fills an overlay, and replaces what was in it.
    ///
    /// # Errors
    ///
    /// When something cannot be calculated, for example forces of a recording.
    pub fn fill(
        &self,
        overlay: &mut Overlay,
        scales: &Scales,
        reader: &mut Reader,
        moment: &Moment,
    ) -> Result<(), SessionError> {
        overlay.clear();
        overlay.highlights.extend(self.chosen.map(|body| Highlight { body, color: CHOSEN }));
        let marks = self.marks;
        if marks == Marks::default() {
            return Ok(());
        }
        if marks.has(Mark::Frames) {
            let (pose, length) = (Frame::IDENTITY, scales.radius);
            overlay.axes.push(Axes { pose, length, is_on_top: false });
            let bodies = 1..moment.model().bodies().len();
            let poses = bodies.filter_map(|body| reader.body(moment, body));
            let length = 0.6 * scales.radius;
            overlay.axes.extend(poses.map(|pose| Axes { pose, length, is_on_top: true }));
        }
        let centers: Vec<Vec3<f64>> =
            reader.vehicles(moment)?.into_iter().map(|vehicle| vehicle.center).collect();
        if marks.has(Mark::Trails) {
            for (vehicle, center) in centers.iter().enumerate() {
                let earlier = self.trail.iter().take_while(|place| place.time < moment.time());
                let points = earlier.filter_map(|place| place.centers.get(vehicle).copied());
                let points = points.chain([*center]).collect();
                let [oldest_color, color] = TRAIL;
                overlay.trails.push(Trail { points, width: 3.0, color, oldest_color });
            }
        }
        if marks.has(Mark::Centers) {
            let point = |position| Point { position, width: 11.0, color: CENTER, is_on_top: true };
            overlay.points.extend(centers.iter().copied().map(point));
        }
        if Mark::ALL.iter().any(|mark| marks.has(*mark) && mark.needs_state()) {
            show_loads(marks, &reader.loads(moment)?, &centers, scales, overlay);
        }
        Ok(())
    }
}

fn show_loads(
    marks: Marks,
    loads: &Loads,
    centers: &[Vec3<f64>],
    scales: &Scales,
    overlay: &mut Overlay,
) {
    let width = 0.05 * scales.radius;
    let mut arrow = |from: Vec3<f64>, way: Vec3<f64>, color| {
        overlay.arrows.push(Arrow { from, to: from + way, width, color });
    };
    if marks.has(Mark::Forces) {
        for rotor in &loads.rotors {
            arrow(rotor.position, rotor.force * scales.force, FORCE);
        }
        for other in &loads.others {
            arrow(other.position, other.force * scales.force, OTHER_FORCE);
        }
    }
    if marks.has(Mark::Torques) {
        for rotor in &loads.rotors {
            // Beside the rotor: the thrust is along the same axis, and many models have a disc
            // where it turns, which would hide it.
            let from = rotor.position + rotor.side * (0.65 * rotor.diameter);
            arrow(from, rotor.torque * scales.torque, TORQUE);
        }
        for other in &loads.others {
            arrow(other.position, other.torque * scales.torque, TORQUE);
        }
    }
    if marks.has(Mark::Wind) {
        // It blows towards a thing and ends at this distance from its middle.
        let mut blow = |wind: Vec3<f64>, middle: Vec3<f64>, distance: f64| {
            let (way, speed) = (wind * scales.wind, wind.norm());
            if speed > 0.0 {
                arrow(middle - wind * (distance / speed) - way, way, WIND);
            }
        };
        for (center, wind) in centers.iter().zip(&loads.winds) {
            blow(*wind, *center, 1.2 * scales.radius);
        }
        if loads.has_local_wind {
            for rotor in &loads.rotors {
                blow(rotor.wind, rotor.position, 0.6 * rotor.diameter);
            }
        }
    }
    if marks.has(Mark::Contacts) {
        for contact in &loads.contacts {
            // What the world feels is less interesting than what it does.
            let force = if contact.bodies[1] == 0 { -contact.force } else { contact.force };
            arrow(contact.position, force * scales.force, CONTACT);
        }
        let points = loads.contacts.iter().map(|contact| Point {
            position: contact.position,
            width: 9.0,
            color: CONTACT,
            is_on_top: true,
        });
        overlay.points.extend(points);
    }
    if marks.has(Mark::RotorSpeeds) {
        for rotor in &loads.rotors {
            show_speed(rotor, scales, width, overlay);
        }
    }
}

/// An arc around a rotor, from its side to where that is after some time, with a tip.
fn show_speed(rotor: &RotorAction, scales: &Scales, width: f64, overlay: &mut Overlay) {
    let angle = (rotor.speed * scales.turning).clamp(-MOST_TURNS * TAU, MOST_TURNS * TAU);
    if angle.is_nan() || angle == 0.0 {
        return;
    }
    let forward = rotor.axis.cross(rotor.side);
    // Around a disc that a model may have there. Each turn is a little outside of the last, so
    // that all can be seen.
    let at = |angle: f64| {
        let radius = 0.55 * rotor.diameter * (1.0 + 0.1 * angle.abs() / TAU);
        rotor.position + (rotor.side * angle.cos() + forward * angle.sin()) * radius
    };
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "a few turns")]
    let pieces = (angle.abs() / 0.12).ceil() as u32;
    let points: Vec<_> =
        (0..=pieces).map(|piece| at(angle * f64::from(piece) / f64::from(pieces))).collect();
    let end = at(angle);
    let on = forward * angle.cos() - rotor.side * angle.sin();
    let to = end + on * (angle.signum() * 2.0 * width);
    overlay.trails.push(Trail { points, width: 3.0, color: SPEED, oldest_color: SPEED });
    overlay.arrows.push(Arrow { from: end, to, width: 0.6 * width, color: SPEED });
}

/// The marks for a single picture of copy 0 as it is now, and what their lengths mean. There are
/// no trails, because nobody has seen where the vehicles were.
///
/// # Errors
///
/// When something cannot be calculated.
pub fn marks_now(session: &Session, marks: Marks) -> Result<(Overlay, Vec<String>), SessionError> {
    let moment = session.moment();
    let world = World::new(session.model().clone(), session.scene())?;
    let scales = Scales::new(&moment, world.focus().1)?;
    let mut overlay = Overlay::new();
    let show = Show { marks, chosen: None, trail: &[] };
    show.fill(&mut overlay, &scales, &mut Reader::new(&moment)?, &moment)?;
    Ok((overlay, scales.legend(marks)))
}

/// Where all vehicles were at a moment.
#[derive(Clone, Debug, PartialEq)]
pub struct Place {
    /// In seconds.
    pub time: f64,
    /// The centres of mass, in the order of [`Reader::vehicles`].
    pub centers: Vec<Vec3<f64>>,
}

/// So many seconds of a trail are shown.
const TRAIL_TIME: f64 = 10.0;
/// More pieces make the way no smoother for the eye.
const TRAIL_POINTS: usize = 400;

/// Remembers the way of all vehicles.
#[derive(Clone, Debug, Default)]
pub struct Trails {
    kept: Kept<Place>,
    last: Arc<Vec<Place>>,
    /// For which moments `last` is: its first and last, and how many are left out between.
    chosen: Option<[u64; 3]>,
}

impl Trails {
    /// Forgets everything, for another run or recording.
    pub fn read_again(&mut self) {
        self.kept.clear();
    }

    /// The last seconds until the moment that is shown. Reads at most `most` moments that it
    /// has not seen yet. Without a new point, it is the same list as before.
    pub fn until_shown(
        &mut self,
        timeline: &Timeline,
        reader: &mut Reader,
        most: usize,
    ) -> Arc<Vec<Place>> {
        self.kept.update(timeline, most, |moment| {
            let vehicles = reader.vehicles(moment).unwrap_or_default();
            let centers = vehicles.into_iter().map(|vehicle| vehicle.center).collect();
            Place { time: moment.time(), centers }
        });
        let end = timeline.shown().time();
        let list = self.kept.list();
        let first = list.partition_point(|(_, place)| place.time < end - TRAIL_TIME);
        let last = list.partition_point(|(_, place)| place.time <= end);
        let step = (last - first).div_ceil(TRAIL_POINTS).next_power_of_two();
        // Always the same ones, so that the line does not tremble while it grows.
        let first = first.next_multiple_of(step);
        let id = |index: usize| list.get(index).map_or(0, |(id, _)| *id);
        let chosen = Some([id(first), id(last.saturating_sub(1) / step * step), step as u64]);
        if self.chosen != chosen {
            let places = (first..last).step_by(step).map(|index| list[index].1.clone());
            self.last = Arc::new(places.collect());
            self.chosen = chosen;
        }
        Arc::clone(&self.last)
    }
}

#[cfg(test)]
mod tests {
    use rustaerial_session::{Change, Length, LoadRequest, Session, Speed};

    use super::*;

    const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");
    const WEIGHT: f64 = 1.2 * 9.81;

    fn marks(wanted: &[Mark]) -> Marks {
        let mut marks = Marks::default();
        for mark in wanted {
            marks.toggle(*mark);
        }
        marks
    }

    /// The example, hovering 1 m above the ground.
    fn hovering() -> Session {
        let mut session = Session::load(&LoadRequest {
            changes: vec![Change::new("actuator/*/control", WEIGHT / 4.0)],
            settle_rotors: true,
            ..LoadRequest::file(format!("{EXAMPLES}/quadrotor.xml"))
        })
        .unwrap();
        session.run(Length::Seconds(1.0), Speed::Fast).unwrap();
        session
    }

    fn show(session: &Session, wanted: &[Mark]) -> (Overlay, Scales) {
        let moment = session.moment();
        let scales = Scales::new(&moment, 0.2).unwrap();
        let mut reader = Reader::new(&moment).unwrap();
        let mut overlay = Overlay::new();
        let show = Show { marks: marks(wanted), chosen: None, trail: &[] };
        show.fill(&mut overlay, &scales, &mut reader, &moment).unwrap();
        (overlay, scales)
    }

    fn near(a: Vec3<f64>, b: Vec3<f64>, most: f64) -> bool {
        (a - b).norm() <= most
    }

    /// The scenario of the specification: four equal arrows at the rotors.
    #[test]
    fn a_hovering_drone_has_four_equal_arrows_at_its_rotors() {
        let (overlay, scales) = show(&hovering(), &[Mark::Forces]);
        assert_eq!(overlay.arrows.len(), 4);
        let up = Vec3::new(0.0, 0.0, WEIGHT / 4.0 * scales.force);
        assert!(up.z > 0.1 && up.z < 0.5, "{up:?}");
        let places = [(0.15, 0.15), (-0.15, 0.15), (-0.15, -0.15), (0.15, -0.15)];
        for (arrow, (x, y)) in overlay.arrows.iter().zip(places) {
            assert!(near(arrow.from, Vec3::new(x, y, 1.02), 1e-3), "{arrow:?}");
            assert!(near(arrow.to - arrow.from, up, 1e-4), "{arrow:?}");
        }
        assert!(overlay.points.is_empty() && overlay.trails.is_empty());
    }

    #[test]
    fn torques_and_arcs_say_how_rotors_turn() {
        let session = hovering();
        let (overlay, _) = show(&session, &[Mark::Torques]);
        let ways: Vec<f64> = overlay.arrows.iter().map(|arrow| arrow.to.z - arrow.from.z).collect();
        // Two turn each way, so together they do not turn the drone.
        assert!(ways.len() == 4 && ways.iter().sum::<f64>().abs() < 1e-4, "{ways:?}");
        assert!(ways[0] > 0.03 && ways[1] < -0.03, "{ways:?}");

        let (overlay, scales) = show(&session, &[Mark::RotorSpeeds]);
        assert_eq!((overlay.trails.len(), overlay.arrows.len()), (4, 4));
        for (rotor, arc) in ["front_left", "rear_left"].into_iter().zip(&overlay.trails) {
            let data = session.read(&format!("rotor/{rotor}/speed"), 0).unwrap();
            let speed = data.numbers().unwrap()[0];
            let center = session.model().rotors()[0].position;
            let sides: Vec<_> = arc.points.windows(2).collect();
            let length: f64 = sides.iter().map(|ends| (ends[1] - ends[0]).norm()).sum();
            // A tenth more than the way of a tip, and a little more because it widens.
            let way = 1.1 * speed * scales.turning * 0.12;
            assert!(length > way && length < 1.05 * way, "{length} {way}");
            let turn = (arc.points[0] - center).cross(arc.points[1] - center).z;
            assert!(rotor != "front_left" || turn < 0.0, "clockwise");
        }
    }

    #[test]
    fn wind_and_contacts_point_where_they_push() {
        let text = "<mujoco><option wind='3 0 0'/><worldbody>
            <geom type='plane' size='5 5 .1'/>
            <body pos='0 0 .1'><freejoint/><geom type='box' size='.1 .1 .1' mass='2'/></body>
            </worldbody></mujoco>";
        let mut session = Session::load(&LoadRequest::text(text)).unwrap();
        session.run(Length::Seconds(1.0), Speed::Fast).unwrap();
        let (overlay, scales) = show(&session, &[Mark::Wind]);
        let [wind] = overlay.arrows[..] else { panic!("{overlay:?}") };
        assert!(near(wind.to - wind.from, Vec3::new(3.0 * scales.wind, 0.0, 0.0), 1e-9));
        assert!(wind.to.x < -scales.radius);
        let (overlay, scales) = show(&session, &[Mark::Contacts]);
        assert_eq!((overlay.points.len(), overlay.arrows.len()), (4, 4));
        let sum: Vec3<f64> =
            overlay.arrows.iter().fold(Vec3::ZERO, |sum, arrow| sum + (arrow.to - arrow.from));
        assert!((sum.z - 2.0 * 9.81 * scales.force).abs() < 1e-3 * scales.force, "{sum:?}");
        assert!(overlay.points.iter().all(|point| point.position.z.abs() < 1e-3));
    }

    /// Turbulence, a gust and a profile are in the arrows, and each rotor has its own.
    #[test]
    fn wind_that_differs_has_an_arrow_at_each_rotor() {
        let quadrotor = std::fs::read_to_string(format!("{EXAMPLES}/quadrotor.xml")).unwrap();
        let wind = "<aerial version='1'><wind velocity='4 0 0' profile='power'>
            <turbulence wind_speed='8 m/s'/><gust velocity='0 3 0' rise='0.1' hold='9'/></wind>";
        let text = quadrotor.replacen(r#"<aerial version="1">"#, wind, 1);
        assert_ne!(text, quadrotor);
        let mut session = Session::load(&LoadRequest::text(text)).unwrap();
        session.run(Length::Seconds(0.3), Speed::Fast).unwrap();
        let (overlay, scales) = show(&session, &[Mark::Wind]);
        assert_eq!(overlay.arrows.len(), 5);
        let paths = ["body/chassis", "rotor/front_left", "rotor/rear_left"];
        for (path, arrow) in paths.into_iter().zip(&overlay.arrows) {
            let wind = session.read(&format!("{path}/wind"), 0).unwrap();
            let [x, y, z] = wind.numbers().unwrap()[..] else { panic!("{wind:?}") };
            let wind = Vec3::new(x, y, z);
            assert!(wind.y > 1.0 && wind.x > 0.5, "{wind:?}");
            // The value of a body is that at its origin, which is its centre of mass here.
            assert!(near(arrow.to - arrow.from, wind * scales.wind, 1e-9), "{path}");
        }
        let way = |number: usize| overlay.arrows[number].to - overlay.arrows[number].from;
        assert_ne!(way(1), way(2));
    }

    #[test]
    fn centres_frames_and_trails_follow_the_vehicle() {
        let mut session = hovering();
        session.change(&[Change::new("body/chassis/center_of_mass/x", 0.03)]).unwrap();
        let history = session.keep_history(1 << 24);
        session.change(&[Change::new("body/chassis/velocity/y", 1.0)]).unwrap();
        session.run(Length::Seconds(12.0), Speed::Fast).unwrap();
        let moment = Arc::new(session.moment());
        let mut timeline = Timeline::new(history, Arc::clone(&moment));
        let mut reader = Reader::new(&moment).unwrap();
        let center = reader.vehicles(&moment).unwrap()[0].center;
        let body = reader.body(&moment, 1).unwrap();

        let (overlay, _) = show(&session, &[Mark::Centers, Mark::Frames]);
        assert_eq!(overlay.points[0].position, center);
        assert!((center - body.position).norm() > 0.029);
        assert_eq!(
            overlay.axes.iter().map(|axes| axes.pose).collect::<Vec<_>>(),
            [Frame::IDENTITY, body]
        );

        let mut trails = Trails::default();
        let scales = Scales::new(&moment, 0.2).unwrap();
        let trail = trails.until_shown(&timeline, &mut reader, usize::MAX);
        assert!(Arc::ptr_eq(&trail, &trails.until_shown(&timeline, &mut reader, usize::MAX)));
        assert!(trail.len() > 200 && trail.len() <= TRAIL_POINTS, "{}", trail.len());
        assert!((moment.time() - trail[0].time - TRAIL_TIME).abs() < 0.05);
        // It ends at the vehicle, also for an earlier moment.
        timeline.look_at_share(0.5);
        for shown in [&moment, timeline.shown()] {
            let mut overlay = Overlay::new();
            let show = Show { marks: marks(&[Mark::Trails]), chosen: None, trail: &trail };
            show.fill(&mut overlay, &scales, &mut reader, shown).unwrap();
            let end = reader.vehicles(shown).unwrap()[0].center;
            let points = &overlay.trails[0].points;
            assert_eq!(*points.last().unwrap(), end);
            // No gap that could be seen, and no way back.
            let longest = points.windows(2).map(|ends| (ends[1] - ends[0]).norm());
            assert!(longest.fold(0.0, f64::max) < 0.5);
        }
        let earlier = trails.until_shown(&timeline, &mut reader, usize::MAX);
        assert!(earlier.last().unwrap().time <= timeline.shown().time());
    }

    /// Drawn, and not only planned: the arrows have their colour where the camera sees them.
    #[test]
    fn arrows_are_in_the_picture_where_the_rotors_are() {
        if !rustaerial_render::can_test() {
            return;
        }
        let session = hovering();
        let (sender, told) = std::sync::mpsc::channel();
        let tell = move || {
            let _ = sender.send(());
        };
        let drawing = crate::Drawing::start(&session, rustaerial_render::Driver::Best, tell);
        let drawing = drawing.unwrap();
        let picture = |wanted: &[Mark]| {
            drawing.look(|view| {
                (view.size, view.marks) = ([640, 480], marks(wanted));
                view.orbit.above = 0.2;
            });
            told.recv_timeout(std::time::Duration::from_secs(20)).unwrap();
            drawing.take().unwrap().unwrap()
        };
        let (plain, marked) = (picture(&[]), picture(&[Mark::Forces]));
        let moment = session.moment();
        let loads = Reader::new(&moment).unwrap().loads(&moment).unwrap();
        for rotor in &loads.rotors {
            let middle = rotor.position + rotor.force * (0.5 * drawing.scales().unwrap().force);
            let seen = marked.camera.project(middle, [640, 480]).unwrap();
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "inside")]
            let color = |picture: &crate::Picture| {
                picture.image.pixel(seen.x as u32, seen.y as u32).unwrap()
            };
            let [red, green, blue, _] = color(&marked);
            assert!(red > 150 && red > green + 60 && red > blue + 60, "{:?}", color(&marked));
            assert_ne!(color(&plain), color(&marked));
        }
    }

    #[test]
    fn scales_are_round_and_have_a_legend() {
        for (number, rounded) in [(0.07, 0.05), (0.08, 0.1), (3.0, 2.0), (3.3, 5.0), (1.0, 1.0)] {
            assert!((round(number) / rounded - 1.0).abs() < 1e-9, "{number} {}", round(number));
        }
        let scales = Scales { force: 0.05, torque: 5.0, wind: 5e-4, turning: 5e-3, radius: 0.2 };
        let legend = scales.legend(marks(&[Mark::Forces, Mark::Torques, Mark::Wind]));
        assert_eq!(legend, ["1 N = 5 cm", "0.1 N m = 50 cm", "100 m/s = 5 cm"]);
        assert_eq!(scales.legend(marks(&[Mark::RotorSpeeds])), ["Arc = turn in 5 ms"]);
        assert_eq!(scales.legend(marks(&[Mark::Frames])), [""; 0]);
        // Of a recording, only what it has.
        let all = marks(&Mark::ALL).of_recording();
        assert_eq!(all, marks(&[Mark::Centers, Mark::Frames, Mark::Trails]));
    }
}

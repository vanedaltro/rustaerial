use std::f64::consts::PI;

use rustaerial_math::{Frame, Quat, SpatialMotion};
use rustaerial_model::air::GustSpec;
use rustaerial_model::{
    BodyHandle, BodyMotion, BodySpec, JointKind, JointSpec, MassProperties, Model, ModelBuilder,
    Place, State,
};

use super::*;
use crate::air_at;

const STEP: f64 = 0.01;

/// Two vehicles in the same air, each with its own way.
struct Flight {
    model: Model<f64>,
    state: State<f64>,
    bodies: [BodyMotion<f64>; 3],
}

impl Flight {
    fn new(gusts: Vec<GustSpec>, place: Option<Place>) -> Self {
        let mut builder = ModelBuilder::new();
        for _ in 0..2 {
            let mass = MassProperties {
                mass: 1.0,
                principal: Vec3::splat(0.01),
                ..MassProperties::default()
            };
            let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
            builder.add_body(BodyHandle::WORLD, BodySpec { mass, joints, ..BodySpec::default() });
        }
        builder.options.place = place;
        builder.air.gusts = gusts;
        let model = builder.build().unwrap();
        let state = State::new(&model);
        Self { model, state, bodies: [BodyMotion::default(); 3] }
    }

    fn input(&self) -> StageInput<'_, f64> {
        let Self { model, state, bodies } = self;
        StageInput { model, state, bodies, rotor_accelerations: &[] }
    }

    fn step(&mut self) {
        let mut next = self.state.air.clone();
        super::super::advance(&self.input(), STEP, &mut next);
        self.state.air = next;
        self.state.steps += 1;
        #[allow(clippy::cast_precision_loss, reason = "there are few")]
        let steps = self.state.steps as f64;
        self.state.time = steps * STEP;
    }

    fn wind(&self, body: usize) -> Vec3<f64> {
        air_at(&self.input(), body, Vec3::ZERO).velocity
    }

    fn number(&mut self, place: usize) -> &mut f64 {
        &mut self.state.air[self.model.air().gusts[0].place() + place]
    }
}

/// The closed form of a gust that started so long ago.
fn closed(spec: &GustSpec, time: f64) -> f64 {
    let wave = |share: f64| (1.0 - (PI * share).cos()) / 2.0;
    let GustSpec { rise, hold, fall, .. } = *spec;
    let end = rise + hold + fall;
    if time < 0.0 || time > end {
        0.0
    } else if time < rise {
        wave(time / rise)
    } else if time <= rise + hold {
        1.0
    } else {
        wave((end - time) / fall)
    }
}

fn close(found: Vec3<f64>, expected: Vec3<f64>) {
    assert!((found - expected).norm() < 1e-12, "{found:?} instead of {expected:?}");
}

#[test]
fn a_gust_follows_its_closed_form() {
    for start in [0.0, 0.05, 0.1234] {
        let velocity = Vec3::new(3.0, -4.0, 1.0);
        let spec = GustSpec {
            velocity,
            start: Some(start),
            rise: 0.3,
            hold: 0.15,
            fall: 0.5,
            ..GustSpec::default()
        };
        let mut flight = Flight::new(vec![spec.clone()], None);
        for _ in 0..200 {
            let expected = velocity * closed(&spec, flight.state.time - start);
            for body in 0..3 {
                close(flight.wind(body), expected);
            }
            flight.step();
        }
        // It comes only once.
        assert_eq!(*flight.number(Memory::RUNS), 0.0);
        assert_eq!(*flight.number(Memory::TIME), -1.0);
    }
}

/// A step that reaches beyond the end of a gust has none if somebody started it, as in JSBSim.
/// `air_cases/gusts.py` compares that with JSBSim. One that starts at a time blows to its end.
#[test]
fn a_gust_that_was_called_ends_before_the_step_that_is_too_long() {
    let velocity = Vec3::new(2.0, 0.0, 0.0);
    for (hold, called, timed) in [(0.035, 3, 3), (0.032, 3, 3), (0.004, 0, 0), (0.0101, 1, 1)] {
        let spec = GustSpec { velocity, rise: 0.0, hold, fall: 0.0, ..GustSpec::default() };
        let blowing = |mut flight: Flight| {
            let mut steps = 0;
            for _ in 0..20 {
                flight.step();
                steps += i32::from(flight.wind(1) != Vec3::ZERO);
            }
            assert_eq!(*flight.number(Memory::RUNS), 0.0);
            steps
        };
        let mut waiting = Flight::new(vec![GustSpec { start: None, ..spec.clone() }], None);
        *waiting.number(Memory::RUNS) = 1.0;
        assert_eq!(blowing(waiting), called, "{hold}");
        assert_eq!(blowing(Flight::new(vec![spec], None)), timed, "{hold}");
    }
}

/// As in JSBSim, whose gust begins with the step after somebody has started it.
#[test]
fn a_gust_can_wait_for_somebody_and_come_again() {
    let spec = GustSpec {
        velocity: Vec3::new(2.0, 0.0, 0.0),
        start: None,
        rise: 0.1,
        hold: 0.1,
        fall: 0.105,
        ..GustSpec::default()
    };
    let mut flight = Flight::new(vec![spec.clone()], None);
    (0..50).for_each(|_| flight.step());
    close(flight.wind(1), Vec3::ZERO);
    for _ in 0..2 {
        *flight.number(Memory::RUNS) = 1.0;
        for step in 0..=32 {
            let time = f64::from(step - 1) * STEP;
            // At 0.3 s a part of the gust is left, but the step is longer.
            let share = if step <= 30 { closed(&spec, time) } else { 0.0 };
            close(flight.wind(1), spec.velocity * share);
            flight.step();
        }
        assert_eq!(*flight.number(Memory::RUNS), 0.0);
    }
    // Somebody can also stop it, give it another time, and change what it is.
    *flight.number(Memory::RUNS) = 1.0;
    (0..15).for_each(|_| flight.step());
    close(flight.wind(1), spec.velocity);
    *flight.number(Memory::RUNS) = 0.0;
    close(flight.wind(1), Vec3::ZERO);
    flight.step();
    let now = flight.state.time;
    *flight.number(Memory::START) = now + 0.05;
    *flight.number(Memory::SPEED) = 7.0;
    *flight.number(Memory::DIRECTION + 1) = -1.0;
    (0..20).for_each(|_| flight.step());
    close(flight.wind(2), Vec3::new(1.0, -1.0, 0.0) * (7.0 / 2.0_f64.sqrt()));
}

/// Each vehicle has the gust along its own axes, which stays there when it turns on.
#[test]
fn a_gust_keeps_the_axes_of_its_start() {
    let first = Quat::new(0.9, 0.1, -0.3, 0.2).normalized();
    let second = Quat::new(0.3, -0.5, 0.1, 0.7).normalized();
    let velocity = Vec3::new(3.0, 1.0, -2.0);
    for axes in [GustAxes::Body, GustAxes::Flow] {
        let spec = GustSpec { velocity, axes, rise: 0.0, hold: 1.0, ..GustSpec::default() };
        let mut flight = Flight::new(vec![spec], None);
        let through_air = Vec3::new(20.0, 2.0, -4.0);
        for (body, attitude) in [(1, first), (2, second)] {
            flight.bodies[body] = BodyMotion {
                pose: Frame::new(attitude, Vec3::ZERO),
                velocity: SpatialMotion::new(Vec3::new(1.0, 2.0, 3.0), through_air),
            };
        }
        flight.step();
        let expected = [first, second].map(|attitude| {
            let in_body = if axes == GustAxes::Flow {
                let forward = through_air * (1.0 / through_air.norm());
                let up = Vec3::new(4.0, 0.0, 20.0) * (1.0 / 416.0_f64.sqrt());
                forward * velocity.x + up.cross(forward) * velocity.y + up * velocity.z
            } else {
                velocity
            };
            attitude.to_matrix() * in_body
        });
        close(flight.wind(1), expected[0]);
        close(flight.wind(2), expected[1]);
        // The speed is the one that was asked for, and the world has no such axes.
        assert!((flight.wind(1).norm() - velocity.norm()).abs() < 1e-12);
        close(flight.wind(0), Vec3::ZERO);
        flight.step();
        flight.bodies[1].pose = Frame::new(second, Vec3::ZERO);
        flight.bodies[2].velocity.linear = Vec3::new(0.0, 5.0, 0.0);
        (0..30).for_each(|_| flight.step());
        close(flight.wind(1), expected[0]);
        close(flight.wind(2), expected[1]);
    }
    // Without a velocity through the air, both axes are the same.
    let spec = GustSpec { velocity, axes: GustAxes::Flow, rise: 0.0, ..GustSpec::default() };
    let mut flight = Flight::new(vec![spec], None);
    flight.bodies[1].pose = Frame::new(first, Vec3::ZERO);
    flight.step();
    let share = closed(&GustSpec { rise: 0.0, ..GustSpec::default() }, STEP);
    close(flight.wind(1), first.to_matrix() * velocity * share);
}

/// North, west and up, where the x axis of the world points to the north-east.
#[test]
fn a_gust_can_have_the_axes_of_a_compass() {
    let heading = PI / 4.0;
    let place = Some(Place { heading, ..Place::default() });
    let velocity = Vec3::new(5.0, 0.0, 1.0);
    let spec =
        GustSpec { velocity, axes: GustAxes::Compass, rise: 0.0, hold: 1.0, ..GustSpec::default() };
    let other = GustSpec { velocity: Vec3::new(0.0, 0.0, 2.0), ..spec.clone() };
    let mut flight = Flight::new(vec![spec, other], place);
    flight.step();
    let side = 5.0 * 0.5_f64.sqrt();
    // The y axis points to the north-west. Two gusts add up.
    close(flight.wind(1), Vec3::new(side, side, 3.0));
    // The constant part of JSBSim is there without the gust, here to the west.
    let mut calm = Flight::new(vec![GustSpec { start: None, ..GustSpec::default() }], place);
    *calm.number(Memory::CONSTANT + 1) = 2.0;
    let side = 2.0 * 0.5_f64.sqrt();
    close(calm.wind(1), Vec3::new(-side, side, 0.0));
    assert!((value(&calm.input(), 1, GustValue::East) + 2.0).abs() < 1e-15);
}

/// Numbers that somebody sets, and that no file could have.
#[test]
fn odd_numbers_do_no_harm() {
    let mut flight = Flight::new(vec![GustSpec::default()], None);
    for (place, number) in [
        (Memory::AXES, 0.0),
        (Memory::AXES, 77.0),
        (Memory::RISE, 0.0),
        (Memory::FALL, -3.0),
        (Memory::HOLD, -1.0),
        (Memory::DIRECTION, 0.0),
        (Memory::SPEED, -2.0),
        (Memory::DIRECTION, 1e300),
    ] {
        *flight.number(place) = number;
        *flight.number(Memory::RUNS) = 1.0;
        for _ in 0..5 {
            flight.step();
            assert!(flight.wind(1).is_finite(), "{place} {number}");
        }
    }
}

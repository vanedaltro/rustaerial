//! Sweeps, beside a direct calculation of where a quadplane can fly.

use std::sync::Arc;

use rustaerial_analysis::linear::{Linearization, Linearizer};
use rustaerial_analysis::solve::Search;
use rustaerial_analysis::sweep::{Axis, Map, Mark, Sweep};
use rustaerial_analysis::{Axes, Control, Evaluator, Flight, Number, Trim, TrimError, Trimmer};
use rustaerial_format::{Loaded, Loader};
use rustaerial_model::{Model, State};

/// A simple quadplane of our own: two rotors in front and two behind that lift, one that pushes, a
/// wing that stalls beyond 0.25, and an elevator.
const MODEL: &str = r#"<mujoco model="quadplane">
  <option timestep="0.002" integrator="RK4"/>
  <custom><text name="rustaerial"><![CDATA[<aerial version="1">
    <default><rotor diameter="0.3" inertia="5e-5" ct="0.11" cp="0.045"><motor time_constant="0.05"/></rotor></default>
    <rotor name="fl" actuator="fl" spin="cw"/> <rotor name="fr" actuator="fr" spin="ccw"/>
    <rotor name="rl" actuator="rl" spin="ccw"/> <rotor name="rr" actuator="rr" spin="cw"/>
    <rotor name="push" actuator="push" spin="cw"/>
    <aerodynamics name="wing" body="hull">
      <metrics>
        <wingarea unit="M2">0.4</wingarea> <wingspan unit="M">2</wingspan>
        <chord unit="M">0.2</chord>
      </metrics>
      <function name="wing/cl"><table>
        <independentVar>angle_of_attack</independentVar>
        <tableData>
          -1.57  0
          -0.25 -0.9
           0.25  1.3
           0.35  0.9
           1.57  0
        </tableData>
      </table></function>
      <axis name="LIFT"><function name="wing/lift"><product>
        <property>dynamic_pressure</property> <property>metrics/wing-area</property>
        <sum> <property>wing/cl</property>
          <product> <value>0.4</value> <property>fcs/elevator-pos-rad</property> </product>
        </sum>
      </product></function></axis>
      <axis name="DRAG"><function name="wing/drag"><product>
        <property>dynamic_pressure</property> <property>metrics/wing-area</property>
        <sum> <value>0.05</value> <product>
          <value>0.06</value> <property>wing/cl</property> <property>wing/cl</property>
        </product> </sum>
      </product></function></axis>
      <axis name="PITCH"><function name="wing/pitch"><product>
        <property>dynamic_pressure</property> <property>metrics/wing-area</property>
        <value>0.2</value>
        <sum> <value>0.05</value>
          <product> <value>-0.8</value> <property>angle_of_attack</property> </product>
          <product> <value>-1.2</value> <property>fcs/elevator-pos-rad</property> </product>
        </sum>
      </product></function></axis>
    </aerodynamics>
  </aerial>]]></text></custom>
  <worldbody><body name="hull" pos="0 0 50">
    <freejoint/>
    <inertial pos="0 0 0" mass="4" diaginertia="0.2 0.15 0.3"/>
    <site name="fl" pos="0.3 0.3 0"/> <site name="fr" pos="0.3 -0.3 0"/>
    <site name="rl" pos="-0.4 0.3 0"/> <site name="rr" pos="-0.4 -0.3 0"/>
    <site name="push" pos="-0.5 0 0" zaxis="1 0 0"/>
  </body></worldbody>
  <actuator>
    <motor name="fl" site="fl" gear="0 0 1 0 0 0.02" ctrlrange="0 16"/>
    <motor name="fr" site="fr" gear="0 0 1 0 0 -0.02" ctrlrange="0 16"/>
    <motor name="rl" site="rl" gear="0 0 1 0 0 -0.02" ctrlrange="0 16"/>
    <motor name="rr" site="rr" gear="0 0 1 0 0 0.02" ctrlrange="0 16"/>
    <motor name="push" site="push" gear="0 0 1 0 0 0.02" ctrlrange="0 15"/>
  </actuator>
</mujoco>"#;

/// That of the standard atmosphere at a height of 50 m.
const DENSITY: f64 = 1.219_13;
const ELEVATOR: f64 = 0.4;
/// The limits by the names of the controls.
const LIMITS: [(&str, f64, f64); 4] = [
    ("front", 0.0, 16.0),
    ("rear", 0.0, 16.0),
    ("push", 0.0, 15.0),
    ("elevator", -ELEVATOR, ELEVATOR),
];

struct Quadplane {
    model: Arc<Model<f64>>,
    loaded: Loaded,
}

impl Quadplane {
    fn new() -> Self {
        let loaded = Loader::new().load_text(MODEL, "quadplane.xml").expect("it loads");
        Self { model: Arc::new(loaded.model.clone()), loaded }
    }

    /// Level flight with this speed and pitch. Both rotors of a pair do the same.
    fn trim(&self, speed: f64, pitch: f64) -> Trim {
        let mut trim = Trim::new(&self.model, 1, Flight::level(speed));
        trim.flight.angle_of_attack = Number::Given(pitch);
        trim.flight.bank = Number::Given(0.0);
        // The torque of the pusher needs an aileron, which this model does not have.
        trim.axes = Axes::LONGITUDINAL;
        let all = Control::actuators(&self.model);
        let pair = |name, first: usize| {
            Control::together(name, all[first..first + 2].to_vec()).expect("there are two")
        };
        let spec = &self.loaded.builder.aircraft()[0];
        let elevator = Control::property(&self.model, 0, spec, "fcs/elevator-pos-rad");
        let mut elevator =
            elevator.expect("it is there").with_value(Number::free(0.0, -ELEVATOR, ELEVATOR));
        "elevator".clone_into(&mut elevator.name);
        trim.controls = vec![pair("front", 0), pair("rear", 2), all[4].clone(), elevator];
        trim
    }

    fn sweep(&self, threads: usize) -> Map {
        let sweep = Sweep::new(vec![
            Axis::even("speed", 0.0, 24.0, 25),
            Axis::even("pitch", -0.19, 0.41, 21),
        ]);
        let evaluator = Evaluator::new(Arc::clone(&self.model));
        let start = State::new(&*self.model);
        let describe = |values: &[f64]| Ok(self.trim(values[0], values[1]));
        sweep.expect("it is small").run(&evaluator, threads, &start, describe).expect("it runs")
    }
}

/// What the elevator could be for this flight, if only these controls had their limits: the
/// least and the most, where the least is above the most if there is none. The rest follows
/// from it by the balance of forces and torques.
fn elevators(speed: f64, pitch: f64, is_limited: [bool; 4]) -> [f64; 2] {
    let weight = 4.0 * 9.81;
    let (sin, cos) = pitch.sin_cos();
    let cl = match pitch {
        _ if pitch <= 0.25 => 0.2 + 4.4 * pitch,
        _ if pitch <= 0.35 => 1.3 - 4.0 * (pitch - 0.25),
        _ => 0.9 * (1.57 - pitch) / (1.57 - 0.35),
    };
    let force = 0.5 * DENSITY * speed * speed * 0.4;
    let (lift, drag) = (force * cl, force * (0.05 + 0.06 * cl * cl));
    // Each with the part that is there without the elevator, and that for each radian of it.
    let up = [weight * cos - drag * sin - lift * cos, -force * 0.4 * cos];
    let nose_up = [force * 0.2 * (0.05 - 0.8 * pitch), force * 0.2 * -1.2];
    let front = [0, 1].map(|part| (0.4 * up[part] - nose_up[part]) / 0.7 / 2.0);
    let rear = [0, 1].map(|part| (0.3 * up[part] + nose_up[part]) / 0.7 / 2.0);
    let push = [weight * sin - lift * sin + drag * cos, -force * 0.4 * sin];
    let (mut least, mut most) = (f64::NEG_INFINITY, f64::INFINITY);
    let needs = [front, rear, push, [0.0, 1.0]].into_iter().zip(LIMITS).zip(is_limited);
    for (([alone, slope], (_, lower, upper)), is_limited) in needs {
        if !is_limited {
            continue;
        }
        let ends = [(lower - alone) / slope, (upper - alone) / slope];
        if slope.abs() < 1e-12 {
            if !(lower..=upper).contains(&alone) {
                return [f64::INFINITY, f64::NEG_INFINITY];
            }
            continue;
        }
        least = least.max(ends[0].min(ends[1]));
        most = most.min(ends[0].max(ends[1]));
    }
    [least, most]
}

#[test]
fn a_quadplane_has_the_corridor_of_its_balance() {
    let map = Quadplane::new().sweep(4);
    let mut possible = 0;
    for point in map.points() {
        let (speed, pitch) = (point.values[0], point.values[1]);
        let [least, most] = elevators(speed, pitch, [true; 4]);
        // No point is so close to the edge that rounding, or the density, could change it.
        assert!((least - most).abs() > 1e-4, "{speed} m/s, {pitch} rad: {least} {most}");
        let is_possible = least <= most;
        possible += usize::from(is_possible);
        assert_eq!(point.mark() == Mark::Steady, is_possible, "{speed} {pitch}: {}", point.found);
        match point.mark() {
            Mark::Steady => {
                let elevator = point.found.value("elevator").expect("it is free");
                assert!(elevator > least - 1e-6 && elevator < most + 1e-6, "{elevator}");
            }
            // Without the limit that is named, less is missing, or nothing.
            Mark::Limit { name, is_upper } => {
                let number = LIMITS.iter().position(|(limit, ..)| *limit == name);
                let number = number.expect("it is one of these");
                let value = point.found.value(name).expect("it is free");
                let limit = if is_upper { LIMITS[number].2 } else { LIMITS[number].1 };
                assert!((value - limit).abs() < 1e-9, "{name} {value}");
                let mut others = [true; 4];
                others[number] = false;
                let [free_least, free_most] = elevators(speed, pitch, others);
                let (gap, free_gap) = (least - most, free_least - free_most);
                assert!(free_gap < gap, "{speed} {pitch} {name}: {free_gap} {gap}");
            }
            other => panic!("{speed} {pitch}: {other}"),
        }
    }
    // Both kinds are there.
    assert!(possible > 200 && possible < map.points().len() - 200, "{possible}");
    // In a hover the pusher can hold the nose up to asin(15 / 39.24), and not down at all.
    assert_eq!(map.possible(1, &[0, 0]).len(), 1);
    let [[lower, upper]] = map.possible(1, &[0, 0])[..] else { panic!("there is one") };
    let highest = (15.0_f64 / (4.0 * 9.81)).asin();
    assert!(lower.abs() < 0.021 && upper <= highest && upper > highest - 0.03, "{lower} {upper}");
    // At a high speed the wing carries all, and only few attitudes are left.
    let [[lower, upper]] = map.possible(1, &[24, 0])[..] else { panic!("there is one") };
    assert!(upper - lower < 0.1, "{lower} {upper}");
}

#[test]
fn a_map_is_the_same_with_any_number_of_threads() {
    let quadplane = Quadplane::new();
    let (one, many) = (quadplane.sweep(1), quadplane.sweep(7));
    for (one, other) in one.points().iter().zip(many.points()) {
        assert_eq!(one.mark(), other.mark());
        assert_eq!(one.found.state, other.found.state);
    }
    // To go on from a neighbour is there to reach more regions, not to save work: most points need
    // about 40 evaluations either way. One to three that are hard need about 530, and the last
    // digits of a processor decide which. So both sums are near 11,000, in either order. But a
    // neighbour that leads the searches astray would cost much more.
    let effort = |found: &rustaerial_analysis::Found| found.evaluations;
    let continued: usize = one
        .points()
        .iter()
        .filter(|point| point.found.is_steady())
        .map(|point| effort(&point.found))
        .sum();
    let start = State::new(&*quadplane.model);
    let steady = one.points().iter().filter(|point| point.found.is_steady());
    let alone = steady.map(|point| {
        let trim = quadplane.trim(point.values[0], point.values[1]);
        let trimmer = Trimmer::new(Arc::clone(&quadplane.model), &trim);
        effort(&trimmer.expect("it is possible").find(&start).expect("the start is right"))
    });
    let alone: usize = alone.sum();
    assert!(continued < 2 * alone, "{continued} {alone}");
}

#[test]
fn a_map_can_have_linear_models() {
    let quadplane = Quadplane::new();
    let map = quadplane.sweep(4);
    let asked = Linearization::new(&quadplane.model);
    let evaluator = Evaluator::new(Arc::clone(&quadplane.model));
    let models = map.analyse(&evaluator, 4, |evaluator, point| {
        Linearizer::with_evaluator(evaluator.clone(), &asked)?.at(&point.found.state)
    });
    assert_eq!(models.len(), map.points().len());
    for (point, linear) in map.points().iter().zip(models) {
        assert_eq!(linear.is_some(), point.found.is_steady());
        let Some(linear) = linear else { continue };
        let linear = linear.expect("it has a model");
        // Nothing but the torque of the pusher is left.
        let moving = linear.states.iter().zip(&linear.drift);
        for (state, rate) in moving.filter(|(state, _)| state.name == "speed up") {
            assert!(rate.abs() < 1e-8, "{} {rate}", state.name);
        }
    }
}

#[test]
fn what_cannot_be_swept_says_why() {
    let quadplane = Quadplane::new();
    let evaluator = Evaluator::new(Arc::clone(&quadplane.model));
    let start = State::new(&*quadplane.model);
    let text = |result: Result<Map, TrimError>| result.expect_err("it is wrong").to_string();
    let speeds = vec![Axis::new("speed", vec![5.0, -3.0])];
    let sweep = Sweep::new(speeds).expect("it is a grid");
    let wrong = sweep.run(&evaluator, 2, &start, |values| {
        Ok(quadplane.trim(5.0, if values[0] > 0.0 { 0.0 } else { f64::NAN }))
    });
    let wrong = text(wrong);
    assert!(wrong.starts_with("at speed -3: "), "{wrong}");
    let large = Sweep::new(vec![Axis::even("speed", 0.0, 1.0, 1000); 2]).expect("it is a grid");
    let large = text(large.run(&evaluator, 2, &start, |_| Ok(quadplane.trim(0.0, 0.0))));
    assert!(large.contains("too much memory"), "{large}");
}

#[test]
fn a_region_behind_points_that_fail_is_found() {
    let quadplane = Quadplane::new();
    let start = State::new(&*quadplane.model);
    let evaluator = Evaluator::new(Arc::clone(&quadplane.model));
    let find = |trim: &Trim| {
        let mut trimmer = Trimmer::with_evaluator(evaluator.clone(), trim).expect("it is possible");
        trimmer.find(&start).expect("the start is right")
    };
    let last = find(&quadplane.trim(24.0, 0.0));
    // A search of two rounds gets only to what is near its start, and that is the last point.
    let describe = |speed: f64| {
        let mut trim = quadplane.trim(speed, 0.0);
        trim.begin_at(&last);
        trim.search = Search { tolerance: 1e-8, rounds: 2, restarts: 0, slides: 0 };
        trim
    };
    let speeds: Vec<_> = (120..=240).map(|tenths| f64::from(tenths) / 10.0).collect();
    let alone = speeds.iter().filter(|speed| find(&describe(**speed)).is_steady()).count();
    assert!((1..40).contains(&alone), "{alone}");
    // So the others are only found one after the other from those behind them.
    let sweep = Sweep::new(vec![Axis::new("speed", speeds)]).expect("it is small");
    let map = sweep.run(&evaluator, 4, &start, |values| Ok(describe(values[0])));
    let map = map.expect("it runs");
    assert!(map.points().iter().all(|point| point.found.is_steady()));
}

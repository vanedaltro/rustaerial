//! When sensors measure, and when readings arrive.

use rustaerial_math::Real;
use rustaerial_model::{Interpolation, SensorFault, SensorKind, SensorTiming};

use crate::{Copy, numbers, origin, sensor, stored, wheel};

/// Steps of 1/512 s, as in `sensors.py`.
const TIMESTEP: f64 = 1.0 / 512.0;

fn timed(timing: SensorTiming) -> rustaerial_model::ModelBuilder {
    let (mut builder, body) = wheel(200.0, TIMESTEP);
    builder.add_sensor(rustaerial_model::SensorSpec {
        timing,
        ..sensor(SensorKind::Gyroscope, origin(body))
    });
    builder
}

fn readings_arrive_as_in_mujoco<T: Real>(tolerance: f64) {
    let stored = stored();
    for case in stored["timing"].as_array().unwrap() {
        let seconds = |name: &str| case[name].as_f64().unwrap() * TIMESTEP;
        let builder = timed(SensorTiming {
            period: seconds("period"),
            phase: seconds("phase"),
            delay: seconds("delay"),
            interpolation: match case["interpolation"].as_str().unwrap() {
                "zoh" => Interpolation::Hold,
                "linear" => Interpolation::Linear,
                _ => Interpolation::Cubic,
            },
            history: Some(usize::try_from(case["history"].as_u64().unwrap()).unwrap()),
        });
        let mut copy = Copy::<T>::new(&builder);
        copy.state.velocities[0] = T::from_f64(3.0);
        // As after a reset, where the clock of the ring begins again soon.
        copy.state.steps = (1 << 24) - 20;
        for (step, expected) in numbers(&case["readings"]).into_iter().enumerate() {
            let found = copy.step()[2].to_f64();
            let mut settings = case.clone();
            settings["readings"].take();
            let error = (found - expected).abs();
            assert!(error < tolerance, "{settings}, step {step}: {found} for {expected}");
        }
    }
}

#[test]
fn rates_and_delays_are_those_of_mujoco() {
    readings_arrive_as_in_mujoco::<f64>(1e-11);
    readings_arrive_as_in_mujoco::<f32>(1e-4);
}

fn a_sensor_never_measures_late<T: Real>() {
    // The rates, and the exact steps from one measurement to the next as a fraction.
    let fast = [(150.0, 4, 3), (75.0, 8, 3), (7.0, 200, 7)];
    let slow = [(24.0, 125, 6), (144.0, 125, 36), (350.0, 10, 7)];
    for (timestep, rates) in [(0.005, fast), (0.002, slow)] {
        let (mut builder, body) = wheel(0.0, timestep);
        for (rate, ..) in rates {
            let mut spec = sensor(SensorKind::Gyroscope, origin(body));
            spec.timing.period = 1.0 / rate;
            builder.add_sensor(spec);
        }
        let mut copy = Copy::<T>::new(&builder);
        let mut before = [0; 3];
        for step in 0..150_000_u32 {
            copy.step();
            for (index, (rate, steps, parts)) in rates.into_iter().enumerate() {
                let samples = copy.samples(index);
                let is_new = samples != before[index];
                // The first step that begins when the next one is due, or later.
                let due = (before[index] * steps).div_ceil(parts);
                assert_eq!(is_new, step == due, "{rate} Hz, {timestep} s, step {step}");
                before[index] = samples;
            }
        }
    }
}

#[test]
fn a_sensor_measures_on_time_for_as_long_as_it_runs() {
    a_sensor_never_measures_late::<f64>();
    a_sensor_never_measures_late::<f32>();
}

#[test]
fn a_step_input_appears_after_the_delay() {
    // 20 ms.
    let (mut builder, body) = wheel(0.0, 0.002);
    let mut spec = sensor(SensorKind::Gyroscope, origin(body));
    spec.timing.delay = 0.02;
    builder.add_sensor(spec);
    let mut copy = Copy::<f64>::new(&builder);
    for _ in 0..50 {
        assert_eq!(copy.step()[2], 0.0);
    }
    copy.state.velocities[0] = 1.0;
    // The step that begins now measures it, and the one that begins 20 ms later shows it.
    for _ in 0..10 {
        assert_eq!(copy.step()[2], 0.0);
    }
    assert_eq!(copy.step()[2], 1.0);
    assert_eq!(copy.age(0), Some(11));
}

/// The same with a copy that has another delay than its model. The sensor remembers no more
/// than the model needs, so it cannot be later than that.
#[test]
fn each_copy_can_have_its_own_delay() {
    for (factor, steps) in [(0.5, 5), (0.1, 1), (1.0, 10), (3.0, 10)] {
        let (mut builder, body) = wheel(0.0, 0.002);
        let mut spec = sensor(SensorKind::Gyroscope, origin(body));
        spec.timing.delay = 0.02;
        builder.add_sensor(spec);
        let mut copy = Copy::<f64>::new(&builder);
        copy.state.variation.sensor_delays[0] = factor;
        for _ in 0..50 {
            copy.step();
        }
        copy.state.velocities[0] = 1.0;
        for step in 0..steps {
            assert_eq!(copy.step()[2], 0.0, "{factor}: {step}");
        }
        assert_eq!(copy.step()[2], 1.0, "{factor}");
    }
}

#[test]
fn a_new_reading_can_be_told_from_an_old_one() {
    let builder = timed(SensorTiming {
        period: 2.5 * TIMESTEP,
        delay: 4.0 * TIMESTEP,
        ..SensorTiming::default()
    });
    let mut copy = Copy::<f64>::new(&builder);
    copy.state.velocities[0] = 3.0;
    assert_eq!((copy.samples(0), copy.age(0)), (0, None));
    // The steps 0, 3, 5, 8, 10 ... measure, and each reading arrives 4 steps later.
    let measured = [0_u32, 3, 5, 8, 10, 13, 15];
    let mut before = 0.0;
    for step in 0..18_u32 {
        let reading = copy.step()[2];
        let arrived = measured.iter().filter(|&&measured| measured + 4 <= step).count();
        assert_eq!(copy.samples(0) as usize, arrived, "step {step}");
        let is_new = measured.iter().any(|&measured| measured + 4 == step);
        assert_eq!(reading != before, is_new, "step {step}");
        let age = arrived.checked_sub(1).map(|last| step + 1 - measured[last]);
        assert_eq!(copy.age(0), age);
        before = reading;
    }
}

#[test]
fn the_number_of_readings_never_goes_back_to_zero() {
    let mut copy = Copy::<f32>::new(&timed(SensorTiming::default()));
    copy.step();
    copy.state.sensor_memory[rustaerial_model::SensorMemory::SAMPLES] = 16_777_214.0;
    let counts = [(); 3].map(|()| {
        copy.step();
        copy.samples(0)
    });
    assert_eq!(counts, [16_777_215, 1, 2]);
}

/// What a wheel that turns faster by one in each step shows, with a fault from step 20 to
/// step 40.
fn with_fault(timing: SensorTiming, fault: SensorFault<f64>) -> Vec<(f64, u32)> {
    let mut copy = Copy::<f64>::new(&timed(timing));
    (0..60)
        .map(|step| {
            copy.state.positions[0] = 0.0;
            copy.state.velocities[0] = f64::from(step);
            copy.state.sensor_faults[0] =
                if (20..40).contains(&step) { fault } else { SensorFault::None };
            let shown = copy.step()[2];
            (shown, copy.samples(0))
        })
        .collect()
}

#[test]
fn sensors_fail_and_recover() {
    let now = SensorTiming::default();
    let late = SensorTiming { delay: 5.0 * TIMESTEP, ..now };
    let shown = |timing, fault| -> Vec<f64> {
        with_fault(timing, fault).into_iter().map(|(shown, _)| shown).collect()
    };
    let samples = |timing, fault| with_fault(timing, fault)[59].1;

    // A reading that sticks keeps arriving, and what was on its way still does.
    let frozen = shown(now, SensorFault::Frozen);
    assert_eq!((frozen[19], frozen[20], frozen[39], frozen[40]), (19.0, 19.0, 19.0, 40.0));
    assert_eq!(samples(now, SensorFault::Frozen), 60);
    let frozen = shown(late, SensorFault::Frozen);
    assert_eq!((frozen[23], frozen[24], frozen[44], frozen[45]), (18.0, 19.0, 19.0, 40.0));
    assert_eq!(samples(late, SensorFault::Frozen), 55);

    // Nothing arrives, and what was on its way is lost.
    let dropped = shown(now, SensorFault::Dropped);
    assert_eq!((dropped[19], dropped[20], dropped[39], dropped[40]), (19.0, 19.0, 19.0, 40.0));
    assert_eq!(samples(now, SensorFault::Dropped), 40);
    let linear = SensorTiming { interpolation: Interpolation::Linear, ..late };
    for timing in [late, linear] {
        let dropped = with_fault(timing, SensorFault::Dropped);
        assert_eq!((dropped[19], dropped[44].0), ((14.0, 15), 14.0));
        assert_eq!(dropped[45], (40.0, 16));
        assert_eq!(dropped[59].1, 30);
    }

    let bias = SensorFault::Biased(rustaerial_math::Vec3::new(7.0, 8.0, 0.5));
    let biased = shown(late, bias);
    assert_eq!((biased[24], biased[25], biased[44], biased[45]), (19.0, 20.5, 39.5, 40.0));
}

/// The specification: a receiver that fails for five seconds.
#[test]
fn a_sensor_that_drops_out_gives_nothing_new_until_it_is_back() {
    // 5 readings per second, 0.2 s late.
    let timing = SensorTiming { period: 0.2, delay: 0.2, ..SensorTiming::default() };
    let mut copy = Copy::<f64>::new(&timed(timing));
    copy.state.velocities[0] = 3.0;
    let mut run = |seconds: u32, fault| {
        let before = copy.samples(0);
        copy.state.sensor_faults[0] = fault;
        for _ in 0..seconds * 512 {
            copy.step();
        }
        copy.samples(0) - before
    };
    assert!(run(5, SensorFault::None) >= 23);
    assert_eq!(run(5, SensorFault::Dropped), 0);
    assert!(run(5, SensorFault::None) >= 23);
}

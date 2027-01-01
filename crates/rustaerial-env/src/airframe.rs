//! The control values with which a vehicle hovers.

use rustaerial_math::Real;
use rustaerial_model::{Stages, State};
use rustaerial_sim::multirotor::Airframe;

use crate::Setup;

impl<T: Real> Setup<T> {
    /// The control values with which a vehicle hovers level in still air, as this copy has
    /// it: with its masses, rotors, batteries and density of the air. They are in the order
    /// of [`Vehicle::actuators`](crate::Vehicle::actuators); actuators that lift nothing get zero.
    ///
    /// This is for tests and for the start of a search, not for every step: it allocates.
    ///
    /// # Errors
    ///
    /// Says why it cannot hover.
    pub fn hover(&self, agent: usize, state: &State<T>) -> Result<Vec<T>, String> {
        let vehicle = self.vehicles.get(agent).ok_or("there is no such vehicle")?;
        let stages = rustaerial_sim::with_model_stages(&self.model, Stages::new());
        let frame = Airframe::new(&self.model, &stages, vehicle, Some(state))?;
        let weight = frame.mass * self.model.options().gravity.norm();
        if frame.most_thrust < weight {
            return Err(format!(
                "its rotors lift {} N while level, and it weighs {weight} N",
                frame.most_thrust
            ));
        }
        let mut controls = vec![T::ZERO; vehicle.actuators.len()];
        for rotor in &frame.rotors {
            controls[rotor.slot] = rotor.control(rotor.lift * weight);
        }
        Ok(controls)
    }
}

#[cfg(test)]
mod tests {
    use rustaerial_dynamics::{Workspace, settle_rotors, step};
    use rustaerial_format::Loader;
    use rustaerial_math::{Random, Vec3};
    use rustaerial_sim::multirotor::{Given, Lifter};

    use super::*;
    use crate::draw::Purpose;
    use crate::plan::compile;
    use crate::{Draw, Registry, ResetMode, Task};

    const EXAMPLES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");

    fn compiled(model: &str, random: &str) -> crate::plan::Compiled<f64> {
        let model = if model.starts_with('<') {
            Loader::new().load_text(model, &format!("{EXAMPLES}/it.xml"))
        } else {
            Loader::new().load_file(format!("{EXAMPLES}/{model}"))
        };
        let task = format!(
            "time_limit = 1\naction = 'motor'\nobservation = ['velocity']\nintegrator = 'euler'\n\
             timestep = 0.002\n{random}"
        );
        let (task, reset) = (Task::from_toml(&task).unwrap(), ResetMode::SameStep);
        compile(&task, &model.unwrap().builder, Registry::default(), reset).unwrap()
    }

    fn frame(model: &str) -> Airframe<f64> {
        let plan = compiled(model, "").plan;
        Airframe::new(&plan.setup.model, &plan.stages, &plan.setup.vehicles[0], None).unwrap()
    }

    /// The whole thrust, and the torque.
    fn sums(frame: &Airframe<f64>, thrusts: &[f64]) -> (f64, Vec3<f64>) {
        let rotors = frame.rotors.iter().zip(thrusts);
        rotors.fold((0.0, Vec3::ZERO), |(lift, torque), (rotor, thrust)| {
            (lift + rotor.up * thrust, torque + frame.inertia * rotor.acceleration * *thrust)
        })
    }

    #[test]
    fn a_quadrotor_is_described_by_its_model() {
        let frame = frame("quadrotor.xml");
        assert!((frame.mass - 1.2).abs() < 1e-12);
        let rows = frame.inertia.to_mat3();
        assert!((rows.x.x - 0.01).abs() < 1e-12 && (rows.z.z - 0.02).abs() < 1e-12);
        // Four rotors of 8 N, less if the battery cannot turn them so fast.
        assert!((frame.most_thrust - 32.0).abs() < 0.1, "{}", frame.most_thrust);
        for rotor in &frame.rotors {
            assert!((rotor.lift - 0.25).abs() < 1e-9);
            // 1 N m about x is 1 / (4 * 0.15 m) more or less for each.
            assert!((rotor.turn.x.abs() - 1.0 / 0.6).abs() < 1e-9);
        }
        // The torque of the air for each newton is D cp / (2 pi ct).
        let ratio = 0.24 * 0.045 / (std::f64::consts::TAU * 0.11);
        assert!((frame.rotors[0].turn.z.abs() - 0.25 / ratio).abs() < 1e-6);
        // Hovering takes 2.94 N of each, which are also the most that can be taken away.
        assert!((frame.most_yaw_torque - 1.2 * 9.81 * ratio).abs() < 1e-6);
    }

    #[test]
    fn what_is_possible_is_given_exactly() {
        for model in ["quadrotor.xml", "hexarotor.xml"] {
            let frame = frame(model);
            let mut thrusts = vec![0.0; frame.rotors.len()];
            let (thrust, torque) = (0.5 * frame.most_thrust, Vec3::new(0.3, -0.2, 0.05));
            let given = frame.mix(thrust, torque, &mut thrusts);
            assert_eq!(given, Given { thrust, tilt: 1.0, yaw: 1.0 });
            let (lift, turn) = sums(&frame, &thrusts);
            assert!((lift - thrust).abs() < 1e-9 && (turn - torque).norm() < 1e-9, "{turn:?}");
        }
    }

    /// `least` against the engine: rotors whose motors get no voltage any more. Without the
    /// friction of the motors, which `least` leaves out, it is the same.
    #[test]
    fn rotors_lose_their_thrust_as_slowly_as_expected() {
        for file in ["quadrotor.xml", "hexarotor.xml"] {
            let text = std::fs::read_to_string(format!("{EXAMPLES}/{file}")).unwrap();
            let start = text.find("no_load_current=\"").unwrap();
            let end = start + text[start..].find("\"/>").unwrap() + 1;
            let smooth = format!("{}{}", &text[..start], &text[end..]);
            for (model, most) in [(smooth.as_str(), 0.002), (&text, 0.03)] {
                let plan = compiled(&model[model.find("<mujoco").unwrap()..], "").plan;
                let setup = &plan.setup;
                let vehicle = &setup.vehicles[0];
                let frame = Airframe::new(&setup.model, &plan.stages, vehicle, None).unwrap();
                let rotor = &frame.rotors[0];
                let mut state = State::new(&setup.model);
                let mut workspace = Workspace::new(&setup.model);
                let (slot, speed) = rotor.rotor.unwrap();
                state.rotors[slot].speed = speed * 3.0_f64.sqrt();
                state.controls.fill(0.0);
                for number in 1..=20 {
                    // Held in its place, or the air would not be still for the rotor.
                    state.velocities.fill(0.0);
                    step(&setup.model, &plan.stages, &mut state, &mut workspace).unwrap();
                    let thrust = rotor.thrust(&state, vehicle);
                    let part = thrust / rotor.least(3.0, 0.002 * f64::from(number)) - 1.0;
                    // Steps of 2 ms are not exact either.
                    assert!(part < 0.002 && part > -most, "{file} {number} {most}: {part}");
                }
            }
        }
    }

    #[test]
    fn rotors_that_slow_down_too_slowly_are_balanced() {
        for model in ["quadrotor.xml", "hexarotor.xml"] {
            let frame = frame(model);
            let mut thrusts = vec![0.0; frame.rotors.len()];
            let (mut better, mut same) = (0, 0);
            for number in 0..2000 {
                let mut random = Random::new(4, 0, number, 0);
                let mut next = |most: f64| (2.0 * random.uniform::<f64>() - 1.0) * most;
                let torque = Vec3::new(next(1.0), next(1.0), next(0.1));
                frame.mix(0.3 * frame.most_thrust, torque, &mut thrusts);
                let mixed = thrusts.clone();
                // Nothing to correct.
                frame.balance(&vec![0.0; mixed.len()], &mut thrusts);
                for (now, before) in thrusts.iter().zip(&mixed) {
                    assert!((now - before).abs() < 1e-9);
                }
                let least: Vec<f64> =
                    frame.rotors.iter().map(|rotor| rotor.most * next(0.5).abs()).collect();
                let raised: Vec<f64> =
                    mixed.iter().zip(&least).map(|(thrust, least)| thrust.max(*least)).collect();
                frame.balance(&least, &mut thrusts);
                for ((thrust, least), rotor) in thrusts.iter().zip(&least).zip(&frame.rotors) {
                    assert!((*least..=rotor.most).contains(thrust));
                }
                // How far the turn is beyond what was asked for, about x and y.
                let beyond = |thrusts: &[f64]| {
                    let (_, turn) = sums(&frame, thrusts);
                    let wrong = [(turn.x, torque.x), (turn.y, torque.y)]
                        .map(|(turn, wanted)| turn - turn.clamp(wanted.min(0.0), wanted.max(0.0)));
                    wrong[0].hypot(wrong[1])
                };
                let (before, after) = (beyond(&raised), beyond(&thrusts));
                assert!(after <= before + 1e-9, "{model} {number}: {before} {after}");
                if before > 0.05 {
                    better += u32::from(after < 0.3 * before);
                    same += u32::from(after >= 0.3 * before);
                }
            }
            assert!(better > 10 * same && better > 200, "{model}: {better} {same}");
        }
    }

    /// Whatever is asked for: no rotor leaves its limits, roll and pitch come first, and the
    /// rest is as near as they allow.
    #[test]
    fn the_rule_for_too_much_holds() {
        for model in ["quadrotor.xml", "hexarotor.xml"] {
            let frame = frame(model);
            let mut thrusts = vec![0.0; frame.rotors.len()];
            let (mut tilted, mut lifted, mut turned) = (0, 0, 0);
            for number in 0..5000 {
                let mut random = Random::new(3, 0, number, 0);
                let mut next = |most: f64| (2.0 * random.uniform::<f64>() - 1.0) * most;
                let thrust = (next(1.0) + 1.0) * frame.most_thrust * 0.6;
                let torque = Vec3::new(next(6.0), next(6.0), next(0.8));
                // Half of them without one about z, which can move a rotor away from a limit
                // that the others needed.
                let is_level = number % 2 == 0;
                let torque = if is_level { Vec3 { z: 0.0, ..torque } } else { torque };
                let given = frame.mix(thrust, torque, &mut thrusts);
                let limits = frame.rotors.iter().zip(&thrusts);
                for (rotor, thrust) in limits.clone() {
                    assert!((0.0..=rotor.most).contains(thrust), "{thrust}");
                }
                let (lift, turn) = sums(&frame, &thrusts);
                let expected = Vec3::new(torque.x, torque.y, 0.0) * given.tilt
                    + Vec3::new(0.0, 0.0, torque.z * given.yaw);
                assert!((turn - expected).norm() < 1e-9, "{turn:?} {expected:?}");
                assert!((lift - given.thrust).abs() < 1e-9);
                // Less is given only if a rotor is at a limit.
                let is_full = |(rotor, thrust): (&Lifter<f64>, &f64)| {
                    *thrust < 1e-9 || *thrust > rotor.most - 1e-9
                };
                let is_all = given == Given { thrust, tilt: 1.0, yaw: 1.0 };
                assert!(
                    is_all || !is_level && given.yaw == 1.0 || limits.clone().any(is_full),
                    "{given:?}"
                );
                if given.tilt < 1.0 && is_level {
                    // One rotor at each end, or more torque would be possible.
                    assert!(limits.clone().any(|(_, thrust)| *thrust < 1e-9));
                    assert!(limits.clone().any(|(rotor, thrust)| *thrust > rotor.most - 1e-9));
                    tilted += 1;
                }
                lifted += u32::from(given.thrust != thrust);
                turned += u32::from(given.yaw < 1.0);
            }
            assert!(tilted > 100 && lifted > 100 && turned > 100, "{tilted} {lifted} {turned}");
        }
    }

    const DIFFERENCES: &str = "[[random]]\nterm = 'mass'\nfactor = [0.7, 1.3]\n\
        [[random]]\nterm = 'inertia'\nfactor = [0.5, 1.5]\n\
        [[random]]\nterm = 'center_of_mass'\noffset = [-0.02, 0.02]\n\
        [[random]]\nterm = 'motor'\nthrust = [0.8, 1.2]\ntorque = [0.8, 1.2]\n\
        speed_constant = [0.9, 1.1]\nresistance = [0.8, 1.2]\n\
        [[random]]\nterm = 'battery'\ncapacity = [0.8, 1.2]\nvoltage = [0.95, 1.05]\n\
        resistance = [0.5, 2]\n\
        [[random]]\nterm = 'air'";

    /// The engine agrees: with the calculated controls the vehicle neither falls nor turns, for
    /// each meaning that a control value can have.
    #[test]
    fn hovering_stays_computable_whatever_was_drawn() {
        let throttle = r#"<mujoco>
          <custom><text name="rustaerial"><![CDATA[
            <aerial version="1">
              <battery name="pack" cells="4" capacity="1.5 Ah" resistance="0.012"/>
              <default><rotor diameter="0.24" inertia="4e-5" ct="0.11" cp="0.045"
                command="throttle" battery="pack">
                <motor kv="920 rpm/V" resistance="0.12" no_load_current="0.6"/></rotor></default>
              <rotor name="r1" actuator="m1" spin="cw"/><rotor name="r2" actuator="m2" spin="ccw"/>
              <rotor name="r3" actuator="m3" spin="cw"/><rotor name="r4" actuator="m4" spin="ccw"/>
            </aerial>]]></text></custom>
          <worldbody><body name="it"><freejoint/>
            <inertial pos="0 0 0" mass="1.2" diaginertia="0.01 0.01 0.02"/>
            <site name="s1" pos="0.15 0.15 0"/><site name="s2" pos="-0.15 0.15 0"/>
            <site name="s3" pos="-0.15 -0.15 0"/><site name="s4" pos="0.15 -0.15 0"/>
          </body></worldbody>
          <actuator>
            <motor name="m1" site="s1" gear="0 0 1 0 0 0" ctrlrange="0 1"/>
            <motor name="m2" site="s2" gear="0 0 1 0 0 0" ctrlrange="0 1"/>
            <motor name="m3" site="s3" gear="0 0 1 0 0 0" ctrlrange="0 1"/>
            <motor name="m4" site="s4" gear="0 0 1 0 0 0" ctrlrange="0 1"/>
          </actuator></mujoco>"#;
        let speed = throttle
            .replace("command=\"throttle\"", "command=\"speed\"")
            .replace("ctrlrange=\"0 1\"", "ctrlrange=\"0 900\"");
        // The voltage under load depends on all rotors, which the throttle leaves out.
        for (model, most) in
            [("quadrotor.xml", 1e-3), ("hexarotor.xml", 1e-3), (&speed, 1e-3), (throttle, 0.06)]
        {
            let plan = compiled(model, DIFFERENCES).plan;
            let setup = &plan.setup;
            let mut workspace = Workspace::new(&setup.model);
            for env in 0..300 {
                let mut state = State::new(&setup.model);
                for (index, term) in plan.random.iter().enumerate() {
                    let draw = Draw::new(11, env, 0, Purpose::Random(index));
                    term.start(setup, &draw, &mut state);
                }
                assert!(state.masses.iter().all(|mass| mass.check().is_ok()));
                state.controls = setup.hover(0, &state).unwrap();
                settle_rotors(&setup.model, &plan.stages, &mut state, &mut workspace).unwrap();
                step(&setup.model, &plan.stages, &mut state, &mut workspace).unwrap();
                let (fall, turn) = (state.velocities[2] / 0.002, &state.velocities[3..6]);
                assert!(fall.abs() / 9.81 < most, "{env}: {fall} m/s^2");
                let turn = turn.iter().map(|rate| (rate / 0.002).abs()).fold(0.0, f64::max);
                assert!(turn < most * 30.0, "{env}: {turn} rad/s^2");
            }
        }
    }
}

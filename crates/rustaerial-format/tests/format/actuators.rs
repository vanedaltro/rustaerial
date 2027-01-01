use std::sync::Arc;

use rustaerial_format::{Loaded, Loader, Memory};
use rustaerial_math::Quat;
use rustaerial_model::{Actuator, Dynamics, Joint, Law, Mount, Range, State, Target};
use rustaerial_sim::Simulation;

use crate::compare::{self, Expected, number};
use crate::servos;

/// Compares actuators and keyframes.
pub fn compare(loaded: &Loaded, expected: &mut Expected<'_>) {
    actuators(loaded, expected);
    keyframes(loaded, expected);
}

/// How many actuators MuJoCo has. Ours for rotors at sites come after these.
fn in_mujoco(loaded: &Loaded) -> usize {
    let rotors = loaded.builder.rotors().iter().filter(|rotor| rotor.place.is_some());
    loaded.model.actuators().len() - rotors.count()
}

/// How many control values those have together.
fn controls(loaded: &Loaded) -> usize {
    let actuators = &loaded.model.actuators()[..in_mujoco(loaded)];
    actuators.last().map_or(0, |last| last.controls.end)
}

fn actuators(loaded: &Loaded, expected: &mut Expected<'_>) {
    let model = &loaded.model;
    let actuators = &model.actuators()[..in_mujoco(loaded)];
    expected.names("actuator", (0..actuators.len()).map(|number| model.actuator_name(number)));
    expected.same("actuator_gear", actuators.iter().flat_map(|actuator| actuator.gear));
    expected.same("actuator_actearly", actuators.iter().map(|a| f64::from(a.acts_early)));
    expected.same(
        "actuator_actnum",
        actuators.iter().map(|actuator| number(actuator.activations.len())),
    );
    let address = |actuator: &Actuator<f64>| match actuator.activations.clone() {
        own if own.is_empty() => -1.0,
        own => number(own.start),
    };
    expected.same("actuator_actadr", actuators.iter().map(address));

    servos::compare(model, expected);
    // Those with another law are done.
    let kinds = expected.numbers("actuator_dyntype");
    let dynamics = |actuator: &Actuator<f64>| match actuator.dynamics {
        Dynamics::None => (0.0, None),
        Dynamics::Integrator => (1.0, None),
        Dynamics::Filter(time) => (2.0, Some(time)),
        Dynamics::ExactFilter(time) => (3.0, Some(time)),
    };
    let is_affine = |actuator: &Actuator<f64>| actuator.law.is_none();
    let ours: Vec<_> = actuators
        .iter()
        .zip(&kinds)
        .map(|(own, &kind)| if is_affine(own) { dynamics(own).0 } else { kind })
        .collect();
    expected.close("actuator_dyntype", &kinds, &ours);
    // MuJoCo keeps numbers that have no effect.
    let times: Vec<_> = expected.numbers("actuator_dynprm").chunks(10).map(|row| row[0]).collect();
    let ours: Vec<_> =
        actuators.iter().zip(&times).map(|(a, &time)| dynamics(a).1.unwrap_or(time)).collect();
    expected.close("actuator_dynprm", &times, &ours);
    parameters(expected, "gain", 1, actuators.iter().map(|own| is_affine(own).then_some(own.gain)));
    parameters(expected, "bias", 0, actuators.iter().map(|own| is_affine(own).then_some(own.bias)));

    limits(
        expected,
        "actuator_ctrl",
        actuators.iter().flat_map(|own| servos::control_ranges(model, own)),
    );
    limits(expected, "actuator_force", actuators.iter().map(|actuator| actuator.force_range));
    limits(expected, "actuator_act", actuators.iter().map(|actuator| actuator.activation_range));
    limits(expected, "jnt_actfrc", model.joints().iter().map(|joint| joint.actuator_force_range));
    targets(loaded, expected);
}

/// Compares the numbers of a gain or bias. Of one that is not affine, only the
/// first `constant` numbers count.
fn parameters(
    expected: &mut Expected<'_>,
    name: &str,
    constant: usize,
    ours: impl Iterator<Item = Option<[f64; 3]>>,
) {
    let kinds = expected.numbers(&format!("actuator_{name}type"));
    let array = format!("actuator_{name}prm");
    let rows = expected.numbers(&array);
    let theirs = rows.chunks(10).zip(kinds).zip(ours);
    let (theirs, ours): (Vec<_>, Vec<_>) = theirs
        .filter_map(|((row, kind), ours)| {
            let count = if kind == 1.0 { 3 } else { constant };
            let part = |index| if index < count { row[index] } else { 0.0 };
            ours.map(|ours| (std::array::from_fn::<_, 3, _>(part), ours))
        })
        .unzip();
    expected.close(&array, theirs.as_flattened(), ours.as_flattened());
}

/// Compares limits. MuJoCo also keeps those that have no effect.
fn limits(expected: &mut Expected<'_>, name: &str, ours: impl Iterator<Item = Option<Range<f64>>>) {
    let ours: Vec<_> = ours.collect();
    expected.same(&format!("{name}limited"), ours.iter().map(|limits| f64::from(limits.is_some())));
    let array = format!("{name}range");
    let mut ranges = expected.numbers(&array);
    for (range, limits) in ranges.chunks_mut(2).zip(&ours) {
        if limits.is_none() {
            range.fill(0.0);
        }
    }
    let ours = ours.iter().flat_map(|limits| limits.map_or([0.0; 2], |l| [l.lower, l.upper]));
    expected.close(&array, &ranges, &ours.collect::<Vec<_>>());
}

fn targets(loaded: &Loaded, expected: &mut Expected<'_>) {
    let kinds = expected.numbers("actuator_trntype");
    let numbers = expected.numbers("actuator_trnid");
    let sites = &loaded.scene.sites;
    for (index, actuator) in loaded.model.actuators()[..in_mujoco(loaded)].iter().enumerate() {
        let row = [kinds[index], numbers[2 * index], numbers[2 * index + 1]];
        // Several sites can be at the same place, so ours is compared with
        // MuJoCo's site instead of looking for its number.
        let is_site = |number: f64, mount: &Mount<f64>| {
            sites.iter().enumerate().any(|(index, site)| {
                let turn = site.attitude.conjugate() * Quat::from_matrix(mount.frame.rotation);
                compare::number(index) == number
                    && site.body == mount.body
                    && (site.position - mount.frame.position).norm() < 1e-9
                    && turn.rotation_vector().norm() < 1e-9
            })
        };
        // One that turns something has a type of its own.
        let law = actuator.law.map(|law| loaded.model.laws()[law]);
        let is_turn = matches!(law, Some(Law::Orientation(_)));
        let [joint_kind, site_kind] = if is_turn { [6.0; 2] } else { [0.0, 4.0] };
        let is_same = match &actuator.target {
            Target::Nothing => false,
            Target::Tendon(tendon) => row == [3.0, number(*tendon), -1.0],
            Target::Body(body) => row == [5.0, number(*body), -1.0],
            Target::Joint { joint, in_parent } => {
                row == [joint_kind + f64::from(*in_parent), number(*joint), -1.0]
            }
            Target::Site(site) => row[0] == 4.0 && is_site(row[1], site) && row[2] == -1.0,
            Target::SiteAgainst { site, reference, .. } => {
                row[0] == site_kind && is_site(row[1], site) && is_site(row[2], reference)
            }
        };
        if !is_same {
            let ours = format!("target of actuator {index}: {:?}", actuator.target);
            expected.close(&ours, &row, &[]);
        }
    }
}

/// What actuators add to a parameter of each velocity, such as `damping`. We add
/// it to that of the joint.
pub fn on_joints(expected: &Expected<'_>, name: &str, joints: &[Joint<f64>]) -> Vec<f64> {
    let mut sums = vec![0.0; joints.len()];
    let gears = expected.numbers("actuator_gear");
    let kinds = expected.numbers("actuator_trntype");
    let targets = expected.numbers("actuator_trnid");
    for (index, value) in expected.numbers(&format!("actuator_{name}")).into_iter().enumerate() {
        for (joint, sum) in sums.iter_mut().enumerate() {
            if kinds[index] < 2.0 && targets[2 * index] == number(joint) {
                *sum += value * gears[6 * index].powi(2);
            }
        }
    }
    let each = joints.iter().zip(sums);
    each.flat_map(|(joint, sum)| std::iter::repeat_n(sum, joint.kind.velocities())).collect()
}

fn keyframes(loaded: &Loaded, expected: &mut Expected<'_>) {
    let keys = &loaded.scene.keyframes;
    expected.names("key", keys.iter().map(|key| key.name.as_str()));
    expected.same("key_time", keys.iter().map(|key| key.time));
    expected.same("key_qpos", keys.iter().flat_map(|key| key.positions.clone()));
    expected.same("key_qvel", keys.iter().flat_map(|key| key.velocities.clone()));
    expected
        .same("key_ctrl", keys.iter().flat_map(|key| key.controls[..controls(loaded)].to_vec()));
    expected.same("key_act", keys.iter().flat_map(|key| key.activations.clone()));
}

#[test]
fn actuators_are_those_of_mujoco() {
    compare::folder("actuators");
}

fn load(text: &str) -> Loaded {
    Loader::new().with_files(&Memory::new()).load_text(text, "a.xml").unwrap()
}

/// A hinge, a slide, a site and some actuators.
fn with_actuators(actuators: &str) -> Loaded {
    load(&format!(
        "<mujoco><worldbody><body name='b'><joint name='j'/><joint name='s' type='slide'/>\
         <inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/><site name='p'/></body></worldbody>\
         <tendon><fixed name='t'><joint joint='j' coef='1'/></fixed></tendon>\
         <actuator>{actuators}</actuator></mujoco>"
    ))
}

#[test]
fn flags_and_groups_turn_off_what_mujoco_turns_off() {
    let model = "<mujoco><option density='1.2' viscosity='0.5' wind='1 0 0'><flag FLAG/></option>
        <worldbody><body>
          <joint name='j' axis='0 1 0' stiffness='2' springref='20' damping='0.7'/>
          <joint name='s' type='slide' axis='1 0 0'/>
          <inertial pos='0.1 0 0' mass='1' diaginertia='0.1 0.2 0.3'/>
        </body></worldbody>
        <actuator>
          <motor joint='j' ctrlrange='0 1' gear='2' damping='0.3'/>
          <motor joint='s' gear='3'/>
        </actuator>
        <keyframe><key qpos='0.1 0.2' qvel='1 2' ctrl='4 5'/></keyframe></mujoco>";
    // The velocities after one step, from MuJoCo 4.2.0.
    for (flag, velocities) in [
        ("", [1.0039815200530442, 2.024208847273324]),
        ("gravity='disable'", [0.9840475700298092, 2.0222501156387134]),
        ("spring='disable'", [1.0005905622531959, 2.024208847273324]),
        ("damper='disable'", [1.0171371399709808, 2.024208847273324]),
        ("spring='disable' damper='disable'", [1.0257123948856084, 2.032558731634611]),
        ("clampctrl='disable'", [1.0448256316936162, 2.024208847273324]),
        ("actuation='disable'", [0.9903668161728537, 1.994208847273324]),
        ("eulerdamp='disable'", [1.0040336916951187, 2.024208847273324]),
    ] {
        let loaded = load(&model.replace("FLAG", flag));
        let key = &loaded.scene.keyframes[0];
        let model = Arc::new(loaded.model);
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        let mut state = State::new(&model);
        state.positions.clone_from(&key.positions);
        state.velocities.clone_from(&key.velocities);
        state.controls.clone_from(&key.controls);
        simulation.states_mut().store(0, &state).unwrap();
        simulation.step(1).unwrap();
        simulation.states().load(0, &mut state).unwrap();
        // Both programs do the same operations, so only rounding differs.
        for (ours, theirs) in state.velocities.iter().zip(velocities) {
            assert!((ours - theirs).abs() < 1e-14, "{flag}: {ours} {theirs}");
        }
    }

    let loaded = load(
        "<mujoco><option actuatorgroupdisable='1 2'/><option actuatorgroupdisable='4'/>
         <default><motor group='2'/></default>
         <worldbody><body><joint name='j'/><inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/>
         </body></worldbody>
         <actuator><motor joint='j'/><motor joint='j' group='0'/><motor joint='j' group='4'/>
         </actuator></mujoco>",
    );
    let is_enabled: Vec<_> = loaded.model.actuators().iter().map(|a| a.is_enabled).collect();
    assert_eq!(is_enabled, [false, true, false]);
}

/// The activation begins outside of its range. All numbers are from MuJoCo 4.2.0.
#[test]
fn activations_stay_as_they_are_without_actuation() {
    let model = "<mujoco><option integrator='INTEGRATOR' GROUP><flag actuation='SWITCH'/></option>
        <worldbody><body><joint name='j'/><inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/>
        </body></worldbody>
        <actuator><general joint='j' dyntype='integrator' actrange='-0.1 0.1' gainprm='3'/>
        </actuator></mujoco>";
    for integrator in ["Euler", "implicitfast", "RK4"] {
        let speed = if integrator == "RK4" { -0.002742 } else { -0.002754 };
        for (switch, group, activation, speed) in [
            ("disable", "", -0.459, 0.0),
            ("enable", "actuatorgroupdisable='0'", -0.1, 0.0),
            ("enable", "", -0.1, speed),
        ] {
            let text = model.replace("INTEGRATOR", integrator).replace("SWITCH", switch);
            let model = Arc::new(load(&text.replace("GROUP", group)).model);
            let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
            let mut state = State::new(&model);
            state.activations[0] = -0.459;
            state.controls[0] = 2.0;
            simulation.states_mut().store(0, &state).unwrap();
            simulation.step(1).unwrap();
            simulation.states().load(0, &mut state).unwrap();
            assert_eq!(state.activations, [activation], "{integrator} {switch} {group}");
            // Only rounding differs.
            assert!((state.velocities[0] - speed).abs() < 1e-15, "{:?}", state.velocities);
        }
    }
}

#[test]
fn what_is_not_simulated_keeps_its_place_and_gives_a_warning() {
    let loaded = with_actuators(
        "<muscle joint='j'/>\n<motor joint='j'/>\n<motor tendon='t'/>\n<adhesion body='b' ctrlrange='0 1'/>\n\
         <general joint='j' gaintype='user'/>\n<general joint='j' dyntype='user' actdim='2'/>\n\
         <motor site='p' cranksite='p'/>\n<motor cranksite='p' slidersite='p' cranklength='1'/>",
    );
    let is_enabled: Vec<_> = loaded.model.actuators().iter().map(|a| a.is_enabled).collect();
    let targets = loaded.model.actuators().iter().map(|a| !matches!(a.target, Target::Nothing));
    let has_effect: Vec<_> = is_enabled.iter().zip(targets).map(|(a, b)| *a && b).collect();
    assert_eq!(has_effect, [false, true, true, true, false, false, true, false]);
    for line in [1, 5, 6, 8] {
        let start = format!("a.xml:{line}:");
        let warnings: Vec<_> = loaded.warnings.messages().iter().map(ToString::to_string).collect();
        assert!(warnings.iter().any(|w| w.starts_with(&start)), "{line}: {warnings:#?}");
    }
}

#[test]
fn keyframes_of_models_with_unknown_actuators_keep_their_motion() {
    let loaded = load(
        "<mujoco><worldbody><body><joint name='j'/><inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/>
         </body></worldbody>
         <actuator><general joint='j' dyntype='user' actdim='2'/></actuator>
         <keyframe><key qpos='3' ctrl='2' act='1 2'/></keyframe></mujoco>",
    );
    let key = &loaded.scene.keyframes[0];
    assert_eq!(
        (&key.positions[..], &key.controls[..], &key.activations[..]),
        (&[3.0][..], &[2.0][..], &[][..])
    );
    assert!(
        loaded.warnings.messages().iter().any(|w| w.to_string().contains("'act' has 2 numbers"))
    );
}

#[test]
fn many_copies_of_actuators_and_keyframes_are_refused_in_time() {
    let body = "<body><joint name='j'/><inertial pos='0 0 0' mass='1' diaginertia='1 1 1'/></body>";
    let model = |count: usize, rest: String| {
        format!(
            "<mujoco><worldbody><replicate count='{count}'>{body}</replicate></worldbody>{rest}</mujoco>"
        )
    };
    for text in [
        model(100_000, format!("<actuator>{}</actuator>", "<motor joint='j'/>".repeat(20_000))),
        model(50_000, format!("<keyframe>{}</keyframe>", "<key/>".repeat(100_000))),
    ] {
        let error = Loader::new().with_files(&Memory::new()).load_text(&text, "a.xml").unwrap_err();
        assert!(
            error.to_string().contains("have more than")
                || error.to_string().contains("has more than"),
            "{error}"
        );
    }
}

//! Contacts, limits and friction loss of model files, compared with MuJoCo. The script
//! `tests/data/contact.py` stores what it finds and calculates.

use std::collections::BTreeMap;
use std::sync::Arc;

use rustaerial_dynamics::{Workspace, forward, step};
use rustaerial_format::{Form, Loaded, Loader, Memory};
use rustaerial_math::Vec3;
use rustaerial_model::{Model, Stages, State};
use serde_json::Value;

const PAIRS: &str = include_str!("../contact/pairs.json");
const FORCES: &str = include_str!("../contact/forces.json");
const REST: &str = include_str!("../contact/rest.json");
const MOTION: &str = include_str!("../contact/motion.json");

fn load(xml: &Value) -> Loaded {
    Loader::new().load_text(xml.as_str().unwrap(), "case.xml").unwrap()
}

fn numbers(value: &Value) -> Vec<f64> {
    match value {
        Value::Array(values) => values.iter().flat_map(numbers).collect(),
        _ => vec![value.as_f64().unwrap()],
    }
}

/// How far two lists of numbers are apart, relative to the size of the numbers.
fn difference(ours: &[f64], theirs: &[f64]) -> f64 {
    assert_eq!(ours.len(), theirs.len());
    let largest = theirs.iter().fold(1.0, |most: f64, value| most.max(value.abs()));
    let differences = ours.iter().zip(theirs).map(|(a, b)| (a - b).abs() / largest);
    // Not a number counts as far apart.
    differences.fold(0.0, |most, own| if own <= most { most } else { own })
}

#[test]
fn the_shapes_that_can_touch_are_those_of_mujoco() {
    let mut cases: BTreeMap<String, Value> = serde_json::from_str(PAIRS).unwrap();
    // A model that one of the others attaches.
    let part = cases.remove("part.xml").unwrap();
    assert!(cases.len() > 40);
    for (title, case) in cases {
        let files = Memory::new()
            .with("main.xml", case["xml"].as_str().unwrap())
            .with("part.xml", part.as_str().unwrap());
        let loaded = Loader::new().with_files(&files).load_file("main.xml").unwrap();
        let model = &loaded.model;
        let found = model.shape_pairs().iter();
        let found: Vec<_> =
            found.map(|pair| pair.shapes.map(|shape| model.shape_name(shape))).collect();
        let expected = case["pairs"].as_array().unwrap();
        let names: Vec<_> = expected
            .iter()
            .map(|pair| [0, 1].map(|at: usize| pair["shapes"][at].as_str().unwrap()))
            .collect();
        assert_eq!(found, names, "{title}");
        for (pair, expected) in model.shape_pairs().iter().zip(expected) {
            let ours = &model.contact_parameters()[pair.parameters];
            assert_eq!(ours.dimensions.count() as u64, expected["dimensions"], "{title}");
            for (name, ours) in [
                ("friction", &ours.friction[..]),
                ("reference", &ours.softness.reference),
                ("impedance", &ours.softness.impedance),
                ("friction_reference", &ours.friction_reference),
                ("margin", &[ours.margin]),
            ] {
                let theirs = numbers(&expected[name]);
                assert!(difference(ours, &theirs) < 1e-14, "{title}: {name} {ours:?} {theirs:?}");
            }
        }
    }
}

struct Case {
    model: Arc<Model<f64>>,
    state: State<f64>,
    expected: Value,
}

fn force_cases() -> BTreeMap<String, Case> {
    let cases: BTreeMap<String, Value> = serde_json::from_str(FORCES).unwrap();
    let start = |expected: Value| {
        let model = Arc::new(load(&expected["xml"]).model);
        let mut state = State::new(&model);
        state.positions = numbers(&expected["start"]["positions"]);
        state.velocities = numbers(&expected["start"]["velocities"]);
        Case { model, state, expected }
    };
    cases.into_iter().map(|(title, expected)| (title, start(expected))).collect()
}

#[test]
fn the_forces_of_constraints_are_those_of_mujoco() {
    for (title, Case { model, state, expected }) in force_cases() {
        let mut workspace = Workspace::new(&model);
        forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        let check = |name: &str, ours: &[f64], theirs: &Value, tolerance: f64| {
            let difference = difference(ours, &numbers(theirs));
            assert!(difference < tolerance, "{title}: {name} {difference:e}\n{ours:?}\n{theirs}");
        };
        let contacts = expected["contacts"].as_array().unwrap();
        assert_eq!(workspace.contacts().len(), contacts.len(), "{title}");
        for (ours, theirs) in workspace.contacts().iter().zip(contacts) {
            let frame = [ours.frame.x, ours.frame.y, ours.frame.z].map(Vec3::to_array);
            check("distance", &[ours.distance], &theirs["distance"], 1e-13);
            check("position", &ours.position.to_array(), &theirs["position"], 1e-13);
            check("frame", frame.as_flattened(), &theirs["frame"], 1e-13);
            check("force", &ours.force, &theirs["force"], 1e-8);
        }
        let theirs = &expected["constraint_forces"];
        check("forces", workspace.constraint_forces(), theirs, 1e-8);
        check("accelerations", workspace.accelerations(), &expected["accelerations"], 1e-8);
    }
}

#[test]
fn motion_with_constraints_is_that_of_mujoco() {
    for (title, Case { model, mut state, expected }) in force_cases() {
        let mut workspace = Workspace::new(&model);
        for number in 0..expected["steps"].as_u64().unwrap() {
            step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
            // The tolerance is zero, so rounding ends the search. That is a success.
            let report = workspace.solver();
            assert!(report.has_converged, "{title}, step {number}: {report:?}");
        }
        for (name, ours) in [("positions", &state.positions), ("velocities", &state.velocities)] {
            let theirs = numbers(&expected["end"][name]);
            let difference = difference(ours, &theirs);
            assert!(difference < 1e-6, "{title}: {name} {difference:e}\n{ours:?}\n{theirs:?}");
        }
    }
}

/// Joints at their limits, and held by friction loss, after ten seconds.
#[test]
fn joints_come_to_rest_where_they_do_in_mujoco() {
    let cases: BTreeMap<String, Value> = serde_json::from_str(REST).unwrap();
    for (title, case) in cases {
        let model = load(&case["xml"]).model;
        let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
        for _ in 0..case["steps"].as_u64().unwrap() {
            step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
        }
        for (name, ours) in [("position", state.positions[0]), ("velocity", state.velocities[0])] {
            let theirs = case[name].as_f64().unwrap();
            assert!((ours - theirs).abs() < 1e-8, "{title}: {name} {ours} {theirs}");
            if title.contains("holds") && name == "velocity" {
                // Rounding aside, it creeps no faster.
                assert!(ours.abs() <= theirs.abs() * (1.0 + 1e-7), "{title}: {ours} {theirs}");
            }
        }
    }
}

/// The force of all contacts on each body, in the world.
fn body_forces(model: &Model<f64>, workspace: &Workspace<f64>) -> Vec<Vec3<f64>> {
    let mut forces = vec![Vec3::ZERO; model.bodies().len()];
    for contact in workspace.contacts() {
        let force = contact.world_force();
        forces[contact.bodies[0]] -= force;
        forces[contact.bodies[1]] += force;
    }
    forces
}

/// Bodies that slide, roll, land and lie on each other, with the usual options of both
/// programs.
#[test]
fn bodies_slide_roll_and_land_as_in_mujoco() {
    let cases: BTreeMap<String, Value> = serde_json::from_str(MOTION).unwrap();
    assert!(cases.len() > 10);
    for (title, case) in cases {
        let Loaded { model, scene, .. } = load(&case["xml"]);
        let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
        if let Some(key) = scene.keyframes.first() {
            state.velocities.clone_from(&key.velocities);
        }
        let start = state.positions.clone();
        let mut first_touch = None;
        let mut steps = 0;
        let every = case["every"].as_u64().unwrap();
        for expected in case["positions"].as_array().unwrap() {
            for _ in 0..every {
                step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
                steps += 1;
                if state.record.unwrap().first_touch.is_some() {
                    first_touch = first_touch.or(Some(steps));
                }
            }
            // The specification allows one percent of the way. Both programs end their
            // search for the forces at the same precision, which leaves about 1e-7.
            let expected = numbers(expected);
            let length = |list: &[f64], from: &[f64]| {
                list.iter().zip(from).map(|(a, b)| (a - b) * (a - b)).sum::<f64>().sqrt()
            };
            let (way, error) =
                (length(&expected[..3], &start), length(&state.positions, &expected));
            println!("{title}: {steps} {error:e} {way}");
            assert!(
                error < 1e-5 && error < 0.01 * way.max(1e-3),
                "{title}, step {steps}: {error:e} of {way}"
            );
        }
        assert_eq!(first_touch, case["first_touch"].as_u64(), "{title}");
        assert_eq!(state.record.unwrap().unsolved, 0, "{title}");

        // Sliding bodies jump a little, and their forces with them.
        if title.contains("lie") || title.contains("lands") || title.contains("holds") {
            forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
            let ours: Vec<_> = body_forces(&model, &workspace);
            let ours: Vec<_> = ours.into_iter().flat_map(Vec3::to_array).collect();
            let difference = difference(&ours, &numbers(&case["body_forces"]));
            println!("{title}: force {difference:e}");
            assert!(difference < 1e-3, "{title}: {difference:e} {ours:?}");
        }
    }
}

/// `examples/quadrotor.xml` with its motors off.
#[test]
fn the_example_lies_still_on_the_floor() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
    let model = rustaerial_format::load_file(path).unwrap().model;
    let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
    let mut steps = |count: usize, state: &mut State<f64>| {
        for _ in 0..count {
            step(&model, &Stages::new(), state, &mut workspace).unwrap();
        }
        forward(&model, &Stages::new(), state, &mut workspace).unwrap();
        body_forces(&model, &workspace)[1]
    };
    // It falls from 1 m, a little inclined and turning, so that it has to come to rest.
    state.positions[3..7].copy_from_slice(&[0.999, 0.03, 0.02, 0.0]);
    let norm = state.positions[3..7].iter().map(|part| part * part).sum::<f64>().sqrt();
    state.positions[3..7].iter_mut().for_each(|part| *part /= norm);
    state.velocities[..2].copy_from_slice(&[0.3, 0.2]);
    steps(1500, &mut state);
    let start = state.positions.clone();
    for _ in 0..10 {
        let force = steps(500, &mut state);
        let weight = Vec3::new(0.0, 0.0, 1.2 * 9.81);
        assert!((force - weight).norm() < 1e-3 * weight.z, "{force:?}");
        let creep = state.positions[..3].iter().zip(&start).map(|(now, then)| now - then);
        let creep = creep.map(|way| way * way).sum::<f64>().sqrt();
        assert!(creep < 1e-3, "{creep}");
    }
}

#[test]
fn bodies_that_are_excluded_go_through_each_other() {
    let accelerations = |contact: &str| {
        let text = format!(
            "<mujoco><worldbody><body name='a'><freejoint/><geom size='0.1'/></body>\
             <body name='b' pos='0.05 0 0'><freejoint/><geom size='0.1'/></body></worldbody>\
             <contact>{contact}</contact></mujoco>"
        );
        let model = Loader::new().load_text(&text, "main.xml").unwrap().model;
        let mut workspace = Workspace::new(&model);
        forward(&model, &Stages::new(), &State::new(&model), &mut workspace).unwrap();
        (workspace.contacts().len(), workspace.accelerations().to_vec())
    };
    let falling = [0.0, 0.0, -9.81, 0.0, 0.0, 0.0].repeat(2);
    assert_eq!(accelerations("<exclude body1='b' body2='a'/>"), (0, falling.clone()));
    let (contacts, pushed) = accelerations("");
    assert_eq!(contacts, 1);
    // They push each other apart.
    assert!(pushed[0] < -1.0 && pushed[6] > 1.0, "{pushed:?}");
}

/// A robot of the other format: its shapes, limits and friction.
#[test]
fn robots_touch_and_stop_at_their_limits() {
    let box_of = |name: &str, size: &str| {
        format!("<{name}><geometry><box size='{size}'/></geometry></{name}>")
    };
    let text = format!(
        "<robot name='r'><link name='world'>{}</link>\
         <link name='base'><inertial><mass value='2'/><inertia ixx='.01' iyy='.01' izz='.01' \
         ixy='0' ixz='0' iyz='0'/></inertial>{}{}</link>\
         <link name='arm'><inertial><origin xyz='0.1 0 0'/><mass value='0.1'/><inertia ixx='.001' \
         iyy='.001' izz='.001' ixy='0' ixz='0' iyz='0'/></inertial></link>\
         <joint name='air' type='floating'><parent link='world'/><child link='base'/>\
         <origin xyz='0 0 0.11'/></joint>\
         <joint name='elbow' type='revolute'><parent link='base'/><child link='arm'/>\
         <origin xyz='0 0 1'/><axis xyz='0 1 0'/><limit lower='-0.5' upper='0.25' effort='1' \
         velocity='1'/><dynamics damping='0.05' friction='0.01'/></joint></robot>",
        box_of("collision", "4 4 0.1"),
        box_of("collision", "0.4 0.4 0.1"),
        // What only shows how it looks touches nothing.
        box_of("visual", "9 9 9"),
    );
    let loaded = Loader::new().load_text(&text, "robot.urdf").unwrap();
    let model = &loaded.model;
    assert_eq!(model.shape_pairs().len(), 1);
    assert_eq!(model.friction_losses()[0].loss.force, 0.01);
    let (mut state, mut workspace) = (State::new(model), Workspace::new(model));
    for _ in 0..2000 {
        step(model, &Stages::new(), &mut state, &mut workspace).unwrap();
    }
    // The arm hangs at its limit, which is a little soft.
    assert!((state.positions[7] - 0.25).abs() < 5e-3, "{:?}", state.positions);
    forward(model, &Stages::new(), &state, &mut workspace).unwrap();
    let force = body_forces(model, &workspace)[1];
    assert!((force.z - 2.1 * 9.81).abs() < 1e-3 * 2.1 * 9.81, "{force:?}");
}

/// A file can ask for as many iterations as it likes. The search along a line still ends
/// when it cannot be more exact. The fuzzer found this one, which once took minutes.
#[test]
fn a_file_cannot_make_the_solver_go_on_without_end() {
    const HARD: &str = "solref='0.004 1' solimp='0.99 0.9999 0.0001'";
    const INERTIA: &str =
        "diaginertia='0.004000000000000001 0.004400000000000001 0.0052000000000000015'";
    let text = format!(
        "<mujoco><option cone='elliptic' integrator='RK4' iterations='1000' tolerance='0' \
         ls_iterations='2147483647' ls_tolerance='1e-10'/><worldbody>\
         <geom {HARD} type='plane' size='1 1 1'/>\
         <body pos='0 0 0.099'><freejoint/><inertial pos='0.01 0 0.002' mass='1' {INERTIA}/>\
         <geom {HARD} size='0.1'/><body pos='0.19 0 -0.0055'>\
         <joint axis='0 1 0' pos='-0.1 0 0' range='-1 30' frictionloss='0.02'/>\
         <inertial pos='0 0 0' mass='1' {INERTIA}/><geom {HARD} size='0.1'/></body></body>\
         <body pos='0.02 0.03 0.293'><freejoint/><inertial pos='0 0 0' mass='1' {INERTIA}/>\
         <geom {HARD} size='0.1'/></body>\
         <body pos='0.2 0.16 0.24'>\
         <joint type='ball' pos='0 0 0.4' range='0 1' solreflimit='-3000 -60'/>\
         <inertial pos='0 0 0' mass='1' {INERTIA}/><geom {HARD} size='0.13'/></body>\
         </worldbody></mujoco>"
    );
    let model = Loader::new().load_text(&text, "main.xml").unwrap().model;
    let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
    for _ in 0..10 {
        step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
    }
}

/// All models of this file, saved and loaded again in every form.
/// Another one of the fuzzer. A light ball is 10^10 m large and deep in others, so each
/// iteration brings the solver only a little nearer to its end. Without a limit of our own
/// it goes on for hours.
#[test]
fn a_file_cannot_ask_for_a_solver_without_a_limit() {
    const LIGHT: &str = "mass='1e-06' diaginertia='4e-09 4.4e-09 5.2e-09'";
    let text = format!(
        "<mujoco><option cone='pyramidal' integrator='implicitfast' iterations='2147483647' \
         tolerance='0' ls_iterations='200' ls_tolerance='1e-10'/><worldbody>\
         <geom type='plane' size='1 1 1'/>\
         <body pos='0 0 0.099'><freejoint/><inertial pos='0.01 0 0.002' {LIGHT}/>\
         <geom size='0.1'/><body pos='0.19 0 -0.0055'>\
         <joint axis='0 1 0' pos='-0.1 0 0' range='-1 30' frictionloss='2e-08'/>\
         <inertial pos='0 0 0' {LIGHT}/><geom size='1e10'/></body></body>\
         <body pos='0.02 0.03 0.293'><freejoint/><inertial pos='0 0 0' {LIGHT}/>\
         <geom size='0.1'/></body>\
         <body pos='0.2 0.16 0.24'>\
         <joint type='ball' pos='0 0 0.4' range='0 1' solreflimit='-3000 -60'/>\
         <inertial pos='0 0 0' mass='1' diaginertia='0.004 0.0044 0.0052'/>\
         <geom size='0.13'/></body></worldbody></mujoco>"
    );
    let model = Loader::new().load_text(&text, "main.xml").unwrap().model;
    let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
    // Whether the motion is still finite does not matter.
    let _ = step(&model, &Stages::new(), &mut state, &mut workspace);
    let report = workspace.solver();
    assert_eq!((report.iterations, report.has_converged), (10_000, false));
}

#[test]
fn everything_about_contact_survives_saving() {
    let mut texts = Vec::new();
    for (list, least) in [(PAIRS, 40), (FORCES, 10), (REST, 5), (MOTION, 10)] {
        let cases: BTreeMap<String, Value> = serde_json::from_str(list).unwrap();
        assert!(cases.len() >= least);
        // The model that another one attaches is only text.
        let cases = cases.into_iter().filter(|(_, case)| case.is_object());
        texts.extend(cases.map(|(title, case)| (title, case["xml"].as_str().unwrap().to_owned())));
    }
    let cases: BTreeMap<String, Value> = serde_json::from_str(PAIRS).unwrap();
    let part = cases["part.xml"].as_str().unwrap();
    let load = |text: &str| {
        let files = Memory::new().with("main.xml", text).with("part.xml", part);
        Loader::new().with_files(&files).load_file("main.xml").unwrap()
    };
    for (title, text) in texts {
        let original = load(&text);
        let mut saved = vec![original.document.to_xml()];
        for form in [Form::Portable, Form::Plain] {
            saved.push(original.document.converted(form).remove(0).text);
        }
        for text in saved {
            let again = load(&text);
            assert_eq!(again.model, original.model, "{title}");
            assert_eq!(again.scene, original.scene, "{title}");
        }
    }
}

#[test]
fn heights_can_be_read_from_a_file() {
    let mut content = Vec::new();
    content.extend([3_i32, 2].into_iter().flat_map(i32::to_le_bytes));
    content.extend([1.0_f32, 2.0, 3.0, 4.0, 5.0, 3.0].into_iter().flat_map(f32::to_le_bytes));
    // In a file, the first row is that at the smallest y. In the text it is the last.
    let text = "<mujoco><asset>
        <hfield file='field.bin' size='1 2 8 0.5'/>
        <hfield name='text' size='1 2 8 0.5' nrow='3' ncol='2' elevation='5 3 3 4 1 2'/>
        <hfield name='flat' size='1 2 8 0.5' nrow='2' ncol='2'/>
        </asset><worldbody>
        <geom type='hfield' hfield='field'/><geom type='hfield' hfield='text' pos='9 0 0'/>
        <body><freejoint/><geom size='1'/></body></worldbody></mujoco>";
    let files = Memory::new().with("main.xml", text).with("field.bin", content);
    let loader = Loader::new().with_files(&files);
    let loaded = loader.load_file("main.xml").unwrap();
    assert!(loaded.warnings.is_empty(), "{}", loaded.warnings);
    let fields: Vec<_> = loaded.scene.height_fields.iter().map(|field| &field.grid).collect();
    assert_eq!((fields[0].rows, fields[0].columns), (3, 2));
    assert_eq!(fields[0].heights, [0.0, 2.0, 4.0, 6.0, 8.0, 4.0]);
    assert_eq!(fields[0], fields[1]);
    assert_eq!(fields[2].heights, [0.0; 4]);
    // Only those that something can touch are in the engine.
    assert_eq!(loaded.model.height_fields().len(), 2);
    assert_eq!(loaded.model.heights()[6..], fields[1].heights);
}

#[test]
fn a_picture_gives_a_warning_and_no_terrain() {
    let text = "<mujoco><asset><hfield name='a' size='1 1 1 1' file='a.png'/></asset>\
                <worldbody><geom type='hfield' hfield='a'/><body><freejoint/><geom size='1'/>\
                </body></worldbody></mujoco>";
    let files = Memory::new().with("main.xml", text).with("a.png", "");
    let loader = Loader::new().with_files(&files);
    let loaded = loader.load_file("main.xml").unwrap();
    let expected = "main.xml:1:48: warning: <hfield>: height fields from pictures are not \
                    supported, so this one has no effect; MuJoCo's own binary format and \
                    'elevation' are";
    assert_eq!(loaded.warnings.to_string(), expected);
    assert!(loaded.scene.shapes.len() == 1 && loaded.model.shape_pairs().is_empty());
}

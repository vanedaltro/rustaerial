//! Equalities of model files, compared with MuJoCo. The script `tests/data/equality.py` stores
//! what it calculates.

use rustaerial_dynamics::{Workspace, forward, step};
use rustaerial_format::Loader;
use rustaerial_math::Real;
use rustaerial_model::{EqualityKind, Stages, State};

use crate::forces::{Case, cases};

const FORCES: &str = include_str!("../equality/forces.json");

#[test]
fn the_forces_of_equalities_are_those_of_mujoco() {
    for case in &cases(FORCES) {
        case.check_forces();
    }
}

#[test]
fn motion_with_equalities_is_that_of_mujoco() {
    for case in &cases(FORCES) {
        case.check_motion();
    }
}

/// What the specification asks for. The cases above compare the same motion with MuJoCo.
#[test]
fn a_driven_linkage_stays_closed() {
    fn check<T: Real>(case: &Case) {
        let loaded = Loader::new().load_text(case.expected["xml"].as_str().unwrap(), "case.xml");
        let model = loaded.unwrap().builder.build::<T>().unwrap();
        let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
        state.controls[0] = T::from_f64(case.state.controls[0]);
        let EqualityKind::Connect(places) = &model.equalities()[0].kind else { panic!() };
        let (mut largest, mut turned) = (0.0_f64, 0.0_f64);
        for _ in 0..5000 {
            step(&model, &Stages::new(), &mut state, &mut workspace).unwrap();
            forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
            let [first, second] = places.each_ref().map(|place| {
                let pose = &workspace.bodies()[place.body].pose;
                pose.position + pose.rotation * place.frame.position
            });
            largest = largest.max((first - second).norm().to_f64());
            turned = turned.max(state.positions[0].to_f64().abs());
        }
        let name = format!("{}, {} bytes", case.title, size_of::<T>());
        println!("{name}: {largest:e} m open at most, turned by {turned}");
        assert!(turned > 6.0, "{name}: {turned}");
        assert!(largest < 1e-4, "{name}: {largest:e}");
    }
    let all = cases(FORCES);
    let driven: Vec<_> = all
        .iter()
        .filter(|case| case.title.starts_with("four-bar linkage that is driven"))
        .collect();
    assert_eq!(driven.len(), 3);
    for case in driven {
        check::<f64>(case);
        check::<f32>(case);
    }
}

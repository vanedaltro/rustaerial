//! Converting files, benchmarks, and the control value for hover.

mod common;

use std::fs;
use std::path::{Path, PathBuf};

use common::{EVERYTHING, load, number, quadrotor, set};
use rustaerial_session::{
    BenchRequest, Change, ConvertRequest, ConvertSummary, ConvertTarget, Length, LoadRequest,
    ModelForm, SessionError, Speed, bench, convert,
};
use tempfile::tempdir;

fn to(
    model: &Path,
    form: ModelForm,
    target: ConvertTarget,
) -> Result<ConvertSummary, SessionError> {
    convert(&ConvertRequest { model: model.to_owned(), form, target, keyframe: None })
}

fn file(path: PathBuf) -> ConvertTarget {
    ConvertTarget::File { path, overwrite: false }
}

const PART: &str = r#"<mujoco><custom><text name="rustaerial"><![CDATA[
<aerial version="1"><drag body="hull" area="1 1 1" cd="1"/></aerial>]]></text></custom>
<worldbody><body name="hull"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>"#;
const MAIN: &str = r#"<mujoco><asset><model name="part" file="part.xml"/></asset>
<worldbody><attach model="part" body="hull" prefix="a_"/></worldbody></mujoco>"#;

#[test]
fn a_model_of_several_files_is_converted_in_place() {
    let folder = tempdir().unwrap();
    let [main, part] = ["main.xml", "part.xml"].map(|name| folder.path().join(name));
    fs::write(&main, MAIN).unwrap();
    fs::write(&part, PART).unwrap();
    let before = load(&LoadRequest::file(&main));

    // One new file would lose the block of the other.
    let new = folder.path().join("new.xml");
    let error = to(&main, ModelForm::Plain, file(new.clone())).unwrap_err().to_string();
    assert!(error.contains("several files") && error.contains("part.xml"), "{error}");
    assert!(!new.exists());

    let summary = to(&main, ModelForm::Plain, ConvertTarget::InPlace).unwrap();
    assert_eq!(summary.written.len(), 1);
    assert!(fs::read_to_string(&part).unwrap().contains("\n  <aerial"));
    // It has no block itself, so not even its spaces change.
    assert_eq!(fs::read_to_string(&main).unwrap(), MAIN);
    assert_eq!(load(&LoadRequest::file(&main)).model(), before.model());
    assert_eq!(fs::read_dir(folder.path()).unwrap().count(), 2);
}

#[test]
fn a_file_that_would_be_another_model_is_not_written() {
    let folder = tempdir().unwrap();
    let model = folder.path().join("model.xml");
    fs::write(&model, MAIN).unwrap();
    // Nothing in this part has to change, so the main file could be written alone.
    fs::write(
        folder.path().join("part.xml"),
        "<mujoco><worldbody><body name='hull'><geom size='0.1'/></body></worldbody></mujoco>",
    )
    .unwrap();
    fs::create_dir(folder.path().join("other")).unwrap();
    let new = folder.path().join("other/model.xml");
    let error = to(&model, ModelForm::Plain, file(new.clone())).unwrap_err();
    assert!(error.to_string().contains("would not load from there"), "{error}");
    assert!(!new.exists());
}

#[test]
fn what_cannot_be_converted_says_why() {
    let folder = tempdir().unwrap();
    let urdf = folder.path().join("robot.urdf");
    fs::write(&urdf, "<robot name='a'><link name='b'/></robot>").unwrap();
    let new = folder.path().join("new.xml");
    let error = to(&urdf, ModelForm::Plain, file(new.clone())).unwrap_err();
    assert!(matches!(&error, SessionError::Request(text) if text.contains("<robot>")), "{error}");
    let missing = to(Path::new("missing.xml"), ModelForm::Plain, file(new.clone()));
    assert!(matches!(missing, Err(SessionError::Model(_))));
    let nowhere = to(&quadrotor(), ModelForm::Plain, file(folder.path().join("no/new.xml")));
    assert!(matches!(nowhere, Err(SessionError::File { .. })));
    assert!(!new.exists());
}

/// A link is not replaced by a file, and a file keeps its rights.
#[cfg(unix)]
#[test]
fn a_link_stays_a_link() {
    use std::os::unix::fs::{PermissionsExt, symlink};
    let folder = tempdir().unwrap();
    let [model, link] = ["model.xml", "link.xml"].map(|name| folder.path().join(name));
    fs::copy(quadrotor(), &model).unwrap();
    fs::set_permissions(&model, fs::Permissions::from_mode(0o640)).unwrap();
    symlink(&model, &link).unwrap();
    to(&link, ModelForm::Plain, ConvertTarget::InPlace).unwrap();
    assert!(fs::symlink_metadata(&link).unwrap().is_symlink());
    assert!(fs::read_to_string(&model).unwrap().contains("\n  <aerial"));
    assert_eq!(fs::metadata(&model).unwrap().permissions().mode() & 0o777, 0o640);
    // Through the link it is still the source.
    let error = to(&model, ModelForm::Portable, file(link)).unwrap_err();
    assert!(error.to_string().contains("belongs to the model"), "{error}");
}

/// All of them or none, although the new files would only take their names.
#[test]
fn a_file_that_is_protected_from_writing_stays() {
    let folder = tempdir().unwrap();
    let [main, part] = ["main.xml", "part.xml"].map(|name| folder.path().join(name));
    // Both have a block, so both would be written.
    let block = "<worldbody><body name='own'><freejoint/><geom size='0.1'/></body>";
    let main_text = MAIN.replace("<worldbody>", block).replace(
        "<asset>",
        "<custom><text name='rustaerial'><![CDATA[<aerial version='1'>\
         <drag body='own' area='1 1 1' cd='1'/></aerial>]]></text></custom><asset>",
    );
    fs::write(&main, &main_text).unwrap();
    fs::write(&part, PART).unwrap();
    let protect = |is_protected: bool| {
        let mut rights = fs::metadata(&part).unwrap().permissions();
        rights.set_readonly(is_protected);
        fs::set_permissions(&part, rights).unwrap();
    };
    protect(true);
    let new = ConvertTarget::File { path: part.clone(), overwrite: true };
    for (model, target) in [(&main, ConvertTarget::InPlace), (&quadrotor(), new)] {
        let error = to(model, ModelForm::Plain, target).unwrap_err().to_string();
        assert!(error.contains("part.xml: this file is protected from writing"), "{error}");
    }
    assert_eq!(fs::read_to_string(&main).unwrap(), main_text);
    assert_eq!(fs::read_to_string(&part).unwrap(), PART);
    assert_eq!(fs::read_dir(folder.path()).unwrap().count(), 2);
    // Windows does not remove protected files.
    protect(false);
    let summary = to(&main, ModelForm::Plain, ConvertTarget::InPlace).unwrap();
    assert_eq!(summary.written.len(), 2);
}

fn hover(changes: Vec<Change>) -> Option<f64> {
    let session = load(&LoadRequest { changes, ..LoadRequest::file(quadrotor()) });
    let before = session.states().clone();
    let control = session.hover_control().unwrap();
    assert_eq!(session.states(), &before);
    control
}

#[test]
fn the_control_value_for_hover_is_found() {
    // By hand: a quarter of the weight, or the speed and throttle with that thrust.
    let near = |found: Option<f64>, expected: f64| {
        assert!((found.unwrap() / expected - 1.0).abs() < 1e-8, "{found:?} {expected}");
    };
    near(hover(vec![]), 1.2 * 9.81 / 4.0);
    near(hover(vec![set("body/chassis/mass", "1.5", None)]), 1.5 * 9.81 / 4.0);
    near(hover(vec![set("simulation/gravity/z", "-3.7", None)]), 1.2 * 3.7 / 4.0);
    // Too heavy, not level, blown away, or without weight: no value does it.
    assert_eq!(hover(vec![set("body/chassis/mass", "9", None)]), None);
    assert_eq!(hover(vec![set("body/chassis/attitude", "0.9 0.1 0 0", None)]), None);
    assert_eq!(hover(vec![set("air/wind/x", "5", None)]), None);
    assert_eq!(hover(vec![set("simulation/gravity/z", "0", None)]), None);
    // A vehicle with other actuators, and one without any.
    assert_eq!(load(&LoadRequest::text(EVERYTHING)).hover_control().unwrap(), None);
    let ball =
        "<mujoco><worldbody><body><freejoint/><geom size='0.1'/></body></worldbody></mujoco>";
    assert_eq!(load(&LoadRequest::text(ball)).hover_control().unwrap(), None);
}

/// The force of such an actuator still changes after the step that is tried.
#[test]
fn an_actuator_that_is_slow_gives_no_value_for_hover() {
    let hover = |dynamics: &str| {
        let text = format!(
            "<mujoco><worldbody><body><freejoint/><geom size='0.1' mass='1'/><site name='s'/>
             </body></worldbody><actuator><general site='s' gear='0 0 1 0 0 0' {dynamics}/>
             </actuator></mujoco>"
        );
        load(&LoadRequest::text(text)).hover_control().unwrap()
    };
    assert!((hover("").unwrap() - 9.81).abs() < 1e-8);
    for kind in ["filter", "filterexact", "integrator"] {
        for early in ["true", "false"] {
            let dynamics = format!("dyntype='{kind}' dynprm='0.1' actearly='{early}'");
            assert_eq!(hover(&dynamics), None, "{dynamics}");
        }
    }
}

#[test]
fn rotors_with_speed_commands_hover_too() {
    let text = fs::read_to_string(quadrotor()).unwrap();
    let text = text
        .replace("<rotor diameter", "<rotor command=\"speed\" diameter")
        .replace("ctrlrange=\"0 8\"", "ctrlrange=\"0 2000\"");
    let mut session = load(&LoadRequest { settle_rotors: true, ..LoadRequest::text(text) });
    let control = session.hover_control().unwrap().unwrap();
    let turns = (1.2 * 9.81 / 4.0 / (0.11 * 1.225 * 0.24_f64.powi(4))).sqrt();
    let expected = turns * std::f64::consts::TAU;
    assert!((control / expected - 1.0).abs() < 1e-8, "{control} {expected}");
    session.change(&[Change::new("actuator/*/control", control)]).unwrap();
    session.run(Length::Seconds(5.0), Speed::Fast).unwrap();
    assert!((number(&session, "body/chassis/position/z", 0) - 1.0).abs() < 1e-3);
}

#[test]
fn a_benchmark_refuses_what_it_cannot_measure() {
    let request = BenchRequest {
        load: LoadRequest::file(quadrotor()),
        copies: vec![1],
        threads: vec![1],
        rounds: Some(1),
    };
    for wrong in [
        BenchRequest { rounds: Some(0), ..request.clone() },
        BenchRequest { copies: vec![0], ..request.clone() },
        BenchRequest { threads: vec![0], ..request.clone() },
        BenchRequest { load: LoadRequest::text("<mujoco"), ..request.clone() },
    ] {
        assert!(bench(&wrong).is_err());
    }
    // A model that fails is told, and not measured.
    let fails = vec![Change::new("body/chassis/velocity/x", 1e200)];
    let load = LoadRequest { changes: fails, ..request.load.clone() };
    assert_eq!(bench(&BenchRequest { load, ..request }).unwrap().failures.len(), 1);
}

//! Runs whole suites from temporary folders.

use std::fs;
use std::path::Path;
use std::sync::Arc;

use rustaerial_model::{BodyMotion, Model, State};
use serde_json::Value;
use tempfile::TempDir;

use crate::engine::Moment;
use crate::{Report, run, run_with};

const FEATURES: &str = r#"
[[feature]]
id = "fall"
name = "Falling"
origin = "rustaerial"

[[feature]]
id = "gravity"
name = "Gravity"
origin = "jsbsim"
"#;

const CASE: &str = r#"
description = "A body falls"
features = ["fall"]
[subject]
kind = "closed-form"
parameters = { g = 10.0 }
signals = { "z" = "-g*t^2/2", "vz" = "-g*t" }
[[reference]]
program = "mujoco"
file = "reference-mujoco.csv"
[reference.tolerance."z"]
absolute = 0.5
relative = 0.0
reason = "test"
[reference.tolerance."vz"]
absolute = 0.25
relative = 0.0
reason = "test"
"#;

const ORIGIN: &str = "program = \"mujoco\"\nversion = \"4.2.0\"\nsamples = 3\n";
const DATA: &str = "time,z,vz\n0,0,0\n1,-5,-10\n2,-20.25,-20\n";

fn write_case(suite: &Path, name: &str, case: &str, origin: &str, data: &str) {
    let folder = suite.join("cases").join(name);
    fs::create_dir_all(&folder).unwrap();
    fs::write(folder.join("case.toml"), case).unwrap();
    fs::write(folder.join("reference-mujoco.toml"), origin).unwrap();
    fs::write(folder.join("reference-mujoco.csv"), data).unwrap();
}

/// A suite with one case that passes.
fn suite() -> TempDir {
    let suite = tempfile::tempdir().unwrap();
    fs::write(suite.path().join("features.toml"), FEATURES).unwrap();
    write_case(suite.path(), "fall", CASE, ORIGIN, DATA);
    suite
}

/// Runs a suite and returns whether it passes, with the JSON, the Markdown and
/// the terminal text.
fn results(suite: &Path) -> (bool, Value, String, String) {
    written(&run(suite), suite)
}

fn written(report: &Report, suite: &Path) -> (bool, Value, String, String) {
    let output = suite.join("deep").join("output");
    report.write(&output).unwrap();
    let json = serde_json::from_slice(&fs::read(output.join("report.json")).unwrap()).unwrap();
    let markdown = fs::read_to_string(output.join("report.md")).unwrap();
    (report.passed(), json, markdown, report.to_text())
}

/// Checks that one changed case is an error with this message, everywhere.
fn assert_error(case: &str, origin: &str, data: &str, message: &str) {
    let suite = suite();
    write_case(suite.path(), "fall", case, origin, data);
    let (passed, json, markdown, text) = results(suite.path());
    assert!(!passed, "passed instead of: {message}");
    assert_eq!(json["cases"][0]["outcome"], "error", "{message}");
    let problems = json["cases"][0]["problems"].to_string().replace("\\\"", "\"");
    assert!(problems.contains(message), "{problems} lacks {message}");
    assert!(text.contains(message), "{text} lacks {message}");
    assert!(markdown.contains("error"), "{markdown}");
    assert_ne!(json["features"][0]["status"], "harness-only");
}

fn changed(from: &str, to: &str) -> String {
    assert!(CASE.contains(from), "{from}");
    CASE.replacen(from, to, 1)
}

#[test]
fn a_passing_case_reports_its_largest_error() {
    let (passed, json, markdown, text) = results(suite().path());
    assert!(passed, "{text}");
    let reference = &json["cases"][0]["references"][0];
    assert_eq!(reference["program"], "mujoco");
    assert_eq!(reference["version"], "4.2.0");
    assert_eq!(reference["compared"], 6);
    assert_eq!(reference["largest"]["signal"], "z");
    assert_eq!(reference["largest"]["time"], 2.0);
    assert_eq!(reference["largest"]["difference"], 0.25);
    assert_eq!(reference["largest"]["share_of_tolerance"], 0.5);
    let row = "| fall | mujoco 4.2.0 | passed | 6 | 0.250 in z at t = 2 s (50.0 % of the \
               tolerance) |";
    assert!(markdown.contains(row), "{markdown}");
    assert!(text.contains("largest error 0.250 in z at t = 2 s"), "{text}");
}

#[test]
fn a_formula_never_verifies_an_engine_feature() {
    let suite = suite();
    let case = changed(r#"["fall"]"#, r#"["fall", "gravity"]"#);
    write_case(suite.path(), "fall", &case, ORIGIN, DATA);
    let (passed, json, markdown, _) = results(suite.path());
    assert!(passed);
    for feature in json["features"].as_array().unwrap() {
        assert_eq!(feature["status"], "harness-only");
    }
    assert!(markdown.contains("| Gravity | harness only | fall |"), "{markdown}");
    assert!(!markdown.contains("| verified |"));
}

#[test]
fn a_feature_without_a_passing_case_is_unverified() {
    let suite = suite();
    let (_, json, markdown, _) = results(suite.path());
    assert_eq!(json["features"][1]["id"], "gravity");
    assert_eq!(json["features"][1]["status"], "unverified");
    assert!(markdown.contains("| Gravity | unverified |  |"), "{markdown}");
    // One failing case is enough, even beside a passing one.
    write_case(suite.path(), "other", CASE, ORIGIN, "time,z,vz\n0,9,0\n1,-5,-10\n2,-20,-20\n");
    let (_, json, markdown, _) = results(suite.path());
    assert_eq!(json["features"][0]["status"], "unverified");
    assert!(markdown.contains("| Falling | unverified | fall, other |"), "{markdown}");
}

#[test]
fn a_failure_names_everything_and_the_other_cases_still_run() {
    let suite = suite();
    write_case(suite.path(), "a-broken", "nonsense", ORIGIN, DATA);
    write_case(suite.path(), "b-wrong", CASE, ORIGIN, "time,z,vz\n0,0,0\n1,-6,-10\n2,-29,-20\n");
    let (passed, json, markdown, text) = results(suite.path());
    assert!(!passed);
    let outcomes: Vec<_> =
        json["cases"].as_array().unwrap().iter().map(|c| &c["outcome"]).collect();
    assert_eq!(outcomes, ["error", "failed", "passed"]);
    let details = "z at t = 1 s: ours -5, reference -6, difference 1, allowed 0.5";
    assert!(text.contains(&format!("failed: b-wrong: mujoco 4.2.0: {details}")), "{text}");
    assert!(text.contains("b-wrong: mujoco 4.2.0: outside tolerance; largest error 9.00"));
    assert!(text.contains("1 of 3 cases pass"));
    assert!(markdown.contains(details), "{markdown}");
}

#[test]
fn the_report_is_the_same_every_time() {
    let suite = suite();
    for name in ["zeta", "alpha", "mid"] {
        write_case(suite.path(), name, CASE, ORIGIN, DATA);
    }
    let first = results(suite.path());
    assert_eq!(first, results(suite.path()));
    let names: Vec<_> = first.1["cases"].as_array().unwrap().iter().map(|c| &c["name"]).collect();
    assert_eq!(names, ["alpha", "fall", "mid", "zeta"]);
}

#[test]
fn bad_case_files_are_errors() {
    let reason = "reason = \"test\"\n";
    for (case, message) in [
        (String::new(), "case.toml: line 1: missing field"),
        (changed("description = \"A body falls\"", ""), "missing field `description`"),
        (changed("A body falls", " "), "the description is empty"),
        (changed(r#"["fall"]"#, "[]"), "names no feature"),
        (changed(r#"["fall"]"#, r#"["fly"]"#), "feature `fly` is not in features.toml"),
        (changed("closed-form", "guess"), "unknown variant `guess`"),
        (changed("[subject]", "[subject]\nextra = 1"), "unknown field `extra`"),
        (changed("g = 10.0", "g = nan"), "parameter `g` is not a finite number"),
        (changed("g = 10.0", "g = 10.0, t = 1"), "parameter `t` has a fixed meaning"),
        (changed("-g*t\"", "-g*speed\""), "unknown name `speed`"),
        (changed("-g*t\"", "ln(-1)\""), "our result for `vz` at t = 0 s is NaN"),
        (changed("-g*t\"", "1/t\""), "our result for `vz` at t = 0 s is inf"),
        (
            changed(", \"vz\" = \"-g*t\"", ""),
            "`vz` is in reference-mujoco.csv but not in the subject",
        ),
        (
            changed("\"-g*t\" }", "\"-g*t\", \"x\" = \"0\" }"),
            "`x` is in the subject but not in reference-mujoco.csv",
        ),
        (changed(reason, ""), "missing field `reason`"),
        (changed(reason, "reason = \" \"\n"), "tolerance of `z` for `mujoco` has no reason"),
        (changed("absolute = 0.5\n", ""), "missing field `absolute`"),
        (changed("relative = 0.0\n", ""), "missing field `relative`"),
        (changed("absolute = 0.5", "absolute = -0.5"), "must be finite and not negative"),
        (changed("absolute = 0.5", "absolute = inf"), "must be finite and not negative"),
        (changed("relative = 0.0", "relative = nan"), "must be finite and not negative"),
        (
            changed("[reference.tolerance.\"vz\"]", "[reference.tolerance.\"vx\"]"),
            "`vz` is in reference-mujoco.csv but not in the tolerances for `mujoco`",
        ),
        (
            format!("{CASE}[reference.tolerance.\"vx\"]\nabsolute = 1\nrelative = 0\n{reason}"),
            "`vx` is in the tolerances for `mujoco` but not in reference-mujoco.csv",
        ),
        (changed("\"mujoco\"", "\"../x\""), "`../x` is not a program name"),
        (changed("reference-mujoco.csv", "../other.csv"), "must be `reference-mujoco.csv`"),
        (
            format!("{CASE}[[reference]]\nprogram = \"mujoco\"\nfile = \"reference-mujoco.csv\"\n"),
            "`mujoco` appears twice",
        ),
        (CASE[..CASE.find("[[reference]]").unwrap()].to_owned(), "the case has no reference"),
        (
            CASE[..CASE.find("[[reference]]").unwrap()].to_owned(),
            "reference-mujoco.csv is not listed in case.toml",
        ),
    ] {
        assert_error(&case, ORIGIN, DATA, message);
    }
}

#[test]
fn bad_reference_files_are_errors() {
    for (origin, message) in [
        ("", "reference-mujoco.toml: line 1: missing field `program`"),
        ("program = \"mujoco\"\n", "missing field `version`"),
        ("version = \"1\"\n", "missing field `program`"),
        ("program = \"mujoco\"\nversion = \"1\"\n", "missing field `samples`"),
        ("program = \"mujoco\"\nversion = \"\"\nsamples = 3\n", "the version is empty"),
        (
            "program = \"jsbsim\"\nversion = \"1\"\nsamples = 3\n",
            "program is `jsbsim`, not `mujoco`",
        ),
    ] {
        assert_error(CASE, origin, DATA, message);
    }
    for (data, message) in [
        ("", "reference-mujoco.csv: the file is empty"),
        ("time,z,vz\n", "reference-mujoco.csv: there are no samples"),
        // All that is left is right, but a row is gone.
        ("time,z,vz\n0,0,0\n1,-5,-10\n", "2 samples, but reference-mujoco.toml says 3"),
        ("time,z,vz\n0,0,0\n2,-20,-20\n", "2 samples, but reference-mujoco.toml says 3"),
        ("time,z,vz\n0,0,0\n1,-5,-10\n2,-20,-20", "the last line has no line ending"),
        ("time,z\n0,0\n1,0\n2,0\n", "`vz` is in the subject but not in reference-mujoco.csv"),
        ("time,z,vz\n0,0,nan\n", "reference-mujoco.csv: line 2: `nan` is not a finite"),
        ("time,z,vz\n0,0,0\n0,0,0\n", "line 3: time 0 does not increase"),
    ] {
        assert_error(CASE, ORIGIN, data, message);
    }
}

#[test]
fn missing_reference_files_are_errors() {
    for name in ["case.toml", "reference-mujoco.csv", "reference-mujoco.toml"] {
        let suite = suite();
        fs::remove_file(suite.path().join("cases").join("fall").join(name)).unwrap();
        let (passed, json, _, text) = results(suite.path());
        assert!(!passed);
        assert_eq!(json["cases"][0]["outcome"], "error");
        assert!(text.contains(&format!("error: fall: {name}: ")), "{text}");
    }
}

#[test]
fn text_that_is_not_utf8_is_an_error() {
    let suite = suite();
    let file = suite.path().join("cases").join("fall").join("reference-mujoco.csv");
    fs::write(file, [0xff, 0xfe, 0x00]).unwrap();
    assert!(!results(suite.path()).0);
}

#[test]
fn a_broken_reference_does_not_hide_the_result_of_another() {
    let suite = suite();
    let case =
        format!("{CASE}[[reference]]\nprogram = \"jsbsim\"\nfile = \"reference-jsbsim.csv\"");
    write_case(suite.path(), "fall", &case, ORIGIN, DATA);
    let (passed, json, _, text) = results(suite.path());
    assert!(!passed);
    assert_eq!(json["cases"][0]["references"][0]["program"], "mujoco");
    assert!(text.contains("error: fall: reference-jsbsim.toml: "), "{text}");
}

#[test]
fn a_suite_without_cases_is_an_error() {
    let suite = suite();
    fs::remove_dir_all(suite.path().join("cases").join("fall")).unwrap();
    // Hidden files do not count as cases.
    fs::write(suite.path().join("cases").join(".hidden"), "").unwrap();
    let (passed, json, markdown, text) = results(suite.path());
    assert!(!passed);
    assert!(text.contains("there are no cases"), "{text}");
    assert!(markdown.contains("there are no cases"));
    assert_eq!(json["features"][0]["status"], "unverified");
    fs::remove_dir_all(suite.path().join("cases")).unwrap();
    let (passed, _, _, text) = results(suite.path());
    assert!(!passed);
    assert!(text.contains("error: cases: "), "{text}");
}

#[test]
fn a_file_beside_the_cases_is_an_error() {
    let suite = suite();
    fs::write(suite.path().join("cases").join("fall.toml"), CASE).unwrap();
    let (passed, _, _, text) = results(suite.path());
    assert!(!passed);
    assert!(text.contains("cases/fall.toml: a case must be a folder"), "{text}");
}

#[test]
fn bad_feature_lists_are_errors_and_the_cases_still_run() {
    let entry = "[[feature]]\nid = \"fall\"\nname = \"Falling\"\norigin = \"rustaerial\"\n";
    for (features, message) in [
        (String::new(), "there are no features"),
        (entry.repeat(2), "feature `fall` appears twice"),
        (entry.replace("rustaerial", "other"), "features.toml: line 4: unknown variant `other`"),
        (entry.replace("Falling", ""), "feature `fall` has no id or name"),
        (entry.replace("name = \"Falling\"\n", ""), "missing field `name`"),
    ] {
        let suite = suite();
        fs::write(suite.path().join("features.toml"), features).unwrap();
        let (passed, json, _, text) = results(suite.path());
        assert!(!passed);
        assert!(text.contains(message), "{text} lacks {message}");
        assert_eq!(json["cases"][0]["outcome"], "passed");
    }
}

#[test]
fn text_from_files_cannot_break_the_tables() {
    let suite = suite();
    let origin = "program = \"mujoco\"\nversion = \"\"\"4 | 2\n0\"\"\"\nsamples = 3\n";
    write_case(suite.path(), "fall", CASE, origin, DATA);
    let (_, _, markdown, _) = results(suite.path());
    assert!(markdown.contains("| fall | mujoco 4 \\| 2 0 | passed |"), "{markdown}");
}

#[test]
fn the_project_feature_list_is_valid() {
    let suite = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../conformance");
    let features = crate::features::load(&suite).unwrap();
    assert!(features.iter().any(|feature| feature.id == "free-fall"));
}

const MODEL: &str = r#"{
  "source": {},
  "options": { "timestep": 0.5, "gravity": [0, 0, -10], "integrator": "RK4",
               "wind": [0, 0, 0], "density": 0, "viscosity": 0 },
  "bodies": [{
    "name": "ball", "parent": 0, "position": [0, 0, 0], "attitude": [1, 0, 0, 0],
    "mass": 1, "center": [0, 0, 0], "principal_moments": [1, 1, 1],
    "principal_attitude": [1, 0, 0, 0], "ellipsoids": [],
    "joints": [{
      "name": "", "kind": "free", "axis": [0, 0, 1], "anchor": [0, 0, 0], "damping": 0,
      "stiffness": 0, "spring_reference": 0, "reference": 0, "armature": 0
    }]
  }],
  "start": { "positions": [0, 0, 0, 1, 0, 0, 0], "velocities": [0, 0, 0, 0, 0, 0],
             "joint_forces": [0, 0, 0, 0, 0, 0], "body_forces": [] }
}"#;

const ENGINE_CASE: &str = r#"
description = "A ball falls"
features = ["fall"]
[subject]
kind = "engine"
signals = ["ball.z", "ball.attitude"]
[[reference]]
program = "mujoco"
file = "reference-mujoco.csv"
[reference.tolerance."ball.z"]
absolute = 0.25
relative = 0.0
reason = "test"
[reference.tolerance."ball.attitude"]
absolute = 0.0
relative = 0.0
reason = "test"
"#;

/// The attitude has the other sign, which means the same.
const ENGINE_DATA: &str = "time,ball.z,ball.attitude.w,ball.attitude.x,ball.attitude.y,\
                           ball.attitude.z\n0,0,-1,0,0,0\n1,-5,-1,0,0,0\n2,-20,-1,0,0,0\n";

fn engine_suite(case: &str, model: &str) -> TempDir {
    let suite = suite();
    write_case(suite.path(), "ball", case, ORIGIN, ENGINE_DATA);
    fs::write(suite.path().join("cases/ball/model.json"), model).unwrap();
    suite
}

/// Knows only how a body falls from rest.
fn falling(
    model: &Arc<Model<f64>>,
    start: &State<f64>,
    steps: &[u64],
) -> Result<Vec<Moment>, String> {
    if steps != [0, 2, 4] {
        return Err(format!("asked for the steps {steps:?}"));
    }
    let moment = |time: f64| {
        let mut body = BodyMotion::default();
        body.pose.position = model.options().gravity * (time * time / 2.0);
        Moment {
            state: start.clone(),
            bodies: vec![BodyMotion::default(), body],
            forces: Vec::new(),
        }
    };
    Ok([0.0, 1.0, 2.0].map(moment).to_vec())
}

#[test]
fn a_passing_engine_case_verifies_its_features() {
    let suite = engine_suite(ENGINE_CASE, MODEL);
    let (passed, json, markdown, text) = written(&run_with(suite.path(), falling), suite.path());
    assert!(passed, "{text}");
    assert_eq!(json["cases"][0]["subject"], "engine");
    // `ball.z` and one angle for the four columns, three times.
    assert_eq!(json["cases"][0]["references"][0]["compared"], 6);
    assert!(markdown.contains("Compares our engine with the references."), "{markdown}");
    // The closed form beside it takes nothing away.
    assert!(markdown.contains("| Falling | verified | ball, fall |"), "{markdown}");
    assert!(markdown.contains("| Gravity | unverified |  |"), "{markdown}");
}

#[test]
fn a_failing_engine_case_verifies_nothing() {
    let suite = engine_suite(ENGINE_CASE, &MODEL.replace("-10", "-12"));
    let (passed, json, _, text) = written(&run_with(suite.path(), falling), suite.path());
    assert!(!passed);
    assert_eq!(json["cases"][0]["outcome"], "failed");
    assert_eq!(json["features"][0]["status"], "unverified");
    assert!(text.contains("ball.z at t = 1 s: ours -6, reference -5"), "{text}");
}

#[test]
fn an_engine_that_cannot_run_is_an_error() {
    let suite = engine_suite(ENGINE_CASE, MODEL);
    let report = run_with(suite.path(), |_, _, _| Err("copy 0 failed".to_owned()));
    let (passed, json, _, text) = written(&report, suite.path());
    assert!(!passed);
    assert_eq!(json["features"][0]["status"], "unverified");
    assert!(text.contains("error: ball: mujoco: copy 0 failed"), "{text}");
}

#[test]
fn bad_engine_cases_are_errors() {
    let model = |from: &str, to: &str| {
        assert!(MODEL.contains(from), "{from}");
        (ENGINE_CASE.to_owned(), MODEL.replacen(from, to, 1))
    };
    let case = |from: &str, to: &str| {
        assert!(ENGINE_CASE.contains(from), "{from}");
        (ENGINE_CASE.replacen(from, to, 1), MODEL.to_owned())
    };
    for ((case, model), message) in [
        (model("\"source\": {},", ""), "model.json: missing field `source`"),
        (model("\"mass\": 1", "\"mass\": 1, \"color\": 1"), "unknown field `color`"),
        (model("RK4", "implicit"), "unknown variant `implicit`"),
        (model("\"mass\": 1", "\"mass\": -1"), "ball"),
        (model("\"parent\": 0", "\"parent\": 1"), "body `ball`: parent 1 is not listed before"),
        (model("[0, 0, 0, 1, 0, 0, 0]", "[0]"), "1 positions, but the model has 7"),
        (
            model(
                "\"body_forces\": []",
                "\"body_forces\": [{\"body\": 2, \"force\": [0, 0, 0], \"torque\": [0, 0, 0]}]",
            ),
            "there is no body 2",
        ),
        (model("\"timestep\": 0.5", "\"timestep\": 0.3"), "t = 1 s is not a whole number of 0.3 s"),
        (case("[\"ball.z\", \"ball.attitude\"]", "[]"), "the subject has no signals"),
        (case("\"ball.z\", ", "\"ball.z\", \"ball.z\", "), "signal `ball.z` appears twice"),
        (case("\"ball.z\", ", "\"box.z\", "), "the model has no body `box`"),
        (case("\"ball.z\", ", ""), "`ball.z` is in reference-mujoco.csv but not in the subject"),
        (
            case("absolute = 0.0\nrelative = 0.0", "absolute = 0.0\nrelative = 0.1"),
            "tolerance of `ball.attitude` for `mujoco` must be absolute",
        ),
    ] {
        let suite = engine_suite(&case, &model);
        let (passed, json, _, text) = written(&run_with(suite.path(), falling), suite.path());
        assert!(!passed, "passed instead of: {message}");
        assert_eq!(json["cases"][0]["outcome"], "error", "{message}");
        assert!(text.contains(message), "{text} lacks {message}");
    }
    let suite = engine_suite(ENGINE_CASE, MODEL);
    fs::remove_file(suite.path().join("cases/ball/model.json")).unwrap();
    let (_, _, _, text) = written(&run_with(suite.path(), falling), suite.path());
    assert!(text.contains("error: ball: model.json: "), "{text}");
}

const PROPELLER_CASE: &str = r#"
description = "A propeller pushes"
features = ["gravity"]
[subject]
kind = "propeller"
signals = ["thrust", "efficiency"]
[[reference]]
program = "mujoco"
file = "reference-mujoco.csv"
[reference.tolerance.thrust]
absolute = 1e-12
relative = 0.0
reason = "test"
[reference.tolerance.efficiency]
absolute = 1e-12
relative = 0.0
reason = "test"
"#;

/// At 60 turns per minute and with a diameter of 2 m, thrust is `16 * density * CT`.
const PROPELLER: &str = "diameter = 2.0\ncoefficients = [[0, 0.2, 0.1], [1, 0.1, 0.1]]\n\
                         conditions = [[60, 0, 1], [60, 0.5, 2], [60, 3, 1]]\n";
const PROPELLER_DATA: &str = "time,thrust,efficiency\n1,3.2,0\n2,4.800000000000001,0.75\n3,1.6,3\n";

fn propeller_suite(case: &str, propeller: &str, data: &str) -> TempDir {
    let suite = suite();
    write_case(suite.path(), "push", case, ORIGIN, data);
    fs::write(suite.path().join("cases/push/propeller.toml"), propeller).unwrap();
    suite
}

#[test]
fn a_propeller_case_compares_every_condition_with_our_engine() {
    let suite = propeller_suite(PROPELLER_CASE, PROPELLER, PROPELLER_DATA);
    let (passed, json, markdown, text) = results(suite.path());
    assert!(passed, "{text}");
    assert_eq!(json["cases"][1]["subject"], "propeller");
    assert_eq!(json["cases"][1]["references"][0]["compared"], 6);
    assert!(markdown.contains("| Gravity | verified | push |"), "{markdown}");
    let other = PROPELLER.replace("[1, 0.1, 0.1]", "[1, 0.11, 0.1]");
    let suite = propeller_suite(PROPELLER_CASE, &other, PROPELLER_DATA);
    let (passed, json, ..) = results(suite.path());
    assert!(!passed);
    assert_eq!(json["cases"][1]["outcome"], "failed");
}

#[test]
fn bad_propeller_cases_are_errors() {
    let case = PROPELLER_CASE;
    let more = PROPELLER.replace("[60, 3, 1]", "[60, 3, 1], [60, 4, 1]");
    for (case, propeller, message) in [
        (case, more, "must count the conditions from 1 to 4"),
        (case, PROPELLER.replace("[0, 0.2, 0.1]", "[2, 0.2, 0.1]"), "rotor"),
        (case, PROPELLER.replace("diameter", "size"), "propeller.toml: line 1: unknown field"),
        (
            &*case.replace("\"thrust\", ", "\"noise\", "),
            PROPELLER.to_owned(),
            "case.toml: signal `noise`: a propeller has no such reading",
        ),
    ] {
        let suite = propeller_suite(case, &propeller, PROPELLER_DATA);
        let (_, json, _, text) = results(suite.path());
        assert_eq!(json["cases"][1]["outcome"], "error", "{message}");
        assert!(text.contains(message), "{text} lacks {message}");
    }
}

#[test]
fn rotors_that_do_not_fit_the_model_are_errors() {
    let cases = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../conformance/cases/motor-step");
    let stored = fs::read_to_string(cases.join("rotors.toml")).unwrap();
    for (from, to, message) in [
        (
            "actuator = \"steady\"",
            "actuator = \"other\"",
            "rotor `steady`: the model has no actuator",
        ),
        ("battery = \"pack\"", "battery = \"other\"", "rotor `stepped`: the model has no battery"),
        ("inertia = 4e-5", "inertia = -4e-5", "stepped"),
        ("air_density", "density", "rotors.toml: line 4: unknown field `density`"),
    ] {
        assert!(stored.contains(from), "{from}");
        let suite = suite();
        let folder = suite.path().join("cases/motors");
        fs::create_dir(&folder).unwrap();
        for file in ["case.toml", "model.json", "reference-motor.csv", "reference-motor.toml"] {
            fs::copy(cases.join(file), folder.join(file)).unwrap();
        }
        fs::write(folder.join("rotors.toml"), stored.replacen(from, to, 1)).unwrap();
        let (_, json, _, text) = results(suite.path());
        assert_eq!(json["cases"][1]["outcome"], "error", "{message}");
        assert!(text.contains(message), "{text} lacks {message}");
    }
}
